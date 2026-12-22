#ifndef BACKUP_LOG_H
#define BACKUP_LOG_H

// Backup log on raw NOR flash, no file system (BLE_SPEC §10, S5).
// Platform-independent: the flash chip is behind LogFlash (qspi_flash on the watch, a fake in host tests).
//
// The flash is a ring of 256 B pages. Pages are written in order; one 4 KB sector ahead of the write position is
// always erased (asynchronously, the page written meanwhile waits in a second buffer). When the ring is full the
// oldest sector is erased, so logging never stops: the log holds the most recent ~31.5 min of trial data.
// LOG_ERASE empties the whole chip. Every page ends with a 4 B trailer, so each page can be checked on its own,
// and the write position is found again after a reboot as the start of the erased run:
//   header page: SegmentHeader (32 B), 0xFF padding, trailer
//   data page  : seq0, t_us, 3 blocks of 8 samples (80 B each) = 252 B, trailer
// The spec's record (seq0 + t_us + 8 samples) adds up to 88 B, not 84 B, so only two would fit a page. Samples in
// a page are consecutive, so seq0 is stored once, and the times of the first two blocks as offsets from t_us.
// The trailer's n is the number of valid samples in the page (24 when full). Fewer only where a page was
// closed early: end of the trial, or a jump in seq. (8192 − 16) pages × 24 samples / 104 Hz ≈ 31.4 min.
// A reboot loses at most the page being filled in RAM (< 24 samples, 0.23 s).

#include <stddef.h>
#include <stdint.h>
#include "icd.h"

class LogFlash {
  public:
    static constexpr uint32_t kPageSize = 256;
    static constexpr uint32_t kPagesPerSector = 16;   // 4 KB erase unit
    virtual ~LogFlash() {}
    virtual uint32_t pageCount() const = 0;
    // addr, len and buf are 4-byte aligned
    virtual bool read(uint32_t addr, void* buf, uint32_t len) = 0;
    virtual bool programPage(uint32_t page, const void* buf) = 0;   // returns when the page is written
    virtual bool startErase() = 0;                                  // whole chip, returns immediately
    virtual bool startSectorErase(uint32_t sector) = 0;             // one 4 KB sector, returns immediately
    virtual bool busy() = 0;                                        // erase in progress
};

namespace logfmt {

constexpr uint32_t kMagicSegment = 0x53574D54;   // "TMWS"
constexpr int kSamplesPerBlock = 8;
constexpr int kBlocksPerPage   = 3;
constexpr int kSamplesPerPage  = kSamplesPerBlock * kBlocksPerPage;

enum PageType : uint8_t { PAGE_HEADER = 0x01, PAGE_DATA = 0x02, PAGE_BLANK = 0xFF };
enum Reason : uint8_t { REASON_START = 0, REASON_REBOOT = 1 };

struct __attribute__((packed)) Block {
    int16_t  g[kSamplesPerBlock][3];
    int16_t  a[kSamplesPerBlock / 2][3];  // samples 0, 2, 4, 6 only
    uint8_t  bits[kSamplesPerBlock];
};
static_assert(sizeof(Block) == 80, "Block 80 B");

constexpr uint16_t kNoBlockTime = 0xFFFF;
struct __attribute__((packed)) DataPage {
    uint32_t seq0;
    uint32_t t_us;                          // time of the last valid sample in the page
    uint16_t back_4us[kBlocksPerPage - 1];  // (t_us − time of the last sample of block 0 / 1) / 4 µs;
                                            // kNoBlockTime if unused or ≥ 262 ms
    Block    block[kBlocksPerPage];
};
static_assert(sizeof(DataPage) == 252, "DataPage 252 B");

struct __attribute__((packed)) SegmentHeader {
    uint32_t magic;
    uint32_t session_id;
    uint8_t  trial_id, mode, cfg_ver, reason;
    uint32_t seq0;        // first sample of the segment
    uint32_t t_us;        // t_us of the first batch (its last sample, as in the Data packet)
    uint8_t  vib_level;   // motor level during the segment (0 in logs from before ICD 1.3)
    uint8_t  reserved[11];
};
static_assert(sizeof(SegmentHeader) == 32, "SegmentHeader 32 B");

struct __attribute__((packed)) Trailer {
    uint8_t  type;
    uint8_t  n;           // valid samples (data page), 0 (header page)
    uint16_t crc;         // CRC-16/CCITT-FALSE over the 254 bytes before it
};
static_assert(sizeof(Trailer) == 4, "Trailer 4 B");

union Page {
    uint8_t raw[LogFlash::kPageSize];
    uint32_t align;
    struct __attribute__((packed)) {
        union {
            DataPage data;
            SegmentHeader hdr;
        };
        Trailer tr;
    } f;
};
static_assert(sizeof(Page) == LogFlash::kPageSize, "Page 256 B");

uint16_t crc16(const uint8_t* p, size_t n);

}  // namespace logfmt

class BackupLog {
  public:
    static constexpr uint32_t kEraseTimeoutMs = 120000;
    static constexpr int kMaxWriteErrors = 8;   // consecutive bad pages before giving up

    // Scans the flash for the write position. A segment requested earlier starts logging from here on.
    bool mount(LogFlash* flash);
    bool mounted() const { return flash_ != nullptr; }
    bool failed() const { return failed_; }       // repeated write errors or a failed erase

    // --- Trial ---
    // The header page is written with the first samples, so this never touches the flash.
    void startSegment(uint32_t session_id, uint8_t trial_id, uint8_t mode, uint8_t cfg_ver, uint8_t reason,
                      uint8_t vib_level = 0);
    void add(const icd::DataSample* s, uint32_t seq0, uint32_t t_us);   // one batch of kSamplesPerPkt
    void endSegment();                                                  // writes the partly filled page

    // --- State ---
    bool active() const { return active_ && mounted() && !failed_; }
    bool busy() const { return chip_erasing_ || dumping_; }
    bool overwriting() const { return wrapped_; }  // the oldest data has been overwritten since the last erase
    bool nearFull() const { return mounted() && freePages() * 10 < pages_; }
    uint16_t usedKb() const { return (uint16_t)((usedPages() + 3) / 4); }
    uint16_t freeKb() const { return mounted() ? (uint16_t)(freePages() / 4) : 0; }   // before overwriting starts
    uint8_t  segments() const { return segments_ > 255 ? 255 : (uint8_t)segments_; }
    uint16_t writeErrors() const { return write_errors_; }
    uint16_t droppedPages() const { return dropped_pages_; }   // a page was ready while the previous one still waited

    // --- Erase ---
    bool startErase(uint32_t now_ms);
    void service(uint32_t now_ms);                // call from loop; finishes erases and waiting pages

    // --- USB dump (§10) --- one page per step so that loop keeps running. Oldest page first.
    typedef void (*EmitFn)(const char* text, size_t len);
    bool dumpBegin(EmitFn emit);                  // false if active, busy or not mounted
    bool dumpStep(EmitFn emit);                   // false once #END has been printed
    void dumpAbort() { dumping_ = false; }
    bool dumping() const { return dumping_; }

  private:
    uint32_t usedPages() const { return (pos_ + pages_ - oldest_) % pages_; }
    uint32_t freePages() const;
    uint32_t sectors() const { return pages_ / LogFlash::kPagesPerSector; }
    bool scan();
    void pump();                                  // erase queue, then the waiting page
    void queueErase(uint32_t sector);
    bool writeNow(const logfmt::Page& pg);        // → flash at pos_, verified; a bad page is skipped
    bool submit(uint8_t type, uint8_t n);         // finish page_ and write it, or park it while erasing
    bool writeHeader(uint32_t seq0, uint32_t t_us);
    void flushData();
    void clearPage();

    LogFlash* flash_ = nullptr;
    uint32_t  pages_ = 0;
    uint32_t  pos_ = 0;            // next page to write
    uint32_t  oldest_ = 0;         // first page of the oldest data (== pos_ when empty)
    bool      wrapped_ = false;
    uint32_t  segments_ = 0;
    uint16_t  write_errors_ = 0;
    uint16_t  dropped_pages_ = 0;
    int       consecutive_errors_ = 0;
    bool      failed_ = false;

    bool      active_ = false;
    bool      need_header_ = false;
    logfmt::SegmentHeader hdr_ = {};
    uint32_t  next_seq_ = 0;
    int       n_ = 0;              // samples in page_
    uint32_t  block_t_[logfmt::kBlocksPerPage] = {};   // time of the last sample of each block in page_

    bool      chip_erasing_ = false;
    uint32_t  erase_start_ms_ = 0;
    bool      sector_erasing_ = false;
    uint32_t  erase_q_[2] = {};
    int       erase_qn_ = 0;
    bool      has_pend_ = false;

    bool      dumping_ = false;
    uint32_t  dump_left_ = 0, dump_page_ = 0, dump_samples_ = 0, dump_bad_ = 0, dump_seg_ = 0;
    uint32_t  dump_session_ = 0;
    uint8_t   dump_trial_ = 0;

    logfmt::Page page_;            // page being filled
    logfmt::Page pend_;            // finished page waiting for an erase to end
    logfmt::Page check_;           // read-back, scan and dump
};

#endif
