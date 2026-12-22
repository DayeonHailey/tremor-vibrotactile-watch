#include "backup_log.h"
#include <stdio.h>
#include <string.h>

using namespace logfmt;

static constexpr uint32_t kTrailerOffset = LogFlash::kPageSize - sizeof(Trailer);

uint16_t logfmt::crc16(const uint8_t* p, size_t n) {
    uint16_t c = 0xFFFF;
    for (size_t i = 0; i < n; ++i) {
        c ^= (uint16_t)(p[i] << 8);
        for (int k = 0; k < 8; ++k) c = (uint16_t)((c & 0x8000) ? (c << 1) ^ 0x1021 : c << 1);
    }
    return c;
}

static bool isBlank(const Page& p) {
    for (uint8_t b : p.raw)
        if (b != 0xFF) return false;
    return true;
}

static bool crcOk(const Page& p) { return p.f.tr.crc == crc16(p.raw, LogFlash::kPageSize - 2); }

static constexpr uint32_t kPps = LogFlash::kPagesPerSector;

// ---------------------------------------------------------------------------
// Mount / scan
// ---------------------------------------------------------------------------
bool BackupLog::mount(LogFlash* flash) {
    flash_ = flash;
    pages_ = flash->pageCount();
    failed_ = false;
    consecutive_errors_ = 0;
    has_pend_ = false;
    sector_erasing_ = false;
    erase_qn_ = 0;
    clearPage();
    if (pages_ < 4 * kPps || pages_ % kPps || !scan()) {
        flash_ = nullptr;
        return false;
    }
    return true;
}

uint32_t BackupLog::freePages() const {
    if (wrapped_) return 0;
    const uint32_t end = pages_ - kPps;   // one sector is always kept erased ahead
    return pos_ < end ? end - pos_ : 0;
}

// The write position is the start of the longest run of erased pages (cyclic). Pages are only ever written
// right after the previous one and a whole sector ahead is kept erased, so this run is unique.
bool BackupLog::scan() {
    uint32_t first_len = 0, cur_start = 0, cur_len = 0, best_start = 0, best_len = 0;
    bool in_first = true;
    segments_ = 0;
    for (uint32_t p = 0; p < pages_; ++p) {
        uint32_t w;
        if (!flash_->read(p * LogFlash::kPageSize + kTrailerOffset, &w, sizeof(w))) return false;
        if (w == 0xFFFFFFFFu) {
            if (cur_len++ == 0) cur_start = p;
            if (in_first) first_len = cur_len;
        } else {
            in_first = false;
            if ((uint8_t)w == PAGE_HEADER) ++segments_;
            cur_len = 0;
        }
        if (cur_len > best_len) { best_len = cur_len; best_start = cur_start; }
    }
    if (cur_len == pages_) {           // completely erased
        pos_ = oldest_ = 0;
        wrapped_ = false;
        return true;
    }
    if (cur_len > 0 && cur_len + first_len > best_len) {   // run continues across the end
        best_len = cur_len + first_len;
        best_start = cur_start;
    }
    pos_ = best_start;
    // Power lost while programming: the trailer may still be blank although the page is not
    for (int i = 0; i < 2 && best_len > 0; ++i) {
        if (!flash_->read(pos_ * LogFlash::kPageSize, check_.raw, sizeof(check_))) return false;
        if (isBlank(check_)) break;
        pos_ = (pos_ + 1) % pages_;
        --best_len;
    }
    oldest_ = (pos_ + best_len) % pages_;
    // In the first lap the data starts at page 0; afterwards right behind the erased run
    wrapped_ = oldest_ != 0;
    // The rest of this sector and the whole next one must be erased before writing on
    const uint32_t need = (kPps - pos_ % kPps) + kPps;
    if (best_len < need) {
        // Erase-ahead was interrupted (power loss): start at the next sector boundary and erase two sectors
        const uint32_t s = (pos_ / kPps + 1) % sectors();
        pos_ = s * kPps;
        queueErase(s);
        queueErase((s + 1) % sectors());
    }
    return true;
}

// ---------------------------------------------------------------------------
// Writing
// ---------------------------------------------------------------------------
void BackupLog::clearPage() {
    memset(page_.raw, 0xFF, sizeof(page_));
    n_ = 0;
}

void BackupLog::queueErase(uint32_t sector) {
    // Data in that sector is given up now: move the oldest pointer past it
    const uint32_t first = sector * kPps;
    if (usedPages() > 0 && oldest_ / kPps == sector) {
        oldest_ = (first + kPps) % pages_;
        wrapped_ = true;
    }
    if (erase_qn_ < 2) erase_q_[erase_qn_++] = sector;
    pump();
}

void BackupLog::pump() {
    if (!mounted() || chip_erasing_) return;
    if (sector_erasing_) {
        if (flash_->busy()) return;
        sector_erasing_ = false;
    }
    if (erase_qn_ > 0) {
        const uint32_t s = erase_q_[0];
        erase_q_[0] = erase_q_[1];
        --erase_qn_;
        if (flash_->startSectorErase(s)) {
            sector_erasing_ = true;
            return;
        }
        ++write_errors_;
        if (++consecutive_errors_ >= kMaxWriteErrors) failed_ = true;
    }
    if (has_pend_ && !sector_erasing_) {
        has_pend_ = false;
        writeNow(pend_);
    }
}

bool BackupLog::writeNow(const Page& pg) {
    for (int attempt = 0; attempt < 2 && !failed_; ++attempt) {
        const uint32_t p = pos_;
        pos_ = (pos_ + 1) % pages_;
        const bool ok = flash_->programPage(p, pg.raw) &&
                        flash_->read(p * LogFlash::kPageSize, check_.raw, sizeof(check_)) &&
                        memcmp(check_.raw, pg.raw, sizeof(pg)) == 0;
        // Entered a new sector: erase the one after it (the next page waits until that is done)
        if (p % kPps == 0) queueErase((p / kPps + 1) % sectors());
        if (ok) {
            consecutive_errors_ = 0;
            if (pg.f.tr.type == PAGE_HEADER) ++segments_;
            return true;
        }
        ++write_errors_;
        if (++consecutive_errors_ >= kMaxWriteErrors) failed_ = true;
        if (sector_erasing_ || erase_qn_ > 0) {   // cannot retry right now
            pend_ = pg;
            has_pend_ = true;
            return false;
        }
    }
    return false;
}

bool BackupLog::submit(uint8_t type, uint8_t n) {
    page_.f.tr.type = type;
    page_.f.tr.n = n;
    page_.f.tr.crc = crc16(page_.raw, LogFlash::kPageSize - 2);
    pump();
    if (has_pend_) {                 // still waiting for an erase
        ++dropped_pages_;
        return false;
    }
    if (sector_erasing_ || erase_qn_ > 0) {
        pend_ = page_;
        has_pend_ = true;
        return true;
    }
    return writeNow(page_) || has_pend_;
}

bool BackupLog::writeHeader(uint32_t seq0, uint32_t t_us) {
    clearPage();
    hdr_.seq0 = seq0;
    hdr_.t_us = t_us;
    page_.f.hdr = hdr_;
    const bool ok = submit(PAGE_HEADER, 0);
    clearPage();
    return ok;
}

void BackupLog::flushData() {
    if (n_ > 0) {
        DataPage& d = page_.f.data;
        const int last = (n_ - 1) / kSamplesPerBlock;
        d.t_us = block_t_[last];
        for (int b = 0; b < last; ++b) {
            const uint32_t q = (d.t_us - block_t_[b]) / 4;
            d.back_4us[b] = q < kNoBlockTime ? (uint16_t)q : kNoBlockTime;
        }
        submit(PAGE_DATA, (uint8_t)n_);
    }
    clearPage();
}

void BackupLog::startSegment(uint32_t session_id, uint8_t trial_id, uint8_t mode, uint8_t cfg_ver,
                             uint8_t reason, uint8_t vib_level) {
    memset(&hdr_, 0, sizeof(hdr_));
    hdr_.magic = kMagicSegment;
    hdr_.session_id = session_id;
    hdr_.trial_id = trial_id;
    hdr_.mode = mode;
    hdr_.cfg_ver = cfg_ver;
    hdr_.reason = reason;
    hdr_.vib_level = vib_level;
    active_ = true;
    need_header_ = true;
    clearPage();
}

void BackupLog::add(const icd::DataSample* s, uint32_t seq0, uint32_t t_us) {
    if (!active() || busy()) return;
    pump();
    if (need_header_) {
        // Data without a header would be attributed to the previous segment, so retry with the next batch
        if (!writeHeader(seq0, t_us)) return;
        need_header_ = false;
    } else if (seq0 != next_seq_) {
        flushData();   // samples inside a page are consecutive
    }
    if (n_ == 0) page_.f.data.seq0 = seq0;
    static_assert(kSamplesPerBlock % icd::kSamplesPerPkt == 0, "a batch must not straddle blocks");
    for (int i = 0; i < icd::kSamplesPerPkt; ++i) {
        Block& b = page_.f.data.block[n_ / kSamplesPerBlock];
        const int k = n_ % kSamplesPerBlock;
        memcpy(b.g[k], s[i].g, sizeof(b.g[k]));
        if (k % 2 == 0) memcpy(b.a[k / 2], s[i].a, sizeof(b.a[0]));
        b.bits[k] = s[i].bits;
        ++n_;
    }
    block_t_[(n_ - 1) / kSamplesPerBlock] = t_us;
    next_seq_ = seq0 + icd::kSamplesPerPkt;
    if (n_ == kSamplesPerPage) flushData();
}

void BackupLog::endSegment() {
    if (active()) flushData();
    active_ = false;
    need_header_ = false;
    clearPage();
}

// ---------------------------------------------------------------------------
// Erase
// ---------------------------------------------------------------------------
bool BackupLog::startErase(uint32_t now_ms) {
    if (!mounted() || active_ || busy()) return false;
    while (sector_erasing_ && flash_->busy()) {}   // a sector erase takes a few ms
    sector_erasing_ = false;
    erase_qn_ = 0;
    has_pend_ = false;   // only possible with a log that is no longer active
    if (!flash_->startErase()) return false;
    chip_erasing_ = true;
    erase_start_ms_ = now_ms;
    return true;
}

void BackupLog::service(uint32_t now_ms) {
    if (!mounted()) return;
    if (!chip_erasing_) {
        pump();
        return;
    }
    if (flash_->busy()) {
        if (now_ms - erase_start_ms_ < kEraseTimeoutMs) return;
        failed_ = true;
        chip_erasing_ = false;
        return;
    }
    chip_erasing_ = false;
    consecutive_errors_ = 0;
    failed_ = !scan() || pos_ != 0 || oldest_ != 0;   // anything left means the erase did not work
}

// ---------------------------------------------------------------------------
// Dump
// ---------------------------------------------------------------------------
bool BackupLog::dumpBegin(EmitFn emit) {
    if (!mounted() || active_ || busy()) return false;
    dumping_ = true;
    dump_page_ = oldest_;
    dump_left_ = usedPages();
    dump_samples_ = dump_bad_ = dump_seg_ = dump_session_ = 0;
    dump_trial_ = 0;
    static const char kHeader[] = "session_id,trial_id,seq,t_us,gx,gy,gz,ax,ay,az,bits\n";
    emit(kHeader, sizeof(kHeader) - 1);
    // After a wrap the oldest pages may belong to a segment whose header was overwritten
    if (wrapped_) {
        static const char kOrphan[] = "#SEG orphan session_id=0 trial_id=0 mode=255 cfg_ver=0 seq0=0 t_us=0 reason=255\n";
        emit(kOrphan, sizeof(kOrphan) - 1);
    }
    return true;
}

bool BackupLog::dumpStep(EmitFn emit) {
    if (!dumping_) return false;
    char line[128];
    int len;
    if (sector_erasing_ && flash_->busy()) return true;   // erase-ahead from the last trial
    if (dump_left_ == 0) {
        len = snprintf(line, sizeof(line), "#STAT segments=%lu samples=%lu bad_pages=%lu\n#END\n",
                       (unsigned long)dump_seg_, (unsigned long)dump_samples_, (unsigned long)dump_bad_);
        emit(line, len);
        dumping_ = false;
        return false;
    }

    const uint32_t p = dump_page_;
    dump_page_ = (dump_page_ + 1) % pages_;
    --dump_left_;
    const bool ok = flash_->read(p * LogFlash::kPageSize, check_.raw, sizeof(check_)) && crcOk(check_);
    const Trailer tr = check_.f.tr;
    if (!ok && isBlank(check_)) return true;   // page skipped after a write error
    if (ok && tr.type == PAGE_HEADER && check_.f.hdr.magic == kMagicSegment) {
        const SegmentHeader h = check_.f.hdr;
        dump_session_ = h.session_id;
        dump_trial_ = h.trial_id;
        len = snprintf(line, sizeof(line),
                       "#SEG %lu session_id=%lu trial_id=%u mode=%u cfg_ver=%u seq0=%lu t_us=%lu reason=%u vib=%u\n",
                       (unsigned long)dump_seg_++, (unsigned long)h.session_id, h.trial_id, h.mode, h.cfg_ver,
                       (unsigned long)h.seq0, (unsigned long)h.t_us, h.reason, h.vib_level);
        emit(line, len);
        return true;
    }
    if (!ok || tr.type != PAGE_DATA || tr.n == 0 || tr.n > kSamplesPerPage) {
        ++dump_bad_;
        len = snprintf(line, sizeof(line), "#BAD page=%lu\n", (unsigned long)p);
        emit(line, len);
        return true;
    }

    for (int i = 0; i < tr.n; ++i) {
        const DataPage& d = check_.f.data;
        const int bi = i / kSamplesPerBlock;
        const Block& b = d.block[bi];
        const int k = i % kSamplesPerBlock;
        len = snprintf(line, sizeof(line), "%lu,%u,%lu,", (unsigned long)dump_session_, dump_trial_,
                       (unsigned long)(d.seq0 + i));
        // As in the BLE CSV, only the sample that t_us belongs to carries it
        uint32_t t = d.t_us;
        bool has_t = (i == tr.n - 1);
        if (!has_t && k == kSamplesPerBlock - 1 && d.back_4us[bi] != kNoBlockTime) {
            t -= 4u * d.back_4us[bi];
            has_t = true;
        }
        if (has_t) len += snprintf(line + len, sizeof(line) - len, "%lu", (unsigned long)t);
        len += snprintf(line + len, sizeof(line) - len, ",%d,%d,%d,", b.g[k][0], b.g[k][1], b.g[k][2]);
        if (k % 2 == 0)
            len += snprintf(line + len, sizeof(line) - len, "%d,%d,%d", b.a[k / 2][0], b.a[k / 2][1], b.a[k / 2][2]);
        else
            len += snprintf(line + len, sizeof(line) - len, ",,");
        len += snprintf(line + len, sizeof(line) - len, ",%u\n", b.bits[k]);
        emit(line, len);
        ++dump_samples_;
    }
    return true;
}
