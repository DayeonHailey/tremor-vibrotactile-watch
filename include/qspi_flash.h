#ifndef QSPI_FLASH_H
#define QSPI_FLASH_H

// On-board QSPI flash of the XIAO nRF52840 Sense (P25Q16H, 2 MB) for the backup log (BLE_SPEC §10).
// Uses single-line SPI opcodes (0x0B / 0x02): the log needs about 1 KB/s, and this avoids having to set the
// chip's quad-enable bit. IO2 (WP#) and IO3 (HOLD#) are held HIGH as GPIOs.
// Every wait has a timeout, so a dead chip cannot stop loop() (and with it the motor control).

#include "backup_log.h"

class QspiFlash : public LogFlash {
  public:
    // false if the chip does not answer, has another capacity, or is still finishing an erase that was
    // running before a reset. May be called again.
    bool begin();

    uint32_t pageCount() const override;
    bool read(uint32_t addr, void* buf, uint32_t len) override;
    bool programPage(uint32_t page, const void* buf) override;
    bool startErase() override;
    bool startSectorErase(uint32_t sector) override;
    bool busy() override;

    uint32_t jedecId() const { return jedec_; }        // 0xMMTTCC
    uint32_t maxWriteUs() const { return max_write_us_; }   // longest programPage (B9)
    uint32_t maxSectorEraseUs() const { return max_erase_us_; }   // longest sector erase seen by busy()

  private:
    uint32_t jedec_ = 0;
    uint32_t max_write_us_ = 0;
    uint32_t max_erase_us_ = 0;
    uint32_t erase_t0_ = 0;
    bool     sector_erasing_ = false;
};

#endif
