#include "qspi_flash.h"
#include <Arduino.h>
#include <nrfx_qspi.h>
#include "timebase.h"

static constexpr uint32_t kFlashBytes    = 2u * 1024 * 1024;
static constexpr uint8_t  kCapacityCode  = 0x15;    // JEDEC capacity byte, 2^21 B
static constexpr uint32_t kXferTimeoutUs = 20000;
static constexpr uint32_t kProgTimeoutUs = 20000;

static constexpr uint8_t kOpReadStatus = 0x05;
static constexpr uint8_t kOpReadId     = 0x9F;
static constexpr uint8_t kOpWakeUp     = 0xAB;
static constexpr uint8_t kOpChipErase  = 0x60;
static constexpr uint8_t kOpSectorErase = 0x20;
static constexpr uint8_t kStatusWip    = 0x01;

static bool instr(uint8_t opcode, nrf_qspi_cinstr_len_t len, void* rx, bool wren, const void* tx = nullptr) {
    nrf_qspi_cinstr_conf_t c = {};
    c.opcode = opcode;
    c.length = len;
    c.io2_level = true;
    c.io3_level = true;
    c.wipwait = false;
    c.wren = wren;
    return nrfx_qspi_cinstr_xfer(&c, tx, rx) == NRFX_SUCCESS;
}

// nrfx_qspi_read/write wait for READY without a timeout, so the tasks are started here instead
static bool runTask(nrf_qspi_task_t task) {
    nrf_qspi_event_clear(NRF_QSPI, NRF_QSPI_EVENT_READY);
    nrf_qspi_task_trigger(NRF_QSPI, task);
    const uint32_t t0 = timebase_us();
    while (!nrf_qspi_event_check(NRF_QSPI, NRF_QSPI_EVENT_READY)) {
        if (timebase_us() - t0 > kXferTimeoutUs) return false;
    }
    nrf_qspi_event_clear(NRF_QSPI, NRF_QSPI_EVENT_READY);
    return true;
}

bool QspiFlash::begin() {
    pinMode(PIN_QSPI_IO2, OUTPUT);
    digitalWrite(PIN_QSPI_IO2, HIGH);
    pinMode(PIN_QSPI_IO3, OUTPUT);
    digitalWrite(PIN_QSPI_IO3, HIGH);

    nrfx_qspi_config_t cfg = {};
    cfg.pins.sck_pin = (uint8_t)g_ADigitalPinMap[PIN_QSPI_SCK];
    cfg.pins.csn_pin = (uint8_t)g_ADigitalPinMap[PIN_QSPI_CS];
    cfg.pins.io0_pin = (uint8_t)g_ADigitalPinMap[PIN_QSPI_IO0];
    cfg.pins.io1_pin = (uint8_t)g_ADigitalPinMap[PIN_QSPI_IO1];
    cfg.pins.io2_pin = NRF_QSPI_PIN_NOT_CONNECTED;
    cfg.pins.io3_pin = NRF_QSPI_PIN_NOT_CONNECTED;
    cfg.prot_if.readoc = NRF_QSPI_READOC_FASTREAD;
    cfg.prot_if.writeoc = NRF_QSPI_WRITEOC_PP;
    cfg.prot_if.addrmode = NRF_QSPI_ADDRMODE_24BIT;
    cfg.prot_if.dpmconfig = false;
    cfg.phy_if.sck_delay = 10;
    cfg.phy_if.dpmen = false;
    cfg.phy_if.spi_mode = NRF_QSPI_MODE_0;
    cfg.phy_if.sck_freq = NRF_QSPI_FREQ_32MDIV2;   // 16 MHz
    cfg.irq_priority = 7;

    // No handler: this driver polls
    bool ok = nrfx_qspi_init(&cfg, nullptr, nullptr) == NRFX_SUCCESS;
    if (ok) {
        instr(kOpWakeUp, NRF_QSPI_CINSTR_LEN_1B, nullptr, false);   // in case it is in deep power-down
        delayMicroseconds(50);
        uint8_t id[4] = {};
        ok = !busy() && instr(kOpReadId, NRF_QSPI_CINSTR_LEN_4B, id, false);
        jedec_ = ((uint32_t)id[0] << 16) | ((uint32_t)id[1] << 8) | id[2];
        ok = ok && id[0] != 0x00 && id[0] != 0xFF && id[2] == kCapacityCode;
    }
    if (!ok) nrfx_qspi_uninit();
    return ok;
}

uint32_t QspiFlash::pageCount() const { return kFlashBytes / kPageSize; }

bool QspiFlash::busy() {
    uint8_t st[4] = {0xFF};
    if (!instr(kOpReadStatus, NRF_QSPI_CINSTR_LEN_2B, st, false)) return true;
    const bool wip = (st[0] & kStatusWip) != 0;
    if (sector_erasing_ && !wip) {
        sector_erasing_ = false;
        const uint32_t dt = timebase_us() - erase_t0_;
        if (dt > max_erase_us_) max_erase_us_ = dt;
    }
    return wip;
}

bool QspiFlash::read(uint32_t addr, void* buf, uint32_t len) {
    nrf_qspi_read_buffer_set(NRF_QSPI, buf, len, addr);
    return runTask(NRF_QSPI_TASK_READSTART);
}

bool QspiFlash::programPage(uint32_t page, const void* buf) {
    const uint32_t t0 = timebase_us();
    nrf_qspi_write_buffer_set(NRF_QSPI, buf, kPageSize, page * kPageSize);
    bool ok = runTask(NRF_QSPI_TASK_WRITESTART);
    // READY means the data was sent; the chip is still programming
    while (ok && busy()) {
        if (timebase_us() - t0 > kProgTimeoutUs) ok = false;
    }
    const uint32_t dt = timebase_us() - t0;
    if (dt > max_write_us_) max_write_us_ = dt;
    return ok;
}

// Sent as a custom instruction (opcode + 24-bit address) so that it returns as soon as the command is out;
// busy() shows when the erase is done.
bool QspiFlash::startSectorErase(uint32_t sector) {
    const uint32_t a = sector * kPagesPerSector * kPageSize;
    const uint8_t tx[3] = {(uint8_t)(a >> 16), (uint8_t)(a >> 8), (uint8_t)a};
    erase_t0_ = timebase_us();
    sector_erasing_ = instr(kOpSectorErase, NRF_QSPI_CINSTR_LEN_4B, nullptr, true, tx);
    return sector_erasing_;
}

bool QspiFlash::startErase() {
    return instr(kOpChipErase, NRF_QSPI_CINSTR_LEN_1B, nullptr, true);
}
