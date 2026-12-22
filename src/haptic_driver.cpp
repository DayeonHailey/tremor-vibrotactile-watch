#include "haptic_driver.h"
#include <Arduino.h>
#include <Wire.h>
#include "config.h"

// --- DRV2605L register map ---
#define REG_STATUS          0x00   // bits 7:5 DEVICE_ID
#define REG_MODE            0x01
#define REG_RTPIN           0x02
#define REG_LIBSEL          0x03
#define REG_OD_CLAMP        0x17   // drive voltage limit
#define REG_FEEDBACK        0x1A   // bit7 N_ERM_LRA
#define REG_CONTROL3        0x1D
#define REG_OL_LRA_PERIOD   0x20   // open-loop LRA drive period (0x22 is read-only, so not written)

#define MODE_RTP            0x05
#define MODE_STANDBY_RTP    0x45   // bit6 STANDBY + keep RTP mode

// OL_LRA_PERIOD: period = value × 98.46 us
#define CALC_LRA_PERIOD(hz) (uint8_t)(1.0f / ((hz) * 0.00009846f))

// Drive voltage limit 1.8 V. OD_CLAMP conversion 21.96 mV/LSB (§13-4, to be confirmed against the datasheet)
// → 1800 / 21.96 = 81.97 ≈ 82 (0x52, 1.80 V)
constexpr float   kVoltageLimitV = 1.8f;
constexpr uint8_t kOdClamp = (uint8_t)(kVoltageLimitV * 1000.0f / 21.96f + 0.5f);

enum class DrvState : uint8_t { STANDBY, ACTIVE, BRAKING };

static DrvState state = DrvState::STANDBY;
static uint32_t brake_start_ms = 0;

static uint16_t i2c_errors = 0;
static bool     ok_ = false;   // configured and answering; Haptic_Drive does nothing otherwise
static uint8_t  level_ = kVibLevelDefault;   // RTP level used when the motor turns on

static bool writeRegister8(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(kDrv2605Addr);
    Wire.write(reg);
    Wire.write(val);
    const bool ok = Wire.endTransmission() == 0;
    if (!ok && i2c_errors < 0xFFFF) ++i2c_errors;
    return ok;
}

static bool readRegister8(uint8_t reg, uint8_t* val) {
    Wire.beginTransmission(kDrv2605Addr);
    Wire.write(reg);
    bool ok = Wire.endTransmission(false) == 0 && Wire.requestFrom(kDrv2605Addr, (uint8_t)1) == 1;
    if (ok) *val = (uint8_t)Wire.read();
    if (!ok && i2c_errors < 0xFFFF) ++i2c_errors;
    return ok;
}

uint16_t Haptic_I2cErrors() { return i2c_errors; }

static bool answers() {
    uint8_t st = 0;
    if (!readRegister8(REG_STATUS, &st)) return false;
    const uint8_t id = st >> 5;
    return id == 7 || id == 3;   // DRV2605L / DRV2605
}

// The DRV2605L is powered straight from the battery (BAT_D). If it resets on its own (e.g. a supply dip
// while the motor runs) it still answers with its ID but is back in ERM mode without the voltage limit, so
// the configuration is checked too.
bool Haptic_Check() {
    uint8_t fb = 0;
    ok_ = answers() && readRegister8(REG_FEEDBACK, &fb) && (fb & 0x80);
    if (!ok_) state = DrvState::STANDBY;
    return ok_;
}

bool Haptic_Init() {
    static bool pins_done = false;
    if (!pins_done) {
        pins_done = true;
        pinMode(DRV_EN_PIN, OUTPUT);
        digitalWrite(DRV_EN_PIN, HIGH);
        delay(10);
        Wire.begin();
        delay(10);    // wait for IC boot
    }
    ok_ = false;
    state = DrvState::STANDBY;
    if (!answers()) return false;

    bool ok = writeRegister8(REG_MODE, 0x00);                 // exit standby
    ok = ok && writeRegister8(REG_FEEDBACK, 0x80 | 0x06);     // LRA mode
    ok = ok && writeRegister8(REG_LIBSEL, 0x06);              // LRA library
    ok = ok && writeRegister8(REG_CONTROL3, 0x01);            // LRA_OPEN_LOOP, RTP signed
    ok = ok && writeRegister8(REG_OD_CLAMP, kOdClamp);
    ok = ok && writeRegister8(REG_OL_LRA_PERIOD, CALC_LRA_PERIOD(170));
    ok = ok && writeRegister8(REG_MODE, MODE_RTP);
    ok = ok && writeRegister8(REG_RTPIN, 0x00);
    ok = ok && writeRegister8(REG_MODE, MODE_STANDBY_RTP);
    ok_ = ok;
    return ok;
}

// The state changes only when the write succeeded, so VIB_ON reports what the chip was told.
// A failed write is retried with the next sample until Haptic_Check notices the chip is gone.
void Haptic_Drive(bool on) {
    if (!ok_) return;
    if (on) {
        if (state == DrvState::ACTIVE) return;
        if (state == DrvState::STANDBY && !writeRegister8(REG_MODE, MODE_RTP)) return;
        if (!writeRegister8(REG_RTPIN, level_)) return;
        state = DrvState::ACTIVE;
        return;
    }

    if (state == DrvState::ACTIVE) {
        if (!writeRegister8(REG_RTPIN, 0x00)) return;   // start braking
        brake_start_ms = millis();
        state = DrvState::BRAKING;
    } else if (state == DrvState::BRAKING && millis() - brake_start_ms >= kBrakeMs) {
        if (writeRegister8(REG_MODE, MODE_STANDBY_RTP)) state = DrvState::STANDBY;
    }
}

void Haptic_SetLevel(uint8_t level) {
    if (level > kVibLevelMax) level = kVibLevelMax;
    if (level == level_) return;
    if (ok_ && state == DrvState::ACTIVE && !writeRegister8(REG_RTPIN, level)) return;   // retried next call
    level_ = level;
}

bool Haptic_IsActive() {
    return state == DrvState::ACTIVE;
}
