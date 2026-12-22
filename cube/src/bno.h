// BNO055 (NDOF fusion) without blocking: tick() runs every 10 ms and does at most one register transfer.
// It restarts the sensor and restores the stored offsets when the sensor stops answering or leaves fusion mode.
#pragma once
#include <stdint.h>
#include "protocol.h"

struct Offsets { uint8_t b[22]; };

class Bno {
public:
    void begin(const Offsets* stored);           // stored = nullptr: no offsets
    // Reads orientation and acceleration into s (zero when not running). → true = valid
    bool tick(uint32_t now_ms, Sample* s);

    void startCalibration();                     // clears the sensor's offsets
    void cancelCalibration();                    // back to the stored offsets
    bool calibrating() const { return calibrating_; }
    // Finished calibration (all four = 3): offsets to be saved. Returns true once.
    bool takeNewOffsets(Offsets* out);

    ImuState state() const { return st_ == RUN && got_ ? IMU_RUNNING : (fault_ ? IMU_FAULT : IMU_STARTING); }
    const uint8_t* cal() const { return cal_; }
    uint16_t restarts() const { return restarts_; }
    uint16_t i2cErrors() const { return i2c_errors_; }

private:
    enum St : uint8_t { RESET, WAIT_ID, CONFIG, XTAL, OFFSETS, NDOF, RUN, RD_CONFIG, RD_OFFSETS };
    bool wr(uint8_t reg, const uint8_t* d, uint8_t n);
    bool wr(uint8_t reg, uint8_t v) { return wr(reg, &v, 1); }
    bool rd(uint8_t reg, uint8_t* d, uint8_t n);
    bool setMode(uint8_t mode);
    void go(St s, uint32_t wait_ms) { st_ = s; next_ms_ = now_ + wait_ms; }
    void restart(bool fault);

    St st_ = RESET;
    uint32_t now_ = 0, next_ms_ = 0, state_ms_ = 0, cal_ms_ = 0, run_ms_ = 0;
    uint8_t bad_ = 0;                 // consecutive invalid reads
    uint8_t cal_[4] = {0, 0, 0, 0};
    bool calibrating_ = false, have_ = false, fresh_ = false, fault_ = false;
    bool got_ = false;                // valid data since NDOF was entered
    Offsets stored_{}, new_{};
    uint16_t restarts_ = 0, i2c_errors_ = 0;
};
