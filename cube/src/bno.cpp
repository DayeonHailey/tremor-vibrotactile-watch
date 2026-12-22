#include "bno.h"
#include <Arduino.h>
#include <Wire.h>
#include <string.h>

static constexpr uint8_t kAddr = 0x28;
static constexpr uint8_t kChipId = 0xA0;
enum Reg : uint8_t { R_ID = 0x00, R_GYRO = 0x14, R_CALIB = 0x35, R_OPR = 0x3D, 
                     R_TRIG = 0x3F, R_OFFSETS = 0x55 };
static constexpr uint8_t kNdof = 0x0C;
static constexpr uint8_t kMaxBad = 30;            // 0.3 s of invalid data → restart
static constexpr uint32_t kFusionStartMs = 2000;  // the outputs stay zero for a while after entering NDOF
static constexpr uint32_t kStartTimeoutMs = 2000;

bool Bno::wr(uint8_t reg, const uint8_t* d, uint8_t n) {
    Wire.beginTransmission(kAddr);
    Wire.write(reg);
    Wire.write(d, n);
    if (Wire.endTransmission() == 0) return true;
    if (i2c_errors_ < 0xFFFF) ++i2c_errors_;
    return false;
}

bool Bno::rd(uint8_t reg, uint8_t* d, uint8_t n) {
    Wire.beginTransmission(kAddr);
    Wire.write(reg);
    if (Wire.endTransmission() == 0 && Wire.requestFrom(kAddr, n) == n) {
        for (uint8_t i = 0; i < n; ++i) d[i] = (uint8_t)Wire.read();
        return true;
    }
    if (i2c_errors_ < 0xFFFF) ++i2c_errors_;
    return false;
}

// → true when the mode is active; otherwise writes it and looks again after the switching time (≤ 19 ms)
bool Bno::setMode(uint8_t mode) {
    uint8_t m;
    if (rd(R_OPR, &m, 1) && (m & 0x0F) == mode) return true;
    wr(R_OPR, mode);
    next_ms_ = now_ + 30;
    return false;
}

void Bno::begin(const Offsets* stored) {
    have_ = stored != nullptr;
    if (have_) stored_ = *stored;
    now_ = millis();
    restart(false);
}

void Bno::restart(bool fault) {
    if (fault && restarts_ < 0xFFFF) ++restarts_;
    fault_ = fault;
    bad_ = 0;
    memset(cal_, 0, sizeof cal_);
    state_ms_ = now_;
    go(RESET, 0);
}

void Bno::startCalibration()  { calibrating_ = true;  restart(false); }
void Bno::cancelCalibration() { if (calibrating_) { calibrating_ = false; restart(false); } }

bool Bno::takeNewOffsets(Offsets* out) {
    if (!fresh_) return false;
    fresh_ = false;
    *out = new_;
    return true;
}

bool Bno::tick(uint32_t now_ms, Sample* s) {
    now_ = now_ms;
    memset(s->euler, 0, sizeof s->euler);
    memset(s->quat, 0, sizeof s->quat);
    memset(s->accel, 0, sizeof s->accel);
    memset(s->gyro, 0, sizeof s->gyro);
    if (st_ != RUN) {
        if (now_ - state_ms_ > kStartTimeoutMs) { restart(true); return false; }
        if ((int32_t)(now_ - next_ms_) < 0) return false;
    }

    uint8_t b[26];
    switch (st_) {
        case RESET:   wr(R_TRIG, 0x20); go(WAIT_ID, 650); return false;   // no ACK while it resets
        case WAIT_ID: if (rd(R_ID, b, 1) && b[0] == kChipId) go(CONFIG, 0); else next_ms_ = now_ + 20; return false;
        // The sensor acknowledges a mode write but may ignore it, so every mode change is read back and repeated
        case CONFIG:  if (setMode(0x00)) go(XTAL, 0); return false;
        case XTAL:    if (wr(R_TRIG, 0x80)) go(OFFSETS, 20); return false;
        case OFFSETS:
            if (calibrating_ || !have_) { go(NDOF, 0); return false; }
            if (rd(R_OFFSETS, b, sizeof stored_.b) && memcmp(b, stored_.b, sizeof stored_.b) == 0) { go(NDOF, 0); return false; }
            wr(R_OFFSETS, stored_.b, sizeof stored_.b);
            next_ms_ = now_ + 20;
            return false;
        case NDOF:
            if (setMode(kNdof)) { st_ = RUN; bad_ = 0; got_ = false; cal_ms_ = run_ms_ = now_; }
            return false;

        // calibration finished: the offsets can only be read in CONFIG mode
        case RD_CONFIG: if (setMode(0x00)) go(RD_OFFSETS, 0); return false;
        case RD_OFFSETS:
            if (!rd(R_OFFSETS, new_.b, sizeof new_.b)) return false;
            stored_ = new_;
            have_ = fresh_ = true;
            calibrating_ = false;
            go(NDOF, 0);
            return false;
        case RUN: break;
    }

    // Gyro 0x14–19, Euler 0x1A–1F, quaternion 0x20–27, linear acceleration 0x28–2D in one burst (one consistent fusion output)
    bool ok = rd(R_GYRO, b, 26);
    if (ok) {
        memcpy(s->gyro, b, 6);
        memcpy(s->euler, b + 6, 6);
        memcpy(s->quat, b + 12, 8);
        memcpy(s->accel, b + 20, 6);
        float n = 0;
        for (int i = 0; i < 4; ++i) n += (float)s->quat[i] * s->quat[i];
        ok = n > 0.9f * 16384.0f * 16384.0f && n < 1.1f * 16384.0f * 16384.0f;   // all zero outside fusion mode
    }
    if (ok) { bad_ = 0; got_ = true; fault_ = false; }
    else if (got_ ? ++bad_ >= kMaxBad : now_ - run_ms_ >= kFusionStartMs) { restart(true); return false; }

    if (now_ - cal_ms_ >= 200) {
        cal_ms_ = now_;
        uint8_t c;
        if (rd(R_CALIB, &c, 1)) {
            for (int i = 0; i < 4; ++i) cal_[i] = (c >> (6 - 2 * i)) & 3;
            if (calibrating_ && c == 0xFF) { state_ms_ = now_; go(RD_CONFIG, 0); }
        }
    }
    return ok;
}
