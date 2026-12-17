#include "sim.h"
#include <math.h>
#include "config.h"
#include "tremor_gate.h"

bool SimGen::set(float f_hz, float rms_dps, uint32_t on_n, uint32_t off_n, uint32_t seq_start) {
    if (!(rms_dps >= 0.0f && rms_dps <= 300.0f)) return false;
    if (rms_dps == 0.0f) {
        active_ = false;
        return true;
    }
    if (!(f_hz >= 1.0f && f_hz <= 20.0f) || (off_n > 0 && on_n == 0)) return false;
    f_ = f_hz;
    rms_ = rms_dps;
    on_n_ = on_n;
    off_n_ = off_n;
    seq0_ = seq_start;
    active_ = true;
    was_on_ = false;
    wait_gate_on_ = wait_motor_on_ = wait_gate_off_ = wait_motor_off_ = false;
    onsets_ = missed_ = 0;
    n_gate_on_ = n_motor_on_ = n_gate_off_ = n_motor_off_ = 0;
    return true;
}

bool SimGen::tremorAt(uint32_t seq) const {
    if (!active_ || (int32_t)(seq - seq0_) < 0) return false;
    if (off_n_ == 0) return true;
    return (seq - seq0_) % (on_n_ + off_n_) < on_n_;
}

void SimGen::addTo(int16_t g[3], uint32_t seq) const {
    if (!tremorAt(seq)) return;
    // Per axis: peak = sqrt(2) * rms / sqrt(3)
    const float peak_lsb = rms_ * 0.8164966f / kGyroDpsPerLsb;
    const float v = peak_lsb * sinf(6.2831853f * f_ * (float)(seq - seq0_) / kFsHz);
    for (int k = 0; k < 3; ++k) {
        float x = g[k] + v;
        if (x > 32767.0f) x = 32767.0f;
        if (x < -32768.0f) x = -32768.0f;
        g[k] = (int16_t)lroundf(x);
    }
}

void SimGen::observe(uint32_t seq, uint8_t bits, uint32_t t_sample_us, uint32_t t_now_us) {
    if (!active_) return;
    const bool on = tremorAt(seq);
    const bool gate = bits & GateBit::GATE_ON;
    const bool vib = bits & GateBit::VIB_ON;
    if (on && !was_on_) {
        if (wait_gate_on_) ++missed_;   // the previous burst never turned the gate on
        ++onsets_;
        onset_seq_ = seq;
        onset_t_ = t_sample_us;
        wait_gate_on_ = wait_motor_on_ = true;
        wait_gate_off_ = wait_motor_off_ = false;
    } else if (!on && was_on_) {
        end_seq_ = seq;
        end_t_ = t_sample_us;
        wait_gate_off_ = wait_motor_off_ = true;
        if (wait_gate_on_) {
            ++missed_;
            wait_gate_on_ = false;
        }
        wait_motor_on_ = false;
    }
    was_on_ = on;

    if (wait_gate_on_ && gate) {
        push(gate_on_, &n_gate_on_, (seq - onset_seq_) / kFsHz);
        wait_gate_on_ = false;
    }
    if (wait_motor_on_ && vib) {
        push(motor_on_, &n_motor_on_, (t_now_us - onset_t_) * 1e-6f);
        wait_motor_on_ = false;
    }
    if (wait_gate_off_ && !gate) {
        push(gate_off_, &n_gate_off_, (seq - end_seq_) / kFsHz);
        wait_gate_off_ = false;
    }
    if (wait_motor_off_ && !vib) {
        push(motor_off_, &n_motor_off_, (t_now_us - end_t_) * 1e-6f);
        wait_motor_off_ = false;
    }
}

SimGen::Stat SimGen::stat(const float* v, int n) {
    Stat s = {n, 0, 0, 0};
    if (n == 0) return s;
    float t[kMaxStats];
    for (int i = 0; i < n; ++i) t[i] = v[i];
    for (int i = 1; i < n; ++i)   // insertion sort, n ≤ 64
        for (int j = i; j > 0 && t[j - 1] > t[j]; --j) {
            const float x = t[j];
            t[j] = t[j - 1];
            t[j - 1] = x;
        }
    s.p50 = t[(n - 1) / 2];
    s.p95 = t[(int)(0.95f * (n - 1) + 0.5f)];
    s.max = t[n - 1];
    return s;
}
