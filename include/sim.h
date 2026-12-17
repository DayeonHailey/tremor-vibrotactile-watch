#ifndef SIM_H
#define SIM_H

// Tremor simulation for bench tests (build env "sim" only, -DSIM_MODE; never in the experiment firmware).
// Adds a synthetic tremor to the real gyro samples before the gate, so everything downstream (gate, motor,
// BLE Data, backup log) runs as in use and the PC sees the simulated signal. On a still watch the real sensor
// noise stays under it; worn on the wrist, real movement is mixed in.
//
// Signal: sine of frequency f, RMS amplitude `rms` (deg/s) along the unit vector (1,1,1)/sqrt(3).
// Bursts: on_n samples on, off_n samples off, repeated (off_n = 0: on continuously). Timing is by seq, so the
// onset sample is known exactly and latencies are measured on the watch:
//   gate   : onset sample → first sample with GATE_ON            (sample count / fs, as test_gate T2)
//   motor  : onset sample time → motor command actually written   (real time, includes FIFO batching)
//   release: end sample → GATE_ON off, and → motor off
// Platform-independent so it can be host-tested.

#include <stdint.h>

class SimGen {
  public:
    static constexpr int kMaxStats = 64;

    // f_hz 1–20, rms 0–300 deg/s; rms 0 turns it off. Starts at seq_start. Clears the statistics.
    bool set(float f_hz, float rms_dps, uint32_t on_n, uint32_t off_n, uint32_t seq_start);
    void off() { active_ = false; }
    bool active() const { return active_; }
    bool tremorAt(uint32_t seq) const;      // is the tremor on at this sample
    void addTo(int16_t g[3], uint32_t seq) const;   // raw gyro LSB (17.5 mdps), saturating

    // Called for every processed sample, after the gate and the motor decision.
    // t_sample_us: time of the sample; t_now_us: when it was processed (motor command time).
    void observe(uint32_t seq, uint8_t bits, uint32_t t_sample_us, uint32_t t_now_us);

    struct Stat {
        int n;
        float p50, p95, max;   // seconds
    };
    Stat gateOn() const { return stat(gate_on_, n_gate_on_); }
    Stat motorOn() const { return stat(motor_on_, n_motor_on_); }
    Stat gateOff() const { return stat(gate_off_, n_gate_off_); }
    Stat motorOff() const { return stat(motor_off_, n_motor_off_); }
    int  onsets() const { return onsets_; }
    int  missed() const { return missed_; }   // bursts that ended without GATE_ON
    float f() const { return f_; }
    float rms() const { return rms_; }

  private:
    static Stat stat(const float* v, int n);
    static void push(float* v, int* n, float x) {
        if (*n < kMaxStats) v[(*n)++] = x;
    }

    bool     active_ = false;
    float    f_ = 0, rms_ = 0;
    uint32_t on_n_ = 0, off_n_ = 0, seq0_ = 0;

    bool     was_on_ = false;
    uint32_t onset_seq_ = 0, onset_t_ = 0, end_seq_ = 0, end_t_ = 0;
    bool     wait_gate_on_ = false, wait_motor_on_ = false, wait_gate_off_ = false, wait_motor_off_ = false;
    int      onsets_ = 0, missed_ = 0;

    float gate_on_[kMaxStats], motor_on_[kMaxStats], gate_off_[kMaxStats], motor_off_[kMaxStats];
    int   n_gate_on_ = 0, n_motor_on_ = 0, n_gate_off_ = 0, n_motor_off_ = 0;
};

#endif
