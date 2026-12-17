#include "battery.h"
#include <Arduino.h>

static constexpr uint32_t kBatteryPeriodMs = 2000;
static constexpr uint8_t  kPinChargeStatus = 23;   // D23 = P0.17 (~CHG), not named in variant.h
static constexpr int      kSamples = 8;
// Full scale 1.8 V (internal 0.6 V reference, gain 1/3), 12 bit. Divider (1000 k + 510 k) / 510 k.
static constexpr float    kMvPerCount = 1800.0f / 4096.0f * (1000.0f + 510.0f) / 510.0f;
static constexpr float    kSmooth = 0.25f;   // the motor pulls the voltage down while it runs; smooth it out

static float    mv_f = 0.0f;
static uint32_t last_ms = 0;
static bool     have = false;

uint8_t Battery_PercentFromMv(uint16_t mv) {
    static const uint16_t kMv[]  = {3300, 3500, 3600, 3650, 3700, 3750, 3800, 3900, 4000, 4100, 4200};
    static const uint8_t  kPct[] = {   0,    3,    6,   12,   22,   35,   45,   62,   78,   90,  100};
    constexpr int n = sizeof(kMv) / sizeof(kMv[0]);
    if (mv <= kMv[0]) return 0;
    if (mv >= kMv[n - 1]) return 100;
    int i = 1;
    while (mv > kMv[i]) ++i;
    return (uint8_t)(kPct[i - 1] + (uint32_t)(kPct[i] - kPct[i - 1]) * (mv - kMv[i - 1]) / (kMv[i] - kMv[i - 1]));
}

void Battery_Init() {
    pinMode(VBAT_ENABLE, OUTPUT);
    digitalWrite(VBAT_ENABLE, LOW);
    pinMode(kPinChargeStatus, INPUT_PULLUP);
    analogReference(AR_INTERNAL_1_8);
    analogReadResolution(12);
    analogSampleTime(40);   // the divider is ~340 kΩ: the default 3 µs is too short to charge the ADC
    last_ms = millis() - kBatteryPeriodMs;
}

void Battery_Update(uint32_t now_ms) {
    if (now_ms - last_ms < kBatteryPeriodMs) return;
    last_ms = now_ms;
    uint32_t sum = 0;
    for (int i = 0; i < kSamples; ++i) sum += analogRead(PIN_VBAT);
    const float mv = (float)sum / kSamples * kMvPerCount;
    mv_f = have ? mv_f + kSmooth * (mv - mv_f) : mv;
    have = true;
}

uint16_t Battery_mV() { return have ? (uint16_t)(mv_f + 0.5f) : 0; }
uint8_t  Battery_Percent() { return Battery_PercentFromMv(Battery_mV()); }
bool     Battery_Charging() { return digitalRead(kPinChargeStatus) == LOW; }
