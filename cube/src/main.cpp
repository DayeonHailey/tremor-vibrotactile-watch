// Cube firmware for the tremor experiment PC (pc/). Based on cube/original/*.ino (same pins and sensors).
//
// sampler task (100 Hz, scheduled by the 32.768 kHz crystal): IMU + pressure + battery → send queue
// loop():       send queue → BLE, status 1 Hz, commands, saving the calibration
#include <Arduino.h>
#include <Wire.h>
#include <bluefruit.h>
#include <string.h>
#include "bno.h"
#include "calib_store.h"
#include "protocol.h"

#ifndef CUBE_NO
#define CUBE_NO 1
#endif

// The button at P0.20 is not used: a press while gripping the cube would erase its calibration. Start it in the GUI.
static constexpr uint8_t kPinLed1 = 11, kPinLed2 = 7;              // on while any pressure sensor is pressed
static constexpr uint8_t kPinReset = 21;
static constexpr uint8_t kPinPressure[6] = {A2, A3, A4, A1, A5, A6};   // original order: pressure1 = A2 …
static constexpr uint8_t kPinBattery = A0;                         // through 39k / 100k
static constexpr uint16_t kLedThreshold = 350 * 4;                 // original: 350 of 10 bit
static constexpr float kBatteryMvPerLsb = 3600.0f / 4096.0f * 139.0f / 100.0f;
static constexpr uint32_t kWdtTimeoutS = 8;

// ---------------------------------------------------------------- clock and 100 Hz schedule: RTC2
static TaskHandle_t sampler_task;
static uint32_t clk_last;
static uint64_t clk_ticks;

static uint64_t ticks() {   // called at least every 512 s (sampler: 100 Hz), so the 24-bit counter never laps
    taskENTER_CRITICAL();
    const uint32_t c = NRF_RTC2->COUNTER;
    clk_ticks += (c - clk_last) & 0xFFFFFF;
    clk_last = c;
    const uint64_t t = clk_ticks;
    taskEXIT_CRITICAL();
    return t;
}
static uint32_t clockUs() { return (uint32_t)(ticks() * 15625 / 512); }

extern "C" void RTC2_IRQHandler(void) {
    NRF_RTC2->EVENTS_COMPARE[0] = 0;
    (void)NRF_RTC2->EVENTS_COMPARE[0];
    BaseType_t w = pdFALSE;
    vTaskNotifyGiveFromISR(sampler_task, &w);
    portYIELD_FROM_ISR(w);
}

static void clockStart() {
    NRF_RTC2->PRESCALER = 0;
    NRF_RTC2->TASKS_CLEAR = 1;
    NRF_RTC2->INTENSET = RTC_INTENSET_COMPARE0_Msk;
    NVIC_SetPriority(RTC2_IRQn, 6);
    NVIC_EnableIRQ(RTC2_IRQn);
    NRF_RTC2->TASKS_START = 1;
}

// ---------------------------------------------------------------- send queue: sampler writes, loop() reads
static constexpr int kQueue = 64;          // 2.56 s
static DataPkt queue[kQueue];
static uint32_t q_head, q_tail;            // q_head − q_tail = packets waiting
static uint32_t missed, dropped;

static void push(const DataPkt& p) {
    taskENTER_CRITICAL();
    if (q_head - q_tail == kQueue) { ++q_tail; dropped += kSamplesPerPkt; }   // the oldest goes
    queue[q_head++ % kQueue] = p;
    taskEXIT_CRITICAL();
}
static bool peek(DataPkt* p, uint32_t* pos) {
    taskENTER_CRITICAL();
    const bool any = q_head != q_tail;
    if (any) { *p = queue[q_tail % kQueue]; *pos = q_tail; }
    taskEXIT_CRITICAL();
    return any;
}
static void popIf(uint32_t pos) {   // not if the sampler already dropped it
    taskENTER_CRITICAL();
    if (q_tail == pos) ++q_tail;
    taskEXIT_CRITICAL();
}

// ---------------------------------------------------------------- sampler
static Bno bno;                              // sampler task only, except the copies below
static SemaphoreHandle_t shared;             // protects status, new_offsets
static StatusPkt status_;
static Offsets new_offsets;
static bool offsets_to_save;
static volatile uint8_t calib_request;       // CMD_CALIB_START / CMD_CALIB_CANCEL, 0 = none
static volatile bool loop_alive;

static uint8_t batteryPercent(float mv) {    // original curve
    static const uint16_t v[] = {3300, 3500, 3600, 3700, 3800, 3900, 4000, 4200};
    static const uint8_t  p[] = {0, 5, 15, 30, 50, 70, 85, 100};
    if (mv <= v[0]) return 0;
    for (int i = 1; i < 8; ++i)
        if (mv <= v[i]) return (uint8_t)(p[i - 1] + (mv - v[i - 1]) * (p[i] - p[i - 1]) / (v[i] - v[i - 1]));
    return 100;
}

static void sampler(void*) {
    DataPkt pkt;
    pkt.type = PKT_DATA;
    int n = 0;
    float batt = -1;
    const uint64_t base = ticks() + 100;
    for (uint32_t seq = 0;; ++seq) {
        // slot `seq` starts at base + seq · 327.68 ticks, so the rate is exactly 100 Hz of the crystal
        uint64_t due = base + (uint64_t)seq * 32768 / kSampleHz;
        uint64_t now = ticks();
        if (now > due + 32768 / kSampleHz) {              // more than one period late: skip those slots
            const uint32_t skip = (uint32_t)((now - due) * kSampleHz / 32768);
            seq += skip;
            missed += skip;
            due = base + (uint64_t)seq * 32768 / kSampleHz;
            n = 0;                                        // the four samples of a packet are consecutive
        }
        if (due > now + 3) {
            NRF_RTC2->CC[0] = (uint32_t)due & 0xFFFFFF;   // tick count and counter both started at 0
            while (ticks() < due) ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
        }

        const uint8_t req = calib_request;
        if (req) {
            calib_request = 0;
            if (req == CMD_CALIB_START) bno.startCalibration(); else bno.cancelCalibration();
        }

        Sample& s = pkt.s[n];
        s.t_us = clockUs();
        const bool cal = bno.calibrating();
        const bool ok = bno.tick(millis(), &s);
        s.flags = (ok ? SF_IMU_VALID : 0) | (cal ? SF_CALIBRATING : 0);
        bool pressed = false;
        for (int i = 0; i < 6; ++i) {
            s.pressure[i] = (uint16_t)analogRead(kPinPressure[i]);
            pressed |= s.pressure[i] >= kLedThreshold;
        }
        digitalWrite(kPinLed1, pressed);
        digitalWrite(kPinLed2, pressed);
        const float mv = analogRead(kPinBattery) * kBatteryMvPerLsb;
        batt = batt < 0 ? mv : batt + 0.02f * (mv - batt);

        static uint16_t pin_mv[3];
        if (seq % 100 == 0) {                             // once per second, for the battery diagnosis
            pin_mv[0] = (uint16_t)(analogRead(A0) * 3600.0f / 4096.0f);
            pin_mv[1] = (uint16_t)(analogRead(A7) * 3600.0f / 4096.0f);
            pin_mv[2] = (uint16_t)(analogReadVDD() * 3600.0f / 4096.0f);
        }

        if (n == 0) pkt.seq0 = seq;
        if (++n == kSamplesPerPkt) { push(pkt); n = 0; }

        xSemaphoreTake(shared, portMAX_DELAY);
        status_.t_us = s.t_us;
        status_.imu_state = bno.state();
        memcpy(status_.cal, bno.cal(), 4);
        status_.flags = (status_.flags & ~ST_CALIBRATING) | (bno.calibrating() ? ST_CALIBRATING : 0);
        status_.battery_mv = (uint16_t)batt;
        status_.battery_pct = batteryPercent(batt);
        status_.imu_restarts = bno.restarts();
        status_.i2c_errors = bno.i2cErrors();
        status_.missed = missed;
        status_.dropped = dropped;
        memcpy(status_.pin_mv, pin_mv, sizeof pin_mv);
        if (bno.takeNewOffsets(&new_offsets)) offsets_to_save = true;
        xSemaphoreGive(shared);

        if (loop_alive) {                                // both tasks must run
            loop_alive = false;
            NRF_WDT->RR[0] = WDT_RR_RR_Reload;
        }
    }
}

// ---------------------------------------------------------------- BLE
static BLEDis bledis;
static BLEUart bleuart;
static volatile bool pong_waiting;
static PongPkt pong;
static char name[20];

static void onRx(uint16_t) {
    const uint32_t t = clockUs();
    uint8_t b[kCmdLen];
    while (bleuart.available() >= kCmdLen) {
        bleuart.read(b, kCmdLen);
        switch (b[0]) {
            case CMD_PING:
                if (!pong_waiting) {
                    pong.type = PKT_PONG;
                    memcpy(&pong.nonce, b + 1, 4);
                    pong.t_us = t;
                    pong_waiting = true;
                }
                break;
            case CMD_CALIB_START:
            case CMD_CALIB_CANCEL: calib_request = b[0]; break;
            default: bleuart.flush(); return;             // out of step: start over with the next write
        }
    }
}

static void onConnect(uint16_t h) {
    bleuart.flush();
    BLEConnection* c = Bluefruit.Connection(h);
    if (c) c->requestPHY();
}

static bool send(const void* p, size_t n) { return bleuart.write((const uint8_t*)p, n) == n; }

static bool linkReady() {   // each packet must fit one notification
    BLEConnection* c = Bluefruit.Connection(Bluefruit.connHandle());
    return c && bleuart.notifyEnabled() && c->getMtu() >= sizeof(DataPkt) + 3;
}

// ---------------------------------------------------------------- setup / loop
static void setResetPin() {   // P0.21 = reset button; only needed after a full chip erase
    if (NRF_UICR->PSELRESET[0] == kPinReset && NRF_UICR->PSELRESET[1] == kPinReset) return;
    if (NRF_UICR->PSELRESET[0] != 0xFFFFFFFF || NRF_UICR->PSELRESET[1] != 0xFFFFFFFF) return;
    NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Wen << NVMC_CONFIG_WEN_Pos;
    while (!NRF_NVMC->READY) {}
    NRF_UICR->PSELRESET[0] = kPinReset;
    while (!NRF_NVMC->READY) {}
    NRF_UICR->PSELRESET[1] = kPinReset;
    while (!NRF_NVMC->READY) {}
    NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Ren << NVMC_CONFIG_WEN_Pos;
    NVIC_SystemReset();
}

void setup() {
    setResetPin();
    NRF_WDT->RR[0] = WDT_RR_RR_Reload;    // it keeps running through a soft reset
    pinMode(kPinLed1, OUTPUT);
    pinMode(kPinLed2, OUTPUT);
    for (uint8_t p : kPinPressure) pinMode(p, INPUT_PULLDOWN);
    analogReference(AR_DEFAULT);          // 3.6 V for all channels: the battery pin stays below 3.1 V
    analogReadResolution(12);
    Wire.begin();

    Bluefruit.configPrphBandwidth(BANDWIDTH_MAX);   // more notifications in flight (8): the SoftDevice did not start
    Bluefruit.begin();
    snprintf(name, sizeof name, "TremorCube-%d", CUBE_NO);   // not "Cube…": the original app must not take it
    Bluefruit.setName(name);
    Bluefruit.setTxPower(4);
    Bluefruit.Periph.setConnInterval(6, 12);
    Bluefruit.Periph.setConnectCallback(onConnect);
    bledis.setManufacturer("HYU BPNE LAB");
    bledis.setModel(name);
    bledis.begin();
    bleuart.begin();
    bleuart.setRxCallback(onRx, false);

    Offsets o;
    const bool have = calib_store::load(&o);
    status_.type = PKT_STATUS;
    status_.proto = kProtoVersion;
    memcpy(status_.fw, kFwVersion, 3);
    status_.cube_no = CUBE_NO;
    status_.flags = have ? ST_CAL_STORED : 0;
    bno.begin(have ? &o : nullptr);

    if (!NRF_WDT->RUNSTATUS) {
        NRF_WDT->CONFIG = (WDT_CONFIG_SLEEP_Run << WDT_CONFIG_SLEEP_Pos) | (WDT_CONFIG_HALT_Pause << WDT_CONFIG_HALT_Pos);
        NRF_WDT->CRV = kWdtTimeoutS * 32768;
        NRF_WDT->RREN = WDT_RREN_RR0_Msk;
        NRF_WDT->TASKS_START = 1;
    }
    shared = xSemaphoreCreateMutex();
    clockStart();
    xTaskCreate(sampler, "sampler", 512, nullptr, TASK_PRIO_NORMAL, &sampler_task);

    Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
    Bluefruit.Advertising.addTxPower();
    Bluefruit.Advertising.addService(bleuart);
    Bluefruit.ScanResponse.addName();
    Bluefruit.Advertising.restartOnDisconnect(true);
    Bluefruit.Advertising.setInterval(32, 244);
    Bluefruit.Advertising.setFastTimeout(30);
    Bluefruit.Advertising.start(0);
}

void loop() {
    loop_alive = true;

    if (offsets_to_save) {
        xSemaphoreTake(shared, portMAX_DELAY);
        const Offsets o = new_offsets;
        offsets_to_save = false;
        xSemaphoreGive(shared);
        const bool ok = calib_store::save(o);
        xSemaphoreTake(shared, portMAX_DELAY);
        status_.flags = (status_.flags & ~ST_CAL_SAVE_ERROR) | (ok ? ST_CAL_STORED : ST_CAL_SAVE_ERROR);
        xSemaphoreGive(shared);
    }

    // Samples from before the connection are not sent: the backlog took 30 s to drain and delayed everything after it
    static bool was_ready = false;
    const bool ready = linkReady();
    if (ready && !was_ready) {
        taskENTER_CRITICAL();
        q_tail = q_head;
        taskEXIT_CRITICAL();
    }
    was_ready = ready;

    if (ready) {
        if (pong_waiting) { send(&pong, sizeof pong); pong_waiting = false; }
        static uint32_t last_status = 0;
        if (millis() - last_status >= 1000) {
            last_status = millis();
            xSemaphoreTake(shared, portMAX_DELAY);
            const StatusPkt st = status_;
            xSemaphoreGive(shared);
            send(&st, sizeof st);
        }
        DataPkt p;
        uint32_t pos;
        for (int i = 0; i < 8 && peek(&p, &pos); ++i) {
            if (!send(&p, sizeof p)) break;     // kept in the queue, tried again
            popIf(pos);
        }
    }
    delay(2);
}
