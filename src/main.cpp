#include <Arduino.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "config.h"
#include "imu_handler.h"
#include "timebase.h"
#include "tremor_gate.h"
#include "haptic_driver.h"
#include "device_state.h"
#include "config_store.h"
#include "icd.h"
#include "ble_link.h"
#include "backup_log.h"
#include "qspi_flash.h"
#include "battery.h"
#ifdef SIM_MODE
#include "sim.h"
static SimGen sim;
#endif

// Serial commands (line based; replies start with '#' to separate them from CSV):
// Each command calls the same Device::cmd* function as the BLE Ctrl path; the reply shows the RespStatus.
//   m<0|2|3>        mode (NO_VIB / CONSTANT / ADAPTIVE)
//   p<field>=<val>  GateParams field (e.g. pf0=5.2, ptheta_on=3.1). Resets the gate on success
//   r               reset gate
//   t<id>           start trial <id> (1–255); t0 ends the current trial. m and p are rejected during a trial
//   v<ms>           test pulse (100–2000 ms, not during a trial)
//   b<0–127>        motor level (SET_VIB_LEVEL; not during a trial)
//   h<0|1>          1 = keep the motor off, also during a trial (MOTOR_HOLD); the end of a trial clears it
//   ?               print parameters and CSV header
//   c               start cycle profiling (prints per-stage min/avg/max after 10k samples, §8)
//   s               print IMU/FIFO/BLE/log counters (seq, overrun, I2C errors, MTU, ...)
//   LOGDUMP         print the backup log as CSV, ends with #END (not during a trial; sample CSV is paused)
//   LOGINFO         used/free space and number of segments
//   LOGERASE        erase the backup log (takes a while; s or LOG_BUSY in Status shows when it is done)
//
// t_us in the CSV appears only on the last sample row of each FIFO batch (same meaning as the BLE Data packet, BLE_SPEC §3).

static Device dev;
static ConfigStore store;
static QspiFlash qspi;
static BackupLog blog;
static constexpr uint32_t kQspiRetryMs = 1000;
static uint32_t qspi_retry_ms = 0;

// Error code (BLE_SPEC §7 err_code). Init failures do not halt; retried every 1 s.
static constexpr uint8_t kErrNone = icd::ERR_NONE;
static constexpr uint8_t kErrImuInit = icd::ERR_IMU_INIT;
static uint8_t err_code = kErrNone;   // IMU only; the others are combined in bleErrCode()
static bool drv_ok = false;
static uint32_t drv_check_ms = 0;
static constexpr uint32_t kDrvCheckMs = 1000;
static uint64_t device_id = 0;

// MTU exchange completes shortly after connecting, so MTU_LOW is reported only if still low after this time
static constexpr uint32_t kMtuGraceMs = 2000;
static bool was_connected = false;
static uint32_t connected_ms = 0;
static constexpr uint32_t kImuRetryMs = 1000;
static uint32_t imu_retry_ms = 0;

static uint32_t csv_dropped = 0;   // live CSV lines dropped because USB was not being read

static const char kCsvHeader[] = "seq,t_us,ax,ay,az,gx,gy,gz,bits,mode,A,C,r,D,f_acf,clip";

// ---------------------------------------------------------------------------
// Watchdog. If loop() stops coming back (e.g. a stuck I2C bus), the chip resets after kWdtTimeoutS and a running
// trial resumes from /trial.bin (§8); the motor stops at the reset. The longest legitimate stall is an internal
// flash write (~1.3 s). Paused while a debugger halts the CPU.
// The watchdog keeps running through a soft reset (upload, bootloader); a watchdog or pin reset stops it.
static constexpr uint32_t kWdtTimeoutS = 4;

// The reset cause is not reported: the bootloader runs first and clears RESETREAS, and enabling the WDT
// TIMEOUT interrupt to leave a mark reset the chip as soon as it fired (cause not found). A reset during a
// trial still shows as REBOOTED_IN_TRIAL and as a reason-1 segment in the backup log.
static void wdtStart() {
    if (NRF_WDT->RUNSTATUS) return;   // already running (soft reset): its timeout cannot be changed
    NRF_WDT->CONFIG = (WDT_CONFIG_SLEEP_Run << WDT_CONFIG_SLEEP_Pos) | (WDT_CONFIG_HALT_Pause << WDT_CONFIG_HALT_Pos);
    NRF_WDT->CRV = kWdtTimeoutS * 32768;
    NRF_WDT->RREN = WDT_RREN_RR0_Msk;
    NRF_WDT->TASKS_START = 1;
}

static void wdtFeed() { NRF_WDT->RR[0] = WDT_RR_RR_Reload; }

// ---------------------------------------------------------------------------
// Cycle profiling (DWT CYCCNT)
// ---------------------------------------------------------------------------
static constexpr uint32_t kProfileSamples = 10000;
static constexpr int kProfSlots = TremorGate::kNumStages + 1;   // per stage + total

struct ProfileStat {
    uint32_t min, max;
    uint64_t sum;
};
static ProfileStat prof[kProfSlots];
static ProfileStat prof_batch;   // CPU time of FIFO handling + 4-sample processing (gate, haptics), excluding
                                 // CSV and the time the DMA transfer runs on its own
static uint32_t prof_batch_n = 0;
static uint32_t prof_left = 0;
static uint32_t prof_imu_cyc = 0;   // spent in imuPoll for the batch being read
static uint16_t prof_overrun0 = 0;

static uint32_t dwtCycles() { return DWT->CYCCNT; }

static void profileStart() {
    // CYCCNT is not reset to 0 (only differences are used)
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    for (ProfileStat& s : prof) s = ProfileStat{UINT32_MAX, 0, 0};
    prof_batch = ProfileStat{UINT32_MAX, 0, 0};
    prof_overrun0 = imuStats().fifo_overrun;
    prof_batch_n = 0;
    prof_imu_cyc = 0;
    prof_left = kProfileSamples;   // multiple of 4 → ends on a batch boundary
    dev.gate().setCycleCounter(dwtCycles);
}

static void profileAccumulate() {
    const uint32_t* c = dev.gate().stageCycles();
    uint32_t total = 0;
    for (int i = 0; i < kProfSlots; ++i) {
        uint32_t v = (i < TremorGate::kNumStages) ? c[i] : total;
        if (i < TremorGate::kNumStages) total += v;
        ProfileStat& s = prof[i];
        if (v < s.min) s.min = v;
        if (v > s.max) s.max = v;
        s.sum += v;
    }
    --prof_left;
}

// Called after each batch. Prints the result once enough samples have been collected.
static void profileBatch(uint32_t cycles) {
    ProfileStat& s = prof_batch;
    if (cycles < s.min) s.min = cycles;
    if (cycles > s.max) s.max = cycles;
    s.sum += cycles;
    ++prof_batch_n;
    if (prof_left > 0) return;

    dev.gate().setCycleCounter(nullptr);
    static const char* const names[kProfSlots] = {"pre", "s1", "s2", "s3", "logic", "total"};
    const float period_cyc = (float)SystemCoreClock / kFsHz;
    Serial.print("# cyc stage,min,avg,max (clk ");
    Serial.print(SystemCoreClock);
    Serial.println(" Hz)");
    for (int i = 0; i < kProfSlots; ++i) {
        Serial.print("# cyc ");
        Serial.print(names[i]);
        Serial.print(',');
        Serial.print(prof[i].min);
        Serial.print(',');
        Serial.print((uint32_t)(prof[i].sum / kProfileSamples));
        Serial.print(',');
        Serial.println(prof[i].max);
    }
    Serial.print("# cyc total max = ");
    Serial.print(100.0f * prof[kProfSlots - 1].max / period_cyc, 3);
    Serial.println(" % of sample period (gate only)");
    Serial.print("# cyc batch,");
    Serial.print(prof_batch.min);
    Serial.print(',');
    Serial.print((uint32_t)(prof_batch.sum / prof_batch_n));
    Serial.print(',');
    Serial.println(prof_batch.max);
    Serial.print("# T10b batch max = ");
    Serial.print(100.0f * prof_batch.max / (period_cyc * kSamplesPerBatch), 3);
    Serial.print(" % of batch period (pass < 5%), fifo_overrun during run = ");
    Serial.print(imuStats().fifo_overrun - prof_overrun0);
    Serial.println(" (pass 0)");
}

// ---------------------------------------------------------------------------
// Output
// ---------------------------------------------------------------------------
static char* appendU32(char* p, uint32_t v) {
    char tmp[10];
    int n = 0;
    do {
        tmp[n++] = (char)('0' + v % 10);
        v /= 10;
    } while (v);
    while (n) *p++ = tmp[--n];
    return p;
}

static char* appendFloat(char* p, float f, int decimals) {
    if (isnan(f)) {
        memcpy(p, "nan", 3);
        return p + 3;
    }
    static const uint32_t kScale[] = {1, 10, 100, 1000, 10000};
    const uint32_t scale = kScale[decimals];
    if (f < 0.0f) {
        *p++ = '-';
        f = -f;
    }
    if (f > 2.0e9f / scale) f = 2.0e9f / scale;
    uint32_t v = (uint32_t)lroundf(f * scale);
    p = appendU32(p, v / scale);
    if (decimals > 0) {
        *p++ = '.';
        uint32_t frac = v % scale;
        for (uint32_t d = scale / 10; d > 0; d /= 10) {
            *p++ = (char)('0' + frac / d);
            frac %= d;
        }
    }
    return p;
}

// has_t: only the last sample of a batch carries t_us (others are empty)
static void printCsv(uint32_t seq, bool has_t, uint32_t t_us, const ImuRaw& s, const GateOutput& g,
                     uint8_t bits) {
    char buf[160];
    char* p = buf;
    p = appendU32(p, seq);            *p++ = ',';
    if (has_t) p = appendU32(p, t_us);
    *p++ = ',';
    for (int k = 0; k < 3; ++k) {
        p = appendFloat(p, imuAccelG(s.a[k]), 4);
        *p++ = ',';
    }
    bool clipped = false;
    for (int k = 0; k < 3; ++k) {
        p = appendFloat(p, imuGyroDps(s.g[k]), 3);
        *p++ = ',';
        clipped = clipped || imuIsClipped(s.g[k]) || imuIsClipped(s.a[k]);
    }
    p = appendU32(p, bits);           *p++ = ',';
    p = appendU32(p, dev.mode());     *p++ = ',';
    p = appendFloat(p, g.A, 3);       *p++ = ',';
    p = appendFloat(p, g.C, 3);       *p++ = ',';
    p = appendFloat(p, g.r, 3);       *p++ = ',';
    p = appendFloat(p, g.D, 3);       *p++ = ',';
    p = appendFloat(p, g.f_acf, 2);   *p++ = ',';
    *p++ = clipped ? '1' : '0';
    *p++ = '\r';
    *p++ = '\n';
    // Serial.write waits while the USB buffer is full, e.g. when a program holds the port open without
    // reading. The live CSV is for monitoring only, so a line that does not fit is dropped instead.
    if (Serial.availableForWrite() < p - buf) {
        ++csv_dropped;
        return;
    }
    Serial.write((const uint8_t*)buf, p - buf);
}

static void printParams() {
    const GateParams& p = dev.gate().params();
    Serial.print("# cfg_ver=");
    Serial.print(dev.cfgVer());
    Serial.print(" session_id=");
    Serial.print(dev.sessionId());
    Serial.print(" mode=");
    Serial.print(dev.mode());
    Serial.print(" vib_level=");
    Serial.print(dev.vibLevel());
    Serial.print(" state=");
    Serial.print(dev.state());
    Serial.print(" trial_id=");
    Serial.print(dev.trialId());
    Serial.print(" cfg_valid=");
    Serial.print(dev.cfgValid() ? 1 : 0);
    Serial.print(" fs=");
    Serial.println(p.fs, 1);
    for (int i = 0; i < kNumParamFields; ++i) {
        Serial.print("# ");
        Serial.print(kParamFields[i].name);
        Serial.print('=');
        Serial.println(p.*(kParamFields[i].ptr), 4);
    }
    Serial.println(kCsvHeader);
}

static const char* const kRespNames[] = {"OK", "UNKNOWN_CMD", "BAD_LEN", "OUT_OF_RANGE",
                                         "LOCKED_IN_TRIAL", "NOT_CONFIGURED", "BUSY", "FLASH_ERROR"};

static void reply(uint8_t status, const char* line) {
    Serial.print(status == icd::RS_OK ? "# ok " : "# err ");
    Serial.print(line);
    if (status != icd::RS_OK) {
        Serial.print(' ');
        Serial.print(status < sizeof(kRespNames) / sizeof(kRespNames[0]) ? kRespNames[status] : "?");
    }
    Serial.println();
}

// Parses an unsigned decimal argument; false if empty, trailing junk or > max
static bool parseUint(const char* s, uint32_t max, uint32_t* out) {
    char* end;
    const unsigned long v = strtoul(s, &end, 10);
    if (end == s || *end != '\0' || v > max) return false;
    *out = (uint32_t)v;
    return true;
}

static void printStats() {
    const ImuStats& s = imuStats();
    Serial.print("# stats t_us=");          Serial.print(timebase_us());
    Serial.print(" seq_now=");              Serial.print(imuNextSeq());
    Serial.print(" err_code=");             Serial.print(err_code);
    Serial.print(" fifo_overrun=");         Serial.print(s.fifo_overrun);
    Serial.print(" lost_samples=");         Serial.print(s.lost_samples);
    Serial.print(" i2c_err=");              Serial.print(s.i2c_err);
    Serial.print(" realign=");              Serial.print(s.realign);
    Serial.print(" ts_extrap=");            Serial.print(s.ts_extrap);
    Serial.print(" ts_stale_irq=");         Serial.print(s.ts_stale_irq);
    Serial.print(" irq_count=");            Serial.print(s.irq_count);
    Serial.print(" gyro_clip=");            Serial.print(s.gyro_clip);
    Serial.print(" csv_dropped=");          Serial.print(csv_dropped);
    Serial.print(" wdt=");                  Serial.println(NRF_WDT->RUNSTATUS ? 1 : 0);
    Serial.print("# power battery_mv=");    Serial.print(Battery_mV());
    Serial.print(" pct=");                  Serial.print(Battery_Percent());
    Serial.print(" charging=");             Serial.print(Battery_Charging() ? 1 : 0);
    Serial.print(" usb=");                  Serial.print((NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) ? 1 : 0);
    Serial.print(" drv_ok=");               Serial.print(drv_ok ? 1 : 0);
    Serial.print(" drv_i2c_err=");          Serial.println(Haptic_I2cErrors());
    Serial.print("# ble conn=");            Serial.print(ble::connected() ? 1 : 0);
    Serial.print(" data_sub=");             Serial.print(ble::dataSubscribed() ? 1 : 0);
    Serial.print(" mtu=");                  Serial.print(ble::mtu());
    Serial.print(" conn_interval_x125=");   Serial.print(ble::connIntervalX125());
    Serial.print(" notify_fail=");          Serial.println(ble::notifyFail());
    Serial.print("# dev state=");           Serial.print(dev.state());
    Serial.print(" flags=");                Serial.print(dev.flags());
    Serial.print(" gap=");                  Serial.print(dev.gapStart());
    Serial.print("..");                     Serial.println(dev.gapEnd());
    Serial.print("# log mounted=");         Serial.print(blog.mounted() ? 1 : 0);
    Serial.print(" jedec=0x");              Serial.print(qspi.jedecId(), HEX);
    Serial.print(" active=");               Serial.print(blog.active() ? 1 : 0);
    Serial.print(" busy=");                 Serial.print(blog.busy() ? 1 : 0);
    Serial.print(" failed=");               Serial.print(blog.failed() ? 1 : 0);
    Serial.print(" used_kb=");              Serial.print(blog.usedKb());
    Serial.print(" free_kb=");              Serial.print(blog.freeKb());
    Serial.print(" segments=");             Serial.print(blog.segments());
    Serial.print(" write_err=");            Serial.print(blog.writeErrors());
    Serial.print(" max_write_us=");         Serial.print(qspi.maxWriteUs());
    Serial.print(" max_erase_us=");         Serial.print(qspi.maxSectorEraseUs());
    Serial.print(" dropped_pages=");        Serial.print(blog.droppedPages());
    Serial.print(" overwriting=");          Serial.println(blog.overwriting() ? 1 : 0);
}

// ---------------------------------------------------------------------------
// Serial command parser
// ---------------------------------------------------------------------------
static uint8_t simFlag() {
#ifdef SIM_MODE
    return sim.active() ? icd::FLAG_SIM_ACTIVE : 0;
#else
    return 0;
#endif
}

#ifdef SIM_MODE
static void printSimStat(const char* name, const SimGen::Stat& s) {
    Serial.print("#   ");
    Serial.print(name);
    Serial.print(" n=");
    Serial.print(s.n);
    Serial.print(" p50=");
    Serial.print(s.p50, 3);
    Serial.print(" p95=");
    Serial.print(s.p95, 3);
    Serial.print(" max=");
    Serial.print(s.max, 3);
    Serial.println(" s");
}

// SIM <Hz> <rms deg/s> [<on s> <off s>] · SIM 0 · SIMSTAT
static void handleSimLine(char* line) {
    if (strcmp(line, "SIMSTAT") == 0) {
        Serial.print("# sim active=");
        Serial.print(sim.active() ? 1 : 0);
        Serial.print(" f=");
        Serial.print(sim.f(), 2);
        Serial.print(" rms=");
        Serial.print(sim.rms(), 2);
        Serial.print(" onsets=");
        Serial.print(sim.onsets());
        Serial.print(" missed=");
        Serial.println(sim.missed());
        printSimStat("onset->GATE_ON  ", sim.gateOn());
        printSimStat("onset->motor on ", sim.motorOn());
        printSimStat("end->GATE_OFF   ", sim.gateOff());
        printSimStat("end->motor off  ", sim.motorOff());
        return;
    }
    // strtof, not sscanf: newlib-nano's scanf has no %f
    float v[4] = {0, 0, 0, 0};
    int n = 0;
    char* p = line + 3;
    while (n < 4) {
        char* end;
        const float x = strtof(p, &end);
        if (end == p) break;
        v[n++] = x;
        p = end;
    }
    while (*p == ' ') ++p;
    if (*p != '\0') n = -1;   // trailing junk
    bool ok;
    if (n == 1 && v[0] == 0.0f) {
        sim.off();
        ok = true;
    } else if (n == 2 || n == 4) {
        ok = sim.set(v[0], v[1], (uint32_t)(v[2] * kFsHz + 0.5f), (uint32_t)(v[3] * kFsHz + 0.5f), imuNextSeq());
    } else {
        ok = false;
    }
    reply(ok ? icd::RS_OK : icd::RS_OUT_OF_RANGE, line);
}
#endif

static void emitSerial(const char* text, size_t len) { Serial.write((const uint8_t*)text, len); }

static void handleLogLine(const char* line) {
    if (strcmp(line, "LOGDUMP") == 0) {
        if (dev.state() == icd::STATE_TRIAL) reply(icd::RS_LOCKED_IN_TRIAL, line);
        else if (!blog.mounted()) reply(icd::RS_FLASH_ERROR, line);
        else if (!blog.dumpBegin(emitSerial)) reply(icd::RS_BUSY, line);
    } else if (strcmp(line, "LOGINFO") == 0) {
        icd::LogInfoPayload li = {};
        const uint8_t st = dev.cmdLogInfo(&li);
        reply(st, line);
        if (st != icd::RS_OK) return;
        Serial.print("# log used_kb=");     Serial.print(li.used_kb);
        Serial.print(" free_kb=");          Serial.print(li.free_kb);
        Serial.print(" segments=");         Serial.println(li.n_segments);
    } else if (strcmp(line, "LOGERASE") == 0) {
        reply(dev.cmdLogErase(millis()), line);
    } else {
        reply(icd::RS_UNKNOWN_CMD, line);
    }
}

static void handleLine(char* line) {
    uint32_t v = 0;
    if (line[0] == 'L') {
        handleLogLine(line);
        return;
    }
#ifdef SIM_MODE
    if (strncmp(line, "SIM", 3) == 0) {
        handleSimLine(line);
        return;
    }
#endif
    switch (line[0]) {
        case 'm':
            reply(parseUint(line + 1, 255, &v) ? dev.cmdSetMode((uint8_t)v) : icd::RS_BAD_LEN, line);
            break;
        case 'p': {
            char* eq = strchr(line + 1, '=');
            uint8_t st = icd::RS_BAD_LEN;
            if (eq && eq != line + 1) {
                *eq = '\0';
                char* end;
                const float f = strtof(eq + 1, &end);
                if (end != eq + 1 && *end == '\0') st = dev.cmdSetParamField(line + 1, f);
                *eq = '=';
            }
            reply(st, line);
            if (st == icd::RS_OK) printParams();
            break;
        }
        case 'b':   // motor level 0–127 (SET_VIB_LEVEL)
            reply(parseUint(line + 1, 255, &v) ? dev.cmdSetVibLevel((uint8_t)v) : icd::RS_BAD_LEN, line);
            break;
        case 'h':   // MOTOR_HOLD
            reply(parseUint(line + 1, 255, &v) ? dev.cmdMotorHold((uint8_t)v) : icd::RS_BAD_LEN, line);
            break;
        case 'r':
            reply(dev.cmdGateReset(), line);
            break;
        case 't':
            if (!parseUint(line + 1, 255, &v)) reply(icd::RS_BAD_LEN, line);
            else reply(v == 0 ? dev.cmdTrialEnd(dev.trialId()) : dev.cmdTrialStart((uint8_t)v), line);
            break;
        case 'v':
            reply(parseUint(line + 1, 65535, &v) ? dev.cmdTestPulse((uint16_t)v, millis()) : icd::RS_BAD_LEN,
                  line);
            break;
        case '?':
            printParams();
            break;
        case 'c':
            profileStart();
            reply(icd::RS_OK, line);   // CSV output is paused while profiling
            break;
        case 's':
            printStats();
            break;
        default:
            reply(icd::RS_UNKNOWN_CMD, line);
            break;
    }
}

static void pollSerial() {
    static char line[48];
    static uint8_t len = 0;
    static bool overflow = false;
    while (Serial.available() > 0) {
        char ch = (char)Serial.read();
        if (ch == '\r' || ch == '\n') {
            if (len > 0 && !overflow) {
                line[len] = '\0';
                handleLine(line);
            }
            len = 0;
            overflow = false;
        } else if (len < sizeof(line) - 1) {
            line[len++] = ch;
        } else {
            overflow = true;
        }
    }
}

// ---------------------------------------------------------------------------
// Status LED (BLE_SPEC §8; XIAO RGB LED is active-LOW), highest priority first:
//   error (err_code ≠ 0)  red on
//   TRIAL                 green, slow blink (1 s on / 1 s off)
//   connected             green on
//   advertising           blue, 0.1 s flash every 1 s
static void ledInit() {
    pinMode(LED_RED, OUTPUT);
    pinMode(LED_GREEN, OUTPUT);
    pinMode(LED_BLUE, OUTPUT);
    digitalWrite(LED_RED, HIGH);
    digitalWrite(LED_GREEN, HIGH);
    digitalWrite(LED_BLUE, HIGH);
    // Boot indication: red blinks 3 times
    for (int i = 0; i < 3; i++) {
#ifdef SIM_MODE
        const int boot_led = LED_BLUE;   // sim firmware: blue instead of red
#else
        const int boot_led = LED_RED;
#endif
        digitalWrite(boot_led, LOW);  delay(150);
        digitalWrite(boot_led, HIGH); delay(150);
    }
}

static uint8_t bleErrCode();

static void ledUpdate() {
    static uint8_t last = 0xFF;
    const uint32_t now = millis();
    bool r = false, g = false, b = false;
    if (bleErrCode() != icd::ERR_NONE) r = true;
    else if (dev.state() == icd::STATE_TRIAL) g = (now / 1000) % 2 == 0;
    else if (ble::connected()) g = true;
    else b = now % 1000 < 100;
    const uint8_t v = (r ? 1 : 0) | (g ? 2 : 0) | (b ? 4 : 0);
    if (v == last) return;   // write the pins only on a change
    last = v;
    digitalWrite(LED_RED, r ? LOW : HIGH);
    digitalWrite(LED_GREEN, g ? LOW : HIGH);
    digitalWrite(LED_BLUE, b ? LOW : HIGH);
}

// DRV2605L: checked once per second, re-initialised when it does not answer (err_code DRV)
static void serviceDrv() {
    if (millis() - drv_check_ms < kDrvCheckMs) return;
    drv_check_ms = millis();
    if (drv_ok) {
        drv_ok = Haptic_Check();
        if (!drv_ok) Serial.println("# DRV2605L not answering or lost its configuration");
    } else if (Haptic_Init()) {
        drv_ok = true;
        Serial.println("# DRV2605L ok");
    }
}

// §9: restore the last SET_PARAMS (CFG_VALID only if the CRC matches), then an in-progress trial (§8)
static void restoreFromFlash() {
    if (!store.begin()) {
        Serial.println("# InternalFS mount failed: settings not restored, not saved");
        return;
    }
    dev.setStore(&store);

    icd::ParamsWire w;
    uint8_t ver = 0;
    if (!store.loadParams(&w, &ver)) {
        Serial.println("# /params.bin missing or invalid: CFG_VALID=0");
    } else if (!dev.restoreParams(w, ver)) {
        Serial.println("# /params.bin out of range: CFG_VALID=0");
    } else {
        Serial.print("# params restored: session_id=");
        Serial.print(w.session_id);
        Serial.print(" cfg_ver=");
        Serial.println(ver);
    }

    TrialRecord tr;
    if (!store.loadTrial(&tr)) return;
    if (dev.resumeTrial(tr)) {
        Serial.print("# REBOOTED_IN_TRIAL: resumed trial ");
        Serial.print(tr.trial_id);
        Serial.print(" mode ");
        Serial.println(tr.mode);
    } else {
        Serial.println("# /trial.bin unusable: cleared");
        store.clearTrial();
    }
}

// The first try runs before restoreFromFlash so that a resumed trial is logged from its first sample.
// Retried every 1 s: after a reset the chip may still be finishing an erase.
static void mountLog() {
    qspi_retry_ms = millis();
    if (!qspi.begin() || !blog.mount(&qspi)) return;
    Serial.print("# backup log: jedec=0x");
    Serial.print(qspi.jedecId(), HEX);
    Serial.print(" used_kb=");
    Serial.print(blog.usedKb());
    Serial.print(" segments=");
    Serial.println(blog.segments());
}

static void serviceLog() {
    if (!blog.mounted()) {
        if (millis() - qspi_retry_ms >= kQspiRetryMs) mountLog();
        return;
    }
    const bool was_busy = blog.busy();
    blog.service(millis());
    if (blog.dumping()) {
        if (!Serial) blog.dumpAbort();   // port closed
        else blog.dumpStep(emitSerial);
    }
    if (was_busy && !blog.busy()) dev.markStatusDirty();   // tell the PC that LOG_BUSY is over
}

void setup() {
    if (NRF_WDT->RUNSTATUS) wdtFeed();   // running since before a soft reset: keep it fed through setup
    ledInit();
    // Do not wait for Serial so the device also runs on battery without USB
    Serial.begin(kSerialBaud);
    timebase_init();

    drv_ok = Haptic_Init();
    drv_check_ms = millis();
    if (!drv_ok) Serial.println("# DRV2605L not answering, retrying every 1 s");
    Battery_Init();
    if (!imuInit()) {
        err_code = kErrImuInit;
        imu_retry_ms = millis();
        Serial.println("# IMU init failed, retrying every 1 s");
    }

    device_id = ((uint64_t)NRF_FICR->DEVICEID[1] << 32) | NRF_FICR->DEVICEID[0];
    icd::InfoPayload info;
    info.icd_ver = icd::kIcdVersion;
    for (int i = 0; i < 3; ++i) info.fw_ver[i] = kFwVersion[i];
    info.build_hash = BUILD_HASH;
    info.device_id = device_id;
    info.gyro_fs_dps = kGyroRangeDps;
    info.acc_fs_g = kAccelRangeG;
    info.odr_hz = kImuOdrHz;
    info.n_per_pkt = icd::kSamplesPerPkt;
    dev.setInfo(info);
    mountLog();
    if (!blog.mounted()) Serial.println("# QSPI flash not ready, retrying every 1 s");
    dev.setLog(&blog);
    restoreFromFlash();
    ble::begin(device_id);

    Serial.println("# Tremor watch FW (spec v1.1, BLE_SPEC S6: battery, LED)");
    printParams();
    wdtStart();
}

// ---------------------------------------------------------------------------
// BLE glue. State and command logic live in Device.
// ---------------------------------------------------------------------------
static bool mtuOk() { return ble::mtu() >= icd::kMinMtu; }

static uint8_t bleErrCode() {
    if (err_code != kErrNone) return err_code;
    if (!drv_ok) return icd::ERR_DRV;
    if (ble::connected() && !mtuOk() && millis() - connected_ms >= kMtuGraceMs) return icd::ERR_MTU_LOW;
    if (!blog.mounted() || blog.failed()) return icd::ERR_QSPI;   // last: does not stop an experiment
    return icd::ERR_NONE;
}

static void onDataSent(uint32_t seq0, uint8_t n) { dev.onDataSent(seq0, n); }

static void sendDataPacket(const ImuBatch& b, const icd::DataSample* s, const GateOutput& g_last) {
    if (!dev.shouldSendData()) return;
    icd::DataPkt p;
    p.pkt_type = icd::kPktTypeData;
    p.n = icd::kSamplesPerPkt;
    p.seq0 = b.seq0;
    p.t_us = b.t_us;
    p.state = dev.state();
    p.mode = dev.mode();
    p.cfg_ver = dev.cfgVer();
    p.trial_id = dev.trialId();
    p.flags = dev.flags() | simFlag();
    memcpy(p.s, s, sizeof(p.s));
    p.feat[0] = icd::scaleSat(g_last.A, icd::kScaleA);
    p.feat[1] = icd::scaleSat(g_last.C, icd::kScaleC);
    p.feat[2] = icd::scaleSat(g_last.r, icd::kScaleR);
    p.feat[3] = icd::scaleSat(g_last.D, icd::kScaleD);
    p.feat[4] = icd::scaleSat(g_last.f_acf, icd::kScaleFacf);
    ble::queueData(p);
    ble::pumpData(onDataSent);
}

static void sendStatus() {
    const ImuStats& s = imuStats();
    icd::StatusPkt st = {};
    st.state = dev.state();
    st.mode = dev.mode();
    st.cfg_ver = dev.cfgVer();
    st.trial_id = dev.trialId();
    st.flags = dev.flags() | simFlag();
    st.err_code = bleErrCode();
    st.battery_mv = Battery_mV();
    st.log_free_kb = blog.freeKb();
    st.seq_now = imuNextSeq();
    st.gap_seq_start = dev.gapStart();
    st.gap_seq_end = dev.gapEnd();
    st.fifo_overrun = s.fifo_overrun;
    st.notify_fail = ble::notifyFail();
    const uint32_t i2c = (uint32_t)s.i2c_err + Haptic_I2cErrors();   // IMU + DRV2605L
    st.i2c_err = (uint16_t)(i2c > 0xFFFF ? 0xFFFF : i2c);
    st.gyro_clip = s.gyro_clip;
    st.conn_interval_x125 = ble::connIntervalX125();
    st.mtu = ble::mtu();
    st.vib_level = dev.vibLevel();
    ble::sendStatus(st);
}

static void handleCtrl(const ble::CtrlMsg& m) {
#ifdef SIM_MODE
    if (m.len >= 2 && m.data[0] == icd::CMD_SIM_SET) {
        icd::SimSetArgs a;
        uint8_t st = icd::RS_BAD_LEN;
        if (m.len == 2 + sizeof(a)) {
            memcpy(&a, m.data + 2, sizeof(a));
            st = sim.set(a.f_x100 / 100.0f, a.rms_x100 / 100.0f, (uint32_t)(a.on_ms * kFsHz / 1000.0f + 0.5f),
                         (uint32_t)(a.off_ms * kFsHz / 1000.0f + 0.5f), imuNextSeq())
                     ? icd::RS_OK
                     : icd::RS_OUT_OF_RANGE;
        }
        ble::sendResp(m.data[1], m.data[0], st);
        return;
    }
#endif
    uint8_t payload[icd::kRespMaxLen - icd::kRespHeader];
    uint8_t n = 0;
    const uint8_t st = dev.dispatch(m.data, m.len, payload, &n, millis());
    ble::sendResp(m.data[1], m.data[0], st, payload, n);
}

static void serviceBle() {
    const bool c = ble::connected();
    if (c && !was_connected) connected_ms = millis();
    was_connected = c;
    dev.updateLink({c, ble::dataSubscribed(), mtuOk(), imuNextSeq()});
    ble::pumpData(onDataSent);

    ble::CtrlMsg m;
    while (ble::popCtrl(&m)) handleCtrl(m);

    // 1 Hz, and immediately after a state change (so the PC can read GAP_PENDING right after re-subscribing)
    static uint32_t last_status_ms = 0;
    if (dev.takeStatusDirty() || millis() - last_status_ms >= 1000) {
        last_status_ms = millis();
        sendStatus();
    }
}

// profiling: this batch is measured (cyc_imu = CPU cycles spent in imuPoll for it)
static void processBatch(const ImuBatch& b, bool profiling, uint32_t cyc_imu) {
    const uint32_t cyc0 = profiling ? dwtCycles() : 0;
    if (b.discontinuity) dev.gate().reset();   // samples were interrupted by overrun or re-init

    GateOutput g[kSamplesPerBatch];
    icd::DataSample out[kSamplesPerBatch];   // as sent over BLE and written to the backup log
    for (int i = 0; i < kSamplesPerBatch; ++i) {
#ifdef SIM_MODE
        ImuRaw s = b.s[i];
        sim.addTo(s.g, b.seq0 + i);
#else
        const ImuRaw& s = b.s[i];
#endif
        Haptic_SetLevel(dev.vibLevel());
        g[i] = dev.gate().update(Vec3{imuGyroDps(s.g[0]), imuGyroDps(s.g[1]), imuGyroDps(s.g[2])});
        if (prof_left > 0) profileAccumulate();
        // Vibration only in TRIAL (or during a TEST_PULSE outside a trial)
        Haptic_Drive(dev.motorOn(g[i], millis()));
        memcpy(out[i].g, s.g, sizeof(out[i].g));
        memcpy(out[i].a, s.a, sizeof(out[i].a));
        out[i].bits = g[i].bits;
        if (Haptic_IsActive()) out[i].bits |= GateBit::VIB_ON;
#ifdef SIM_MODE
        sim.observe(b.seq0 + i, out[i].bits, b.t_us - (uint32_t)(kSamplesPerBatch - 1 - i) * kSamplePeriodUs,
                    timebase_us());
#endif
    }
    if (profiling) profileBatch(cyc_imu + (dwtCycles() - cyc0));

    if (dev.state() == icd::STATE_TRIAL) blog.add(out, b.seq0, b.t_us);
    sendDataPacket(b, out, g[kSamplesPerBatch - 1]);

    // CSV is off while profiling (Serial output would skew timing) and during a log dump
    if (prof_left == 0 && !blog.dumping()) {
        for (int i = 0; i < kSamplesPerBatch; ++i) {
            const bool last = (i == kSamplesPerBatch - 1);
            ImuRaw r;   // as sent (includes the simulated tremor in the sim firmware)
            memcpy(r.g, out[i].g, sizeof(r.g));
            memcpy(r.a, out[i].a, sizeof(r.a));
            printCsv(b.seq0 + i, last, b.t_us, r, g[i], out[i].bits);
        }
    }
}

void loop() {
    wdtFeed();
    Battery_Update(millis());
    ble::setBattery(Battery_Percent());
    serviceDrv();
    ledUpdate();
    pollSerial();
    serviceBle();
    serviceLog();

    if (err_code == kErrImuInit) {
        Haptic_Drive(false);
        if (millis() - imu_retry_ms < kImuRetryMs) return;
        imu_retry_ms = millis();
        if (!imuInit()) return;
        err_code = kErrNone;
        Serial.println("# IMU init ok");
    }

    ImuBatch b;
    for (;;) {
        const bool profiling = prof_left > 0;
        const uint32_t cyc0 = profiling ? dwtCycles() : 0;
        bool worked = false;
        const bool got = imuPoll(&b, &worked);
        // A batch takes several polls; those that only find the DMA still running are idle time
        if (profiling && worked) prof_imu_cyc += dwtCycles() - cyc0;
        if (!got) break;
        processBatch(b, profiling, prof_imu_cyc);
        prof_imu_cyc = 0;
    }
}
