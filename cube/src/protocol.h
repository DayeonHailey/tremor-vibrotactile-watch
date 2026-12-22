// Cube ↔ PC packets over the Nordic UART service. Little-endian, packed. PC side: pc/tremor_pc/core/cube.py
#pragma once
#include <stdint.h>

constexpr uint8_t kProtoVersion = 2;       // 1 = original 30-byte format
constexpr uint8_t kFwVersion[3] = {2, 1, 1};
constexpr uint32_t kSampleHz = 100;
constexpr int kSamplesPerPkt = 4;

enum PktType : uint8_t { PKT_DATA = 0x10, PKT_STATUS = 0x11, PKT_PONG = 0x12 };

enum SampleFlags : uint8_t {
    SF_IMU_VALID = 1 << 0,     // orientation and acceleration are from a working sensor
    SF_CALIBRATING = 1 << 1,   // sensor calibration running: orientation not usable yet
};

struct __attribute__((packed)) Sample {
    uint32_t t_us;        // cube clock (32.768 kHz crystal) when the IMU read started; wraps after 71.6 min
    int16_t  euler[3];    // heading, roll, pitch: 1/16 deg
    int16_t  quat[4];     // w x y z: 1/16384
    int16_t  accel[3];    // linear acceleration x y z: 0.01 m/s²
    uint16_t pressure[6]; // 12-bit ADC, sensors 1–6 in the original firmware's order
    int16_t  gyro[3];     // angular rate x y z: 1/16 deg/s (time alignment with the watch)
    uint8_t  flags;
};
static_assert(sizeof(Sample) == 43, "Sample");

struct __attribute__((packed)) DataPkt {
    uint8_t  type;
    uint32_t seq0;        // sample number of s[0]: +1 every 10 ms; a jump = samples lost
    Sample   s[kSamplesPerPkt];
};
static_assert(sizeof(DataPkt) == 177, "DataPkt");

enum ImuState : uint8_t { IMU_STARTING = 0, IMU_RUNNING = 1, IMU_FAULT = 2 };
enum StatusFlags : uint8_t {
    ST_CALIBRATING = 1 << 0,
    ST_CAL_STORED = 1 << 1,    // offsets in flash, restored at every start
    ST_CAL_SAVE_ERROR = 1 << 2,
};

struct __attribute__((packed)) StatusPkt {   // 1 Hz
    uint8_t  type;
    uint8_t  proto;
    uint8_t  fw[3];
    uint8_t  cube_no;
    uint32_t t_us;
    uint8_t  imu_state;
    uint8_t  cal[4];         // BNO055 calibration sys, gyro, accel, mag: 0–3
    uint8_t  flags;
    uint16_t battery_mv;
    uint8_t  battery_pct;
    uint16_t imu_restarts;   // since boot
    uint16_t i2c_errors;
    uint32_t missed;         // samples not taken in time
    uint32_t dropped;        // samples overwritten in the send queue
    uint16_t pin_mv[3];      // battery diagnosis: voltage at A0 (P0.02), at A7 (P0.31), VDD
};
static_assert(sizeof(StatusPkt) == 37, "StatusPkt");

struct __attribute__((packed)) PongPkt {
    uint8_t  type;
    uint32_t nonce;
    uint32_t t_us;
};

// PC → cube: always 5 bytes, command + u32 argument
enum Cmd : uint8_t { CMD_PING = 1, CMD_CALIB_START = 2, CMD_CALIB_CANCEL = 3 };
constexpr int kCmdLen = 5;
