# tremor-vibrotactile-watch

Wrist-worn tremor-adaptive vibrotactile feedback device for tremor research.

## Objective

Constant vibration can be uncomfortable and may interfere with movement. This project tests whether
delivering vibrotactile feedback **only while tremor is present** (adaptive) affects motor task performance
in people with tremor, compared with no vibration and constant vibration.

## Method

- A 6-axis IMU on the wrist samples motion at 104 Hz.
- A real-time **tremor gate** on the MCU decides whether tremor is present, in three stages:
  spectral concentration of the gyro signal, a per-user amplitude threshold (calibrated per participant),
  and autocorrelation (periodicity) check.
- While the gate is on, a haptic driver vibrates an LRA motor against the wrist. Three modes are supported:
  no vibration, constant vibration, and adaptive (gate-controlled).
- Raw IMU data and gate status are streamed over BLE to a PC for logging during experiments.

## System Overview

```
 LSM6DS3TR-C IMU ──I2C──► nRF52840 (tremor gate, device state machine) ──I2C──► DRV2605L ──► LRA motor
   104 Hz, ±500 dps                         │
                                            └── BLE ──► PC (data logging)
```

## Custom PCB

The watch electronics are split into two rigid boards (about 26.8 × 37 mm for the main board).

| Component | Role |
|-----------|------|
| Seeed XIAO nRF52840 Sense | MCU with BLE and on-board LSM6DS3TR-C IMU |
| DRV2605L | Haptic driver for the LRA (RTP mode) |
| LRA motor (on motor mount PCB) | Vibrotactile actuator |
| 3.7 V battery | Powers the watch (USB can also be used) |
| Molex PicoBlade connectors | Board-to-board, battery, and motor connections |
| Soft-power jumper, ESD protection | Power control and protection on the user-switch line |

**Rendering of the v2 board**
<p align="center"><img src = hardware/images/v2_render.png width="250" /></p>

## Hardware Files
- **Schematic:**
  <br>
  <p align="center"><img src =hardware/images/schematic.png width="800" /></p>
- **PCB v1 (flexible PCB):**
  <br>
  <p align="center"><img src = hardware/images/pcb_v1.png width="500" /></p>
## Firmware

PlatformIO project (Arduino framework, board `xiaoblesense_adafruit`).

| Module | Function |
|--------|----------|
| `imu_handler` | IMU FIFO acquisition at 104 Hz |
| `tremor_gate` | Three-stage tremor detection (platform-independent) |
| `haptic_driver` | DRV2605L control |
| `device_state` | Device state machine (IDLE / STREAMING / TRIAL) and commands |
| `ble_link`, `icd` | BLE service and interface definition |
| `config_store` | Parameter storage in internal flash |
| `battery` | Battery voltage and charge status |
| `sim` | Simulated tremor for bench tests (`sim` build only) |
| `backup_log`, `qspi_flash` | Backup log of trial data in the on-board QSPI flash, USB dump |

```bash
pio run              # build
pio run -t upload    # flash the board (experiment firmware)
pio run -e sim -t upload   # bench firmware with the tremor simulation (never for experiments)
```
