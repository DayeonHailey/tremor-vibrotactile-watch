#ifndef HAPTIC_DRIVER_H
#define HAPTIC_DRIVER_H

// DRV2605L driver (FIRMWARE_SPEC §6). No decision logic: takes on/off only.

#include <stdint.h>

// false if the DRV2605L does not answer or reports a wrong device ID (err_code DRV, BLE_SPEC §7)
bool Haptic_Init();
// Reads the device ID and checks that the LRA configuration is still there. Call about once per second;
// false → call Haptic_Init again (a chip that reset on its own answers but has lost its configuration).
bool Haptic_Check();
uint16_t Haptic_I2cErrors();
// Call every sample. on → RTP level (Haptic_SetLevel); on → off → RTP 0, then standby after kBrakeMs.
// Writes I2C only when the state changes.
void Haptic_Drive(bool on);
// Whether the motor is actually being driven (VIB_ON bit)
bool Haptic_IsActive();
// RTP drive level 0–127 (full scale = the 1.8 V clamp). Takes effect at once if the motor is running.
void Haptic_SetLevel(uint8_t level);

#endif
