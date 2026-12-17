#ifndef BATTERY_H
#define BATTERY_H

// Battery voltage of the XIAO nRF52840 Sense (BLE_SPEC §7 battery_mv, BAS level; S6).
// The Li-po reaches the XIAO BAT+ pad through SW2 and F1 (schematic v2). The XIAO measures it through its
// on-board divider (1 MΩ / 510 kΩ) on P0.31, which is switched in by driving P0.14 LOW.
// P0.14 is kept LOW all the time: with it HIGH (or floating) P0.31 would see the full battery voltage,
// above the 3.6 V the pin can take while charging.
// ~CHG (P0.17) of the BQ25100 charger is LOW while charging.

#include <stdint.h>

void     Battery_Init();
void     Battery_Update(uint32_t now_ms);   // call from loop; measures every kBatteryPeriodMs
uint16_t Battery_mV();                      // 0 before the first measurement
uint8_t  Battery_Percent();                 // 0–100 from a Li-po discharge curve (approximate)
bool     Battery_Charging();

// Li-po open-circuit voltage → %. Platform-independent, used by host tests.
uint8_t  Battery_PercentFromMv(uint16_t mv);

#endif
