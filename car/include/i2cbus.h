#pragma once
// I2C through two TCA9548A muxes (0x70, 0x71) = 16 buses, plus all sensors on them.
// bus 0..7 = mux 0x70 ch 0..7, bus 8..15 = mux 0x71 ch 0..7, BUS_MAIN (16) = straight on
// SDA/SCL with both muxes closed (map in pins.h)
// Use only from loop() (one core), never from a Ticker.

#include <stdint.h>

#include "pins.h"  // NUM_TOF, NUM_COLOR

// Release the mux resets, start Wire at I2C_FREQ (100 kHz, pins.h), all mux channels off.
void i2cBegin();

// Connect one bus, all others off. False if bus is -1 (not set) or its mux didn't answer.
// BUS_MAIN is always true (no mux needed).
// A channel that holds SDA/SCL low is marked stuck and never selected again.
bool i2cSelect(int8_t bus);

// Disconnect all buses.
void i2cOff();

// Start every sensor whose bus is set (not -1). A failed one is skipped by its read.
// Takes a few seconds (ToF firmware upload).
void sensorsBegin();

// Read every sensor once (startup). ToFs get up to 200 ms in total for their first frame.
void sensorsReadAll();

// Latest values. Each read below updates only its own; the rest keep their last value.
extern int16_t tofMm[NUM_TOF][64];                  // tofMm[0] = ToF1, 64 zones in mm
extern int16_t tofCentre[NUM_TOF];                  // tofCentre[0] = ToF1, 4 middle zones avg in mm
extern uint16_t colR[NUM_COLOR], colG[NUM_COLOR], colB[NUM_COLOR], colC[NUM_COLOR];  // colR[0] = colour 1, raw
extern float busV, busMa;                           // INA219: volts, mA
extern float magX, magY, magZ;                      // LIS2MDL: uT

// Set true by each successful read, cleared by netSendData() after sending
extern bool tofNew[NUM_TOF], colorNew[NUM_COLOR], inaNew, magNew;

// Read one sensor into its values above and set its new flag.
// Not started, or ToF with no new frame yet: nothing changes (flag tells if it read).
void tofRead(uint8_t n);    // n = 1..NUM_TOF -> tofMm[n-1] (0 = no valid target), tofCentre[n-1]
void colorRead(uint8_t n);  // n = 1..NUM_COLOR -> colR/G/B/C[n-1]
void inaRead();             // -> busV, busMa
void magRead();             // -> magX, magY, magZ (calibrated), magHeading

// Compass on J12. Calibration values: mag_cal.h (applied in magRead, i2cbus.cpp).
// magBegin: (re)start the LIS2MDL now, no reboot needed (plugged in later, "!mi"). True = found.
// magUpdate: call every loop; reads 5 Hz. Not found yet: tries again every 1 s.
extern float magHeading;    // deg, 0 north, 90 east
bool magBegin();
void magUpdate();

void tofRetry();   // "!ti": start every ToF that failed at boot (a few s each if found)
void tofUpdate();  // every loop: reads one ToF each 20 ms (round robin)
