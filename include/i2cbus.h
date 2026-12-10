#pragma once
// I2C through two TCA9548A muxes (0x70, 0x71) = 16 buses, plus all sensors on them.
// bus 0..7 = mux 0x70 ch 0..7, bus 8..15 = mux 0x71 ch 0..7 (map in pins.h)
// Use only from loop() (one core), never from a Ticker.

#include <stdint.h>

// Start Wire at 400 kHz, all mux channels off.
void i2cBegin();

// Connect one bus, all others off. False if bus is -1 (not set) or the mux didn't answer.
bool i2cSelect(int8_t bus);

// Disconnect all buses.
void i2cOff();

// Start every sensor whose bus is set (not -1). A failed one is skipped by its read.
// ToF XSHUT must be HIGH first. Takes a few seconds (ToF firmware upload).
void sensorsBegin();

// Read every sensor once (startup). ToFs get up to 200 ms in total for their first frame.
void sensorsReadAll();

// Latest values. Each read below updates only its own; the rest keep their last value.
extern int16_t tofMm[6][64];                        // tofMm[0] = ToF1, 64 zones in mm
extern int16_t tofCentre[6];                        // tofCentre[0] = ToF1, 4 middle zones avg in mm
extern uint16_t colR[5], colG[5], colB[5], colC[5];  // colR[0] = colour 1, raw
extern float busV, busMa;                           // INA219: volts, mA
extern float magX, magY, magZ;                      // LIS2MDL: uT

// Set true by each successful read, cleared by netSendData() after sending
extern bool tofNew[6], colorNew[5], inaNew, magNew;

// Read one sensor into its values above and set its new flag.
// Not started, or ToF with no new frame yet: nothing changes (flag tells if it read).
void tofRead(uint8_t n);    // n = 1..6 -> tofMm[n-1], tofCentre[n-1]
void colorRead(uint8_t n);  // n = 1..5 -> colR/G/B/C[n-1]
void inaRead();             // -> busV, busMa
void magRead();             // -> magX, magY, magZ
