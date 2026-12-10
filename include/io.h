#pragma once
// Sets up every pin by group (see pins.h). Call pinsBegin() first in setup(),
// then motorsBegin() and encodersBegin().

#include <stdint.h>

// outputs  -> OUTPUT, LOW
// counters -> INPUT_PULLUP (PCNT reads them, started by encodersBegin)
// ADCs     -> analog input, 12 bit, 0..~3.1 V
// PWMs     -> LEDC is attached by motorsBegin
void pinsBegin();

// Switch every output pin LOW (motors brake, ToF goes into shutdown).
void outputsLow();

// Current sense reading in millivolts (calibrated ADC).
uint32_t adcMilliVolts(uint8_t pin);
