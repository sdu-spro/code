#include "io.h"

#include <Arduino.h>

#include "pins.h"

void pinsBegin() {
  for (uint8_t pin : OUTPUT_PINS) {
    digitalWrite(pin, LOW);  // set the level first so the pin never glitches HIGH
    pinMode(pin, OUTPUT);
  }

  for (uint8_t pin : COUNTER_PINS) {
    pinMode(pin, INPUT_PULLUP);
  }

  analogReadResolution(12);
  for (uint8_t pin : ADC_PINS) {
    analogSetPinAttenuation(pin, ADC_11db);
  }
}

void outputsLow() {
  for (uint8_t pin : OUTPUT_PINS) {
    digitalWrite(pin, LOW);
  }
}

uint32_t adcMilliVolts(uint8_t pin) {
  return analogReadMilliVolts(pin);
}
