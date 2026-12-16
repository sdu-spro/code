#include "motor.h"

#include <Arduino.h>

// One driver's pins (from pins.h)
struct MotorPins {
  uint8_t pwm, ina, inb, cs;
};

// Index = MotorSide. Motors crossed over: the left wheel's motor is plugged into J13 (driver
// U11, the board's "R" pins) and the right wheel's into J14 (U10, the "L" pins). encoder.cpp
// is crossed to match.
// Forward-only car: forward always uses INA (high side A + low side B), the half of both
// VNH7070BAS drivers that works reliably; the INB half (reverse) does not. So do NOT swap
// INA/INB here to fix a wheel turning the wrong way: swap that motor's two wires instead.
static const MotorPins motorPins[2] = {
    {PIN_MOTOR_R_PWM, PIN_MOTOR_R_INA, PIN_MOTOR_R_INB, PIN_MOTOR_R_CS},  // MOTOR_LEFT
    {PIN_MOTOR_L_PWM, PIN_MOTOR_L_INA, PIN_MOTOR_L_INB, PIN_MOTOR_L_CS},  // MOTOR_RIGHT
};

// SEL level that makes CS show forward current. CS ~0 while driving forward? Flip it.
static const uint8_t SEL_FORWARD = HIGH;

static int16_t motorSpeed[2];  // last set speed per side, for SEL

uint32_t motorCsMv[2];
bool motorCsNew[2];

// Pin level first, then OUTPUT: the pin never glitches HIGH
static void outputLow(uint8_t pin) {
  digitalWrite(pin, LOW);
  pinMode(pin, OUTPUT);
}

void motorsBegin() {
  analogReadResolution(12);
  for (const MotorPins &m : motorPins) {
    outputLow(m.ina);  // INA = INB = LOW: brake
    outputLow(m.inb);
    ledcAttach(m.pwm, MOTOR_PWM_FREQ, MOTOR_PWM_BITS);
    ledcWrite(m.pwm, 0);
    analogSetPinAttenuation(m.cs, ADC_11db);  // CS: 0..~3.1 V
  }
  outputLow(PIN_MOTOR_SEL);
}

// side: MOTOR_LEFT or MOTOR_RIGHT
// speed: -1023..1023, + forward, - reverse, 0 brake
void motorSet(MotorSide side, int16_t speed) {
  const MotorPins &m = motorPins[side];
  speed = constrain(speed, MOTOR_FORWARD_ONLY ? 0 : -MOTOR_MAX, MOTOR_MAX);  // reverse -> brake
  digitalWrite(m.ina, speed > 0);  // forward
  digitalWrite(m.inb, speed < 0);  // reverse (both low = brake)
  ledcWrite(m.pwm, abs(speed));
  motorSpeed[side] = speed;
}

// SEL picks which high side CS reports: SEL_FORWARD = the INA side (high side A).
// Average of 8 reads in mV smooths the PWM ripple.
void motorCsRead(MotorSide side) {
  if (!MOTOR_CS_ENABLED) return;  // off (motor.h)
  bool sideA = motorSpeed[side] >= 0;
  digitalWrite(PIN_MOTOR_SEL, sideA ? SEL_FORWARD : !SEL_FORWARD);
  delayMicroseconds(50);  // let CS settle after SEL change
  uint32_t sum = 0;
  for (int i = 0; i < 8; i++) sum += analogReadMilliVolts(motorPins[side].cs);
  motorCsMv[side] = sum / 8;
  motorCsNew[side] = true;
}

void motorsStop() {
  motorSet(MOTOR_LEFT, 0);
  motorSet(MOTOR_RIGHT, 0);
}
