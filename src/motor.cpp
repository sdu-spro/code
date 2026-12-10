#include "motor.h"

#include <Arduino.h>

// Motor pins (from pins.h). Wrong direction? Swap INA/INB.
static const uint8_t leftPwm = PIN_MOTOR_L_PWM;
static const uint8_t leftIna = PIN_MOTOR_L_INA;
static const uint8_t leftInb = PIN_MOTOR_L_INB;
static const uint8_t rightPwm = PIN_MOTOR_R_PWM;
static const uint8_t rightIna = PIN_MOTOR_R_INA;
static const uint8_t rightInb = PIN_MOTOR_R_INB;
static const uint8_t leftCs = PIN_MOTOR_L_CS;
static const uint8_t rightCs = PIN_MOTOR_R_CS;
static const uint8_t selPin = PIN_MOTOR_SEL;

// SEL level that makes CS show forward current. CS ~0 while driving forward? Flip it.
static const uint8_t SEL_FORWARD = HIGH;

static int16_t leftSpeed, rightSpeed;  // last set speed, for SEL

uint32_t leftCsMv, rightCsMv;
bool leftCsNew, rightCsNew;

void motorsBegin() {
  ledcAttach(leftPwm, MOTOR_PWM_FREQ, MOTOR_PWM_BITS);
  ledcAttach(rightPwm, MOTOR_PWM_FREQ, MOTOR_PWM_BITS);
  ledcWrite(leftPwm, 0);
  ledcWrite(rightPwm, 0);
}

// Set one driver
// pwm/ina/inb: that driver's pins (leftPwm.. or rightPwm..)
// speed: -1023..1023, + forward, - reverse, 0 brake
static void driverSet(uint8_t pwm, uint8_t ina, uint8_t inb, int16_t speed) {
  speed = constrain(speed, -MOTOR_MAX, MOTOR_MAX);
  digitalWrite(ina, speed > 0);  // forward
  digitalWrite(inb, speed < 0);  // reverse (both low = brake)
  ledcWrite(pwm, abs(speed));
}

// side: MOTOR_LEFT or MOTOR_RIGHT
// speed: -1023..1023, + forward, - reverse, 0 brake
void motorSet(MotorSide side, int16_t speed) {
  if (side == MOTOR_LEFT) {
    driverSet(leftPwm, leftIna, leftInb, speed);
    leftSpeed = speed;
  } else {
    driverSet(rightPwm, rightIna, rightInb, speed);
    rightSpeed = speed;
  }
}

// Average of 8 reads in mV (smooths PWM ripple)
static uint32_t csAverage(uint8_t pin) {
  uint32_t sum = 0;
  for (int i = 0; i < 8; i++) sum += analogReadMilliVolts(pin);
  return sum / 8;
}

void motorCsRead(MotorSide side) {
  if (side == MOTOR_LEFT) {
    digitalWrite(selPin, leftSpeed >= 0 ? SEL_FORWARD : !SEL_FORWARD);
    delayMicroseconds(50);  // let CS settle after SEL change
    leftCsMv = csAverage(leftCs);
    leftCsNew = true;
  } else {
    digitalWrite(selPin, rightSpeed >= 0 ? SEL_FORWARD : !SEL_FORWARD);
    delayMicroseconds(50);
    rightCsMv = csAverage(rightCs);
    rightCsNew = true;
  }
}

void motorsStop() {
  motorSet(MOTOR_LEFT, 0);
  motorSet(MOTOR_RIGHT, 0);
}
