#pragma once
// Motor speed (PWM) and direction (INA/INB).
// INA INB: 1 0 = forward, 0 1 = reverse, 0 0 = brake
// Motor: DFRobot FIT0185, 12 V, 131:1, 83 rpm no load, 7 A stall

#include <stdint.h>

#include "pins.h"

constexpr uint32_t MOTOR_PWM_FREQ = 20000;  // 20 kHz, silent
constexpr uint8_t  MOTOR_PWM_BITS = 10;     // duty 0..1023
constexpr int16_t  MOTOR_MAX      = (1 << MOTOR_PWM_BITS) - 1;
constexpr float    MOTOR_MAX_RPM  = 83.0f;  // wheel rpm at full duty, no load

// Attach PWM, motors stopped. Call after pinsBegin().
void motorsBegin();

// speed -1023..1023: + forward, - reverse, 0 brake
void motorSet(MotorSide side, int16_t speed);

// Brake both motors.
void motorsStop();

// Latest current-sense voltage in mV (CS pin), updated by motorCsRead().
// Higher = more motor current. mA = mV / CS resistor * driver ratio (see driver datasheet).
extern uint32_t leftCsMv, rightCsMv;
extern bool leftCsNew, rightCsNew;  // set by motorCsRead(), cleared by netSendData()

// Read one motor's CS into leftCsMv/rightCsMv and set its new flag.
// Sets the shared SEL pin to this motor's direction first.
void motorCsRead(MotorSide side);
