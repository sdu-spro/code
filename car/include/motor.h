#pragma once
// Motor speed (PWM) and direction (INA/INB).
// INA INB: 1 0 = forward, 0 1 = reverse, 0 0 = brake
// Motor: DFRobot FIT0185, 12 V, 131:1, 83 rpm no load, 7 A stall

#include <stdint.h>

#include "pins.h"

constexpr uint32_t MOTOR_PWM_FREQ = 20000;  // 20 kHz, silent
constexpr uint8_t  MOTOR_PWM_BITS = 10;     // duty 0..1023
constexpr int16_t  MOTOR_MAX      = (1 << MOTOR_PWM_BITS) - 1;

// Forward only: the reverse half (INB) of both drivers is unreliable on this board, so any
// negative speed brakes instead. Remote keys and the line follower are written for this.
constexpr bool MOTOR_FORWARD_ONLY = true;

// Set up the driver pins (INA/INB/SEL outputs LOW, PWM at 0, CS as ADC inputs): motors
// stopped. Call first in setup().
void motorsBegin();

// speed -1023..1023: + forward, - reverse (brake while MOTOR_FORWARD_ONLY), 0 brake
void motorSet(MotorSide side, int16_t speed);

// Brake both motors.
void motorsStop();

// Driver current sense (CS pins). false = off: motorCsRead() does nothing, so no CS values
// in the packets ("!sl"/"!sr" just send the rest). Set true to measure motor current again.
constexpr bool MOTOR_CS_ENABLED = false;

// Latest current-sense voltage in mV (CS pin), updated by motorCsRead().
// Higher = more motor current. mA = mV / CS resistor * driver ratio (see driver datasheet).
// Index = MotorSide.
extern uint32_t motorCsMv[2];
extern bool motorCsNew[2];  // set by motorCsRead(), cleared by netSendData()

// Read one motor's CS into motorCsMv[side] and set its new flag.
// Sets the shared SEL pin to this motor's direction first.
void motorCsRead(MotorSide side);
