#pragma once
// encoder = measures how far and how fast each front wheel has turned.
//
// What an encoder is:
//   On the back of each motor sits a small magnet disc with 2 sensors (Hall sensors)
//   next to it. As the motor spins, each sensor output flips between 0 and 1 (LOW/HIGH),
//   giving two square-wave signals called A and B:
//
//     A:  __|‾‾|__|‾‾|__|‾‾|__
//     B:  ___|‾‾|__|‾‾|__|‾‾|_      <- B is a quarter step behind A
//
//   Counting the flips tells how far the motor turned.
//   Which signal flips first tells the direction:
//     A before B = forward, B before A = backward.
//   Two signals shifted like this are called "quadrature".
//
// How we count ("x4"):
//   We count every flip of both signals, up and down: 4 counts per A/B cycle.
//   Forward adds +1 per flip, backward adds -1. So the count is like a tape measure:
//   it goes up when driving forward and back down when reversing.
//
// Who does the counting:
//   The signals flip thousands of times a second, far too fast to watch in loop().
//   The ESP32 has a built-in hardware counter for this called PCNT (Pulse CouNTer).
//   Once set up, it counts by itself and never misses a flip; we just read the number.
//
// Speed (rpm = revolutions per minute) is worked out every 20 ms in the background:
//   "how many counts since last time" / "how long since last time".

#include <stdint.h>

#include "pins.h"

// Call once in setup(), after pinsBegin(). Sets both counters to 0, starts counting
// and starts the 20 ms rpm timer.
void encodersBegin();

// How many counts make one full turn of the wheel.
// FIT0185 motor: 16 counts per motor turn x 131:1 gearbox (the motor turns 131 times
// for 1 wheel turn) = 2096 counts per wheel turn.
// Check it: mark the wheel, turn it exactly once by hand, look at encL/encR on the PC.
//   ~2096 = correct.  ~8384 (4x more) = set this to 8384.  Negative = see encoder.cpp.
constexpr float ENC_COUNTS_PER_REV = 2096.0f;

// Total counts since start (or since encoderReset). + = forward, - = backward.
// Example: 4192 = the wheel turned forward 2 full turns.
int32_t encoderCount(MotorSide side);

// Set that wheel's count back to 0 (e.g. "start measuring a distance from here").
void encoderReset(MotorSide side);

// Wheel turns since start/reset, e.g. 2.5 = two and a half turns.
// Distance driven = turns x wheel circumference (pi x wheel diameter).
float encoderRevs(MotorSide side);

// Current wheel speed in rpm, + = forward, - = backward.
// Recalculated every 20 ms in the background, so it is always fresh: call any time.
float encoderRpm(MotorSide side);
