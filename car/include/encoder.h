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

// Call once in setup(). Sets the encoder pins to INPUT_PULLUP, both counters to 0, starts
// counting and starts the 20 ms rpm timer.
void encodersBegin();

// How many counts make one full turn of the wheel.
// FIT0185 motor: 16 counts per motor turn x 131:1 gearbox (the motor turns 131 times
// for 1 wheel turn) = 2096 counts per wheel turn on paper, but on the car the right
// wheel showed double its real speed with 2096, so it is 4192 (x4 counting of 32 edges).
// Check it: mark the wheel, turn it exactly once by hand, look at encL/encR on the PC.
// Also change ENC_CPR in BASE/pc/car_view.html (position on the map).
constexpr float ENC_COUNTS_PER_REV = 4192.0f;

// Total counts since start. + = forward, - = backward.
// Example: 8384 = the wheel turned forward 2 full turns.
int32_t encoderCount(MotorSide side);

// Current wheel speed in rpm, + = forward, - = backward.
// Recalculated every 20 ms in the background, so it is always fresh: call any time.
float encoderRpm(MotorSide side);