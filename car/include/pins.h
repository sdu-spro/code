#pragma once
// Pin map for the car, FireBeetle 2 ESP32-S3.
// Values are GPIO numbers; the comment is the label printed on the board.

#include <stdint.h>

// Which side of the car (used by motor.h and encoder.h)
enum MotorSide : uint8_t { MOTOR_LEFT = 0, MOTOR_RIGHT = 1 };

// ---- I2C bus (TCA9548A sensor hub: ToF, colour, INA219, LIS2MDL) ----
constexpr uint8_t PIN_I2C_SDA   = 1;   // SDA
constexpr uint8_t PIN_I2C_SCL   = 2;   // SCL
// No ToF XSHUT: on the car the ToF connectors' pin 5 (resettof, FireBeetle MISO / GPIO16) is
// pulled to GND by hand. Never drive GPIO16 HIGH: it would short to GND.
// Mux ~RESET pins on the real PCB (LOW = mux held in reset). The PCB has no pull-ups here
// or on the main SDA/SCL: the firmware drives these HIGH and uses the ESP's internal pull-ups.
constexpr uint8_t PIN_MUX_RESET1 = 17;  // SCK  -> U4 ~RESET
constexpr uint8_t PIN_MUX_RESET2 = 15;  // MOSI -> U3 ~RESET
constexpr uint32_t I2C_FREQ = 100000;   // 100 kHz: only the ESP's weak internal pull-ups on the bus

// ---- Right motor driver (CS1/PWM1/INA1/INB1/SEL1) ----
constexpr uint8_t PIN_MOTOR_R_PWM = 4;   // A0
constexpr uint8_t PIN_MOTOR_R_INA = 12;  // D12
constexpr uint8_t PIN_MOTOR_R_INB = 13;  // D11
constexpr uint8_t PIN_MOTOR_R_CS  = 5;   // A1  analog current sense (ADC1)

// ---- Left motor driver (CS2/PWM2/INA2/INB2/SEL2) ----
constexpr uint8_t PIN_MOTOR_L_PWM = 6;   // A2
constexpr uint8_t PIN_MOTOR_L_INA = 21;  // D13 (also the on-board LED)
constexpr uint8_t PIN_MOTOR_L_INB = 8;   // A3
constexpr uint8_t PIN_MOTOR_L_CS  = 10;  // A4  analog current sense (ADC1)

// SEL1(R) and SEL2(L) share one pin
constexpr uint8_t PIN_MOTOR_SEL = 14;    // D10

// ---- OUT_* nets (named as in the schematic) ----
constexpr uint8_t PIN_OUT_A1 = 18;  // D6
constexpr uint8_t PIN_OUT_B1 = 7;   // D5
constexpr uint8_t PIN_OUT_A2 = 38;  // D3
constexpr uint8_t PIN_OUT_B2 = 9;   // D7

// ---- I2C muxes (TCA9548A) ----
constexpr uint8_t MUX_A_ADDR = 0x70;  // bus 0..7  = channel 0..7
constexpr uint8_t MUX_B_ADDR = 0x71;  // bus 8..15 = channel 0..7

// ---- I2C bus map: which bus each device is on, -1 = not set yet ----
// From the built board's layout (PCB-i2c_new/pcb.kicad_pcb; the schematic there is newer
// and does NOT match the board):
//   U4 = mux 0x70: ch0-4 colour J7-J11, ch5 compass J12, ch6 INA219 (0x40), ch7 unused
//   U3 = mux 0x71: ch0 ToF J1, ch1 J2, ch2 J3, ch3 unused, ch4 J5, ch5 J6, ch6 J4, ch7 unused
// The whole sensor side (+3V3: muxes, sensors, INA219) comes from the buck converter on the
// 12 V battery: with only USB connected nothing answers.
constexpr int8_t BUS_MAIN = 16;  // straight on SDA/SCL: both muxes off
// Fitted sensors, in order: tofN / colourN in the data and on the PC page = entry N here.
// ToFs: 5, on J2-J6 (J1 empty: bus 8 = mux 0x71 ch0). J4 is on mux 0x71 ch6.
constexpr int NUM_TOF = 5;
constexpr int8_t TOF_BUS[NUM_TOF] = {9, 10, 14, 12, 13};
// Colours: 4, left -> right on J7, J8, J10, J11 (J9 = bus 2 holds the bus low, not used)
constexpr int NUM_COLOR = 4;
constexpr int8_t COLOR_BUS[NUM_COLOR] = {0, 1, 3, 4};
constexpr int8_t BUS_INA = 6;  // real PCB: mux 0x70 ch6 (found at 0x40 there), not the main bus
constexpr int8_t BUS_MAG = 5;  // J12 (mux 0x70 ch5)

// ---- I2C device addresses (7-bit) ----
constexpr uint8_t ADDR_TOF = 0x29;    // VL53L5CX (0x52/0x53 in 8-bit)
constexpr uint8_t ADDR_COLOR = 0x29;  // TCS34725, same as ToF: own channel each
constexpr uint8_t ADDR_INA = 0x40;    // INA219
constexpr uint8_t ADDR_MAG = 0x1E;    // LIS2MDL

// Pin setup: motor pins in motorsBegin (motor.cpp), encoder pins in encodersBegin (encoder.cpp),
// I2C and mux reset pins in i2cBegin (i2cbus.cpp).

// Free: GPIO0 (D9, boot pin), GPIO47 (D14), GPIO11 (A5), GPIO3 (D2, not on the PCB),
//       GPIO43/44 (TX/RX). Used by the PCB: GPIO17/15 mux resets, GPIO16 tied to GND.
