#pragma once
// Pin map for the car, FireBeetle 2 ESP32-S3.
// Values are GPIO numbers; the comment is the label printed on the board.

#include <stdint.h>

// Which side of the car (used by motor.h and encoder.h)
enum MotorSide : uint8_t { MOTOR_LEFT = 0, MOTOR_RIGHT = 1 };

// ---- I2C bus (TCA9548A sensor hub: ToF, colour, INA219, LIS2MDL) ----
constexpr uint8_t PIN_I2C_SDA   = 1;   // SDA
constexpr uint8_t PIN_I2C_SCL   = 2;   // SCL
constexpr uint8_t PIN_TOF_XSHUT = 3;   // D2  (strapping pin, fine as output)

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
constexpr int8_t BUS_TOF1 = -1;
constexpr int8_t BUS_TOF2 = -1;
constexpr int8_t BUS_TOF3 = -1;
constexpr int8_t BUS_TOF4 = -1;
constexpr int8_t BUS_TOF5 = -1;
constexpr int8_t BUS_TOF6 = -1;
constexpr int8_t BUS_COLOR1 = -1;
constexpr int8_t BUS_COLOR2 = -1;
constexpr int8_t BUS_COLOR3 = -1;
constexpr int8_t BUS_COLOR4 = -1;
constexpr int8_t BUS_COLOR5 = -1;
constexpr int8_t BUS_INA = -1;
constexpr int8_t BUS_MAG = -1;

// ---- I2C device addresses (7-bit) ----
constexpr uint8_t ADDR_TOF = 0x29;    // VL53L5CX (0x52/0x53 in 8-bit)
constexpr uint8_t ADDR_COLOR = 0x29;  // TCS34725, same as ToF: own channel each
constexpr uint8_t ADDR_INA = 0x40;    // INA219
constexpr uint8_t ADDR_MAG = 0x1E;    // LIS2MDL

// ---- Pin groups (used by pinsBegin / outputsLow in io.h) ----
constexpr uint8_t OUTPUT_PINS[] = {
    PIN_MOTOR_R_INA, PIN_MOTOR_R_INB,
    PIN_MOTOR_L_INA, PIN_MOTOR_L_INB,
    PIN_MOTOR_SEL, PIN_TOF_XSHUT,
};
constexpr uint8_t COUNTER_PINS[] = {PIN_OUT_A1, PIN_OUT_B1, PIN_OUT_A2, PIN_OUT_B2};  // PCNT
constexpr uint8_t ADC_PINS[]     = {PIN_MOTOR_R_CS, PIN_MOTOR_L_CS};
constexpr uint8_t PWM_PINS[]     = {PIN_MOTOR_R_PWM, PIN_MOTOR_L_PWM};                // LEDC

// Free: GPIO0 (D9, boot pin), GPIO47 (D14), GPIO11 (A5),
//       GPIO17/15/16 (SCK/MOSI/MISO), GPIO43/44 (TX/RX)
