// Wheel encoders. Read encoder.h first: it explains A/B signals, x4 counting and PCNT.

#include "encoder.h"

#include <Arduino.h>
#include <Ticker.h>            // Ticker = "call this function every X ms" in the background
#include <driver/pulse_cnt.h>  // ESP32 hardware pulse counter (PCNT)
// Encoder pins (from pins.h), index = MotorSide.
// A wheel counting the wrong way (negative when driving forward)? Swap its A and B here.
// Motors crossed over (see motor.cpp): the left wheel's encoder comes in on J13 (OUT_A1/B1),
// the right wheel's on J14 (OUT_A2/B2; that input path reads nothing yet, board fault).
// Left: A1/B1 in this order counted +92 rpm while the left wheel turned backwards, so this order
// gives backwards = negative, forward = positive.
struct EncoderPins {
  uint8_t a, b;
};
static const EncoderPins encPins[2] = {
    {PIN_OUT_A1, PIN_OUT_B1},  // MOTOR_LEFT
    {PIN_OUT_A2, PIN_OUT_B2},  // MOTOR_RIGHT, unverified: J14 encoder reads nothing
};

static const uint32_t RPM_PERIOD_MS = 20;  // recalculate rpm every 20 ms (50 times a second)

// A "handle" is the ESP32's name tag for a hardware counter we set up; we pass it back
// whenever we want to read or clear that counter. One counter per wheel (index = MotorSide).
static pcnt_unit_handle_t enc[2];

static Ticker rpmTicker;  // calls rpmUpdate() every 20 ms
static int32_t last[2];   // count at the previous rpm update
static uint32_t lastUs;   // time of the previous rpm update, in microseconds (us)

// Latest rpm. "volatile" = written by the timer task, read by loop(): always read it fresh.
static volatile float rpm[2];

// Set up one PCNT counter for one encoder (pins A and B). Returns nullptr if it failed.
static pcnt_unit_handle_t encoderSetup(uint8_t pinA, uint8_t pinB) {
  // The counter itself. In hardware it only goes from -32767 to +32767 (16 bit).
  // accum_count = 1: every time it hits a limit, the driver adds that amount to a
  // software total and starts again from 0, so our total can go far beyond 32767.
  pcnt_unit_config_t cfg = {};
  cfg.low_limit = -32767;
  cfg.high_limit = 32767;
  cfg.flags.accum_count = 1;
  pcnt_unit_handle_t unit = nullptr;
  if (pcnt_new_unit(&cfg, &unit) != ESP_OK) return nullptr;  // no free counter: give up

  // Glitch filter: ignore any pulse shorter than 1000 ns (= 1 us).
  // Motors make electrical noise; real encoder pulses are much longer than 1 us.
  pcnt_glitch_filter_config_t filter = {1000};
  pcnt_unit_set_glitch_filter(unit, &filter);

  // A counter has "channels". Each channel watches one "edge" pin (counts its flips)
  // and one "level" pin (its state, 0 or 1, decides count up or count down).
  // To count every flip of both signals (x4) we use two channels:

  // Channel a: counts flips of A, looks at B to know the direction
  pcnt_chan_config_t cfgA = {};
  cfgA.edge_gpio_num = pinA;
  cfgA.level_gpio_num = pinB;

  // Channel b: counts flips of B, looks at A to know the direction
  pcnt_chan_config_t cfgB = {};
  cfgB.edge_gpio_num = pinB;
  cfgB.level_gpio_num = pinA;

  pcnt_channel_handle_t a, b;
  pcnt_new_channel(unit, &cfgA, &a);
  pcnt_new_channel(unit, &cfgB, &b);

  // The counting rules.
  // set_edge_action(channel, what to do when its pin goes 0->1, what to do when it goes 1->0)
  // set_level_action(channel, if the other pin is 1, if the other pin is 0)
  //   KEEP = use the edge action as it is, INVERSE = do the opposite (up <-> down)
  // Together these 4 lines give: every flip of A or B = +1 forward, -1 backward.
  pcnt_channel_set_edge_action(a, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
  pcnt_channel_set_level_action(a, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
  pcnt_channel_set_edge_action(b, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
  pcnt_channel_set_level_action(b, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

  // "Watch points" make the counter tell the driver when it reaches a limit.
  // accum_count (above) needs these to add up the overflows.
  pcnt_unit_add_watch_point(unit, 32767);
  pcnt_unit_add_watch_point(unit, -32767);

  // Switch it on. From here the hardware counts by itself, no code needed.
  pcnt_unit_enable(unit);
  pcnt_unit_start(unit);
  return unit;
}

static void rpmUpdate();  // "this function exists further down", so encodersBegin can use it

void encodersBegin() {
  for (int s = 0; s < 2; s++) {
    pinMode(encPins[s].a, INPUT_PULLUP);
    pinMode(encPins[s].b, INPUT_PULLUP);
    enc[s] = encoderSetup(encPins[s].a, encPins[s].b);
    if (!enc[s]) return;  // setup failed: counts stay 0, no rpm
  }

  lastUs = micros();                              // starting time for the first rpm update
  rpmTicker.attach_ms(RPM_PERIOD_MS, rpmUpdate);  // from now on: rpmUpdate() every 20 ms
}

// Read the counter: total counts since start (including overflows)
int32_t encoderCount(MotorSide side) {
  int value = 0;
  if (enc[side]) pcnt_unit_get_count(enc[side], &value);
  return value;
}

// Counts in a time span -> rpm.
//   counts / ENC_COUNTS_PER_REV = wheel turns in that time
//   60e6 = 60,000,000 us in one minute, so x 60e6 / us = turns per minute
// Example: 70 counts in 20,000 us -> 70 / 4192 x 60e6 / 20000 = ~50 rpm
static float toRpm(int32_t counts, uint32_t us) {
  return counts / ENC_COUNTS_PER_REV * 60e6f / us;
}

// Called by the Ticker every 20 ms, in a background task (core 0), not by loop().
// Keep it short: no delay, I2C or Serial here, or the other background jobs get stuck.
static void rpmUpdate() {
  uint32_t now = micros();  // measure the real time passed, the Ticker is not exactly 20 ms
  for (int s = 0; s < 2; s++) {
    int32_t count = encoderCount((MotorSide)s);
    rpm[s] = toRpm(count - last[s], now - lastUs);  // counts since last time / time since last time
    last[s] = count;                                // remember for next time
  }
  lastUs = now;
}

// Latest rpm (at most 20 ms old), call any time
float encoderRpm(MotorSide side) {
  return rpm[side];
}