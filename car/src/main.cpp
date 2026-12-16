#include <Arduino.h>

#include "pins.h"                       // our pin map
#include "motor.h"                      // motor PWM + direction
#include "encoder.h"                    // wheel encoders (PCNT)
#include "i2cbus.h"                     // I2C through the two muxes
#include "net.h"                        // WiFi to the base C3
#include "remote.h"                     // keys: modes, force stop, w a s d
#include "linefollow.h"                 // line follow mode

static uint32_t lastFtm = 0;  // last FTM start (ms)
static uint32_t lastSend = 0; // last packet to the base (ms)
static bool wasLineFollow = false;  // line follower ran last loop (reset it when it starts again)

void setup() {
  motorsBegin();    // first: driver pins LOW, PWM at 0: motors stay off from here on
  encodersBegin();  // encoder pins, PCNT + rpm timer
  netBegin();       // starts joining the base hotspot in the background

  i2cBegin();       // I2C + both muxes off
  sensorsBegin();   // only sensors with a bus set (a few s: ToF firmware upload)

  // First values, sent with the first packet
  sensorsReadAll();
  motorCsRead(MOTOR_LEFT);
  motorCsRead(MOTOR_RIGHT);
}

void loop() {
  uint32_t now = millis();

  // Drive: force stop beats everything, then auto or remote
  remoteRead();  // keys from the base
  if (forceStop) {
    motorsStop();
  } else if (lineFollowMode) {        // line follower (reads its own sensors, sent below)
    if (!wasLineFollow) lineStart();  // just switched on, or force stop released
    lineFollow();
  } else {
    remoteDrive();              // remote part: w a s d
  }
  wasLineFollow = lineFollowMode && !forceStop;
  magUpdate();  // compass 5 Hz
  tofUpdate();  // one ToF every 20 ms, round robin

  // Anything read this loop (auto code, force read, FTM) goes out now, with encoders + rssi.
  // Read twice in one loop = only the newest is sent.
  // Nothing read for 200 ms = send encoders + rssi anyway: the base learns the car's
  // address from our packets and sends no keys until it has one.
  if (netSendNew()) lastSend = now;
  else if (now - lastSend >= 200 && netSendData()) lastSend = now;

  // Once a second: new FTM distance measurement, battery, and the colours for the page
  // (line follow mode reads the colours itself, all the time)
  if (now - lastFtm >= 1000) {
    lastFtm = now;
    netFtmStart();
    inaRead();
    if (!lineFollowMode) for (uint8_t n = 1; n <= NUM_COLOR; n++) colorRead(n);
  }
}
