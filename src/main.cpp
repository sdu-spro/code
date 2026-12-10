#include <Arduino.h>

#include "pins.h"                       // our pin map
#include "io.h"                         // pinsBegin(), outputsLow()
#include "motor.h"                      // motor PWM + direction
#include "encoder.h"                    // wheel encoders (PCNT)
#include "i2cbus.h"                     // I2C through the two muxes
#include "net.h"                        // WiFi to the base C3
#include "remote.h"                     // keys: modes, force stop, w a s d
#include "linefollow.h"                 // line follow mode

static uint32_t lastFtm = 0;  // last FTM start (ms)
static bool wasLineFollow = false;  // line follower ran last loop (reset it when it starts again)

void setup() {
  pinsBegin();      // first: pin modes, outputs LOW (motors off)
  motorsBegin();    // PWM
  encodersBegin();  // PCNT + rpm timer

  digitalWrite(PIN_TOF_XSHUT, HIGH);  // wake the ToFs (LOW = off)
  delay(10);

  i2cBegin();      // I2C + both muxes off
  sensorsBegin();  // only sensors with a bus set

  netBegin();  // join the base hotspot in the background

  // First values, sent with the first packet once WiFi is up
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

  // Anything read this loop (auto code, force read, FTM) goes out now, with encoders + rssi.
  // Nothing read = nothing sent. Read twice in one loop = only the newest is sent.
  netSendNew();

  // Distance to the base: new FTM measurement every 1 s
  if (now - lastFtm >= 1000) {
    lastFtm = now;
    netFtmStart();
  }
}
