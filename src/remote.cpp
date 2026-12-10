#include "remote.h"

#include <Arduino.h>
#include <stdlib.h>

#include "i2cbus.h"
#include "motor.h"
#include "net.h"

static const uint32_t TIMEOUT_MS = 500;  // remote mode: no command this long = stop

int16_t remoteSpeed = 500;
bool forceStop = false;
bool lineFollowMode = false;
static char drive = ' ';        // current drive key, ' ' = stopped
static uint32_t lastCmdMs = 0;  // when the last command arrived

// "!..." command: "p50" speed in %, else force read one sensor and send it right away.
// "t1".."t6" ToF, "c1".."c5" colour, "i" INA, "m" mag, "sl"/"sr" motor CS
static void command(const char *s) {
  if (s[0] == 'p') {
    int p = constrain(atoi(s + 1), 0, 100);
    remoteSpeed = MOTOR_MAX * p / 100;
    return;
  }

  int n = s[1] - '0';
  if (s[0] == 't' && n >= 1 && n <= 6) {
    uint32_t start = millis();
    tofNew[n - 1] = false;  // wait for a fresh frame, up to 100 ms
    while (!tofNew[n - 1] && millis() - start < 100) tofRead(n);
  }
  if (s[0] == 'c') colorRead(n);
  if (s[0] == 'i') inaRead();
  if (s[0] == 'm') magRead();
  if (s[0] == 's' && s[1] == 'l') motorCsRead(MOTOR_LEFT);
  if (s[0] == 's' && s[1] == 'r') motorCsRead(MOTOR_RIGHT);
  netSendData();
}

void remoteRead() {
  char buf[16];
  while (netReadCommand(buf, sizeof(buf)) > 0) {
    lastCmdMs = millis();
    if (buf[0] == '!') { command(buf + 1); continue; }

    char c = buf[0];
    if (c == 'x') forceStop = true;
    if (c == 'r') { forceStop = false; drive = ' '; }  // release, stay stopped
    if (c == '1') { lineFollowMode = false; drive = ' '; }  // remote mode, start stopped
    if (c == '2') { lineFollowMode = true; drive = ' '; }   // line follow mode
    if (strchr("wasdqezc ", c)) drive = c;
  }
}

void remoteDrive() {
  if (millis() - lastCmdMs > TIMEOUT_MS) drive = ' ';  // link lost: stop

  int16_t sp = remoteSpeed;            // straight
  int16_t turn = remoteSpeed * 7 / 10;  // spin in place
  int16_t inner = remoteSpeed * 3 / 10; // inner wheel in an arc

  switch (drive) {
    case 'w': motorSet(MOTOR_LEFT, sp);     motorSet(MOTOR_RIGHT, sp);     break;  // forward
    case 's': motorSet(MOTOR_LEFT, -sp);    motorSet(MOTOR_RIGHT, -sp);    break;  // back
    case 'a': motorSet(MOTOR_LEFT, -turn);  motorSet(MOTOR_RIGHT, turn);   break;  // spin left in place
    case 'd': motorSet(MOTOR_LEFT, turn);   motorSet(MOTOR_RIGHT, -turn);  break;  // spin right in place
    case 'q': motorSet(MOTOR_LEFT, inner);  motorSet(MOTOR_RIGHT, sp);     break;  // W+A: forward, curve left
    case 'e': motorSet(MOTOR_LEFT, sp);     motorSet(MOTOR_RIGHT, inner);  break;  // W+D: forward, curve right
    case 'z': motorSet(MOTOR_LEFT, -inner); motorSet(MOTOR_RIGHT, -sp);    break;  // S+A: back, curve left
    case 'c': motorSet(MOTOR_LEFT, -sp);    motorSet(MOTOR_RIGHT, -inner); break;  // S+D: back, curve right
    default:  motorsStop(); break;                                                 // ' ', timeout: stop
  }
}
