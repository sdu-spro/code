#include "remote.h"

#include <Arduino.h>
#include <stdlib.h>

#include "i2cbus.h"
#include "motor.h"
#include "net.h"

static const uint32_t TIMEOUT_MS = 500;  // remote mode: no command this long = stop

int16_t remoteSpeed = 500;
bool forceStop = false;
bool lineFollowMode = false;  // power-up: remote mode, stopped until the base sends a key
static char drive = ' ';        // current drive key, ' ' = stopped
static uint32_t lastCmdMs = 0;  // when the last command arrived

// "!..." command: "p50" speed in %, "mi" / "ti" restart the compass / failed ToFs,
// else force read one sensor and send it right away:
// "t1".."t5" ToF, "c1".."c4" colour, "i" INA, "m" mag, "sl"/"sr" motor CS
static void command(const char *s) {
  if (s[0] == 'p') {
    int p = constrain(atoi(s + 1), 0, 100);
    remoteSpeed = MOTOR_MAX * p / 100;
    return;
  }
  // compass: "mi" re-check (plugged in later, no reboot needed)
  if (s[0] == 'm' && s[1] == 'i') {
    magBegin();
    return;
  }
  // ToF: "ti" start the ones that failed (blocks a few s each)
  if (s[0] == 't' && s[1] == 'i') {
    tofRetry();
    return;
  }

  int n = s[1] - '0';
  if (s[0] == 't' && n >= 1 && n <= NUM_TOF) {
    uint32_t start = millis();
    tofNew[n - 1] = false;  // wait for a fresh frame, up to 100 ms
    while (!tofNew[n - 1] && millis() - start < 100) tofRead(n);
  }
  if (s[0] == 'c') colorRead(n);
  if (s[0] == 'i') inaRead();
  if (s[0] == 'm') magRead();
  if (s[0] == 's' && (s[1] == 'l' || s[1] == 'r')) motorCsRead(s[1] == 'l' ? MOTOR_LEFT : MOTOR_RIGHT);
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
  if (drive != ' ' && millis() - lastCmdMs > TIMEOUT_MS) drive = ' ';  // link lost: stop

  int16_t sp = remoteSpeed;            // straight
  int16_t turn = remoteSpeed * 7 / 10;  // pivot
  int16_t inner = remoteSpeed * 3 / 10; // inner wheel in an arc

  // Forward only (see motor.h): no reverse, so A/D pivot on the inner wheel (stopped)
  // and S / S+A / S+D stop.
  int16_t l = 0, r = 0;
  switch (drive) {
    case 'w': l = sp;     r = sp;     break;  // forward
    case 'a': l = 0;      r = turn;   break;  // pivot left: left wheel stopped
    case 'd': l = turn;   r = 0;      break;  // pivot right: right wheel stopped
    case 'q': l = inner;  r = sp;     break;  // W+A: forward, curve left
    case 'e': l = sp;     r = inner;  break;  // W+D: forward, curve right
    default:  break;                          // ' ', s, z, c, timeout: stop
  }
  motorSet(MOTOR_LEFT, l);
  motorSet(MOTOR_RIGHT, r);
}
