#pragma once
// Keys from the base over WiFi (net.h):
// 1 remote mode, 2 line follow mode, x force stop (latched), r release,
// w/s forward/back, a/d spin in place, q/e forward arc left/right,
// z/c back arc left/right, space stop (remote mode only).
// "!p50" speed 0..100 %.
// "!t3" force read: t1..t6 ToF, c1..c5 colour, i INA, m mag, sl/sr motor CS.
// Remote mode: no command for 500 ms = stop (link lost).

#include <stdint.h>

extern int16_t remoteSpeed;  // drive speed 0..1023, set by "!p", starts at 500
extern bool forceStop;       // true after x: nothing drives until r
extern bool lineFollowMode;  // true = line follower drives, false = remote (start)

// Read the newest key: modes, force stop, drive key. Call every loop.
void remoteRead();

// Drive the motors from the drive key. Call in remote mode.
void remoteDrive();
