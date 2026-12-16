#pragma once
// Keys from the base over WiFi (net.h):
// Power-up: remote mode, stopped. Nothing moves until a drive key (or "2") comes from the base.
// 1 remote mode, 2 line follow mode, x force stop (latched), r release,
// w forward, a/d pivot on one wheel, q/e forward arc left/right, space stop (remote mode only).
// Forward only (motor.h): s, z, c stop.
// "!p50" remote speed 0..100 % (the line follower has its own fixed speeds, linefollow.cpp).
// "!mi" restart the compass, "!ti" start the ToFs that failed at boot.
// "!t3" force read: t1..t5 ToF, c1..c4 colour, i INA, m mag, sl/sr motor CS.
// Remote mode: no command for 500 ms = stop (link lost).

#include <stdint.h>

extern int16_t remoteSpeed;  // drive speed 0..1023, set by "!p", starts at 500
extern bool forceStop;       // true after x: nothing drives until r
extern bool lineFollowMode;  // true = line follower drives, false = remote (start)

// Read the newest key: modes, force stop, drive key. Call every loop.
void remoteRead();

// Drive the motors from the drive key. Call in remote mode.
void remoteDrive();
