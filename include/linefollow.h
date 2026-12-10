#pragma once
// Line follower: 5 colour sensors (clear channel = brightness) -> PID -> motors.
// Settings (calibration, gains, speeds, timeouts) are at the top of linefollow.cpp.

// Reset state, timers and PID. Called when line follow mode starts.
void lineStart();

// One step: read sensors, pick a state, set the motors. Called every loop in line follow mode.
void lineFollow();
