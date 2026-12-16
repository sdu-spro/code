#pragma once
// Line follower: 4 colour sensors (red share: red line on grey floor) -> PID -> motors.
// Settings (calibration, gains, speeds, timeouts) are fixed at the top of linefollow.cpp.

// What the follower sees and decides, as data fields for the PC page, appended to out:
//   lfs state (0 FOLLOWING 1 SEARCHING 2 STOPPED 3 SHARP_TURN 4 CORRECTION 5 LOST_LINE 6 ROTATE)
//   lfw why stopped (0 -, 1 object in front, 2 line lost), lfp line position (- left, + right)
//   lfc steering correction, lfb base speed after the edge slowdown, lfL / lfR wheel speeds
//   lfl ms since the line was last seen, lfr1..4 red share, lfn1..4 0 floor .. 1 line
// Returns the characters written (like snprintf).
int lineStatus(char *out, int size);

// Reset state, timers and PID. Called when line follow mode starts.
void lineStart();

// One step: read sensors, pick a state, set the motors. Called every loop in line follow mode.
void lineFollow();
