#pragma once
// Compass (LIS2MDL) calibration values. Compiled in, NOT stored in flash.
// The on-car calibration tool that made them (page direction buttons + Calculate, results in the
// debug log) was removed; it is still in Car-Main-copy-2026-12-15-with-debug (src/magcal.cpp).
//
// Corrected field:  x = (raw_x - MAG_OFF_X) * MAG_SCALE_X   (same for y, z)
// Heading (deg, 0 = north, 90 = east, clockwise):
//   h = MAG_SIGN * atan2(y, x) - MAG_NORTH_DEG, then + MAG_CORR[] (per 45 deg, interpolated)

// Calibrated 2026-12-12, all 8 directions (ellipse fit failed, min/max used).
// Hard iron: field from magnets / steel on the car itself, in uT
constexpr float MAG_OFF_X = -54.35f;
constexpr float MAG_OFF_Y = 3.32f;
constexpr float MAG_OFF_Z = 0.0f;

// Soft iron (simple, per axis): stretches the ellipse back into a circle
constexpr float MAG_SCALE_X = 0.9141f;
constexpr float MAG_SCALE_Y = 1.1037f;
constexpr float MAG_SCALE_Z = 1.0f;

// +1 or -1: which way atan2 turns when the car turns clockwise (depends on how the board is mounted)
constexpr float MAG_SIGN = -1.0f;

// atan2 angle (deg, after MAG_SIGN) when the car faces north
constexpr float MAG_NORTH_DEG = 351.72f;

// Leftover error at 0, 45, 90 .. 315 deg (deg, added to the heading, interpolated in between)
constexpr float MAG_CORR[8] = {-18.8, 3.9, 12.3, 17.6, 12.8, -17.3, -10.1, -0.6};
