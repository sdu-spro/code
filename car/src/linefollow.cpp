#include "linefollow.h"

#include <Arduino.h>

#include "i2cbus.h"
#include "motor.h"

static const int NUM_SENSORS = NUM_COLOR;  // colour 1..4, left -> right (J7 J8 J10 J11)
static_assert(NUM_SENSORS == 4, "weights and calibration below are for 4 colour sensors");

// Red line on a grey floor: the line is found by its colour, not its brightness.
// Red share = R / (R + G + B): low on the grey floor (blue is strongest there), high on the red
// line. A ratio, so it hardly changes with height or light.
// Calibration per sensor: red share over the floor and over the line. Measure on the track
// (PC page: each colour square shows R G B; share = R / (R+G+B)).
// First guess from the page colours (floor light blue, line pink): floor ~0.28, line ~0.46.
static const float red_floor[NUM_SENSORS] = {0.28, 0.28, 0.28, 0.28};  // over the grey floor
static const float red_line[NUM_SENSORS]  = {0.46, 0.46, 0.46, 0.46};  // over the red line
static const uint32_t MIN_RGB_SUM = 50;  // R+G+B below this = too dark / no reading: "no line"

static float red_share[NUM_SENSORS];  // last R / (R+G+B), for the page

// Where each sensor sits across the car, mm from the middle (left -> right).
// Gaps between them: 50, 30, 50 mm. No sensor in the middle: a centred line sits between
// colour 2 and 3 and gives 0.
static const float SENSOR_X_MM[NUM_SENSORS] = {-65.0, -15.0, 15.0, 65.0};
// Position weight = that in units of the inner sensors' offset (15 mm): -4.33, -1, 1, 4.33
static const float SENSOR_WEIGHTS[NUM_SENSORS] = {SENSOR_X_MM[0] / 15, SENSOR_X_MM[1] / 15, SENSOR_X_MM[2] / 15,
                                                  SENSOR_X_MM[3] / 15};

// One of the two middle sensors sees the line
static bool centre_sees_line(const bool *seen) { return seen[1] || seen[2]; }

// Normalized value above which a sensor sees the line. 0.3 = red share above ~0.33
// (floor 0.28, line 0.46). 0.15 was too sensitive: the edge of the line already counted.
static const float LINE_DETECT_LIMIT = 0.3;

// Slow down when off centre, to recover: at the outer sensor (|pos| 4.33) the base speed is
// cut by this much (0.5 = half speed), in between in proportion. Centred = full BASE_SPEED.
static const float EDGE_SLOWDOWN = 0.5;

// Controller gains (Ki = 0: no integral part, the integral is still summed for when it is set)
static const float Kp = 30.0;
static const float Kd = 15.0;
static const float Ki = 0;

// Motor speeds (-1023..1023)
static const int BASE_SPEED = 220;    // straight / PID base. Car doesn't move at all? Raise it a bit
static const int TURN_SPEED = 280;    // outer wheel in a sharp turn
static const int ROTATE_SPEED = BASE_SPEED;  // searching pivot
static const int MAX_SPEED = MOTOR_MAX * 0.8;
static const int MIN_SPEED = 0;  // forward only (motor.h): the inner wheel can stop, not reverse

// Line lost for this long: sweep back the other way, then turn toward it again, then stop (ms).
// See the search steps in lineFollow().
static const uint32_t LOST_BACK_MS = 2000;
static const uint32_t LOST_ROTATE_MS = 5000;
static const uint32_t LOST_STOP_MS = 8000;

// Object in front: front ToFs (tof1 = J2, tof2 = J3) closer than this stops the car (mm)
static const int TOF_STOP_MM = 200;

enum follower_state { FOLLOWING, SEARCHING, STOPPED, SHARP_TURN, CORRECTION, LOST_LINE, ROTATE };
static follower_state current_state = STOPPED;

static float current_value_normalized[NUM_SENSORS];  // 0 = floor, 1 = fully on the line
static bool has_sensor_detected_line[NUM_SENSORS];

static float current_position = 0;  // line position, 0 = centred, - = left, + = right
static float last_position = 0;
static float last_seen_position = 0;  // where the line was the last time any sensor saw it
static float integral = 0;
static float movement_correction_value = 0;
static uint32_t line_lost_since = 0;  // last time the line was seen (ms)

static int sharp_turn_side = 0;  // which outer sensor saw the line: -1 left (pivot left), +1 right
static bool flag_object_detected_by_tof = false;

// Read all colour sensors: red share scaled to 0 (floor) .. 1 (line)
static void normalize_color_detection_value() {
  for (int i = 0; i < NUM_SENSORS; i++) {
    // colorRead() sets colorNew only if the sensor is set up and answered.
    // Missing sensor = "no line".
    colorNew[i] = false;
    colorRead(i + 1);
    current_value_normalized[i] = 0;
    red_share[i] = 0;
    if (!colorNew[i]) continue;
    uint32_t sum = (uint32_t)colR[i] + colG[i] + colB[i];
    if (sum < MIN_RGB_SUM) continue;
    red_share[i] = (float)colR[i] / sum;
    float range = red_line[i] - red_floor[i];
    if (range <= 0) continue;  // not calibrated
    float v = (red_share[i] - red_floor[i]) / range;
    current_value_normalized[i] = constrain(v, 0.0f, 1.0f);
  }
}

// Weighted average of the sensors that see the line. None = 0.
static void compute_position() {
  last_position = current_position;
  current_position = 0;

  float weighted_sum = 0;
  float total = 0;
  for (int i = 0; i < NUM_SENSORS; i++) {
    has_sensor_detected_line[i] = current_value_normalized[i] > LINE_DETECT_LIMIT;
    if (has_sensor_detected_line[i]) {
      weighted_sum += current_value_normalized[i] * SENSOR_WEIGHTS[i];
      total += current_value_normalized[i];
    }
  }
  if (total > 0) {
    current_position = weighted_sum / total;
    last_seen_position = current_position;
  }
}

// Line not seen: the search step for the time since it was last seen (see lineFollow()).
// Under LOST_BACK_MS it stays in `now` (SEARCHING).
static follower_state lost_state(follower_state now) {
  uint32_t lost = millis() - line_lost_since;
  if (lost > LOST_STOP_MS) return STOPPED;
  if (lost > LOST_ROTATE_MS) return ROTATE;
  if (lost > LOST_BACK_MS) return LOST_LINE;
  return now;
}

static void compute_state() {
  // Sharp turn: keep turning until a middle sensor finds the line
  if (current_state == SHARP_TURN) {
    if (!centre_sees_line(has_sensor_detected_line)) return;
    current_state = FOLLOWING;
    line_lost_since = millis();
  }

  int number_of_sensors_detecting = 0;
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (has_sensor_detected_line[i]) number_of_sensors_detecting++;
  }

  bool outer = has_sensor_detected_line[0] || has_sensor_detected_line[NUM_SENSORS - 1];
  bool centre = centre_sees_line(has_sensor_detected_line);
  if (!outer && centre) {
    current_state = FOLLOWING;  // only the middle two see it
  } else if (number_of_sensors_detecting == 0) {
    current_state = SEARCHING;
  } else if (outer && !centre) {
    // Only an outer sensor sees it: the line is at the very edge. Pivot that way until a
    // middle sensor has it again. (Outer + middle together = PID, slowed down, steers back.)
    current_state = SHARP_TURN;
    sharp_turn_side = has_sensor_detected_line[0] ? -1 : 1;
  } else {
    current_state = CORRECTION;  // off centre: PID steers back, slower
  }

  // Line seen: reset the lost timer. Not seen: search step by how long it has been gone.
  if (number_of_sensors_detecting > 0) line_lost_since = millis();
  else current_state = lost_state(current_state);

  if (flag_object_detected_by_tof) current_state = STOPPED;
}

static void compute_correction() {
  integral = constrain(integral + current_position, -100.0f, 100.0f);
  float derivative = current_position - last_position;
  movement_correction_value = Kp * current_position + Ki * integral + Kd * derivative;
}

// Line right (+) -> left faster, right slower. The further off centre, the slower overall
// (EDGE_SLOWDOWN), so the steering has time to bring the line back to the middle.
static int used_base = 0;  // base speed after the edge slowdown, for the page

static void compute_motor_speed(int &left_speed, int &right_speed) {
  float off = min(fabsf(current_position) / SENSOR_WEIGHTS[NUM_SENSORS - 1], 1.0f);  // 0 centre .. 1 edge
  int base = (int)(BASE_SPEED * (1.0f - EDGE_SLOWDOWN * off));
  used_base = base;
  left_speed = constrain(base + (int)movement_correction_value, MIN_SPEED, MAX_SPEED);
  right_speed = constrain(base - (int)movement_correction_value, MIN_SPEED, MAX_SPEED);
}

// Front ToFs (tof1, tof2): something closer than TOF_STOP_MM = object. 0 = no reading / not set up.
static void check_tof() {
  flag_object_detected_by_tof = false;
  for (int n = 1; n <= 2; n++) {
    tofRead(n);
    int mm = tofCentre[n - 1];
    if (mm > 0 && mm < TOF_STOP_MM) flag_object_detected_by_tof = true;
  }
}

// Which side the lost line most likely is: -1 left, +1 right, 0 = it was centred.
// Even one middle sensor alone (position -1 / +1) tells the side.
static int lost_side() {
  if (last_seen_position <= -0.5f) return -1;
  if (last_seen_position >= 0.5f) return 1;
  return 0;
}

static int drive_left = 0, drive_right = 0;  // last speeds sent to the motors, for the page

static void drive(int left, int right) {
  drive_left = left;
  drive_right = right;
  motorSet(MOTOR_LEFT, left);
  motorSet(MOTOR_RIGHT, right);
}

// Pivot on the inner wheel (forward only, motor.h): side < 0 = left (left wheel stopped),
// else right (right wheel stopped)
static void pivot(int side, int speed) {
  if (side < 0) drive(0, speed);
  else drive(speed, 0);
}

int lineStatus(char *out, int size) {
  int why = current_state != STOPPED ? 0 : flag_object_detected_by_tof ? 1 : 2;
  bool pid = current_state == FOLLOWING || current_state == CORRECTION;
  return snprintf(out, size,
                  ",lfs:%d,lfw:%d,lfp:%.2f,lfc:%.0f,lfb:%d,lfL:%d,lfR:%d,lfl:%lu"
                  ",lfr1:%.3f,lfr2:%.3f,lfr3:%.3f,lfr4:%.3f,lfn1:%.2f,lfn2:%.2f,lfn3:%.2f,lfn4:%.2f",
                  (int)current_state, why, current_position, pid ? movement_correction_value : 0.0f,
                  pid ? used_base : 0, drive_left, drive_right, (unsigned long)(millis() - line_lost_since),
                  red_share[0], red_share[1], red_share[2], red_share[3], current_value_normalized[0],
                  current_value_normalized[1], current_value_normalized[2], current_value_normalized[3]);
}

void lineStart() {
  current_state = FOLLOWING;
  current_position = 0;
  last_position = 0;
  last_seen_position = 0;
  integral = 0;
  sharp_turn_side = 0;
  line_lost_since = millis();
}

void lineFollow() {
  check_tof();             // object in front -> flag
  normalize_color_detection_value();
  compute_position();      // which sensors see the line, where it is
  compute_state();         // incl. the search step while the line is lost

  switch (current_state) {
    case FOLLOWING:
    case CORRECTION: {
      int left_speed, right_speed;
      compute_correction();
      compute_motor_speed(left_speed, right_speed);
      drive(left_speed, right_speed);
      break;
    }
    // Line lost: search in 3 steps (times in LOST_*_MS), all slow pivots on the inner wheel
    // (forward only, motor.h: no backing up or spinning in place).
    //   SEARCHING  0..2 s  turn toward the side it was last seen on (straight if it was centred)
    //   LOST_LINE  2..5 s  not there: sweep back the other way
    //   ROTATE     5..8 s  turn toward the last-seen side again, wider
    //   STOPPED    8 s+    give up
    case SEARCHING:
      if (lost_side() != 0) pivot(lost_side(), ROTATE_SPEED);
      else drive(BASE_SPEED * 8 / 10, BASE_SPEED * 8 / 10);  // a gap in the line: straight on, a bit slower
      break;
    case LOST_LINE:  // was searching left (or straight): sweep right, and the other way round
      pivot(lost_side() <= 0 ? 1 : -1, ROTATE_SPEED);
      break;
    case SHARP_TURN:  // toward the outer sensor that saw the line
      pivot(sharp_turn_side, TURN_SPEED);
      break;
    case ROTATE:  // toward the last-seen side again (left if it was centred)
      pivot(lost_side() > 0 ? 1 : -1, ROTATE_SPEED);
      break;
    case STOPPED:    drive(0, 0); break;
  }
}
