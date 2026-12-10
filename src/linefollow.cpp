#include "linefollow.h"

#include <Arduino.h>

#include "i2cbus.h"
#include "motor.h"

static const int NUM_SENSORS = 5;  // colour 1..5, left -> right

// Calibration: clear (colC) reading per sensor, measure on the real track (PC page shows c values)
static const int no_line_value[NUM_SENSORS] = {2000, 2000, 2000, 2000, 2000};  // over the floor
static const int line_value[NUM_SENSORS]    = {300, 300, 300, 300, 300};       // over the line

// Position weight per sensor (left -> right), outer ones are further out
static const float SENSOR_WEIGHTS[NUM_SENSORS] = {-4.0, -1.0, 0.0, 1.0, 4.0};

static const float LINE_DETECT_LIMIT = 0.3;  // normalized value above which a sensor sees the line

// Controller gains
static float Kp = 30.0;
static float Kd = 15.0;
static float Ki = 0;

// Motor speeds (-1023..1023)
static const int BASE_SPEED = 300;
static const int MAX_SPEED = MOTOR_MAX * 0.8;
static const int MIN_SPEED = -MOTOR_MAX * 0.8;  // negative = reverse, allows sharp pivots

// Line lost for this long: back up, then rotate, then stop (ms)
static const uint32_t LOST_BACK_MS = 3000;
static const uint32_t LOST_ROTATE_MS = 5000;
static const uint32_t LOST_STOP_MS = 8000;

// Object in front: front ToFs (tof1, tof2) closer than this stops the car (mm)
static const int TOF_STOP_MM = 200;

enum follower_state { FOLLOWING, SEARCHING, STOPPED, SHARP_TURN, CORRECTION, LOST_LINE, ROTATE };
static follower_state current_state = STOPPED;

static float current_value_normalized[NUM_SENSORS];  // 0 = floor, 1 = fully on the line
static bool has_sensor_detected_line[NUM_SENSORS];

static float current_position = 0;  // line position, 0 = centred, - = left, + = right
static float last_position = 0;
static float integral = 0;
static float movement_correction_value = 0;
static uint32_t line_lost_since = 0;  // last time the line was seen (ms)

static char flag_sharp_turn_rotation = 'X';      // X = none, A = anti-clockwise, C = clockwise
static bool flag_object_detected_by_tof = false;
static uint8_t flag_lost_line_stop = 0;           // 0 = ok, 1 = LOST_LINE, 2 = ROTATE, 3 = STOPPED

// Read all 5 colour sensors and scale to 0 (floor) .. 1 (line). Works for dark or bright lines.
static void normalize_color_detection_value() {
  for (int i = 0; i < NUM_SENSORS; i++) {
    colorRead(i + 1);
    int range = no_line_value[i] - line_value[i];
    if (range == 0) { current_value_normalized[i] = 0; continue; }  // not calibrated
    float v = (float)(no_line_value[i] - (int)colC[i]) / range;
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
  if (total > 0) current_position = weighted_sum / total;
}

static void compute_state() {
  // Sharp turn: keep turning until the centre sensor finds the line
  if (current_state == SHARP_TURN) {
    if (!has_sensor_detected_line[NUM_SENSORS / 2]) return;
    current_state = FOLLOWING;
    line_lost_since = millis();
  }

  int number_of_sensors_detecting = 0;
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (has_sensor_detected_line[i]) number_of_sensors_detecting++;
  }

  bool outer = has_sensor_detected_line[0] || has_sensor_detected_line[NUM_SENSORS - 1];
  if (number_of_sensors_detecting == 1 && has_sensor_detected_line[NUM_SENSORS / 2]) {
    current_state = FOLLOWING;  // only the centre sees it
  } else if (number_of_sensors_detecting == 0) {
    current_state = SEARCHING;
  } else if (number_of_sensors_detecting > 1 && outer) {
    current_state = SHARP_TURN;  // an outer sensor sees it: pivot that way
    flag_sharp_turn_rotation = has_sensor_detected_line[0] ? 'A' : 'C';
  } else {
    current_state = CORRECTION;  // off centre: PID steers back
  }

  // Line seen: reset the lost timer
  if (number_of_sensors_detecting > 0) {
    line_lost_since = millis();
    flag_lost_line_stop = 0;
  }

  if (flag_lost_line_stop == 1) current_state = LOST_LINE;
  if (flag_lost_line_stop == 2) current_state = ROTATE;
  if (flag_lost_line_stop == 3) current_state = STOPPED;
  if (flag_object_detected_by_tof) current_state = STOPPED;
}

static void compute_correction() {
  integral = constrain(integral + current_position, -100.0f, 100.0f);
  float derivative = current_position - last_position;
  movement_correction_value = Kp * current_position + Ki * integral + Kd * derivative;
}

// Line right (+) -> left faster, right slower
static void compute_motor_speed(int &left_speed, int &right_speed) {
  left_speed = constrain(BASE_SPEED + (int)movement_correction_value, MIN_SPEED, MAX_SPEED);
  right_speed = constrain(BASE_SPEED - (int)movement_correction_value, MIN_SPEED, MAX_SPEED);
}

static void check_line_lost_time() {
  uint32_t line_lost_period = millis() - line_lost_since;
  if (line_lost_period > LOST_STOP_MS) flag_lost_line_stop = 3;
  else if (line_lost_period > LOST_ROTATE_MS) flag_lost_line_stop = 2;
  else if (line_lost_period > LOST_BACK_MS) flag_lost_line_stop = 1;
  else flag_lost_line_stop = 0;
}

// Front ToFs: something closer than TOF_STOP_MM = object. 0 = no reading / not set up.
static void check_tof() {
  tofRead(1);
  tofRead(2);
  bool left = tofCentre[0] > 0 && tofCentre[0] < TOF_STOP_MM;
  bool right = tofCentre[1] > 0 && tofCentre[1] < TOF_STOP_MM;
  flag_object_detected_by_tof = left || right;
}

static void drive(int left, int right) {
  motorSet(MOTOR_LEFT, left);
  motorSet(MOTOR_RIGHT, right);
}

void lineStart() {
  current_state = FOLLOWING;
  current_position = 0;
  last_position = 0;
  integral = 0;
  flag_sharp_turn_rotation = 'X';
  flag_lost_line_stop = 0;
  line_lost_since = millis();
}

void lineFollow() {
  check_tof();             // object in front -> flag
  check_line_lost_time();  // time since line was seen -> flag
  normalize_color_detection_value();
  compute_position();      // which sensors see the line, where it is
  compute_state();

  switch (current_state) {
    case FOLLOWING:
    case CORRECTION: {
      int left_speed, right_speed;
      compute_correction();
      compute_motor_speed(left_speed, right_speed);
      drive(left_speed, right_speed);
      break;
    }
    case SEARCHING:  drive(BASE_SPEED, BASE_SPEED); break;    // straight on
    case LOST_LINE:  drive(-BASE_SPEED, -BASE_SPEED); break;  // back up
    case SHARP_TURN:
      if (flag_sharp_turn_rotation == 'A') drive(-250, 350);  // line far left: pivot left
      else drive(350, -250);                                  // line far right: pivot right
      break;
    case ROTATE:     drive(-200, 200); break;  // spin left in place
    case STOPPED:    drive(0, 0); break;
  }
}
