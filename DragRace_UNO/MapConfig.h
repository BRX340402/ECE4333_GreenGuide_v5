#pragma once
#include <stdint.h>
#include <avr/pgmspace.h>
// GreenGuide v5: a row of GREEN signs, the LAST sign is RED. The car drives on the RIGHT side of the
// signs (signs on its left), passes each one on a straight gyro-locked line, then looks for the next.
static const long LINK_BAUD=19200;
static const int FIRMWARE_UV=63;
// Calibrated in Test10 with PWM and time, NOT wheel encoders: approximate only.
static const float TRACK_WIDTH_CM=14.0f;
static const float LEFT_CM_S_PER_PWM=0.33f,RIGHT_CM_S_PER_PWM=0.33f;
// Camera pan servo: straight ahead is 0. Positive = look left.
static const int8_t PAN_DIR=1;
static const uint16_t FOLLOW_PAN_SETTLE_MS=350;
static const int DEFAULT_CRUISE_PWM=65;
static const int MAX_TRIAL_PWM=105;
// Gyro sign so that a LEFT turn gives positive yaw. Your car's log showed the opposite with -1, so +1 is the default;
// the web page (Gyro) can change it and shows the live yaw for a hand test.
static const float DRAG_GYRO_SIGN=1.0f;
static const uint32_t CAMERA_STALE_MS=1500;
static const uint32_t RACE_TIMEOUT_MS=120000;
// Defaults of the settings that the web page can change (N101).
static const int DEFAULT_SIGN_WIDTH_CM=10;   // real width of one sign: scales every distance estimate
static const int DEFAULT_CLEAR_CM=25;        // sideways gap between the car's path and the signs
static const int DEFAULT_MAX_GAP_CM=150;     // straight travel without any sign before the search starts
// Guidance geometry (cm / degrees).
static const float FOCAL_PM=866.0f;          // camera focal length in 1/1000 image widths (about 60 deg wide view)
static const float PASS_MARGIN_CM=50.0f;     // the camera must be this far beyond a sign (car length + distance-estimate error) before it counts as passed
static const float PASS_SWITCH_CM=12.0f;     // switch to the straight pass this far BEFORE the sign
static const float MIN_NEXT_CM=12.0f;        // a new sign must be this far beyond the last passed one
static const float SAME_SIGN_CM=50.0f;       // two estimates closer than this are the same sign
static const float PASS_LIMIT_CM=120.0f;
// Steering: positive correction turns left (left wheel slower, right wheel faster).
// Lateral hold: while SEEK / PASS the car keeps the sideways position (cross-track) it had at the aim point beside the last sign, so a
// steady one-sided pull of the motors can no longer walk it into the signs (log8 / log9: yaw +8 deg for 6 s = 13 cm sideways).
static const float LINE_GAIN_DEG_PER_CM=0.8f;
static const float LINE_MAX_DEG=14.0f;
static const float LANE_LEARN_GAIN=0.8f;    // how fast the lane follows the direction of the sign row (the row estimates diverge 3-5 deg from the start heading in every log)
static const bool ROW_HOLD_ON=true;
static const float ROW_TOL_K=0.3f;          // tolerance band around the clearance (x clearance) inside which the car just keeps its straight line
static const float RED_SPEED_K=0.70f;       // speed factor while the RED sign is the target: stops more precisely at high cruise PWM
static const float HEADING_PWM_PER_DEG=0.8f;
static const int MAX_CORRECTION_PWM=45;
static const float HEADING_I_PWM_PER_DEG_S=1.0f; // integral term: removes a steady one-sided drift of the motors (0 = off)
static const int MAX_INTEGRAL_PWM=28;
static const int APPROACH_INTEGRAL_PWM=14;   // smaller limit while steering to the FIRST sign
static const float MOTOR_BIAS_PRIOR_PWM=0.0f;   // start value of the integral: in every log the car pulls to the LEFT (steer -8 PWM needed); the integral learns the rest
static const float MAX_SIGN_RIGHT_DEG=10.0f;   // a blob more than this to the RIGHT of the car heading (camera pan included) is not a sign
// RED stop (measured with log3 / log4 on the real car):
static const float RED_PASS_MARGIN_CM=40.0f;    // red target taken from the width estimate: stop this far beyond the estimated red (estimate is ~15 cm too near, so this is ~20-25 cm past the real board)
static const float RED_VANISH_AHEAD_CM=48.0f;   // red vanished from the image (still well inside it): the board is about this far ahead of where it was last seen
static const float RED_VANISH_MARGIN_CM=10.0f;  // ... and the car stops this far beyond that point
static const float RED_SIZE_RATIO=0.75f;       // the RED board (3 cm) is 3/4 of a GREEN one (4 cm) (red distance = red width scaled by this)
