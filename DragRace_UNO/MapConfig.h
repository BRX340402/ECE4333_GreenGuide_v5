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
static const int DEFAULT_CRUISE_PWM=80;
static const int MAX_TRIAL_PWM=105;
// Gyro sign so that a LEFT turn gives positive yaw. Your car's log showed the opposite with -1, so +1 is the default;
// the web page (Gyro) can change it and shows the live yaw for a hand test.
static const float DRAG_GYRO_SIGN=1.0f;
static const uint32_t CAMERA_STALE_MS=1500;
static const uint32_t RACE_TIMEOUT_MS=120000;
// Defaults of the settings that the web page can change (N101).
static const int DEFAULT_SIGN_WIDTH_CM=10;   // 'sign width' on the web page: scales every distance estimate (the page default is 10, nothing to change there)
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
static const float RED_SPEED_K=0.70f;       // speed factor while the RED sign is the target: stops more precisely at high cruise PWM
// Per-side tuning. The camera sees the signs on the LEFT of the car much better than on the RIGHT (log10/camera8 vs log11/camera9),
// and the motors pull to the LEFT, which is TOWARDS the signs on the left side but AWAY from them on the right side. So the two sides
// get their own numbers. Index 0 = signs on the LEFT, 1 = signs on the RIGHT.
struct SideTune{
 float lineGain;     // lateral hold (SEEK / PASS): deg of heading per cm of sideways error
 float lineMax;      // ... limited to +-deg
 float laneLearn;    // how fast the lane follows the direction of the sign row (the row estimates diverge 3-5 deg from the start heading in every log)
 float devMax;       // while approaching a sign the wanted heading may deviate at most this much from the lane (deg)
 float trimPwm;      // constant steering offset in PWM (physical: + = left) against the one-sided pull of the motors (every log: about -7)
 int panAdd;         // extra camera pan towards the signs (deg) on top of the web setting: keeps signs away from the image edge, where blobs are cut and rejected
 float devMaxRed;    // the same limit while the RED sign is the target (its estimate is the least reliable)
 int redMinW;        // RED vanish rule: the red blob must have been at least this wide (permille of the image) to count as 'near'
 int redEdgeMin;     // ... and its left edge (image already mirrored for the right side) at least this far from the image edge (permille)
 float redAheadCm;   // ... then the board is about this far ahead of the position where the red was last seen
 float clearAdd;     // extra sideways clearance (cm) on top of the web setting: the right-side estimate is the less reliable one (log_2: the car hit a sign with the planned 25 cm)
};
static const SideTune SIDE_TUNE[2]={
 /*LEFT */{0.5f,10.0f,0.6f,90.0f,-6.0f,0, 90.0f,50,120,48.0f, 0.0f},
 /*RIGHT*/{0.5f,10.0f,0.6f,90.0f,-7.0f,0, 90.0f,25,120,90.0f, 6.0f}};
static const float HEADING_PWM_PER_DEG=2.5f;   // log12/13/14: the car turns only 0.33 deg/s per PWM of wheel difference, so 0.8 left a 9 deg error with the one-sided pull (2.5: time constant 0.6 s; also makes a wrong gyro sign show up within 6 s)
static const int MAX_CORRECTION_PWM=45;
static const float HEADING_I_PWM_PER_DEG_S=1.0f; // integral term: removes a steady one-sided drift of the motors (0 = off)
static const int MAX_INTEGRAL_PWM=28;
// Close-range safety (log_2 / camera_2: the car drove into a sign that was straight ahead in the image for 1.5 s while the stored estimate said 22 cm clear):
static const float NEAR_CM=70.0f;        // a view of the target sign closer than this overrides the stored estimate (weight 0.8), even in the last 25 cm
static const float NEAR_MIN_CM=20.0f;    // ... but not closer than this (width saturates, blob cut by the image)
static const float GUARD_RANGE_CM=45.0f; // a sign nearer than this ...
static const float GUARD_DEAD_CM=5.0f;   // dead ahead (|offset| below this): always turn away from the row, towards the lane side
static const float GUARD_HALF_CM=12.0f;  // ... whose sideways offset from the car's heading is smaller than this is in the car's path
static const uint32_t GUARD_HOLD_MS=700; // then steer away for this long (renewed by every frame that still sees it)
static const float GUARD_TURN_DEG=20.0f;
static const float GUARD_MAX_DEV_DEG=25.0f;  // the guard never takes the wanted heading more than this from the lane
static const float GUARD_SURE_CM=28.0f;      // nearer than this a blob in the path is a sign, whatever its growth
static const float GUARD_GROW_K=1.08f;       // between SURE and RANGE the width must have grown by this factor since the last in-path frame
static const float GUARD_TRACK_CM=90.0f;     // a sign in the path is tracked (its width must grow) from this distance on
static const float GUARD_SPEED_K=0.5f;
// The signs stand in a straight row: a FAR estimate of the next sign may not be sideways of the previous sign by more than
// ROW_BASE_CM + ROW_SLOPE x (distance along the row). Far estimates push the sign away along the line of sight (camera_2: -43 cm for a sign at -26 cm).
static const float ROW_BASE_CM=10.0f;
static const float ROW_SLOPE=0.2f;
static const float MAX_SIGN_RIGHT_DEG=10.0f;   // a blob more than this to the RIGHT of the car heading (camera pan included) is not a sign
// RED stop (measured with log3 / log4 on the real car):
static const float RED_PASS_MARGIN_CM=40.0f;    // red target taken from the width estimate: stop this far beyond the estimated red (estimate is ~15 cm too near, so this is ~20-25 cm past the real board)
static const float RED_VANISH_AHEAD_CM=48.0f;   // red vanished from the image (still well inside it): the board is about this far ahead of where it was last seen
static const float RED_VANISH_MARGIN_CM=10.0f;  // ... and the car stops this far beyond that point
static const float RED_SIZE_RATIO=0.75f;       // the RED board (3 cm) is 3/4 of a GREEN one (4 cm) (red distance = red width scaled by this)
static const float GREEN_WIDTH_K=0.8f;         // GREEN distance = web sign width x this x focal / blob width. camera_2 + log_2: a sign is 10 cm wide at 25-30 cm but only ~7.5 cm wide at 40-90 cm (edge pixels are lost), so 10 gave distances 1.0-1.4x too long and the sideways position of the sign was pushed away along the line of sight (-43 cm for a sign at -26 cm). 0.8 errs on the near side, the safe one. RED is unchanged.
