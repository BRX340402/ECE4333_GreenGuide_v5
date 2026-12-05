# ECE 4333 — Pass Green Signs on the Right and Stop After the Red Sign (v5, GreenGuide)

Navigation was rewritten from v4 (GREEN to start / RED to stop): the course is **a row of green signs ending with a red sign**. The car keeps the green signs **on its left**, drives straight past **the right side** of each sign, and then looks for the next one. It stops after passing the red sign.

There is no ultrasonic sensing, black-line following, or STOP-sign recognition. The UNO firmware version is `UV=63`, with matching ESP32 firmware; **flash both boards together**.

## Why v4 Would Circle or Fail to Move Forward (Fixed)

| v4 issue | v5 behavior |
|---|---|
| Green was only a start signal and was ignored afterward; steering relied on the black line and a heading of 0°. | Green-sign positions directly determine the path, as described below. |
| The ESP32 only reported whether a color was present, so the UNO did not know a sign's position or distance. | The new N261 packet reports the pixel count, center x-coordinate, and width of green/red blobs, with position and width expressed in parts per thousand. |
| Red and green in the same frame were treated as ambiguous, causing a fault stop. | Red and green are detected separately; green next to a red sign no longer causes an ambiguity stop. |
| The car stopped as soon as it saw red. | The car also passes the red sign on the right and stops **after passing it**. |
| Ultrasonic sensing stopped the car within 35 cm. | Removed. |
| Travel was limited to 500 cm. | Replaced with a web setting for the maximum straight-line distance between signs. |

## How the Path Works (`GreenGuide.h`)

1. **SEEK:** Drive straight along the starting heading, held by the gyro, until a sign enters view. Detection must be consistent for two consecutive frames before confirmation.
2. **APPROACH:** Set the target point to the sign's position plus `Side clearance` cm **to the right**. The sign position is stored in world coordinates, and the car drives toward this fixed point, preventing it from circling while staring at the sign. Stop updating the estimate within 25 cm of the sign because close-range estimates are less reliable; retain the distance estimate from the closest observation.
3. **PASS:** Starting about 12 cm before the sign, **lock the lane heading and drive straight**, ignoring the sign until the camera is 50 cm beyond it. This allowance covers the car's length and distance-estimation error.
4. Remember the sign's position. Later detections behind or beside that sign, or less than 12 cm beyond it, are ignored so the car does not turn back. If the next sign is seen during PASS, remember it and transition directly to APPROACH when PASS ends.
5. Otherwise, return to SEEK. A **red sign** follows the same sequence, but completing PASS enters DONE, stops the motors, and sets the state to FINISHED.
6. If the car exceeds `Max straight run` without finding a sign, enter **SEARCH**: stop and scan the camera servo through 0/+35/−35/+55/−55°, holding each position for 0.9 s. If that fails, rotate the car slowly left by up to 200°. If no sign is found, stop with the fault `NO SIGN FOUND`.
7. Slowly adjust the lane direction toward the direction of the sign row, with smoothing and limits, to compensate for gyro drift. When switching to a sign clipped by the image edge, SEEK turns 15° toward it to bring the whole sign into view.

## Web Interface

Open `http://192.168.4.1/` after connecting to Wi-Fi **`ECE4333_GREENRED`**, password **`12345678`**. The interface is entirely in English.

- **Control:** Speed, Sign width (the physical sign width used to scale distance estimates; see the later calibration notes), Side clearance, Max straight run, Camera pan while driving, START, and STOP CAR. START begins driving immediately; the car never starts on its own.
- **Camera detection (live):** GREEN / RED detection status, including bearing and estimated distance; a dashed detection window and colored blob boxes on the preview; and **Resolution** selection (160×120 / 320×240 / 400×296 / 640×480 / 800×600). A failed resolution change automatically reverts.
- **Gyro:** Live Yaw, **gyro direction** (left turn = positive or negative, saved on the ESP32 and resent automatically after a UNO restart), **Zero heading and position**, and **Re-measure gyro bias**. These controls are available only in IDLE.
- **Race telemetry**, log CSV, camera CSV, and an automatically scaled SVG showing the path and sign positions.

## Required Checks Before Driving

1. Power on with the car stationary and wait for gyro calibration. In the web interface's Gyro section, **turn the car left by hand; Yaw must become positive**. Change the direction setting if it does not.
2. Place a sign at a known distance, such as 100 cm, and check the GREEN row's "about N cm" reading. Adjust **Sign width** if needed; estimated distance is proportional to this value.
3. For a wide-angle lens, adjust `FOCAL_PM` in `MapConfig.h`: `FOCAL_PM = 500 / tan(horizontal field of view / 2)`. The current value of 866 corresponds to approximately 60°.
4. Lift the wheels off the ground first and verify steering direction: with a sign to the left, the left wheel should run slower and the right wheel faster, turning the car left. Also check the servo's `PAN_DIR`.

## Tests (`bash tests/run_tests.sh`)

- `guide_sim.cpp`: Runs the **actual `DragRace_UNO.ino`** in a closed-loop simulation. The simulated car, camera, gyro drift, 10% odometry error, sign-width/focal-length errors, camera latency, and image-edge clipping deliberately differ from the firmware model. Randomized green-sign layouts use 50–170 cm spacing, with a separate 90–210 cm wide-spacing variant, row angles of ±5°, ±8 cm position jitter, and starting heading/position offsets. With default parameters, all 300/300 runs completed, passing every sign on the right (minimum lateral clearance: 17.9 cm) and stopping after the red sign. Stress variants include strong gyro drift and irregular layouts. Additional cases check that the camera scan finds a sign outside the initial field of view and that an empty course results in a stop after an unsuccessful search.
- `esp_contract_test.cpp`: Feeds synthetic images into the ESP32 green/red blob detector and generates N261 packets, including 160×120 and 800×600 scaling and empty frames. The UNO receives the same packet, and the ESP32 parses the UNO's N221/N230 packets.
- `uart_contract_test.cpp`, `uno_controller_test.cpp`: Cover startup parameter ranges, STOP, gyro direction/zeroing, and fault stops.
- `check_boot.py`: Checks that Wi-Fi starts before camera initialization, the web interface has all required features and is entirely in English, and the UNO contains no ultrasonic or infrared line-following logic.

**These tests run on a host computer with stub libraries; they are not target-hardware builds.** This environment has no avr-gcc, so UNO Flash/SRAM usage **has not been measured**. Compile once in the Arduino IDE to check memory usage. Ultrasonic sensing, infrared sensing, black-line following, and RaceGate were removed; GreenGuide and several trigonometric functions were added.

## Web "Connection lost / NetworkError": Cause and Fix

The initial v4/v5 implementation ran camera capture, JPEG decoding (over 100 ms per frame), preview transmission (blocking writes of tens of KB), and web servicing in the same `loop()`. A single slow preview download on a phone could time out or reset `/status` and `/start` requests, producing NetworkError. F8 avoided this by using separate tasks for capture and preview, plus a separate preview port. The current implementation follows that approach:

- Capture and color analysis run in a separate task (`captureTask`). A separate server on port 81 sends preview images in chunks from its own task, keeping the control page on port 80 responsive.
- All serial packets sent to the UNO pass through a mutex (`sendUno`), preventing web commands and N261 packets from interrupting each other.
- Web polling waits for the previous request to finish before sending another, with a 3-second timeout. An error is shown only after three consecutive failures, and requests no longer accumulate. The next preview image is requested only after the previous one finishes loading.
- Wi-Fi power saving is disabled with `WiFi.setSleep(false)`.
- If occasional disconnects remain, the likely cause is power: motor startup may pull the supply voltage low enough to reset the ESP32. A brownout message in the serial monitor indicates this problem.

## Findings from the First Hardware Logs: Reversed Gyro Direction

At the beginning of the log, the left/right PWM values were 41/65: the left wheel was slower, so the car was physically turning left. However, yaw moved from 0 to −16°, −90°, and −180°. The red sign's x-coordinate also moved right in the camera image, confirming the left turn. In other words, **a physical left turn produced negative yaw**, indicating a reversed gyro sign.

This turned heading correction into positive feedback: the more the controller corrected, the farther it deviated. A green sign at the left image edge first induced a 15° turn in SEEK. Entering PASS then required returning to the lane heading, causing continuous rotation and oscillation around ±180°. The red sign happened to appear at that time; it did not cause the behavior.

Changes made:

- Set the default gyro sign to +1, shown as Normal (+1) in the web interface's Gyro section. Inverted (−1) remains available. The ESP32 saves the setting and resends it after a UNO restart. **Still verify by hand before driving:** with the car stopped, turn it left and confirm that web Yaw becomes positive.
- Added a guard that compares the rotation implied by wheel commands with the rotation measured by the gyro every second. Opposite directions beyond the threshold trigger an immediate stop with `GYRO DIRECTION INVERTED`, preventing continued circling. A simulation with a reversed gyro stopped shortly after heading correction began, with maximum deviation below 40°.
- Only a sufficiently large green blob at the **left image edge** can trigger the 15° SEEK adjustment. Small green dots at the right edge, which appeared frequently as background noise in the logs, no longer trigger it.

## Known Limitations

- Position comes from PWM-based odometry and the gyro, without encoders. Sign positions come from blob width. Signs need sufficient apparent width for useful distance estimates; narrow or distant signs produce larger errors.
- Camera frames reach the UNO with approximately 0.15–0.25 s of latency, increasing position error during fast motion. Start testing at a speed setting of 65.
- Only the largest blob of each color is reported. With closely spaced green signs, only the nearest may be detected.
- Sharp bends or large lateral offsets in the sign row can exceed the lane correction's ability to track it. Adjacent-sign offsets greater than roughly 25 cm over 50 cm of travel may cause contact with signs.

## Update 2: Analysis of log1 / camera1.csv and log2.csv

**What the data shows**

- Red **was detected**: camera1.csv frames 391–402 contained red for 12 consecutive frames, with up to 1,099 red pixels, width increasing from 30 to 90‰, and horizontal position moving from 465 to 285‰. In log2.csv, `target_kind` also changed to 2 (red) at `t=114703`.
- Red disappeared abruptly after frame 402 and did not reappear for eight seconds, indicating that the car had reached the side of the red sign.
- The final `state=0, fault=0` in log2 resulted from the web STOP command (N100), rather than an automatic stop. An automatic stop after the red sign should produce `state=2`.
- Red-sign distance was severely overestimated from width. During the 12 red frames, the car traveled only about 57 cm while blob width increased from 30 to 90‰. This implies an effective red-region width of about 3 cm, compared with approximately 7.5 cm for green. Using the same width for both colors made the firmware estimate the red sign at 270 cm when it was actually around 200 cm. The car had already passed it while the controller still believed it was ahead.
- The second green sign, around 125 cm and about 65 cm from the first, was passed without being counted separately. This reduced `signs_passed` by one but did not affect stopping.

**Changes (UNO code only)**

- Scale the same-sign matching radius with distance: 45% of distance, with a minimum of 50 cm. Combine repeated position estimates using a weighted average, giving closer observations more weight.
- Prefer red when its estimate is within 25 cm of the nearest green estimate. When approaching a green target, switch it to red if red is also detected at the same location.
- Add a small heading integral term during straight driving (PASS), configured by `HEADING_I_PWM_PER_DEG_S` in `MapConfig.h`; set it to 0 to disable it.
- In `GreenGuide.h`, if red is seen for at least three consecutive frames, is at least 50‰ wide, is on the left side of the image, and then disappears for at least 0.9 s without leaving through the left edge, treat it as being beside the car and stop after another 25+50 cm of straight travel. This rule does not depend on width-based distance estimation (`RED_LEFT_VIEW_AHEAD_CM` in `MapConfig.h`).
- `tests/red_leave_test.cpp` replays the red frames from camera1.csv. Without this rule, the car overshoots; with it, the car stops.

**Known limitation:** If the red sign's effective width is much smaller than the green signs' and it exits through the left image edge instead of disappearing abruptly, distance estimation alone can cause more than 100 cm of overshoot. The simulation's "narrow red 0.35" variant reports this behavior without asserting a pass/fail result. Save camera.csv and log.csv together for the next test.

## Update 3: After log3 / camera2.csv

- In log3, the car **stopped automatically** (`state=2, phase=4, fault=0`, `x=317.8 cm`). The user measured the stopping position at approximately 15–20 cm beyond the red sign.
- The red sign was about two-thirds the size of a green sign. Added `RED_SIZE_RATIO=0.67` in `MapConfig.h`, scaling red width-to-distance estimation to two-thirds of the green width.
- Viewed at an angle, signs appear narrower, making width an unreliable distance cue. Green/red bearings (blob centers) determine direction, while width provides only a rough distance estimate. The abrupt-red-disappearance rule does not depend on width.
- Multi-frame bearing triangulation with odometry and least squares was tried but performed worse in simulation than the current method. Odometry and heading noise made the short baseline unstable, so the approach was abandoned and is not included in the firmware.
- Added four columns at the end of the ESP32's camera.csv: green/red blob top and height (`green_top_pm`, `green_h_pm`, `red_top_pm`, `red_h_pm`). These help determine whether red disappeared because it was clipped by the detection region's lower boundary at 90% of image height. Reflash the ESP32 to use them.
- Added simulation variants for a two-thirds-size red sign (now the default), a red sign the same size as green (informational only: the red estimate is too close, so the car stops beside it instead of beyond it), and angled signs (informational only: minimum lateral clearance is about 3 cm, so contact is possible).

## Update 4: log4 / camera3_1.csv (3 cm Red Sign, 4 cm Green Signs)

- In log4, the car stopped automatically (`state=2`) at `x=307.6`, approximately 33 cm beyond the red sign at `x≈275`. The width-based red-target estimate was 258.9, about 16 cm closer than the true position, followed by the 50 cm passing margin.
- In its final frame, red was 140‰ wide at horizontal position 270‰, with the blob's lower edge at only 71% of image height. It was not clipped by the 90% lower boundary, but then disappeared abruptly. The red-pixel count also halved in the last frame. This suggests shadow or reflection darkened the sign below the `r>=60` red threshold, rather than a geometric disappearance. At that moment, the red sign was approximately 60 cm ahead of the car in log4 and 75 cm ahead in log3.
- Changes in `MapConfig.h` on the UNO:
  - `RED_SIZE_RATIO=0.75` for a 3 cm red sign and 4 cm green signs.
  - `RED_PASS_MARGIN_CM=40`: when using a width-based red-sign position estimate, stop 40 cm beyond it instead of 50 cm.
  - After an abrupt red disappearance, set the red-sign position to the car's last-red-observation position plus `RED_VANISH_AHEAD_CM=64`, then stop `RED_VANISH_MARGIN_CM=14` cm beyond that point. Use this disappearance-based position directly instead of choosing the nearer of it and the previous estimated position.
  - Tuning: if the car stops before the red sign, increase `RED_VANISH_MARGIN_CM`. If it overshoots too far, reduce that value or reduce `RED_VANISH_AHEAD_CM`.
- The replay test (`tests/red_leave_test.cpp`) uses the positions from log4 and red frames from camera3_1. The car stops around `x=300`, with the red sign around `x=275`, reported as roughly 20 cm beyond the sign.
- Added a simulation variant in which red disappears 60 cm ahead of the car. Same-size red/green signs, angled signs, and an especially narrow red sign (0.35) remain informational cases without pass/fail assertions.

## Update 5: Analysis of log6/log7 and camera4/camera5

Issues shown by the logs and the corresponding changes:

1. **Red consistently disappeared around 26–28% of image width from the left edge**, in all five runs. Vignetting or white-balance variation on the left made the red sign darker and less saturated, causing detection to fail. Added `redPixelDim` in the ESP32's `RedDetector.h`. `RoiCamera.h` applies relaxed red thresholds only within the leftmost 34% of the image. **Reflash the ESP32.**
2. **The car stopped too far beyond the red sign, by about 30 cm.** When red disappeared, the sign was approximately 48 cm ahead of the position where it was last seen; the previous calculation used 64 cm + 14 cm. The new values are `RED_VANISH_AHEAD_CM=48` and `RED_VANISH_MARGIN_CM=10`.
3. **Straight-line drift and sudden target jumps:** green clutter at the right image edge (`cx` 880–960) could replace the target after a single frame. `locate()` and red tracking now ignore blobs more than 10° to the right of the car's heading (`MAX_SIGN_RIGHT_DEG`). A closer sign must be consistent for two consecutive frames before replacing the target.
4. **Motor imbalance:** increased heading integral gain from 0.25 to 0.7 and the limit from 14 to 22. The integral accumulates only in SEEK/PASS with heading error below 12°; it is held without decay in other phases.
5. **Keep Sign width at 10 cm.** This is an effective camera scale, including halos and threshold expansion, rather than the physical sign width. Changing it to 4 cm reduces all distance estimates by a factor of 2.5, leading to incorrect judgments about whether a sign is still ahead or has already been passed. Lateral avoidance may then start too late, causing a collision. Sign clearance controls only the lateral distance from signs; it does not affect when the car stops.

Tests: `bash tests/run_tests.sh` (host tests with stubs, not target-board compilation). Added a right-edge-clutter simulation, changed the red-disappearance distance to 48 cm, and added replay of actual log7 frames, with an expected stop 3–25 cm beyond the red sign.

## Update 6: log8/log9 and camera6/camera7 — Long-Distance Laboratory Tests

1. **Drift toward the target over long distances:** the logs showed a persistent heading of +6 to +9° during PASS, caused by proportional-control steady-state error and a weak integral term. Over six seconds of driving, this produced 13 cm of lateral drift, and the final run hit the red sign.
   - Added lateral position holding: record the car's lateral position on entering PASS, then use `LINE_GAIN_DEG_PER_CM=0.5`, limited to ±10°, to return to that line during SEEK/PASS.
   - Increased heading integral gain from 0.7 to 1.0 and the limit from 22 to 28.
   - Adopt the estimated sign-row direction more quickly. Each log estimated it at 3–5° left of the initial heading. Increased `LANE_LEARN_GAIN` from 0.3 to 0.6; simulation consistently favored 0.6.
2. **More precise stopping at the red sign:** multiply speed by `RED_SPEED_K=0.70` when the target is red to improve stopping accuracy at higher speeds.
3. **Added the web option "Signs stand on the car's: LEFT / RIGHT"**, defaulting to LEFT. In RIGHT mode, the UNO mirrors image x, y, yaw, and pan angle to reuse the same left-side logic, then mirrors the output target heading back. SEARCH servo scanning and in-place turning are also mirrored. Positive pan angle now means toward the sign side. N101 gains the `D` field (`0` for left, `1` for right; default `0`). The `target_y` value in telemetry / log.csv is converted back to real coordinates and is negative in RIGHT mode.
4. The relaxed red threshold now applies to the outer third at both image edges, supporting RIGHT mode as well.

Tests: added RIGHT-mode simulations, including +15° camera pan, motor bias, and search, plus high-speed simulations at 95–105 PWM. All passed. Simulations also passed when the camera-frame interval was changed to the measured 270 ms.

Not yet verified: these changes have only been exercised with host stubs and simulation. They have not been run on the car or target boards, nor compiled with avr-gcc.

## Update 7: Separate left / right tuning, close-range safety, faster driving (log12-14, log_1 / log_2)

Test layout used from here on: start (camera) to first green about 50 cm, signs 50 cm apart, red 50 cm after the last green; log_1 / log_2 are a 5 m track (9 green + 1 red). log_1 = signs on the left (finished, stopped about 46 cm beyond the red), log_2 = signs on the right (the car drove into a sign).

What the logs show:

1. **Motor pull and steering gain.** The car pulls left in every run. Regression of yaw rate against the wheel difference (logs 12, 13, 14) shows that the car goes straight at `pwm_r - pwm_l` of about -13 at 65 PWM (about -0.2 x speed) and that it turns only 0.33 deg/s per PWM of wheel difference. With the old gain (0.8 PWM per degree) the car therefore kept a heading error of about 9 degrees in APPROACH, where there is no integral term. On the left side the pull is towards the signs, on the right side it is away from them.
2. **log_2 (right side, crash).** The car first drifted left (yaw +12 deg, y = +26 cm, i.e. about 50 cm from the row). While it approached, the estimated sideways position of the target moved from y = -5.7 cm to y = -43 cm, although the row is straight (the last camera frames put the sign at about y = -26 cm). The old rule ignored the sign during the last 25 cm and drove on the stale estimate, so the planned path passed about 7 cm from the sign, while the camera showed the sign straight ahead (cx about 460, width 150 -> 560 permille) for about 1.5 s.
3. **Width-based distance.** From camera_2 / log_2: a sign is about 10 cm wide in the image at 25-30 cm but only about 7.5 cm wide at 40-90 cm (edge pixels are lost). A distance that is too long pushes the estimated sign away along the line of sight, i.e. farther sideways. Signs 50 cm apart also merge into one wide blob when seen along the row, so a wide blob is not always a near sign.
4. **Right-side red** is only 30-40 permille wide and fades early (log13), so the old rule stopped about 130 cm beyond it.

Changes (UNO only; `DragRace_UNO/*`):

- **Left and right have their own numbers** (`SIDE_TUNE[2]` in `MapConfig.h`): steering trim (left -6, right -7 PWM at 65 PWM, scaled with the actual speed because the pull grows with speed), red-stop rule (`redMinW`, `redEdgeMin`, `redAheadCm`; the left side keeps the old width-based stop, the right side uses a vanish rule: red seen at least 25 permille wide, then gone, stop 90 + 10 cm after the last position where it was seen), and an extra sideways clearance on the right (`clearAdd` = +6 cm).
- **Heading gain 0.8 -> 2.5 PWM/deg** (time constant about 0.6 s). It also makes a wrong gyro sign show up within about 6 s in the simulation (with 2.0 it took 15 s).
- **Green distance factor `GREEN_WIDTH_K` = 0.8** (the web "Sign width" stays 10 and the red estimate is unchanged). It errs on the near side, which is the safe side.
- **Close-range override:** a view of the target sign between 20 and 70 cm now replaces the stored estimate (weight 0.8), also in the last 25 cm.
- **Row prior:** a far estimate of the next sign may not be sideways of the previous sign by more than `ROW_BASE_CM + ROW_SLOPE x distance` (10 cm + 0.2 x distance).
- **Guard:** a sign closer than 60 cm whose sideways offset from the car heading is below 12 cm makes the car steer 30 degrees away (towards the lane side) for 0.7 s at half speed, renewed by every frame that still sees it. In a replay of the real log_2 frames it fires at x = 346 (the car stopped at x = 368 after hitting the sign). It also fires about once in the left replays (merged blobs) and then only increases the clearance.
- **Speed:** default cruise 65 -> 80 PWM (the web page default is 80 after re-flashing the ESP32; otherwise type it into the Speed field). The simulation passes 76-84 PWM and 95-105 PWM, also with the slow camera.

Tests: the simulation now uses the measured turn response (0.28 of an ideal differential drive), a 0.12 s motor lag, a 35 % far-range width loss for green signs, 10 cm world signs and extra variants (fast 80 / fast 95-105 with pull and far-range width loss, both sides). `bash tests/run_tests.sh` passes. Replays of the real logs (log12, log14, log_1 = left; log13, log_2 = right) were used to check the red stop rule and the guard open-loop only; the car path itself cannot be replayed.

Not verified: none of this has run on the car or been compiled with avr-gcc. The sideways position of the signs in the real world was not measured, so the estimate of -26 cm for log_2 is derived from the last frames only.

## Update 8 (log16 / camera14, target on the LEFT: car first drifted away to 60-70 cm, then swung back)

- **Cause:** the new "guard" (Update 7) fired on the very first frames. The first signs of the row, 50 cm apart, merge into one wide blob that looks close and in the path (d about 46 cm, offset 7 cm). The guard then turned the car 30 degrees to the right with saturated steering (yaw 0 -> -54 deg, y = -31 cm), so the car left the 20-30 cm lane, and only came back later in a big curve.
- **Fix (`GreenGuide.h`, `MapConfig.h`):**
  - The guard fires only if the blob is in the path and closer than `GUARD_RANGE_CM` (45 cm) AND either nearer than `GUARD_SURE_CM` (28 cm), or its width has grown by `GUARD_GROW_K` (1.08) since the previous in-path frame (tracked from `GUARD_TRACK_CM` = 90 cm). A merged blob that does not grow no longer triggers it.
  - The guard heading is lane + `GUARD_TURN_DEG` (20 deg), never more than `GUARD_MAX_DEV_DEG` (25 deg) from the lane heading.
- **Replay of the real logs (open loop):** log16 / camera14 at the fitted camera delay: no guard at the start any more. The right-side crash log still triggers the guard at x about 351 cm; the earlier left logs show the same triggers as before (only real, growing signs).
- **Tests:** `tests/run_tests.sh` passes; the simulation rows equal the Update 7 results (the extra growth rule was loosened with the 28 cm "sure" distance, because 1.12 growth alone let 2 of 300 far-shrink rows touch a sign).
- **Not verified:** nothing has run on the car. The right side with enough room, and the true sideways distance by ruler, are still untested. Re-flash the UNO only.
