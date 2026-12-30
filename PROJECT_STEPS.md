# ISRO Drone Automation Project Steps

This file records the project progress step by step: issues faced, changes made, and the current behavior after each correction.

## Step 1 - Create Independent Drone Automation Repo

Goal: Stop working inside the borrowed `AUTONOMUS--master` repo and create a standalone project controlled by us.

Changes made:

- Created a new independent repo at:
  - `/Users/sanskarbansal/Downloads/isro-drone-automation`
- Copied only the necessary project files:
  - `mission_main.py`
  - `height_kf.py`
  - `requirements.txt`
  - `README.md`
  - `.gitignore`
- Initialized local git repo on branch `main`.
- Kept the repo local only. No GitHub remote/push was added.

Current result:

- All future work should happen inside `isro-drone-automation`.
- The repo is independent from the old project folder.

## Step 2 - Establish UDP-Based Drone Connection

Goal: Use the known working MAVLink UDP connection instead of direct Jetson/Pixhawk serial while testing.

Changes made:

- Set default connection in `mission_main.py` to:
  - `udp:127.0.0.1:14552`
- Added support for overriding connection with:
  - `--connect`
- Added README instructions for running MAVProxy:
  - `venv/bin/mavproxy.py --master=udpin:0.0.0.0:14550 --out=udp:127.0.0.1:14552`

Issues faced:

- `/dev/ttyACM0` did not exist on Mac.
- UDP initially timed out because MAVProxy was not installed/running.
- Installed required dependencies:
  - `MAVProxy`
  - `pyserial`
  - `gnureadline`

Current result:

- Drone connects through UDP/MAVProxy.
- `mission_main.py` can talk to Pixhawk through `udp:127.0.0.1:14552`.

## Step 3 - Fix Arming Detection

Goal: Make the script correctly detect when the drone is armed.

Issue faced:

- Drone visibly armed and MAVProxy showed it armed, but DroneKit `vehicle.armed` still returned `False`.

Changes made:

- Added MAVLink-based armed-state check using:
  - `vehicle._master.motors_armed()`
- Kept DroneKit armed state visible in status for comparison.

Current result:

- Arming is detected correctly.
- The script no longer aborts just because DroneKit cached armed state is stale.

## Step 4 - Add Safe Takeoff, LiDAR Preflight, and Landing Commands

Goal: Create a reliable command flow for takeoff, hover, land, and emergency stop.

Changes made:

- Added command prompt flow:
  - `takeoff`
  - `land`
  - `stop`
  - `kill`
  - `status`
  - `help`
  - `lidar`
- Added LiDAR test command.
- Added LiDAR preflight check.
- Allowed ground LiDAR readings like `0.01 m` during preflight.
- Added liftoff detection before enabling altitude hold.
- Added backup landing on failed takeoff if the drone is armed.

Issues faced:

- Initial preflight rejected ground LiDAR readings because the drone was sitting on the ground.
- Fixed by separating:
  - LiDAR alive/plausible check before takeoff
  - airborne-valid LiDAR check after liftoff

Current result:

- Drone can take off after command.
- Drone can land after command.
- Emergency stop is available.
- LiDAR can be tested before flight.

## Step 5 - Tune Altitude Hold

Goal: Reduce vertical oscillation during hover.

Issue faced:

- Drone reached target height, dropped, rose again, and continued oscillating.

Changes made:

- Reduced altitude controller gains:
  - `ALT_KP = 0.28`
  - `ALT_KD = 0.18`
- Added altitude deadband:
  - `ALT_DEADBAND_M = 0.04`
- Added thrust rate limiting:
  - `MAX_THRUST_STEP = 0.006`
- Added thrust smoothing:
  - `THRUST_SMOOTH_ALPHA = 0.25`
- Added debug output for altitude error.

Current result:

- Hover became much smoother.
- Drone holds altitude much better than before.

## Step 6 - Add Terminal Movement Commands

Goal: Allow controlled horizontal testing before full X-Y localization is available.

Changes made:

- Added typed movement commands while hovering:
  - `w` - forward
  - `a` - left
  - `s` - backward
  - `d` - right
  - `h` - hover/level
- These commands keep altitude hold active.

Important note:

- This is not true position hold.
- `h` levels attitude but the drone may still drift due to momentum and lack of X-Y localization.

Current result:

- Drone can be nudged through terminal commands while altitude hold continues.

## Step 7 - Add Open-Loop Distance Movement

Goal: Start moving toward hardcoded mission paths before optical flow/vision localization is ready.

Changes made:

- Added approximate distance commands:
  - `forward 1`
  - `back 1`
  - `left 1`
  - `right 1`
- Added short forms:
  - `f 1`
  - `b 1`
  - `a 1`
  - `d 1`
  - `r 1`
- Added movement tuning constants:
  - `DISTANCE_MOVE_TILT_DEG`
  - `ESTIMATED_MOVE_SPEED_MPS`
  - `MAX_DISTANCE_COMMAND_M`
  - `POST_MOVE_HOVER_S`

Important note:

- These moves are open-loop and approximate.
- Accuracy depends on battery, weight, propwash, drift, and actual speed.

Current result:

- Drone can execute approximate hardcoded movement segments.
- This is the first bridge toward survey-path execution.

## Step 8 - Add RC Assist and Safer Manual Takeover

Goal: Allow pilot intervention during autonomous flight without causing sudden thrust loss.

Issue faced:

- First takeover attempt switched directly to `STABILIZE`.
- Since transmitter throttle was low, motors dropped and the drone fell.

Changes made:

- Changed behavior so right joystick movement does not immediately switch to `STABILIZE`.
- Right joystick now controls roll/pitch while autonomous thrust continues.
- Full manual takeover happens only when transmitter throttle rises above the current autonomous thrust threshold.

Current behavior:

- Move right joystick:
  - RC roll/pitch assist becomes active.
  - Autonomous altitude thrust continues.
- Release right joystick:
  - Script returns to autonomous roll/pitch commands.
- Raise throttle above autonomous thrust threshold:
  - Script switches to `STABILIZE`.
  - Autonomous commands stop.
  - Pilot has full manual control.

Current result:

- Pilot can redirect the drone during autonomous flight with lower crash risk.

## Step 9 - Increase RC Assist Authority

Goal: Make right joystick intervention stronger because the previous response was too weak.

Issue faced:

- Right joystick changed drone direction too slowly in autonomous mode.

Changes made:

- Increased global attitude clamp:
  - `MAX_TILT_DEG = 10.0`
- Increased RC assist maximum tilt:
  - `RC_ASSIST_MAX_TILT_DEG = 8.0`
- Left terminal movement unchanged:
  - `MANUAL_TILT_DEG = 3.0`
  - `DISTANCE_MOVE_TILT_DEG = 3.0`

Current result:

- RC right joystick has stronger roll/pitch authority during autonomous mode.
- Terminal movement commands remain gentle.

## Step 10 - Add Project Step Log

Goal: Maintain a written record of the project decisions, issues, fixes, and current behavior.

Changes made:

- Added this file:
  - `PROJECT_STEPS.md`

Current result:

- From now onward, meaningful project changes should also be recorded here.

## Step 11 - Confirm and Increase RC Assist Authority in ISRO Repo

Goal: Ensure the active `isro-drone-automation` repo has stronger right-stick response during autonomous mode.

Issue faced:

- The intended RC assist increase had not persisted in the active isro repo.
- The code still had:
  - `MAX_TILT_DEG = 6.0`
  - `RC_ASSIST_MAX_TILT_DEG = 5.0`

Changes made:

- Increased global tilt clamp:
  - `MAX_TILT_DEG = 10.0`
- Increased RC right-stick assist authority:
  - `RC_ASSIST_MAX_TILT_DEG = 8.0`
- Left terminal movement and distance movement unchanged:
  - `MANUAL_TILT_DEG = 3.0`
  - `DISTANCE_MOVE_TILT_DEG = 3.0`

Current result:

- In autonomous mode, right joystick movement can command stronger roll/pitch while autonomous thrust continues.
- Terminal commands remain gentle.

## Step 12 - Prepare for Florange FlowHold Integration

Goal: Start integrating Agam Robotics Florange optical-flow/range sensor after manual testing showed FlowHold is stable.

Known hardware/status:

- Florange is connected through CAN.
- Optical-flow values are visible and changing.
- X/Y appear swapped, but manual FlowHold is still working well.
- Florange rangefinder height is working through `vehicle.rangefinder.distance`.
- TF Mini Plus is no longer being used.
- Manual FlowHold testing is better than Loiter/PosHold on the current setup.
- Target height remains:
  - `TARGET_HEIGHT_M = 1.5`

Decision:

- Keep current takeoff approach for now:
  - autonomous takeoff in `GUIDED_NOGPS`
  - later switch to FlowHold after takeoff by command
- Do not immediately replace the takeoff controller until FlowHold mode switching is verified from code.

Changes made:

- Added a diagnostic command:
  - `modes`
- `modes` prints Pixhawk mode mapping from MAVLink so we can confirm the exact code-side mode name for FlowHold.

Next planned work:

- Run `modes` while connected to Pixhawk.
- Confirm exact FlowHold mode key.
- Add a `flowhold` command to switch into FlowHold after autonomous takeoff.
- After FlowHold switching works, redesign movement commands to use FlowHold-friendly nudges rather than direct attitude/thrust control.

## Step 13 - Add FlowHold Command After Takeoff

Goal: Allow the current working autonomous takeoff to remain unchanged, then switch to ArduPilot FlowHold by terminal command.

User decision:

- Keep current takeoff method:
  - `takeoff` arms, enters `GUIDED_NOGPS`, takes off, and reaches target height.
- After takeoff, user will type:
  - `flowhold`

Changes made:

- Added FlowHold mode candidates:
  - `FLOWHOLD`
  - `FlowHold`
  - `Flow_Hold`
- Added mode-name resolver using Pixhawk mode mapping.
- Added command:
  - `flowhold`
- When FlowHold is active:
  - ArduPilot handles altitude and X-Y position hold.
  - The script stops sending `GUIDED_NOGPS` attitude/thrust commands.
  - Commands still available:
    - `land`
    - `stop`
    - `status`
    - `modes`
    - `lidar`
    - `help`
- Existing movement commands are paused in FlowHold until FlowHold-friendly movement nudges are implemented.

Current result:

- Test sequence is now:
  - `takeoff`
  - wait for stable hover
  - `flowhold`
  - observe Florange/ArduPilot position hold
  - `land`

Next planned work:

- Verify that code-side FlowHold mode switch works.
- If stable, implement FlowHold movement nudges using RC override/manual-control style commands.

## Step 14 - Add Full Manual Throttle Takeover Monitoring in FlowHold

Goal: Preserve the same transmitter safety behavior after switching from `GUIDED_NOGPS` into FlowHold.

Issue identified:

- In `GUIDED_NOGPS`, the script continuously runs `control_step()`, which checks transmitter throttle for full manual takeover.
- In FlowHold, the script stops sending attitude/thrust commands so ArduPilot can handle hold.
- Because of that, throttle takeover monitoring also needed to run separately during FlowHold.

Changes made:

- While `flowhold_active` is true, the hover loop now calls:
  - `check_manual_takeover()`
- The script still does not send attitude/thrust commands in FlowHold.
- If transmitter throttle crosses above the autonomous thrust threshold, the script switches to:
  - `STABILIZE`
- After switching to `STABILIZE`, autonomous commands stop and pilot has full transmitter control.

Current result:

- In FlowHold:
  - normal FlowHold position hold continues
  - `land`, `stop`, `status`, `modes`, `lidar`, and `help` still work
  - raising throttle above autonomous threshold triggers full manual takeover

## Step 15 - Attempted Script Altitude Thrust Control in FlowHold - Rolled Back

Goal: Prevent sudden descent when switching from script-controlled `GUIDED_NOGPS` hover into FlowHold without requiring the transmitter throttle to be at mid-stick.

Issue faced:

- Drone was hovering at target height in `GUIDED_NOGPS`.
- User typed:
  - `flowhold`
- Mode switched successfully to FlowHold, but the drone descended/landed.

Cause of the earlier descent:

- In `GUIDED_NOGPS`, the script was providing thrust.
- In FlowHold/AltHold-style modes, the flight controller obeys transmitter throttle.
- If transmitter throttle is low during the mode switch, ArduPilot interprets that as descent.

Attempted changes:

- Removed the requirement to move transmitter throttle to mid-stick before FlowHold.
- Added FlowHold throttle override:
  - `FLOWHOLD_THRUST_OVERRIDE_ENABLED = True`
- In FlowHold:
  - ArduPilot/Florange handles X-Y position hold.
  - The script continues using rangefinder height control.
  - The script updates throttle override on RC channel 3.
- On land, stop, backup landing, and full manual takeover:
  - throttle override is cleared.

Current result:

- This approach was unsafe and has been removed.
- Reason: RC throttle override in FlowHold/AltHold-style modes can be interpreted aggressively by ArduPilot and caused a sudden climb/crash.
- The code was rolled back to the safer behavior:
  - no script throttle override in FlowHold
  - `flowhold` requires transmitter throttle to be near mid-stick/hover range before switching
  - FlowHold/ArduPilot controls altitude and position after switch

Safety lesson:

- Do not mix companion-computer throttle override with FlowHold until tested with props removed and strict PWM limits.
- Mode switches into FlowHold must account for the physical transmitter throttle position.

## Step 16 - Restore Safe FlowHold Switching

Goal: Prevent another crash caused by script throttle override in FlowHold.

Changes made:

- Removed FlowHold throttle override code.
- Removed `flowhold_control_step()`.
- Restored throttle safety window:
  - `FLOWHOLD_MIN_THROTTLE = 1400`
  - `FLOWHOLD_MAX_THROTTLE = 1600`
- `flowhold` now switches only if transmitter throttle CH3 is within that safe window.
- In FlowHold, the script does not send attitude/thrust commands.
- In FlowHold, the script only monitors throttle for full manual takeover and still allows:
  - `land`
  - `stop`
  - `status`
  - `modes`
  - `lidar`
  - `help`

Current result:

- Safe test procedure:
  - take off in `GUIDED_NOGPS`
  - move transmitter throttle near FlowHold/AltHold hover position
  - type `flowhold`
  - let ArduPilot/Florange handle position and altitude

## Step 17 - Fix Guided Pitch Direction, Soften Takeoff, and Add FlowHold Nudges

Goal: Improve current working flight behavior without changing the safe FlowHold throttle handoff rule.

Issues observed:

- In `GUIDED_NOGPS`, right joystick forward/backward response was swapped.
- Takeoff overshot the target height significantly before settling.
- In FlowHold, user wants keyboard movement such as `forward 1`, then FlowHold should hold the new position.

Changes made:

- Fixed Guided_NoGPS RC pitch assist sign:
  - right/left were already correct
  - forward/backward are now flipped to match transmitter expectation
- Added gentler takeoff capture:
  - `TAKEOFF_CLIMB_MAX_THRUST = 0.54`
  - `TAKEOFF_CAPTURE_BAND_M = 0.15`
  - `TAKEOFF_SETTLE_S = 2.0`
- Takeoff now tries to enter the configured target band instead of aggressively climbing and then correcting down.
- Added FlowHold nudge movement:
  - `forward 1`
  - `back 1`
  - `left 1`
  - `right 1`
  - short forms still work.
- FlowHold movement uses short RC roll/pitch override pulses and clears overrides after each pulse.
- Overrides are cleared on:
  - land
  - stop
  - backup landing
  - full manual takeover

Important safety notes:

- FlowHold movement is still approximate, not exact odometry.
- FlowHold should brake and hold after the nudge.
- Right-stick correction may be felt between short pulses; full manual takeover via throttle remains the strongest safety path.

Current result:

- Guided_NoGPS RC assist direction should match the transmitter better.
- Takeoff should approach target height more gently, with the goal of staying within about +/-15 cm.
- FlowHold has first-version keyboard nudge movement for testing.

## Step 18 - Tune FlowHold Forward/Backward Nudge Direction and Strength

Goal: Correct FlowHold keyboard nudge direction and make movement less aggressive.

Issue observed:

- In FlowHold, forward/backward keyboard movement direction was reversed.
- FlowHold nudge movement was too strong.

Changes made:

- Reversed FlowHold forward/backward pitch override mapping.
- Reduced nudge PWM strength:
  - from `1650 / 1350`
  - to `1600 / 1400`
- Left/right mapping was left unchanged.

Current result:

- `forward ...` and `back ...` should move in the correct direction in FlowHold.
- FlowHold nudge movement should be gentler.

## Step 19 - Smooth FlowHold Nudge Movement

Goal: Remove wobble during FlowHold keyboard movement and reduce the tendency to move forward then return toward the old position.

Issue observed:

- FlowHold nudge movement used short RC override pulses with gaps.
- This made motion look wobbly instead of smooth.
- The drone sometimes moved forward and then came back near the previous position, likely because the repeated pulse/release pattern fought FlowHold's braking/hold behavior.

Changes made:

- Replaced pulse-gap movement with continuous smooth RC override.
- Added ramp-in/ramp-out around the nudge command:
  - `FLOWHOLD_NUDGE_RAMP_S = 0.25`
- Added update period:
  - `FLOWHOLD_NUDGE_UPDATE_S = 0.05`
- Added center PWM:
  - `FLOWHOLD_CENTER_PWM = 1500`
- FlowHold commands like `forward, 1` now parse the same as `forward 1`.

Current result:

- FlowHold movement should feel closer to holding the transmitter stick smoothly.
- Distances remain proportional:
  - `forward 0.1`
  - `forward 0.3`
  - `forward 0.7`
  - `forward 1`
- FlowHold should brake and hold the new position after the nudge.

## Step 20 - Short Distance Command Format

Goal: Make distance movement commands faster to type during testing and reduce command-entry mistakes.

Requested command style:

- `f1` or `f 1`
- `f0.2` or `f 0.2`
- `b1` or `b 1`
- `l1` or `l 1`
- `r1` or `r 1`

Changes made:

- Distance movement parser now accepts compact short commands with or without a space.
- Decimal distances are accepted, such as `f0.2` and `b 0.4`.
- Long distance command aliases like `forward 1` and `back 1` were removed from the parser.
- Live hover controls remain unchanged:
  - `w/a/s/d` for directional nudging
  - `h` for hover/level

Current result:

- Short mission distance commands are now the main supported format.
- Examples:
  - `f0.2`
  - `f 1`
  - `b0.4`
  - `l1`
  - `r 1`

## Step 21 - Standardize Distance Test Commands

Goal: Use one clear command pattern for short FlowHold/GUIDED distance tests.

Selected test distances:

- `0.3 m` for small movement checks
- `1 m` for longer movement checks

Command format:

- Forward:
  - `f0.3` or `f 0.3`
  - `f1` or `f 1`
- Back:
  - `b0.3` or `b 0.3`
  - `b1` or `b 1`
- Left:
  - `l0.3` or `l 0.3`
  - `l1` or `l 1`
- Right:
  - `r0.3` or `r 0.3`
  - `r1` or `r 1`

Changes made:

- Updated `help` output to show this exact command format.
- Parser already supports these commands with or without a space.

## Step 22 - Add Local Position and Optical Flow Diagnostics

Goal: Stop guessing distance from time and start checking whether Pixhawk's optical-flow EKF estimate can be used for accurate movement.

Inputs confirmed before this step:

- Current fallback flight behavior is working.
- Optical flow quality is usually around `120-150`.
- EKF source parameters for optical-flow/rangefinder navigation have been set.

Changes made:

- Added MAVLink listeners for:
  - `LOCAL_POSITION_NED`
  - `OPTICAL_FLOW`
  - `OPTICAL_FLOW_RAD`
  - `DISTANCE_SENSOR`
- Added message interval requests for those MAVLink messages.
- Added diagnostic commands:
  - `pos` - prints Pixhawk local NED position and velocity
  - `flow` - prints local position, optical-flow status, quality, and distance sensor data
- Added local-position feedback for short movement commands:
  - `f0.3`, `f1`
  - `b0.3`, `b1`
  - `l0.3`, `l1`
  - `r0.3`, `r1`
- Movement now tries to use `LOCAL_POSITION_NED` first.
- If local position is unavailable or stale, the script falls back to the older timed movement/nudge method.

Current result:

- `pos` and `flow` can be used to check whether Pixhawk local X/Y is usable.
- Distance commands can now stop based on measured local displacement when valid local position data is available.
- Cross-track/wind correction is not added yet; first we need to confirm X/Y sign, scale, and freshness.

Recommended test order:

- On ground, connected:
  - `pos`
  - `flow`
- In controlled low hover:
  - `takeoff`
  - `flowhold`
  - `pos`
  - `flow`
  - `f0.3`
  - `b0.3`
  - `l0.3`
  - `r0.3`

## Step 23 - Block Local Moves When Hover Estimate Is Drifting

Goal: Prevent `f0.3`/`b0.3`/`l0.3`/`r0.3` from running when Pixhawk local-position drift is already too large.

Issue observed:

- On ground, local position was stable.
- In FlowHold hover, optical-flow quality and distance sensor data were alive.
- However, local N/E position drifted significantly while no movement command was being executed.
- Some hover drift was larger than the planned `0.3 m` test movement.

Decision:

- Do not run distance movement commands until local-position hover stability is verified.

Changes made:

- Added a `holdcheck` command.
- Added an automatic local-position stability check before local-position movement.
- The script now blocks local-position moves if:
  - local XY drift is above `0.12 m` during the check
  - local XY speed is above `0.12 m/s`
  - local position is missing or stale
- If stability check fails, the script prints `LOCAL MOVE BLOCKED` and does not run the distance command.

Current result:

- `pos` and `flow` are still available for diagnosis.
- Before testing `f0.3`, run:
  - `holdcheck`
- If `holdcheck` fails, do not run movement commands yet.

## Step 24 - Reduce Movement Strength and Add Auto Square Path

Goal: Make short movement commands gentler and add a small autonomous path command for mission-style testing.

Flight observation:

- FlowHold sometimes passed `holdcheck` and allowed `0.3 m` movement.
- Some movement attempts were blocked because local-position drift was still too high.
- During several movement commands, RC assist messages appeared, so movement strength was reduced to make the drone less aggressive.

Changes made:

- Reduced GUIDED distance movement tilt:
  - from `DISTANCE_MOVE_TILT_DEG = 3.0`
  - to `DISTANCE_MOVE_TILT_DEG = 2.0`
- Reduced FlowHold RC nudge strength:
  - from `1600 / 1400`
  - to `1550 / 1450`
- Reduced estimated movement speeds used for timeouts/fallback timing:
  - `ESTIMATED_MOVE_SPEED_MPS = 0.25`
  - `FLOWHOLD_ESTIMATED_MOVE_SPEED_MPS = 0.18`
- Added `auto` command.

Auto path:

- `f0.3`
- `r0.3`
- `b0.3`
- `l0.3`

Safety behavior:

- `auto` works only after takeoff and FlowHold.
- Each leg still runs the local-position stability check.
- If any leg is blocked or cannot complete safely, `auto` aborts the remaining path.

Important note:

- `f0.3` means `0.3 meters`, not `0.3 seconds`.
- Movement duration is only a fallback/timeout detail; the preferred stop condition is local-position displacement.

## Step 25 - Relax Holdcheck and Add Neutral Auto Sequence

Goal: Make the stability gate slightly less strict and make the `auto` path run more continuously with neutral holds between movement legs.

Changes made:

- Relaxed local-position stability limits:
  - drift limit from `0.12 m` to `0.18 m`
  - speed limit from `0.12 m/s` to `0.18 m/s`
- Added `n` as a neutral/hover command.
- Updated `auto` path to:
  - `f0.3`
  - `n`
  - `r0.3`
  - `n`
  - `b0.3`
  - `n`
  - `l0.3`
- In `auto`, the script now performs one local-position stability check before starting the sequence.
- Individual auto legs do not repeat the full 2-second holdcheck, making the path more continuous.
- If a leg cannot complete safely, `auto` still aborts.

Safety note:

- Because `auto` is now more continuous, run manual `holdcheck` first.
- Test `auto` only when the drone is calm in FlowHold and battery voltage is healthy.

## Step 26 - Add D455 Blue Pad Vision Detector

Goal: Start the markerless precision landing pipeline using the 1 m x 1 m bright blue base station as the visual target.

Constraints:

- ArUco markers, AprilTags, and other artificial markers are not allowed.
- The base station is a plain bright blue square.
- First version must not command the drone.

Changes made:

- Added `vision_landing.py`.
- The script uses Intel RealSense D455 color and depth streams.
- It detects the blue landing pad using HSV thresholding.
- It validates the target using:
  - contour area
  - aspect ratio
  - solidity
  - border rejection
- It estimates:
  - target center in pixels
  - pixel error from image center
  - approximate right/forward offset in meters
  - depth from the depth image
- It prints detection status and shows a debug window with color image and mask.

Run command:

```bash
python vision_landing.py
```

HSV tuning example:

```bash
python vision_landing.py --lower-blue 90,80,50 --upper-blue 130,255,255
```

Current result:

- We can now test landing pad detection safely on the bench before connecting it to drone control.
- Next step after detection is stable:
  - validate error signs
  - add no-prop command printout
  - then integrate with `mission_main.py` for alignment only

## Step 27 - Add Camera Offset Compensation

Goal: Correct landing-pad error so alignment is based on the drone body center, not the camera center.

Measurement:

- D455 RGB camera optical center is `12 cm` forward of drone body center.
- D455 RGB camera optical center is `1 cm` left of drone body center.

Body-frame convention:

- forward is positive
- right is positive
- left is negative

Configured offsets:

- `camera_forward_offset_m = 0.12`
- `camera_right_offset_m = -0.01`

Changes made:

- `vision_landing.py` now prints camera-relative target error:
  - `cam_right_m`
  - `cam_forward_m`
- It also prints drone-center-corrected target error:
  - `drone_right_m`
  - `drone_forward_m`
- Added command-line overrides:
  - `--camera-forward-offset-m`
  - `--camera-right-offset-m`

Important note:

- A camera-centered landing would put the camera over the base center, not the drone center.
- Final landing control should drive `drone_right_m` and `drone_forward_m` toward zero.

## Step 28 - Improve Blue Pad Detection Robustness

Goal: Reduce intermittent `target_found=False` flicker during markerless blue pad detection.

Issue observed:

- After camera mount/offset testing, detections alternated between valid and invalid.
- Valid contours had aspect ratio around `0.65-0.71`, which was close to the old minimum aspect threshold.
- The offset compensation did not cause detection failure; it only changes printed corrected errors.

Changes made:

- Relaxed default contour aspect limits:
  - `--min-aspect` from `0.65` to `0.45`
  - `--max-aspect` from `1.55` to `2.20`
- Relaxed solidity slightly:
  - `--min-solidity` from `0.75` to `0.70`
- Added `--miss-tolerance`.
  - Default is `5` frames.
  - The detector no longer clears lock/filter history immediately after one missed frame.

Current result:

- The detector should be less likely to flicker when the pad is angled, partially distorted by perspective, or temporarily noisy.
- Final control should still use `locked=True` and stable `drone_right_m` / `drone_forward_m`.

## Step 29 - Add Vision Landing Command Preview

Goal: Convert corrected blue-pad error into intended landing alignment commands without sending any drone commands yet.

Measured sign behavior:

- Moving the camera forward made `drone_forward_m` positive.
- Moving the camera backward made `drone_forward_m` negative.
- Moving the camera right made `drone_right_m` negative.
- Moving the camera left made `drone_right_m` positive.

Command mapping:

- `drone_right_m > deadband` -> `MOVE_RIGHT`
- `drone_right_m < -deadband` -> `MOVE_LEFT`
- `drone_forward_m > deadband` -> `MOVE_BACK`
- `drone_forward_m < -deadband` -> `MOVE_FORWARD`
- both within deadband -> `CENTERED`

Changes made:

- Added `--command-preview`.
- Added `--center-deadband-m`, default `0.05 m`.
- Command preview prints one of:
  - `MOVE_RIGHT`
  - `MOVE_LEFT`
  - `MOVE_FORWARD`
  - `MOVE_BACK`
  - `CENTERED`
  - `NO_TARGET_LOCK`

Run command:

```bash
python vision_landing.py --no-display --command-preview
```

Current result:

- We can now validate landing correction direction safely before integrating MAVLink/drone control.

## Step 30 - Add Vision UDP Bridge and FlowHold Alignment Command

Goal: Connect Jetson blue-pad detection to the flight script without copying the full repo to Jetson and without adding descent yet.

Architecture:

- Jetson runs only `vision_landing.py`.
- `vision_landing.py` sends JSON target data over UDP.
- `mission_main.py` listens for that target data.
- Flight script can print target status or perform lateral alignment in FlowHold.

Changes made in `vision_landing.py`:

- Added optional UDP output:
  - `--udp-host`
  - `--udp-port`
- Payload includes:
  - `target_found`
  - `locked`
  - `command`
  - `drone_right_m`
  - `drone_forward_m`
  - `depth_m`
  - contour quality fields

Changes made in `mission_main.py`:

- Added UDP listener on port `14650`.
- Added `vision_status`.
- Added `vision_align`.

`vision_align` behavior:

- Works only in FlowHold.
- Uses the Jetson command preview output.
- Applies gentle FlowHold roll/pitch RC overrides to center above the blue pad.
- Does not descend.
- Clears overrides if target is lost or centered.
- Completes after target is centered for `2 s`.
- Times out after `20 s`.

Test order:

- On Jetson:

```bash
python vision_landing.py --no-display --command-preview --udp-host <mac-ip> --udp-port 14650
```

- In `mission_main.py`:
  - `vision_status`
  - `takeoff`
  - `flowhold`
  - `vision_status`
  - `vision_align`
  - `land`

Safety note:

- This step performs lateral alignment only.
- No camera-based descent has been added yet.

## Step 31 - Use Selected Contour Depth for Blue Pad

Goal: Prevent wrong depth estimates when any other blue/noisy pixels are visible in the frame.

Issue observed:

- The detector was stable on a blue target, but reported depth around `1.4 m` when the actual base station distance should be around `4-5 m`.
- RealSense Viewer showed correct depth, suggesting the script's target depth calculation was too broad.

Root cause:

- `vision_landing.py` calculated depth from the whole blue mask.
- If another blue/noisy region was closer than the selected base contour, the median depth could be pulled toward the wrong object.

Changes made:

- Depth is now calculated only from the selected target contour.
- The selected contour is filled into its own mask before computing median depth.

Recommended 4-5 m base-station command:

```bash
python vision_landing.py --no-display --command-preview --udp-host <mac-ip> --udp-port 14650 --min-depth-m 3.0 --max-depth-m 6.0 --print-period 0.1
```

Current result:

- The printed `depth_m` should now correspond to the chosen blue landing-pad contour, not unrelated blue/noisy pixels.

## Step 32 - Add Vision LAND Trigger at 0.5 m

Goal: Switch Pixhawk into `LAND` mode once the drone is close enough to the blue base station.

Requested behavior:

- Camera alignment is used during final approach.
- When the base is centered and camera depth is around `0.5 m`, the script switches to `LAND`.
- `LAND` mode is needed because the base station uses it as the charging/start sequence trigger.

Changes made:

- Added constants:
  - `VISION_FINAL_LAND_HEIGHT_M = 0.5`
  - `VISION_FINAL_LAND_STABLE_S = 0.5`
  - `VISION_LAND_TIMEOUT_S = 90.0`
- Added `vision_land` command.
- `vision_land` works only in FlowHold.
- It keeps using vision lateral centering.
- If target is:
  - locked
  - centered
  - `depth_m <= 0.5`
  - stable for `0.5 s`
  then it calls the existing `land()` function and switches Pixhawk to `LAND`.

Important note:

- This step adds the final `LAND` trigger.
- Full camera-controlled descent from `4-5 m` to `0.5 m` is not added yet.
- Until descent control is added, `vision_land` will trigger only when the drone has already reached about `0.5 m` while the blue pad is centered.

## Step 33 - Payload Throttle Safety for FlowHold and Vision Landing

Goal: Keep transmitter manual takeover reliable after adding the Jetson and D455 payload.

Issue considered:

- The added Jetson and camera increase vehicle weight.
- FlowHold hover throttle may no longer be exact mid-stick.
- A script-side throttle override could interfere with transmitter takeover.

Safety decision:

- Do not use hidden throttle override for vision descent.
- Keep camera control limited to lateral centering.
- Let pilot/FlowHold throttle handle slow descent.
- `vision_land` switches to `LAND` once the target is centered and depth is about `0.5 m`.

Changes made:

- Expanded FlowHold throttle acceptance window:
  - from `1400-1600`
  - to `1350-1750`
- When `flowhold` succeeds, the script captures the current RC throttle as the FlowHold hover reference.
- Full manual takeover threshold in FlowHold is now:
  - captured FlowHold hover throttle + takeover margin
- `status` now prints the captured FlowHold hover throttle.
- Landing, backup landing, emergency stop, and manual takeover clear the captured FlowHold throttle reference.
- FlowHold override clearing also clears throttle override defensively, even though vision descent does not use throttle override.

Current behavior:

- `vision_align`:
  - camera lateral centering only
  - no descent
- `vision_land`:
  - camera lateral centering
  - pilot/FlowHold throttle descends slowly
  - switches to `LAND` at about `0.5 m` when centered
- Raising transmitter throttle above the captured hover reference plus margin remains the manual takeover path.

## Step 34 - Re-tighten FlowHold Throttle Window After Hover Calibration

Goal: Use the updated calibrated hover throttle behavior instead of the wide temporary payload throttle window.

Calibration update:

- `MOT_THST_HOVER = 0.67`
- `MOT_HOVER_LEARN = 2`
- After recalibration, takeoff and AltHold/FlowHold hover are working around mid-stick / about 50% throttle.

Changes made:

- Reduced full manual takeover margin:
  - from `80`
  - to `50`
- Re-tightened FlowHold throttle window:
  - from `1350-1750`
  - to `1450-1600`

Current result:

- `flowhold` expects transmitter throttle near calibrated hover/mid-stick.
- Manual takeover by raising throttle should happen sooner.
- The script still captures the throttle value at FlowHold entry and uses it as the takeover reference.

## Step 35 - Add Short Vision Command Aliases

Goal: Make vision landing commands faster to type during flight testing.

Aliases added:

- `vs` -> `vision_status`
- `va` -> `vision_align`
- `vl` -> `vision_land`

Full command names still work.

## Step 36 - Update Autonomous Takeoff Thrust for Jetson/D455 Payload

Goal: Fix failed autonomous takeoff after the drone became heavier with the Jetson and D455 payload.

Issue observed:

- Takeoff ramp reached only `Thr:0.58`.
- No liftoff was detected above `0.15 m`.
- The motors were not producing enough thrust for the current payload.
- ArduPilot hover calibration showed `MOT_THST_HOVER = 0.67`, but the script still used the older lighter-drone thrust limits.

Changes made:

- `BASE_THRUST`: `0.50` -> `0.67`
- `MIN_THRUST`: `0.38` -> `0.50`
- `MAX_THRUST`: `0.62` -> `0.74`
- `MAX_TAKEOFF_THRUST`: `0.58` -> `0.72`
- `TAKEOFF_CLIMB_MAX_THRUST`: `0.54` -> `0.70`

Safety note:

- The takeoff ramp is still gradual.
- The new max values are only slightly above the measured hover thrust.
- Manual transmitter takeover remains active.

Correction after flight test:

- The drone started shooting upward instead of holding `1.5 m`.
- Reason: in ArduPilot `GUIDED_NOGPS`, the MAVLink attitude target `thrust` value should be treated as a `0.5`-centered climb/descend command for our setup, not as the same value as `MOT_THST_HOVER`.
- Therefore `MOT_THST_HOVER = 0.67` should not be copied directly into `BASE_THRUST`.

Safer updated values:

- `BASE_THRUST`: back to `0.50`
- `MIN_THRUST`: `0.42`
- `MAX_THRUST`: `0.62`
- `MAX_TAKEOFF_THRUST`: `0.64`
- `TAKEOFF_CLIMB_MAX_THRUST`: `0.56`
- `ALT_KP`: reduced to `0.16`
- `ALT_KD`: increased to `0.22`

Additional change:

- After liftoff, the altitude controller starts from the current ramp thrust capped to the gentle climb limit, avoiding a sudden thrust jump or drop during target capture.

## Step 37 - Increase Auto Square Path to 1 Meter

Goal: Make the `auto` command test a larger mission-style square path.

Change made:

- Updated `auto` sequence from:
  - `f0.3 -> n -> r0.3 -> n -> b0.3 -> n -> l0.3`
- To:
  - `f1 -> n -> r1 -> n -> b1 -> n -> l1`

Notes:

- The neutral pauses remain `0.8 s`.
- The same FlowHold/local-position safety gates remain active.
- Individual short movement commands like `f0.3`, `r0.3`, `f1`, and `r1` still work separately.

## Step 38 - Smooth Autonomous Takeoff Ramp

Goal: Make autonomous takeoff gentle again after the Jetson/D455 payload changes.

Issue observed:

- During takeoff, thrust was increasing too quickly.
- The drone was not smoothly approaching the target height.

Changes made:

- Added explicit takeoff ramp constants:
  - `TAKEOFF_RAMP_START_THRUST = 0.32`
  - `TAKEOFF_RAMP_STEP = 0.002`
  - `TAKEOFF_RAMP_DT_S = 0.10`
- Reduced takeoff thrust ceiling:
  - `MAX_TAKEOFF_THRUST`: `0.64` -> `0.60`
- Reduced climb/capture thrust ceiling:
  - `TAKEOFF_CLIMB_MAX_THRUST`: `0.56` -> `0.54`
- Increased liftoff timeout:
  - `8 s` -> `16 s`
- Softened altitude controller:
  - `ALT_KP`: `0.16` -> `0.12`
  - `ALT_KD`: `0.22` -> `0.24`

Expected behavior:

- Takeoff thrust should rise much more slowly.
- Liftoff may take longer, but should be less jumpy.
- After liftoff, the climb toward `1.5 m` should be smoother.

## Step 39 - Tighten FlowHold Entry Throttle Safety

Goal: Prevent bad FlowHold hold behavior caused by entering FlowHold with throttle too far from center.

Issue observed:

- FlowHold was not holding reliably after switching from autonomous takeoff.
- In FlowHold, ArduPilot uses the transmitter throttle stick for altitude behavior.
- The script previously allowed FlowHold entry with throttle from `1450-1600`, which was too wide.
- Entering near the high side can cause climb; entering near the low side can cause descent.

Changes made:

- Tightened FlowHold throttle window:
  - from `1450-1600`
  - to `1475-1525`
- Before switching to FlowHold, the script now clears any FlowHold roll/pitch/throttle overrides.
- Warning text now asks for exact center/hover throttle before typing `flowhold`.

Expected behavior:

- FlowHold mode will only be entered when transmitter throttle is close to center.
- This reduces unexpected climb/descent immediately after FlowHold switch.
- Manual takeover by raising throttle remains available.

## Step 40 - Add 0.5 m Auto Square Option

Goal: Make auto path testing safer and more flexible by supporting both `0.5 m` and `1 m` square paths.

Changes made:

- Added `auto0.5` and `auto 0.5`.
- Added `auto1` and `auto 1`.
- Kept plain `auto` as a shortcut for `auto1`.
- Updated help text to use `0.5 m` and `1 m` examples instead of `0.3 m`.

Current auto behavior:

- `auto0.5`:
  - `f0.5 -> n -> r0.5 -> n -> b0.5 -> n -> l0.5`
- `auto1` or `auto`:
  - `f1 -> n -> r1 -> n -> b1 -> n -> l1`

Notes:

- Individual distance commands like `f0.5`, `f 0.5`, `r1`, and `r 1` work separately.
- Auto still requires FlowHold and still runs the local-position stability check before starting.

## Step 41 - Fix Command Loop Crash After Takeoff

Goal: Keep terminal commands and RC assist alive after takeoff when no command is typed.

Issue observed:

- Drone completed takeoff and hovered.
- Immediately after hover, the script crashed with:
  - `AttributeError: 'NoneType' object has no attribute 'strip'`
- Cause:
  - `read_command()` returns `None` when no terminal command is available.
  - The new `auto` command parser tried to call `.strip()` on `None`.

Changes made:

- `parse_auto_command()` now safely returns `None` if no command is available.
- Added a catch-all unexpected-error safety path:
  - if the script hits an unexpected exception while armed, it runs backup landing before re-raising the error.
- Reset target hover height:
  - `TARGET_HEIGHT_M = 1.5`

Expected behavior:

- After takeoff, the script should keep running even when no terminal command is typed.
- Terminal commands should remain available.
- RC right-stick assist should keep working while in autonomous hover.

## Step 42 - Smooth Takeoff Height Capture and Enable RC Assist During Ramp

Goal: Make takeoff climb smoothly to the target height without sudden upward/downward jumps, and allow right-stick correction during the complete takeoff phase.

Issue observed:

- Takeoff still felt aggressive.
- After liftoff, the controller immediately tried to reach the final target height.
- Right-stick assist was active during altitude capture but not during the initial takeoff ramp.

Changes made:

- Added a ramped altitude target:
  - target height starts at the detected liftoff height
  - then rises gradually toward `TARGET_HEIGHT_M`
  - ramp rate: `TAKEOFF_TARGET_RAMP_MPS = 0.25`
- Altitude controller now uses the current ramped target instead of always using the final target.
- Status output now prints:
  - current ramp target as `Tgt`
  - altitude error relative to that target
- Initial takeoff ramp now applies RC right-stick assist before sending attitude commands.
- Softened thrust behavior:
  - `MIN_THRUST`: `0.42` -> `0.46`
  - `TAKEOFF_CLIMB_MAX_THRUST`: `0.54` -> `0.53`
  - `MAX_THRUST_STEP`: `0.006` -> `0.004`

Expected behavior:

- Liftoff should remain gradual.
- After liftoff, the drone should climb like it is following a slow moving height target instead of jumping toward the final height.
- Right-stick correction should work during both takeoff ramp and height capture.

## Step 43 - Slow FlowHold Auto Movement and Add Auto2

Goal: Make FlowHold distance and auto-path movements gentler, and add a `2 m` square auto test.

Changes made:

- Reduced FlowHold nudge strength:
  - roll/pitch override changed from `1550/1450`
  - to `1535/1465`
- Added `2.0 m` as an allowed auto square distance.
- Added commands:
  - `auto2`
  - `auto 2`

Current auto options:

- `auto0.5`:
  - `f0.5 -> n -> r0.5 -> n -> b0.5 -> n -> l0.5`
- `auto1` or `auto`:
  - `f1 -> n -> r1 -> n -> b1 -> n -> l1`
- `auto2`:
  - `f2 -> n -> r2 -> n -> b2 -> n -> l2`

Expected behavior:

- Forward/right/back/left moves should be slower and less aggressive.
- `auto2` uses the same safety checks and neutral pauses as the smaller auto paths.

## Step 44 - Improve Auto Leg Transitions and Pilot Stick Assist

Goal: Make auto mode recover better between legs and allow pilot right-stick correction during auto movement.

Issue observed:

- After the forward leg completed, the right leg did not behave correctly.
- During FlowHold auto movement, the script was sending RC roll/pitch overrides, which could override the pilot's right-stick input on the same axis.

Changes made:

- FlowHold auto/nudge commands now blend pilot stick input:
  - if the pilot moves the right-stick axis beyond deadband, the script sends the pilot's PWM value for that axis
  - otherwise, the script sends the auto nudge PWM
- Auto neutral waits now keep checking manual takeover instead of using a blind sleep.
- Before each auto leg, the script checks that local position is still fresh.
- Increased neutral pause between auto legs:
  - `AUTO_NEUTRAL_HOLD_S`: `0.8 s` -> `1.2 s`

Expected behavior:

- Auto should give FlowHold more time to brake and settle between forward/right/back/left legs.
- Pilot right-stick correction should work during auto legs without needing full throttle takeover.
- If local position becomes stale between legs, auto aborts instead of continuing blindly.

## Step 45 - Add Read-Only Manual Mission Monitor

Goal: Support safe manual testing while still showing live mission telemetry and pilot RC intent.

Context:

- The autonomous square path was not reliable enough for competition-risk testing.
- A safer fallback is to fly the survey path manually in FlowHold while monitoring mode, height, throttle, and stick direction.

File added:

- `mission_plan.py`

Behavior:

- Connects to Pixhawk using the same UDP path.
- Reads mode, armed state, rangefinder height, battery, and RC channels.
- Infers pilot stick command:
  - `RIGHT`
  - `LEFT`
  - `FORWARD`
  - `BACK`
  - `CENTER/HOLD`
  - throttle low/high labels
- Prints the current planned mission phase.
- Lets the operator manually step phase labels with:
  - `n` next phase
  - `p` previous phase
  - `b` recapture RC baseline
  - `q` quit monitor

Safety note:

- This monitor is read-only.
- It does not arm, change mode, override RC, send movement commands, or land the drone.

## Step 46 - Slow and Expand Manual Mission Monitor Output

Goal: Make monitor output easier to read during flight and show more useful telemetry.

Changes made:

- Slowed default monitor update rate:
  - `0.25 s` -> `1.0 s`
- Added `--print-period` option for custom update speed.
- Expanded each monitor update to show:
  - mission phase
  - flight mode
  - armed state
  - system status
  - rangefinder height
  - battery voltage
  - battery current if available
  - battery percentage if available
  - attitude roll/pitch/yaw
  - RC channel values for roll, pitch, throttle, yaw
  - throttle percentage
  - inferred pilot command
- Added event messages for:
  - mode changes
  - armed/disarmed changes
  - phase changes
  - pilot command changes

Expected behavior:

- The terminal output should be readable during flight.
- Mode switches such as FlowHold to LAND should be visibly printed as events.

Correction:

- Suppressed noisy DroneKit heartbeat traceback logs from the monitor.
- Battery voltage now shows `N/A` if the reported value is implausibly low, avoiding misleading values such as `0.79 V`.
- Current and battery percentage are only printed when available.

## Step 47 - Convert Manual Monitor Into Mission-Console Timeline

Goal: Make the read-only manual mission monitor show a clear flight sequence similar to a mission console while preserving that it does not control the drone.

Changes made:

- Added automatic stage detection:
  - waiting for arm
  - takeoff monitor
  - FlowHold detected
  - 10-second FlowHold hold before path phase
  - path active
  - LAND/descent detected
  - complete after disarm
- During takeoff, it prints:
  - mode
  - armed state
  - LiDAR/height
  - throttle PWM and percent
  - observed pilot command
- During FlowHold hold, it waits `10 s` before printing path start.
- During path phase, it prints slow LiDAR/height and observed pilot command.
- If the operator types `auto`, it starts the path label immediately.
- When LAND mode is detected, it prints:
  - path done
  - land mode detected
  - descent started
- During landing, it prints:
  - LiDAR/height
  - throttle
  - mode
  - observed pilot command
- When vehicle is disarmed after landing, it prints completion and stops.

Safety note:

- `mission_plan.py` remains read-only.
- It does not arm, change mode, override RC, send movement commands, or land.
- `mission_main.py` is unchanged.

## Step 48 - Add Jetson USB MAVLink Output for Vision Landing

Goal: Let the Jetson send vision landing target data directly to CubePilot over USB while keeping UDP output available for Mac terminal monitoring.

File changed:

- `vision_landing.py`

Changes made:

- Added optional USB MAVLink output using `pymavlink`.
- Added CLI options:
  - `--mavlink-device`
  - `--mavlink-baud`
- When a blue target is locked and depth is valid, the script sends MAVLink `LANDING_TARGET` messages over the selected USB serial device.
- Existing UDP JSON output remains unchanged:
  - use `--udp-host <mac-ip>` and `--udp-port 14650` to keep seeing vision feed on the Mac side.

Safety note:

- Detection logic and blue-pad math are unchanged.
- UDP output is still optional and independent.
- USB MAVLink output only sends target information; flight behavior depends on CubePilot/ArduPilot precision-landing configuration.

## Step 49 - Add Vision-Based Manual Landing Monitor Stage

Goal: Let Terminal 2 react to Terminal 3 vision detections during a manually flown fallback mission.

File changed:

- `mission_plan.py`

Changes made:

- Added UDP listener for `vision_landing.py` target packets.
- Added CLI options:
  - `--vision-host`
  - `--vision-port`
- During path monitoring, if a locked blue-pad target arrives, Terminal 2 prints:
  - `BASESTATION_DETECTED`
  - `XY_ALIGNMENT_MONITOR_STARTED`
- Added a vision alignment stage that prints:
  - vision lock state
  - correction command
  - drone-right error
  - drone-forward error
  - depth
  - LiDAR/height
  - throttle
  - observed pilot command
- If height reaches `0.5 m` or less during alignment, it prints:
  - `FINAL_LAND_HEIGHT_REACHED`
  - prompt to switch LAND manually when ready
- During LAND mode, monitor continues printing height/throttle.
- Mission monitor only ends after:
  - LAND/descent stage is active
  - vehicle is disarmed
  - throttle has reached low/zero

Safety note:

- This remains read-only.
- It does not switch modes, command movement, throttle down, or land the drone.
- It monitors the manually flown landing and vision data.

## Step 50 - Add Start Gate to Mission Monitor

Goal: Let the mission monitor connect and wait until the operator explicitly starts the console timeline.

File changed:

- `mission_plan.py`

Changes made:

- Added `start` command.
- Before `start`, the monitor prints a ready state and does not run the mission stage machine.
- After `start`, the monitor begins the existing sequence:
  - waiting for arm
  - takeoff monitor
  - FlowHold detection
  - path phase
  - vision alignment
  - landing monitor
  - completion after disarm and low throttle
- `auto` remains separate and only starts the path label after `start`.

Safety note:

- The monitor remains read-only.
- `mission_main.py` was not changed.

Correction:

- Updated startup text to clearly print:
  - `Enter command to start the mission: start`
- The mission timeline still begins only after typing `start`.
- `auto` remains separate and only starts the path label after `start`.

## Step 51 - Add Normal USB Webcam Feed Viewer

Goal: View a standard webcam connected to the Jetson instead of using the RealSense camera.

File added:

- `webcam_feed.py`

Behavior:

- Opens a normal V4L2/OpenCV webcam device such as `/dev/video0`.
- Displays the live feed in an OpenCV window.
- Prints frame size and measured FPS slowly in the terminal.
- Keyboard controls:
  - `q` quit
  - `s` save snapshot

Example command on Jetson:

- `cd ~/landing_test && python3 webcam_feed.py --camera /dev/video0`

Notes:

- This is independent of `vision_landing.py`.
- This does not use RealSense / `pyrealsense2`.
- `mission_main.py` is unchanged.

## Step 52 - Add Gazebo SITL Survey Mission

Goal: Demonstrate the autonomous survey and landing control sequence in
ArduCopter 4.6.3 SITL with Gazebo Harmonic while the physical aircraft is being
repaired.

File added:

- `sitl_survey_mission.py`

Simulation route:

1. Connect to SITL on loopback UDP port `14550`.
2. Verify the `SIM_SPEEDUP` SITL-only parameter before allowing arming.
3. Verify Gazebo Iris is configured as Quad-X using `FRAME_CLASS=1` and
   `FRAME_TYPE=1`.
4. Set `ARMING_CHECK=0` for the simulation run and confirm the parameter.
5. Wait for local-position, altitude, attitude, and heartbeat telemetry.
6. Start the complete mission after the operator enters `start`.
7. Arm in `GUIDED` and take off to `2.5 m`.
8. Lock the initial yaw and keep it fixed for every movement.
9. Fly 8 m forward and return on lane 1.
10. Shift 3 m left.
11. Fly 8 m forward and return on lane 2.
12. Shift another 3 m left.
13. Fly 8 m forward and return on lane 3.
14. Fly 6 m right to return to the base.
15. Run a clearly labelled simulated vision-alignment stage using the known
    base coordinate. Camera perception is not claimed by this simulation.
16. Hold base XY while descending at `0.25 m/s`.
17. Switch to `LAND` at approximately `0.5 m`.
18. Wait for touchdown and automatic disarm.

Control method:

- Uses `SET_POSITION_TARGET_LOCAL_NED` in `GUIDED`.
- Route coordinates are transformed from forward/right body coordinates into
  NED using the aircraft's initial yaw.
- Each leg uses local-position feedback and does not complete until position,
  altitude, and speed tolerances are satisfied.
- Uses `MAV_CMD_DO_CHANGE_SPEED` for the requested segment speed.
- Default speeds are `0.50 m/s` along the 8 m lanes, `0.75 m/s` for the
  3 m lane shifts, and `0.60 m/s` for the 6 m return to base.
- Resends position and fixed-yaw targets throughout every move and pause.

Telemetry shown:

- mission stage
- flight mode and armed state
- relative altitude and commanded descent altitude
- local N/E/D position
- horizontal speed and target error
- yaw
- throttle percentage
- battery voltage

Safety:

- This controller is separate from `mission_main.py`.
- It accepts only loopback UDP connections.
- It refuses to arm unless the SITL-only `SIM_SPEEDUP` parameter is returned.
- Parameter reads and writes explicitly target autopilot component `1`, even
  when a forwarded heartbeat reports component `0`.
- It refuses to arm an undefined or non-Quad-X Gazebo Iris frame and prints the
  correction.
- If the Iris frame is undefined, it writes `FRAME_CLASS=1` and
  `FRAME_TYPE=1`, then stops and requests the required one-time reboot.
- After this correction, SITL must be restarted without `-w` because `-w`
  clears saved parameters.
- It disables all pre-arm checks only after SITL has been verified, using
  `ARMING_CHECK=0` or the newer `ARMING_SKIPCHK=-1`.
- It writes `ARMING_CHECK=0` directly and waits for the returned parameter
  confirmation instead of requiring an initial parameter read.
- Newer ArduCopter `V4.8.0-dev` builds use `ARMING_SKIPCHK` instead. The
  controller now falls back automatically to `ARMING_SKIPCHK=-1` when
  `ARMING_CHECK` is unavailable.
- It does not force-arm.
- On an error or Ctrl-C it requests `LAND`; it never force-disarms.
- FlowHold is not used for the simulated waypoint route because local-NED
  position commands are handled by ArduPilot in `GUIDED`.

Commands:

- Print the mission route without connecting:
  - `python3 sitl_survey_mission.py --dry-run`
- Run against SITL output on UDP port `14550`:
  - `python3 sitl_survey_mission.py`
- After connection and preflight verification:
  - `mission> start`

Correction:

- On the tested ArduCopter/Gazebo setup, `-f gazebo-iris -w` still started with
  `FRAME_CLASS=0`.
- The controller now corrects the frame to Quad-X automatically.
- Enter `reboot` in MAVProxy after the first correction, then run the controller
  again.
- A SITL `reboot` can terminate the ArduCopter process while leaving MAVProxy
  open. If MAVProxy prints `EOF on TCP socket` or `Connection refused`, restart
  `sim_vehicle.py` without `-w` before running the mission controller.
- `ARMING_CHECK` is now written directly to `0`; the controller no longer
  aborts merely because the initial read of that parameter was unavailable.
- The tested SITL binary reported `ArduCopter V4.8.0-dev`, which differs from
  the physical vehicle's stated `4.6.3` firmware. Its parameter editor exposed
  `ARMING_SKIPCHK`; `-1` skips all checks.
- The stock Iris SITL currently uses simulated GPS as the EKF position source.
  The controller consumes `LOCAL_POSITION_NED`; it does not itself consume GPS
  coordinates. A true GPS-denied simulation requires a simulated optical-flow
  or ExternalNav/VIO source before GPS can be disabled.

## Step 53 - Start VIO-First Physical Mission Controller

Goal: Replace the manual command-by-command physical-flight workflow with a
single-start state machine built around OAK-D VIO and direct Cube USB.

Files added:

- `mission_v2.py`
- `MISSION_V2_INPUTS.md`

Architecture:

- Cube Orange+ remains responsible for the fast attitude, motor, and altitude
  control loops.
- OAK-D VIO will be the only horizontal navigation source selected for this
  controller.
- Agam optical flow will not be configured as a second EKF source.
- The Raspberry Pi mission controller will use the Cube's fused
  `LOCAL_POSITION_NED` feedback for path tracking.
- Initial yaw will be captured and held. Path legs will command only forward,
  back, right, and left movement.
- The downward webcam will capture continuously while the drone moves; feature
  matching remains separate from flight-path control.
- The final precision-landing stage is deferred. The initial complete mission
  will enter `LAND` at its final path position.

Current implementation:

- discovers one unambiguous Cube USB serial device, preferring
  `/dev/serial/by-id/`
- rejects UDP connections in this physical-flight controller
- takes a local process lock for the selected serial device
- uses pure pymavlink rather than DroneKit
- requests heartbeat, battery, RC, local-position, rangefinder, EKF, attitude,
  and landed-state telemetry
- exposes `start`, `preflight`, `status`, `takeover`, `land`, `help`, and
  disarmed-only `quit`
- implements normal ArduPilot arming without force-arm
- never changes or disables ArduPilot arming checks
- debounces low battery for three seconds, then commands `LAND` at the current
  location
- includes a latched manual-takeover state that cannot automatically resume
  autonomy in the same process
- monitors right-stick assist requests so the future trajectory controller can
  pause the active leg and hand over bounded lateral motion

Safety gate:

- `start` currently runs real telemetry/preflight checks but does not arm.
- VIO interface, survey path, and trajectory-controller gates are intentionally
  false until their measured inputs are supplied and reviewed.
- Missing battery and throttle-takeover thresholds also block flight.
- Two independent Python processes must not open the Cube USB device. The VIO
  estimate must reach the mission owner over local IPC, or `mavlink-router`
  must own and route the physical serial connection.

Next required inputs are listed in `MISSION_V2_INPUTS.md`, including the VIO
message/frame/rate/covariance contract, RC PWM measurements, battery limit,
rangefinder bounds, survey camera feed ownership, and full E-path dimensions.

Update:

- The Cube Orange+ exposes `if00` as MAVLink and `if02` as SLCAN.
- `if02` will not be used as a second MAVLink connection.
- `mavlink-routerd` will exclusively own the stable `if00` USB path.
- VIO will use `127.0.0.1:14551` and `mission_v2.py` will use
  `127.0.0.1:14552`.
- These loopback endpoints remain inside the Raspberry Pi and require no
  wireless link.
- `mission_v2.py` now permits only direct `/dev/...` serial devices or
  loopback-only MAVLink endpoints.
- Full-manual throttle takeover now requires the threshold to remain crossed
  for `0.35 s`, reducing the chance of a noisy RC sample latching takeover.
- Confirmed RC centers are roll `1500`, pitch `1502`, and throttle `1500`.
- The proposed takeover point is `1700`; CH3 high must be measured before use.
- The battery is 3S2P LiPo with 10000 mAh total nominal capacity.
- The initial conservative low/critical voltage proposals are `10.8 V` and
  `10.5 V`, both configured to LAND at the current location.
- The supplied E-path directions contain one geometric conflict: two 3 m lane
  shifts must be in the same direction, and the final 6 m base return must be
  in the opposite direction.
- Debian Trixie did not provide a `mavlink-router` APT package. The setup
  instructions now build it from the official repository using Meson and
  Ninja.
- Debian Trixie also requires `systemd-dev`; `libsystemd-dev` provides
  `libsystemd.pc`, but mavlink-router's Meson build specifically requests the
  separate `systemd.pc` file supplied by `systemd-dev`.
- The Raspberry Pi source build then completed successfully. Meson configured
  all six targets, Ninja linked `src/mavlink-routerd`, and installation placed
  the binary at `/usr/bin/mavlink-routerd`.
- Installed router version: `v4-16-g2362c62`.
- Missing GTest and `run-clang-tidy` were optional development-test tools and
  did not affect the router build.

## Step 54 - Pymavlink And VIO Fusion Verification

Goal:

- Verify the Raspberry Pi can command the Cube through `mavlink-routerd`.
- Verify the Cube receives OAK-D VIO odometry and publishes fused local NED.
- Do this before enabling any physical autonomous takeoff or motion.

Changes:

- Added `mavlink_motor_test.py` as a props-off pymavlink command test.
- The motor test uses source system `246` and source component `25`, avoiding
  source component IDs `1` and `197`.
- Confirmed the pymavlink command path works: all four motors spun one by one
  during props-off motor testing.
- Added `vio_fusion_monitor.py` as a listen-only VIO/EKF debug tool.
- The monitor prints VIO input messages, Cube `LOCAL_POSITION_NED`,
  `EKF_STATUS_REPORT`, rangefinder values, message ages, and EKF flags.
- `mission_v2.py` and the monitor now default to the command-side router
  endpoint `udpin:127.0.0.1:14541`.
- The monitor requests telemetry rates from the Cube autopilot component `1`
  instead of the heartbeat source component.

Verified observations:

- VIO `ODOMETRY` is visible on MAVLink with frame `20/12`.
- Cube publishes fused `LOCAL_POSITION_NED`.
- EKF flags include attitude, horizontal velocity, vertical velocity,
  relative horizontal position, absolute horizontal position, and absolute
  vertical position.
- Forward/back motion maps correctly to Cube NED `N`.
- Right/left motion is reversed on the lateral axis for our mission mapping:
  right corresponds to negative `E`, and left corresponds to positive `E`.
- After correcting the monitor telemetry request, `LOCAL_POSITION_NED` freshness
  is generally in the `0.01 s` to `0.22 s` range, with brief larger samples.

Current decision:

- The VIO-to-Cube fusion path is good enough to proceed to a small
  local-position-based motion-control test.
- Physical autonomous flight remains blocked until takeoff, abort handling,
  battery thresholds, RC takeover thresholds, and the final path controller are
  implemented and checked.

## Step 55 - Mission V2 Local NED Hold Check

Goal:

- Move the next verification step into `mission_v2.py` itself.
- Confirm the Cube's fused `LOCAL_POSITION_NED` is fresh and stable before
  using it as the feedback source for any autonomous movement.

Changes:

- Added the `nedcheck [seconds]` command to `mission_v2.py`.
- `nedcheck` never arms, never changes mode, and never sends motion commands.
- It samples fused local NED, EKF health, message age, message gaps,
  horizontal drift, horizontal speed, and vertical change while the drone is
  held still.
- Added CLI thresholds:
  - `--ned-check-duration` default `10.0 s`
  - `--ned-max-gap` default `0.50 s`
  - `--ned-max-hold-drift` default `0.20 m`
  - `--ned-max-hold-speed` default `0.15 m/s`
- Updated docs to reflect the current loopback mapping:
  - VIO/router side around `14540`
  - mission command side `14541`
  - monitor/debug side `14552`

Current use:

```text
mission_v2> nedcheck
```

Expected result before motion-control work:

- local-NED rate remains healthy
- maximum message age/gap stays within the threshold
- EKF horizontal health remains true
- horizontal drift and speed stay low while the drone is physically still

## Step 56 - Disable FlowHold Local-Position Distance Closing Temporarily

Observation:

- During the FlowHold `auto` square test, the forward and right legs started,
  but the back and left legs did not behave correctly. After the right leg the
  drone moved diagonally instead of following the expected square.

Cause:

- `mission_main.py` was using Pixhawk `LOCAL_POSITION_NED` feedback first for
  FlowHold distance commands.
- With the current Cube + ESP32 DroneBridge setup, there is no trusted camera
  odometry source feeding a validated local-position frame for this script.
- The script was therefore deciding leg progress from whatever
  `LOCAL_POSITION_NED` the Cube exposed, which can be stale, rotated, or not
  aligned with the desired simple forward/back/right/left behavior.

Change:

- Added `FLOWHOLD_USE_LOCAL_POSITION_MOVES = False`.
- FlowHold `f/b/l/r` and `auto` now fall back to smooth timed RC nudges.
- The `auto` sequence still runs `f -> n -> r -> n -> b -> n -> l`, but it no
  longer uses local position to decide when a leg is complete.

Next:

- Keep this timed-nudge behavior while testing only Cube + ESP32.
- Re-enable local-position distance closing later only after camera odometry is
  reliably fused and direction/sign checks pass.
