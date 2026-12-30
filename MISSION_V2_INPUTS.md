# Mission V2 Integration Inputs

`mission_v2.py` is the new physical-aircraft controller. It currently provides
direct Cube USB or loopback-router connection, telemetry collection, preflight
reporting, normal arming implementation, low-battery LAND behavior, and a
latched manual-takeover scaffold. Flight is deliberately locked until the
remaining inputs are confirmed.

## 1. MAVLink Ownership

Only one process should open the Cube MAVLink serial device.

Confirmed Cube interfaces:

- `...CubeOrange+_240029000851333130373938-if00` -> MAVLink (`ttyACM0`)
- `...CubeOrange+_240029000851333130373938-if02` -> SLCAN (`ttyACM2`)

The selected design is:

- `mavlink-routerd` alone opens the stable `if00` path.
- VIO uses the router-side loopback endpoint around `127.0.0.1:14540`.
- `mission_v2.py` uses `udpin:127.0.0.1:14541`.
- Monitor/debug tools use `udpin:127.0.0.1:14552`.
- These loopback packets stay inside the Raspberry Pi and do not use Wi-Fi.
- The `if02` SLCAN interface is not used for mission MAVLink.

Do not let two Python processes open `ttyACM0` independently.

## 2. OAK-D VIO Contract

Provide one real output sample and the sending code/function:

- local transport from VIO to mission controller: ZeroMQ, ROS 2, UDP, or other
- MAVLink message intended for Cube, preferably `ODOMETRY`
- publish rate in Hz
- timestamp source and measured latency
- coordinate frame and child frame
- axis signs for forward, right, and down/up
- position `x, y, z`
- velocity `vx, vy, vz`
- orientation quaternion
- pose and velocity covariance
- estimator quality or tracking state
- reset counter behavior after relocalization
- OAK-D position and rotation relative to the drone body center

The mission must reject stale, low-quality, discontinuous, or reset VIO data
before using it for movement.

## 3. Cube EKF Configuration

Back up the full parameter file before changing anything. The initial
ExternalNav source set for this project is:

| Parameter | Initial value | Reason |
| --- | ---: | --- |
| `AHRS_EKF_TYPE` | `3` | Use EKF3 |
| `EK3_ENABLE` | `1` | Enable EKF3 |
| `EK3_SRC1_POSXY` | `6` | ExternalNav horizontal position |
| `EK3_SRC1_VELXY` | `6` | ExternalNav horizontal velocity |
| `EK3_SRC1_POSZ` | `1` | Barometer remains primary height source |
| `EK3_SRC1_VELZ` | `0` | No external vertical velocity initially |
| `EK3_SRC1_YAW` | `1` | Compass initially; VIO yaw requires separate validation |
| `EK3_SRC_OPTIONS` | `0` | Do not fuse an additional velocity source |
| `FS_EKF_ACTION` | `2` | Switch to AltHold for pilot recovery on EKF failure |
| `FS_EKF_THRESH` | `0.8` | Standard EKF failsafe threshold |
| `ARMING_CHECK` | `1` | Keep all physical-aircraft checks enabled |
| `LAND_REPOSITION` | `1` | Keep pilot roll/pitch correction available in LAND |
| `WP_YAW_BEHAVIOR` | `0` | Do not automatically turn toward path legs |
| `WPNAV_SPEED` | `53` | About 0.53 m/s: 8 m in 15 s |
| `WPNAV_ACCEL` | `50` | Conservative initial horizontal acceleration |
| `WPNAV_SPEED_UP` | `50` | Conservative 0.50 m/s ascent |

Do not set `EK3_SRC1_POSZ=2`. The downward rangefinder can modify the target
height while barometer/IMU remain the EKF height estimate.

These values remain blocked until the VIO sender code is inspected:

- `VISO_TYPE`: expected `3` if the bridge sends `ODOMETRY`, but verify code
- `VISO_POS_X`, `VISO_POS_Y`, `VISO_POS_Z`: measure OAK-D relative to CG
- `VISO_DELAY_MS`: measure end-to-end VIO latency
- `VISO_QUAL_MIN`: choose from the bridge's real quality output
- `EK3_SRC1_YAW=6`: only after VIO yaw sign, continuity, and resets pass

After changing EKF source parameters, reboot the Cube and verify:

- `LOCAL_POSITION_NED` is fresh and changes correctly during measured motion
- local position does not jump when VIO starts, stops, or relocalizes
- EKF innovations and ExternalNav rejection/failsafe behavior are acceptable
- an EKF origin is set before attempting position-control modes

Optical flow will not be configured as a second EKF source in this version.

## 4. RC Safety Measurements

Record `RC_CHANNELS` values for:

- CH1 roll center is confirmed as `1500`; full left/right remain required
- CH2 pitch center is confirmed as `1502`; full forward/back remain required
- CH3 center is confirmed as `1500`; low/high remain required
- CH4 yaw center
- flight-mode switch channel and PWM positions, if available

Choose:

- right-stick deadband
- maximum pilot-assist horizontal speed
- initial proposed takeover threshold: `1700 PWM`, held for at least `0.35 s`
- manual takeover mode (`ALT_HOLD` is the initial proposal)

Right-stick assist will pause the active path leg. It must use bounded velocity
commands while ArduPilot continues altitude and yaw control. Releasing the
stick will first command a hold; mission resumption policy must then be chosen.

## 5. Battery and Rangefinder

Confirmed:

- battery is 3S2P LiPo
- two 5000 mAh parallel packs give a nominal total capacity of 10000 mAh

Conservative initial battery parameters, subject to power-module calibration
and a logged hover test:

| Parameter | Initial value |
| --- | ---: |
| `BATT_CAPACITY` | `10000` |
| `BATT_LOW_VOLT` | `10.8` |
| `BATT_CRT_VOLT` | `10.5` |
| `BATT_LOW_MAH` | `2000` |
| `BATT_CRT_MAH` | `1000` |
| `BATT_LOW_TIMER` | `10` |
| `BATT_FS_LOW_ACT` | `1` |
| `BATT_FS_CRT_ACT` | `1` |
| `BATT_ARM_VOLT` | `11.1` |
| `MOT_BAT_VOLT_MAX` | `12.6` |
| `MOT_BAT_VOLT_MIN` | `10.5` |

Still provide:

- average voltage and current during a 30-second stable hover
- ArduPilot battery failsafe settings
- downward rangefinder MAVLink orientation and usable min/max range

Low battery will command `LAND` at the current location, never return to base.

## 6. E-Path and Survey Camera

Confirmed:

- take off vertically to `2.5 m`
- use about `0.53 m/s` along the 8 m survey legs
- pause `1-2 s` between direction changes
- fly 8 m forward and 8 m back on each of three lanes
- shift by 3 m between adjacent lanes
- move 6 m laterally after lane 3 to return to the base axis
- enter `LAND` at the final position and wait for automatic disarm

Route sign still needs correction before implementation. The supplied sequence
uses `right 3 m`, then `left 3 m`, then `right 6 m`; this does not return to
the starting base axis. Confirm whether both 3 m shifts are left or both are
right. The final 6 m return must be in the opposite direction.

The initial yaw will be captured after takeoff and held for the whole mission.
No mission leg will command yaw.

For the downward Lenovo webcam, provide:

- image resolution and capture rate
- camera device or shared-feed endpoint
- who owns the camera device
- file naming and storage directory
- whether every frame or a fixed-rate subset is saved

Image capture runs continuously during movement. Feature matching remains a
separate process and does not create path waypoints.

## 7. Temporary Landing Behavior

Until precision landing is implemented:

1. Complete the configured E-path.
2. Hold for the configured pause.
3. Command `LAND` at the final position.
4. Wait for ArduPilot to disarm.

Blue-base precision landing will be added only after takeoff, VIO navigation,
survey capture, and ordinary landing pass staged tests.
