# ISRO Drone Automation

Standalone autonomous drone control scripts for the ISRO IRoC-U ASCEND testing flow.

## Files

- `mission_main.py` - main autonomous takeoff, hover, movement, landing, RC-assist controller
- `mission_v2.py` - new USB/loopback-router VIO-first flight-controller foundation
- `MISSION_V2_INPUTS.md` - measurements and interface details required before enabling flight
- `sitl_survey_mission.py` - simulation-only Gazebo/SITL survey and landing controller
- `height_kf.py` - simple height Kalman filter used by `mission_main.py`
- `vision_landing.py` - RealSense D455 blue landing-pad detector for precision landing bring-up
- `requirements.txt` - Python dependencies

## Setup

Use Python 3.10 if possible. DroneKit is old, so newer Python versions may need compatibility patches already included in `mission_main.py`.

```bash
cd "/Users/sanskarbansal/Downloads/Drone Automation/ISRO Automation"
python3 -m venv venv
source venv/bin/activate
pip install -r requirements.txt
```

## Mission V2 Cube USB

`mission_v2.py` is the new controller for the Raspberry Pi 5, Cube Orange+,
OAK-D VIO, downward survey webcam, and rangefinder architecture. It does not
use the ESP32, custom thrust control, or FlowHold transition.

Connect the Cube to the Pi by USB and identify its stable path:

```bash
ls -l /dev/serial/by-id/
```

The Cube exposes two interfaces. `if00` is MAVLink and `if02` is SLCAN. Because
VIO and mission control both need MAVLink, use one local router process to own
`if00`:

```bash
sudo apt update
sudo apt install -y git meson ninja-build pkg-config gcc g++ systemd systemd-dev
cd ~
git clone --recursive https://github.com/mavlink-router/mavlink-router.git
cd ~/mavlink-router
meson setup --wipe build . --buildtype=release
ninja -C build
sudo ninja -C build install
mavlink-routerd --version
```

Debian Trixie does not currently provide a `mavlink-router` APT package, so it
is built from the official source repository. After installation, start it:

```bash
mavlink-routerd \
  -e 127.0.0.1:14541 \
  -e 127.0.0.1:14552 \
  /dev/serial/by-id/usb-CubePilot_CubeOrange+_240029000851333130373938-if00:115200
```

The current working mapping is:

- `14540` - VIO bridge/router side
- `14541` - `mission_v2.py` command side
- `14552` - monitor/debug side

Run mission control on port `14541`; this is also the default in the script:

```bash
source venv/bin/activate
python3 mission_v2.py \
  --takeover-throttle-pwm 1700 \
  --low-battery-voltage 10.8
```

Then enter:

```text
mission_v2> start
```

The current foundation connects to the Cube, requests telemetry, and prints
every preflight gate. It deliberately does not arm until the VIO transport,
EKF feedback, E-path, RC limits, battery limit, and trajectory controller are
completed. It never force-arms or disables ArduPilot checks.

Before enabling movement, keep the drone still and run:

```text
mission_v2> nedcheck
```

`nedcheck` does not arm or move the drone. It checks fused
`LOCAL_POSITION_NED` freshness, EKF health, hold drift, and hold velocity.

Only `mavlink-routerd` opens the Cube USB device. The two `127.0.0.1` UDP
endpoints are internal operating-system sockets and do not use Wi-Fi, an
ESP32, or any external network.

See `MISSION_V2_INPUTS.md` for the exact information needed for the next phase.

## UDP Bridge

Terminal 1:

```bash
cd "/Users/sanskarbansal/Downloads/Drone Automation/ISRO Automation"
source venv/bin/activate
venv/bin/mavproxy.py --master=udpin:0.0.0.0:14550 --out=udp:127.0.0.1:14552
```

Terminal 2:

```bash
cd "/Users/sanskarbansal/Downloads/Drone Automation/ISRO Automation"
source venv/bin/activate
python mission_main.py
```

## Phone VIO Square Test (`mission_main.py`)

`mission_main.py` can read the phone dashboard's Server-Sent Events stream and
use its `k: "vio"` position/velocity samples to measure each square leg. Keep
the MAVLink connection for Cube commands and telemetry; the phone feed is a
separate HTTP connection. The feed must publish advancing `t`, `x`, `y`, `z`,
`vx`, `vy`, and `vz` values in metres and metres/second.

Start the dashboard on the phone and make sure the flight computer can reach
its IP and port. For the current phone mounting, the verified axes are
`+x = right` and `-y = forward`. Use `PHONE_BODY`, which converts these to
forward/right coordinates and ignores phone `z` for horizontal movement:

```bash
python mission_main.py \
  --vio-url http://<phone-ip>:8000 \
  --vio-frame PHONE_BODY
```

This assumes the VIO world axes were initialized with the phone in its
installed orientation and stay aligned with drone forward/right. Keep heading
fixed during the square. Use `NED` or `ENU` instead if the dashboard reports
geographic world axes; those modes require a measured yaw offset. The program
rejects repeated timestamps and treats data older than 0.75 seconds as stale.
Use `pos` while disarmed to confirm the values change in the expected
directions before flight.

The intended command sequence is `takeoff`, `flowhold`, `auto1`, then `land`.
FlowHold handles altitude while the phone VIO feedback measures the 1 m
forward/right/back/left legs. If VIO is absent or becomes stale, the square is
blocked or aborted; it does not fall back to timed nudges. A live `pos` reading
does not validate that the VIO world axes stay aligned after phone/drone
rotation or verify flight behavior, so those still need to be checked before
an actual flight.

## Gazebo SITL Mission

`sitl_survey_mission.py` is separate from the physical-aircraft controller. It
runs the three-lane survey in `GUIDED` using local-NED feedback:

```text
8 m forward/back
3 m left
8 m forward/back
3 m left
8 m forward/back
6 m right to base
base alignment
controlled descent
LAND at 0.5 m
```

Ensure SITL or MAVProxy sends MAVLink to UDP port `14550`, then run:

```bash
source venv/bin/activate
python3 sitl_survey_mission.py
```

Start ArduCopter SITL with the Gazebo Iris defaults:

```bash
sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --map --console
```

If the controller detects `FRAME_CLASS=0`, it sets `FRAME_CLASS=1` and
`FRAME_TYPE=1` automatically. Enter `reboot` in MAVProxy once, then run the
controller again. Do not add `-w` after this correction because it clears the
saved frame parameters.

After the simulation connection and preflight checks complete:

```text
mission> start
```

Route-only check:

```bash
python3 sitl_survey_mission.py --dry-run
```

The script accepts only loopback UDP and verifies the SITL-only `SIM_SPEEDUP`
parameter before changing `ARMING_CHECK` to `0` for the simulation run. It
also verifies `FRAME_CLASS=1` and `FRAME_TYPE=1` for the Quad-X Gazebo Iris.
Parameter operations explicitly target autopilot component `1`. The script
writes `ARMING_CHECK=0` directly, confirms the returned value, and never
force-arms. On newer ArduCopter builds where `ARMING_CHECK` is unavailable, it
automatically uses `ARMING_SKIPCHK=-1`. The base alignment stage uses the known
simulated base coordinate and is labelled as simulated; it does not claim to
run the camera detector.

After entering `reboot` in MAVProxy, restart `sim_vehicle.py` if MAVProxy shows
`EOF on TCP socket` or `Connection refused`. MAVProxy may remain open after the
ArduCopter process has exited.

The stock Gazebo Iris configuration uses simulated GPS to give ArduPilot a
position estimate. `sitl_survey_mission.py` commands `LOCAL_POSITION_NED`, not
latitude/longitude, but this simulation is not GPS-denied until a simulated
optical-flow or ExternalNav/VIO source is configured in the EKF.

## Main Commands

- `takeoff` - arm, enter `GUIDED_NOGPS`, take off, hover
- `land` / `l` - land
- `stop` / `kill` / `k` - emergency stop
- `status` / `p` - print state
- `lidar` - test LiDAR readings without arming
- `help` / `?` - show commands
- `exit` / `quit` / `q` - exit when disarmed

## Hover Movement Commands

- `w` - forward tilt
- `a` - left tilt
- `s` - backward tilt
- `d` - right tilt
- `h` - hover/level

## Open-Loop Distance Commands

These are approximate because X-Y localization is not fused yet.

- `forward 1`
- `back 1`
- `left 1`
- `right 1`

Short forms:

- `f 1`
- `b 1`
- `a 1`
- `d 1`
- `r 1`

Tune `ESTIMATED_MOVE_SPEED_MPS` inside `mission_main.py` after measuring real movement.

## RC Safety Behavior

Right-stick movement provides RC roll/pitch assist while autonomous altitude thrust continues.

Full manual takeover happens only when transmitter throttle is raised above the current autonomous thrust threshold. Then the script switches to `STABILIZE` and stops sending autonomous commands.

## Vision Landing Detector

Use this on the Jetson with the Intel RealSense D455 connected.

```bash
cd "/Users/sanskarbansal/Downloads/Drone Automation/ISRO Automation"
source venv/bin/activate
python vision_landing.py
```

If the blue pad is not detected cleanly, tune HSV thresholds:

```bash
python vision_landing.py --lower-blue 90,80,50 --upper-blue 130,255,255
```

If the pad is detected but flickers between `target_found=True` and `False`, tune contour filters:

```bash
python vision_landing.py --min-aspect 0.45 --max-aspect 2.2 --min-solidity 0.70 --miss-tolerance 5
```

Headless mode:

```bash
python vision_landing.py --no-display
```

Command preview mode:

```bash
python vision_landing.py --no-display --command-preview
```

Send target data to the flight script over UDP:

```bash
python vision_landing.py --no-display --command-preview --udp-host <mac-or-flight-computer-ip> --udp-port 14650
```

For final-base testing from about 4-5 m height, restrict valid depth:

```bash
python vision_landing.py --no-display --command-preview --udp-host <mac-or-flight-computer-ip> --udp-port 14650 --min-depth-m 3.0 --max-depth-m 6.0 --print-period 0.1
```

This prints the intended correction without sending any drone command:

- `MOVE_RIGHT`
- `MOVE_LEFT`
- `MOVE_FORWARD`
- `MOVE_BACK`
- `CENTERED`
- `NO_TARGET_LOCK`

The script prints:

- `target_found`
- `locked`
- target center in pixels
- pixel error from image center
- approximate camera-relative right/forward error in meters
- drone-center-corrected right/forward error in meters
- depth and contour quality

This script does not command the drone yet. Use it first to validate blue pad detection, center stability, lighting, and sign directions.

When UDP output is enabled, `mission_main.py` can receive the target and use:

- `vision_status` / `vs` - print latest received target
- `vision_align` / `va` - perform FlowHold lateral centering only, with no descent
- `vision_land` / `vl` - keep centering while pilot/FlowHold throttle descends, then switch to `LAND` when locked/centered at about `0.5 m`

With the Jetson/D455 payload installed and hover throttle calibrated, FlowHold should be entered near mid-stick. The script captures the actual throttle value at the moment `flowhold` succeeds and uses that as the reference for full-manual takeover.

Current measured D455 RGB camera offset:

- `camera_forward_offset_m = 0.12`
- `camera_right_offset_m = -0.01`

Override if the mount changes:

```bash
python vision_landing.py --camera-forward-offset-m 0.12 --camera-right-offset-m -0.01
```
