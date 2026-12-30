import collections
import collections.abc

collections.MutableMapping = collections.abc.MutableMapping

from dronekit import VehicleMode, connect
from height_kf import HeightKalman
from pymavlink import mavutil
import argparse
import glob
import json
import logging
import math
import os
import re
import select
import socket
import sys
import threading
import time
import urllib.error
import urllib.request


logging.getLogger("dronekit").setLevel(logging.CRITICAL)


# ---------------------------------------------------------------------------
# Competition mission configuration
# ---------------------------------------------------------------------------
DEFAULT_CONNECTION_STRING = "udp:127.0.0.1:14552"
BAUD_RATE = 115200

TARGET_HEIGHT_M = 1.5
MAX_FLIGHT_TIME_S = 90
LOW_BATTERY_V = 10.1

BASE_THRUST = 0.50
MIN_THRUST = 0.46
MAX_THRUST = 0.62
MAX_TAKEOFF_THRUST = 0.60
TAKEOFF_CLIMB_MAX_THRUST = 0.53
TAKEOFF_RAMP_START_THRUST = 0.32
TAKEOFF_RAMP_STEP = 0.002
TAKEOFF_RAMP_DT_S = 0.10
TAKEOFF_TARGET_RAMP_MPS = 0.25
TAKEOFF_CAPTURE_BAND_M = 0.15
TAKEOFF_SETTLE_S = 2.0

ALT_KP = 0.12
ALT_KD = 0.24
ALT_DEADBAND_M = 0.04
MAX_THRUST_STEP = 0.004
THRUST_SMOOTH_ALPHA = 0.25

CONTROL_DT_S = 0.05
MAX_TILT_DEG = 10.0
MANUAL_TILT_DEG = 3.0
DISTANCE_MOVE_TILT_DEG = 2.0
ESTIMATED_MOVE_SPEED_MPS = 0.25
MAX_DISTANCE_COMMAND_M = 3.0
POST_MOVE_HOVER_S = 1.0
FLOWHOLD_NUDGE_PWM = 1535
FLOWHOLD_NUDGE_REVERSE_PWM = 1465
FLOWHOLD_NUDGE_UPDATE_S = 0.05
FLOWHOLD_NUDGE_RAMP_S = 0.25
FLOWHOLD_CENTER_PWM = 1500
FLOWHOLD_ESTIMATED_MOVE_SPEED_MPS = 0.18
FLOWHOLD_MAX_DISTANCE_COMMAND_M = 2.0
FLOWHOLD_USE_LOCAL_POSITION_MOVES = True
AUTO_DEFAULT_DISTANCE_M = 1.0
AUTO_ALLOWED_DISTANCES_M = (0.5, 1.0, 2.0)
AUTO_NEUTRAL_HOLD_S = 1.2
LOCAL_POSITION_STALE_S = 1.0
FLOW_STALE_S = 2.0
LOCAL_MOVE_TOLERANCE_M = 0.08
LOCAL_MOVE_MIN_TIMEOUT_S = 4.0
LOCAL_MOVE_TIMEOUT_FACTOR = 3.0
LOCAL_MOVE_STATUS_EVERY_S = 0.25
LOCAL_STABILITY_CHECK_S = 2.0
LOCAL_STABILITY_SAMPLE_S = 0.10
LOCAL_STABILITY_MAX_DRIFT_M = 0.18
LOCAL_STABILITY_MAX_SPEED_MPS = 0.18
RC_ASSIST_DEADBAND = 80
RC_ASSIST_MAX_TILT_DEG = 8.0
RC_FULL_MANUAL_THROTTLE_MARGIN = 50
RC_CHANNELS_FOR_TAKEOVER = ("1", "2", "3", "4")
RC_ROLL_CHANNEL = "1"
RC_PITCH_CHANNEL = "2"
RC_THROTTLE_CHANNEL = "3"
MANUAL_TAKEOVER_MODE = "STABILIZE"
FLOWHOLD_MODE_CANDIDATES = ("FLOWHOLD", "FlowHold", "Flow_Hold")
FLOWHOLD_MIN_THROTTLE = 1475
FLOWHOLD_MAX_THROTTLE = 1525

PRINT_STATUS_EVERY_S = 0.25
MIN_VALID_HEIGHT_M = 0.05
MAX_VALID_HEIGHT_M = 4.0
LIDAR_PREFLIGHT_SAMPLES = 20
LIFTOFF_HEIGHT_M = 0.15
LIFTOFF_TIMEOUT_S = 16.0
VISION_UDP_HOST = "0.0.0.0"
VISION_UDP_PORT = 14650
VISION_TARGET_STALE_S = 0.5
VISION_ALIGN_TIMEOUT_S = 20.0
VISION_LAND_TIMEOUT_S = 90.0
VISION_ALIGN_CENTERED_S = 2.0
VISION_ALIGN_UPDATE_S = 0.05
VISION_FINAL_LAND_HEIGHT_M = 0.5
VISION_FINAL_LAND_STABLE_S = 0.5
PHONE_VIO_STALE_S = 0.75
PHONE_VIO_RECONNECT_S = 1.0


class PhoneVioEventStream:
    """Read the phone dashboard's SSE /events stream and expose latest VIO."""

    def __init__(self, base_url, frame, yaw_offset_deg=0.0):
        self.url = base_url.rstrip("/") + "/events?live=1"
        self.frame = frame.upper()
        self.yaw_offset_rad = (
            math.radians(yaw_offset_deg) if self.frame in ("NED", "ENU") else 0.0
        )
        self._lock = threading.Lock()
        self._latest = None
        self._running = False
        self._thread = None
        self.last_error = None

    def start(self):
        self._running = True
        self._thread = threading.Thread(target=self._run, name="phone-vio-sse", daemon=True)
        self._thread.start()

    def stop(self):
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=1.5)

    def latest(self):
        with self._lock:
            record = self._latest.copy() if self._latest else None
        if record is None or time.monotonic() - record["received_monotonic"] > PHONE_VIO_STALE_S:
            return None
        return record

    def _accept(self, item):
        if item.get("k") != "vio" or item.get("wait"):
            return
        try:
            x, y, z, vx, vy, vz = (float(item[key]) for key in ("x", "y", "z", "vx", "vy", "vz"))
            sample_time = float(item["t"])
        except (KeyError, TypeError, ValueError):
            return
        values = (x, y, z, vx, vy, vz, sample_time)
        if not all(math.isfinite(value) for value in values):
            return

        with self._lock:
            if self._latest is not None and sample_time <= self._latest["source_time"]:
                return

        if self.frame == "PHONE_BODY":
            # User-verified phone mounting: +x is drone-right; -y is forward.
            north, east, down = -y, x, 0.0
            vn, ve, vd = -vy, vx, 0.0
        elif self.frame == "ENU":
            north, east, down = y, x, -z
            vn, ve, vd = vy, vx, -vz
        else:  # NED
            north, east, down = x, y, z
            vn, ve, vd = vx, vy, vz

        angle = self.yaw_offset_rad
        cos_a, sin_a = math.cos(angle), math.sin(angle)
        record = {
            "received_time": time.time(),
            "received_monotonic": time.monotonic(),
            "source_time": sample_time,
            "north_m": north * cos_a - east * sin_a,
            "east_m": north * sin_a + east * cos_a,
            "down_m": down,
            "vn_mps": vn * cos_a - ve * sin_a,
            "ve_mps": vn * sin_a + ve * cos_a,
            "vd_mps": vd,
        }
        with self._lock:
            self._latest = record
            self.last_error = None

    def _run(self):
        while self._running:
            try:
                request = urllib.request.Request(
                    self.url,
                    headers={"Accept": "text/event-stream", "Cache-Control": "no-cache"},
                )
                with urllib.request.urlopen(request, timeout=2.0) as response:
                    event_name = None
                    for raw in response:
                        if not self._running:
                            break
                        line = raw.decode("utf-8", errors="replace").strip()
                        if not line:
                            event_name = None
                        elif line.startswith("event:"):
                            event_name = line[6:].strip()
                        elif line.startswith("data:") and event_name == "lines":
                            try:
                                values = json.loads(line[5:].strip())
                            except json.JSONDecodeError:
                                continue
                            if isinstance(values, list):
                                for item in values:
                                    if isinstance(item, dict):
                                        self._accept(item)
            except (OSError, urllib.error.URLError, TimeoutError) as exc:
                self.last_error = str(exc)
            except Exception as exc:
                self.last_error = f"{type(exc).__name__}: {exc}"
            if self._running:
                time.sleep(PHONE_VIO_RECONNECT_S)


def clamp(value, low, high):
    return max(low, min(high, value))


def to_quaternion(roll_deg, pitch_deg, yaw_deg):
    t0 = math.cos(math.radians(yaw_deg * 0.5))
    t1 = math.sin(math.radians(yaw_deg * 0.5))
    t2 = math.cos(math.radians(roll_deg * 0.5))
    t3 = math.sin(math.radians(roll_deg * 0.5))
    t4 = math.cos(math.radians(pitch_deg * 0.5))
    t5 = math.sin(math.radians(pitch_deg * 0.5))

    return [
        t0 * t2 * t4 + t1 * t3 * t5,
        t0 * t3 * t4 - t1 * t2 * t5,
        t0 * t2 * t5 + t1 * t3 * t4,
        t1 * t2 * t4 - t0 * t3 * t5,
    ]


class MissionAbort(Exception):
    pass


class ManualTakeover(Exception):
    pass


class DroneMission:
    def __init__(self, connection_string, vio_url=None, vio_frame=None, vio_yaw_offset_deg=0.0):
        self.connection_string = connection_string
        self.vio_stream = (
            PhoneVioEventStream(vio_url, vio_frame, vio_yaw_offset_deg)
            if vio_url and vio_frame
            else None
        )
        self.vehicle = None
        self.height_kf = HeightKalman(dt=CONTROL_DT_S)
        self.filtered_height = TARGET_HEIGHT_M
        self.altitude_target_m = TARGET_HEIGHT_M
        self.prev_thrust = BASE_THRUST
        self.yaw_target_deg = 0.0
        self.bad_lidar_count = 0
        self.start_time = None
        self.is_hovering = False
        self.last_status_print = 0.0
        self.manual_roll_deg = 0.0
        self.manual_pitch_deg = 0.0
        self.rc_baseline = {}
        self.rc_assist_active = False
        self.rc_assist_roll_deg = 0.0
        self.rc_assist_pitch_deg = 0.0
        self.clear_flowhold_nudge_overrides()
        self.manual_takeover_active = False
        self.flowhold_active = False
        self.last_takeover_block_print = 0.0
        self.last_local_position = None
        self.last_flow = None
        self.last_distance_sensor = None
        self.last_distance_move_completed = False
        self.vision_socket = None
        self.last_vision_target = None
        self.flowhold_hover_throttle_pwm = None

    def connect_vehicle(self):
        print(f"Connecting to Pixhawk on {self.connection_string}...")
        self.vehicle = connect(
            self.connection_string,
            baud=BAUD_RATE,
            wait_ready=False,
            heartbeat_timeout=60,
        )

        while not self.vehicle.last_heartbeat:
            print("Waiting for heartbeat...")
            time.sleep(1)

        self.vehicle._master.mav.request_data_stream_send(
            self.vehicle._master.target_system,
            self.vehicle._master.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL,
            20,
            1,
        )
        self.setup_mavlink_listeners()
        self.request_position_flow_messages()
        self.setup_vision_udp()
        if self.vio_stream is not None:
            self.vio_stream.start()
            print(f"Phone VIO SSE listener started: {self.vio_stream.url} ({self.vio_stream.frame})")
        print("Connected")

    def setup_vision_udp(self):
        try:
            self.vision_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.vision_socket.setblocking(False)
            self.vision_socket.bind((VISION_UDP_HOST, VISION_UDP_PORT))
            print(f"Vision UDP listener ready on {VISION_UDP_HOST}:{VISION_UDP_PORT}")
        except OSError as exc:
            self.vision_socket = None
            print(f"Vision UDP listener disabled: {exc}")

    def poll_vision_target(self):
        if self.vision_socket is None:
            return

        while True:
            try:
                data, _ = self.vision_socket.recvfrom(4096)
            except BlockingIOError:
                break
            except OSError:
                break

            try:
                payload = json.loads(data.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                continue

            payload["received_time"] = time.time()
            self.last_vision_target = payload

    def latest_vision_target(self):
        self.poll_vision_target()
        if self.last_vision_target is None:
            return None

        age_s = time.time() - self.last_vision_target["received_time"]
        if age_s > VISION_TARGET_STALE_S:
            return None

        return self.last_vision_target

    def setup_mavlink_listeners(self):
        @self.vehicle.on_message("LOCAL_POSITION_NED")
        def local_position_listener(vehicle, name, message):
            self.last_local_position = {
                "received_time": time.time(),
                "time_boot_ms": getattr(message, "time_boot_ms", None),
                "north_m": float(getattr(message, "x", 0.0)),
                "east_m": float(getattr(message, "y", 0.0)),
                "down_m": float(getattr(message, "z", 0.0)),
                "vn_mps": float(getattr(message, "vx", 0.0)),
                "ve_mps": float(getattr(message, "vy", 0.0)),
                "vd_mps": float(getattr(message, "vz", 0.0)),
            }

        @self.vehicle.on_message("OPTICAL_FLOW")
        def optical_flow_listener(vehicle, name, message):
            self.last_flow = {
                "received_time": time.time(),
                "type": "OPTICAL_FLOW",
                "quality": getattr(message, "quality", None),
                "flow_x": getattr(message, "flow_x", None),
                "flow_y": getattr(message, "flow_y", None),
                "flow_comp_m_x": getattr(message, "flow_comp_m_x", None),
                "flow_comp_m_y": getattr(message, "flow_comp_m_y", None),
                "ground_distance": getattr(message, "ground_distance", None),
            }

        @self.vehicle.on_message("OPTICAL_FLOW_RAD")
        def optical_flow_rad_listener(vehicle, name, message):
            self.last_flow = {
                "received_time": time.time(),
                "type": "OPTICAL_FLOW_RAD",
                "quality": getattr(message, "quality", None),
                "integrated_x": getattr(message, "integrated_x", None),
                "integrated_y": getattr(message, "integrated_y", None),
                "distance": getattr(message, "distance", None),
                "integration_time_us": getattr(message, "integration_time_us", None),
                "time_delta_distance_us": getattr(message, "time_delta_distance_us", None),
            }

        @self.vehicle.on_message("DISTANCE_SENSOR")
        def distance_sensor_listener(vehicle, name, message):
            current_distance_cm = getattr(message, "current_distance", None)
            self.last_distance_sensor = {
                "received_time": time.time(),
                "current_distance_cm": current_distance_cm,
                "current_distance_m": (
                    float(current_distance_cm) / 100.0 if current_distance_cm is not None else None
                ),
                "min_distance_cm": getattr(message, "min_distance", None),
                "max_distance_cm": getattr(message, "max_distance", None),
                "orientation": getattr(message, "orientation", None),
            }

    def request_message_interval(self, message_id, hz):
        try:
            interval_us = int(1_000_000 / hz)
            self.vehicle._master.mav.command_long_send(
                self.vehicle._master.target_system,
                self.vehicle._master.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0,
                message_id,
                interval_us,
                0,
                0,
                0,
                0,
                0,
            )
        except Exception:
            pass

    def request_position_flow_messages(self):
        self.request_message_interval(mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 10)
        self.request_message_interval(mavutil.mavlink.MAVLINK_MSG_ID_OPTICAL_FLOW, 10)
        self.request_message_interval(mavutil.mavlink.MAVLINK_MSG_ID_OPTICAL_FLOW_RAD, 10)
        self.request_message_interval(mavutil.mavlink.MAVLINK_MSG_ID_DISTANCE_SENSOR, 10)

    def set_mode(self, mode_name, timeout_s=5):
        print(f"Setting mode: {mode_name}")
        self.vehicle.mode = VehicleMode(mode_name)

        start = time.time()
        while time.time() - start < timeout_s:
            if self.vehicle.mode.name.upper() == mode_name.upper():
                print(f"Mode confirmed: {self.vehicle.mode.name}")
                return True
            time.sleep(0.2)

        print(f"Mode not confirmed. Current mode: {self.vehicle.mode.name}")
        return False

    def resolve_mode_name(self, candidates):
        try:
            mapping = self.vehicle._master.mode_mapping()
        except Exception:
            mapping = {}

        for candidate in candidates:
            if candidate in mapping:
                return candidate

        upper_candidates = {candidate.upper(): candidate for candidate in candidates}
        for mode_name in mapping:
            if mode_name.upper() in upper_candidates:
                return mode_name

        return candidates[0]

    def print_vehicle_state(self):
        height = self.get_height()
        voltage = self.vehicle.battery.voltage
        mavlink_armed = self.is_armed()
        print(
            f"Vehicle state | Armed:{mavlink_armed} | "
            f"DroneKitArmed:{self.vehicle.armed} | "
            f"Mode:{self.vehicle.mode.name} | "
            f"System:{self.vehicle.system_status.state} | "
            f"Height:{height} | "
            f"Battery:{voltage}"
        )

    def is_armed(self):
        try:
            return bool(self.vehicle._master.motors_armed())
        except Exception:
            return bool(self.vehicle.armed)

    def get_rc_channel(self, channel):
        try:
            value = self.vehicle.channels.get(channel)
        except Exception:
            return None

        if value is None:
            return None

        try:
            return int(value)
        except (TypeError, ValueError):
            return None

    def capture_rc_baseline(self):
        self.rc_baseline = {}
        self.rc_assist_active = False
        self.rc_assist_roll_deg = 0.0
        self.rc_assist_pitch_deg = 0.0

        for channel in RC_CHANNELS_FOR_TAKEOVER:
            value = self.get_rc_channel(channel)
            if value is not None:
                self.rc_baseline[channel] = value

        if self.rc_baseline:
            readable = ", ".join(
                f"CH{channel}:{value}" for channel, value in sorted(self.rc_baseline.items())
            )
            print(f"RC takeover baseline captured: {readable}")
        else:
            print("RC takeover baseline not available. RC takeover detection disabled.")

    def autonomous_throttle_pwm(self):
        return int(1000 + clamp(self.prev_thrust, 0.0, 1.0) * 1000)

    def full_manual_throttle_threshold(self):
        if self.flowhold_active and self.flowhold_hover_throttle_pwm is not None:
            return self.flowhold_hover_throttle_pwm + RC_FULL_MANUAL_THROTTLE_MARGIN
        return self.autonomous_throttle_pwm() + RC_FULL_MANUAL_THROTTLE_MARGIN

    def rc_axis_to_tilt(self, channel, invert=False):
        baseline = self.rc_baseline.get(channel)
        value = self.get_rc_channel(channel)

        if baseline is None or value is None:
            return 0.0

        delta = value - baseline
        if abs(delta) < RC_ASSIST_DEADBAND:
            return 0.0

        normalized = clamp(delta / 500.0, -1.0, 1.0)
        if invert:
            normalized *= -1.0

        return normalized * RC_ASSIST_MAX_TILT_DEG

    def update_rc_assist(self):
        roll_deg = self.rc_axis_to_tilt(RC_ROLL_CHANNEL)
        pitch_deg = self.rc_axis_to_tilt(RC_PITCH_CHANNEL, invert=False)
        assist_active = abs(roll_deg) > 0.0 or abs(pitch_deg) > 0.0

        if assist_active and not self.rc_assist_active:
            print("RC assist active: right joystick controls roll/pitch, autonomous thrust continues.")
        elif not assist_active and self.rc_assist_active:
            print("RC assist released: returning to script attitude commands.")

        self.rc_assist_active = assist_active
        self.rc_assist_roll_deg = roll_deg
        self.rc_assist_pitch_deg = pitch_deg

    def apply_rc_assist(self, roll_deg, pitch_deg):
        if self.rc_assist_active:
            return self.rc_assist_roll_deg, self.rc_assist_pitch_deg
        return roll_deg, pitch_deg

    def check_manual_takeover(self):
        if not self.rc_baseline or self.manual_takeover_active:
            return

        throttle = self.get_rc_channel(RC_THROTTLE_CHANNEL)
        threshold = self.full_manual_throttle_threshold()

        self.update_rc_assist()

        if throttle is not None and throttle >= threshold:
            raise ManualTakeover(
                f"RC throttle CH{RC_THROTTLE_CHANNEL} crossed autonomous thrust level "
                f"({throttle} >= {threshold})"
            )

    def activate_manual_takeover(self, reason):
        self.manual_takeover_active = True
        self.is_hovering = False
        self.flowhold_active = False
        self.flowhold_hover_throttle_pwm = None
        self.manual_roll_deg = 0.0
        self.manual_pitch_deg = 0.0
        self.rc_assist_active = False
        self.rc_assist_roll_deg = 0.0
        self.rc_assist_pitch_deg = 0.0
        self.clear_flowhold_nudge_overrides()

        print(f"\nFULL MANUAL TAKEOVER: {reason}")
        print(f"Switching to {MANUAL_TAKEOVER_MODE}. Autonomous commands stopped.")
        print("Use the transmitter to fly/land. The script will not send more flight commands.")

        try:
            self.vehicle.mode = VehicleMode(MANUAL_TAKEOVER_MODE)
        except Exception as exc:
            print(f"Could not switch to {MANUAL_TAKEOVER_MODE}: {exc}")

    def print_status_texts(self):
        while True:
            msg = self.vehicle._master.recv_match(type="STATUSTEXT", blocking=False)
            if msg is None:
                break
            text = getattr(msg, "text", "").strip()
            if text:
                print(f"FC: {text}")

    def wait_for_armed(self, timeout_s):
        start = time.time()
        while time.time() - start < timeout_s:
            self.print_status_texts()
            if self.is_armed():
                print("Armed")
                return True
            print("Waiting for arm...")
            time.sleep(1)
        return False

    def arm(self):
        self.set_mode("STABILIZE", timeout_s=5)
        time.sleep(1)

        # Use only for controlled testing. Re-enable arming checks before official runs
        # if the flight controller and sensors pass them reliably.
        self.vehicle.parameters["ARMING_CHECK"] = 0
        time.sleep(1)
        self.print_vehicle_state()

        print("Arming...")
        self.vehicle.armed = True

        if not self.wait_for_armed(timeout_s=10):
            print("Normal arm failed. Trying force-arm fallback...")
            self.vehicle._master.mav.command_long_send(
                self.vehicle._master.target_system,
                self.vehicle._master.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0,
                1,
                21196,
                0,
                0,
                0,
                0,
                0,
            )
            self.wait_for_armed(timeout_s=10)

        if not self.is_armed():
            self.print_status_texts()
            self.print_vehicle_state()
            raise MissionAbort("Vehicle failed to arm")

    def prepare_guided_nogps(self):
        if not self.set_mode("GUIDED_NOGPS", timeout_s=8):
            raise MissionAbort("Could not enter GUIDED_NOGPS")

        time.sleep(1)
        try:
            self.yaw_target_deg = math.degrees(self.vehicle.attitude.yaw)
        except Exception:
            self.yaw_target_deg = 0.0

        print(f"Holding yaw target: {self.yaw_target_deg:.1f} deg")

    def switch_to_flowhold(self):
        if not self.is_armed():
            print("Drone is not armed. Take off first, then switch to FlowHold.")
            return False

        self.clear_flowhold_nudge_overrides()

        throttle = self.get_rc_channel(RC_THROTTLE_CHANNEL)
        if throttle is None:
            print("Cannot read RC throttle. FlowHold switch blocked for safety.")
            return False

        if not FLOWHOLD_MIN_THROTTLE <= throttle <= FLOWHOLD_MAX_THROTTLE:
            print(
                "FlowHold switch blocked: throttle must be near mid-stick "
                f"({FLOWHOLD_MIN_THROTTLE}-{FLOWHOLD_MAX_THROTTLE}). "
                f"Current CH{RC_THROTTLE_CHANNEL}: {throttle}"
            )
            print("Set transmitter throttle near exact center/hover position, then type flowhold again.")
            return False

        flowhold_mode = self.resolve_mode_name(FLOWHOLD_MODE_CANDIDATES)
        print(f"Switching to FlowHold using mode name: {flowhold_mode}")

        if not self.set_mode(flowhold_mode, timeout_s=8):
            print("FlowHold switch failed. Run 'modes' and check the exact mode name.")
            return False

        self.flowhold_active = True
        self.flowhold_hover_throttle_pwm = throttle
        self.is_hovering = True
        self.manual_roll_deg = 0.0
        self.manual_pitch_deg = 0.0
        print("FlowHold active. ArduPilot is now handling altitude and position hold.")
        print(
            f"FlowHold hover throttle captured: CH{RC_THROTTLE_CHANNEL}={throttle}. "
            f"Full manual takeover above ~{self.full_manual_throttle_threshold()}."
        )
        print("Available now: land, stop, status, modes, lidar, help.")
        return True

    def get_height(self):
        try:
            height = float(self.vehicle.rangefinder.distance)
        except Exception:
            return None

        if height <= 0:
            return None
        return height

    def is_plausible_height(self, height):
        return height is not None and 0.0 < height <= MAX_VALID_HEIGHT_M

    def is_valid_height(self, height):
        return height is not None and MIN_VALID_HEIGHT_M <= height <= MAX_VALID_HEIGHT_M

    def reset_control_state(self):
        self.height_kf = HeightKalman(dt=CONTROL_DT_S)
        self.filtered_height = TARGET_HEIGHT_M
        self.altitude_target_m = TARGET_HEIGHT_M
        self.prev_thrust = BASE_THRUST
        self.bad_lidar_count = 0
        self.last_status_print = 0.0

    def initialize_height_filter(self, height):
        self.height_kf = HeightKalman(dt=CONTROL_DT_S)
        self.height_kf.x = [[height], [0.0]]
        self.filtered_height = height
        self.altitude_target_m = height
        self.prev_thrust = BASE_THRUST
        self.bad_lidar_count = 0

    def lidar_test(self, duration_s=8):
        print("LiDAR test: move the drone up/down by hand. No arming will happen.")
        end_time = time.time() + duration_s
        while time.time() < end_time:
            height = self.get_height()
            plausible = self.is_plausible_height(height)
            airborne_valid = self.is_valid_height(height)
            print(f"LiDAR height: {height} | alive:{plausible} | airborne_valid:{airborne_valid}")
            time.sleep(0.25)

    def latest_local_position(self):
        if self.vio_stream is not None:
            return self.vio_stream.latest()

        if self.last_local_position is None:
            return None

        age_s = time.time() - self.last_local_position["received_time"]
        if age_s > LOCAL_POSITION_STALE_S:
            return None

        return self.last_local_position

    def latest_flow(self):
        if self.last_flow is None:
            return None

        age_s = time.time() - self.last_flow["received_time"]
        if age_s > FLOW_STALE_S:
            return None

        return self.last_flow

    def local_direction_vector(self, direction):
        if self.vio_stream is not None and self.vio_stream.frame == "PHONE_BODY":
            if direction == "forward":
                return 1.0, 0.0
            if direction == "back":
                return -1.0, 0.0
            if direction == "right":
                return 0.0, 1.0
            if direction == "left":
                return 0.0, -1.0
            return None

        try:
            yaw = float(self.vehicle.attitude.yaw)
        except Exception:
            yaw = math.radians(self.yaw_target_deg)

        forward_north = math.cos(yaw)
        forward_east = math.sin(yaw)
        right_north = -math.sin(yaw)
        right_east = math.cos(yaw)

        if direction == "forward":
            return forward_north, forward_east
        if direction == "back":
            return -forward_north, -forward_east
        if direction == "right":
            return right_north, right_east
        if direction == "left":
            return -right_north, -right_east

        return None

    def local_move_progress(self, start_pos, current_pos, target_vec):
        delta_north = current_pos["north_m"] - start_pos["north_m"]
        delta_east = current_pos["east_m"] - start_pos["east_m"]

        target_north, target_east = target_vec
        along_m = delta_north * target_north + delta_east * target_east
        side_m = delta_north * (-target_east) + delta_east * target_north
        total_m = math.hypot(delta_north, delta_east)

        return along_m, side_m, total_m

    def local_position_stability_check(self, duration_s=LOCAL_STABILITY_CHECK_S):
        print(
            "Checking local-position hover stability "
            f"for {duration_s:.1f} s..."
        )

        start_pos = self.latest_local_position()
        if start_pos is None:
            print("LOCAL MOVE BLOCKED: local position is not available or stale.")
            return False

        max_speed_mps = 0.0
        max_drift_m = 0.0
        end_time = time.time() + duration_s
        last_pos = start_pos

        while time.time() < end_time:
            pos = self.latest_local_position()
            if pos is None:
                print("LOCAL MOVE BLOCKED: local position became stale during stability check.")
                return False

            drift_m = math.hypot(
                pos["north_m"] - start_pos["north_m"],
                pos["east_m"] - start_pos["east_m"],
            )
            speed_mps = math.hypot(pos["vn_mps"], pos["ve_mps"])
            max_drift_m = max(max_drift_m, drift_m)
            max_speed_mps = max(max_speed_mps, speed_mps)
            last_pos = pos
            time.sleep(LOCAL_STABILITY_SAMPLE_S)

        final_drift_m = math.hypot(
            last_pos["north_m"] - start_pos["north_m"],
            last_pos["east_m"] - start_pos["east_m"],
        )

        stable = (
            max_drift_m <= LOCAL_STABILITY_MAX_DRIFT_M
            and max_speed_mps <= LOCAL_STABILITY_MAX_SPEED_MPS
        )

        print(
            "Local stability | "
            f"final drift:{final_drift_m:.2f} m | "
            f"max drift:{max_drift_m:.2f} m | "
            f"max speed:{max_speed_mps:.2f} m/s | "
            f"limits:{LOCAL_STABILITY_MAX_DRIFT_M:.2f} m, "
            f"{LOCAL_STABILITY_MAX_SPEED_MPS:.2f} m/s"
        )

        if not stable:
            print("LOCAL MOVE BLOCKED: hover/local-position estimate is not stable enough.")
            print("Do not run f0.5 yet. Let FlowHold settle or tune optical-flow/EKF first.")

        return stable

    def print_local_position(self):
        pos = self.latest_local_position()
        if pos is None:
            source = "phone VIO" if self.vio_stream is not None else "Cube LOCAL_POSITION_NED"
            print(f"Position ({source}): not available or stale.")
            if self.vio_stream is not None:
                print(f"Check phone SSE endpoint and tracking state: {self.vio_stream.url}")
            else:
                print("Check EKF origin, EK3 source params, and LOCAL_POSITION_NED in MAVLink Inspector.")
            return

        age_s = time.time() - pos["received_time"]
        if self.vio_stream is not None and self.vio_stream.frame == "PHONE_BODY":
            print(
                "Phone VIO local axes | "
                f"Forward:{pos['north_m']:.3f} m | Right:{pos['east_m']:.3f} m | "
                f"Vforward:{pos['vn_mps']:.3f} m/s | Vright:{pos['ve_mps']:.3f} m/s | "
                f"age:{age_s:.2f} s"
            )
            return

        print(
            f"Position NED ({'phone VIO' if self.vio_stream is not None else 'Cube EKF'}) | "
            f"N:{pos['north_m']:.3f} m | E:{pos['east_m']:.3f} m | D:{pos['down_m']:.3f} m | "
            f"Vn:{pos['vn_mps']:.3f} m/s | Ve:{pos['ve_mps']:.3f} m/s | Vd:{pos['vd_mps']:.3f} m/s | "
            f"age:{age_s:.2f} s"
        )

    def print_flow_status(self):
        flow = self.latest_flow()
        if flow is None:
            print("Optical flow: not available or stale.")
            print("Check MAVLink Inspector for OPTICAL_FLOW or OPTICAL_FLOW_RAD.")
        elif flow["type"] == "OPTICAL_FLOW":
            age_s = time.time() - flow["received_time"]
            print(
                "Optical flow | "
                f"type:{flow['type']} | quality:{flow['quality']} | "
                f"flow_x:{flow['flow_x']} | flow_y:{flow['flow_y']} | "
                f"comp_x:{flow['flow_comp_m_x']} | comp_y:{flow['flow_comp_m_y']} | "
                f"ground:{flow['ground_distance']} | age:{age_s:.2f} s"
            )
        else:
            age_s = time.time() - flow["received_time"]
            print(
                "Optical flow | "
                f"type:{flow['type']} | quality:{flow['quality']} | "
                f"int_x:{flow['integrated_x']} | int_y:{flow['integrated_y']} | "
                f"distance:{flow['distance']} | age:{age_s:.2f} s"
            )

        if self.last_distance_sensor is not None:
            age_s = time.time() - self.last_distance_sensor["received_time"]
            print(
                "Distance sensor | "
                f"{self.last_distance_sensor['current_distance_m']} m | "
                f"orientation:{self.last_distance_sensor['orientation']} | age:{age_s:.2f} s"
            )

    def flow_test(self, duration_s=5):
        print("Flow/local-position test. Move gently or hover; no arming command will be sent.")
        end_time = time.time() + duration_s
        while time.time() < end_time:
            self.print_local_position()
            self.print_flow_status()
            time.sleep(0.5)

    def preflight_lidar_check(self):
        print("Checking LiDAR before takeoff...")
        plausible_heights = []

        for _ in range(LIDAR_PREFLIGHT_SAMPLES):
            height = self.get_height()
            print(f"  LiDAR: {height}")
            if self.is_plausible_height(height):
                plausible_heights.append(height)
            time.sleep(0.1)

        if len(plausible_heights) < 8:
            raise MissionAbort(
                "LiDAR not alive before takeoff. Run 'lidar' and fix rangefinder before autonomous takeoff."
            )

        initial_height = sum(plausible_heights[-5:]) / min(5, len(plausible_heights))
        self.initialize_height_filter(initial_height)
        print(f"LiDAR preflight OK. Ground height: {initial_height:.2f} m")

    def update_height_filter(self):
        height = self.get_height()
        self.height_kf.predict()

        if height is not None:
            self.height_kf.update(height)

        self.filtered_height = self.height_kf.get_height()
        vertical_speed = self.height_kf.get_velocity()
        return height, self.filtered_height, vertical_speed

    def altitude_thrust(self, max_thrust=MAX_THRUST):
        height, filtered_height, vertical_speed = self.update_height_filter()

        if not self.is_valid_height(height):
            self.bad_lidar_count += 1
        else:
            self.bad_lidar_count = 0

        if self.bad_lidar_count > 20:
            raise MissionAbort("LiDAR lost or invalid")

        error = self.altitude_target_m - filtered_height
        if abs(error) < ALT_DEADBAND_M:
            error = 0.0

        target_thrust = BASE_THRUST + (ALT_KP * error) - (ALT_KD * vertical_speed)
        target_thrust = clamp(target_thrust, MIN_THRUST, max_thrust)

        smoothed_thrust = (
            THRUST_SMOOTH_ALPHA * target_thrust
            + (1.0 - THRUST_SMOOTH_ALPHA) * self.prev_thrust
        )
        thrust = clamp(
            smoothed_thrust,
            self.prev_thrust - MAX_THRUST_STEP,
            self.prev_thrust + MAX_THRUST_STEP,
        )
        self.prev_thrust = thrust

        return thrust, height, filtered_height, vertical_speed

    def send_attitude(self, roll_deg, pitch_deg, thrust):
        roll_deg = clamp(roll_deg, -MAX_TILT_DEG, MAX_TILT_DEG)
        pitch_deg = clamp(pitch_deg, -MAX_TILT_DEG, MAX_TILT_DEG)
        thrust = clamp(thrust, 0.0, 1.0)

        msg = self.vehicle.message_factory.set_attitude_target_encode(
            0,
            0,
            0,
            0b00000000,
            to_quaternion(roll_deg, pitch_deg, self.yaw_target_deg),
            0,
            0,
            0,
            thrust,
        )
        self.vehicle.send_mavlink(msg)

    def safety_check(self):
        if not self.is_armed():
            raise MissionAbort("Vehicle disarmed unexpectedly")

        if self.vehicle.mode.name == "LAND":
            raise MissionAbort("Flight controller entered LAND")

        if self.vehicle.mode.name != "GUIDED_NOGPS":
            raise MissionAbort(f"Unexpected mode: {self.vehicle.mode.name}")

        if self.start_time is not None and time.time() - self.start_time > MAX_FLIGHT_TIME_S:
            raise MissionAbort("Mission time limit reached")

        voltage = self.vehicle.battery.voltage
        if voltage is not None and voltage < LOW_BATTERY_V:
            raise MissionAbort(f"Low battery: {voltage:.2f} V")

    def control_step(self, roll_deg=0.0, pitch_deg=0.0, max_thrust=MAX_THRUST):
        self.check_manual_takeover()
        roll_deg, pitch_deg = self.apply_rc_assist(roll_deg, pitch_deg)
        self.safety_check()
        thrust, height, filtered_height, vertical_speed = self.altitude_thrust(max_thrust=max_thrust)
        self.check_manual_takeover()
        roll_deg, pitch_deg = self.apply_rc_assist(roll_deg, pitch_deg)
        self.send_attitude(roll_deg, pitch_deg, thrust)

        if time.time() - self.last_status_print >= PRINT_STATUS_EVERY_S:
            self.last_status_print = time.time()
            print(
                f"H:{height if height is not None else -1:.2f} | "
                f"KF:{filtered_height:.2f} | "
                f"Tgt:{self.altitude_target_m:.2f} | "
                f"Err:{self.altitude_target_m - filtered_height:.2f} | "
                f"Vz:{vertical_speed:.2f} | "
                f"Thr:{thrust:.2f} | "
                f"Roll:{roll_deg:.1f} | "
                f"Pitch:{pitch_deg:.1f} | "
                f"Mode:{self.vehicle.mode.name}"
            )

    def takeoff(self):
        if self.vio_stream is None:
            raise MissionAbort("Phone VIO is required. Start with --vio-url and --vio-frame.")
        if self.vio_stream.latest() is None:
            raise MissionAbort(
                "Phone VIO is not streaming fresh position data. Check the dashboard URL, "
                "phone tracking, and --vio-frame before takeoff."
            )

        print("Soft takeoff and altitude capture...")

        t = TAKEOFF_RAMP_START_THRUST
        liftoff_start = time.time()

        while time.time() - liftoff_start < LIFTOFF_TIMEOUT_S:
            self.check_manual_takeover()
            roll_deg, pitch_deg = self.apply_rc_assist(0.0, 0.0)
            self.send_attitude(roll_deg, pitch_deg, t)
            height = self.get_height()

            if time.time() - self.last_status_print >= PRINT_STATUS_EVERY_S:
                self.last_status_print = time.time()
                print(
                    f"Takeoff ramp | H:{height if height is not None else -1:.2f} | "
                    f"Thr:{t:.2f} | Roll:{roll_deg:.1f} | Pitch:{pitch_deg:.1f}"
                )

            if self.is_valid_height(height) and height >= LIFTOFF_HEIGHT_M:
                self.initialize_height_filter(height)
                self.prev_thrust = min(t, TAKEOFF_CLIMB_MAX_THRUST)
                print(f"Liftoff detected at {height:.2f} m. Capturing target altitude gently.")
                self.capture_target_height()
                self.is_hovering = True
                print("Takeoff phase complete")
                return

            t = min(MAX_TAKEOFF_THRUST, t + TAKEOFF_RAMP_STEP)
            time.sleep(TAKEOFF_RAMP_DT_S)

        raise MissionAbort(
            f"No liftoff detected above {LIFTOFF_HEIGHT_M:.2f} m. Check props, weight, thrust limit, or LiDAR."
        )

    def capture_target_height(self):
        print(
            f"Target capture: ramping target to {TARGET_HEIGHT_M:.2f} m "
            f"with +/-{TAKEOFF_CAPTURE_BAND_M:.2f} m band."
        )

        while True:
            self.altitude_target_m = min(
                TARGET_HEIGHT_M,
                self.altitude_target_m + TAKEOFF_TARGET_RAMP_MPS * CONTROL_DT_S,
            )
            self.control_step(0.0, 0.0, max_thrust=TAKEOFF_CLIMB_MAX_THRUST)
            height = self.get_height()

            if (
                self.altitude_target_m >= TARGET_HEIGHT_M
                and height is not None
                and height >= TARGET_HEIGHT_M - TAKEOFF_CAPTURE_BAND_M
            ):
                print(f"Target band reached at H:{height:.2f}. Settling...")
                break

            time.sleep(CONTROL_DT_S)

        self.altitude_target_m = TARGET_HEIGHT_M
        end_time = time.time() + TAKEOFF_SETTLE_S
        while time.time() < end_time:
            self.control_step(0.0, 0.0, max_thrust=TAKEOFF_CLIMB_MAX_THRUST)
            time.sleep(CONTROL_DT_S)

    def hold(self, duration_s):
        end_time = time.time() + duration_s
        while time.time() < end_time:
            self.control_step(0.0, 0.0)
            time.sleep(CONTROL_DT_S)

    def direction_to_guided_tilt(self, direction, tilt_deg):
        if direction == "forward":
            return 0.0, -tilt_deg
        if direction == "back":
            return 0.0, tilt_deg
        if direction == "left":
            return -tilt_deg, 0.0
        if direction == "right":
            return tilt_deg, 0.0
        return None

    def direction_to_flowhold_pwm(self, direction):
        if direction == "forward":
            return None, FLOWHOLD_NUDGE_REVERSE_PWM
        if direction == "back":
            return None, FLOWHOLD_NUDGE_PWM
        if direction == "left":
            return FLOWHOLD_NUDGE_REVERSE_PWM, None
        if direction == "right":
            return FLOWHOLD_NUDGE_PWM, None
        return None

    def local_move_timeout(self, distance_m, estimated_speed_mps):
        estimated_time_s = distance_m / max(estimated_speed_mps, 0.05)
        return max(LOCAL_MOVE_MIN_TIMEOUT_S, estimated_time_s * LOCAL_MOVE_TIMEOUT_FACTOR)

    def move_for_distance_local_guided(self, direction, distance_m):
        start_pos = self.latest_local_position()
        target_vec = self.local_direction_vector(direction)
        tilt = self.direction_to_guided_tilt(direction, DISTANCE_MOVE_TILT_DEG)

        if start_pos is None or target_vec is None or tilt is None:
            return False

        if not self.local_position_stability_check():
            return True

        roll_deg, pitch_deg = tilt
        timeout_s = self.local_move_timeout(distance_m, ESTIMATED_MOVE_SPEED_MPS)
        start_time = time.time()
        last_print = 0.0

        print(
            f"Local-position GUIDED move {direction} {distance_m:.2f} m. "
            f"Stop tolerance: {LOCAL_MOVE_TOLERANCE_M:.2f} m."
        )

        while time.time() - start_time < timeout_s:
            current_pos = self.latest_local_position()
            if current_pos is None:
                print("Local position became stale. Stopping movement and hovering.")
                self.set_manual_hover()
                self.hold(POST_MOVE_HOVER_S)
                return True

            along_m, side_m, total_m = self.local_move_progress(start_pos, current_pos, target_vec)

            if time.time() - last_print >= LOCAL_MOVE_STATUS_EVERY_S:
                last_print = time.time()
                print(
                    f"Move progress | along:{along_m:.2f}/{distance_m:.2f} m | "
                    f"side:{side_m:.2f} m | total:{total_m:.2f} m"
                )

            if along_m >= distance_m - LOCAL_MOVE_TOLERANCE_M:
                break

            self.control_step(roll_deg, pitch_deg)
            time.sleep(CONTROL_DT_S)

        self.set_manual_hover()
        self.hold(POST_MOVE_HOVER_S)
        print("Local-position GUIDED move complete.")
        self.last_distance_move_completed = True
        return True

    def move_for_distance(self, direction, distance_m):
        self.last_distance_move_completed = False
        distance_m = abs(distance_m)
        if distance_m <= 0:
            print("Distance must be greater than 0.")
            return

        if distance_m > MAX_DISTANCE_COMMAND_M:
            print(f"Distance capped from {distance_m:.2f} m to {MAX_DISTANCE_COMMAND_M:.2f} m for safety.")
            distance_m = MAX_DISTANCE_COMMAND_M

        if self.move_for_distance_local_guided(direction, distance_m):
            return

        print("Local position not usable. Falling back to timed open-loop movement.")
        duration_s = distance_m / ESTIMATED_MOVE_SPEED_MPS
        roll_deg = 0.0
        pitch_deg = 0.0

        tilt = self.direction_to_guided_tilt(direction, DISTANCE_MOVE_TILT_DEG)
        if tilt is None:
            print(f"Unknown move direction: {direction}")
            return
        roll_deg, pitch_deg = tilt

        print(
            f"Moving {direction} ~{distance_m:.2f} m "
            f"for {duration_s:.2f} s, then hover."
        )

        end_time = time.time() + duration_s
        while time.time() < end_time:
            self.control_step(roll_deg, pitch_deg)
            time.sleep(CONTROL_DT_S)

        self.set_manual_hover()
        self.hold(POST_MOVE_HOVER_S)
        self.last_distance_move_completed = True

    def flowhold_local_position_move(self, direction, distance_m, require_stability=True):
        if not FLOWHOLD_USE_LOCAL_POSITION_MOVES:
            return False

        start_pos = self.latest_local_position()
        target_vec = self.local_direction_vector(direction)
        pwm = self.direction_to_flowhold_pwm(direction)

        if start_pos is None or target_vec is None or pwm is None:
            return False

        if require_stability and not self.local_position_stability_check():
            return True

        roll_pwm, pitch_pwm = pwm
        timeout_s = self.local_move_timeout(distance_m, FLOWHOLD_ESTIMATED_MOVE_SPEED_MPS)
        start_time = time.time()
        last_print = 0.0
        reached = False

        print(
            f"Local-position FlowHold move {direction} {distance_m:.2f} m. "
            f"Stop tolerance: {LOCAL_MOVE_TOLERANCE_M:.2f} m."
        )

        try:
            self.apply_flowhold_nudge_pwm(roll_pwm, pitch_pwm, scale=0.0)
            self.ramp_flowhold_nudge(roll_pwm, pitch_pwm, 0.0, 1.0, FLOWHOLD_NUDGE_RAMP_S)

            while time.time() - start_time < timeout_s:
                self.check_manual_takeover()

                current_pos = self.latest_local_position()
                if current_pos is None:
                    print("Local position became stale. Releasing FlowHold nudge now.")
                    return True

                along_m, side_m, total_m = self.local_move_progress(start_pos, current_pos, target_vec)

                if time.time() - last_print >= LOCAL_MOVE_STATUS_EVERY_S:
                    last_print = time.time()
                    print(
                        f"Move progress | along:{along_m:.2f}/{distance_m:.2f} m | "
                        f"side:{side_m:.2f} m | total:{total_m:.2f} m"
                    )

                if along_m >= distance_m - LOCAL_MOVE_TOLERANCE_M:
                    reached = True
                    break

                self.apply_flowhold_nudge_pwm(roll_pwm, pitch_pwm, scale=1.0)
                time.sleep(FLOWHOLD_NUDGE_UPDATE_S)

            self.ramp_flowhold_nudge(roll_pwm, pitch_pwm, 1.0, 0.0, FLOWHOLD_NUDGE_RAMP_S)
        finally:
            self.clear_flowhold_nudge_overrides()

        print("Local-position FlowHold move ended. FlowHold should brake and hold.")
        if reached:
            print("VIO distance target reached.")
            self.last_distance_move_completed = True
        else:
            print("VIO move timed out before reaching its distance target.")
        return True

    def clear_flowhold_nudge_overrides(self):
        try:
            self.vehicle.channels.overrides[RC_ROLL_CHANNEL] = None
            self.vehicle.channels.overrides[RC_PITCH_CHANNEL] = None
            self.vehicle.channels.overrides[RC_THROTTLE_CHANNEL] = None
        except Exception:
            pass

    def blend_flowhold_rc_override(self, channel, auto_pwm):
        baseline = self.rc_baseline.get(channel)
        current_pwm = self.get_rc_channel(channel)

        if baseline is None or current_pwm is None:
            return auto_pwm

        if abs(current_pwm - baseline) >= RC_ASSIST_DEADBAND:
            return int(clamp(current_pwm, 1000, 2000))

        return auto_pwm

    def flowhold_nudge_distance(self, direction, distance_m, require_stability=True):
        self.last_distance_move_completed = False
        distance_m = abs(distance_m)
        if distance_m <= 0:
            print("Distance must be greater than 0.")
            return

        if distance_m > FLOWHOLD_MAX_DISTANCE_COMMAND_M:
            print(
                f"FlowHold distance capped from {distance_m:.2f} m "
                f"to {FLOWHOLD_MAX_DISTANCE_COMMAND_M:.2f} m for safety."
            )
            distance_m = FLOWHOLD_MAX_DISTANCE_COMMAND_M

        if self.flowhold_local_position_move(direction, distance_m, require_stability=require_stability):
            return

        if self.vio_stream is not None:
            print("VIO move blocked: no fresh phone position. Timed fallback is disabled.")
            return

        print("Local position not usable. Falling back to timed FlowHold nudge.")
        duration_s = distance_m / FLOWHOLD_ESTIMATED_MOVE_SPEED_MPS
        pwm = self.direction_to_flowhold_pwm(direction)

        if pwm is None:
            print(f"Unknown FlowHold nudge direction: {direction}")
            return
        roll_pwm, pitch_pwm = pwm

        print(f"FlowHold smooth nudge {direction} ~{distance_m:.2f} m for {duration_s:.2f} s.")

        try:
            self.apply_flowhold_nudge_pwm(roll_pwm, pitch_pwm, scale=0.0)
            self.ramp_flowhold_nudge(roll_pwm, pitch_pwm, 0.0, 1.0, FLOWHOLD_NUDGE_RAMP_S)

            end_time = time.time() + duration_s
            while time.time() < end_time:
                self.check_manual_takeover()
                self.apply_flowhold_nudge_pwm(roll_pwm, pitch_pwm, scale=1.0)
                time.sleep(FLOWHOLD_NUDGE_UPDATE_S)

            self.ramp_flowhold_nudge(roll_pwm, pitch_pwm, 1.0, 0.0, FLOWHOLD_NUDGE_RAMP_S)
        finally:
            self.clear_flowhold_nudge_overrides()

        print("FlowHold nudge complete. FlowHold should brake and hold the new position.")
        self.last_distance_move_completed = True

    def flowhold_neutral_wait(self, duration_s):
        self.clear_flowhold_nudge_overrides()
        end_time = time.time() + duration_s

        while time.time() < end_time:
            self.check_manual_takeover()
            time.sleep(FLOWHOLD_NUDGE_UPDATE_S)

    def run_auto_path(self, distance_m=AUTO_DEFAULT_DISTANCE_M):
        if not self.flowhold_active:
            print("Auto path is allowed only in FlowHold. Use takeoff, then flowhold first.")
            return

        if self.vio_stream is None:
            print("AUTO path blocked: start with --vio-url and --vio-frame to use phone VIO feedback.")
            return
        if self.latest_local_position() is None:
            print("AUTO path blocked: phone VIO data is missing or stale.")
            return

        distance_m = self.normalize_auto_distance(distance_m)
        auto_path = (
            ("forward", distance_m),
            ("neutral", AUTO_NEUTRAL_HOLD_S),
            ("right", distance_m),
            ("neutral", AUTO_NEUTRAL_HOLD_S),
            ("back", distance_m),
            ("neutral", AUTO_NEUTRAL_HOLD_S),
            ("left", distance_m),
        )
        distance_text = self.format_distance_command(distance_m)

        print(
            "AUTO path start: "
            f"f{distance_text} -> n -> r{distance_text} -> n -> "
            f"b{distance_text} -> n -> l{distance_text}"
        )
        if FLOWHOLD_USE_LOCAL_POSITION_MOVES:
            print("Running a phone VIO position/velocity stability check before the sequence.")

            if not self.local_position_stability_check():
                print("AUTO path blocked: phone VIO is stale or moving too much at start.")
                return
        else:
            print("AUTO path will use live phone VIO position for every leg.")

        move_index = 0
        for direction, value in auto_path:
            if direction == "neutral":
                print(f"AUTO neutral hover for {value:.1f} s")
                self.flowhold_neutral_wait(value)
                continue

            move_index += 1
            print(f"AUTO move {move_index}: {direction} {value:.2f} m")

            if FLOWHOLD_USE_LOCAL_POSITION_MOVES and self.latest_local_position() is None:
                print("AUTO path aborted: phone VIO became stale before this leg.")
                self.clear_flowhold_nudge_overrides()
                return

            self.flowhold_nudge_distance(direction, value, require_stability=False)

            if not self.last_distance_move_completed:
                print("AUTO path aborted: current leg was blocked or could not complete safely.")
                return

        print("AUTO path complete.")

    def normalize_auto_distance(self, distance_m):
        return min(AUTO_ALLOWED_DISTANCES_M, key=lambda allowed: abs(allowed - distance_m))

    def format_distance_command(self, distance_m):
        if float(distance_m).is_integer():
            return str(int(distance_m))
        return str(distance_m).rstrip("0").rstrip(".")

    def print_vision_status(self):
        target = self.latest_vision_target()
        if target is None:
            print("Vision target: not available or stale.")
            print(
                "Run vision_landing.py on Jetson with "
                f"--udp-host <this-computer-ip> --udp-port {VISION_UDP_PORT}"
            )
            return

        age_s = time.time() - target["received_time"]
        print(
            "Vision target | "
            f"found:{target.get('target_found')} | locked:{target.get('locked')} | "
            f"command:{target.get('command')} | "
            f"drone_right:{target.get('drone_right_m')} | "
            f"drone_forward:{target.get('drone_forward_m')} | "
            f"depth:{target.get('depth_m')} | age:{age_s:.2f} s"
        )

    def vision_command_to_pwm(self, command):
        if not command or command in ("CENTERED", "NO_TARGET", "NO_TARGET_LOCK"):
            return None, None

        roll_pwm = None
        pitch_pwm = None
        parts = set(command.split("+"))

        if "MOVE_RIGHT" in parts:
            roll_pwm = FLOWHOLD_NUDGE_PWM
        elif "MOVE_LEFT" in parts:
            roll_pwm = FLOWHOLD_NUDGE_REVERSE_PWM

        if "MOVE_FORWARD" in parts:
            pitch_pwm = FLOWHOLD_NUDGE_REVERSE_PWM
        elif "MOVE_BACK" in parts:
            pitch_pwm = FLOWHOLD_NUDGE_PWM

        return roll_pwm, pitch_pwm

    def run_vision_align(self, land_at_final_height=False):
        if not self.flowhold_active:
            command_name = "vision_land" if land_at_final_height else "vision_align"
            print(f"{command_name} is allowed only in FlowHold. Use takeoff, then flowhold first.")
            return

        if land_at_final_height:
            print(
                "Vision land start: camera lateral centering active, no throttle override. "
                "Descend slowly with transmitter/FlowHold throttle. "
                f"Switching to LAND at <= {VISION_FINAL_LAND_HEIGHT_M:.2f} m when centered."
            )
            timeout_s = VISION_LAND_TIMEOUT_S
        else:
            print("Vision align start: lateral centering only, no descent.")
            timeout_s = VISION_ALIGN_TIMEOUT_S
        print("Commands during align: land, stop, n.")
        start_time = time.time()
        centered_since = None
        final_land_since = None
        last_print = 0.0

        try:
            while time.time() - start_time < timeout_s:
                self.check_manual_takeover()
                target = self.latest_vision_target()

                if self.command_available():
                    command = self.read_command()
                    if command in ("land", "l"):
                        self.land()
                        return
                    if command in ("stop", "kill", "k"):
                        self.emergency_stop()
                        return
                    if command in ("n", "h"):
                        print("Vision align cancelled: neutral command received.")
                        return

                if target is None or not target.get("locked"):
                    self.clear_flowhold_nudge_overrides()
                    centered_since = None
                    final_land_since = None
                    if time.time() - last_print >= 0.5:
                        last_print = time.time()
                        print("Vision align: waiting for locked target...")
                    time.sleep(VISION_ALIGN_UPDATE_S)
                    continue

                vision_command = target.get("command")
                roll_pwm, pitch_pwm = self.vision_command_to_pwm(vision_command)

                if vision_command == "CENTERED":
                    self.clear_flowhold_nudge_overrides()
                    if centered_since is None:
                        centered_since = time.time()

                    depth_m = target.get("depth_m")
                    final_height_reached = (
                        land_at_final_height
                        and depth_m is not None
                        and depth_m <= VISION_FINAL_LAND_HEIGHT_M
                    )
                    if final_height_reached:
                        if final_land_since is None:
                            final_land_since = time.time()
                    else:
                        final_land_since = None

                    if time.time() - last_print >= 0.5:
                        last_print = time.time()
                        print(
                            "Vision align: CENTERED | "
                            f"right:{target.get('drone_right_m')} | "
                            f"forward:{target.get('drone_forward_m')} | "
                            f"depth:{target.get('depth_m')}"
                        )
                    if (
                        final_land_since is not None
                        and time.time() - final_land_since >= VISION_FINAL_LAND_STABLE_S
                    ):
                        print(
                            "Final vision LAND trigger reached: "
                            f"depth <= {VISION_FINAL_LAND_HEIGHT_M:.2f} m and target centered."
                        )
                        self.land()
                        return
                    if time.time() - centered_since >= VISION_ALIGN_CENTERED_S:
                        if land_at_final_height:
                            centered_since = time.time()
                        else:
                            print("Vision align complete: target centered and stable.")
                            return
                else:
                    centered_since = None
                    final_land_since = None
                    self.apply_flowhold_nudge_pwm(roll_pwm, pitch_pwm, scale=1.0)
                    if time.time() - last_print >= 0.25:
                        last_print = time.time()
                        print(
                            f"Vision align: {vision_command} | "
                            f"right:{target.get('drone_right_m')} | "
                            f"forward:{target.get('drone_forward_m')} | "
                            f"depth:{target.get('depth_m')}"
                        )

                time.sleep(VISION_ALIGN_UPDATE_S)
        finally:
            self.clear_flowhold_nudge_overrides()

        print("Vision align timeout. Overrides cleared.")

    def apply_flowhold_nudge_pwm(self, roll_pwm, pitch_pwm, scale):
        scale = clamp(scale, 0.0, 1.0)

        if roll_pwm is not None:
            pwm = int(FLOWHOLD_CENTER_PWM + (roll_pwm - FLOWHOLD_CENTER_PWM) * scale)
            pwm = self.blend_flowhold_rc_override(RC_ROLL_CHANNEL, pwm)
            self.vehicle.channels.overrides[RC_ROLL_CHANNEL] = pwm

        if pitch_pwm is not None:
            pwm = int(FLOWHOLD_CENTER_PWM + (pitch_pwm - FLOWHOLD_CENTER_PWM) * scale)
            pwm = self.blend_flowhold_rc_override(RC_PITCH_CHANNEL, pwm)
            self.vehicle.channels.overrides[RC_PITCH_CHANNEL] = pwm

    def ramp_flowhold_nudge(self, roll_pwm, pitch_pwm, start_scale, end_scale, duration_s):
        if duration_s <= 0:
            self.apply_flowhold_nudge_pwm(roll_pwm, pitch_pwm, scale=end_scale)
            return

        start_time = time.time()
        while True:
            elapsed = time.time() - start_time
            ratio = clamp(elapsed / duration_s, 0.0, 1.0)
            scale = start_scale + (end_scale - start_scale) * ratio

            self.check_manual_takeover()
            self.apply_flowhold_nudge_pwm(roll_pwm, pitch_pwm, scale=scale)

            if ratio >= 1.0:
                break

            time.sleep(FLOWHOLD_NUDGE_UPDATE_S)

    def parse_distance_move(self, command):
        command = command.strip().lower().replace(",", " ")
        match = re.fullmatch(r"([fblr])\s*([+-]?(?:\d+(?:\.\d*)?|\.\d+))", command)
        if not match:
            return None

        direction_aliases = {
            "f": "forward",
            "b": "back",
            "l": "left",
            "r": "right",
        }

        direction = direction_aliases.get(match.group(1))
        if direction is None:
            return None

        try:
            distance_m = float(match.group(2))
        except ValueError:
            return None

        return direction, distance_m

    def parse_auto_command(self, command):
        if not command:
            return None

        command = command.strip().lower().replace(",", " ")
        if command == "auto":
            return AUTO_DEFAULT_DISTANCE_M

        match = re.fullmatch(r"auto\s*([+-]?(?:\d+(?:\.\d*)?|\.\d+))", command)
        if not match:
            return None

        try:
            requested_distance_m = float(match.group(1))
        except ValueError:
            return None

        if requested_distance_m <= 0:
            return None

        distance_m = self.normalize_auto_distance(requested_distance_m)
        if abs(distance_m - requested_distance_m) > 0.01:
            allowed = ", ".join(self.format_distance_command(value) for value in AUTO_ALLOWED_DISTANCES_M)
            print(
                f"Auto distance {requested_distance_m:.2f} m is not configured. "
                f"Using nearest allowed value: {distance_m:.2f} m. Allowed: {allowed}"
            )

        return distance_m

    def land(self):
        self.is_hovering = False
        self.flowhold_active = False
        self.flowhold_hover_throttle_pwm = None
        self.clear_flowhold_nudge_overrides()
        print("Landing...")
        self.set_mode("LAND", timeout_s=3)
        time.sleep(2)

        if self.vehicle.mode.name == "LAND":
            start = time.time()
            while self.is_armed() and time.time() - start < 20:
                height = self.get_height()
                print(f"LAND mode active | H:{height}")
                time.sleep(0.5)

        if self.is_armed():
            print("LAND incomplete. Using backup thrust ramp-down.")
            self.backup_land()

        print("Landing complete")

    def backup_land(self):
        self.is_hovering = False
        self.flowhold_active = False
        self.flowhold_hover_throttle_pwm = None
        self.clear_flowhold_nudge_overrides()
        t = max(self.prev_thrust, 0.50)
        while t > 0.36:
            self.send_attitude(0.0, 0.0, t)
            t -= 0.015
            time.sleep(0.1)

        for _ in range(10):
            self.send_attitude(0.0, 0.0, 0.35)
            time.sleep(0.1)

        self.send_attitude(0.0, 0.0, 0.0)
        time.sleep(1)
        self.vehicle.armed = False

    def emergency_stop(self):
        print("EMERGENCY STOP: cutting thrust and force-disarming")
        self.is_hovering = False
        self.flowhold_active = False
        self.flowhold_hover_throttle_pwm = None
        self.clear_flowhold_nudge_overrides()

        for _ in range(5):
            try:
                self.send_attitude(0.0, 0.0, 0.0)
            except Exception:
                pass
            time.sleep(0.05)

        self.vehicle._master.mav.command_long_send(
            self.vehicle._master.target_system,
            self.vehicle._master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            0,
            21196,
            0,
            0,
            0,
            0,
            0,
        )
        self.vehicle.armed = False

    def status(self):
        self.print_status_texts()
        self.print_vehicle_state()
        if self.rc_baseline:
            readable = ", ".join(
                f"CH{channel}:{value}" for channel, value in sorted(self.rc_baseline.items())
            )
            print(f"RC baseline: {readable}")
        throttle = self.get_rc_channel(RC_THROTTLE_CHANNEL)
        print(
            f"RC throttle CH{RC_THROTTLE_CHANNEL}: {throttle} | "
            f"full manual above ~{self.full_manual_throttle_threshold()}"
        )
        print(f"FlowHold throttle window: {FLOWHOLD_MIN_THROTTLE}-{FLOWHOLD_MAX_THROTTLE}")
        print(f"FlowHold captured hover throttle: {self.flowhold_hover_throttle_pwm}")
        print(f"RC assist active: {self.rc_assist_active}")
        print(f"Manual takeover active: {self.manual_takeover_active}")
        print(f"FlowHold active: {self.flowhold_active}")
        self.print_local_position()

    def print_mode_mapping(self):
        try:
            modes = self.vehicle._master.mode_mapping()
        except Exception as exc:
            print(f"Could not read mode mapping: {exc}")
            return

        print("Available Pixhawk mode mapping:")
        for mode_name in sorted(modes):
            print(f"  {mode_name}: {modes[mode_name]}")

    def command_available(self):
        readable, _, _ = select.select([sys.stdin], [], [], 0)
        return bool(readable)

    def read_command(self):
        if not self.command_available():
            return None
        return sys.stdin.readline().strip().lower()

    def set_manual_hover(self):
        self.manual_roll_deg = 0.0
        self.manual_pitch_deg = 0.0
        print("Command: hover/level")

    def handle_move_command(self, command):
        if command == "w":
            self.manual_roll_deg = 0.0
            self.manual_pitch_deg = -MANUAL_TILT_DEG
            print("Command: forward")
            return True
        elif command == "s":
            self.manual_roll_deg = 0.0
            self.manual_pitch_deg = MANUAL_TILT_DEG
            print("Command: backward")
            return True
        elif command == "a":
            self.manual_roll_deg = -MANUAL_TILT_DEG
            self.manual_pitch_deg = 0.0
            print("Command: left")
            return True
        elif command == "d":
            self.manual_roll_deg = MANUAL_TILT_DEG
            self.manual_pitch_deg = 0.0
            print("Command: right")
            return True
        elif command in ("h", "n"):
            self.set_manual_hover()
            return True

        return False

    def print_help(self):
        print("\nCommands:")
        print(f"  takeoff  - arm, enter GUIDED_NOGPS, take off, and hover at {TARGET_HEIGHT_M:.1f} m")
        print("  flowhold - switch to FlowHold after takeoff, throttle must be near mid-stick")
        print("  land     - switch to LAND and descend")
        print("  stop     - EMERGENCY: cut thrust and force-disarm")
        print("  kill     - same as stop")
        print("  w/a/s/d  - move forward/left/back/right while hovering")
        print("  f0.5/f 0.5 or f1/f 1 - forward distance move")
        print("  b0.5/b 0.5 or b1/b 1 - back distance move")
        print("  l0.5/l 0.5 or l1/l 1 - left distance move")
        print("  r0.5/r 0.5 or r1/r 1 - right distance move")
        print("  auto0.5/auto 0.5 - FlowHold square test: f0.5 -> r0.5 -> b0.5 -> l0.5")
        print("  auto1/auto 1/auto - FlowHold square test: f1 -> r1 -> b1 -> l1")
        print("  auto2/auto 2 - FlowHold square test: f2 -> r2 -> b2 -> l2")
        print("  vision_status / vs - print latest blue-pad target received from Jetson")
        print("  vision_align / va  - FlowHold lateral centering over blue pad, no descent")
        print("  vision_land / vl   - center over blue pad while you descend, switch LAND at ~0.5 m")
        print("  in FlowHold, distance commands use a smooth RC nudge, then FlowHold brakes")
        print("  h/n      - hover/neutral while keeping altitude")
        print("  RC right stick - manual roll/pitch assist while autonomous thrust continues")
        print("  RC throttle above autonomous thrust - switch to STABILIZE full manual")
        print("  lidar    - print LiDAR readings without arming")
        print("  pos      - print Pixhawk LOCAL_POSITION_NED estimate")
        print("  flow     - print local position, optical flow, and distance sensor data")
        print("  holdcheck - check if local XY is stable enough for distance movement")
        print("  modes    - print Pixhawk mode mapping")
        print("  status   - print current mode, armed state, height, battery")
        print("  help     - show commands")
        print("  exit     - close script only when drone is not flying\n")

    def run(self):
        self.connect_vehicle()
        self.print_help()

        while True:
            if self.is_hovering:
                command = self.read_command()
                auto_distance_m = self.parse_auto_command(command)

                try:
                    if command in ("land", "l"):
                        self.land()
                        print("Command prompt ready. Type takeoff, status, lidar, help, or exit.")
                    elif command in ("stop", "kill", "k"):
                        self.emergency_stop()
                        print("Emergency stop complete. Close the script and inspect the drone.")
                        break
                    elif command in ("status", "p"):
                        self.status()
                    elif command == "flowhold":
                        self.switch_to_flowhold()
                    elif command == "modes":
                        self.print_mode_mapping()
                    elif command == "lidar":
                        self.lidar_test(duration_s=8)
                    elif command == "pos":
                        self.print_local_position()
                    elif command == "flow":
                        self.flow_test(duration_s=5)
                    elif command == "holdcheck":
                        self.local_position_stability_check()
                    elif auto_distance_m is not None:
                        self.run_auto_path(auto_distance_m)
                    elif command in ("vision_status", "vs"):
                        self.print_vision_status()
                    elif command in ("vision_align", "va"):
                        self.run_vision_align()
                    elif command in ("vision_land", "vl"):
                        self.run_vision_align(land_at_final_height=True)
                    elif command in ("help", "?"):
                        self.print_help()
                    elif command:
                        if self.flowhold_active:
                            if command in ("h", "n"):
                                self.clear_flowhold_nudge_overrides()
                                self.set_manual_hover()
                            else:
                                distance_move = self.parse_distance_move(command)
                                if distance_move:
                                    direction, distance_m = distance_move
                                    self.flowhold_nudge_distance(direction, distance_m)
                                else:
                                    print("Unknown FlowHold command. Use f/b/l/r distance, n, land, stop, or status.")
                        else:
                            distance_move = self.parse_distance_move(command)
                            if distance_move:
                                direction, distance_m = distance_move
                                self.move_for_distance(direction, distance_m)
                            elif self.handle_move_command(command):
                                pass
                            else:
                                print(f"Unknown command while hovering: {command}")

                    if self.is_hovering:
                        if self.flowhold_active:
                            self.check_manual_takeover()
                        else:
                            self.control_step(self.manual_roll_deg, self.manual_pitch_deg)
                        time.sleep(CONTROL_DT_S)
                except ManualTakeover as exc:
                    self.activate_manual_takeover(str(exc))
                    print("After manual landing/disarm, type status or exit.")

            else:
                command = input("mission> ").strip().lower()
                auto_distance_m = self.parse_auto_command(command)

                if command in ("takeoff", "t"):
                    if self.manual_takeover_active:
                        print("Manual takeover is active. Restart the script before another autonomous takeoff.")
                        continue

                    try:
                        self.reset_control_state()
                        self.preflight_lidar_check()
                        self.arm()
                        self.capture_rc_baseline()
                        self.prepare_guided_nogps()
                        self.start_time = time.time()
                        self.takeoff()
                        self.set_manual_hover()
                        print(f"Hovering at {TARGET_HEIGHT_M:.1f} m. Type w/a/s/d, h, land, stop, status, or help.")
                    except MissionAbort as exc:
                        self.is_hovering = False
                        print(f"TAKEOFF FAILED: {exc}")
                        if self.is_armed():
                            print("Vehicle is armed after failed takeoff. Landing now.")
                            self.backup_land()
                        print("Fix the issue, then type takeoff again, or type status/lidar/help/exit.")
                    except ManualTakeover as exc:
                        self.activate_manual_takeover(str(exc))
                        print("After manual landing/disarm, type status or exit.")
                elif command in ("land", "l"):
                    if self.is_armed():
                        try:
                            self.land()
                        except MissionAbort as exc:
                            print(f"LAND FAILED: {exc}")
                    else:
                        print("Drone is not armed.")
                elif command in ("stop", "kill", "k"):
                    if self.is_armed():
                        self.emergency_stop()
                    print("Emergency stop command complete.")
                    break
                elif command in ("status", "s"):
                    self.status()
                elif command == "flowhold":
                    self.switch_to_flowhold()
                elif command == "modes":
                    self.print_mode_mapping()
                elif command == "lidar":
                    self.lidar_test(duration_s=8)
                elif command == "pos":
                    self.print_local_position()
                elif command == "flow":
                    self.flow_test(duration_s=5)
                elif command == "holdcheck":
                    self.local_position_stability_check()
                elif auto_distance_m is not None:
                    print("Auto path needs the drone flying in FlowHold. Use takeoff, then flowhold first.")
                elif command in ("vision_status", "vs"):
                    self.print_vision_status()
                elif command in ("vision_align", "va"):
                    print("vision_align needs the drone flying in FlowHold. Use takeoff, then flowhold first.")
                elif command in ("vision_land", "vl"):
                    print("vision_land needs the drone flying in FlowHold. Use takeoff, then flowhold first.")
                elif command in ("help", "h"):
                    self.print_help()
                elif command in ("exit", "quit", "q"):
                    if self.is_armed():
                        print("Drone is armed. Use land or stop before exit.")
                    else:
                        break
                elif command == "":
                    continue
                else:
                    print(f"Unknown command: {command}")


def likely_serial_ports():
    patterns = [
        "/dev/ttyACM*",
        "/dev/ttyUSB*",
        "/dev/serial/by-id/*",
        "/dev/cu.usbmodem*",
        "/dev/tty.usbmodem*",
        "/dev/cu.usbserial*",
        "/dev/tty.usbserial*",
    ]

    ports = []
    for pattern in patterns:
        ports.extend(glob.glob(pattern))

    return sorted(set(ports))


def resolve_connection_string(requested):
    if requested:
        return requested

    env_connection = os.getenv("PIXHAWK_CONNECTION")
    if env_connection:
        return env_connection

    print(f"Using default UDP connection: {DEFAULT_CONNECTION_STRING}")
    print("Use --connect if you want to provide a different port manually.")
    return DEFAULT_CONNECTION_STRING


def parse_args():
    parser = argparse.ArgumentParser(description="Takeoff, hover at 1 m, land, or emergency-stop a Pixhawk drone.")
    parser.add_argument(
        "--connect",
        default=None,
        help="Pixhawk connection string, e.g. udp:127.0.0.1:14552, /dev/ttyACM0, or /dev/cu.usbmodem1101",
    )
    parser.add_argument(
        "--vio-url",
        default=None,
        help="Phone VIO dashboard base URL, e.g. http://192.168.1.25:8000",
    )
    parser.add_argument(
        "--vio-frame",
        choices=("NED", "ENU", "PHONE_BODY"),
        default=None,
        help="Phone VIO frame: NED, ENU, or PHONE_BODY for the verified phone mounting axes",
    )
    parser.add_argument(
        "--vio-yaw-offset-deg",
        type=float,
        default=None,
        help="Required for NED/ENU: clockwise rotation from converted phone axes into NED axes",
    )
    args = parser.parse_args()
    if bool(args.vio_url) != bool(args.vio_frame):
        parser.error("--vio-url and --vio-frame must be supplied together")
    if args.vio_url and args.vio_frame in ("NED", "ENU") and args.vio_yaw_offset_deg is None:
        parser.error("--vio-yaw-offset-deg is required with NED/ENU; use 0 only if axes are aligned")
    if args.vio_frame == "PHONE_BODY" and args.vio_yaw_offset_deg is not None:
        parser.error("--vio-yaw-offset-deg is not used with PHONE_BODY")
    return args


def main():
    args = parse_args()
    connection_string = resolve_connection_string(args.connect)
    mission = DroneMission(
        connection_string,
        vio_url=args.vio_url,
        vio_frame=args.vio_frame,
        vio_yaw_offset_deg=args.vio_yaw_offset_deg or 0.0,
    )

    try:
        mission.run()
    except KeyboardInterrupt:
        print("\nKeyboard stop requested")
        if mission.vehicle is not None and mission.is_armed():
            mission.backup_land()
    except MissionAbort as exc:
        print(f"\nMISSION ABORT: {exc}")
        if mission.vehicle is not None and mission.is_armed():
            mission.backup_land()
    except Exception as exc:
        print(f"\nUNEXPECTED SCRIPT ERROR: {exc}")
        if mission.vehicle is not None and mission.is_armed():
            print("Vehicle is armed. Running backup landing for safety.")
            mission.backup_land()
        raise
    finally:
        if mission.vio_stream is not None:
            mission.vio_stream.stop()
        if mission.vehicle is not None:
            try:
                mission.vehicle.close()
            except Exception:
                pass
        print("Mission script finished")


if __name__ == "__main__":
    main()
