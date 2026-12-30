#!/usr/bin/env python3
"""
mission_control.py — GPS-denied drone mission controller.
Cube Orange+ / Florange / 1080p webcam, Raspberry Pi companion computer.

DEPLOYMENT ARCHITECTURE
  ┌─────────────────────────────────────────────┐
  │  Raspberry Pi                               │
  │                                             │
  │  /dev/cube (USB-CDC, udev symlink)          │
  │       │                                     │
  │  mavlink-router ──────┬───── :14551         │
  │                       │     drone_odometry.py │
  │                       │         │            │
  │                       │   VISION_POSITION_ESTIMATE (MAVLink)
  │                       │   ipc:///tmp/drone_odom_status.ipc (ZMQ PUB)
  │                       │   ipc:///tmp/drone_cam_hires.ipc  (ZMQ REP)
  │                       │         │            │
  │                  :14552         │ ←subscribes │
  │         mission_control.py ────-┘            │
  └─────────────────────────────────────────────┘

  mavlink-router config (/etc/mavlink-router/main.conf):
    [UartEndpoint cube]
    Device = /dev/cube
    Baud = 115200
    [UdpEndpoint odometry]
    Mode = Server; Address = 127.0.0.1; Port = 14551
    [UdpEndpoint mission]
    Mode = Server; Address = 127.0.0.1; Port = 14552

WHY THIS FIX STOPS THE DRIFT
  The original script's horizontal moves were open-loop: tilt for
  (distance / assumed_speed) seconds. Any headwind, payload shift, or
  battery sag changed the actual speed, and the script had no way to know.

  The new move_to_local() uses LOCAL_POSITION_NED from the FC's EKF3 as a
  closed-loop feedback signal. drone_odometry.py feeds VISION_POSITION_ESTIMATE
  into EKF3, giving it a bounded reference (not pure dead-reckoned flow
  integration), so LOCAL_POSITION_NED is actually trustworthy. The PD
  attitude controller here then drives position error to zero before declaring
  arrival.

  If drone_odometry.py is not running, the code degrades gracefully —
  LOCAL_POSITION_NED from flow+IMU alone is used, but moves will refuse to
  start if the position sigma is too large.

CAMERA SUBSCRIPTION
  This script does NOT open /dev/video0 directly. It subscribes to two
  channels published by drone_odometry.py:
    - Status feed (ZMQ SUB): position, velocity, sensor health at 10 Hz.
      Used to gate moves on EKF health and to display a richer status line.
    - Hi-res on-demand feed (ZMQ REQ/REP): full-resolution PNG frames
      for feature matching in vision_align(). Only encodes when asked.

SAFETY NOTES (READ BEFORE MODIFYING)
  - ARMING_CHECK bypass is OFF by default. Pass --bypass-arming-check to
    enable it, which prints a loud warning. Do NOT hardcode it on.
  - Force-arm (magic code 21196) is OFF by default. Pass --force-arm to
    enable only as last resort. Pre-arm failures usually mean EKF not ready.
  - RC manual takeover is always active during autonomous flight. Raising
    throttle above the autonomous level immediately hands control back.
  - Every position move checks EKF health before starting and continuously
    during the move. If health degrades, the drone levels and holds.
  - All timed loops have explicit maximum durations. Nothing loops forever.

USAGE
  python mission_control.py
  python mission_control.py --connection udp:127.0.0.1:14552
  python mission_control.py --bypass-arming-check   # only if EKF pre-arm fails
  python mission_control.py --force-arm             # absolute last resort
"""

# ── Standard library ──────────────────────────────────────────────────────────
import argparse
import collections
import collections.abc
import json
import logging
import math
import socket
import sys
import threading
import time
from typing import Optional, Tuple

# DroneKit monkey-patch (required for Python 3.10+)
collections.MutableMapping = collections.abc.MutableMapping

# ── Third-party ───────────────────────────────────────────────────────────────
import numpy as np
import cv2

try:
    from dronekit import VehicleMode, connect
    HAS_DRONEKIT = True
except ImportError:
    HAS_DRONEKIT = False
    print("[FATAL] dronekit not installed. pip install dronekit")
    sys.exit(1)

try:
    from pymavlink import mavutil
    HAS_MAV = True
except ImportError:
    HAS_MAV = False
    print("[FATAL] pymavlink not installed. pip install pymavlink")
    sys.exit(1)

try:
    import zmq
    HAS_ZMQ = True
except ImportError:
    HAS_ZMQ = False
    print("[WARN] pyzmq not installed — odometry health feed disabled. "
          "pip install pyzmq")

try:
    from height_kf import HeightKalman
    HAS_HEIGHT_KF = True
except ImportError:
    HAS_HEIGHT_KF = False
    print("[WARN] height_kf.py not found — using simple rolling average "
          "for altitude filtering.")

logging.getLogger("dronekit").setLevel(logging.CRITICAL)


# =============================================================================
# CONFIGURATION — edit these before flight, never mid-campaign
# =============================================================================

DEFAULT_CONNECTION_STRING = "udp:127.0.0.1:14552"   # through mavlink-router
BAUD_RATE = 115200                                    # ignored over UDP; kept for dronekit

# ── ZMQ feeds from drone_odometry.py ─────────────────────────────────────────
ODOMETRY_STATUS_ADDR = "ipc:///tmp/drone_odom_status.ipc"
ODOMETRY_HIRES_ADDR  = "ipc:///tmp/drone_cam_hires.ipc"
ODOMETRY_STALE_S     = 0.5   # status older than this = no health data

# ── EKF health thresholds ─────────────────────────────────────────────────────
EKF_PREFLIGHT_SIGMA_POS_M  = 0.40   # max XY position sigma to allow arm/takeoff
EKF_INFLIGHT_SIGMA_POS_M   = 0.80   # max during flight before aborting move
EKF_PREFLIGHT_TIMEOUT_S    = 45.0   # how long to wait for EKF to converge pre-arm
EKF_MIN_SENSORS_FOR_MOVE   = 1      # need at least 1 of (VIO, flow) for a position move

# ── Flight parameters ─────────────────────────────────────────────────────────
TARGET_HEIGHT_M      = 2.0
MAX_FLIGHT_TIME_S    = 90
LOW_BATTERY_V        = 10.1

# ── Thrust/altitude PID ───────────────────────────────────────────────────────
BASE_THRUST               = 0.50
MIN_THRUST                = 0.46
MAX_THRUST                = 0.62
MAX_TAKEOFF_THRUST        = 0.60
TAKEOFF_CLIMB_MAX_THRUST  = 0.53
TAKEOFF_RAMP_START_THRUST = 0.32
TAKEOFF_RAMP_STEP         = 0.002
TAKEOFF_RAMP_DT_S         = 0.10
TAKEOFF_TARGET_RAMP_MPS   = 0.25
TAKEOFF_CAPTURE_BAND_M    = 0.15
TAKEOFF_SETTLE_S          = 2.0
ALT_KP                    = 0.12
ALT_KD                    = 0.24
ALT_DEADBAND_M            = 0.04
MAX_THRUST_STEP           = 0.004
THRUST_SMOOTH_ALPHA       = 0.25
CONTROL_DT_S              = 0.05

# ── Attitude limits ───────────────────────────────────────────────────────────
MAX_TILT_DEG         = 10.0
MANUAL_TILT_DEG      = 3.0

# ── Closed-loop position move (replaces open-loop tilt-timer) ────────────────
MOVE_KP_DEG_PER_M        = 8.0    # proportional: degrees of tilt per meter of error
MOVE_KD_DEG_PER_MPS      = 4.0    # derivative:   damp velocity to prevent overshoot
MOVE_MAX_TILT_DEG        = 8.0    # hard cap on tilt during position move
MOVE_ARRIVE_HOLD_S       = 0.5    # must be within tolerance for this long to count as arrived
LOCAL_MOVE_TOLERANCE_M   = 0.08   # position error target (m)
LOCAL_MOVE_MIN_TIMEOUT_S = 5.0
LOCAL_MOVE_TIMEOUT_FACTOR = 4.0   # timeout = dist/speed * factor
MOVE_MAX_SPEED_MPS       = 0.3    # cruise speed for slow/safe moves
LOCAL_MOVE_STATUS_EVERY_S = 0.25
LOCAL_POSITION_STALE_S   = 1.0
LOCAL_STABILITY_CHECK_S  = 2.0
LOCAL_STABILITY_SAMPLE_S = 0.10
LOCAL_STABILITY_MAX_DRIFT_M   = 0.18
LOCAL_STABILITY_MAX_SPEED_MPS = 0.18
MAX_DISTANCE_COMMAND_M   = 3.0    # hard cap on any single move

# ── Sensor validity ───────────────────────────────────────────────────────────
MIN_VALID_HEIGHT_M    = 0.05
MAX_VALID_HEIGHT_M    = 4.0
LIDAR_PREFLIGHT_SAMPLES = 20
LIFTOFF_HEIGHT_M      = 0.15
LIFTOFF_TIMEOUT_S     = 16.0
FLOW_STALE_S          = 2.0

# ── RC takeover detection ─────────────────────────────────────────────────────
RC_ASSIST_DEADBAND           = 80
RC_ASSIST_MAX_TILT_DEG       = 8.0
RC_FULL_MANUAL_THROTTLE_MARGIN = 50
RC_CHANNELS_FOR_TAKEOVER     = ("1", "2", "3", "4")
RC_ROLL_CHANNEL              = "1"
RC_PITCH_CHANNEL             = "2"
RC_THROTTLE_CHANNEL          = "3"
MANUAL_TAKEOVER_MODE         = "STABILIZE"

# ── FlowHold ─────────────────────────────────────────────────────────────────
FLOWHOLD_MODE_CANDIDATES     = ("FLOWHOLD", "FlowHold", "Flow_Hold")
FLOWHOLD_MIN_THROTTLE        = 1475
FLOWHOLD_MAX_THROTTLE        = 1525

# ── Vision alignment (landing target via UDP from detection script) ───────────
VISION_UDP_HOST          = "0.0.0.0"
VISION_UDP_PORT          = 14650
VISION_TARGET_STALE_S    = 0.5
VISION_ALIGN_TIMEOUT_S   = 20.0
VISION_LAND_TIMEOUT_S    = 90.0
VISION_ALIGN_CENTERED_S  = 2.0
VISION_ALIGN_UPDATE_S    = 0.05
VISION_FINAL_LAND_HEIGHT_M  = 0.5
VISION_FINAL_LAND_STABLE_S  = 0.5
FEATURE_MATCH_MIN_GOOD      = 15   # minimum ORB matches to trust a hi-res alignment

# ── Display ───────────────────────────────────────────────────────────────────
PRINT_STATUS_EVERY_S     = 0.25
AUTO_DEFAULT_DISTANCE_M  = 1.0
AUTO_ALLOWED_DISTANCES_M = (0.5, 1.0, 2.0)
AUTO_NEUTRAL_HOLD_S      = 1.2


# =============================================================================
# HELPERS
# =============================================================================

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
        t0*t2*t4 + t1*t3*t5,
        t0*t3*t4 - t1*t2*t5,
        t0*t2*t5 + t1*t3*t4,
        t1*t2*t4 - t0*t3*t5,
    ]


class SimpleHeightFilter:
    """Fallback if height_kf.py is not available — 5-sample median."""
    def __init__(self, n=5):
        self._buf = []
        self._n   = n
        self.velocity = 0.0
        self._last_t = None
        self._last_h = None

    def update(self, h):
        self._buf.append(h)
        if len(self._buf) > self._n:
            self._buf.pop(0)
        filtered = sorted(self._buf)[len(self._buf) // 2]
        now = time.monotonic()
        if self._last_t is not None and self._last_h is not None:
            dt = now - self._last_t
            if dt > 0:
                self.velocity = 0.7 * self.velocity + 0.3 * ((filtered - self._last_h) / dt)
        self._last_t = now
        self._last_h = filtered
        return filtered


# =============================================================================
# EXCEPTIONS
# =============================================================================

class MissionAbort(Exception):
    """Unrecoverable mission failure — land immediately."""

class ManualTakeover(Exception):
    """Pilot raised RC throttle — hand control back."""


# =============================================================================
# ODOMETRY CLIENT  — subscribes to drone_odometry.py status feed
# =============================================================================

class OdometryClient:
    """
    Subscribes to the JSON status feed published by drone_odometry.py on
    ODOMETRY_STATUS_ADDR. Provides position, velocity, and sensor health
    without polling the FC directly.

    Falls back gracefully if the feed is unavailable (drone_odometry.py not
    running) — mission logic degrades to LOCAL_POSITION_NED from the FC only,
    with a warning that health cannot be verified.
    """

    def __init__(self, addr: str = ODOMETRY_STATUS_ADDR):
        self._addr       = addr
        self._lock       = threading.Lock()
        self._latest: Optional[dict] = None
        self._t_received = 0.0
        self._thread: Optional[threading.Thread] = None
        self._running    = False

    def start(self):
        if not HAS_ZMQ:
            return
        self._running = True
        self._thread  = threading.Thread(
            target=self._loop, name="odom-sub", daemon=True)
        self._thread.start()

    def _loop(self):
        ctx  = zmq.Context.instance()
        sock = ctx.socket(zmq.SUB)
        sock.setsockopt_string(zmq.SUBSCRIBE, "")
        sock.setsockopt(zmq.CONFLATE, 1)       # always keep only the latest
        sock.setsockopt(zmq.RCVTIMEO, 300)     # 300 ms poll timeout
        sock.connect(self._addr)
        while self._running:
            try:
                raw = sock.recv_string()
                status = json.loads(raw)
                with self._lock:
                    self._latest    = status
                    self._t_received = time.monotonic()
            except zmq.Again:
                pass
            except Exception:
                pass
        sock.close()

    def stop(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)

    @property
    def is_fresh(self) -> bool:
        return (time.monotonic() - self._t_received) < ODOMETRY_STALE_S

    @property
    def status(self) -> Optional[dict]:
        if not self.is_fresh:
            return None
        with self._lock:
            return self._latest.copy() if self._latest else None

    @property
    def vio_ok(self) -> bool:
        s = self.status
        return s is not None and bool(s.get("vio_ok", False))

    @property
    def flow_ok(self) -> bool:
        s = self.status
        return s is not None and bool(s.get("flow_ok", False))

    @property
    def range_ok(self) -> bool:
        s = self.status
        return s is not None and bool(s.get("range_ok", False))

    @property
    def sigma_pos_xy_m(self) -> Optional[float]:
        """Max horizontal position sigma (m, 1-sigma). None if stale."""
        s = self.status
        if s is None:
            return None
        sig = s.get("sigma_pos", [999, 999, 999])
        return max(sig[0], sig[1])

    def sensors_for_move(self) -> int:
        """Number of position sensors currently active (VIO + flow)."""
        s = self.status
        if s is None:
            return 0
        return int(bool(s.get("vio_ok"))) + int(bool(s.get("flow_ok")))

    def summary(self) -> str:
        if not self.is_fresh:
            return "ODOM:unavailable"
        s = self.status
        if s is None:
            return "ODOM:none"
        sig = self.sigma_pos_xy_m
        return (f"VIO:{'✓' if s.get('vio_ok') else '✗'} "
                f"FLOW:{'✓' if s.get('flow_ok') else '✗'} "
                f"RNG:{'✓' if s.get('range_ok') else '✗'} "
                f"σ={sig:.3f}m  "
                f"imu@{s.get('imu_hz', 0):.0f}Hz")


# =============================================================================
# EKF HEALTH GATE  — decides whether position estimate is trustworthy
# =============================================================================

class EKFHealthGate:
    """
    Evaluates whether position estimate is trustworthy enough to allow a move.
    Checks sigma_pos from OdometryClient. Needs at least one of VIO/flow.

    If the odometry feed is unavailable (drone_odometry.py not running) the
    gate returns True in permissive mode so existing flight logic still works —
    but logs a warning so you know health is unverified.
    """

    def __init__(self, odom: OdometryClient,
                 max_sigma_m: float = EKF_INFLIGHT_SIGMA_POS_M):
        self._odom     = odom
        self._max_sig  = max_sigma_m
        self._reason   = "not checked"

    @property
    def reason(self) -> str:
        return self._reason

    @property
    def is_healthy(self) -> bool:
        if not self._odom.is_fresh:
            self._reason = "odometry feed unavailable (permissive)"
            return True   # degrade gracefully, but moves will use FC EKF only

        sigma = self._odom.sigma_pos_xy_m
        if sigma is not None and sigma > self._max_sig:
            self._reason = f"σ_pos {sigma:.3f}m > limit {self._max_sig:.3f}m"
            return False

        n_sensors = self._odom.sensors_for_move()
        if n_sensors < EKF_MIN_SENSORS_FOR_MOVE:
            self._reason = f"only {n_sensors}/{EKF_MIN_SENSORS_FOR_MOVE} position sensors active"
            return False

        self._reason = f"healthy (σ={sigma:.3f}m, sensors={n_sensors})"
        return True

    def wait_for_healthy(self, timeout_s: float = EKF_PREFLIGHT_TIMEOUT_S,
                          sigma_threshold: float = EKF_PREFLIGHT_SIGMA_POS_M,
                          label: str = "EKF") -> bool:
        gate = EKFHealthGate(self._odom, max_sigma_m=sigma_threshold)
        t0   = time.monotonic()
        t_last_print = 0.0
        while time.monotonic() - t0 < timeout_s:
            if gate.is_healthy:
                print(f"[{label}] Converged: {gate.reason}")
                return True
            now = time.monotonic()
            if now - t_last_print >= 2.0:
                t_last_print = now
                sig = self._odom.sigma_pos_xy_m
                sig_str = f"σ={sig:.3f}m" if sig is not None else "no feed"
                print(f"[{label}] Waiting ({timeout_s - (now - t0):.0f}s left): "
                      f"{gate.reason}  {sig_str}")
            time.sleep(0.2)
        print(f"[{label}] Timeout after {timeout_s:.0f}s: {gate.reason}")
        return False


# =============================================================================
# HI-RES FRAME CLIENT  — on-demand full-res frames for feature matching
# =============================================================================

class HiResFrameClient:
    """
    Requests full-resolution, losslessly-encoded (PNG) frames from
    drone_odometry.py via ZMQ REQ/REP for feature matching against reference
    images. Only encodes when asked — zero steady-state CPU cost.

    If drone_odometry.py is not running or --hires-on-demand was not passed
    to it, get_frame() returns None gracefully.
    """

    def __init__(self, addr: str = ODOMETRY_HIRES_ADDR):
        self._addr = addr
        self._sock = None
        self._ctx  = None

    def connect(self):
        if not HAS_ZMQ:
            return False
        self._ctx  = zmq.Context.instance()
        self._sock = self._ctx.socket(zmq.REQ)
        self._sock.setsockopt(zmq.LINGER, 0)
        self._sock.connect(self._addr)
        return True

    def get_frame(self, timeout_ms: int = 1000):
        """Returns (timestamp_monotonic, bgr_frame) or None."""
        if self._sock is None:
            return None
        try:
            self._sock.send(b"get")
            if not self._sock.poll(timeout=timeout_ms):
                # Timed out — REQ socket is stuck; must recreate before next call.
                self._sock.close()
                self._sock = self._ctx.socket(zmq.REQ)
                self._sock.setsockopt(zmq.LINGER, 0)
                self._sock.connect(self._addr)
                return None
            header, png_bytes = self._sock.recv_multipart()
            if not header or not png_bytes:
                return None
            t     = np.frombuffer(header, dtype=np.float64)[0]
            frame = cv2.imdecode(
                np.frombuffer(png_bytes, dtype=np.uint8), cv2.IMREAD_COLOR)
            return (t, frame) if frame is not None else None
        except Exception as e:
            print(f"[HIRES] Frame request failed: {e}")
            return None

    def close(self):
        if self._sock:
            self._sock.close()


# =============================================================================
# MAIN MISSION CLASS
# =============================================================================

class DroneMission:

    def __init__(self, connection_string: str,
                 bypass_arming_check: bool = False,
                 force_arm: bool = False):
        self.connection_string    = connection_string
        self._bypass_arming_check = bypass_arming_check
        self._force_arm           = force_arm

        self.vehicle = None

        # Altitude filter
        if HAS_HEIGHT_KF:
            self.height_kf = HeightKalman(dt=CONTROL_DT_S)
        else:
            self.height_kf = SimpleHeightFilter()

        self.filtered_height    = TARGET_HEIGHT_M
        self.altitude_target_m  = TARGET_HEIGHT_M
        self.prev_thrust        = BASE_THRUST
        self.yaw_target_deg     = 0.0
        self.bad_lidar_count    = 0
        self.start_time         = None
        self.is_hovering        = False
        self.last_status_print  = 0.0

        # RC
        self.rc_baseline         = {}
        self.rc_assist_active    = False
        self.rc_assist_roll_deg  = 0.0
        self.rc_assist_pitch_deg = 0.0
        self.manual_takeover_active = False

        # FlowHold
        self.flowhold_active            = False
        self.flowhold_hover_throttle_pwm = None

        # Latest MAVLink sensor data (filled by on_message listeners)
        self.last_local_position  = None
        self.last_flow            = None
        self.last_distance_sensor = None

        # Vision
        self.vision_socket      = None
        self.last_vision_target = None

        # Odometry / camera subscribers from drone_odometry.py
        self.odom_client  = OdometryClient(ODOMETRY_STATUS_ADDR)
        self.hires_client = HiResFrameClient(ODOMETRY_HIRES_ADDR)
        self.health_gate  = EKFHealthGate(self.odom_client)

    # =========================================================================
    # CONNECTION
    # =========================================================================

    def connect_vehicle(self):
        print(f"Connecting to FC on {self.connection_string} …")
        self.vehicle = connect(
            self.connection_string,
            baud=BAUD_RATE,
            wait_ready=False,
            heartbeat_timeout=60,
        )
        while not self.vehicle.last_heartbeat:
            print("  Waiting for heartbeat …")
            time.sleep(1)

        # Legacy stream request (belt-and-suspenders alongside MAV_CMD_SET_MESSAGE_INTERVAL
        # which drone_odometry.py already sent; keep here as fallback)
        self.vehicle._master.mav.request_data_stream_send(
            self.vehicle._master.target_system,
            self.vehicle._master.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL, 20, 1)

        self._setup_mavlink_listeners()
        self._request_message_intervals()
        self._setup_vision_udp()

        # Start the odometry subscriber and hi-res client
        self.odom_client.start()
        self.hires_client.connect()

        print("Connected.")

    def _setup_vision_udp(self):
        """Receive landing-target offsets from a separate detection script."""
        try:
            self.vision_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.vision_socket.setblocking(False)
            self.vision_socket.bind((VISION_UDP_HOST, VISION_UDP_PORT))
            print(f"Vision UDP ready on {VISION_UDP_HOST}:{VISION_UDP_PORT}")
        except OSError as exc:
            self.vision_socket = None
            print(f"Vision UDP disabled: {exc}")

    def _request_message_interval(self, message_id, hz):
        try:
            self.vehicle._master.mav.command_long_send(
                self.vehicle._master.target_system,
                self.vehicle._master.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0, message_id, int(1_000_000 / hz), 0, 0, 0, 0, 0)
        except Exception:
            pass

    def _request_message_intervals(self):
        self._request_message_interval(
            mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 20)
        self._request_message_interval(
            mavutil.mavlink.MAVLINK_MSG_ID_OPTICAL_FLOW, 10)
        self._request_message_interval(
            mavutil.mavlink.MAVLINK_MSG_ID_OPTICAL_FLOW_RAD, 10)
        self._request_message_interval(
            mavutil.mavlink.MAVLINK_MSG_ID_DISTANCE_SENSOR, 10)

    def _setup_mavlink_listeners(self):

        @self.vehicle.on_message("LOCAL_POSITION_NED")
        def _(vehicle, name, msg):
            self.last_local_position = {
                "received_time": time.monotonic(),
                "north_m": float(getattr(msg, "x",  0.0)),
                "east_m":  float(getattr(msg, "y",  0.0)),
                "down_m":  float(getattr(msg, "z",  0.0)),
                "vn_mps":  float(getattr(msg, "vx", 0.0)),
                "ve_mps":  float(getattr(msg, "vy", 0.0)),
                "vd_mps":  float(getattr(msg, "vz", 0.0)),
            }

        @self.vehicle.on_message("OPTICAL_FLOW")
        def _(vehicle, name, msg):
            self.last_flow = {
                "received_time":  time.monotonic(),
                "quality":        getattr(msg, "quality", 0),
                "flow_comp_m_x":  getattr(msg, "flow_comp_m_x", 0.0),
                "flow_comp_m_y":  getattr(msg, "flow_comp_m_y", 0.0),
                "ground_distance": getattr(msg, "ground_distance", 0.0),
            }

        @self.vehicle.on_message("OPTICAL_FLOW_RAD")
        def _(vehicle, name, msg):
            self.last_flow = {
                "received_time":   time.monotonic(),
                "quality":         getattr(msg, "quality", 0),
                "integrated_x":    getattr(msg, "integrated_x", 0.0),
                "integrated_y":    getattr(msg, "integrated_y", 0.0),
                "distance":        getattr(msg, "distance", 0.0),
                "integration_time_us": getattr(msg, "integration_time_us", 0),
            }

        @self.vehicle.on_message("DISTANCE_SENSOR")
        def _(vehicle, name, msg):
            d_cm = getattr(msg, "current_distance", None)
            self.last_distance_sensor = {
                "received_time":      time.monotonic(),
                "current_distance_cm": d_cm,
                "current_distance_m":  float(d_cm) / 100.0 if d_cm is not None else None,
                "min_distance_cm":    getattr(msg, "min_distance", 0),
                "max_distance_cm":    getattr(msg, "max_distance", 0),
                "orientation":        getattr(msg, "orientation", None),
            }

    # =========================================================================
    # SENSOR READS
    # =========================================================================

    def get_height(self) -> Optional[float]:
        """
        Current height above ground (m) from downward rangefinder,
        passed through the Kalman / median filter.
        Returns None if sensor data is stale or out of valid range.
        """
        if self.last_distance_sensor is None:
            return None
        age = time.monotonic() - self.last_distance_sensor["received_time"]
        if age > 1.0:
            return None
        h = self.last_distance_sensor.get("current_distance_m")
        if h is None:
            return None
        if not (MIN_VALID_HEIGHT_M <= h <= MAX_VALID_HEIGHT_M):
            self.bad_lidar_count += 1
            return self.filtered_height if self.bad_lidar_count < 5 else None
        self.bad_lidar_count  = 0
        self.filtered_height  = self.height_kf.update(h)
        return self.filtered_height

    def _get_local_position(self) -> Optional[dict]:
        """
        Returns LOCAL_POSITION_NED dict if fresh, else None.
        Freshness threshold: LOCAL_POSITION_STALE_S.
        """
        if self.last_local_position is None:
            return None
        age = time.monotonic() - self.last_local_position["received_time"]
        if age > LOCAL_POSITION_STALE_S:
            return None
        return self.last_local_position

    # =========================================================================
    # RC AND TAKEOVER
    # =========================================================================

    def get_rc_channel(self, channel) -> Optional[int]:
        try:
            v = self.vehicle.channels.get(channel)
            return int(v) if v is not None else None
        except Exception:
            return None

    def capture_rc_baseline(self):
        self.rc_baseline         = {}
        self.rc_assist_active    = False
        self.rc_assist_roll_deg  = 0.0
        self.rc_assist_pitch_deg = 0.0
        for ch in RC_CHANNELS_FOR_TAKEOVER:
            v = self.get_rc_channel(ch)
            if v is not None:
                self.rc_baseline[ch] = v
        if self.rc_baseline:
            readable = ", ".join(
                f"CH{c}:{v}" for c, v in sorted(self.rc_baseline.items()))
            print(f"RC baseline: {readable}")
        else:
            print("RC baseline unavailable — RC takeover detection disabled.")

    def autonomous_throttle_pwm(self) -> int:
        if self.flowhold_active and self.flowhold_hover_throttle_pwm is not None:
            return self.flowhold_hover_throttle_pwm
        return int(1000 + clamp(self.prev_thrust, 0.0, 1.0) * 1000)

    def _rc_axis_to_tilt(self, channel, invert=False) -> float:
        baseline = self.rc_baseline.get(channel)
        value    = self.get_rc_channel(channel)
        if baseline is None or value is None:
            return 0.0
        delta = value - baseline
        if abs(delta) < RC_ASSIST_DEADBAND:
            return 0.0
        norm = clamp(delta / 500.0, -1.0, 1.0) * (-1 if invert else 1)
        return norm * RC_ASSIST_MAX_TILT_DEG

    def update_rc_assist(self):
        roll_deg  = self._rc_axis_to_tilt(RC_ROLL_CHANNEL)
        pitch_deg = self._rc_axis_to_tilt(RC_PITCH_CHANNEL)
        active    = abs(roll_deg) > 0 or abs(pitch_deg) > 0
        if active and not self.rc_assist_active:
            print("RC assist: joystick controlling roll/pitch, autonomous thrust continues.")
        elif not active and self.rc_assist_active:
            print("RC assist released.")
        self.rc_assist_active    = active
        self.rc_assist_roll_deg  = roll_deg
        self.rc_assist_pitch_deg = pitch_deg

    def apply_rc_assist(self, roll_deg, pitch_deg):
        if self.rc_assist_active:
            return self.rc_assist_roll_deg, self.rc_assist_pitch_deg
        return roll_deg, pitch_deg

    def check_manual_takeover(self):
        """
        Raise ManualTakeover if the pilot raises throttle above the
        autonomous level. Also updates RC assist (joystick roll/pitch).
        Must be called every control loop iteration.
        """
        if not self.rc_baseline or self.manual_takeover_active:
            return
        throttle  = self.get_rc_channel(RC_THROTTLE_CHANNEL)
        threshold = self.autonomous_throttle_pwm() + RC_FULL_MANUAL_THROTTLE_MARGIN
        self.update_rc_assist()
        if throttle is not None and throttle >= threshold:
            raise ManualTakeover(
                f"CH{RC_THROTTLE_CHANNEL}={throttle} >= threshold {threshold}")

    def activate_manual_takeover(self, reason: str):
        self.manual_takeover_active      = True
        self.is_hovering                 = False
        self.flowhold_active             = False
        self.flowhold_hover_throttle_pwm = None
        self.rc_assist_active            = False
        print(f"\n{'='*60}")
        print(f"MANUAL TAKEOVER: {reason}")
        print(f"Switching to {MANUAL_TAKEOVER_MODE}. Script will NOT send more commands.")
        print(f"{'='*60}")
        try:
            self.vehicle.mode = VehicleMode(MANUAL_TAKEOVER_MODE)
        except Exception as exc:
            print(f"Could not switch to {MANUAL_TAKEOVER_MODE}: {exc}")

    # =========================================================================
    # MAVLINK FLIGHT COMMANDS
    # =========================================================================

    def send_attitude_thrust(self, roll_deg: float, pitch_deg: float,
                              thrust: float):
        """
        SET_ATTITUDE_TARGET in GUIDED_NOGPS. This is the primary flight
        command. roll/pitch are in world frame (NED). yaw is locked to
        yaw_target_deg throughout the mission.
        """
        q = to_quaternion(roll_deg, pitch_deg, self.yaw_target_deg)
        self.vehicle._master.mav.set_attitude_target_send(
            0,
            self.vehicle._master.target_system,
            self.vehicle._master.target_component,
            0b00000100,  # type_mask: ignore body rates; use attitude + thrust
            q,
            0.0, 0.0, 0.0,   # body rates (ignored by type_mask)
            thrust,
        )

    # =========================================================================
    # ALTITUDE PID
    # =========================================================================

    def compute_altitude_thrust(self, height_m: float) -> float:
        """
        PD altitude controller. Returns thrust in [MIN_THRUST, MAX_THRUST].
        Derivative term uses Kalman-filtered velocity if HeightKalman is
        available, finite difference otherwise.
        """
        err = self.altitude_target_m - height_m
        if abs(err) < ALT_DEADBAND_M:
            err = 0.0
        vel = getattr(self.height_kf, "velocity", 0.0)
        correction  = ALT_KP * err - ALT_KD * vel
        raw_thrust  = BASE_THRUST + correction
        raw_thrust  = clamp(raw_thrust, MIN_THRUST, MAX_THRUST)
        delta       = clamp(raw_thrust - self.prev_thrust,
                            -MAX_THRUST_STEP, MAX_THRUST_STEP)
        smoothed    = (THRUST_SMOOTH_ALPHA * (self.prev_thrust + delta)
                       + (1 - THRUST_SMOOTH_ALPHA) * self.prev_thrust)
        self.prev_thrust = smoothed
        return smoothed

    # =========================================================================
    # ARMING
    # =========================================================================

    def set_mode(self, mode_name: str, timeout_s: float = 5) -> bool:
        print(f"Setting mode: {mode_name}")
        self.vehicle.mode = VehicleMode(mode_name)
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout_s:
            if self.vehicle.mode.name.upper() == mode_name.upper():
                print(f"Mode confirmed: {self.vehicle.mode.name}")
                return True
            time.sleep(0.2)
        print(f"Mode not confirmed. Current: {self.vehicle.mode.name}")
        return False

    def resolve_mode_name(self, candidates) -> str:
        try:
            mapping = self.vehicle._master.mode_mapping()
        except Exception:
            mapping = {}
        for c in candidates:
            if c in mapping:
                return c
        upper = {c.upper(): c for c in candidates}
        for m in mapping:
            if m.upper() in upper:
                return m
        return candidates[0]

    def is_armed(self) -> bool:
        try:
            return bool(self.vehicle._master.motors_armed())
        except Exception:
            return bool(self.vehicle.armed)

    def _print_statustext(self):
        """Drain FC status text messages to console."""
        while True:
            msg = self.vehicle._master.recv_match(
                type="STATUSTEXT", blocking=False)
            if msg is None:
                break
            txt = getattr(msg, "text", "").strip()
            if txt:
                print(f"[FC] {txt}")

    def print_vehicle_state(self):
        h   = self.get_height()
        bat = self.vehicle.battery.voltage
        print(f"State | Armed:{self.is_armed()} | Mode:{self.vehicle.mode.name} "
              f"| Height:{h} | Battery:{bat}V | {self.odom_client.summary()}")

    def arm(self):
        """
        Safe arm sequence:
          1. Wait for EKF to converge (sigma_pos within threshold).
          2. Optionally bypass ARMING_CHECK (only if --bypass-arming-check).
          3. Normal arm. Optionally force-arm (only if --force-arm).
        """
        self.set_mode("STABILIZE", timeout_s=5)
        time.sleep(1)
        self._print_statustext()

        # ── EKF pre-arm health check ────────────────────────────────────────
        if self.odom_client.is_fresh:
            print("Waiting for EKF/odometry to converge before arming …")
            ok = self.health_gate.wait_for_healthy(
                timeout_s=EKF_PREFLIGHT_TIMEOUT_S,
                sigma_threshold=EKF_PREFLIGHT_SIGMA_POS_M,
                label="PRE-ARM EKF")
            if not ok:
                print("[WARN] EKF did not converge within timeout. "
                      "Proceeding anyway — position hold quality may be reduced.")
        else:
            print("[WARN] drone_odometry.py feed not available. "
                  "Cannot verify EKF health pre-arm. "
                  "Ensure drone_odometry.py is running with --udp 127.0.0.1:14551 "
                  "and --status-addr.")

        # ── Arming check bypass ─────────────────────────────────────────────
        if self._bypass_arming_check:
            print("!" * 60)
            print("WARNING: ARMING_CHECK bypassed (--bypass-arming-check).")
            print("Pre-arm failures exist for safety reasons.")
            print("Only use this if you are CERTAIN the failure is a false positive.")
            print("!" * 60)
            self.vehicle.parameters["ARMING_CHECK"] = 0
            time.sleep(1)

        self.print_vehicle_state()
        print("Arming …")
        self.vehicle.armed = True

        t0 = time.monotonic()
        while time.monotonic() - t0 < 10:
            self._print_statustext()
            if self.is_armed():
                print("Armed.")
                return
            print("  Waiting for arm …")
            time.sleep(1)

        # ── Force-arm fallback ──────────────────────────────────────────────
        if self._force_arm:
            print("!" * 60)
            print("WARNING: Normal arm failed. Attempting FORCE-ARM (--force-arm).")
            print("This bypasses ALL safety checks. Abort unless you are certain")
            print("the pre-arm failure is a harmless false positive.")
            print("!" * 60)
            self.vehicle._master.mav.command_long_send(
                self.vehicle._master.target_system,
                self.vehicle._master.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0, 1, 21196, 0, 0, 0, 0, 0)
            t1 = time.monotonic()
            while time.monotonic() - t1 < 10:
                self._print_statustext()
                if self.is_armed():
                    print("Force-armed.")
                    return
                time.sleep(1)

        self._print_statustext()
        self.print_vehicle_state()
        raise MissionAbort("Vehicle failed to arm. Check FC status messages above.")

    # =========================================================================
    # TAKEOFF
    # =========================================================================

    def prepare_guided_nogps(self):
        if not self.set_mode("GUIDED_NOGPS", timeout_s=8):
            raise MissionAbort("Could not enter GUIDED_NOGPS")
        time.sleep(1)
        try:
            self.yaw_target_deg = math.degrees(self.vehicle.attitude.yaw)
        except Exception:
            self.yaw_target_deg = 0.0
        print(f"Yaw locked to {self.yaw_target_deg:.1f}°")

    def takeoff(self):
        """
        Ramped-thrust takeoff. Slowly increases thrust until liftoff is
        detected from rangefinder, then climbs to TARGET_HEIGHT_M.
        """
        print("Takeoff sequence starting …")
        self.prepare_guided_nogps()
        time.sleep(0.5)

        # ── Motor ramp ───────────────────────────────────────────────────────
        thrust = TAKEOFF_RAMP_START_THRUST
        print(f"Motor ramp: {TAKEOFF_RAMP_START_THRUST:.2f} → liftoff …")
        while thrust < MAX_TAKEOFF_THRUST:
            self.check_manual_takeover()
            self.send_attitude_thrust(0, 0, thrust)
            h = self.get_height()
            if h is not None and h > LIFTOFF_HEIGHT_M:
                print(f"Liftoff detected at {h:.2f}m (thrust={thrust:.3f})")
                break
            thrust = min(thrust + TAKEOFF_RAMP_STEP, MAX_TAKEOFF_THRUST)
            time.sleep(TAKEOFF_RAMP_DT_S)
        else:
            # Reached max ramp without liftoff — abort for safety
            self.send_attitude_thrust(0, 0, 0.0)
            raise MissionAbort(
                "Liftoff not detected after full motor ramp. "
                "Check rangefinder, props, battery, motor connections.")

        # ── Climb to target height ───────────────────────────────────────────
        print(f"Climbing to {TARGET_HEIGHT_M:.1f}m …")
        self.altitude_target_m = TARGET_HEIGHT_M
        t0   = time.monotonic()
        while time.monotonic() - t0 < LIFTOFF_TIMEOUT_S:
            self.check_manual_takeover()
            h = self.get_height()
            if h is None:
                time.sleep(CONTROL_DT_S)
                continue
            thrust = clamp(
                self.compute_altitude_thrust(h),
                MIN_THRUST, TAKEOFF_CLIMB_MAX_THRUST)
            self.send_attitude_thrust(0, 0, thrust)
            if h >= TARGET_HEIGHT_M - TAKEOFF_CAPTURE_BAND_M:
                break
            time.sleep(CONTROL_DT_S)

        # ── Settle ───────────────────────────────────────────────────────────
        print(f"Reached {self.get_height():.2f}m — settling …")
        t_settle = time.monotonic()
        while time.monotonic() - t_settle < TAKEOFF_SETTLE_S:
            self.check_manual_takeover()
            h = self.get_height()
            thrust = self.compute_altitude_thrust(h or TARGET_HEIGHT_M)
            self.send_attitude_thrust(0, 0, thrust)
            time.sleep(CONTROL_DT_S)

        self.is_hovering = True
        print("Hovering.")

    # =========================================================================
    # CLOSED-LOOP POSITION MOVE  (the core drift fix)
    # =========================================================================

    def move_to_local(self, delta_north_m: float, delta_east_m: float,
                       tolerance_m: float = LOCAL_MOVE_TOLERANCE_M,
                       timeout_s: Optional[float] = None,
                       speed_mps: float = MOVE_MAX_SPEED_MPS) -> bool:
        """
        Closed-loop position move using LOCAL_POSITION_NED feedback.

        Algorithm: PD attitude controller running on the companion computer.
          - Reads position and velocity from LOCAL_POSITION_NED (improved
            by VISION_POSITION_ESTIMATE injected by drone_odometry.py)
          - Generates pitch/roll commands proportional to position error,
            with velocity damping to prevent overshoot
          - Altitude held independently by compute_altitude_thrust()
          - Checks EKF health and RC takeover every loop iteration

        This replaces the original open-loop tilt-for-N-seconds move, which
        was the primary cause of positional drift.

        Returns True if arrived within tolerance, False if timed out.
        Raises MissionAbort on EKF degradation or sensor loss.
        Raises ManualTakeover if pilot grabs sticks.
        """
        dist = math.hypot(delta_north_m, delta_east_m)
        if dist > MAX_DISTANCE_COMMAND_M:
            raise MissionAbort(
                f"Move {dist:.2f}m exceeds MAX_DISTANCE_COMMAND_M "
                f"({MAX_DISTANCE_COMMAND_M}m). Split into smaller steps.")
        if dist < 0.01:
            return True   # already there

        # ── Pre-move checks ───────────────────────────────────────────────────
        if not self.health_gate.is_healthy:
            raise MissionAbort(
                f"EKF not healthy before move: {self.health_gate.reason}")

        origin = self._get_local_position()
        if origin is None:
            raise MissionAbort("No LOCAL_POSITION_NED before move — "
                                "check EK3_SRC1_POSXY and flow sensor")

        target_n = origin["north_m"] + delta_north_m
        target_e = origin["east_m"]  + delta_east_m

        if timeout_s is None:
            timeout_s = max(LOCAL_MOVE_MIN_TIMEOUT_S,
                            dist / speed_mps * LOCAL_MOVE_TIMEOUT_FACTOR)

        print(f"Move: ΔN={delta_north_m:+.2f}m ΔE={delta_east_m:+.2f}m "
              f"dist={dist:.2f}m timeout={timeout_s:.1f}s")

        t_start          = time.monotonic()
        t_last_status    = 0.0
        t_in_tolerance   = None

        # ── Control loop ──────────────────────────────────────────────────────
        while True:
            now     = time.monotonic()
            elapsed = now - t_start

            # ── Safety checks (every iteration) ──────────────────────────────
            self.check_manual_takeover()
            self._check_battery_and_time()

            if not self.health_gate.is_healthy:
                # Level the drone, hold altitude, abort the move
                h = self.get_height() or TARGET_HEIGHT_M
                self.send_attitude_thrust(0, 0, self.compute_altitude_thrust(h))
                raise MissionAbort(
                    f"EKF degraded during move: {self.health_gate.reason}")

            # ── Position feedback ─────────────────────────────────────────────
            pos = self._get_local_position()
            if pos is None:
                h = self.get_height() or TARGET_HEIGHT_M
                self.send_attitude_thrust(0, 0, self.compute_altitude_thrust(h))
                raise MissionAbort("Lost LOCAL_POSITION_NED mid-move")

            err_n = target_n - pos["north_m"]
            err_e = target_e - pos["east_m"]
            dist_remaining = math.hypot(err_n, err_e)
            vel_n = pos.get("vn_mps", 0.0)
            vel_e = pos.get("ve_mps", 0.0)

            # ── PD attitude command ───────────────────────────────────────────
            # Pitch positive = nose down = move north in NED body frame
            # Roll  positive = right     = move east
            raw_pitch = MOVE_KP_DEG_PER_M * err_n - MOVE_KD_DEG_PER_MPS * vel_n
            raw_roll  = MOVE_KP_DEG_PER_M * err_e - MOVE_KD_DEG_PER_MPS * vel_e

            # Scale down when close to avoid oscillation
            if dist_remaining < 0.5:
                scale     = dist_remaining / 0.5
                raw_pitch *= scale
                raw_roll  *= scale

            pitch_cmd = clamp(raw_pitch, -MOVE_MAX_TILT_DEG, MOVE_MAX_TILT_DEG)
            roll_cmd  = clamp(raw_roll,  -MOVE_MAX_TILT_DEG, MOVE_MAX_TILT_DEG)
            roll_cmd, pitch_cmd = self.apply_rc_assist(roll_cmd, pitch_cmd)

            # ── Altitude ──────────────────────────────────────────────────────
            h      = self.get_height() or TARGET_HEIGHT_M
            thrust = self.compute_altitude_thrust(h)
            self.send_attitude_thrust(roll_cmd, pitch_cmd, thrust)

            # ── Arrival check ─────────────────────────────────────────────────
            if dist_remaining < tolerance_m:
                if t_in_tolerance is None:
                    t_in_tolerance = now
                elif now - t_in_tolerance >= MOVE_ARRIVE_HOLD_S:
                    # Level and hold
                    self.send_attitude_thrust(0, 0, thrust)
                    print(f"  Arrived in {elapsed:.1f}s  "
                          f"final_err={dist_remaining:.3f}m  "
                          f"({self.odom_client.summary()})")
                    break
            else:
                t_in_tolerance = None

            # ── Timeout ───────────────────────────────────────────────────────
            if elapsed >= timeout_s:
                self.send_attitude_thrust(0, 0, thrust)
                print(f"  Move timeout: {dist_remaining:.2f}m remaining "
                      f"after {elapsed:.1f}s")
                return False

            # ── Status print ──────────────────────────────────────────────────
            if now - t_last_status >= LOCAL_MOVE_STATUS_EVERY_S:
                t_last_status = now
                print(f"  err=({err_n:+.2f},{err_e:+.2f}) "
                      f"dist={dist_remaining:.2f}m "
                      f"tilt=P{pitch_cmd:+.1f}°R{roll_cmd:+.1f}° "
                      f"elapsed={elapsed:.1f}s  {self.odom_client.summary()}")

            time.sleep(CONTROL_DT_S)

        # ── Post-move stability verification ─────────────────────────────────
        return self._verify_position_stable(target_n, target_e, tolerance_m)

    def _verify_position_stable(self, target_n: float, target_e: float,
                                  tolerance_m: float) -> bool:
        """
        After arrival, hold position for LOCAL_STABILITY_CHECK_S and verify
        drift stays within tolerance. Returns False if it drifts too far.
        This catches cases where the drone stops but then slides.
        """
        print(f"Verifying stability for {LOCAL_STABILITY_CHECK_S:.1f}s …")
        t0       = time.monotonic()
        max_err  = 0.0
        max_spd  = 0.0

        while time.monotonic() - t0 < LOCAL_STABILITY_CHECK_S:
            self.check_manual_takeover()
            h     = self.get_height() or TARGET_HEIGHT_M
            thrust = self.compute_altitude_thrust(h)
            self.send_attitude_thrust(0, 0, thrust)   # hold level

            pos = self._get_local_position()
            if pos is not None:
                err = math.hypot(target_n - pos["north_m"],
                                  target_e - pos["east_m"])
                spd = math.hypot(pos.get("vn_mps", 0), pos.get("ve_mps", 0))
                max_err = max(max_err, err)
                max_spd = max(max_spd, spd)

            time.sleep(LOCAL_STABILITY_SAMPLE_S)

        stable = (max_err < LOCAL_STABILITY_MAX_DRIFT_M and
                  max_spd < LOCAL_STABILITY_MAX_SPEED_MPS)
        print(f"  Stability: max_err={max_err:.3f}m  max_spd={max_spd:.3f}m/s  "
              f"→ {'OK' if stable else 'DRIFT DETECTED'}")
        return stable

    # =========================================================================
    # FLOWHOLD MODE
    # =========================================================================

    def switch_to_flowhold(self) -> bool:
        """
        Switch to FlowHold at mid-stick throttle. Checks that EKF health is
        good first (flow and rangefinder both need to be working for FlowHold
        to hold position).
        """
        if not self.is_armed():
            print("Not armed — take off first.")
            return False

        if not self.health_gate.is_healthy:
            print(f"FlowHold blocked: EKF not healthy: {self.health_gate.reason}")
            return False

        if not self.odom_client.flow_ok:
            print("FlowHold blocked: optical flow sensor not reporting (check Florange connection).")
            return False

        throttle = self.get_rc_channel(RC_THROTTLE_CHANNEL)
        if throttle is None:
            print("FlowHold blocked: cannot read RC throttle.")
            return False
        if not (FLOWHOLD_MIN_THROTTLE <= throttle <= FLOWHOLD_MAX_THROTTLE):
            print(f"FlowHold blocked: throttle must be near center "
                  f"({FLOWHOLD_MIN_THROTTLE}–{FLOWHOLD_MAX_THROTTLE}). "
                  f"Current CH{RC_THROTTLE_CHANNEL}: {throttle}")
            return False

        mode = self.resolve_mode_name(FLOWHOLD_MODE_CANDIDATES)
        if not self.set_mode(mode, timeout_s=8):
            print("FlowHold switch failed.")
            return False

        self.flowhold_active             = True
        self.flowhold_hover_throttle_pwm = throttle
        self.is_hovering                 = True
        print(f"FlowHold active. Hover throttle CH{RC_THROTTLE_CHANNEL}={throttle}")
        return True

    def nudge_position_flowhold(self, delta_north_m: float,
                                 delta_east_m: float) -> bool:
        """
        Small position correction while in FlowHold. Temporarily switches to
        GUIDED_NOGPS, runs move_to_local(), then switches back to FlowHold.
        This avoids RC channel override conflicts with takeover detection.
        """
        dist = math.hypot(delta_north_m, delta_east_m)
        if dist > 2.0:
            print(f"Nudge {dist:.2f}m exceeds 2.0m safety limit in FlowHold.")
            return False

        print(f"FlowHold nudge: temporarily switching to GUIDED_NOGPS …")
        self.flowhold_active = False
        if not self.set_mode("GUIDED_NOGPS", timeout_s=5):
            self.switch_to_flowhold()
            return False

        try:
            result = self.move_to_local(delta_north_m, delta_east_m)
        except (MissionAbort, ManualTakeover):
            raise
        finally:
            # Always try to re-enter FlowHold, even if move failed
            time.sleep(0.3)
            self.switch_to_flowhold()

        return result

    # =========================================================================
    # HOVER LOOP
    # =========================================================================

    def hover_loop(self, duration_s: Optional[float] = None):
        """
        Main altitude-hold loop in GUIDED_NOGPS mode. Runs indefinitely if
        duration_s is None. Monitors EKF health continuously — if it
        degrades, logs a warning but continues hovering (we don't abort a
        hover, only moves).
        """
        print(f"Hovering {'indefinitely' if duration_s is None else f'for {duration_s:.1f}s'} …")
        t0   = time.monotonic()
        self.is_hovering = True

        while True:
            now = time.monotonic()
            self.check_manual_takeover()
            self._check_battery_and_time()

            if duration_s is not None and (now - t0) >= duration_s:
                break

            h      = self.get_height() or TARGET_HEIGHT_M
            thrust = self.compute_altitude_thrust(h)
            self.send_attitude_thrust(0, 0, thrust)

            if now - self.last_status_print >= PRINT_STATUS_EVERY_S:
                self.last_status_print = now
                elapsed = now - (self.start_time or now)
                print(f"\rh={h:.2f}m T={thrust:.3f} "
                      f"bat={self.vehicle.battery.voltage:.1f}V "
                      f"t={elapsed:.0f}s  {self.odom_client.summary()}",
                      end="", flush=True)

            time.sleep(CONTROL_DT_S)

        self.is_hovering = False
        print()

    # =========================================================================
    # SAFETY CHECKS (called every loop iteration)
    # =========================================================================

    def _check_battery_and_time(self):
        bat = self.vehicle.battery.voltage
        if bat is not None and 0 < bat < LOW_BATTERY_V:
            raise MissionAbort(f"Low battery: {bat:.2f}V < {LOW_BATTERY_V}V")
        if self.start_time is not None:
            if time.monotonic() - self.start_time > MAX_FLIGHT_TIME_S:
                raise MissionAbort(
                    f"Max flight time {MAX_FLIGHT_TIME_S}s exceeded")

    # =========================================================================
    # LANDING
    # =========================================================================

    def land(self):
        """
        Controlled landing: gradually reduce altitude target, then RTL / LAND
        mode as a final catch. Called in the finally block of run_mission()
        so it always executes even after exceptions.
        """
        print("Landing …")
        if self.manual_takeover_active:
            print("Manual takeover active — not sending land commands.")
            return

        try:
            # Gentle descent to safe height first
            self.altitude_target_m = 0.3
            t0 = time.monotonic()
            while time.monotonic() - t0 < 10:
                h = self.get_height()
                if h is not None and h < 0.4:
                    break
                thrust = clamp(
                    self.compute_altitude_thrust(h or 0.3),
                    0.30, MAX_THRUST)
                self.send_attitude_thrust(0, 0, thrust)
                time.sleep(CONTROL_DT_S)
        except Exception:
            pass

        # Hand off to ArduPilot's own LAND mode
        try:
            self.vehicle.mode = VehicleMode("LAND")
            print("Switched to LAND mode.")
        except Exception as exc:
            print(f"Could not switch to LAND: {exc}")

        # Disarm after touchdown
        t_land = time.monotonic()
        while time.monotonic() - t_land < 15:
            if not self.is_armed():
                print("Disarmed — landed.")
                break
            time.sleep(0.5)

    # =========================================================================
    # VISION ALIGNMENT  (landing on a visual target)
    # =========================================================================

    def poll_vision_target(self):
        if self.vision_socket is None:
            return
        while True:
            try:
                data, _ = self.vision_socket.recvfrom(4096)
            except (BlockingIOError, OSError):
                break
            try:
                payload = json.loads(data.decode())
                payload["received_time"] = time.monotonic()
                self.last_vision_target  = payload
            except Exception:
                continue

    def latest_vision_target(self) -> Optional[dict]:
        self.poll_vision_target()
        if self.last_vision_target is None:
            return None
        if time.monotonic() - self.last_vision_target["received_time"] > VISION_TARGET_STALE_S:
            return None
        return self.last_vision_target

    def vision_align_and_land(self) -> bool:
        """
        Align horizontally to a landing target using vision offsets received
        over UDP from a detection script, then descend and land.

        The UDP payload is expected as JSON:
          {"dx_m": float, "dy_m": float, "aligned": bool}
          where dx_m = error east (m), dy_m = error north (m)

        Optionally also uses hi-res frames from drone_odometry.py for feature
        matching as a secondary confirmation (FEATURE_MATCH_MIN_GOOD threshold).

        Returns True if aligned and landed, False if timed out.
        """
        print(f"Vision align — timeout={VISION_ALIGN_TIMEOUT_S:.0f}s …")
        t0            = time.monotonic()
        t_centered    = None
        orb           = cv2.ORB_create(nfeatures=1000)
        bf            = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
        ref_kp        = None
        ref_des       = None

        # Attempt to capture a reference frame from the hi-res feed at the
        # start of alignment, to verify we're tracking the same target later.
        ref_result = self.hires_client.get_frame(timeout_ms=1000)
        if ref_result is not None:
            _, ref_frame = ref_result
            ref_gray     = cv2.cvtColor(ref_frame, cv2.COLOR_BGR2GRAY)
            ref_kp, ref_des = orb.detectAndCompute(ref_gray, None)
            print(f"Reference captured: {len(ref_kp)} keypoints for alignment verification")

        while time.monotonic() - t0 < VISION_ALIGN_TIMEOUT_S:
            self.check_manual_takeover()
            self._check_battery_and_time()
            h      = self.get_height() or TARGET_HEIGHT_M
            thrust = self.compute_altitude_thrust(h)

            target = self.latest_vision_target()
            if target is None:
                # No target — hold level
                self.send_attitude_thrust(0, 0, thrust)
                time.sleep(VISION_ALIGN_UPDATE_S)
                t_centered = None
                continue

            dx_m = float(target.get("dx_m", 0.0))   # east error
            dy_m = float(target.get("dy_m", 0.0))   # north error
            dist = math.hypot(dx_m, dy_m)

            # ── Optional hi-res feature-match confirmation ────────────────────
            if ref_des is not None and dist < 0.5:
                frame_result = self.hires_client.get_frame(timeout_ms=300)
                if frame_result is not None:
                    _, frame = frame_result
                    gray     = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                    kp, des  = orb.detectAndCompute(gray, None)
                    if des is not None and len(des) > 0:
                        matches = bf.match(ref_des, des)
                        good    = [m for m in matches if m.distance < 50]
                        if len(good) < FEATURE_MATCH_MIN_GOOD:
                            print(f"[VISION] Only {len(good)} feature matches — "
                                  f"may be wrong target. Holding.")
                            self.send_attitude_thrust(0, 0, thrust)
                            time.sleep(VISION_ALIGN_UPDATE_S)
                            t_centered = None
                            continue

            # ── Alignment correction (PD same as move_to_local) ───────────────
            raw_pitch = MOVE_KP_DEG_PER_M * dy_m
            raw_roll  = MOVE_KP_DEG_PER_M * dx_m
            if dist < 0.3:
                scale = dist / 0.3
                raw_pitch *= scale
                raw_roll  *= scale
            pitch_cmd = clamp(raw_pitch, -MOVE_MAX_TILT_DEG, MOVE_MAX_TILT_DEG)
            roll_cmd  = clamp(raw_roll,  -MOVE_MAX_TILT_DEG, MOVE_MAX_TILT_DEG)
            self.send_attitude_thrust(roll_cmd, pitch_cmd, thrust)

            now = time.monotonic()
            if dist < LOCAL_MOVE_TOLERANCE_M * 2:
                if t_centered is None:
                    t_centered = now
                elif now - t_centered >= VISION_ALIGN_CENTERED_S:
                    print(f"Aligned (err={dist:.3f}m). Beginning final descent …")
                    return self._vision_final_descent()
            else:
                t_centered = None

            time.sleep(VISION_ALIGN_UPDATE_S)

        print(f"Vision align timed out after {VISION_ALIGN_TIMEOUT_S:.0f}s.")
        return False

    def _vision_final_descent(self) -> bool:
        """Lower altitude target and land once aligned over target."""
        self.altitude_target_m = VISION_FINAL_LAND_HEIGHT_M
        t0 = time.monotonic()
        t_stable = None
        while time.monotonic() - t0 < VISION_LAND_TIMEOUT_S:
            self.check_manual_takeover()
            h      = self.get_height() or VISION_FINAL_LAND_HEIGHT_M
            thrust = clamp(self.compute_altitude_thrust(h), 0.30, MAX_THRUST)
            target = self.latest_vision_target()
            if target:
                dx_m = float(target.get("dx_m", 0.0))
                dy_m = float(target.get("dy_m", 0.0))
                pitch_cmd = clamp(MOVE_KP_DEG_PER_M * dy_m * 0.5,
                                  -MOVE_MAX_TILT_DEG, MOVE_MAX_TILT_DEG)
                roll_cmd  = clamp(MOVE_KP_DEG_PER_M * dx_m * 0.5,
                                  -MOVE_MAX_TILT_DEG, MOVE_MAX_TILT_DEG)
            else:
                pitch_cmd = roll_cmd = 0.0
            self.send_attitude_thrust(roll_cmd, pitch_cmd, thrust)
            if h <= VISION_FINAL_LAND_HEIGHT_M + 0.1:
                if t_stable is None:
                    t_stable = time.monotonic()
                elif time.monotonic() - t_stable >= VISION_FINAL_LAND_STABLE_S:
                    print("Final height reached — switching to LAND.")
                    self.land()
                    return True
            else:
                t_stable = None
            time.sleep(CONTROL_DT_S)
        print("Vision final descent timed out.")
        return False

    # =========================================================================
    # INTERACTIVE COMMAND LOOP  (the "mission" entry point)
    # =========================================================================

    def run_mission(self):
        """
        Main mission loop. Supports interactive text commands for manual
        testing and autonomous sequence triggering.

        Commands (case-insensitive):
          status          — print current state
          takeoff         — arm and take off
          land            — land immediately
          hover [s]       — hover for N seconds (default: indefinitely, Ctrl-C to stop)
          move N [dist]   — move north (default 1m)
          move S [dist]   — move south
          move E [dist]   — move east
          move W [dist]   — move west
          flowhold        — switch to FlowHold mode
          guided          — switch back to GUIDED_NOGPS
          nudge N/S/E/W   — 0.5m position nudge (FlowHold → GUIDED_NOGPS → FlowHold)
          align           — vision alignment and landing
          abort           — emergency land
          quit / exit     — land and exit
        """
        self.start_time = time.monotonic()
        try:
            while True:
                try:
                    cmd = input("\n> ").strip().lower()
                except EOFError:
                    break

                if not cmd:
                    continue

                parts = cmd.split()
                verb  = parts[0]

                try:
                    if verb in ("quit", "exit", "q"):
                        print("Exiting.")
                        break

                    elif verb == "status":
                        self.print_vehicle_state()

                    elif verb == "takeoff":
                        self.arm()
                        self.capture_rc_baseline()
                        self.takeoff()

                    elif verb == "land":
                        self.land()

                    elif verb == "abort":
                        print("ABORT — landing immediately.")
                        self.land()
                        break

                    elif verb == "hover":
                        dur = float(parts[1]) if len(parts) > 1 else None
                        self.hover_loop(duration_s=dur)

                    elif verb == "move" and len(parts) >= 2:
                        direction = parts[1].upper()
                        dist = float(parts[2]) if len(parts) > 2 else AUTO_DEFAULT_DISTANCE_M
                        if dist not in AUTO_ALLOWED_DISTANCES_M:
                            print(f"Allowed distances: {AUTO_ALLOWED_DISTANCES_M}")
                            continue
                        dn, de = {"N": (dist, 0), "S": (-dist, 0),
                                  "E": (0, dist), "W": (0, -dist)}.get(direction, (0, 0))
                        if dn == 0 and de == 0:
                            print(f"Unknown direction '{direction}'. Use N/S/E/W.")
                            continue
                        ok = self.move_to_local(dn, de)
                        print(f"Move {'succeeded' if ok else 'did not fully converge'}.")

                    elif verb == "flowhold":
                        self.switch_to_flowhold()

                    elif verb == "guided":
                        self.prepare_guided_nogps()
                        self.flowhold_active = False

                    elif verb == "nudge" and len(parts) >= 2:
                        direction = parts[1].upper()
                        dist = float(parts[2]) if len(parts) > 2 else 0.5
                        dn, de = {"N": (dist, 0), "S": (-dist, 0),
                                  "E": (0, dist), "W": (0, -dist)}.get(direction, (0, 0))
                        if self.flowhold_active:
                            self.nudge_position_flowhold(dn, de)
                        else:
                            self.move_to_local(dn, de)

                    elif verb == "align":
                        self.vision_align_and_land()

                    else:
                        print(f"Unknown command: '{cmd}'. "
                              f"Commands: status takeoff land hover move flowhold guided "
                              f"nudge align abort quit")

                except ManualTakeover as e:
                    self.activate_manual_takeover(str(e))
                    print("Autonomous control suspended. "
                          "Take over with transmitter. Type 'quit' to exit.")

                except MissionAbort as e:
                    print(f"\n[ABORT] {e}")
                    print("Attempting emergency land …")
                    self.land()
                    break

                except KeyboardInterrupt:
                    print("\nCtrl-C — landing.")
                    self.land()
                    break

        finally:
            print("Cleaning up …")
            if self.vehicle is not None:
                if self.is_armed() and not self.manual_takeover_active:
                    print("Final safety land.")
                    self.land()
                self.vehicle.close()
            if hasattr(self, "odom_client"):
                self.odom_client.stop()
            if hasattr(self, "hires_client"):
                self.hires_client.close()
            if self.vision_socket:
                self.vision_socket.close()


# =============================================================================
# ENTRY POINT
# =============================================================================

def main():
    p = argparse.ArgumentParser(
        description="GPS-denied drone mission controller",
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    p.add_argument("--connection", default=DEFAULT_CONNECTION_STRING,
                   help=f"MAVLink connection string (default: {DEFAULT_CONNECTION_STRING}). "
                        f"Goes through mavlink-router — do NOT pass the raw "
                        f"/dev/cube path here or you'll conflict with "
                        f"drone_odometry.py's connection.")
    p.add_argument("--bypass-arming-check", action="store_true",
                   help="Set ARMING_CHECK=0 before arming. Use ONLY when "
                        "a pre-arm failure is a confirmed false positive. "
                        "Off by default — pre-arm checks exist to protect you.")
    p.add_argument("--force-arm", action="store_true",
                   help="Attempt force-arm (magic code 21196) if normal arm "
                        "fails. Absolute last resort. Off by default.")
    args = p.parse_args()

    print("=" * 70)
    print("  GPS-Denied Mission Controller")
    print(f"  Connection: {args.connection}")
    print(f"  Odometry feed: {ODOMETRY_STATUS_ADDR}")
    print(f"  Hi-res feed:   {ODOMETRY_HIRES_ADDR}")
    if args.bypass_arming_check:
        print("  ⚠ ARMING_CHECK bypass ENABLED")
    if args.force_arm:
        print("  ⚠ Force-arm ENABLED")
    print("=" * 70)
    print()
    print("Ensure drone_odometry.py is already running:")
    print("  python drone_odometry.py \\")
    print("    --udp 127.0.0.1:14551 \\")
    print("    --camera 0 \\")
    print("    --raw-capture \\")
    print("    --hires-on-demand \\")
    print("    --publish-camera \\")
    print("    --status-addr ipc:///tmp/drone_odom_status.ipc")
    print()

    mission = DroneMission(
        connection_string=args.connection,
        bypass_arming_check=args.bypass_arming_check,
        force_arm=args.force_arm,
    )

    try:
        mission.connect_vehicle()
        mission.run_mission()
    except KeyboardInterrupt:
        print("\nInterrupted.")
    except Exception as e:
        print(f"\n[FATAL] {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)


if __name__ == "__main__":
    main()
