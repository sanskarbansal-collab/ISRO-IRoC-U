#!/usr/bin/env python3
"""Physical-aircraft mission controller, version 2.

This file is intentionally separate from mission_main.py.  The current
foundation connects to the Cube directly over USB or through a loopback-only
MAVLink router, collects telemetry, and performs guarded preflight checks.
Flight remains locked until the VIO interface and survey path are configured.
"""

from __future__ import annotations

import argparse
import fcntl
import glob
import math
import os
import select
import signal
import sys
import time
from collections import deque
from dataclasses import dataclass
from enum import Enum, auto
from typing import Any

from pymavlink import mavutil


AUTOPILOT_COMPONENT_ID = 1
ONBOARD_SYSTEM_ID = 245
DEFAULT_ROUTER_CONNECT = "udpin:127.0.0.1:14541"
HEARTBEAT_STALE_S = 2.5
TELEMETRY_STALE_S = 1.5
LOW_BATTERY_CONFIRM_S = 3.0
TAKEOVER_CONFIRM_S = 0.35
RC_CENTER_DEFAULT = 1500
RC_STICK_DEADBAND_DEFAULT = 80
MIN_GROUND_RANGE_M = 0.02
NED_CHECK_DURATION_S = 10.0
NED_CHECK_MAX_GAP_S = 0.50
NED_CHECK_MAX_HOLD_DRIFT_M = 0.20
NED_CHECK_MAX_HOLD_SPEED_MPS = 0.15

# These gates stay false until the corresponding interfaces are measured and
# configured.  Do not bypass them for a physical-flight test.
VIO_INTERFACE_CONFIGURED = False
SURVEY_PATH_CONFIGURED = False
TRAJECTORY_CONTROLLER_IMPLEMENTED = False
START_ARMING_ENABLED = False


class MissionState(Enum):
    DISCONNECTED = auto()
    WAITING_FOR_START = auto()
    PREFLIGHT = auto()
    BLOCKED = auto()
    ARMING = auto()
    TAKEOFF = auto()
    SURVEY = auto()
    LANDING = auto()
    MANUAL_TAKEOVER = auto()
    COMPLETE = auto()


@dataclass
class TimedMessage:
    message: Any
    received_at: float

    def age(self) -> float:
        return time.monotonic() - self.received_at


class MissionError(RuntimeError):
    pass


def discover_cube_port() -> str:
    """Return one unambiguous Cube serial port or raise with useful details."""
    by_id = sorted(glob.glob("/dev/serial/by-id/*"))
    if len(by_id) == 1:
        return by_id[0]
    if len(by_id) > 1:
        options = "\n  ".join(by_id)
        raise MissionError(
            "Multiple serial devices found. Select the Cube explicitly with "
            f"--connect:\n  {options}"
        )

    acm_ports = sorted(glob.glob("/dev/ttyACM*"))
    if len(acm_ports) == 1:
        return acm_ports[0]
    if len(acm_ports) > 1:
        options = "\n  ".join(acm_ports)
        raise MissionError(
            "Multiple ttyACM devices found. Select the Cube explicitly with "
            f"--connect:\n  {options}"
        )

    raise MissionError(
        "No Cube USB serial port found. Check the cable and run "
        "'ls -l /dev/serial/by-id/ /dev/ttyACM*'."
    )


class MissionController:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.connection: mavutil.mavfile | None = None
        self.device = ""
        self.state = MissionState.DISCONNECTED
        self.latest: dict[str, TimedMessage] = {}
        self.status_text: deque[str] = deque(maxlen=12)
        self.running = True
        self.autonomy_active = False
        self.takeover_latched = False
        self.right_stick_active = False
        self.takeover_high_since: float | None = None
        self.low_battery_since: float | None = None
        self.lock_file: Any | None = None
        self.last_status_print = 0.0

    def connect(self) -> None:
        self.device = self.args.connect or discover_cube_port()
        direct_usb = self.device.startswith("/dev/")
        local_router = self.device.startswith(
            (
                "udpin:127.0.0.1:",
                "udp:127.0.0.1:",
                "tcp:127.0.0.1:",
                "udpin:localhost:",
                "udp:localhost:",
                "tcp:localhost:",
            )
        )
        if not direct_usb and not local_router:
            raise MissionError(
                "mission_v2 accepts only a direct Cube USB device or a "
                "loopback-only MAVLink-router endpoint. Use "
                "/dev/serial/by-id/... or udpin:127.0.0.1:<port>."
            )

        if direct_usb:
            self._claim_connection_lock()
            print(f"Connecting directly to Cube USB on {self.device}...")
        else:
            print(
                f"Connecting to local MAVLink router on {self.device} "
                "(traffic remains inside this computer)..."
            )
        self.connection = mavutil.mavlink_connection(
            self.device,
            baud=self.args.baud,
            autoreconnect=True,
            source_system=ONBOARD_SYSTEM_ID,
            source_component=mavutil.mavlink.MAV_COMP_ID_ONBOARD_COMPUTER,
        )

        heartbeat = self.connection.wait_heartbeat(timeout=self.args.heartbeat_timeout)
        if heartbeat is None:
            raise MissionError("No Cube heartbeat received before timeout.")

        self.latest["HEARTBEAT"] = TimedMessage(heartbeat, time.monotonic())
        print(
            "Cube heartbeat received | "
            f"system:{self.connection.target_system} "
            f"component:{self.connection.target_component} "
            f"mode:{self.mode_name(heartbeat)}"
        )
        self.request_telemetry_rates()
        self.state = MissionState.WAITING_FOR_START

    def _claim_connection_lock(self) -> None:
        lock_name = os.path.basename(os.path.realpath(self.device))
        lock_path = f"/tmp/isro_mission_v2_{lock_name}.lock"
        self.lock_file = open(lock_path, "w", encoding="ascii")
        try:
            fcntl.flock(self.lock_file.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise MissionError(
                f"Another mission_v2 process owns {self.device}. Stop it first."
            ) from exc
        self.lock_file.write(str(os.getpid()))
        self.lock_file.flush()

    def request_telemetry_rates(self) -> None:
        rates_hz = {
            mavutil.mavlink.MAVLINK_MSG_ID_HEARTBEAT: 2,
            mavutil.mavlink.MAVLINK_MSG_ID_SYS_STATUS: 2,
            mavutil.mavlink.MAVLINK_MSG_ID_RC_CHANNELS: 10,
            mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED: 10,
            mavutil.mavlink.MAVLINK_MSG_ID_DISTANCE_SENSOR: 10,
            mavutil.mavlink.MAVLINK_MSG_ID_EKF_STATUS_REPORT: 5,
            mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE: 10,
            mavutil.mavlink.MAVLINK_MSG_ID_EXTENDED_SYS_STATE: 2,
        }
        for message_id, rate_hz in rates_hz.items():
            self.send_command_long(
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                float(message_id),
                1_000_000.0 / rate_hz,
            )

    def send_command_long(self, command: int, *params: float) -> None:
        if self.connection is None:
            raise MissionError("Cube is not connected.")
        values = list(params[:7])
        values.extend([0.0] * (7 - len(values)))
        self.connection.mav.command_long_send(
            self.connection.target_system,
            AUTOPILOT_COMPONENT_ID,
            command,
            0,
            *values,
        )

    def pump_messages(self, duration_s: float = 0.0) -> None:
        if self.connection is None:
            return
        end_at = time.monotonic() + duration_s
        while True:
            message = self.connection.recv_match(blocking=False)
            if message is None:
                if time.monotonic() >= end_at:
                    break
                time.sleep(0.01)
                continue

            message_type = message.get_type()
            if message_type == "BAD_DATA":
                continue
            self.latest[message_type] = TimedMessage(message, time.monotonic())
            if message_type == "STATUSTEXT":
                text = str(getattr(message, "text", "")).strip()
                if text:
                    self.status_text.append(text)
                    print(f"Autopilot: {text}")
            if duration_s <= 0.0:
                continue

    def latest_message(
        self, message_type: str, max_age_s: float | None = None
    ) -> Any | None:
        record = self.latest.get(message_type)
        if record is None:
            return None
        if max_age_s is not None and record.age() > max_age_s:
            return None
        return record.message

    def mode_name(self, heartbeat: Any | None = None) -> str:
        heartbeat = heartbeat or self.latest_message("HEARTBEAT")
        if heartbeat is None:
            return "UNKNOWN"
        try:
            return mavutil.mode_string_v10(heartbeat)
        except Exception:
            return f"CUSTOM_MODE_{getattr(heartbeat, 'custom_mode', '?')}"

    def is_armed(self) -> bool:
        heartbeat = self.latest_message("HEARTBEAT")
        if heartbeat is None:
            return False
        return bool(
            heartbeat.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
        )

    def set_mode(self, mode_name: str, timeout_s: float = 5.0) -> None:
        if self.connection is None:
            raise MissionError("Cube is not connected.")
        mode_mapping = self.connection.mode_mapping() or {}
        mode_id = mode_mapping.get(mode_name)
        if mode_id is None:
            available = ", ".join(sorted(mode_mapping))
            raise MissionError(
                f"Mode {mode_name} is unavailable. Reported modes: {available}"
            )

        self.connection.mav.set_mode_send(
            self.connection.target_system,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            mode_id,
        )
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self.pump_messages(0.1)
            if self.mode_name().upper() == mode_name.upper():
                print(f"Mode confirmed: {mode_name}")
                return
        raise MissionError(f"Cube did not enter {mode_name}.")

    def run_preflight(self) -> bool:
        self.state = MissionState.PREFLIGHT
        print("\nRunning physical-aircraft preflight checks...")
        self.pump_messages(2.0)
        checks: list[tuple[str, bool, str]] = []

        heartbeat_record = self.latest.get("HEARTBEAT")
        heartbeat_ok = (
            heartbeat_record is not None
            and heartbeat_record.age() <= HEARTBEAT_STALE_S
        )
        checks.append(("Cube heartbeat", heartbeat_ok, "fresh MAVLink heartbeat"))
        checks.append(("Vehicle disarmed", not self.is_armed(), "must start disarmed"))

        rc = self.latest_message("RC_CHANNELS", TELEMETRY_STALE_S)
        checks.append(("RC receiver", rc is not None, "fresh RC_CHANNELS required"))
        if rc is not None:
            roll = int(getattr(rc, f"chan{self.args.roll_channel}_raw", 0))
            pitch = int(getattr(rc, f"chan{self.args.pitch_channel}_raw", 0))
            throttle = int(getattr(rc, f"chan{self.args.throttle_channel}_raw", 0))
            sticks_centered = (
                abs(roll - self.args.rc_center) <= self.args.rc_deadband
                and abs(pitch - self.args.rc_center) <= self.args.rc_deadband
            )
            checks.append(
                (
                    "Right stick centered",
                    sticks_centered,
                    f"roll:{roll} pitch:{pitch}",
                )
            )
            checks.append(
                (
                    "Throttle takeover configured",
                    self.args.takeover_throttle_pwm is not None,
                    f"current CH{self.args.throttle_channel}:{throttle}",
                )
            )

        sys_status = self.latest_message("SYS_STATUS", TELEMETRY_STALE_S)
        voltage = self.battery_voltage(sys_status)
        battery_configured = self.args.low_battery_voltage is not None
        checks.append(
            (
                "Low-battery limit configured",
                battery_configured,
                "set --low-battery-voltage for the installed battery",
            )
        )
        battery_ok = (
            voltage is not None
            and battery_configured
            and voltage > self.args.low_battery_voltage
        )
        checks.append(
            (
                "Battery voltage",
                battery_ok,
                "unavailable"
                if voltage is None
                else f"{voltage:.2f} V",
            )
        )

        distance = self.downward_distance_m()
        checks.append(
            (
                "Downward rangefinder",
                distance is not None and distance >= MIN_GROUND_RANGE_M,
                "unavailable" if distance is None else f"{distance:.2f} m",
            )
        )

        local_position = self.latest_message(
            "LOCAL_POSITION_NED", TELEMETRY_STALE_S
        )
        checks.append(
            (
                "Fresh local position",
                local_position is not None,
                "must come from the VIO-fused EKF",
            )
        )
        checks.append(
            (
                "EKF horizontal health",
                self.ekf_horizontal_healthy(),
                "attitude + horizontal velocity + relative position",
            )
        )
        checks.append(
            (
                "VIO interface contract",
                VIO_INTERFACE_CONFIGURED,
                "blocked until message/frame/rate/covariance are confirmed",
            )
        )
        checks.append(
            (
                "Survey E-path",
                SURVEY_PATH_CONFIGURED,
                "blocked until leg distances/speeds/pauses are confirmed",
            )
        )
        checks.append(
            (
                "Trajectory controller",
                TRAJECTORY_CONTROLLER_IMPLEMENTED,
                "movement code is intentionally not enabled yet",
            )
        )
        checks.append(
            (
                "Manual takeover not latched",
                not self.takeover_latched,
                "restart mission_v2 after any manual takeover",
            )
        )
        checks.append(
            (
                "Start-to-arm stage",
                START_ARMING_ENABLED,
                "disabled until takeoff and abort handling are implemented",
            )
        )

        all_ok = True
        for name, passed, detail in checks:
            marker = "PASS" if passed else "BLOCK"
            print(f"  [{marker}] {name}: {detail}")
            all_ok = all_ok and passed

        if not all_ok:
            self.state = MissionState.BLOCKED
            print(
                "\nSTART BLOCKED: no arming command was sent. Complete the blocked "
                "items, then run start again."
            )
            return False

        self.state = MissionState.WAITING_FOR_START
        return True

    def arm_vehicle(self, timeout_s: float = 12.0) -> None:
        """Normal arming only; never force-arm or disable ArduPilot checks."""
        self.state = MissionState.ARMING
        self.set_mode("GUIDED")
        print("Requesting normal ArduPilot arm...")
        self.send_command_long(
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            1.0,
            0.0,
        )
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self.pump_messages(0.1)
            if self.is_armed():
                print("Vehicle armed.")
                return
        self.state = MissionState.BLOCKED
        recent = "; ".join(self.status_text) or "no STATUSTEXT reason received"
        raise MissionError(f"Arming failed: {recent}")

    def begin_mission(self) -> None:
        if not self.run_preflight():
            return
        # START_ARMING_ENABLED is deliberately false in this foundation. Keep
        # the arm method disconnected from user commands until takeoff and
        # abort handling have been implemented and reviewed together.
        print("Preflight passed, but start-to-arm remains development-locked.")

    def battery_voltage(self, sys_status: Any | None = None) -> float | None:
        sys_status = sys_status or self.latest_message("SYS_STATUS")
        if sys_status is None:
            return None
        millivolts = int(getattr(sys_status, "voltage_battery", 0))
        if millivolts in (0, 65535):
            return None
        return millivolts / 1000.0

    def downward_distance_m(self) -> float | None:
        record = self.latest.get("DISTANCE_SENSOR")
        if record is None or record.age() > TELEMETRY_STALE_S:
            return None
        message = record.message
        orientation = int(getattr(message, "orientation", -1))
        if orientation != mavutil.mavlink.MAV_SENSOR_ROTATION_PITCH_270:
            return None
        distance_cm = int(getattr(message, "current_distance", 0))
        if distance_cm <= 0:
            return None
        return distance_cm / 100.0

    def ekf_horizontal_healthy(self) -> bool:
        report = self.latest_message("EKF_STATUS_REPORT", TELEMETRY_STALE_S)
        if report is None:
            return False
        flags = int(getattr(report, "flags", 0))
        required = (
            mavutil.mavlink.EKF_ATTITUDE
            | mavutil.mavlink.EKF_VELOCITY_HORIZ
            | mavutil.mavlink.EKF_POS_HORIZ_REL
        )
        return (flags & required) == required

    def rc_values(self) -> tuple[int, int, int] | None:
        rc = self.latest_message("RC_CHANNELS", TELEMETRY_STALE_S)
        if rc is None:
            return None
        return (
            int(getattr(rc, f"chan{self.args.roll_channel}_raw", 0)),
            int(getattr(rc, f"chan{self.args.pitch_channel}_raw", 0)),
            int(getattr(rc, f"chan{self.args.throttle_channel}_raw", 0)),
        )

    def monitor_rc_safety(self) -> None:
        if not self.autonomy_active or self.takeover_latched:
            return
        values = self.rc_values()
        if values is None:
            return
        roll, pitch, throttle = values

        stick_active = (
            abs(roll - self.args.rc_center) > self.args.rc_deadband
            or abs(pitch - self.args.rc_center) > self.args.rc_deadband
        )
        if stick_active != self.right_stick_active:
            self.right_stick_active = stick_active
            if stick_active:
                print("RC assist requested; autonomous leg must pause.")
            else:
                print("RC assist released; hold before any mission resume.")

        threshold = self.args.takeover_throttle_pwm
        if threshold is None or throttle < threshold:
            self.takeover_high_since = None
        elif self.takeover_high_since is None:
            self.takeover_high_since = time.monotonic()
            print(
                f"Throttle takeover threshold crossed at {throttle} PWM; "
                f"hold for {TAKEOVER_CONFIRM_S:.2f} s."
            )
        elif time.monotonic() - self.takeover_high_since >= TAKEOVER_CONFIRM_S:
            self.latch_manual_takeover(
                f"CH{self.args.throttle_channel} reached {throttle} PWM"
            )
            self.takeover_high_since = None

    def latch_manual_takeover(self, reason: str) -> None:
        if self.takeover_latched:
            return
        print(f"MANUAL TAKEOVER: {reason}")
        self.takeover_latched = True
        self.autonomy_active = False
        self.state = MissionState.MANUAL_TAKEOVER
        if self.is_armed():
            self.set_mode(self.args.manual_mode)
        print("Autonomy is latched off and will not resume in this process.")

    def monitor_low_battery(self) -> None:
        if not self.is_armed() or self.args.low_battery_voltage is None:
            self.low_battery_since = None
            return
        voltage = self.battery_voltage()
        if voltage is None or voltage > self.args.low_battery_voltage:
            self.low_battery_since = None
            return
        if self.low_battery_since is None:
            self.low_battery_since = time.monotonic()
            return
        if time.monotonic() - self.low_battery_since < LOW_BATTERY_CONFIRM_S:
            return

        print(
            f"LOW BATTERY: {voltage:.2f} V. Landing at the current location."
        )
        self.autonomy_active = False
        self.state = MissionState.LANDING
        self.set_mode("LAND")
        self.low_battery_since = None

    def print_status(self) -> None:
        heartbeat_record = self.latest.get("HEARTBEAT")
        heartbeat_age = (
            float("inf") if heartbeat_record is None else heartbeat_record.age()
        )
        voltage = self.battery_voltage()
        distance = self.downward_distance_m()
        local = self.latest_message("LOCAL_POSITION_NED", TELEMETRY_STALE_S)
        rc = self.rc_values()

        print(
            f"State:{self.state.name} | Mode:{self.mode_name()} | "
            f"Armed:{self.is_armed()} | Heartbeat age:{heartbeat_age:.2f}s"
        )
        print(
            "Battery:"
            + ("unavailable" if voltage is None else f"{voltage:.2f}V")
            + " | Range:"
            + ("unavailable" if distance is None else f"{distance:.2f}m")
            + f" | EKF XY healthy:{self.ekf_horizontal_healthy()}"
        )
        if local is None:
            print("Local NED: unavailable or stale")
        else:
            print(
                "Local NED | "
                f"N:{local.x:.2f} E:{local.y:.2f} D:{local.z:.2f} m | "
                f"Vn:{local.vx:.2f} Ve:{local.vy:.2f} Vd:{local.vz:.2f} m/s"
            )
        if rc is None:
            print("RC: unavailable or stale")
        else:
            print(f"RC | roll:{rc[0]} pitch:{rc[1]} throttle:{rc[2]}")

    def run_ned_check(self, duration_s: float | None = None) -> None:
        if duration_s is None:
            duration_s = self.args.ned_check_duration
        if duration_s <= 0.0:
            print("nedcheck duration must be positive.")
            return

        print(
            f"\nChecking fused LOCAL_POSITION_NED for {duration_s:.1f} s..."
        )
        print("Keep the drone still. No arming or motion command will be sent.")
        self.pump_messages(1.0)

        first_record = self.latest.get("LOCAL_POSITION_NED")
        if first_record is None or first_record.age() > self.args.ned_max_gap:
            print(
                "NED CHECK FAILED: no fresh LOCAL_POSITION_NED. "
                "Check VIO, EKF source params, and mavlink-router endpoints."
            )
            return

        first = first_record.message
        start_n = float(first.x)
        start_e = float(first.y)
        start_d = float(first.z)
        last_record_time = first_record.received_at
        last_new_message_time = time.monotonic()
        samples: list[tuple[float, float, float, float, float, float, float]] = []
        max_gap = 0.0
        max_age = 0.0
        max_h_drift = 0.0
        max_h_speed = 0.0
        unhealthy_ekf_samples = 0
        stale_samples = 0
        loop_samples = 0

        end_at = time.monotonic() + duration_s
        while time.monotonic() < end_at:
            self.pump_messages(0.05)
            loop_samples += 1
            record = self.latest.get("LOCAL_POSITION_NED")
            if record is None:
                stale_samples += 1
                continue

            age = record.age()
            max_age = max(max_age, age)
            if age > self.args.ned_max_gap:
                stale_samples += 1

            if not self.ekf_horizontal_healthy():
                unhealthy_ekf_samples += 1

            if record.received_at != last_record_time:
                gap = record.received_at - last_record_time
                max_gap = max(max_gap, gap)
                last_record_time = record.received_at
                last_new_message_time = time.monotonic()

                msg = record.message
                n = float(msg.x)
                e = float(msg.y)
                d = float(msg.z)
                vn = float(msg.vx)
                ve = float(msg.vy)
                vd = float(msg.vz)
                h_drift = math.hypot(n - start_n, e - start_e)
                h_speed = math.hypot(vn, ve)
                max_h_drift = max(max_h_drift, h_drift)
                max_h_speed = max(max_h_speed, h_speed)
                samples.append((n, e, d, vn, ve, vd, h_drift))
            elif time.monotonic() - last_new_message_time > self.args.ned_max_gap:
                stale_samples += 1

        if not samples:
            print("NED CHECK FAILED: no LOCAL_POSITION_NED samples collected.")
            return

        end_n, end_e, end_d, end_vn, end_ve, end_vd, final_h_drift = samples[-1]
        vertical_change = end_d - start_d
        message_rate = len(samples) / duration_s
        stale_ratio = stale_samples / max(loop_samples, 1)
        ekf_unhealthy_ratio = unhealthy_ekf_samples / max(loop_samples, 1)

        print(
            "NED start | "
            f"N:{start_n:.2f} E:{start_e:.2f} D:{start_d:.2f}"
        )
        print(
            "NED final | "
            f"N:{end_n:.2f} E:{end_e:.2f} D:{end_d:.2f} | "
            f"Vn:{end_vn:.2f} Ve:{end_ve:.2f} Vd:{end_vd:.2f}"
        )
        print(
            "NED quality | "
            f"rate:{message_rate:.1f} Hz | max_gap:{max_gap:.2f}s | "
            f"max_age:{max_age:.2f}s | stale:{stale_ratio * 100:.0f}% | "
            f"ekf_unhealthy:{ekf_unhealthy_ratio * 100:.0f}%"
        )
        print(
            "Hold drift | "
            f"final:{final_h_drift:.2f} m | max:{max_h_drift:.2f} m | "
            f"max_speed:{max_h_speed:.2f} m/s | D_change:{vertical_change:.2f} m"
        )

        passed = (
            max_gap <= self.args.ned_max_gap
            and max_age <= self.args.ned_max_gap
            and max_h_drift <= self.args.ned_max_hold_drift
            and max_h_speed <= self.args.ned_max_hold_speed
            and ekf_unhealthy_ratio == 0.0
        )
        if passed:
            print("NED CHECK PASS: local-position feedback is usable while held still.")
        else:
            print(
                "NED CHECK BLOCKED: fix freshness/drift before autonomous motion."
            )

    def command_land(self) -> None:
        if not self.is_armed():
            print("Vehicle is already disarmed.")
            return
        self.autonomy_active = False
        self.state = MissionState.LANDING
        self.set_mode("LAND")
        print("LAND requested at the current location.")

    def handle_command(self, command: str) -> None:
        normalized = command.strip().lower()
        if not normalized:
            return
        command_parts = normalized.split()
        command_name = command_parts[0]
        if normalized == "start":
            if self.is_armed():
                print("START rejected: vehicle is already armed.")
                return
            self.begin_mission()
        elif normalized in ("status", "s"):
            self.print_status()
        elif command_name == "nedcheck":
            parts = command_parts
            duration = None
            if len(parts) > 2:
                print("Usage: nedcheck [seconds]")
                return
            if len(parts) == 2:
                try:
                    duration = float(parts[1])
                except ValueError:
                    print("Usage: nedcheck [seconds]")
                    return
            self.run_ned_check(duration)
        elif normalized == "preflight":
            self.run_preflight()
        elif normalized == "takeover":
            self.latch_manual_takeover("operator command")
        elif normalized in ("land", "l"):
            self.command_land()
        elif normalized in ("help", "?"):
            self.print_help()
        elif normalized in ("quit", "exit", "q"):
            if self.is_armed():
                print("Exit rejected while armed. Use takeover or land first.")
            else:
                self.running = False
        else:
            print(f"Unknown command: {command}. Type help.")

    @staticmethod
    def print_help() -> None:
        print(
            "\nCommands:\n"
            "  start      run preflight; flight stays blocked until integration is complete\n"
            "  preflight  print every current flight gate without arming\n"
            "  status     print Cube, EKF, battery, rangefinder, position, and RC state\n"
            "  nedcheck   check local-position freshness/drift without arming\n"
            "  takeover   latch autonomy off and enter the configured manual mode\n"
            "  land       enter LAND at the current location\n"
            "  help       show commands\n"
            "  quit       exit only while disarmed\n"
        )

    def run(self) -> None:
        self.connect()
        self.print_help()
        print("Enter command to start the mission: start")
        prompt_shown = False

        while self.running:
            self.pump_messages()
            self.monitor_rc_safety()
            self.monitor_low_battery()

            if not prompt_shown:
                print("mission_v2> ", end="", flush=True)
                prompt_shown = True

            readable, _, _ = select.select([sys.stdin], [], [], 0.05)
            if readable:
                line = sys.stdin.readline()
                if line == "":
                    self.running = False
                    break
                prompt_shown = False
                try:
                    self.handle_command(line)
                except MissionError as exc:
                    print(f"MISSION BLOCKED: {exc}")
                    if self.is_armed() and self.autonomy_active:
                        self.latch_manual_takeover("mission controller error")

    def close(self) -> None:
        if self.connection is not None:
            self.connection.close()
        if self.lock_file is not None:
            self.lock_file.close()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="ISRO physical-aircraft mission v2 connection/safety foundation"
    )
    parser.add_argument(
        "--connect",
        default=DEFAULT_ROUTER_CONNECT,
        help=(
            "Cube USB path, or local router endpoint such as "
            f"{DEFAULT_ROUTER_CONNECT}"
        ),
    )
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--heartbeat-timeout", type=float, default=15.0)
    parser.add_argument("--roll-channel", type=int, default=1)
    parser.add_argument("--pitch-channel", type=int, default=2)
    parser.add_argument("--throttle-channel", type=int, default=3)
    parser.add_argument("--rc-center", type=int, default=RC_CENTER_DEFAULT)
    parser.add_argument(
        "--rc-deadband", type=int, default=RC_STICK_DEADBAND_DEFAULT
    )
    parser.add_argument(
        "--takeover-throttle-pwm",
        type=int,
        help="measured PWM that latches autonomy off; required before flight",
    )
    parser.add_argument(
        "--manual-mode",
        default="ALT_HOLD",
        help="mode entered after full manual takeover (default: ALT_HOLD)",
    )
    parser.add_argument(
        "--low-battery-voltage",
        type=float,
        help="loaded battery voltage that triggers immediate LAND; required before flight",
    )
    parser.add_argument(
        "--ned-check-duration",
        type=float,
        default=NED_CHECK_DURATION_S,
        help=f"default nedcheck duration in seconds (default: {NED_CHECK_DURATION_S})",
    )
    parser.add_argument(
        "--ned-max-gap",
        type=float,
        default=NED_CHECK_MAX_GAP_S,
        help=f"maximum acceptable LOCAL_POSITION_NED age/gap (default: {NED_CHECK_MAX_GAP_S})",
    )
    parser.add_argument(
        "--ned-max-hold-drift",
        type=float,
        default=NED_CHECK_MAX_HOLD_DRIFT_M,
        help=(
            "maximum horizontal drift while held still "
            f"(default: {NED_CHECK_MAX_HOLD_DRIFT_M})"
        ),
    )
    parser.add_argument(
        "--ned-max-hold-speed",
        type=float,
        default=NED_CHECK_MAX_HOLD_SPEED_MPS,
        help=(
            "maximum horizontal speed while held still "
            f"(default: {NED_CHECK_MAX_HOLD_SPEED_MPS})"
        ),
    )
    return parser


def main() -> int:
    args = build_parser().parse_args()
    controller = MissionController(args)

    def request_shutdown(signum: int, frame: Any) -> None:
        del signum, frame
        print("\nShutdown requested.")
        if controller.is_armed():
            print("Controller will not close while armed. Use takeover or land.")
        else:
            controller.running = False

    signal.signal(signal.SIGINT, request_shutdown)
    signal.signal(signal.SIGTERM, request_shutdown)

    try:
        controller.run()
        return 0
    except (MissionError, OSError) as exc:
        print(f"MISSION BLOCKED: {exc}")
        return 1
    finally:
        controller.close()
        print("mission_v2 finished.")


if __name__ == "__main__":
    raise SystemExit(main())
