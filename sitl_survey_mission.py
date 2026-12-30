#!/usr/bin/env python3
"""
Simulation-only ISRO survey mission for ArduCopter SITL + Gazebo.

This file is intentionally separate from mission_main.py. It accepts only a
loopback UDP connection and verifies that a SITL-only parameter exists before
arming, so it cannot be used as the physical-aircraft controller by mistake.

Mission, expressed in the aircraft's initial body heading:

    base -> 8 m forward -> base
         -> 3 m left -> 8 m forward -> lane start
         -> 3 m left -> 8 m forward -> lane start
         -> 6 m right -> base
         -> simulated landing-target alignment
         -> controlled descent -> LAND at 0.5 m

The aircraft remains in GUIDED while navigating. FlowHold is not used here
because ArduPilot processes SET_POSITION_TARGET_LOCAL_NED position commands in
GUIDED mode; FlowHold is a pilot-assist mode rather than a waypoint mode.
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from dataclasses import dataclass
from typing import Optional

from pymavlink import mavutil


DEFAULT_CONNECTION = "udp:127.0.0.1:14550"
GUIDED_MODE = "GUIDED"
LAND_MODE = "LAND"
AUTOPILOT_COMPONENT_ID = mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1

POSITION_WITH_YAW_TYPE_MASK = 0x09F8
LOCAL_POSITION_MAX_AGE_S = 1.0
ARRIVAL_HOLD_S = 0.8
CONTROL_PERIOD_S = 0.10
SETPOINT_PERIOD_S = 0.20


class MissionError(RuntimeError):
    pass


@dataclass(frozen=True)
class RoutePoint:
    label: str
    forward_m: float
    right_m: float
    speed_mps: float


@dataclass
class LocalState:
    north_m: float
    east_m: float
    down_m: float
    north_speed_mps: float
    east_speed_mps: float
    down_speed_mps: float

    @property
    def horizontal_speed_mps(self) -> float:
        return math.hypot(self.north_speed_mps, self.east_speed_mps)


class Telemetry:
    def __init__(self) -> None:
        self.heartbeat = None
        self.local: Optional[LocalState] = None
        self.relative_alt_m: Optional[float] = None
        self.yaw_rad: Optional[float] = None
        self.battery_v: Optional[float] = None
        self.throttle_percent: Optional[int] = None
        self.last_seen: dict[str, float] = {}

    def update(self, message) -> None:
        message_type = message.get_type()
        if message_type == "BAD_DATA":
            return

        self.last_seen[message_type] = time.monotonic()

        if message_type == "HEARTBEAT":
            self.heartbeat = message
        elif message_type == "LOCAL_POSITION_NED":
            self.local = LocalState(
                north_m=float(message.x),
                east_m=float(message.y),
                down_m=float(message.z),
                north_speed_mps=float(message.vx),
                east_speed_mps=float(message.vy),
                down_speed_mps=float(message.vz),
            )
        elif message_type == "GLOBAL_POSITION_INT":
            self.relative_alt_m = float(message.relative_alt) / 1000.0
        elif message_type == "ATTITUDE":
            self.yaw_rad = float(message.yaw)
        elif message_type == "SYS_STATUS":
            voltage_mv = int(message.voltage_battery)
            self.battery_v = None if voltage_mv in (0, 65535) else voltage_mv / 1000.0
        elif message_type == "VFR_HUD":
            self.throttle_percent = int(message.throttle)

    def age(self, message_type: str) -> float:
        seen_at = self.last_seen.get(message_type)
        return math.inf if seen_at is None else time.monotonic() - seen_at

    @property
    def armed(self) -> bool:
        if self.heartbeat is None:
            return False
        return bool(
            self.heartbeat.base_mode
            & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
        )

    @property
    def mode(self) -> str:
        if self.heartbeat is None:
            return "UNKNOWN"
        return mavutil.mode_string_v10(self.heartbeat)


class SitlSurveyMission:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.master = None
        self.telemetry = Telemetry()
        self.start_monotonic = time.monotonic()
        self.last_status_print = 0.0
        self.last_setpoint_send = 0.0
        self.ground_north_m = 0.0
        self.ground_east_m = 0.0
        self.ground_down_m = 0.0
        self.initial_yaw_rad = 0.0
        self.mode_ids: dict[str, int] = {}

    def route(self) -> list[RoutePoint]:
        return [
            RoutePoint("LANE_1_FORWARD", 8.0, 0.0, self.args.forward_speed),
            RoutePoint("LANE_1_RETURN", 0.0, 0.0, self.args.forward_speed),
            RoutePoint("SHIFT_LEFT_TO_LANE_2", 0.0, -3.0, self.args.lane_speed),
            RoutePoint("LANE_2_FORWARD", 8.0, -3.0, self.args.forward_speed),
            RoutePoint("LANE_2_RETURN", 0.0, -3.0, self.args.forward_speed),
            RoutePoint("SHIFT_LEFT_TO_LANE_3", 0.0, -6.0, self.args.lane_speed),
            RoutePoint("LANE_3_FORWARD", 8.0, -6.0, self.args.forward_speed),
            RoutePoint("LANE_3_RETURN", 0.0, -6.0, self.args.forward_speed),
            RoutePoint("RETURN_RIGHT_TO_BASE", 0.0, 0.0, self.args.return_speed),
        ]

    def print_route(self) -> None:
        print("\nSimulation survey route")
        print(f"  Target height: {self.args.height:.2f} m")
        print(f"  Fixed heading: aircraft heading at mission start")
        print(f"  Pause at each point: {self.args.pause:.1f} s")
        for index, point in enumerate(self.route(), start=1):
            print(
                f"  {index:02d}. {point.label:<25} "
                f"forward={point.forward_m:>4.1f} m "
                f"right={point.right_m:>4.1f} m "
                f"speed={point.speed_mps:.2f} m/s"
            )
        print("  10. SIMULATED_VISION_ALIGNMENT at base")
        print(
            f"  11. CONTROLLED_DESCENT to {self.args.land_switch_height:.2f} m"
        )
        print("  12. LAND and wait for disarm\n")

    def connect(self) -> None:
        self._require_loopback_connection()
        print(f"Connecting to ArduCopter SITL on {self.args.connection}...")
        self.master = mavutil.mavlink_connection(
            self.args.connection,
            source_system=250,
            source_component=mavutil.mavlink.MAV_COMP_ID_ONBOARD_COMPUTER,
            autoreconnect=True,
        )
        heartbeat = self.master.wait_heartbeat(timeout=self.args.connect_timeout)
        if heartbeat is None:
            raise MissionError("No SITL heartbeat received.")

        self.telemetry.update(heartbeat)
        self.mode_ids = self.master.mode_mapping() or {}
        print(
            "Heartbeat received | "
            f"system:{self.master.target_system} "
            f"component:{self.master.target_component} "
            f"parameter_component:{AUTOPILOT_COMPONENT_ID} "
            f"mode:{self.telemetry.mode}"
        )

        self._request_message_rates()
        self._verify_sitl()
        self._verify_frame_configuration()
        self._disable_prearm_checks()
        self._wait_for_navigation_data()

    def close(self) -> None:
        if self.master is not None:
            self.master.close()

    def _require_loopback_connection(self) -> None:
        connection = self.args.connection.lower()
        allowed_hosts = ("127.0.0.1", "localhost", "0.0.0.0")
        if not connection.startswith(("udp:", "udpin:")):
            raise MissionError(
                "Simulation controller accepts only a loopback UDP SITL connection."
            )
        if not any(host in connection for host in allowed_hosts):
            raise MissionError(
                "Refusing non-loopback connection. This file is for SITL only."
            )

    def _request_message_rates(self) -> None:
        rates = (
            (mavutil.mavlink.MAVLINK_MSG_ID_HEARTBEAT, 4),
            (mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 20),
            (mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 10),
            (mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE, 20),
            (mavutil.mavlink.MAVLINK_MSG_ID_SYS_STATUS, 2),
            (mavutil.mavlink.MAVLINK_MSG_ID_VFR_HUD, 5),
        )
        for message_id, rate_hz in rates:
            self.master.mav.command_long_send(
                self.master.target_system,
                self.master.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0,
                message_id,
                int(1_000_000 / rate_hz),
                0,
                0,
                0,
                0,
                0,
            )

    @staticmethod
    def _parameter_name(message) -> str:
        name = message.param_id
        if isinstance(name, bytes):
            name = name.decode("ascii", errors="ignore")
        return name.rstrip("\x00")

    def _read_parameter(self, name: str, timeout_s: float = 8.0) -> float:
        parameter_name = name.encode("ascii")
        deadline = time.monotonic() + timeout_s
        next_request = 0.0

        while time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_request:
                self.master.mav.param_request_read_send(
                    self.master.target_system,
                    AUTOPILOT_COMPONENT_ID,
                    parameter_name,
                    -1,
                )
                next_request = now + 1.0

            message = self.master.recv_match(blocking=True, timeout=0.25)
            if message is None:
                continue
            self.telemetry.update(message)

            if message.get_type() != "PARAM_VALUE":
                continue
            if self._parameter_name(message) == name:
                return float(message.param_value)

        raise MissionError(f"Parameter {name} was not returned.")

    def _set_parameter(
        self,
        name: str,
        value: float,
        timeout_s: float = 8.0,
    ) -> None:
        parameter_name = name.encode("ascii")
        deadline = time.monotonic() + timeout_s
        next_send = 0.0

        while time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_send:
                self.master.mav.param_set_send(
                    self.master.target_system,
                    AUTOPILOT_COMPONENT_ID,
                    parameter_name,
                    float(value),
                    mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
                )
                next_send = now + 1.0

            message = self.master.recv_match(blocking=True, timeout=0.25)
            if message is None:
                continue
            self.telemetry.update(message)

            if message.get_type() != "PARAM_VALUE":
                continue
            if (
                self._parameter_name(message) == name
                and abs(float(message.param_value) - value) < 0.01
            ):
                return

        raise MissionError(f"Parameter {name} did not change to {value}.")

    def _verify_sitl(self) -> None:
        try:
            sim_speedup = self._read_parameter("SIM_SPEEDUP")
        except MissionError as exc:
            raise MissionError(
                "SITL verification failed: SIM_SPEEDUP was not returned. "
                "Refusing to arm because this may not be a simulator."
            ) from exc

        print(f"SITL verification passed | SIM_SPEEDUP:{sim_speedup:.2f}")

    def _verify_frame_configuration(self) -> None:
        frame_class = int(round(self._read_parameter("FRAME_CLASS")))
        frame_type = int(round(self._read_parameter("FRAME_TYPE")))
        print(
            "SITL frame configuration | "
            f"FRAME_CLASS:{frame_class} FRAME_TYPE:{frame_type}"
        )

        if frame_class == 0:
            print(
                "Applying Gazebo Iris motor layout | "
                "FRAME_CLASS:0 -> 1, FRAME_TYPE -> 1"
            )
            self._set_parameter("FRAME_CLASS", 1.0)
            self._set_parameter("FRAME_TYPE", 1.0)
            raise MissionError(
                "Gazebo Iris frame parameters were corrected to Quad-X. "
                "FRAME_CLASS requires a reboot. Enter 'reboot' in MAVProxy, "
                "then run this script again. Do not launch SITL with -w again "
                "because -w clears the saved parameters."
            )

        if frame_class != 1 or frame_type != 1:
            print(
                "Correcting Gazebo Iris motor layout | "
                f"FRAME_CLASS:{frame_class} -> 1, FRAME_TYPE:{frame_type} -> 1"
            )
            self._set_parameter("FRAME_CLASS", 1.0)
            self._set_parameter("FRAME_TYPE", 1.0)
            raise MissionError(
                "Gazebo Iris frame parameters were corrected to Quad-X. "
                "Enter 'reboot' in MAVProxy, then run this script again."
            )

    def _disable_prearm_checks(self) -> None:
        print("SIMULATION ONLY: disabling pre-arm checks")
        try:
            self._set_parameter("ARMING_CHECK", 0.0, timeout_s=2.0)
            print(
                "Simulation pre-arm checks disabled and confirmed | "
                "ARMING_CHECK:0"
            )
            return
        except MissionError:
            print(
                "ARMING_CHECK is unavailable; trying the newer "
                "ARMING_SKIPCHK parameter"
            )

        try:
            self._set_parameter("ARMING_SKIPCHK", -1.0)
        except MissionError as exc:
            raise MissionError(
                "Could not disable pre-arm checks using ARMING_CHECK or "
                "ARMING_SKIPCHK. Confirm the ArduCopter process is online "
                "and inspect arming parameters in MAVProxy."
            ) from exc

        print(
            "Simulation pre-arm checks disabled and confirmed | "
            "ARMING_SKIPCHK:-1"
        )

    def _wait_for_navigation_data(self) -> None:
        print("Waiting for local position, altitude, attitude and heartbeat...")
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            self._poll(0.20)
            if (
                self.telemetry.local is not None
                and self.telemetry.relative_alt_m is not None
                and self.telemetry.yaw_rad is not None
                and self.telemetry.heartbeat is not None
                and self.telemetry.age("LOCAL_POSITION_NED") < LOCAL_POSITION_MAX_AGE_S
            ):
                local = self.telemetry.local
                self.ground_north_m = local.north_m
                self.ground_east_m = local.east_m
                self.ground_down_m = local.down_m
                self.initial_yaw_rad = self.telemetry.yaw_rad
                print(
                    "Navigation ready | "
                    f"N:{local.north_m:.2f} E:{local.east_m:.2f} "
                    f"D:{local.down_m:.2f} "
                    f"yaw:{math.degrees(self.initial_yaw_rad):.1f} deg"
                )
                return
        raise MissionError("Required navigation telemetry did not become available.")

    def _poll(self, timeout_s: float = 0.0) -> None:
        message = self.master.recv_match(blocking=timeout_s > 0, timeout=timeout_s)
        if message is not None:
            self.telemetry.update(message)

        while True:
            message = self.master.recv_match(blocking=False)
            if message is None:
                break
            self.telemetry.update(message)

    def _send_command_long(self, command: int, *params: float) -> None:
        values = list(params) + [0.0] * (7 - len(params))
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            command,
            0,
            *values[:7],
        )

    def set_mode(self, mode_name: str, timeout_s: float = 8.0) -> None:
        mode_name = mode_name.upper()
        mode_id = self.mode_ids.get(mode_name)
        if mode_id is None:
            raise MissionError(
                f"Mode {mode_name} is unavailable. Available: "
                f"{', '.join(sorted(self.mode_ids))}"
            )

        print(f"Setting mode: {mode_name}")
        deadline = time.monotonic() + timeout_s
        next_send = 0.0
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_send:
                self.master.mav.set_mode_send(
                    self.master.target_system,
                    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                    mode_id,
                )
                next_send = now + 1.0
            self._poll(0.15)
            if (
                self.telemetry.heartbeat is not None
                and self.telemetry.heartbeat.custom_mode == mode_id
            ):
                print(f"Mode confirmed: {mode_name}")
                return
        raise MissionError(f"Mode change to {mode_name} timed out.")

    def arm(self, timeout_s: float = 15.0) -> None:
        print("Arming SITL vehicle...")
        deadline = time.monotonic() + timeout_s
        next_send = 0.0
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_send:
                self._send_command_long(
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                    1.0,
                    0.0,
                )
                next_send = now + 1.0
            self._poll(0.15)
            if self.telemetry.armed:
                print("Armed")
                return
        raise MissionError("Arming timed out. Check SITL pre-arm messages.")

    def takeoff(self) -> None:
        self.set_mode(GUIDED_MODE)
        self.arm()
        self.hold_initial_yaw()

        print(f"Autonomous takeoff started | target:{self.args.height:.2f} m")
        self._send_command_long(
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0.0,
            0.0,
            0.0,
            math.nan,
            0.0,
            0.0,
            self.args.height,
        )

        deadline = time.monotonic() + self.args.takeoff_timeout
        while time.monotonic() < deadline:
            self._poll(CONTROL_PERIOD_S)
            self._require_flight_state(GUIDED_MODE)
            self.print_status("TAKEOFF", target_error_m=None)

            altitude = self.telemetry.relative_alt_m
            local = self.telemetry.local
            if (
                altitude is not None
                and local is not None
                and altitude >= self.args.height - self.args.altitude_tolerance
                and abs(local.down_speed_mps) <= 0.25
            ):
                print(f"Takeoff height reached | altitude:{altitude:.2f} m")
                self.hold_body_point(
                    "TAKEOFF_SETTLE",
                    0.0,
                    0.0,
                    self.args.takeoff_settle,
                )
                return

        raise MissionError("Takeoff did not reach the requested height in time.")

    def hold_initial_yaw(self) -> None:
        heading_deg = math.degrees(self.initial_yaw_rad) % 360.0
        self._send_command_long(
            mavutil.mavlink.MAV_CMD_CONDITION_YAW,
            heading_deg,
            20.0,
            0.0,
            0.0,
        )
        print(f"Yaw locked to initial heading: {heading_deg:.1f} deg")

    def body_point_to_local(
        self,
        forward_m: float,
        right_m: float,
        altitude_m: Optional[float] = None,
    ) -> tuple[float, float, float]:
        yaw = self.initial_yaw_rad
        north_m = (
            self.ground_north_m
            + forward_m * math.cos(yaw)
            - right_m * math.sin(yaw)
        )
        east_m = (
            self.ground_east_m
            + forward_m * math.sin(yaw)
            + right_m * math.cos(yaw)
        )
        height_m = self.args.height if altitude_m is None else altitude_m
        down_m = self.ground_down_m - height_m
        return north_m, east_m, down_m

    def set_ground_speed(self, speed_mps: float) -> None:
        self._send_command_long(
            mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
            1.0,
            speed_mps,
            -1.0,
            0.0,
        )

    def send_position_target(
        self,
        north_m: float,
        east_m: float,
        down_m: float,
        force: bool = False,
    ) -> None:
        now = time.monotonic()
        if not force and now - self.last_setpoint_send < SETPOINT_PERIOD_S:
            return

        time_boot_ms = int((now - self.start_monotonic) * 1000) & 0xFFFFFFFF
        self.master.mav.set_position_target_local_ned_send(
            time_boot_ms,
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            POSITION_WITH_YAW_TYPE_MASK,
            north_m,
            east_m,
            down_m,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            self.initial_yaw_rad,
            0.0,
        )
        self.last_setpoint_send = now

    def move_to_body_point(self, point: RoutePoint) -> None:
        target_n, target_e, target_d = self.body_point_to_local(
            point.forward_m,
            point.right_m,
        )
        self.set_ground_speed(point.speed_mps)
        print(
            f"\n{point.label} started | "
            f"body target F:{point.forward_m:.1f} R:{point.right_m:.1f} m | "
            f"speed:{point.speed_mps:.2f} m/s"
        )

        local = self._require_local_position()
        initial_distance = math.hypot(
            target_n - local.north_m,
            target_e - local.east_m,
        )
        timeout_s = max(
            12.0,
            initial_distance / max(point.speed_mps, 0.1) + 15.0,
        )
        deadline = time.monotonic() + timeout_s
        inside_since = None

        while time.monotonic() < deadline:
            self.send_position_target(target_n, target_e, target_d)
            self._poll(CONTROL_PERIOD_S)
            self._require_flight_state(GUIDED_MODE)
            local = self._require_local_position()

            horizontal_error = math.hypot(
                target_n - local.north_m,
                target_e - local.east_m,
            )
            altitude_error = abs(target_d - local.down_m)
            arrived = (
                horizontal_error <= self.args.arrival_radius
                and altitude_error <= self.args.altitude_tolerance
                and local.horizontal_speed_mps <= self.args.arrival_speed
            )

            if arrived:
                inside_since = inside_since or time.monotonic()
                if time.monotonic() - inside_since >= ARRIVAL_HOLD_S:
                    print(
                        f"{point.label} complete | "
                        f"position error:{horizontal_error:.2f} m"
                    )
                    self.hold_local_target(
                        f"{point.label}_PAUSE",
                        target_n,
                        target_e,
                        target_d,
                        self.args.pause,
                    )
                    return
            else:
                inside_since = None

            self.print_status(point.label, horizontal_error)

        raise MissionError(f"{point.label} timed out before reaching its target.")

    def hold_body_point(
        self,
        label: str,
        forward_m: float,
        right_m: float,
        duration_s: float,
    ) -> None:
        target_n, target_e, target_d = self.body_point_to_local(
            forward_m,
            right_m,
        )
        self.hold_local_target(label, target_n, target_e, target_d, duration_s)

    def hold_local_target(
        self,
        label: str,
        target_n: float,
        target_e: float,
        target_d: float,
        duration_s: float,
    ) -> None:
        deadline = time.monotonic() + duration_s
        while time.monotonic() < deadline:
            self.send_position_target(target_n, target_e, target_d)
            self._poll(CONTROL_PERIOD_S)
            self._require_flight_state(GUIDED_MODE)
            local = self._require_local_position()
            error = math.hypot(
                target_n - local.north_m,
                target_e - local.east_m,
            )
            self.print_status(label, error)

    def simulated_vision_alignment(self) -> None:
        print("\nSurvey path complete.")
        print(
            "SIMULATED_VISION_ALIGNMENT started | "
            "known base coordinate is standing in for camera detections"
        )
        print(
            "This stage demonstrates XY correction and landing control, "
            "not the camera detector."
        )

        target_n, target_e, target_d = self.body_point_to_local(0.0, 0.0)
        self.set_ground_speed(self.args.alignment_speed)
        deadline = time.monotonic() + self.args.alignment_timeout
        centered_since = None

        while time.monotonic() < deadline:
            self.send_position_target(target_n, target_e, target_d)
            self._poll(CONTROL_PERIOD_S)
            self._require_flight_state(GUIDED_MODE)
            local = self._require_local_position()
            xy_error = math.hypot(
                target_n - local.north_m,
                target_e - local.east_m,
            )

            if (
                xy_error <= self.args.alignment_radius
                and local.horizontal_speed_mps <= self.args.arrival_speed
            ):
                centered_since = centered_since or time.monotonic()
                if (
                    time.monotonic() - centered_since
                    >= self.args.alignment_hold
                ):
                    print(
                        "SIMULATED_VISION_ALIGNMENT complete | "
                        f"XY error:{xy_error:.2f} m"
                    )
                    return
            else:
                centered_since = None

            self.print_status("VISION_XY_ALIGN_SIM", xy_error)

        raise MissionError("Base alignment timed out.")

    def controlled_descent(self) -> None:
        target_n, target_e, _ = self.body_point_to_local(0.0, 0.0)
        start_altitude = self.telemetry.relative_alt_m
        if start_altitude is None:
            raise MissionError("Altitude unavailable before controlled descent.")

        print(
            "\nCONTROLLED_DESCENT started | "
            f"{start_altitude:.2f} m -> {self.args.land_switch_height:.2f} m | "
            f"rate:{self.args.descent_rate:.2f} m/s"
        )
        started_at = time.monotonic()
        maximum_duration = (
            max(0.0, start_altitude - self.args.land_switch_height)
            / self.args.descent_rate
            + 20.0
        )

        while time.monotonic() - started_at < maximum_duration:
            elapsed = time.monotonic() - started_at
            commanded_altitude = max(
                self.args.land_switch_height,
                start_altitude - self.args.descent_rate * elapsed,
            )
            target_d = self.ground_down_m - commanded_altitude
            self.send_position_target(target_n, target_e, target_d)
            self._poll(CONTROL_PERIOD_S)
            self._require_flight_state(GUIDED_MODE)

            altitude = self.telemetry.relative_alt_m
            local = self._require_local_position()
            xy_error = math.hypot(
                target_n - local.north_m,
                target_e - local.east_m,
            )
            self.print_status(
                "CONTROLLED_DESCENT",
                xy_error,
                commanded_altitude=commanded_altitude,
            )

            if (
                altitude is not None
                and altitude <= self.args.land_switch_height + 0.05
            ):
                print(
                    f"LAND switch height reached | altitude:{altitude:.2f} m"
                )
                self.set_mode(LAND_MODE)
                self.wait_until_landed()
                return

        raise MissionError("Controlled descent timed out.")

    def wait_until_landed(self) -> None:
        print("LAND mode active | waiting for touchdown and automatic disarm")
        deadline = time.monotonic() + self.args.land_timeout
        while time.monotonic() < deadline:
            self._poll(0.15)
            self.print_status("LAND", target_error_m=None)
            if not self.telemetry.armed:
                altitude = self.telemetry.relative_alt_m
                altitude_text = "N/A" if altitude is None else f"{altitude:.2f} m"
                print(f"Landed and disarmed | altitude:{altitude_text}")
                return
        raise MissionError("LAND did not disarm before timeout.")

    def print_status(
        self,
        stage: str,
        target_error_m: Optional[float],
        commanded_altitude: Optional[float] = None,
    ) -> None:
        now = time.monotonic()
        if now - self.last_status_print < self.args.telemetry_period:
            return
        self.last_status_print = now

        local = self.telemetry.local
        if local is None:
            position_text = "N/E/D:N/A"
            speed_text = "speed:N/A"
        else:
            position_text = (
                f"N:{local.north_m:.2f} E:{local.east_m:.2f} "
                f"D:{local.down_m:.2f}"
            )
            speed_text = f"speed:{local.horizontal_speed_mps:.2f}m/s"

        altitude = self.telemetry.relative_alt_m
        altitude_text = "N/A" if altitude is None else f"{altitude:.2f}m"
        yaw_text = (
            "N/A"
            if self.telemetry.yaw_rad is None
            else f"{math.degrees(self.telemetry.yaw_rad):.1f}deg"
        )
        battery_text = (
            "N/A"
            if self.telemetry.battery_v is None
            else f"{self.telemetry.battery_v:.2f}V"
        )
        throttle_text = (
            "N/A"
            if self.telemetry.throttle_percent is None
            else f"{self.telemetry.throttle_percent}%"
        )
        error_text = (
            ""
            if target_error_m is None
            else f" | XYerr:{target_error_m:.2f}m"
        )
        command_alt_text = (
            ""
            if commanded_altitude is None
            else f" | alt_cmd:{commanded_altitude:.2f}m"
        )

        print(
            f"[{stage}] mode:{self.telemetry.mode} "
            f"armed:{self.telemetry.armed} | "
            f"alt:{altitude_text}{command_alt_text} | "
            f"{position_text} | {speed_text}{error_text} | "
            f"yaw:{yaw_text} | throttle:{throttle_text} | "
            f"battery:{battery_text}"
        )

    def _require_local_position(self) -> LocalState:
        if (
            self.telemetry.local is None
            or self.telemetry.age("LOCAL_POSITION_NED") > LOCAL_POSITION_MAX_AGE_S
        ):
            raise MissionError("LOCAL_POSITION_NED is unavailable or stale.")
        return self.telemetry.local

    def _require_flight_state(self, required_mode: str) -> None:
        if not self.telemetry.armed:
            raise MissionError("Vehicle disarmed unexpectedly.")
        if self.telemetry.mode.upper() != required_mode.upper():
            raise MissionError(
                f"Unexpected mode change: {self.telemetry.mode}; "
                f"expected {required_mode}."
            )
        self._require_local_position()

    def emergency_land(self, reason: str) -> None:
        print(f"\nMISSION ABORT: {reason}")
        if self.master is None:
            return
        self._poll(0.05)
        if not self.telemetry.armed:
            return

        print("Requesting LAND. No force-disarm command will be sent.")
        try:
            self.set_mode(LAND_MODE, timeout_s=5.0)
        except MissionError as exc:
            print(f"LAND mode request failed: {exc}")
            return

        try:
            self.wait_until_landed()
        except MissionError as exc:
            print(f"Landing monitor ended: {exc}")

    def run(self) -> None:
        self.print_route()
        self.connect()

        print("Simulation-only controller ready.")
        print(
            "Estimator note: this stock Gazebo Iris SITL currently uses "
            "simulated GPS to produce LOCAL_POSITION_NED. The route controller "
            "uses local NED coordinates, but this run is not a GPS-denied "
            "estimator demonstration."
        )
        command = input("mission> ").strip().lower()
        if command != "start":
            raise MissionError("Mission not started. Enter exactly: start")

        self.takeoff()

        for point in self.route():
            self.move_to_body_point(point)

        self.simulated_vision_alignment()
        self.controlled_descent()
        print("\nSITL SURVEY MISSION COMPLETE")


def positive_float(value: str) -> float:
    result = float(value)
    if result <= 0:
        raise argparse.ArgumentTypeError("value must be greater than zero")
    return result


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Simulation-only three-lane survey mission for ArduCopter SITL."
    )
    parser.add_argument("--connection", default=DEFAULT_CONNECTION)
    parser.add_argument("--height", type=positive_float, default=2.5)
    parser.add_argument("--forward-speed", type=positive_float, default=0.50)
    parser.add_argument("--lane-speed", type=positive_float, default=0.75)
    parser.add_argument("--return-speed", type=positive_float, default=0.60)
    parser.add_argument("--pause", type=positive_float, default=1.5)
    parser.add_argument("--arrival-radius", type=positive_float, default=0.25)
    parser.add_argument("--arrival-speed", type=positive_float, default=0.30)
    parser.add_argument("--altitude-tolerance", type=positive_float, default=0.20)
    parser.add_argument("--takeoff-settle", type=positive_float, default=2.0)
    parser.add_argument("--takeoff-timeout", type=positive_float, default=35.0)
    parser.add_argument("--alignment-speed", type=positive_float, default=0.25)
    parser.add_argument("--alignment-radius", type=positive_float, default=0.12)
    parser.add_argument("--alignment-hold", type=positive_float, default=2.0)
    parser.add_argument("--alignment-timeout", type=positive_float, default=20.0)
    parser.add_argument("--descent-rate", type=positive_float, default=0.25)
    parser.add_argument("--land-switch-height", type=positive_float, default=0.5)
    parser.add_argument("--land-timeout", type=positive_float, default=45.0)
    parser.add_argument("--connect-timeout", type=positive_float, default=30.0)
    parser.add_argument("--telemetry-period", type=positive_float, default=1.0)
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Print the route without connecting to SITL.",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    mission = SitlSurveyMission(args)

    if args.dry_run:
        mission.print_route()
        return 0

    try:
        mission.run()
        return 0
    except KeyboardInterrupt:
        mission.emergency_land("Keyboard interrupt")
        return 130
    except (MissionError, OSError, ValueError) as exc:
        mission.emergency_land(str(exc))
        return 1
    finally:
        mission.close()


if __name__ == "__main__":
    sys.exit(main())
