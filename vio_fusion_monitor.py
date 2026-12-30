#!/usr/bin/env python3
"""Monitor VIO input and Cube EKF/local-position output over MAVLink.

Run this on a spare mavlink-router UDP endpoint.  It does not arm, command,
or change parameters.  It only listens and prints the messages needed to
answer: "Is VIO reaching the Cube, and is Cube publishing fused local NED?"
"""

from __future__ import annotations

import argparse
import math
import time
from dataclasses import dataclass
from typing import Any

from pymavlink import mavutil


DEFAULT_CONNECT = "udpin:127.0.0.1:14541"
DEFAULT_SOURCE_SYSTEM = 247
DEFAULT_SOURCE_COMPONENT = 26
AUTOPILOT_COMPONENT_ID = 1
BLOCKED_SOURCE_COMPONENTS = {1, 197}
EXTERNAL_NAV_TYPES = {
    "ODOMETRY",
    "VISION_POSITION_ESTIMATE",
    "VISION_SPEED_ESTIMATE",
    "GLOBAL_VISION_POSITION_ESTIMATE",
}
OUTPUT_TYPES = {
    "LOCAL_POSITION_NED",
    "EKF_STATUS_REPORT",
    "ATTITUDE",
    "DISTANCE_SENSOR",
    "SYS_STATUS",
    "HEARTBEAT",
}


@dataclass
class TimedMessage:
    msg: Any
    t: float
    count: int = 1

    def age(self) -> float:
        return time.monotonic() - self.t


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Listen-only VIO/EKF fusion monitor for Cube."
    )
    parser.add_argument("--connect", default=DEFAULT_CONNECT)
    parser.add_argument("--source-system", type=int, default=DEFAULT_SOURCE_SYSTEM)
    parser.add_argument("--source-component", type=int, default=DEFAULT_SOURCE_COMPONENT)
    parser.add_argument("--print-period", type=float, default=0.5)
    parser.add_argument("--heartbeat-timeout", type=float, default=10.0)
    return parser


def validate_args(args: argparse.Namespace) -> None:
    if args.source_component in BLOCKED_SOURCE_COMPONENTS:
        raise ValueError("Do not use source component id 1 or 197.")
    if not 0 < args.source_system <= 255:
        raise ValueError("--source-system must be 1..255")
    if not 0 < args.source_component <= 255:
        raise ValueError("--source-component must be 1..255")


def fmt_age(item: TimedMessage | None) -> str:
    if item is None:
        return "never"
    return f"{item.age():.2f}s"


def get_xyz(msg: Any) -> tuple[float | None, float | None, float | None]:
    return (
        getattr(msg, "x", None),
        getattr(msg, "y", None),
        getattr(msg, "z", None),
    )


def get_vel(msg: Any) -> tuple[float | None, float | None, float | None]:
    return (
        getattr(msg, "vx", None),
        getattr(msg, "vy", None),
        getattr(msg, "vz", None),
    )


def ekf_flags_text(flags: int) -> str:
    mav = mavutil.mavlink
    names = []
    flag_map = [
        ("att", getattr(mav, "EKF_ATTITUDE", 1)),
        ("hvel", getattr(mav, "EKF_VELOCITY_HORIZ", 2)),
        ("vvel", getattr(mav, "EKF_VELOCITY_VERT", 4)),
        ("hpos_rel", getattr(mav, "EKF_POS_HORIZ_REL", 8)),
        ("hpos_abs", getattr(mav, "EKF_POS_HORIZ_ABS", 16)),
        ("vpos_abs", getattr(mav, "EKF_POS_VERT_ABS", 32)),
        ("vpos_agl", getattr(mav, "EKF_POS_VERT_AGL", 64)),
        ("const_pos", getattr(mav, "EKF_CONST_POS_MODE", 128)),
    ]
    for label, bit in flag_map:
        if flags & bit:
            names.append(label)
    return ",".join(names) if names else "none"


def print_external_nav(latest: dict[str, TimedMessage]) -> None:
    seen = [name for name in EXTERNAL_NAV_TYPES if name in latest]
    if not seen:
        print("VIO input: none seen yet")
        return
    for name in sorted(seen):
        item = latest[name]
        msg = item.msg
        x, y, z = get_xyz(msg)
        vx, vy, vz = get_vel(msg)
        quality = getattr(msg, "quality", None)
        reset_counter = getattr(msg, "reset_counter", None)
        frame_id = getattr(msg, "frame_id", None)
        child_frame_id = getattr(msg, "child_frame_id", None)
        parts = [
            f"{name}: age:{item.age():.2f}s count:{item.count}",
        ]
        if x is not None:
            parts.append(f"pos x:{x:.2f} y:{y:.2f} z:{z:.2f}")
        if vx is not None:
            parts.append(f"vel vx:{vx:.2f} vy:{vy:.2f} vz:{vz:.2f}")
        if quality is not None:
            parts.append(f"quality:{quality}")
        if reset_counter is not None:
            parts.append(f"reset:{reset_counter}")
        if frame_id is not None:
            parts.append(f"frame:{frame_id}/{child_frame_id}")
        print("VIO input | " + " | ".join(parts))


def print_cube_output(latest: dict[str, TimedMessage]) -> None:
    lpn = latest.get("LOCAL_POSITION_NED")
    if lpn is None:
        print("Cube local NED: none seen yet")
    else:
        msg = lpn.msg
        print(
            "Cube local NED | "
            f"age:{lpn.age():.2f}s count:{lpn.count} | "
            f"N:{msg.x:.2f} E:{msg.y:.2f} D:{msg.z:.2f} | "
            f"Vn:{msg.vx:.2f} Ve:{msg.vy:.2f} Vd:{msg.vz:.2f}"
        )

    ekf = latest.get("EKF_STATUS_REPORT")
    if ekf is None:
        print("Cube EKF: none seen yet")
    else:
        flags = int(getattr(ekf.msg, "flags", 0))
        print(
            "Cube EKF | "
            f"age:{ekf.age():.2f}s flags:{flags} [{ekf_flags_text(flags)}] | "
            f"vel_var:{getattr(ekf.msg, 'velocity_variance', math.nan):.3f} "
            f"pos_h_var:{getattr(ekf.msg, 'pos_horiz_variance', math.nan):.3f} "
            f"pos_v_var:{getattr(ekf.msg, 'pos_vert_variance', math.nan):.3f}"
        )

    rng = latest.get("DISTANCE_SENSOR")
    if rng is not None:
        print(
            "Rangefinder | "
            f"age:{rng.age():.2f}s current:{rng.msg.current_distance / 100.0:.2f}m "
            f"orientation:{getattr(rng.msg, 'orientation', None)}"
        )


def request_rates(master: mavutil.mavfile) -> None:
    rate_map = {
        mavutil.mavlink.MAVLINK_MSG_ID_HEARTBEAT: 2,
        mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED: 10,
        mavutil.mavlink.MAVLINK_MSG_ID_EKF_STATUS_REPORT: 5,
        mavutil.mavlink.MAVLINK_MSG_ID_DISTANCE_SENSOR: 5,
        mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE: 5,
        mavutil.mavlink.MAVLINK_MSG_ID_SYS_STATUS: 2,
        mavutil.mavlink.MAVLINK_MSG_ID_ODOMETRY: 10,
        mavutil.mavlink.MAVLINK_MSG_ID_VISION_POSITION_ESTIMATE: 10,
        mavutil.mavlink.MAVLINK_MSG_ID_VISION_SPEED_ESTIMATE: 10,
    }
    for msg_id, hz in rate_map.items():
        master.mav.command_long_send(
            master.target_system,
            AUTOPILOT_COMPONENT_ID,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
            0,
            float(msg_id),
            1_000_000.0 / hz,
            0,
            0,
            0,
            0,
            0,
        )


def main() -> int:
    args = build_parser().parse_args()
    validate_args(args)
    print(f"Connecting on {args.connect} ...")
    master = mavutil.mavlink_connection(
        args.connect,
        source_system=args.source_system,
        source_component=args.source_component,
        autoreconnect=True,
    )
    heartbeat = master.wait_heartbeat(timeout=args.heartbeat_timeout)
    if heartbeat is None:
        print("ERROR: no heartbeat from Cube.")
        return 1
    print(
        "Heartbeat OK | "
        f"system:{master.target_system} component:{master.target_component} "
        f"mode:{mavutil.mode_string_v10(heartbeat)} "
        f"our_source:{args.source_system}/{args.source_component}"
    )
    request_rates(master)

    latest: dict[str, TimedMessage] = {
        "HEARTBEAT": TimedMessage(heartbeat, time.monotonic())
    }
    last_print = 0.0
    types = list(EXTERNAL_NAV_TYPES | OUTPUT_TYPES)
    try:
        while True:
            msg = master.recv_match(type=types, blocking=True, timeout=0.2)
            if msg is not None:
                name = msg.get_type()
                prev = latest.get(name)
                latest[name] = TimedMessage(
                    msg, time.monotonic(), 1 if prev is None else prev.count + 1
                )

            now = time.monotonic()
            if now - last_print >= args.print_period:
                print("\n--- VIO / Cube Fusion Monitor ---")
                print_external_nav(latest)
                print_cube_output(latest)
                print(
                    "Ages | "
                    f"VIO:{min((fmt_age(latest.get(n)) for n in EXTERNAL_NAV_TYPES), default='never')} "
                    f"LocalNED:{fmt_age(latest.get('LOCAL_POSITION_NED'))} "
                    f"EKF:{fmt_age(latest.get('EKF_STATUS_REPORT'))}"
                )
                last_print = now
    except KeyboardInterrupt:
        print("\nMonitor stopped.")
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
