#!/usr/bin/env python3
"""Small pymavlink motor-test utility for props-off link verification.

This script is intentionally separate from mission_v2.py.  It only verifies
that pymavlink can talk to the Cube through mavlink-router and that command
acks come back.  Keep props removed for every test.
"""

from __future__ import annotations

import argparse
import sys
import time

from pymavlink import mavutil


DEFAULT_CONNECT = "udpin:127.0.0.1:14552"
DEFAULT_SOURCE_SYSTEM = 246
DEFAULT_SOURCE_COMPONENT = 25
BLOCKED_SOURCE_COMPONENTS = {1, 197}


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Props-off pymavlink motor test through mavlink-router."
    )
    parser.add_argument(
        "--connect",
        default=DEFAULT_CONNECT,
        help=f"MAVLink endpoint. Default: {DEFAULT_CONNECT}",
    )
    parser.add_argument(
        "--source-system",
        type=int,
        default=DEFAULT_SOURCE_SYSTEM,
        help=f"Our MAVLink source system id. Default: {DEFAULT_SOURCE_SYSTEM}",
    )
    parser.add_argument(
        "--source-component",
        type=int,
        default=DEFAULT_SOURCE_COMPONENT,
        help=f"Our MAVLink source component id. Default: {DEFAULT_SOURCE_COMPONENT}",
    )
    parser.add_argument(
        "--motor",
        type=int,
        default=1,
        help="Motor number to test, ArduPilot motor-test sequence number. Default: 1",
    )
    parser.add_argument(
        "--all",
        action="store_true",
        help="Test motors 1 to --motor-count one by one.",
    )
    parser.add_argument(
        "--motor-count",
        type=int,
        default=4,
        help="Number of motors when using --all. Default: 4",
    )
    parser.add_argument(
        "--percent",
        type=float,
        default=8.0,
        help="Motor-test throttle percent. Keep low with props off. Default: 8",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=1.5,
        help="Seconds per motor test. Default: 1.5",
    )
    parser.add_argument(
        "--heartbeat-only",
        action="store_true",
        help="Only connect and print heartbeat. Do not send motor command.",
    )
    parser.add_argument(
        "--ack-timeout",
        type=float,
        default=5.0,
        help="Seconds to wait for COMMAND_ACK. Default: 5",
    )
    return parser


def validate_args(args: argparse.Namespace) -> None:
    if args.source_component in BLOCKED_SOURCE_COMPONENTS:
        raise ValueError(
            "Do not use source component id 1 or 197. "
            "Use the default source component 25 unless you have a reason."
        )
    if args.source_system <= 0 or args.source_system > 255:
        raise ValueError("--source-system must be 1..255")
    if args.source_component <= 0 or args.source_component > 255:
        raise ValueError("--source-component must be 1..255")
    if args.motor < 1:
        raise ValueError("--motor must be 1 or higher")
    if args.motor_count < 1:
        raise ValueError("--motor-count must be 1 or higher")
    if not 0 < args.percent <= 20:
        raise ValueError("--percent must be >0 and <=20 for this safe test script")
    if not 0 < args.duration <= 5:
        raise ValueError("--duration must be >0 and <=5")


def connect(args: argparse.Namespace) -> mavutil.mavfile:
    print(f"Connecting on {args.connect} ...")
    master = mavutil.mavlink_connection(
        args.connect,
        source_system=args.source_system,
        source_component=args.source_component,
        autoreconnect=True,
    )
    heartbeat = master.wait_heartbeat(timeout=10)
    if heartbeat is None:
        raise RuntimeError("No heartbeat received within 10 seconds.")

    print(
        "Heartbeat OK | "
        f"target_system:{master.target_system} "
        f"target_component:{master.target_component} "
        f"mode:{mavutil.mode_string_v10(heartbeat)} "
        f"our_source:{args.source_system}/{args.source_component}"
    )
    return master


def wait_ack(master: mavutil.mavfile, command: int, timeout_s: float) -> str:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        msg = master.recv_match(type="COMMAND_ACK", blocking=True, timeout=0.3)
        if msg is None:
            continue
        if getattr(msg, "command", None) != command:
            continue
        result = int(getattr(msg, "result", -1))
        result_name = mavutil.mavlink.enums["MAV_RESULT"].get(result)
        return result_name.name if result_name else f"UNKNOWN_RESULT_{result}"
    return "NO_ACK"


def send_motor_test(
    master: mavutil.mavfile,
    motor_number: int,
    percent: float,
    duration_s: float,
    ack_timeout_s: float,
) -> None:
    print(
        f"Motor test request | motor:{motor_number} "
        f"percent:{percent:.1f}% duration:{duration_s:.1f}s"
    )
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_DO_MOTOR_TEST,
        0,
        float(motor_number),
        float(mavutil.mavlink.MOTOR_TEST_THROTTLE_PERCENT),
        float(percent),
        float(duration_s),
        0.0,
        float(mavutil.mavlink.MOTOR_TEST_ORDER_DEFAULT),
        0.0,
    )
    ack = wait_ack(master, mavutil.mavlink.MAV_CMD_DO_MOTOR_TEST, ack_timeout_s)
    print(f"Motor test ACK | motor:{motor_number} result:{ack}")


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()
    try:
        validate_args(args)
        master = connect(args)
        if args.heartbeat_only:
            print("Heartbeat-only test complete. No motor command was sent.")
            return 0

        print("PROPS OFF ONLY. Press Ctrl-C now if props are installed.")
        time.sleep(3.0)

        if args.all:
            for motor in range(1, args.motor_count + 1):
                send_motor_test(
                    master, motor, args.percent, args.duration, args.ack_timeout
                )
                time.sleep(1.0)
        else:
            send_motor_test(
                master, args.motor, args.percent, args.duration, args.ack_timeout
            )
        print("Motor-test script finished.")
        return 0
    except KeyboardInterrupt:
        print("\nStopped by user.")
        return 130
    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
