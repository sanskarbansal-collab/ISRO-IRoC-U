import collections
import collections.abc

collections.MutableMapping = collections.abc.MutableMapping

from dronekit import connect
import argparse
import json
import logging
import select
import socket
import sys
import time


logging.getLogger("dronekit").setLevel(logging.CRITICAL)

DEFAULT_CONNECTION_STRING = "udp:127.0.0.1:14550"
BAUD_RATE = 115200

RC_ROLL_CHANNEL = "1"
RC_PITCH_CHANNEL = "2"
RC_THROTTLE_CHANNEL = "3"
RC_YAW_CHANNEL = "4"

RC_DEADBAND_PWM = 90
PRINT_PERIOD_S = 1.0
FLOWHOLD_HOLD_BEFORE_PATH_S = 10.0
THROTTLE_LOW_PWM = 1100
VISION_UDP_HOST = "0.0.0.0"
VISION_UDP_PORT = 14650
VISION_TARGET_STALE_S = 1.0
FINAL_LAND_HEIGHT_M = 0.5

MISSION_PHASES = (
    "takeoff to 0.5 m",
    "switch/hold in FlowHold",
    "move right",
    "move forward",
    "move right",
    "move back",
    "move left to base axis",
    "descend in FlowHold",
    "switch to LAND near 0.5 m",
    "landed / throttle low",
)


def clamp(value, low, high):
    return max(low, min(high, value))


def read_stdin_command():
    readable, _, _ = select.select([sys.stdin], [], [], 0)
    if not readable:
        return None
    return sys.stdin.readline().strip().lower()


def format_optional_float(value, suffix, decimals=2):
    if value is None:
        return "N/A"
    return f"{value:.{decimals}f} {suffix}"


class MissionMonitor:
    def __init__(
        self,
        connection_string,
        pitch_forward_low=True,
        print_period_s=PRINT_PERIOD_S,
        vision_host=VISION_UDP_HOST,
        vision_port=VISION_UDP_PORT,
    ):
        self.connection_string = connection_string
        self.pitch_forward_low = pitch_forward_low
        self.print_period_s = print_period_s
        self.vision_host = vision_host
        self.vision_port = vision_port
        self.vehicle = None
        self.vision_socket = None
        self.last_vision_target = None
        self.baseline = {}
        self.phase_index = 0
        self.last_mode = None
        self.last_armed = None
        self.last_command = None
        self.last_phase = None
        self.started = False
        self.stage = "WAITING_FOR_ARM"
        self.flowhold_enter_time = None
        self.path_started = False
        self.basestation_detected = False
        self.land_ready_announced = False
        self.throttle_low_seen = False
        self.land_started = False

    def connect_vehicle(self):
        print(f"Connecting monitor to Pixhawk on {self.connection_string}...")
        self.vehicle = connect(
            self.connection_string,
            baud=BAUD_RATE,
            wait_ready=False,
            heartbeat_timeout=60,
        )

        while not self.vehicle.last_heartbeat:
            print("Waiting for heartbeat...")
            time.sleep(1)

        print("Connected. This monitor is read-only and sends no flight commands.")
        self.setup_vision_udp()
        self.capture_baseline()

    def close(self):
        if self.vision_socket is not None:
            try:
                self.vision_socket.close()
            except Exception:
                pass
        if self.vehicle is not None:
            try:
                self.vehicle.close()
            except Exception:
                pass

    def setup_vision_udp(self):
        try:
            self.vision_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.vision_socket.setblocking(False)
            self.vision_socket.bind((self.vision_host, self.vision_port))
            print(f"Vision UDP listener ready on {self.vision_host}:{self.vision_port}")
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

        if time.time() - self.last_vision_target["received_time"] > VISION_TARGET_STALE_S:
            return None

        return self.last_vision_target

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

    def capture_baseline(self):
        self.baseline = {}
        for channel in (RC_ROLL_CHANNEL, RC_PITCH_CHANNEL, RC_THROTTLE_CHANNEL, RC_YAW_CHANNEL):
            value = self.get_rc_channel(channel)
            if value is not None:
                self.baseline[channel] = value

        if not self.baseline:
            print("RC baseline unavailable. Stick-direction detection may not work.")
            return

        readable = ", ".join(
            f"CH{channel}:{value}" for channel, value in sorted(self.baseline.items())
        )
        print(f"RC neutral baseline captured: {readable}")
        print("Enter command to start the mission: start")
        print("Other commands: auto=start path label, b=baseline, q=quit.")

    def height_m(self):
        try:
            height = float(self.vehicle.rangefinder.distance)
        except Exception:
            return None

        if height <= 0:
            return None
        return height

    def battery_v(self):
        try:
            voltage = self.vehicle.battery.voltage
        except Exception:
            return None

        if voltage is None or voltage < 5.0:
            return None
        return voltage

    def battery_current_a(self):
        try:
            return self.vehicle.battery.current
        except Exception:
            return None

    def battery_level_pct(self):
        try:
            return self.vehicle.battery.level
        except Exception:
            return None

    def system_status(self):
        try:
            return self.vehicle.system_status.state
        except Exception:
            return "UNKNOWN"

    def mode_name(self):
        try:
            return self.vehicle.mode.name
        except Exception:
            return "UNKNOWN"

    def is_armed(self):
        try:
            return bool(self.vehicle._master.motors_armed())
        except Exception:
            try:
                return bool(self.vehicle.armed)
            except Exception:
                return False

    def attitude_deg(self):
        try:
            roll_deg = self.vehicle.attitude.roll * 57.2957795
            pitch_deg = self.vehicle.attitude.pitch * 57.2957795
            yaw_deg = self.vehicle.attitude.yaw * 57.2957795
            return roll_deg, pitch_deg, yaw_deg
        except Exception:
            return None, None, None

    def throttle_percent(self, throttle_pwm):
        if throttle_pwm is None:
            return None
        return clamp((throttle_pwm - 1000) / 10.0, 0.0, 100.0)

    def infer_axis(self, channel):
        baseline = self.baseline.get(channel)
        value = self.get_rc_channel(channel)
        if baseline is None or value is None:
            return 0, value

        delta = value - baseline
        if abs(delta) < RC_DEADBAND_PWM:
            return 0, value

        return delta, value

    def infer_rc_command(self):
        roll_delta, roll_pwm = self.infer_axis(RC_ROLL_CHANNEL)
        pitch_delta, pitch_pwm = self.infer_axis(RC_PITCH_CHANNEL)
        throttle_pwm = self.get_rc_channel(RC_THROTTLE_CHANNEL)

        commands = []

        if roll_delta > 0:
            commands.append("RIGHT")
        elif roll_delta < 0:
            commands.append("LEFT")

        if pitch_delta != 0:
            forward = pitch_delta < 0 if self.pitch_forward_low else pitch_delta > 0
            commands.append("FORWARD" if forward else "BACK")

        if not commands:
            commands.append("CENTER/HOLD")

        if throttle_pwm is not None:
            if throttle_pwm <= 1150:
                commands.append("THROTTLE_LOW")
            elif throttle_pwm >= 1700:
                commands.append("THROTTLE_HIGH")

        return "+".join(commands), roll_pwm, pitch_pwm, throttle_pwm

    def active_phase(self):
        return MISSION_PHASES[self.phase_index]

    def next_phase(self):
        self.phase_index = min(self.phase_index + 1, len(MISSION_PHASES) - 1)
        print(f"Phase -> {self.active_phase()}")

    def previous_phase(self):
        self.phase_index = max(self.phase_index - 1, 0)
        print(f"Phase -> {self.active_phase()}")

    def is_flowhold_mode(self, mode):
        return mode.upper().replace("_", "") == "FLOWHOLD"

    def is_land_mode(self, mode):
        return mode.upper() == "LAND"

    def telemetry_snapshot(self):
        mode = self.mode_name()
        armed = self.is_armed()
        system_status = self.system_status()
        height = self.height_m()
        battery = self.battery_v()
        battery_current = self.battery_current_a()
        battery_level = self.battery_level_pct()
        roll_deg, pitch_deg, yaw_deg = self.attitude_deg()
        command, roll_pwm, pitch_pwm, throttle_pwm = self.infer_rc_command()
        yaw_pwm = self.get_rc_channel(RC_YAW_CHANNEL)
        throttle_pct = self.throttle_percent(throttle_pwm)

        return {
            "mode": mode,
            "armed": armed,
            "system_status": system_status,
            "height": height,
            "battery": battery,
            "battery_current": battery_current,
            "battery_level": battery_level,
            "roll_deg": roll_deg,
            "pitch_deg": pitch_deg,
            "yaw_deg": yaw_deg,
            "command": command,
            "roll_pwm": roll_pwm,
            "pitch_pwm": pitch_pwm,
            "throttle_pwm": throttle_pwm,
            "yaw_pwm": yaw_pwm,
            "throttle_pct": throttle_pct,
        }

    def update_stage(self, data):
        if not self.started:
            return True

        mode = data["mode"]
        armed = data["armed"]
        height = data["height"]
        throttle_pwm = data["throttle_pwm"]
        vision_target = self.latest_vision_target()

        if self.stage == "WAITING_FOR_ARM" and armed:
            self.stage = "TAKEOFF"
            self.phase_index = 0
            print("\nTAKEOFF_MONITOR_STARTED")
            print("Arm detected. Printing LiDAR, throttle, height, mode, and RC values.")

        if self.stage in ("TAKEOFF", "WAITING_FOR_ARM") and self.is_flowhold_mode(mode):
            self.stage = "FLOWHOLD_HOLD"
            self.phase_index = 1
            self.flowhold_enter_time = time.time()
            print("\nFLOWHOLD_DETECTED")
            print(f"Holding monitor for {FLOWHOLD_HOLD_BEFORE_PATH_S:.0f}s before path phase.")

        if self.stage == "FLOWHOLD_HOLD":
            elapsed = time.time() - self.flowhold_enter_time
            if elapsed >= FLOWHOLD_HOLD_BEFORE_PATH_S:
                self.start_path_phase()

        if (
            self.stage in ("FLOWHOLD_HOLD", "PATH_ACTIVE")
            and vision_target is not None
            and vision_target.get("locked")
            and not self.basestation_detected
        ):
            self.start_alignment_phase(vision_target)

        if (
            height is not None
            and height <= FINAL_LAND_HEIGHT_M
            and self.stage == "VISION_ALIGN"
            and not self.land_ready_announced
        ):
            self.land_ready_announced = True
            print("\nFINAL_LAND_HEIGHT_REACHED")
            print("Height is <= 0.5 m. LAND mode can be selected when ready.")

        if self.stage in ("FLOWHOLD_HOLD", "PATH_ACTIVE", "VISION_ALIGN") and self.is_land_mode(mode):
            self.stage = "LANDING"
            self.phase_index = 8
            self.land_started = True
            print("\nPATH_DONE")
            print("LAND_MODE_DETECTED")
            print("DESCENT_STARTED. Printing height, throttle, mode, and landing telemetry.")

        if self.stage == "LANDING" and throttle_pwm is not None and throttle_pwm <= THROTTLE_LOW_PWM:
            if not self.throttle_low_seen:
                print("THROTTLE_LOW_DETECTED")
            self.throttle_low_seen = True

        if self.stage == "LANDING" and not armed and self.throttle_low_seen:
            self.stage = "COMPLETE"
            self.phase_index = len(MISSION_PHASES) - 1
            print("\nMISSION_MONITOR_COMPLETE")
            print("Vehicle disarmed. Script ended.")
            return False

        if self.stage == "LANDING" and not armed and not self.throttle_low_seen:
            print("Vehicle disarmed, waiting for throttle to reach low/zero before ending monitor.")

        return True

    def start_monitor(self):
        if self.started:
            print("Mission console already started.")
            return

        self.started = True
        self.stage = "WAITING_FOR_ARM"
        self.phase_index = 0
        self.last_mode = None
        self.last_armed = None
        self.last_command = None
        self.last_phase = None
        print("\nMISSION_CONSOLE_STARTED")
        print("Waiting for arm. Takeoff monitor will start when the vehicle arms.")

    def start_path_phase(self):
        if self.path_started:
            return
        self.path_started = True
        self.stage = "PATH_ACTIVE"
        self.phase_index = 2
        print("\nPATH_STARTED")
        print("Mission path monitor active: right -> forward -> right -> back -> left.")
        print("During this phase the monitor prints LiDAR/height slowly until LAND mode is detected.")

    def start_alignment_phase(self, vision_target):
        self.basestation_detected = True
        self.stage = "VISION_ALIGN"
        self.phase_index = 7
        print("\nBASESTATION_DETECTED")
        print(
            "XY_ALIGNMENT_MONITOR_STARTED. Terminal 2 prints camera offsets, "
            "LiDAR height, and throttle."
        )
        command = vision_target.get("command", "UNKNOWN")
        print(f"Initial vision correction command: {command}")

    def print_status(self):
        data = self.telemetry_snapshot()
        mode = data["mode"]
        armed = data["armed"]
        system_status = data["system_status"]
        height = data["height"]
        battery = data["battery"]
        battery_current = data["battery_current"]
        battery_level = data["battery_level"]
        roll_deg = data["roll_deg"]
        pitch_deg = data["pitch_deg"]
        yaw_deg = data["yaw_deg"]
        command = data["command"]
        roll_pwm = data["roll_pwm"]
        pitch_pwm = data["pitch_pwm"]
        throttle_pwm = data["throttle_pwm"]
        yaw_pwm = data["yaw_pwm"]
        throttle_pct = data["throttle_pct"]

        flowhold_label = "FLOWHOLD" if mode.upper().replace("_", "") == "FLOWHOLD" else mode
        height_text = f"{height:.2f} m" if height is not None else "None"
        battery_text = format_optional_float(battery, "V")
        current_text = format_optional_float(battery_current, "A")
        level_text = f"{battery_level}%" if battery_level is not None else "N/A"
        throttle_text = f"{throttle_pwm} ({throttle_pct:.0f}%)" if throttle_pct is not None else "None"
        attitude_text = (
            f"roll:{roll_deg:.1f} pitch:{pitch_deg:.1f} yaw:{yaw_deg:.1f} deg"
            if roll_deg is not None
            else "roll:None pitch:None yaw:None"
        )
        battery_parts = [f"Voltage:{battery_text}"]
        if battery_current is not None:
            battery_parts.append(f"Current:{current_text}")
        if battery_level is not None:
            battery_parts.append(f"Level:{level_text}")
        battery_line = " | ".join(battery_parts)
        vision_target = self.latest_vision_target()

        if not self.started:
            print(
                "\n"
                f"Mission console ready | Mode:{flowhold_label} | Armed:{armed} | "
                f"LiDAR:{height_text} | Throttle:{throttle_text}\n"
                "Enter command to start the mission: start"
            )
            return

        self.print_events(mode, armed, command)

        if self.stage == "WAITING_FOR_ARM":
            print(
                "\n"
                f"Waiting for arm | Mode:{flowhold_label} | Armed:{armed} | "
                f"LiDAR:{height_text} | Throttle:{throttle_text}"
            )
            return

        if self.stage == "TAKEOFF":
            print(
                "\n"
                f"Takeoff monitor | Mode:{flowhold_label} | Armed:{armed} | "
                f"LiDAR:{height_text} | H:{height_text} | Throttle:{throttle_text}"
            )
            return

        if self.stage == "FLOWHOLD_HOLD":
            remaining = max(0.0, FLOWHOLD_HOLD_BEFORE_PATH_S - (time.time() - self.flowhold_enter_time))
            print(
                "\n"
                f"FlowHold hold | starting path in {remaining:.0f}s | "
                f"LiDAR:{height_text} | Mode:{flowhold_label} | Throttle:{throttle_text}"
            )
            return

        if self.stage == "PATH_ACTIVE":
            print(
                "\n"
                f"Path active | Mode:{flowhold_label} | LiDAR:{height_text}"
            )
            return

        if self.stage == "VISION_ALIGN":
            vision_text = self.format_vision_target(vision_target)
            print(
                "\n"
                f"XY alignment monitor | Mode:{flowhold_label} | LiDAR:{height_text} | "
                f"Throttle:{throttle_text}\n"
                f"  {vision_text}"
            )
            return

        if self.stage == "LANDING":
            print(
                "\n"
                f"Landing monitor | Mode:{flowhold_label} | Armed:{armed} | "
                f"LiDAR:{height_text} | H:{height_text} | Throttle:{throttle_text}"
            )
            return

        print(
            "\n"
            f"Mission monitor | Phase:{self.active_phase()}\n"
            f"  Mode:{flowhold_label} | Armed:{armed} | System:{system_status}\n"
            f"  Height:{height_text} | Battery {battery_line}\n"
            f"  Attitude:{attitude_text}\n"
            f"  RC CH1 roll:{roll_pwm} | CH2 pitch:{pitch_pwm} | "
            f"CH3 throttle:{throttle_text} | CH4 yaw:{yaw_pwm}"
        )

    def format_vision_target(self, target):
        if target is None:
            return "Vision: stale/no target"

        locked = target.get("locked", False)
        command = target.get("command", "UNKNOWN")
        right_m = target.get("drone_right_m")
        forward_m = target.get("drone_forward_m")
        depth_m = target.get("depth_m")
        age_s = time.time() - target.get("received_time", time.time())

        right_text = f"{right_m:.3f} m" if right_m is not None else "N/A"
        forward_text = f"{forward_m:.3f} m" if forward_m is not None else "N/A"
        depth_text = f"{depth_m:.3f} m" if depth_m is not None else "N/A"

        return (
            f"Vision locked:{locked} | command:{command} | "
            f"right:{right_text} | forward:{forward_text} | depth:{depth_text} | age:{age_s:.2f}s"
        )

    def print_events(self, mode, armed, command):
        phase = self.active_phase()

        if self.last_mode is not None and mode != self.last_mode:
            print(f"EVENT: mode changed {self.last_mode} -> {mode}")

        if self.last_armed is not None and armed != self.last_armed:
            print(f"EVENT: armed changed {self.last_armed} -> {armed}")

        if self.last_phase is not None and phase != self.last_phase:
            print(f"EVENT: phase changed {self.last_phase} -> {phase}")

        self.last_mode = mode
        self.last_armed = armed
        self.last_phase = phase
        self.last_command = command

    def handle_terminal_command(self, command):
        if command is None:
            return True

        if command == "":
            return True
        if command == "q":
            return False
        if command == "b":
            self.capture_baseline()
        elif command == "start":
            self.start_monitor()
        elif command == "auto":
            if not self.started:
                print("Type start before using auto.")
            else:
                self.start_path_phase()
        elif command == "n":
            if not self.started:
                print("Type start before changing phases.")
            else:
                self.next_phase()
        elif command == "p":
            if not self.started:
                print("Type start before changing phases.")
            else:
                self.previous_phase()
        elif command == "help":
            print("Commands: start=begin mission, auto=start path label, b=baseline, n=next, p=previous, q=quit")
        else:
            print(f"Unknown monitor command: {command}")

        return True

    def run(self):
        self.connect_vehicle()
        print("\nMission console running.")
        print("Enter command to start the mission: start")
        print("Read-only telemetry/RC observer. It does not control the drone.\n")

        try:
            next_print = 0.0
            while True:
                if not self.handle_terminal_command(read_stdin_command()):
                    break

                now = time.time()
                if now >= next_print:
                    next_print = now + self.print_period_s
                    if not self.update_stage(self.telemetry_snapshot()):
                        break
                    self.print_status()

                time.sleep(0.05)
        finally:
            self.close()
            print("Mission monitor stopped.")


def parse_args():
    parser = argparse.ArgumentParser(
        description="Read-only monitor for ISRO drone mission telemetry."
    )
    parser.add_argument(
        "--connect",
        default=DEFAULT_CONNECTION_STRING,
        help="Pixhawk connection string, e.g. udp:127.0.0.1:14552",
    )
    parser.add_argument(
        "--pitch-forward-high",
        action="store_true",
        help="Use this if pushing pitch stick forward increases CH2 PWM.",
    )
    parser.add_argument(
        "--print-period",
        type=float,
        default=PRINT_PERIOD_S,
        help="Seconds between monitor updates. Default: 1.0",
    )
    parser.add_argument(
        "--vision-host",
        default=VISION_UDP_HOST,
        help="UDP bind host for vision_landing.py target packets. Default: 0.0.0.0",
    )
    parser.add_argument(
        "--vision-port",
        type=int,
        default=VISION_UDP_PORT,
        help="UDP port for vision_landing.py target packets. Default: 14650",
    )
    return parser.parse_args()


def main():
    args = parse_args()
    monitor = MissionMonitor(
        args.connect,
        pitch_forward_low=not args.pitch_forward_high,
        print_period_s=max(0.2, args.print_period),
        vision_host=args.vision_host,
        vision_port=args.vision_port,
    )
    monitor.run()


if __name__ == "__main__":
    main()
