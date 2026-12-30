import argparse
import collections
import json
import math
import socket
import time

import cv2
import numpy as np


DEFAULT_LOWER_BLUE = (90, 80, 50)
DEFAULT_UPPER_BLUE = (130, 255, 255)
DEFAULT_CAMERA_FORWARD_OFFSET_M = 0.12
DEFAULT_CAMERA_RIGHT_OFFSET_M = -0.01
DEFAULT_UDP_PORT = 14650
DEFAULT_MAVLINK_BAUD = 115200


def parse_hsv(value):
    parts = value.split(",")
    if len(parts) != 3:
        raise argparse.ArgumentTypeError("HSV value must be H,S,V")
    try:
        h, s, v = (int(part.strip()) for part in parts)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("HSV values must be integers") from exc

    if not (0 <= h <= 179 and 0 <= s <= 255 and 0 <= v <= 255):
        raise argparse.ArgumentTypeError("HSV limits are H:0-179, S/V:0-255")

    return h, s, v


def contour_solidity(contour):
    area = cv2.contourArea(contour)
    hull = cv2.convexHull(contour)
    hull_area = cv2.contourArea(hull)
    if hull_area <= 0:
        return 0.0
    return area / hull_area


def contour_center(contour):
    moments = cv2.moments(contour)
    if moments["m00"] == 0:
        return None
    return int(moments["m10"] / moments["m00"]), int(moments["m01"] / moments["m00"])


class BluePadDetector:
    def __init__(self, args):
        self.args = args
        self.lower_blue = np.array(args.lower_blue, dtype=np.uint8)
        self.upper_blue = np.array(args.upper_blue, dtype=np.uint8)
        self.center_history = collections.deque(maxlen=args.filter_frames)
        self.valid_streak = 0
        self.missed_frames = 0
        self.last_target = None

    def detect(self, color_image, depth_image, depth_scale, intrinsics):
        hsv = cv2.cvtColor(color_image, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.lower_blue, self.upper_blue)

        kernel = np.ones((5, 5), dtype=np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        candidates = []

        for contour in contours:
            area = cv2.contourArea(contour)
            if area < self.args.min_area:
                continue

            x, y, w, h = cv2.boundingRect(contour)
            if w == 0 or h == 0:
                continue

            aspect = w / float(h)
            if not (self.args.min_aspect <= aspect <= self.args.max_aspect):
                continue

            solidity = contour_solidity(contour)
            if solidity < self.args.min_solidity:
                continue

            center = contour_center(contour)
            if center is None:
                continue

            image_h, image_w = color_image.shape[:2]
            if (
                x <= self.args.border_margin
                or y <= self.args.border_margin
                or x + w >= image_w - self.args.border_margin
                or y + h >= image_h - self.args.border_margin
            ):
                continue

            candidates.append(
                {
                    "contour": contour,
                    "area": area,
                    "bbox": (x, y, w, h),
                    "aspect": aspect,
                    "solidity": solidity,
                    "center": center,
                }
            )

        if not candidates:
            self.missed_frames += 1
            if self.missed_frames > self.args.miss_tolerance:
                self.valid_streak = 0
                self.center_history.clear()
                self.last_target = None
            return None, mask

        target = max(candidates, key=lambda item: item["area"])
        self.missed_frames = 0
        u, v = target["center"]
        self.center_history.append((u, v))
        self.valid_streak += 1

        avg_u = sum(point[0] for point in self.center_history) / len(self.center_history)
        avg_v = sum(point[1] for point in self.center_history) / len(self.center_history)

        target_mask = np.zeros(mask.shape, dtype=np.uint8)
        cv2.drawContours(target_mask, [target["contour"]], -1, 255, thickness=cv2.FILLED)
        depth_m = self.depth_from_mask(depth_image, target_mask, depth_scale)
        if depth_m is None and self.args.height_m is not None:
            depth_m = self.args.height_m

        image_h, image_w = color_image.shape[:2]
        image_center_u = intrinsics.ppx
        image_center_v = intrinsics.ppy
        error_u_px = avg_u - image_center_u
        error_v_px = avg_v - image_center_v

        right_error_m = None
        forward_error_m = None
        drone_right_error_m = None
        drone_forward_error_m = None
        if depth_m is not None and intrinsics.fx > 0 and intrinsics.fy > 0:
            right_error_m = error_u_px * depth_m / intrinsics.fx
            forward_error_m = error_v_px * depth_m / intrinsics.fy
            drone_right_error_m = right_error_m + self.args.camera_right_offset_m
            drone_forward_error_m = forward_error_m + self.args.camera_forward_offset_m

        target.update(
            {
                "filtered_center": (avg_u, avg_v),
                "image_center": (image_center_u, image_center_v),
                "error_px": (error_u_px, error_v_px),
                "depth_m": depth_m,
                "right_error_m": right_error_m,
                "forward_error_m": forward_error_m,
                "drone_right_error_m": drone_right_error_m,
                "drone_forward_error_m": drone_forward_error_m,
                "locked": self.valid_streak >= self.args.lock_frames,
                "image_size": (image_w, image_h),
            }
        )
        self.last_target = target

        return target, mask

    def depth_from_mask(self, depth_image, mask, depth_scale):
        ys, xs = np.where(mask > 0)
        if len(xs) < self.args.min_depth_pixels:
            return None

        if len(xs) > self.args.max_depth_pixels:
            indices = np.linspace(0, len(xs) - 1, self.args.max_depth_pixels).astype(int)
            xs = xs[indices]
            ys = ys[indices]

        depth_raw = depth_image[ys, xs]
        depth_m = depth_raw.astype(np.float32) * depth_scale
        depth_m = depth_m[(depth_m > self.args.min_depth_m) & (depth_m < self.args.max_depth_m)]

        if len(depth_m) < self.args.min_depth_pixels:
            return None

        return float(np.median(depth_m))


def draw_debug(color_image, target, mask):
    debug = color_image.copy()
    image_h, image_w = debug.shape[:2]
    cv2.drawMarker(
        debug,
        (image_w // 2, image_h // 2),
        (255, 255, 255),
        markerType=cv2.MARKER_CROSS,
        markerSize=24,
        thickness=2,
    )

    if target is not None:
        cv2.drawContours(debug, [target["contour"]], -1, (0, 255, 0), 2)
        u, v = target["filtered_center"]
        cv2.circle(debug, (int(u), int(v)), 6, (0, 0, 255), -1)
        cv2.line(debug, (image_w // 2, image_h // 2), (int(u), int(v)), (0, 255, 255), 2)

        lock_text = "LOCK" if target["locked"] else "DETECT"
        cv2.putText(
            debug,
            lock_text,
            (20, 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            1.0,
            (0, 255, 0) if target["locked"] else (0, 255, 255),
            2,
            cv2.LINE_AA,
        )

    mask_bgr = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
    return np.hstack((debug, mask_bgr))


def command_preview(target, deadband_m):
    if (
        target is None
        or not target["locked"]
        or target["drone_right_error_m"] is None
        or target["drone_forward_error_m"] is None
    ):
        return "NO_TARGET_LOCK"

    right_m = target["drone_right_error_m"]
    forward_m = target["drone_forward_error_m"]
    commands = []

    if right_m > deadband_m:
        commands.append("MOVE_RIGHT")
    elif right_m < -deadband_m:
        commands.append("MOVE_LEFT")

    
    if forward_m > deadband_m:
        commands.append("MOVE_BACK")
    elif forward_m < -deadband_m:
        commands.append("MOVE_FORWARD")

    if not commands:
        return "CENTERED"

    return "+".join(commands)


def safe_float(value):
    if value is None:
        return None
    return float(value)


def target_payload(target, deadband_m):
    command = command_preview(target, deadband_m)
    payload = {
        "timestamp": time.time(),
        "target_found": target is not None,
        "command": command,
    }

    if target is None:
        payload["locked"] = False
        return payload

    error_u, error_v = target["error_px"]
    payload.update(
        {
            "locked": bool(target["locked"]),
            "center_u": safe_float(target["filtered_center"][0]),
            "center_v": safe_float(target["filtered_center"][1]),
            "error_u_px": safe_float(error_u),
            "error_v_px": safe_float(error_v),
            "cam_right_m": safe_float(target["right_error_m"]),
            "cam_forward_m": safe_float(target["forward_error_m"]),
            "drone_right_m": safe_float(target["drone_right_error_m"]),
            "drone_forward_m": safe_float(target["drone_forward_error_m"]),
            "depth_m": safe_float(target["depth_m"]),
            "area": safe_float(target["area"]),
            "aspect": safe_float(target["aspect"]),
            "solidity": safe_float(target["solidity"]),
        }
    )
    return payload


class UdpTargetSender:
    def __init__(self, host, port):
        self.address = None
        self.sock = None
        if host:
            self.address = (host, port)
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            print(f"UDP vision target output enabled: {host}:{port}")

    def send(self, payload):
        if self.sock is None:
            return

        data = json.dumps(payload, separators=(",", ":")).encode("utf-8")
        self.sock.sendto(data, self.address)


class MavlinkLandingTargetSender:
    def __init__(self, device, baud):
        self.master = None
        if not device:
            return

        try:
            from pymavlink import mavutil
        except ImportError as exc:
            raise SystemExit(
                "pymavlink is not installed. Install project requirements before using USB MAVLink output."
            ) from exc

        print(f"USB MAVLink landing-target output enabled: {device} @ {baud}")
        self.mavutil = mavutil
        self.master = mavutil.mavlink_connection(device, baud=baud)

    def send(self, target, intrinsics):
        if self.master is None:
            return

        if (
            target is None
            or not target["locked"]
            or target["depth_m"] is None
            or intrinsics.fx <= 0
            or intrinsics.fy <= 0
        ):
            return

        error_u, error_v = target["error_px"]
        angle_x = math.atan2(error_u, intrinsics.fx)
        angle_y = math.atan2(error_v, intrinsics.fy)
        distance_m = float(target["depth_m"])
        now_us = int(time.time() * 1_000_000)
        mav_frame = getattr(
            self.mavutil.mavlink,
            "MAV_FRAME_BODY_FRD",
            self.mavutil.mavlink.MAV_FRAME_BODY_NED,
        )

        try:
            self.master.mav.landing_target_send(
                now_us,
                0,
                mav_frame,
                angle_x,
                angle_y,
                distance_m,
                0.0,
                0.0,
                0.0,
                0.0,
                distance_m,
                (1.0, 0.0, 0.0, 0.0),
                2,
                1,
            )
        except TypeError:
            self.master.mav.landing_target_send(
                now_us,
                0,
                mav_frame,
                angle_x,
                angle_y,
                distance_m,
                0.0,
                0.0,
            )


def print_target(target, last_print_time, print_period_s, preview_enabled, deadband_m):
    now = time.time()
    if now - last_print_time < print_period_s:
        return last_print_time

    if target is None:
        preview = "NO_TARGET" if preview_enabled else None
        if preview_enabled:
            print(f"target_found=False | command={preview}")
        else:
            print("target_found=False")
        return now

    error_u, error_v = target["error_px"]
    depth_m = target["depth_m"]
    right_m = target["right_error_m"]
    forward_m = target["forward_error_m"]
    drone_right_m = target["drone_right_error_m"]
    drone_forward_m = target["drone_forward_error_m"]

    depth_text = f"{depth_m:.3f}" if depth_m is not None else "None"
    right_text = f"{right_m:.3f}" if right_m is not None else "None"
    forward_text = f"{forward_m:.3f}" if forward_m is not None else "None"
    drone_right_text = f"{drone_right_m:.3f}" if drone_right_m is not None else "None"
    drone_forward_text = f"{drone_forward_m:.3f}" if drone_forward_m is not None else "None"
    preview_text = command_preview(target, deadband_m) if preview_enabled else None

    output = (
        "target_found=True | "
        f"locked={target['locked']} | "
        f"center=({target['filtered_center'][0]:.1f},{target['filtered_center'][1]:.1f}) | "
        f"err_px=({error_u:.1f},{error_v:.1f}) | "
        f"cam_right_m={right_text} | cam_forward_m={forward_text} | "
        f"drone_right_m={drone_right_text} | drone_forward_m={drone_forward_text} | "
        f"depth_m={depth_text} | area={target['area']:.0f} | "
        f"aspect={target['aspect']:.2f} | solidity={target['solidity']:.2f}"
    )
    if preview_enabled:
        output += f" | command={preview_text}"

    print(output)

    return now


def run(args):
    try:
        import pyrealsense2 as rs
    except ImportError as exc:
        raise SystemExit(
            "pyrealsense2 is not installed. Install Intel RealSense Python support "
            "on the Jetson, then run this script again."
        ) from exc

    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_stream(rs.stream.color, args.width, args.height, rs.format.bgr8, args.fps)
    config.enable_stream(rs.stream.depth, args.width, args.height, rs.format.z16, args.fps)

    profile = pipeline.start(config)
    align = rs.align(rs.stream.color)
    depth_sensor = profile.get_device().first_depth_sensor()
    depth_scale = depth_sensor.get_depth_scale()

    color_stream = profile.get_stream(rs.stream.color).as_video_stream_profile()
    intrinsics = color_stream.get_intrinsics()

    detector = BluePadDetector(args)
    udp_sender = UdpTargetSender(args.udp_host, args.udp_port)
    mavlink_sender = MavlinkLandingTargetSender(args.mavlink_device, args.mavlink_baud)
    last_print_time = 0.0

    print("Vision landing detector started.")
    print("Press q in the debug window to exit.")
    print(
        "Pixel-to-meter convention: right_error_m follows image +u, "
        "forward_error_m follows image +v. We will map signs to drone motion later."
    )
    print(
        "Camera offset compensation: "
        f"forward={args.camera_forward_offset_m:.3f} m, "
        f"right={args.camera_right_offset_m:.3f} m. "
        "Drone error = camera-relative target error + camera offset."
    )

    try:
        while True:
            frames = pipeline.wait_for_frames()
            frames = align.process(frames)
            color_frame = frames.get_color_frame()
            depth_frame = frames.get_depth_frame()
            if not color_frame or not depth_frame:
                continue

            color_image = np.asanyarray(color_frame.get_data())
            depth_image = np.asanyarray(depth_frame.get_data())

            target, mask = detector.detect(color_image, depth_image, depth_scale, intrinsics)
            mavlink_sender.send(target, intrinsics)
            udp_sender.send(target_payload(target, args.center_deadband_m))
            last_print_time = print_target(
                target,
                last_print_time,
                args.print_period,
                args.command_preview,
                args.center_deadband_m,
            )

            if not args.no_display:
                debug = draw_debug(color_image, target, mask)
                cv2.imshow("blue_pad_detector | color+mask", debug)
                key = cv2.waitKey(1) & 0xFF
                if key == ord("q"):
                    break
    finally:
        pipeline.stop()
        if not args.no_display:
            cv2.destroyAllWindows()


def parse_args():
    parser = argparse.ArgumentParser(
        description="Detect the 1m x 1m bright blue landing platform using Intel RealSense D455."
    )
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--lower-blue", type=parse_hsv, default=DEFAULT_LOWER_BLUE)
    parser.add_argument("--upper-blue", type=parse_hsv, default=DEFAULT_UPPER_BLUE)
    parser.add_argument("--min-area", type=float, default=1500.0)
    parser.add_argument("--min-aspect", type=float, default=0.45)
    parser.add_argument("--max-aspect", type=float, default=2.20)
    parser.add_argument("--min-solidity", type=float, default=0.70)
    parser.add_argument("--border-margin", type=int, default=5)
    parser.add_argument("--filter-frames", type=int, default=8)
    parser.add_argument("--lock-frames", type=int, default=10)
    parser.add_argument(
        "--miss-tolerance",
        type=int,
        default=5,
        help="Number of missed frames allowed before clearing lock/filter history.",
    )
    parser.add_argument(
        "--camera-forward-offset-m",
        type=float,
        default=DEFAULT_CAMERA_FORWARD_OFFSET_M,
        help="RGB camera offset from drone body center. Forward is positive.",
    )
    parser.add_argument(
        "--camera-right-offset-m",
        type=float,
        default=DEFAULT_CAMERA_RIGHT_OFFSET_M,
        help="RGB camera offset from drone body center. Right is positive, left is negative.",
    )
    parser.add_argument("--height-m", type=float, default=None, help="Fallback height if depth is unavailable.")
    parser.add_argument("--min-depth-m", type=float, default=0.2)
    parser.add_argument("--max-depth-m", type=float, default=6.0)
    parser.add_argument("--min-depth-pixels", type=int, default=100)
    parser.add_argument("--max-depth-pixels", type=int, default=5000)
    parser.add_argument("--print-period", type=float, default=0.25)
    parser.add_argument(
        "--command-preview",
        action="store_true",
        help="Print intended correction command without sending drone commands.",
    )
    parser.add_argument(
        "--center-deadband-m",
        type=float,
        default=0.05,
        help="Meters of corrected center error allowed before preview says CENTERED.",
    )
    parser.add_argument(
        "--udp-host",
        default=None,
        help="Optional host/IP to send vision target JSON over UDP, usually the Mac/flight computer IP.",
    )
    parser.add_argument("--udp-port", type=int, default=DEFAULT_UDP_PORT)
    parser.add_argument(
        "--mavlink-device",
        default=None,
        help="Optional CubePilot USB serial device on Jetson, e.g. /dev/ttyACM0.",
    )
    parser.add_argument(
        "--mavlink-baud",
        type=int,
        default=DEFAULT_MAVLINK_BAUD,
        help="USB MAVLink baud rate. Default: 115200.",
    )
    parser.add_argument("--no-display", action="store_true")
    return parser.parse_args()


def main():
    args = parse_args()
    run(args)


if __name__ == "__main__":
    main()
