import argparse
import os
import time

import cv2


DEFAULT_CAMERA = "/dev/video0"
DEFAULT_WIDTH = 640
DEFAULT_HEIGHT = 480
DEFAULT_FPS = 30


def parse_camera(value):
    if value.isdigit():
        return int(value)
    return value


def open_camera(camera, width, height, fps):
    cap = cv2.VideoCapture(camera, cv2.CAP_V4L2)
    if not cap.isOpened():
        raise SystemExit(f"Could not open webcam: {camera}")

    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, fps)

    return cap


def save_snapshot(frame, output_dir):
    os.makedirs(output_dir, exist_ok=True)
    filename = time.strftime("webcam_%Y%m%d_%H%M%S.jpg")
    path = os.path.join(output_dir, filename)
    cv2.imwrite(path, frame)
    print(f"Saved snapshot: {path}")


def run(args):
    if args.check_only:
        cap = cv2.VideoCapture(args.camera, cv2.CAP_V4L2)
        print("yes" if cap.isOpened() else "no")
        cap.release()
        return

    cap = open_camera(args.camera, args.width, args.height, args.fps)
    window_name = "Jetson webcam feed"
    last_print = 0.0
    frame_count = 0
    fps_start = time.time()

    print(f"Webcam feed started from {args.camera}")
    print("Keys: q=quit, s=snapshot")

    try:
        while True:
            ok, frame = cap.read()
            if not ok or frame is None:
                print("Frame read failed. Check webcam connection or camera index.")
                time.sleep(0.2)
                continue

            frame_count += 1
            elapsed = time.time() - fps_start
            measured_fps = frame_count / elapsed if elapsed > 0 else 0.0

            cv2.putText(
                frame,
                f"{args.camera} | {frame.shape[1]}x{frame.shape[0]} | {measured_fps:.1f} FPS",
                (12, 28),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 0),
                2,
                cv2.LINE_AA,
            )

            if time.time() - last_print >= args.print_period:
                last_print = time.time()
                print(
                    f"Webcam frame | size:{frame.shape[1]}x{frame.shape[0]} | "
                    f"fps:{measured_fps:.1f}"
                )

            cv2.imshow(window_name, frame)
            key = cv2.waitKey(1) & 0xFF

            if key == ord("q"):
                break
            if key == ord("s"):
                save_snapshot(frame, args.snapshot_dir)
    finally:
        cap.release()
        cv2.destroyAllWindows()
        print("Webcam feed stopped.")


def parse_args():
    parser = argparse.ArgumentParser(description="View a normal USB webcam feed on Jetson.")
    parser.add_argument(
        "--camera",
        type=parse_camera,
        default=DEFAULT_CAMERA,
        help="Camera device/index, e.g. /dev/video0, /dev/video1, or 0.",
    )
    parser.add_argument("--width", type=int, default=DEFAULT_WIDTH)
    parser.add_argument("--height", type=int, default=DEFAULT_HEIGHT)
    parser.add_argument("--fps", type=int, default=DEFAULT_FPS)
    parser.add_argument("--print-period", type=float, default=1.0)
    parser.add_argument("--snapshot-dir", default="snapshots")
    parser.add_argument(
        "--check-only",
        action="store_true",
        help="Only print yes/no for camera connection and exit.",
    )
    return parser.parse_args()


def main():
    args = parse_args()
    run(args)


if __name__ == "__main__":
    main()
