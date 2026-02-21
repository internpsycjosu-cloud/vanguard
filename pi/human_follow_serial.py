#!/usr/bin/env python3
import argparse
import glob
import math
import sys
import threading
import time
from pathlib import Path

import cv2
import serial
from ultralytics import YOLO

CMD_FORWARD = "f\n"
CMD_LEFT = "l\n"
CMD_RIGHT = "r\n"
CMD_STOP = "s\n"


class LidarScanGuard:
    def __init__(
        self,
        scan_topic="/scan",
        front_half_angle_deg=20.0,
        side_min_angle_deg=25.0,
        side_max_angle_deg=95.0,
    ):
        try:
            import rclpy
            from rclpy.node import Node
            from sensor_msgs.msg import LaserScan
        except ImportError as exc:
            raise RuntimeError(
                "LiDAR obstacle mode requires ROS2 Python packages (rclpy, sensor_msgs). "
                "Source ROS env and/or install ros-jazzy-rclpy + ros-jazzy-sensor-msgs."
            ) from exc

        self._rclpy = rclpy
        self._LaserScan = LaserScan
        self._scan_topic = scan_topic
        self._front_half_angle_deg = float(front_half_angle_deg)
        self._side_min_angle_deg = float(side_min_angle_deg)
        self._side_max_angle_deg = float(side_max_angle_deg)
        self._lock = threading.Lock()
        self._latest = None
        self._running = True
        self._rclpy_inited_here = False

        if not self._rclpy.ok():
            self._rclpy.init(args=None)
            self._rclpy_inited_here = True

        class _Node(Node):
            pass

        self._node = _Node("human_follow_lidar_guard")
        self._sub = self._node.create_subscription(
            self._LaserScan, self._scan_topic, self._on_scan, 10
        )
        self._spin_thread = threading.Thread(target=self._spin_loop, daemon=True)
        self._spin_thread.start()

    @property
    def scan_topic(self):
        return self._scan_topic

    def _spin_loop(self):
        while self._running and self._rclpy.ok():
            self._rclpy.spin_once(self._node, timeout_sec=0.1)

    def _on_scan(self, msg):
        # Keep only minimal fields needed for clearance checks.
        with self._lock:
            self._latest = {
                "t": time.time(),
                "angle_min": float(msg.angle_min),
                "angle_increment": float(msg.angle_increment),
                "range_min": float(msg.range_min),
                "range_max": float(msg.range_max),
                "ranges": list(msg.ranges),
            }

    @staticmethod
    def _sector_min(data, deg_min, deg_max):
        angle_min = data["angle_min"]
        angle_increment = data["angle_increment"]
        range_min = data["range_min"]
        range_max = data["range_max"]
        ranges = data["ranges"]

        if not ranges or angle_increment == 0.0:
            return float("inf")

        best = float("inf")
        for i, r in enumerate(ranges):
            if not math.isfinite(r):
                continue
            if r < range_min or r > range_max:
                continue
            deg = math.degrees(angle_min + i * angle_increment)
            if deg < deg_min or deg > deg_max:
                continue
            if r < best:
                best = r
        return best

    def get_clearance(self):
        with self._lock:
            data = self._latest

        if data is None:
            return None

        front = self._sector_min(data, -self._front_half_angle_deg, self._front_half_angle_deg)
        left = self._sector_min(data, self._side_min_angle_deg, self._side_max_angle_deg)
        right = self._sector_min(data, -self._side_max_angle_deg, -self._side_min_angle_deg)
        age = time.time() - data["t"]
        return {"front": front, "left": left, "right": right, "age": age}

    def close(self):
        self._running = False
        if hasattr(self, "_spin_thread") and self._spin_thread.is_alive():
            self._spin_thread.join(timeout=0.3)
        if hasattr(self, "_node"):
            self._node.destroy_node()
        if self._rclpy_inited_here and self._rclpy.ok():
            self._rclpy.shutdown()


def apply_lidar_guard(cmd, reason, clearance, stale_timeout_s, forward_stop_m, side_stop_m):
    if clearance is None:
        return cmd, reason + "|obs-no-scan"
    if clearance["age"] > stale_timeout_s:
        return cmd, reason + "|obs-stale"

    front = clearance["front"]
    left = clearance["left"]
    right = clearance["right"]

    if cmd == CMD_FORWARD and front < forward_stop_m:
        if left >= side_stop_m and left >= right:
            return CMD_LEFT, reason + "|obs-front-left"
        if right >= side_stop_m:
            return CMD_RIGHT, reason + "|obs-front-right"
        return CMD_STOP, reason + "|obs-front-stop"

    if cmd == CMD_LEFT and left < side_stop_m:
        if right >= side_stop_m:
            return CMD_RIGHT, reason + "|obs-left-blocked"
        return CMD_STOP, reason + "|obs-left-stop"

    if cmd == CMD_RIGHT and right < side_stop_m:
        if left >= side_stop_m:
            return CMD_LEFT, reason + "|obs-right-blocked"
        return CMD_STOP, reason + "|obs-right-stop"

    return cmd, reason


def load_yaml_config(config_path):
    if not config_path:
        return {}

    path = Path(config_path).expanduser()
    if not path.exists():
        return {}

    try:
        import yaml
    except ImportError as exc:
        raise SystemExit(
            f"Config file found at {path}, but PyYAML is missing. Install with: "
            "python3 -m pip install pyyaml"
        ) from exc

    with path.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}

    if not isinstance(data, dict):
        raise SystemExit(f"Config file must contain a YAML mapping/object: {path}")

    return data


def cfg_get(cfg, *keys, default=None):
    cur = cfg
    for key in keys:
        if not isinstance(cur, dict) or key not in cur:
            return default
        cur = cur[key]
    return cur


def find_serial_port(preferred=None):
    candidates = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
    if preferred:
        if Path(preferred).exists():
            return preferred
        if candidates:
            print(f"Requested port {preferred} not found, using {candidates[0]} instead")
            return candidates[0]
        return None
    return candidates[0] if candidates else None


def pick_target(boxes_xyxy, confs, min_area):
    best = None
    best_area = 0
    best_conf = 0.0
    for box, conf in zip(boxes_xyxy, confs):
        x1, y1, x2, y2 = box
        w = max(0, int(x2 - x1))
        h = max(0, int(y2 - y1))
        area = w * h
        if area < min_area:
            continue
        if area > best_area:
            best = (int(x1), int(y1), int(x2), int(y2))
            best_area = area
            best_conf = float(conf)
    return best, best_area, best_conf


def command_for_target(frame_w, target, area, close_area, target_px):
    if target is None:
        return CMD_STOP, "no-target", None
    x1, _, x2, _ = target
    cx = (x1 + x2) / 2.0
    dx = cx - (frame_w / 2.0)
    if area >= close_area:
        return CMD_STOP, "close", dx
    if dx < -target_px:
        return CMD_LEFT, "turn-left", dx
    if dx > target_px:
        return CMD_RIGHT, "turn-right", dx
    return CMD_FORWARD, "forward", dx


def main():
    p = argparse.ArgumentParser(description="Follow a person using YOLO + USB serial control")
    default_config = Path(__file__).resolve().parents[1] / "config" / "human_follow.yaml"
    p.add_argument(
        "--config",
        type=str,
        default=str(default_config),
        help="YAML config file for follow/search behavior",
    )
    p.add_argument("--source", type=str, default="0", help="camera index or video path")
    p.add_argument("--port", help="serial port, e.g. /dev/ttyUSB0")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--weights", type=str, default="yolov8n.pt")
    p.add_argument("--device", type=str, default="cpu")
    p.add_argument("--imgsz", type=int, default=256)
    p.add_argument("--cam-width", type=int, default=640)
    p.add_argument("--cam-height", type=int, default=360)
    p.add_argument("--proc-width", type=int, default=640)
    p.add_argument("--proc-height", type=int, default=360)
    p.add_argument("--conf", type=float, default=0.35)
    p.add_argument("--iou", type=float, default=0.50)
    p.add_argument("--min-area", type=int, default=2500)
    # Stop only when the person bbox becomes very large (i.e., robot is closer).
    p.add_argument("--close-area", type=int, default=95000)
    p.add_argument("--target-px", type=int, default=35)
    p.add_argument("--process-every", type=int, default=3)
    p.add_argument("--send-interval", type=float, default=0.20)
    p.add_argument(
        "--robot-speed-ls",
        type=int,
        default=8,
        help="Speed value sent as ls,<value> to vanguard_pi (higher is faster)",
    )
    p.add_argument(
        "--search-enabled",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="enable/disable rotate search when no human is detected",
    )
    p.add_argument(
        "--search-rotate-seconds",
        type=float,
        default=5.0,
        help="target cycle time for one search rotation when no human is detected",
    )
    p.add_argument(
        "--search-direction",
        type=str,
        default="left",
        choices=["left", "right"],
        help="rotation direction in search mode (no human detected)",
    )
    p.add_argument(
        "--obstacle-mode",
        type=str,
        default="off",
        choices=["off", "on"],
        help="LiDAR obstacle override mode (off/on)",
    )
    p.add_argument("--scan-topic", type=str, default="/scan", help="ROS2 LaserScan topic")
    p.add_argument("--obstacle-forward-stop-m", type=float, default=0.50)
    p.add_argument("--obstacle-side-stop-m", type=float, default=0.35)
    p.add_argument("--obstacle-stale-timeout-s", type=float, default=0.80)
    p.add_argument("--obstacle-front-half-angle-deg", type=float, default=20.0)
    p.add_argument("--obstacle-side-min-angle-deg", type=float, default=25.0)
    p.add_argument("--obstacle-side-max-angle-deg", type=float, default=95.0)
    p.add_argument("--show", action="store_true")
    p.add_argument(
        "--stdout-cmd",
        action="store_true",
        help="write only f/l/r/s commands to stdout instead of serial (for piping into vanguard_pi)",
    )
    args = p.parse_args()

    cfg = load_yaml_config(args.config)
    if cfg:
        args.robot_speed_ls = int(cfg_get(cfg, "motion", "robot_speed_ls", default=args.robot_speed_ls))
        args.search_enabled = bool(cfg_get(cfg, "search", "enabled", default=args.search_enabled))
        args.search_rotate_seconds = float(
            cfg_get(cfg, "search", "rotate_seconds", default=args.search_rotate_seconds)
        )
        cfg_dir = str(cfg_get(cfg, "search", "direction", default=args.search_direction)).lower()
        if cfg_dir in ("left", "right"):
            args.search_direction = cfg_dir
        args.send_interval = float(cfg_get(cfg, "follow", "send_interval", default=args.send_interval))
        cfg_obs_mode = str(cfg_get(cfg, "obstacle", "mode", default=args.obstacle_mode)).lower()
        if cfg_obs_mode in ("off", "on"):
            args.obstacle_mode = cfg_obs_mode
        args.scan_topic = str(cfg_get(cfg, "obstacle", "scan_topic", default=args.scan_topic))
        args.obstacle_forward_stop_m = float(
            cfg_get(cfg, "obstacle", "forward_stop_m", default=args.obstacle_forward_stop_m)
        )
        args.obstacle_side_stop_m = float(
            cfg_get(cfg, "obstacle", "side_stop_m", default=args.obstacle_side_stop_m)
        )
        args.obstacle_stale_timeout_s = float(
            cfg_get(cfg, "obstacle", "stale_timeout_s", default=args.obstacle_stale_timeout_s)
        )
        args.obstacle_front_half_angle_deg = float(
            cfg_get(
                cfg,
                "obstacle",
                "front_half_angle_deg",
                default=args.obstacle_front_half_angle_deg,
            )
        )
        args.obstacle_side_min_angle_deg = float(
            cfg_get(
                cfg,
                "obstacle",
                "side_min_angle_deg",
                default=args.obstacle_side_min_angle_deg,
            )
        )
        args.obstacle_side_max_angle_deg = float(
            cfg_get(
                cfg,
                "obstacle",
                "side_max_angle_deg",
                default=args.obstacle_side_max_angle_deg,
            )
        )

    ser = None
    if not args.stdout_cmd:
        port = find_serial_port(args.port)
        if not port:
            raise SystemExit("No serial device found. Check with: ls /dev/ttyUSB* /dev/ttyACM*")
        ser = serial.Serial(port, baudrate=args.baud, timeout=0.05)
        print(f"Using serial port: {port}")
        time.sleep(2.0)
        ser.reset_input_buffer()
    else:
        print("Using stdout command mode (pipe into vanguard_pi)", file=sys.stderr)

    src = int(args.source) if args.source.isdigit() else args.source
    cap = cv2.VideoCapture(src)
    if not cap.isOpened():
        raise SystemExit(f"Could not open source: {args.source}")
    if args.cam_width > 0:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.cam_width)
    if args.cam_height > 0:
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.cam_height)

    model = YOLO(args.weights)

    speed_value = max(1, int(args.robot_speed_ls))
    speed_cmd = f"ls,{speed_value}\n"
    if args.stdout_cmd:
        # In pipe mode this reaches vanguard_pi stdin directly.
        sys.stdout.write(speed_cmd)
        sys.stdout.flush()
        print(f"speed-init ls={speed_value}", file=sys.stderr)
    else:
        ser.write(speed_cmd.encode("ascii"))
        print(f"speed-init ls={speed_value}")

    lidar_guard = None
    if args.obstacle_mode == "on":
        lidar_guard = LidarScanGuard(
            scan_topic=args.scan_topic,
            front_half_angle_deg=args.obstacle_front_half_angle_deg,
            side_min_angle_deg=args.obstacle_side_min_angle_deg,
            side_max_angle_deg=args.obstacle_side_max_angle_deg,
        )
        print(
            f"obstacle-mode=on topic={lidar_guard.scan_topic} "
            f"forward_stop={args.obstacle_forward_stop_m:.2f}m side_stop={args.obstacle_side_stop_m:.2f}m",
            file=sys.stderr if args.stdout_cmd else sys.stdout,
        )
    else:
        print("obstacle-mode=off", file=sys.stderr if args.stdout_cmd else sys.stdout)

    frame_idx = 0
    last_target = None
    last_area = 0
    last_conf = 0.0
    last_cmd = None
    last_send = 0.0
    search_cycle_start = time.time()
    search_cmd = CMD_LEFT if args.search_direction == "left" else CMD_RIGHT

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                time.sleep(0.03)
                continue

            frame_idx += 1
            h, w = frame.shape[:2]

            if ((frame_idx - 1) % max(1, args.process_every)) == 0:
                proc = cv2.resize(frame, (args.proc_width, args.proc_height))
                sx = w / float(args.proc_width)
                sy = h / float(args.proc_height)

                res = model.predict(
                    source=proc,
                    imgsz=args.imgsz,
                    conf=args.conf,
                    iou=args.iou,
                    verbose=False,
                    device=args.device
                )[0]

                if res.boxes is not None and len(res.boxes) > 0:
                    boxes = res.boxes.xyxy.cpu().numpy()
                    clss = res.boxes.cls.cpu().numpy().astype(int)
                    confs = res.boxes.conf.cpu().numpy()

                    person_boxes = []
                    person_confs = []
                    for b, c, cf in zip(boxes, clss, confs):
                        if c == 0:
                            x1, y1, x2, y2 = b
                            person_boxes.append([x1 * sx, y1 * sy, x2 * sx, y2 * sy])
                            person_confs.append(cf)
                    last_target, last_area, last_conf = pick_target(person_boxes, person_confs, args.min_area)
                else:
                    last_target, last_area, last_conf = None, 0, 0.0

            now = time.time()
            if last_target is None:
                if args.search_enabled:
                    elapsed = now - search_cycle_start
                    if elapsed >= max(0.1, args.search_rotate_seconds):
                        search_cycle_start = now
                        elapsed = 0.0
                    cmd = search_cmd
                    reason = f"search-{args.search_direction}-{elapsed:.1f}s"
                else:
                    cmd = CMD_STOP
                    reason = "no-target-stop"
                dx = None
            else:
                search_cycle_start = now
                cmd, reason, dx = command_for_target(
                    w, last_target, last_area, args.close_area, args.target_px
                )

            clearance = None
            if lidar_guard is not None:
                clearance = lidar_guard.get_clearance()
                cmd, reason = apply_lidar_guard(
                    cmd=cmd,
                    reason=reason,
                    clearance=clearance,
                    stale_timeout_s=max(0.1, args.obstacle_stale_timeout_s),
                    forward_stop_m=max(0.05, args.obstacle_forward_stop_m),
                    side_stop_m=max(0.05, args.obstacle_side_stop_m),
                )

            if (now - last_send) >= args.send_interval or cmd != last_cmd:
                if args.stdout_cmd:
                    # Only command bytes on stdout so the robot parser receives clean input.
                    sys.stdout.write(cmd)
                    sys.stdout.flush()
                else:
                    ser.write(cmd.encode("ascii"))
                last_send = now
                last_cmd = cmd
                if dx is None:
                    print(
                        f"cmd={cmd.strip()} reason={reason} area={last_area} conf={last_conf:.2f} dx=NA",
                        file=sys.stderr if args.stdout_cmd else sys.stdout,
                    )
                else:
                    print(
                        f"cmd={cmd.strip()} reason={reason} area={last_area} conf={last_conf:.2f} dx={dx:.1f}px",
                        file=sys.stderr if args.stdout_cmd else sys.stdout,
                    )

            if args.show:
                if last_target is not None:
                    x1, y1, x2, y2 = last_target
                    cv2.rectangle(frame, (x1, y1), (x2, y2), (40, 210, 40), 2)
                    cx = (x1 + x2) // 2
                    cv2.line(frame, (cx, 0), (cx, h), (0, 255, 0), 1)
                frame_cx = w // 2
                cv2.line(frame, (frame_cx, 0), (frame_cx, h), (0, 0, 255), 1)
                if clearance is not None:
                    obs_text = (
                        f"obs f={clearance['front']:.2f} "
                        f"l={clearance['left']:.2f} r={clearance['right']:.2f} age={clearance['age']:.2f}s"
                    )
                    cv2.putText(
                        frame,
                        obs_text,
                        (10, 50),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.55,
                        (200, 220, 20),
                        2,
                    )
                cv2.putText(
                    frame,
                    f"{reason} cmd={cmd.strip()} area={last_area} conf={last_conf:.2f}",
                    (10, 24),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.65,
                    (20, 240, 240),
                    2,
                )
                cv2.imshow("human-follow", frame)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break

    finally:
        try:
            if args.stdout_cmd:
                sys.stdout.write(CMD_STOP)
                sys.stdout.flush()
            elif ser is not None:
                ser.write(CMD_STOP.encode("ascii"))
        except Exception:
            pass
        cap.release()
        if ser is not None:
            ser.close()
        if lidar_guard is not None:
            lidar_guard.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
