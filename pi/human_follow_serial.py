#!/usr/bin/env python3
import argparse
import glob
import time
from pathlib import Path

import cv2
import serial
from ultralytics import YOLO

CMD_FORWARD = "f\n"
CMD_LEFT = "l\n"
CMD_RIGHT = "r\n"
CMD_STOP = "s\n"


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
    p.add_argument("--show", action="store_true")
    args = p.parse_args()

    port = find_serial_port(args.port)
    if not port:
        raise SystemExit("No serial device found. Check with: ls /dev/ttyUSB* /dev/ttyACM*")

    ser = serial.Serial(port, baudrate=args.baud, timeout=0.05)
    print(f"Using serial port: {port}")
    time.sleep(2.0)
    ser.reset_input_buffer()

    src = int(args.source) if args.source.isdigit() else args.source
    cap = cv2.VideoCapture(src)
    if not cap.isOpened():
        raise SystemExit(f"Could not open source: {args.source}")
    if args.cam_width > 0:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.cam_width)
    if args.cam_height > 0:
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.cam_height)

    model = YOLO(args.weights)

    frame_idx = 0
    last_target = None
    last_area = 0
    last_conf = 0.0
    last_cmd = None
    last_send = 0.0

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

            cmd, reason, dx = command_for_target(w, last_target, last_area, args.close_area, args.target_px)

            now = time.time()
            if (now - last_send) >= args.send_interval or cmd != last_cmd:
                ser.write(cmd.encode("ascii"))
                last_send = now
                last_cmd = cmd
                if dx is None:
                    print(f"cmd={cmd.strip()} reason={reason} area={last_area} conf={last_conf:.2f} dx=NA")
                else:
                    print(f"cmd={cmd.strip()} reason={reason} area={last_area} conf={last_conf:.2f} dx={dx:.1f}px")

            if args.show:
                if last_target is not None:
                    x1, y1, x2, y2 = last_target
                    cv2.rectangle(frame, (x1, y1), (x2, y2), (40, 210, 40), 2)
                    cx = (x1 + x2) // 2
                    cv2.line(frame, (cx, 0), (cx, h), (0, 255, 0), 1)
                frame_cx = w // 2
                cv2.line(frame, (frame_cx, 0), (frame_cx, h), (0, 0, 255), 1)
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
            ser.write(CMD_STOP.encode("ascii"))
        except Exception:
            pass
        cap.release()
        ser.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
