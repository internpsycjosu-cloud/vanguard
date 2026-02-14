#!/usr/bin/env python3
import argparse
import glob
import time
from pathlib import Path

import cv2
import serial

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


def choose_largest_target(rects, min_area):
    best = None
    best_area = 0
    for (x, y, w, h) in rects:
        area = int(w * h)
        if area < min_area:
            continue
        if area > best_area:
            best_area = area
            best = (x, y, w, h)
    return best, best_area


def detect_yellow_balls(frame, hsv_low, hsv_high, min_radius, min_circularity):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, hsv_low, hsv_high)

    # Reduce noise before contour extraction.
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)

    rects = []
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area <= 0:
            continue
        perimeter = cv2.arcLength(cnt, True)
        if perimeter <= 0:
            continue
        circularity = (4.0 * 3.14159 * area) / (perimeter * perimeter)
        if circularity < min_circularity:
            continue

        (cx, cy), radius = cv2.minEnclosingCircle(cnt)
        if radius < min_radius:
            continue

        x = int(cx - radius)
        y = int(cy - radius)
        w = int(2 * radius)
        h = int(2 * radius)
        rects.append((x, y, w, h))
    return rects, mask


def command_for_target(frame_w, target, area, close_area, target_px):
    if target is None:
        return CMD_STOP, "no-target", None

    x, _, w, _ = target
    cx = x + (w / 2.0)
    frame_cx = frame_w / 2.0
    dx = cx - frame_cx

    if area >= close_area:
        return CMD_STOP, "close", dx
    if dx < -target_px:
        return CMD_LEFT, "turn-left", dx
    if dx > target_px:
        return CMD_RIGHT, "turn-right", dx
    return CMD_FORWARD, "forward", dx


def main():
    parser = argparse.ArgumentParser(description="Track yellow ball and steer Recon robot over USB serial")
    parser.add_argument("--port", help="Serial port, e.g. /dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--camera", type=int, default=0)
    parser.add_argument("--send-interval", type=float, default=0.18)
    parser.add_argument("--min-area", type=int, default=250)
    parser.add_argument("--close-area", type=int, default=42000)
    parser.add_argument("--target-px", type=int, default=16, help="horizontal center error tolerance in pixels")
    parser.add_argument("--scale", type=float, default=0.7)
    parser.add_argument("--h-low", type=int, default=12)
    parser.add_argument("--s-low", type=int, default=55)
    parser.add_argument("--v-low", type=int, default=55)
    parser.add_argument("--h-high", type=int, default=45)
    parser.add_argument("--s-high", type=int, default=255)
    parser.add_argument("--v-high", type=int, default=255)
    parser.add_argument("--min-radius", type=float, default=5.0, help="minimum yellow ball radius in pixels")
    parser.add_argument("--min-circularity", type=float, default=0.30, help="0..1, higher means more circle-like")
    parser.add_argument("--show", action="store_true", help="show debug video")
    args = parser.parse_args()

    port = find_serial_port(args.port)
    if not port:
        raise SystemExit("No serial device found. Check with: ls /dev/ttyUSB* /dev/ttyACM*")

    ser = serial.Serial(port, baudrate=args.baud, timeout=0.05)
    print(f"Using serial port: {port}")
    # Nano often resets on serial open; wait until it is ready.
    time.sleep(2.0)
    ser.reset_input_buffer()

    cap = cv2.VideoCapture(args.camera)
    if not cap.isOpened():
        raise SystemExit("Could not open camera")
    hsv_low = (args.h_low, args.s_low, args.v_low)
    hsv_high = (args.h_high, args.s_high, args.v_high)
    print(f"Using yellow HSV range: low={hsv_low} high={hsv_high}")

    last_cmd = None
    last_send = 0.0

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                time.sleep(0.03)
                continue

            if args.scale != 1.0:
                frame = cv2.resize(frame, None, fx=args.scale, fy=args.scale)

            rects, mask = detect_yellow_balls(
                frame, hsv_low, hsv_high, args.min_radius, args.min_circularity
            )
            target, area = choose_largest_target(rects, args.min_area)
            cmd, reason, dx = command_for_target(
                frame.shape[1], target, area, args.close_area, args.target_px
            )

            now = time.time()
            if (now - last_send) >= args.send_interval or cmd != last_cmd:
                ser.write(cmd.encode("ascii"))
                last_send = now
                last_cmd = cmd
                if dx is None:
                    print(f"cmd={cmd.strip()} reason={reason} area={area} dx=NA")
                else:
                    print(f"cmd={cmd.strip()} reason={reason} area={area} dx={dx:.1f}px")

            if args.show:
                if target is not None:
                    x, y, w, h = target
                    cv2.rectangle(frame, (x, y), (x + w, y + h), (40, 210, 40), 2)
                    cx = x + (w // 2)
                    cv2.line(frame, (cx, 0), (cx, frame.shape[0]), (0, 255, 0), 1)
                frame_cx = frame.shape[1] // 2
                cv2.line(frame, (frame_cx, 0), (frame_cx, frame.shape[0]), (0, 0, 255), 1)
                cv2.putText(
                    frame,
                    f"{reason} cmd={cmd.strip()} area={area} dx={dx if dx is not None else 'NA'}",
                    (10, 24),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    (20, 240, 240),
                    2,
                )
                cv2.imshow("human-track", frame)
                cv2.imshow("yellow-mask", mask)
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
