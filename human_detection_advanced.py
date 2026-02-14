import argparse
import cv2
import numpy as np
from ultralytics import YOLO


HEAD = [0, 1, 2, 3, 4]
TORSO = [5, 6, 11, 12]
ARMS = [7, 8, 9, 10]
LEGS = [13, 14, 15, 16]


def iou_xyxy(a, b):
    ax1, ay1, ax2, ay2 = a
    bx1, by1, bx2, by2 = b
    inter_x1 = max(ax1, bx1)
    inter_y1 = max(ay1, by1)
    inter_x2 = min(ax2, bx2)
    inter_y2 = min(ay2, by2)
    iw = max(0, inter_x2 - inter_x1)
    ih = max(0, inter_y2 - inter_y1)
    inter = iw * ih
    area_a = max(0, ax2 - ax1) * max(0, ay2 - ay1)
    area_b = max(0, bx2 - bx1) * max(0, by2 - by1)
    union = area_a + area_b - inter + 1e-9
    return inter / union


def simple_nms(cands, iou_thr=0.45):
    cands = sorted(cands, key=lambda x: x["score"], reverse=True)
    keep = []
    for c in cands:
        if all(iou_xyxy(c["bbox"], k["bbox"]) <= iou_thr for k in keep):
            keep.append(c)
    return keep


def expand_box(x1, y1, x2, y2, w, h, pad=0.12):
    bw = x2 - x1
    bh = y2 - y1
    x1 = max(0, int(x1 - bw * pad))
    y1 = max(0, int(y1 - bh * pad))
    x2 = min(w - 1, int(x2 + bw * pad))
    y2 = min(h - 1, int(y2 + bh * pad))
    return [x1, y1, x2, y2]


def parse_source(src):
    return int(src) if src.isdigit() else src


def main(args):
    det_model = YOLO(args.det_weights)
    pose_model = None if args.no_pose else YOLO(args.pose_weights)

    cap = cv2.VideoCapture(parse_source(args.source))
    if not cap.isOpened():
        raise RuntimeError(f"Cannot open source: {args.source}")
    if args.cam_width > 0:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.cam_width)
    if args.cam_height > 0:
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.cam_height)

    writer = None
    if args.output:
        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
        fps = cap.get(cv2.CAP_PROP_FPS)
        if fps <= 1:
            fps = 30
        w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        writer = cv2.VideoWriter(args.output, fourcc, fps, (w, h))

    frame_idx = 0
    last_final_dets = []

    while True:
        ok, frame = cap.read()
        if not ok:
            break

        frame_idx += 1
        do_infer = ((frame_idx - 1) % max(1, args.process_every)) == 0
        h, w = frame.shape[:2]

        if do_infer:
            proc = cv2.resize(frame, (args.proc_width, args.proc_height))
            scale_x = w / float(args.proc_width)
            scale_y = h / float(args.proc_height)
            candidates = []

            det_res = det_model.predict(
                source=proc,
                imgsz=args.imgsz,
                conf=args.det_conf,
                iou=args.det_iou,
                verbose=False,
                device=args.device
            )[0]

            if det_res.boxes is not None and len(det_res.boxes) > 0:
                boxes_xyxy = det_res.boxes.xyxy.cpu().numpy()
                boxes_cls = det_res.boxes.cls.cpu().numpy().astype(int)
                boxes_conf = det_res.boxes.conf.cpu().numpy()
                for b, c, s in zip(boxes_xyxy, boxes_cls, boxes_conf):
                    if c == 0 and s >= args.det_conf:
                        x1, y1, x2, y2 = b
                        candidates.append({
                            "bbox": [
                                int(x1 * scale_x), int(y1 * scale_y),
                                int(x2 * scale_x), int(y2 * scale_y)
                            ],
                            "score": float(s),
                            "label": "human-full(det)"
                        })

            do_pose = (pose_model is not None) and (((frame_idx - 1) % max(1, args.pose_every)) == 0)
            if do_pose:
                pose_res = pose_model.predict(
                    source=proc,
                    imgsz=args.imgsz,
                    conf=args.pose_conf,
                    iou=args.pose_iou,
                    verbose=False,
                    device=args.device
                )[0]

                if pose_res.keypoints is not None and len(pose_res.keypoints) > 0:
                    kxy_all = pose_res.keypoints.xy.cpu().numpy()
                    kcf_all = pose_res.keypoints.conf.cpu().numpy()
                    for person_idx in range(kxy_all.shape[0]):
                        kxy = kxy_all[person_idx]
                        kcf = kcf_all[person_idx]
                        visible = kcf >= args.kp_conf

                        n_visible = int(visible.sum())
                        head_vis = int(visible[HEAD].sum())
                        torso_vis = int(visible[TORSO].sum())
                        arms_vis = int(visible[ARMS].sum())
                        legs_vis = int(visible[LEGS].sum())

                        major_region = (head_vis > 0) or (torso_vis >= 1) or (legs_vis >= 1) or (arms_vis >= 2)
                        is_partial_human = (n_visible >= args.min_visible_kp) and major_region

                        if is_partial_human:
                            pts = kxy[visible]
                            x1, y1 = np.min(pts[:, 0]), np.min(pts[:, 1])
                            x2, y2 = np.max(pts[:, 0]), np.max(pts[:, 1])
                            x1, y1 = x1 * scale_x, y1 * scale_y
                            x2, y2 = x2 * scale_x, y2 * scale_y
                            bbox = expand_box(x1, y1, x2, y2, w, h, pad=0.20)
                            score = float(np.mean(kcf[visible])) if n_visible > 0 else 0.0
                            candidates.append({
                                "bbox": bbox,
                                "score": score,
                                "label": f"human-partial(pose) kp:{n_visible}"
                            })

                        if args.draw_keypoints:
                            for j in range(17):
                                if visible[j]:
                                    x = int(kxy[j, 0] * scale_x)
                                    y = int(kxy[j, 1] * scale_y)
                                    cv2.circle(frame, (x, y), 3, (0, 255, 255), -1)

            last_final_dets = simple_nms(candidates, iou_thr=args.fuse_iou)

        final_dets = last_final_dets

        for d in final_dets:
            x1, y1, x2, y2 = d["bbox"]
            score = d["score"]
            label = d["label"]
            cv2.rectangle(frame, (x1, y1), (x2, y2), (30, 220, 30), 2)
            cv2.putText(frame, f"{label} {score:.2f}", (x1, max(20, y1 - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (30, 220, 30), 2)

        cv2.putText(frame, f"Humans: {len(final_dets)}", (10, 28),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (40, 255, 40), 2)
        cv2.putText(frame, f"fast={args.process_every} pose={args.pose_every} no_pose={args.no_pose}",
                    (10, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (40, 220, 220), 2)

        cv2.imshow("Advanced Human Detection (full + partial)", frame)
        if writer is not None:
            writer.write(frame)

        key = cv2.waitKey(1) & 0xFF
        if key == 27 or key == ord("q"):
            break

    cap.release()
    if writer is not None:
        writer.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--source", type=str, default="0", help="0 for webcam, or path to video/image")
    p.add_argument("--output", type=str, default="", help="optional output video path, e.g. out.mp4")
    p.add_argument("--det-weights", type=str, default="yolov8n.pt")
    p.add_argument("--pose-weights", type=str, default="yolov8n-pose.pt")
    p.add_argument("--device", type=str, default="cpu", help="cpu, cuda:0, etc.")
    p.add_argument("--imgsz", type=int, default=320, help="lower for speed, higher for accuracy")
    p.add_argument("--proc-width", type=int, default=640, help="internal processing width")
    p.add_argument("--proc-height", type=int, default=360, help="internal processing height")
    p.add_argument("--cam-width", type=int, default=640, help="capture width, 0 keeps camera default")
    p.add_argument("--cam-height", type=int, default=360, help="capture height, 0 keeps camera default")
    p.add_argument("--process-every", type=int, default=2, help="run model once every N frames")
    p.add_argument("--pose-every", type=int, default=4, help="run pose once every N frames")
    p.add_argument("--no-pose", action="store_true", help="disable pose for max speed")
    p.add_argument("--det-conf", type=float, default=0.35)
    p.add_argument("--det-iou", type=float, default=0.50)
    p.add_argument("--pose-conf", type=float, default=0.20)
    p.add_argument("--pose-iou", type=float, default=0.50)
    p.add_argument("--kp-conf", type=float, default=0.35)
    p.add_argument("--min-visible-kp", type=int, default=4)
    p.add_argument("--fuse-iou", type=float, default=0.45)
    p.add_argument("--draw-keypoints", action="store_true")
    main(p.parse_args())
