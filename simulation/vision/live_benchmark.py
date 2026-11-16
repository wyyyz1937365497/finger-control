"""Laptop-camera smoke test for the benchmark's detection pipeline.

Runs the same YOLOE / XFeat / KLT / hybrid components used by
benchmark_features.py on live native-resolution frames (default 1280x720).

There is no CAD model of the physical scene here, so this reports detection,
mask and 2-D correspondence availability only. It does not estimate or claim a
3-D joint pose, and it never opens the serial port or enables motors.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

import benchmark_features as bench

ROOT = Path(__file__).resolve().parent


class Camera:
    def __init__(self, device, width, height):
        text = str(device)
        if sys.platform == "win32" and not text.isdigit():
            raise SystemExit(f"error: camera {device!r} must be an integer index on Windows, e.g. --camera 0")
        # Windows uses DirectShow; Linux keeps the V4L2 path.
        api = cv2.CAP_DSHOW if sys.platform == "win32" else cv2.CAP_V4L2
        self.cap = cv2.VideoCapture(int(text) if text.isdigit() else device, api)
        if not self.cap.isOpened():
            raise RuntimeError(f"cannot open {device}")
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_FPS, 30)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.width, self.height = int(width), int(height)

    def read(self):
        ok, frame = self.cap.read()
        if not ok:
            raise RuntimeError("camera read failed")
        if frame.shape[1] != self.width or frame.shape[0] != self.height:
            frame = cv2.resize(frame, (self.width, self.height),
                               interpolation=cv2.INTER_AREA)
        return frame

    def close(self):
        self.cap.release()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera", default=("0" if sys.platform == "win32" else "/dev/video0"))
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--seconds", type=float, default=15.0)
    parser.add_argument("--device", default=bench.DEFAULT_DEVICE,
                        help="YOLOE torch device (default: cuda:0 on Windows, cpu elsewhere)")
    parser.add_argument("--roi", nargs=4, type=int, required=True,
                        metavar=("X", "Y", "WIDTH", "HEIGHT"),
                        help="reference box in native camera pixels")
    parser.add_argument("--threads", type=int, default=4)
    parser.add_argument("--conf", type=float, default=0.10,
                        help="YOLOE confidence; the 0.25 benchmark default misses this real scene")
    parser.add_argument("--output", type=Path,
                        default=ROOT.parent / "results/laptop-vision-hires")
    args = parser.parse_args()

    args.output.mkdir(parents=True, exist_ok=True)
    bench.torch.set_num_threads(args.threads)
    bench.YOLO_CONF = float(args.conf)
    cv2.setNumThreads(1)

    xfeat = bench.XFeatEngine()
    yolo = bench.YoloEngine(device=args.device)
    camera = Camera(args.camera, args.width, args.height)
    records, yolo_records = [], []
    try:
        reference = camera.read()
        cv2.imwrite(str(args.output / "reference.png"), reference)
        x, y, w, h = args.roi
        box = np.array([[x, y, x + w, y + h]], dtype=np.float32)
        yolo.set_prompt(reference, box)
        detected, ref_box, ref_mask, prompt_ms = yolo.detect(reference)
        if ref_mask is None or not np.any(ref_mask):
            raise RuntimeError("YOLOE produced no reference mask; move the robot into the ROI")
        cv2.imwrite(str(args.output / "reference-mask.png"), ref_mask)

        mask = ref_mask > 0
        reference_gray = cv2.cvtColor(reference, cv2.COLOR_BGR2GRAY)
        ref_features, reference_ms = xfeat.extract(reference)
        inside = bench.in_mask(mask, ref_features["keypoints"].cpu().numpy())
        ref_features = {key: value[inside] for key, value in ref_features.items()}
        corners = cv2.goodFeaturesToTrack(
            reference_gray, maxCorners=bench.MAX_CORRESPONDENCES,
            qualityLevel=bench.SHI_TOMASI_QUALITY,
            minDistance=bench.SHI_TOMASI_MIN_DISTANCE,
            mask=mask.astype(np.uint8) * 255)
        klt_ref = (np.zeros((0, 2), np.float32) if corners is None
                   else corners.reshape(-1, 2).astype(np.float32))
        klt_cur = None
        hybrid_ref = np.zeros((0, 2), np.float32)
        hybrid_cur = hybrid_ref
        previous_gray = reference_gray
        started = time.monotonic()
        last_report = 0.0
        index = 0
        while time.monotonic() - started < args.seconds:
            frame = camera.read()
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            features, extract_ms = xfeat.extract(frame)

            if klt_cur is None:
                tracked, keep = bench.fb_track(reference_gray, gray, klt_ref)
                klt_cur, klt_ref = tracked, klt_ref[keep]
            else:
                tracked, keep = bench.fb_track(previous_gray, gray, klt_cur)
                klt_cur, klt_ref = tracked, klt_ref[keep]

            ref_xy, cur_xy, scores, match_ms = xfeat.match(ref_features, features)
            good = bench.in_mask(mask, ref_xy)
            ref_xy, cur_xy = bench.cap_pairs(ref_xy[good], cur_xy[good], scores[good])

            hybrid_started = time.perf_counter()
            if index % bench.HYBRID_REFRESH_EVERY == 0 or len(hybrid_cur) < bench.HYBRID_MIN_TRACKS:
                hybrid_ref, hybrid_cur = ref_xy.copy(), cur_xy.copy()
                hybrid_ms = extract_ms + match_ms
            else:
                tracked, keep = bench.fb_track(previous_gray, gray, hybrid_cur)
                hybrid_cur, hybrid_ref = tracked, hybrid_ref[keep]
                hybrid_ms = bench.elapsed_ms(hybrid_started)

            detected, box_xyxy, frame_mask, yolo_ms = yolo.detect(frame)
            annotated = frame.copy()
            if box_xyxy is not None:
                a, b, c, d = map(int, box_xyxy)
                cv2.rectangle(annotated, (a, b), (c, d), (0, 220, 255), 2)
                cv2.putText(annotated, "YOLOE robot", (a, max(18, b - 6)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 220, 255), 2)
            for before, after in zip(ref_xy, cur_xy):
                cv2.line(annotated, tuple(np.rint(before).astype(int)),
                         tuple(np.rint(after).astype(int)), (220, 80, 220), 1)
            for point in cur_xy:
                cv2.circle(annotated, tuple(np.rint(point).astype(int)), 3, (50, 255, 50), -1)
            cv2.putText(annotated,
                        f"{args.width}x{args.height} xfeat {extract_ms:.0f}ms "
                        f"match {len(cur_xy)} yolo {yolo_ms:.0f}ms",
                        (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

            records.append({"index": index, "matches": int(len(cur_xy)),
                            "klt_tracks": int(len(klt_cur)),
                            "hybrid_tracks": int(len(hybrid_cur)),
                            "xfeat_extract_ms": round(extract_ms, 3),
                            "xfeat_match_ms": round(match_ms, 3),
                            "hybrid_ms": round(hybrid_ms, 3)})
            yolo_records.append({"index": index, "detected": bool(detected),
                                 "box_xyxy": box_xyxy, "yolo_ms": round(yolo_ms, 3)})
            previous_gray = gray
            index += 1
            now = time.monotonic()
            if now - last_report >= 1:
                last_report = now
                cv2.imwrite(str(args.output / "preview.jpg"), annotated,
                            [cv2.IMWRITE_JPEG_QUALITY, 92])
                print(json.dumps({"frames": index,
                                  "matches": len(cur_xy),
                                  "klt_tracks": len(klt_cur),
                                  "detected": bool(detected),
                                  "xfeat_ms": round(extract_ms, 1),
                                  "yolo_ms": round(yolo_ms, 1)}), flush=True)
        elapsed = time.monotonic() - started
    finally:
        camera.close()

    matches = [r["matches"] for r in records]
    klt = [r["klt_tracks"] for r in records]
    hybrid = [r["hybrid_tracks"] for r in records]
    summary = {
        "schema": "finger-live-detection-smoke-1",
        "camera": args.camera, "width": args.width, "height": args.height,
        "roi": args.roi, "seconds": round(elapsed, 3), "frames": len(records),
        "yolo_conf": float(args.conf),
        "processed_hz": round(len(records) / elapsed, 3),
        "reference_xfeat_points": int(len(ref_features["keypoints"])),
        "reference_xfeat_ms": round(reference_ms, 3),
        "reference_prompt_ms": round(prompt_ms, 3),
        "detection_rate": round(float(np.mean([r["detected"] for r in yolo_records])), 4),
        "xfeat_matches_median": float(np.median(matches)),
        "xfeat_matches_min_max": [int(min(matches)), int(max(matches))],
        "klt_tracks_median": float(np.median(klt)),
        "hybrid_tracks_median": float(np.median(hybrid)),
        "xfeat_extract_ms_median": float(np.median([r["xfeat_extract_ms"] for r in records])),
        "xfeat_match_ms_median": float(np.median([r["xfeat_match_ms"] for r in records])),
        "yolo_ms_median": float(np.median([r["yolo_ms"] for r in yolo_records])),
        "device": args.device,
        "limits": ["2-D detection/correspondences only; no 3-D pose, joint angles or camera calibration",
                   "reference mask comes from YOLOE on the same reference frame, not an oracle",
                   "YOLOE prompt is a manual ROI; no automatic initialization claim"],
    }
    (args.output / "records.json").write_text(json.dumps(
        {"summary": summary, "frames": records, "yolo": yolo_records}, indent=2) + "\n")
    (args.output / "report.json").write_text(json.dumps(summary, indent=2) + "\n")
    print("LIVE_DETECTION_DONE " + json.dumps(summary), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
