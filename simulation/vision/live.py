"""Laptop camera: YOLOE visual-prompt segmentation + XFeat learned features.

R: select the robot as a visual reference. C: clear. Q/Esc: exit.
The displayed correspondences and affine motion are 2-D image observations,
not mechanical joint keypoints, 3-D pose, or EKF vision updates.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import threading
import time
from collections import deque
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "models/accelerated_features"))
os.environ.setdefault("YOLO_CONFIG_DIR", str(ROOT / "models/ultralytics-config"))

import cv2
import numpy as np
import torch
from ultralytics import YOLOE
from modules.xfeat import XFeat

# YOLOE runs on CUDA on Windows, CPU elsewhere; XFeat stays on CPU.
DEFAULT_DEVICE = "cuda:0" if sys.platform == "win32" else "cpu"
DEFAULT_CAMERA = "0" if sys.platform == "win32" else "/dev/video0"


def resolve_device(name):
    """Fail loudly when CUDA is requested but unavailable; never fall back to CPU."""
    if name.startswith("cuda") and not torch.cuda.is_available():
        raise SystemExit(f"error: YOLOE device '{name}' requested but torch.cuda.is_available() "
                         "is False; pass --device cpu or install a CUDA-enabled torch build")
    return name


class LatestCamera:
    """Single-slot capture: inference cannot build up an old-frame queue."""

    def __init__(self, device):
        text = str(device)
        if sys.platform == "win32" and not text.isdigit():
            raise SystemExit(f"error: camera {device!r} must be an integer index on Windows, e.g. --camera 0")
        # Windows uses DirectShow; Linux keeps the V4L2 path.
        api = cv2.CAP_DSHOW if sys.platform == "win32" else cv2.CAP_V4L2
        self.cap = cv2.VideoCapture(int(text) if text.isdigit() else device, api)
        if not self.cap.isOpened():
            raise RuntimeError(f"cannot open {device}")
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        self.cap.set(cv2.CAP_PROP_FPS, 30)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.lock = threading.Lock()
        self.stopped = threading.Event()
        self.frame = None
        self.stamp = 0.0
        self.error = None
        self.thread = threading.Thread(target=self._read, daemon=True)
        self.thread.start()

    def _read(self):
        while not self.stopped.is_set():
            ok, frame = self.cap.read()
            stamp = time.monotonic()
            if not ok:
                self.error = "camera read failed"
                return
            frame = cv2.resize(frame, (640, 360), interpolation=cv2.INTER_AREA)
            with self.lock:
                self.frame, self.stamp = frame, stamp

    def latest(self):
        if self.error:
            raise RuntimeError(self.error)
        with self.lock:
            return self.frame, self.stamp

    def close(self):
        self.stopped.set()
        self.thread.join(timeout=1)
        self.cap.release()


class LearnedVision:
    def __init__(self, threads=4, device=DEFAULT_DEVICE):
        torch.set_num_threads(threads)
        cv2.setNumThreads(1)
        self.device = resolve_device(device)
        self.yolo = YOLOE(str(ROOT / "models/yoloe-26n-seg.pt"))
        self.xfeat = XFeat(top_k=768)
        self.reference = None
        self.box = None
        self.features = None
        self.yolo_times = deque(maxlen=120)
        self.xfeat_times = deque(maxlen=120)

    def extract(self, frame):
        started = time.perf_counter()
        features = self.xfeat.detectAndCompute(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))[0]
        return features, (time.perf_counter() - started) * 1000

    def set_reference(self, frame, roi):
        x, y, width, height = map(int, roi)
        x = max(0, min(x, frame.shape[1] - 1))
        y = max(0, min(y, frame.shape[0] - 1))
        width = min(width, frame.shape[1] - x)
        height = min(height, frame.shape[0] - y)
        if width < 16 or height < 16:
            raise ValueError("reference box must be at least 16x16 pixels")
        features, _ = self.extract(frame)
        points = features["keypoints"]
        keep = ((points[:, 0] >= x) & (points[:, 0] <= x + width)
                & (points[:, 1] >= y) & (points[:, 1] <= y + height))
        features = {key: value[keep] for key, value in features.items()}
        if len(features["keypoints"]) < 4:
            raise ValueError("reference region has fewer than four XFeat points")
        box = np.array([[x, y, x + width, y + height]], dtype=np.float32)
        # Per official YOLOE API, refer_image persists the visual embeddings.
        self.yolo.predict(frame, refer_image=frame,
                          visual_prompts={"bboxes": box, "cls": np.array([0])},
                          imgsz=416, conf=0.25, device=self.device, verbose=False)
        self.reference = frame.copy()
        self.box = box[0]
        self.features = features
        self.yolo_times.clear()
        self.xfeat_times.clear()
        print(f"REFERENCE_READY roi={roi} XFeat={len(points[keep])}", flush=True)

    def clear_reference(self):
        self.reference = self.box = self.features = None
        self.yolo_times.clear()
        self.xfeat_times.clear()

    def process(self, frame):
        output = frame.copy()
        features, xfeat_ms = self.extract(frame)
        points = features["keypoints"].cpu().numpy()
        state = {"device": self.device, "status": "select_reference", "xfeat_points": len(points),
                 "xfeat_ms": xfeat_ms, "yolo_ms": None,
                 "detections": [], "matches": 0, "inliers": 0,
                 "image_affine_2d": None, "is_3d_pose": False}
        self.xfeat_times.append(xfeat_ms)
        display_points = points
        if self.reference is not None:
            started = time.perf_counter()
            result = self.yolo.predict(frame, imgsz=416, conf=0.25,
                                        device=self.device, verbose=False)[0]
            if self.device.startswith("cuda"):
                torch.cuda.synchronize(self.device)  # CUDA timing needs a sync barrier
            state["yolo_ms"] = (time.perf_counter() - started) * 1000
            self.yolo_times.append(state["yolo_ms"])
            detections = result.boxes
            if detections is not None:
                for xyxy, confidence in zip(detections.xyxy.cpu().numpy(),
                                             detections.conf.cpu().numpy()):
                    state["detections"].append({"box_xyxy": xyxy.tolist(),
                                                  "confidence": float(confidence)})
                    a, b, c, d = map(int, xyxy)
                    cv2.rectangle(output, (a, b), (c, d), (0, 220, 255), 2)
                    cv2.putText(output, f"YOLOE robot {confidence:.2f}", (a, max(18, b - 5)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 220, 255), 1)
                if len(detections):
                    bounds = detections.xyxy[torch.argmax(detections.conf)].cpu().numpy()
                    display_points = points[(points[:, 0] >= bounds[0]) & (points[:, 0] <= bounds[2])
                                            & (points[:, 1] >= bounds[1]) & (points[:, 1] <= bounds[3])]
            if result.masks is not None:
                masks = result.masks.data.cpu().numpy()
                mask = np.any(masks > 0.5, axis=0).astype(np.uint8)
                mask = cv2.resize(mask, (frame.shape[1], frame.shape[0]), interpolation=cv2.INTER_NEAREST).astype(bool)
                output[mask] = (0.75 * output[mask] + 0.25 * np.array([0, 220, 255])).astype(np.uint8)
            state["status"] = "target_detected" if state["detections"] else "target_not_detected"
            if len(points):
                idx_ref, idx_now = self.xfeat.match(self.features["descriptors"],
                                                   features["descriptors"], min_cossim=0.82)
                ref_points = self.features["keypoints"][idx_ref].cpu().numpy()
                now_points = points[idx_now.cpu().numpy()]
                state["matches"] = len(now_points)
                if len(now_points) >= 4:
                    affine, mask = cv2.estimateAffinePartial2D(ref_points, now_points,
                                                              method=cv2.RANSAC,
                                                              ransacReprojThreshold=3)
                    if affine is not None and mask is not None:
                        state["inliers"] = int(mask.sum())
                        if state["inliers"] >= 4:
                            state["image_affine_2d"] = affine.tolist()
                            for before, after in zip(ref_points[mask.ravel() != 0], now_points[mask.ravel() != 0]):
                                cv2.line(output, tuple(before.astype(int)), tuple(after.astype(int)), (220, 80, 220), 1)
        for point in display_points:
            cv2.circle(output, tuple(np.rint(point).astype(int)), 2, (50, 255, 50), -1)
        state["displayed_points"] = len(display_points)
        state["xfeat_median_ms"] = float(np.median(self.xfeat_times))
        state["yolo_median_ms"] = float(np.median(self.yolo_times)) if self.yolo_times else None
        return output, state

def _window_is_open(title):
    try:
        return cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) >= 1
    except cv2.error as error:
        # Qt destroys guiReceiver on close instead of returning visibility -1.
        if error.code == cv2.Error.StsNullPtr:
            return False
        raise



def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera", default=DEFAULT_CAMERA)
    parser.add_argument("--device", default=DEFAULT_DEVICE,
                        help="YOLOE torch device (default: cuda:0 on Windows, cpu elsewhere)")
    parser.add_argument("--threads", type=int, default=4)
    parser.add_argument("--roi", nargs=4, type=int, metavar=("X", "Y", "WIDTH", "HEIGHT"),
                        help="initial visual example, in displayed 640x360 coordinates")
    parser.add_argument("--seconds", type=float, default=0)
    parser.add_argument("--no-window", action="store_true")
    parser.add_argument("--output", type=Path, default=ROOT.parent / "results/learned-vision")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    model = LearnedVision(args.threads, device=args.device)
    camera = LatestCamera(args.camera)
    started = time.monotonic()
    previous_stamp = None
    frames = detections = 0
    last_report = 0.0
    state = {}
    title = "Finger Vision: YOLOE + XFeat | R: select robot | C: clear | Q: quit"
    if not args.no_window:
        cv2.namedWindow(title, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(title, 1152, 648)
    try:
        while not args.seconds or time.monotonic() - started < args.seconds:
            frame, stamp = camera.latest()
            if frame is None or stamp == previous_stamp:
                time.sleep(0.005)
                continue
            previous_stamp = stamp
            if frames == 0 and args.roi is not None:
                model.set_reference(frame, args.roi)
            annotated, state = model.process(frame)
            frames += 1
            detections += bool(state["detections"])
            state.update({"frames": frames, "frames_with_detections": detections,
                          "host_read_complete_s": stamp,
                          "frame_age_s": time.monotonic() - stamp,
                          "elapsed_s": time.monotonic() - started})
            state["processed_hz"] = frames / state["elapsed_s"]
            text = f"XFeat {state['xfeat_ms']:.0f}ms / {state['xfeat_points']} pts  matches {state['matches']} inliers {state['inliers']}"
            cv2.putText(annotated, text, (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)
            if state["yolo_ms"] is None:
                status_text = "YOLOE idle: press R and select the robot"
            else:
                status_text = f"YOLOE {state['yolo_ms']:.0f}ms | {state['status']} | {state['processed_hz']:.1f} Hz"
            status_color = (0, 80, 255) if state["status"] == "target_not_detected" else (0, 220, 255)
            cv2.putText(annotated, status_text, (10, 39), cv2.FONT_HERSHEY_SIMPLEX, 0.45, status_color, 1)
            cv2.putText(annotated, "R: select robot | C: clear | Q: exit | 2D features, NOT 3D pose",
                        (10, 347), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (255, 255, 255), 1)
            if not args.no_window:
                cv2.imshow(title, annotated)
                key = cv2.waitKey(1) & 255
                if key in (ord("q"), 27) or not _window_is_open(title):
                    break
                if key == ord("r"):
                    roi = cv2.selectROI(title, frame, fromCenter=False, showCrosshair=True)
                    if roi[2] and roi[3]:
                        try:
                            model.set_reference(frame, roi)
                        except ValueError as error:
                            print(f"[reference] {error}", flush=True)
                if key == ord("c"):
                    model.clear_reference()
            if time.monotonic() - last_report >= 1:
                (args.output / "live.json").write_text(json.dumps(state, indent=2) + "\n")
                cv2.imwrite(str(args.output / "preview.jpg"), annotated)
                print(json.dumps(state), flush=True)
                last_report = time.monotonic()
            if frames == 1:
                print("LEARNED_VISION_READY", flush=True)
    finally:
        camera.close()
        cv2.destroyAllWindows()
        state.update({"torch": torch.__version__, "opencv": cv2.__version__, "device": args.device})
        (args.output / "report.json").write_text(json.dumps(state, indent=2) + "\n")
    return 0 if frames else 1


if __name__ == "__main__":
    raise SystemExit(main())
