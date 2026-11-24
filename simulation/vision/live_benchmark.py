"""Native-resolution Jetson/USB ArUco detection, without neural networks.

Uses the project's declared ArUco dictionary with classic, AprilTag-quadrilateral
and ArUco3 detectors, multi-scale search, original-pixel bit validation and
ambiguity rejection. Only ID/corner observations are reported: no camera
calibration, 3-D pose, serial access or motor control.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
import threading
from pathlib import Path

import cv2
import numpy as np


ROOT = Path(__file__).resolve().parent


class Camera:
    """Bounded latest-frame slot; timestamps are receive time, not exposure time."""

    def __init__(self, device, width, height):
        network = device.startswith("tcp://")
        if network:
            self.cap = cv2.VideoCapture(
                device, cv2.CAP_FFMPEG,
                [cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 10000,
                 cv2.CAP_PROP_READ_TIMEOUT_MSEC, 5000])
        else:
            self.cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            self.cap.release()
            raise RuntimeError(f"cannot open {device}")
        if not network:
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            self.cap.set(cv2.CAP_PROP_FPS, 30)
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.width, self.height = int(width), int(height)
        self.native_size = None
        self.host_read_complete_s = None
        self.host_read_unix_s = None
        self.dropped_frames = 0
        self._frame = None
        self._stamp = None
        self._error = None
        self._condition = threading.Condition()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._capture, daemon=True)
        self._thread.start()

    def _capture(self):
        try:
            while not self._stop.is_set():
                ok, frame = self.cap.read()
                stamp = time.monotonic()
                if not ok:
                    raise RuntimeError("camera stream ended or read failed")
                native = (frame.shape[1], frame.shape[0])
                scale = min(1., self.width / native[0], self.height / native[1])
                if scale < 1:
                    frame = cv2.resize(frame, (round(native[0]*scale), round(native[1]*scale)),
                                       interpolation=cv2.INTER_AREA)
                with self._condition:
                    self.native_size = native
                    self.dropped_frames += self._frame is not None
                    self._frame, self._stamp = frame, stamp
                    self._condition.notify_all()
        except Exception as error:
            with self._condition:
                self._error = error
                self._condition.notify_all()
        finally:
            self.cap.release()

    def read(self):
        with self._condition:
            if not self._condition.wait_for(
                    lambda: self._frame is not None or self._error is not None or self._stop.is_set(),
                    timeout=10):
                raise RuntimeError("no new camera frame within 10 seconds")
            if self._error is not None:
                raise RuntimeError("camera capture failed") from self._error
            if self._stop.is_set():
                raise RuntimeError("camera closed")
            frame, self._frame = self._frame, None
            self.host_read_complete_s = self._stamp
            self.host_read_unix_s = time.time()
            return frame

    def close(self):
        self._stop.set()
        with self._condition:
            self._condition.notify_all()
        self._thread.join(timeout=6)
        if self._thread.is_alive():
            raise RuntimeError("camera decoder did not stop within its read timeout")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera", default="tcp://127.0.0.1:8081",
                        help="Jetson Matroska TCP URL through SSH, or V4L2 device")
    parser.add_argument("--width", type=int, default=3264,
                        help="capture request / maximum processing width; no upscaling")
    parser.add_argument("--height", type=int, default=2464,
                        help="capture request / maximum processing height; aspect ratio preserved")
    parser.add_argument("--seconds", type=float, default=15.)
    parser.add_argument("--show", action="store_true")
    parser.add_argument("--standard", action="store_true", help="baseline SUBPIX detector only")
    parser.add_argument("--manifest", type=Path, default=ROOT.parent / "models/manifest.json")
    parser.add_argument("--output", type=Path, default=ROOT.parent / "results/jetson-aruco/live")
    parser.add_argument("--calibrate-camera", type=Path,
                        help="fit ONLY intrinsics/distortion from the existing known-size tags")
    args = parser.parse_args()
    if args.width <= 0 or args.height <= 0 or args.seconds <= 0:
        parser.error("--width, --height and --seconds must be positive")
    sys.path.insert(0, str(ROOT.parent))
    from finger_sim.marker_detection import ArucoDetector

    manifest = json.loads(args.manifest.read_text())
    expected = {int(m["id"]): m["body"] for m in manifest["markers"]}
    detector = ArucoDetector(manifest["marker_dictionary"], recall=not args.standard,
                             expected_ids=expected)
    args.output.mkdir(parents=True, exist_ok=True)
    cv2.setNumThreads(4)
    camera = Camera(args.camera, args.width, args.height)
    title = "ArUco + AprilTag quads - no neural networks - Q/Esc to exit"
    records, counts, all_seen = [], dict.fromkeys(expected, 0), 0
    unexpected, ambiguous = set(), set()
    intrinsics = None
    calibration_status = None
    if args.calibrate_camera:
        print("[calibration] Existing squares only: ID0=30mm, ID1..4=14mm. "
              "Change viewing angles/distance and cover the image; no fixed camera extrinsics are saved.",
              flush=True)
    started = time.monotonic()
    try:
        if args.show:
            cv2.namedWindow(title, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(title, min(args.width, 1280), min(args.height, 960))
        while time.monotonic() - started < args.seconds:
            frame = camera.read()
            began = time.perf_counter()
            detections = detector.detect(frame)
            elapsed_ms = (time.perf_counter()-began)*1000
            diagnostics = detector.last_diagnostics
            unexpected.update(diagnostics["unexpected_ids"])
            ambiguous.update(diagnostics["ambiguous_ids"])
            for marker_id in expected:
                counts[marker_id] += marker_id in detections
            all_seen += set(expected).issubset(detections)
            if args.calibrate_camera:
                if intrinsics is None:
                    from finger_sim.camera_intrinsics import SquareTagCalibration
                    intrinsics = SquareTagCalibration(
                        {int(m["id"]): float(m["marker_size_m"]) for m in manifest["markers"]},
                        (frame.shape[1], frame.shape[0]))
                if intrinsics.observe(detections, camera.host_read_complete_s):
                    calibration_status = intrinsics.calibrate()
                    (args.output / "camera-calibration-live.json").write_text(
                        json.dumps(calibration_status, indent=2)+"\n")
                    print("[calibration] "+json.dumps(calibration_status), flush=True)
                    if calibration_status["status"] == "ready":
                        args.calibrate_camera.parent.mkdir(parents=True, exist_ok=True)
                        args.calibrate_camera.write_text(json.dumps(calibration_status, indent=2)+"\n")
                        print(f"CAMERA_INTRINSICS_READY {args.calibrate_camera}", flush=True)
            record = {"index": len(records), "ids": sorted(detections),
                      "corners": {str(i): c.tolist() for i, c in detections.items()},
                      "detection_ms": elapsed_ms, "diagnostics": diagnostics,
                      "host_read_complete_s": camera.host_read_complete_s}
            records.append(record)
            # The consumed frame is exclusive to this thread; capture replaces its slot.
            if detections:
                cv2.aruco.drawDetectedMarkers(
                    frame, [c.astype(np.float32).reshape(1, 4, 2) for c in detections.values()],
                    np.array(list(detections), np.int32).reshape(-1, 1))
            cv2.putText(frame, f"IDs {sorted(detections)} | all five {all_seen}/{len(records)}",
                        (25, 45), cv2.FONT_HERSHEY_SIMPLEX, 1., (0, 255, 255), 2)
            if calibration_status is not None:
                cv2.putText(frame, f"INTRINSICS: {calibration_status['status']} - move viewpoint",
                            (25, 85), cv2.FONT_HERSHEY_SIMPLEX, .8, (0, 255, 255), 2)
            cv2.imwrite(str(args.output / "preview.jpg"), frame,
                        [cv2.IMWRITE_JPEG_QUALITY, 95])
            progress = {"frames": len(records), "elapsed_s": time.monotonic()-started,
                        "ids": sorted(detections), "source_size": camera.native_size,
                        "processing_size": [frame.shape[1], frame.shape[0]],
                        "detected_counts": counts, "all_detected_frames": all_seen,
                        "unexpected_ids": sorted(unexpected), "ambiguous_ids": sorted(ambiguous),
                        "detection_ms": elapsed_ms, "diagnostics": diagnostics,
                        "mode": "standard" if args.standard else "high-recall",
                        "dropped_frames": camera.dropped_frames}
            progress["intrinsic_calibration"] = calibration_status
            (args.output / "live.json").write_text(json.dumps(progress, indent=2)+"\n")
            print(json.dumps(progress), flush=True)
            if args.show:
                cv2.imshow(title, frame)
                key = cv2.waitKey(1) & 255
                if key in (ord("q"), 27) or cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) < 1:
                    break
            if len(records) == 1:
                print("ARUCO_DETECTION_READY", flush=True)
            if calibration_status is not None and calibration_status["status"] == "ready":
                break
    finally:
        if args.show:
            cv2.destroyAllWindows()
        camera.close()
    if not records:
        raise RuntimeError("no camera observations were processed")
    report = {
        "schema": "finger-live-aruco-1", "source": args.camera,
        "source_size": camera.native_size, "processing_size": progress["processing_size"],
        "mode": progress["mode"], "dictionary": manifest["marker_dictionary"],
        "frames": len(records), "all_detected_frames": all_seen,
        "per_marker": [{"id": i, "body": expected[i], "detected": n,
                        "detection_percent": 100*n/len(records)} for i, n in counts.items()],
        "unexpected_ids": sorted(unexpected), "ambiguous_ids": sorted(ambiguous),
        "intrinsic_calibration": calibration_status,
        "limits": ["Pixel corners and detection availability only; no metric pose accuracy.",
                   "Expected-ID filtering is declared by the manifest, not inferred from image positions.",
                   "No cached/previous-frame corners are returned for a missing tag.",
                   "Receive timestamps are not exposure timestamps."]}
    (args.output / "report.json").write_text(json.dumps(report, indent=2)+"\n")
    (args.output / "records.json").write_text(json.dumps(records, indent=2)+"\n")
    print("ARUCO_DETECTION_DONE "+json.dumps(report), flush=True)
    if args.calibrate_camera and (calibration_status is None or calibration_status["status"] != "ready"):
        print("CAMERA_CALIBRATION_INCOMPLETE: diverse real views are still required", flush=True)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
