"""Slow visual pose measurements with a smooth, independent preview.

The camera is read by ONE capture thread. A display thread redraws the newest
frame with the most recent detections at ~15 Hz, so the operator sees a
continuous video even though pose solving runs much slower. Only the accepted
geometric marker detector is used; current ID0 pixels relocalize the camera on
every solved frame and no camera-to-arm pose is persisted.
"""
from __future__ import annotations

import json
import threading
import time
from pathlib import Path

import cv2
import numpy as np

from ..camera_intrinsics import apply_camera_intrinsics
from ..estimation import PoseEstimator
from ..kinematics import Kinematics
from ..marker_detection import ArucoDetector
from vision.live_benchmark import Camera

PREVIEW_HZ = 15.0


def _fit_mounts(manifest, kin, detections, camera_from_world):
    """Marker pose from each tag's PnP, expressed in its link frame at q=0."""
    import cv2
    K = np.asarray(manifest["camera"]["K"], dtype=float)
    dist = np.asarray(manifest["camera"]["distortion"], dtype=float)
    T_wc = np.linalg.inv(camera_from_world)
    fitted = {}
    for marker in manifest["markers"]:
        marker_id = int(marker["id"])
        if marker_id == 0 or marker_id not in detections:
            continue
        half = float(marker["marker_size_m"]) / 2.0
        obj = np.array([[-half, half, 0], [half, half, 0],
                        [half, -half, 0], [-half, -half, 0]], np.float32)
        ok, rvec, tvec = cv2.solvePnP(obj, detections[marker_id].astype(np.float32),
                                      K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            continue
        T_cm = np.eye(4)
        T_cm[:3, :3] = cv2.Rodrigues(rvec)[0]
        T_cm[:3, 3] = np.asarray(tvec).ravel()
        T_wm = T_wc @ T_cm
        T_wb = kin.body_pose(np.zeros(4), marker["body"])
        fitted[str(marker_id)] = np.linalg.inv(T_wb) @ T_wm
    return fitted


class _Hub:
    """Single camera reader with a latest-frame slot for many consumers."""

    def __init__(self, camera):
        self.camera = camera
        self._condition = threading.Condition()
        self._frame = None
        self._stamp = None
        self._seq = 0
        self._stop = threading.Event()
        self._error = None
        self._thread = threading.Thread(target=self._run, name="camera-hub", daemon=True)
        self._thread.start()

    def _run(self):
        try:
            while not self._stop.is_set():
                frame = self.camera.read()
                with self._condition:
                    self._frame, self._stamp = frame, self.camera.host_read_complete_s
                    self._seq += 1
                    self._condition.notify_all()
        except Exception as error:
            with self._condition:
                self._error = error
                self._condition.notify_all()

    def latest(self, after_seq, timeout=5.0):
        with self._condition:
            self._condition.wait_for(
                lambda: self._seq != after_seq or self._error or self._stop.is_set(),
                timeout=timeout)
            if self._error:
                raise RuntimeError("camera capture failed") from self._error
            if self._stop.is_set():
                raise RuntimeError("camera closed")
            if self._seq == after_seq:
                return None, None, after_seq
            return self._frame, self._stamp, self._seq

    def close(self):
        self._stop.set()
        with self._condition:
            self._condition.notify_all()
        self.camera.close()
        self._thread.join(timeout=6)


class VisualObservations:
    def __init__(self, manifest, camera_url, intrinsic_profile, output,
                 reference_q, marker_calibration=None, *, relative_zero=False,
                 rotate_preview_180=False):
        self.output = Path(output)
        self.output.mkdir(parents=True, exist_ok=True)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._latest = None
        self._error = None
        self._detections = {}
        self.relative_zero = relative_zero
        self.rotate_preview_180 = rotate_preview_180
        self.camera = Camera(camera_url, intrinsic_profile["image_size"][0]//2,
                             intrinsic_profile["image_size"][1]//2)
        try:
            first = self.camera.read()
            size = (first.shape[1], first.shape[0])
            measured = apply_camera_intrinsics(manifest, intrinsic_profile, size)
            self.estimator = PoseEstimator(measured, use_imu=False,
                                           calibration=marker_calibration,
                                           cache_extrinsics=False, pixel_sigma=2.)
            self.detector = ArucoDetector(measured["marker_dictionary"], recall=True,
                                         expected_ids=[m["id"] for m in measured["markers"]])
            self._measured = measured
            self._kin = Kinematics(measured)
            self.refits = 0
        except Exception:
            self.camera.close()
            raise
        self.marker_mounts_source = "fitted_profile" if marker_calibration is not None else "CAD_nominal"
        if relative_zero:
            self.marker_mounts_source = "awaiting_relative_reference"
        self.hub = _Hub(self.camera)
        self._detect_thread = threading.Thread(target=self._detect, name="aruco-pose", daemon=True)
        self._display_thread = threading.Thread(target=self._display, name="aruco-preview", daemon=True)
        self._detect_thread.start()
        self._display_thread.start()

    def take_latest(self):
        with self._lock:
            if self._error is not None:
                raise RuntimeError("visual observation worker failed") from self._error
            result, self._latest = self._latest, None
            return result

    def _refit(self, frame, detections):
        """Fit mounts at the current pose and rebuild the estimator."""
        import copy
        import cv2
        probe = PoseEstimator(self._measured, use_imu=False,
                              cache_extrinsics=False, pixel_sigma=2.)
        probe.update(None, timestamp_s=0.0, detections=detections)
        if probe._rvec is None:
            return False
        T_cw = np.eye(4)
        T_cw[:3, :3] = cv2.Rodrigues(probe._rvec)[0]
        T_cw[:3, 3] = np.asarray(probe._tvec).ravel()
        fitted = _fit_mounts(self._measured, self._kin, detections, T_cw)
        if len(fitted) < 4:
            return False
        manifest = copy.deepcopy(self._measured)
        for marker in manifest["markers"]:
            entry = fitted.get(str(marker["id"]))
            if entry is not None:
                marker["T_body_marker"] = entry.tolist()
        self.estimator = PoseEstimator(manifest, use_imu=False,
                                       cache_extrinsics=False, pixel_sigma=2.)
        self.refits += 1
        return True

    def _detect(self):
        seq = 0
        index = 0
        rejected = 0
        try:
            while not self._stop.is_set():
                frame, stamp, seq = self.hub.latest(seq)
                if frame is None:
                    continue
                detections = self.detector.detect(frame)
                with self._lock:
                    self._detections = detections
                if self.relative_zero:
                    # The operator holds zero during startup. Once fitted, a
                    # later loss of tracking must not turn a displaced pose
                    # into another zero.
                    if self.refits == 0:
                        if not self._refit(frame, detections):
                            continue
                        self.marker_mounts_source = "one_shot_relative_reference"
                elif (index == 0 or rejected >= 3) and self._refit(frame, detections):
                    rejected = 0
                result = self.estimator.update(None, timestamp_s=stamp,
                                               detections=detections)
                if result["status"] != "tracked":
                    rejected += 1
                else:
                    rejected = 0
                result.update({"timestamp_s": stamp,
                               "measurement_id": f"vision:{index}:{stamp:.6f}",
                               "timestamp_kind": "host_read_complete_not_exposure",
                               "processing_done_s": time.monotonic(),
                               "marker_mounts_source": self.marker_mounts_source,
                               "detector": self.detector.last_diagnostics,
                               "image_size": [frame.shape[1], frame.shape[0]]})
                with self._lock:
                    self._latest = result
                (self.output / "live.json").write_text(
                    json.dumps(result, indent=2, allow_nan=False) + "\n")
                index += 1
        except Exception as error:
            if not self._stop.is_set():
                with self._lock:
                    self._error = error

    def _display(self):
        seq = 0
        period = 1.0 / PREVIEW_HZ
        try:
            while not self._stop.is_set():
                frame, _stamp, seq = self.hub.latest(seq, timeout=1.0)
                if frame is None:
                    continue
                annotated = cv2.rotate(frame, cv2.ROTATE_180) if self.rotate_preview_180 else frame.copy()
                with self._lock:
                    detections = dict(self._detections)
                if self.rotate_preview_180:
                    h, w = frame.shape[:2]
                    detections = {i: np.array([w - 1, h - 1]) - c for i, c in detections.items()}
                if detections:
                    cv2.aruco.drawDetectedMarkers(
                        annotated, [c.astype(np.float32).reshape(1, 4, 2)
                                    for c in detections.values()],
                        np.array(list(detections), np.int32).reshape(-1, 1))
                cv2.putText(annotated, "live (detections update slower)",
                            (15, 30), cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 255, 255), 2)
                cv2.imwrite(str(self.output / "preview.jpg"), annotated,
                            [cv2.IMWRITE_JPEG_QUALITY, 85])
                time.sleep(period)
        except Exception:
            pass

    def close(self):
        self._stop.set()
        self.hub.close()
        self._detect_thread.join(timeout=10)
        self._display_thread.join(timeout=5)
        if self._detect_thread.is_alive():
            raise RuntimeError("visual observation worker did not stop")
