"""Slow visual pose measurements for the foreground IMU fusion loop.

Only the accepted geometric marker detector is used. Current ID0 pixels
relocalize the camera on EVERY processed frame; no camera-to-arm pose is loaded
from a saved session. Worker errors are delivered to the foreground caller.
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
from ..marker_detection import ArucoDetector
from vision.live_benchmark import Camera


class VisualObservations:
    def __init__(self, manifest, camera_url, intrinsic_profile, output,
                 reference_q, marker_calibration=None):
        self.output = Path(output)
        self.output.mkdir(parents=True, exist_ok=True)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._latest = None
        self._error = None
        self._prior = np.asarray(reference_q, dtype=float).copy()
        self.camera = Camera(camera_url, *intrinsic_profile["image_size"])
        try:
            self._first_frame = self.camera.read()
            self._first_stamp = self.camera.host_read_complete_s
            size = (self._first_frame.shape[1], self._first_frame.shape[0])
            measured = apply_camera_intrinsics(manifest, intrinsic_profile, size)
            self.estimator = PoseEstimator(measured, use_imu=False,
                                           calibration=marker_calibration,
                                           cache_extrinsics=False, pixel_sigma=2.)
            self.detector = ArucoDetector(measured["marker_dictionary"], recall=True,
                                         expected_ids=[m["id"] for m in measured["markers"]])
        except Exception:
            self.camera.close()
            raise
        self.marker_mounts_source = "fitted_profile" if marker_calibration is not None else "CAD_nominal"
        self._thread = threading.Thread(target=self._run, name="aruco-pose", daemon=True)
        self._thread.start()

    def set_prior(self, q_rad):
        prior = np.asarray(q_rad, dtype=float)
        if prior.shape != (4,) or not np.isfinite(prior).all():
            raise ValueError("visual joint prior must contain four finite angles")
        with self._lock:
            self._prior = prior.copy()

    def take_latest(self):
        with self._lock:
            if self._error is not None:
                raise RuntimeError("visual observation worker failed") from self._error
            result, self._latest = self._latest, None
            return result

    def _run(self):
        try:
            frame, stamp = self._first_frame, self._first_stamp
            self._first_frame = None
            index = 0
            while not self._stop.is_set():
                with self._lock:
                    prior = self._prior.copy()
                detections = self.detector.detect(frame)
                result = self.estimator.update(None, timestamp_s=stamp,
                                               detections=detections, joint_prior=prior)
                result.update({"timestamp_s": stamp, "measurement_id": f"vision:{index}:{stamp:.6f}",
                               "timestamp_kind": "host_read_complete_not_exposure",
                               "processing_done_s": time.monotonic(),
                               "marker_mounts_source": self.marker_mounts_source,
                               "detector": self.detector.last_diagnostics,
                               "image_size": [frame.shape[1], frame.shape[0]]})
                if detections:
                    cv2.aruco.drawDetectedMarkers(
                        frame, [c.astype(np.float32).reshape(1, 4, 2) for c in detections.values()],
                        np.array(list(detections), np.int32).reshape(-1, 1))
                cv2.imwrite(str(self.output / "preview.jpg"), frame,
                            [cv2.IMWRITE_JPEG_QUALITY, 95])
                (self.output / "live.json").write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")
                with self._lock:
                    self._latest = result
                index += 1
                if self._stop.is_set():
                    break
                frame = self.camera.read()
                stamp = self.camera.host_read_complete_s
        except Exception as error:
            if not self._stop.is_set():
                with self._lock:
                    self._error = error

    def close(self):
        self._stop.set()
        self.camera.close()
        self._thread.join(timeout=30)
        if self._thread.is_alive():
            raise RuntimeError("visual observation worker did not stop")
