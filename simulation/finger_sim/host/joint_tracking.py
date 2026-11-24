"""Per-joint angles from adjacent ArUco tags, gated by one IMU per link.

Each joint reads the relative rotation between its parent and child tags. A
planar tag has two nearly equal PnP poses, so every frame keeps all branch
combinations and picks the one closest to the previous accepted rotation.
Angles are measured about a per-joint axis fitted once from a labelled
forward capture; that axis is never re-estimated while tracking.
"""
from __future__ import annotations

import itertools
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from ..camera_intrinsics import apply_camera_intrinsics
from .zero_reference import _pnp_candidates

_MAX_PX = 3.0
_MARGIN_PX = .5
_MAX_ROT_DEG = 60.


def _unit(v):
    return v / max(float(np.linalg.norm(v)), 1e-12)


class JointTracker:
    def __init__(self, manifest, intrinsics, neutral_path, forward_path):
        self.size = tuple(intrinsics["image_size"])
        camera = apply_camera_intrinsics(manifest, intrinsics, self.size)["camera"]
        self.K = np.asarray(camera["K"])
        self.distortion = np.asarray(camera["distortion"])
        self.points = {int(m["id"]): np.asarray(m["corners_marker_m"]) for m in manifest["markers"]}
        self.ids = sorted(self.points)
        neutral = self._frames(neutral_path, "reference", "operator_confirmed_mechanical_zero")
        forward = self._frames(forward_path, "operator_label", "forward_flexion")
        # Pass 1: branch-continuous relative rotations, no axis needed yet.
        zero_rots = self._rotations(neutral)
        forward_rots = self._rotations(forward)
        if len(zero_rots) < 4 or len(forward_rots) < 4:
            raise ValueError("need at least four usable frames in each capture")
        self.zero = [np.median([r[j - 1] for r in zero_rots], axis=0) for j in range(1, 5)]
        self.axes, self.axis_quality = {}, {}
        for j in range(1, 5):
            vectors = [Rotation.from_matrix(r[j - 1] @ self.zero[j - 1].T).as_rotvec()
                       for r in forward_rots]
            mean = np.mean(vectors, axis=0)
            magnitude = np.degrees(np.linalg.norm(mean))
            if magnitude < 3.:
                raise ValueError(f"J{j}: labelled forward capture does not separate this axis "
                                 f"({magnitude:.1f} deg)")
            self.axes[j] = _unit(mean)
            self.axis_quality[j] = {"mean_deg": float(magnitude),
                                    "frame_p90_deg": float(np.quantile(
                                        [np.degrees(np.linalg.norm(v)) for v in vectors], .9))}
        self.reference = {"neutral_capture": str(neutral_path), "forward_capture": str(forward_path),
                          "joint_axes_in_parent_tag": {f"J{j}": a.tolist() for j, a in self.axes.items()},
                          "axis_quality": self.axis_quality,
                          "note": "adjacent-tag relative rotation; no CAD link pose is used; "
                                  "positive follows the labelled forward capture"}

    def _frames(self, path, field, label):
        report = json.loads(Path(path).read_text())
        if report.get(field) != label or tuple(report["image_size"]) != self.size:
            raise ValueError(f"{path} is not a labelled {label} capture at {self.size}")
        return report["frames"]

    def _candidates(self, detections):
        missing = set(self.ids) - detections.keys()
        if missing:
            raise ValueError(f"missing marker(s) {sorted(missing)}")
        options = {}
        for i in self.ids:
            found = [c for c in _pnp_candidates(self.points[i], detections[i], self.K, self.distortion)
                     if c[0] <= _MAX_PX]
            if not found:
                raise ValueError(f"unreliable PnP for ID{i}")
            ceiling = min(_MAX_PX, found[0][0] + _MARGIN_PX)
            options[i] = [cv2.Rodrigues(c[1])[0] for c in found if c[0] <= ceiling]
        return options

    def _pick(self, options, previous):
        """Relative rotation per joint, choosing the branch closest to ``previous``."""
        chosen = []
        for index, j in enumerate(range(1, 5)):
            reference = None if previous is None else previous[index]
            best = None
            for parent, child in itertools.product(options[j - 1], options[j]):
                rotation = parent.T @ child
                if reference is not None:
                    gap = np.degrees(np.linalg.norm(
                        Rotation.from_matrix(rotation @ reference.T).as_rotvec()))
                else:
                    gap = np.degrees(np.linalg.norm(Rotation.from_matrix(rotation).as_rotvec()))
                if best is None or gap < best[0]:
                    best = (gap, rotation)
            chosen.append(best[1])
        return chosen

    def _rotations(self, frames, prior=None):
        """Sequence of relative rotations with branch continuity across frames."""
        previous = None if prior is None else [prior[j - 1] for j in range(1, 5)]
        out = []
        for frame in frames:
            detections = {int(i): np.asarray(c) for i, c in frame["corners_px"].items()}
            try:
                options = self._candidates(detections)
            except ValueError:
                continue
            rotation = self._pick(options, previous)
            previous = rotation
            out.append(rotation)
        return out

    def observe(self, detections, prior_deg=None):
        options = self._candidates(detections)
        prior = {} if prior_deg is None else prior_deg
        angles, magnitudes = {}, {}
        previous = None
        for j in range(1, 5):
            best = None
            for parent, child in itertools.product(options[j - 1], options[j]):
                delta = (parent.T @ child) @ self.zero[j - 1].T
                vector = Rotation.from_matrix(delta).as_rotvec()
                angle = float(np.degrees(self.axes[j] @ vector))
                if abs(angle) > _MAX_ROT_DEG:
                    continue
                score = abs(angle - prior.get(j, 0.))
                if best is None or score < best[0]:
                    best = (score, angle, float(np.degrees(np.linalg.norm(vector))))
            if best is None:
                raise ValueError(f"J{j}: no plausible branch pair")
            angles[j] = best[1]
            magnitudes[j] = best[2]
        return angles, magnitudes
