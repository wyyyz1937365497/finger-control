"""Per-joint hinge angles from adjacent AprilTag relative rotations.

Ported from ``simulation/finger_sim/host/joint_tracking.py``. The planar-tag
pose has two nearly equal PnP branches, so every frame keeps all branch
combinations and picks the one closest to the previous accepted rotation.
The hinge axis and the zero rotation come from a one-off labelled capture;
they are never re-estimated while tracking.
"""
from __future__ import annotations

import itertools
import json
from pathlib import Path

import cv2
import numpy as np

MAX_PX = 3.0
MARGIN_PX = .5
MAX_ROT_DEG = 60.


def _rmse(predicted, observed):
    return float(np.sqrt(np.mean(np.sum(np.square(predicted - observed), axis=1))))


def pnp_candidates(points, pixels, K, distortion):
    ok, rvecs, tvecs, _ = cv2.solvePnPGeneric(
        points, pixels, K, distortion, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    out = []
    for r, t in zip(rvecs, tvecs) if ok else ():
        rotation = cv2.Rodrigues(r)[0]
        if np.all((points @ rotation.T + t.reshape(3))[:, 2] > 0):
            projected = cv2.projectPoints(points, r, t, K, distortion)[0].reshape(4, 2)
            out.append((_rmse(projected, pixels), rotation))
    return sorted(out, key=lambda c: c[0])


class JointSolver:
    """Loads ``joint_reference.json`` written by ``joint_reference.py``."""

    def __init__(self, manifest_path, reference_path, camera_info=None):
        self.manifest = json.loads(Path(manifest_path).read_text())
        self.reference = json.loads(Path(reference_path).read_text())
        self.points = {int(m["id"]): np.asarray(m["corners_marker_m"], dtype=float)
                       for m in self.manifest["markers"]}
        self.ids = sorted(self.points)
        if camera_info is None:
            camera = self.manifest["camera"]
            self.K = np.asarray(camera["K"], dtype=float)
            self.distortion = np.asarray(camera["distortion"], dtype=float)
        else:
            self.K = np.asarray(camera_info.k, dtype=float).reshape(3, 3)
            self.distortion = np.asarray(camera_info.d, dtype=float)
        # apriltag reports corners counter-clockwise as seen in the image;
        # the CAD marker frame lists them clockwise. ``corner_order`` maps one
        # onto the other (a reversed list, never a rotation).
        self.corner_order = [int(i) for i in self.reference.get("corner_order", [0, 1, 2, 3])]
        self.zero = [np.asarray(r, dtype=float) for r in self.reference["zero_rotations"]]
        self.axes = {int(k): np.asarray(v, dtype=float) for k, v in self.reference["axes"].items()}
        self.tags = [int(t) for t in self.reference["tag_order"]]

    def candidates(self, detections):
        missing = set(self.ids) - detections.keys()
        if missing:
            raise ValueError(f"missing marker(s) {sorted(missing)}")
        options = {}
        for i in self.ids:
            # IPPE_SQUARE needs the canonical TL,TR,BR,BL order; reorder the
            # detections, never the object points.
            pixels = np.asarray(detections[i], dtype=float)[self.corner_order]
            found = [c for c in pnp_candidates(self.points[i], pixels, self.K, self.distortion)
                     if c[0] <= MAX_PX]
            if not found:
                raise ValueError(f"unreliable PnP for ID{i}")
            ceiling = min(MAX_PX, found[0][0] + MARGIN_PX)
            options[i] = [r for error, r in found if error <= ceiling]
        return options

    def observe(self, detections, prior_deg=None):
        options = self.candidates(detections)
        prior = prior_deg or {}
        angles, magnitudes = {}, {}
        for j in range(1, 5):
            best = None
            for parent, child in itertools.product(options[self.tags[j - 1]],
                                                   options[self.tags[j]]):
                delta = (parent.T @ child) @ self.zero[j - 1].T
                vector = cv2.Rodrigues(delta)[0].reshape(3)
                angle = float(np.degrees(self.axes[j] @ vector))
                if abs(angle) > MAX_ROT_DEG:
                    continue
                score = abs(angle - prior.get(j, 0.))
                if best is None or score < best[0]:
                    best = (score, angle, float(np.degrees(np.linalg.norm(vector))))
            if best is None:
                raise ValueError(f"J{j}: no plausible branch pair")
            angles[j], magnitudes[j] = best[1], best[2]
        return angles, magnitudes
