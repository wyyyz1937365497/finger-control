"""Measure whole-finger fore/aft tilt from raw ArUco positions, without CAD IK."""
from __future__ import annotations

import itertools
import json

import cv2
import numpy as np

from ..camera_intrinsics import apply_camera_intrinsics
from .zero_reference import _pnp_candidates

_IDS = (0, 1, 4)
_MAX_REPROJECTION_PX = 3.0
_BRANCH_MARGIN_PX = .5
_MAX_BRANCH_SPREAD_DEG = 3.


def _unit(v):
    return v / np.linalg.norm(v)


def _angle(a, b):
    return float(np.degrees(np.arctan2(np.linalg.norm(np.cross(a, b)), a @ b)))


class OpticalFlexion:
    """Signed tilt of the ID1→ID4 chord in the measured fore/aft plane.

    The plane is constructed from stationary zero and operator-labelled forward
    examples, in the ID0 frame. No CAD link or joint pose enters the measurement.
    """

    def __init__(self, manifest, intrinsics, neutral_path, forward_path):
        self.size = tuple(intrinsics["image_size"])
        camera = apply_camera_intrinsics(manifest, intrinsics, self.size)["camera"]
        self.K = np.asarray(camera["K"])
        self.distortion = np.asarray(camera["distortion"])
        self.points = {int(m["id"]): np.asarray(m["corners_marker_m"])
                       for m in manifest["markers"] if m["id"] in _IDS}
        self.neutral = self._reference(neutral_path, "reference", "operator_confirmed_mechanical_zero")
        forward = self._reference(forward_path, "operator_label", "forward_flexion")
        tilt = _angle(self.neutral, forward)
        if not 5. <= tilt < 60.:
            raise ValueError(f"forward example must be distinct from neutral (measured {tilt:.1f} deg)")
        self.forward = _unit(forward - (forward @ self.neutral) * self.neutral)
        self.plane_normal = np.cross(self.neutral, self.forward)
        self.reference = {"neutral_capture": str(neutral_path), "forward_capture": str(forward_path),
                          "neutral_chord_in_id0": self.neutral.tolist(),
                          "forward_direction_in_id0": self.forward.tolist(),
                          "forward_example_deg": tilt}

    def _directions(self, detections):
        missing = set(_IDS) - detections.keys()
        if missing:
            raise ValueError(f"missing marker(s) {sorted(missing)}")
        options = {}
        errors = {}
        for tag in _IDS:
            candidates = _pnp_candidates(self.points[tag], detections[tag], self.K, self.distortion)
            if not candidates or candidates[0][0] > _MAX_REPROJECTION_PX:
                raise ValueError(f"unreliable PnP for ID{tag}")
            errors[tag] = candidates[0][0]
            ceiling = min(_MAX_REPROJECTION_PX, candidates[0][0] + _BRANCH_MARGIN_PX)
            options[tag] = [p for p in candidates if p[0] <= ceiling]
        directions = []
        for base, proximal, distal in itertools.product(*(options[i] for i in _IDS)):
            # Positions in the same camera frame; common translation cancels.
            # Apply ID0's rotation inverse to remove common camera rotation.
            difference = distal[2] - proximal[2]
            if np.linalg.norm(difference) < 1e-6:
                raise ValueError("ID1→ID4 chord is degenerate")
            directions.append(cv2.Rodrigues(base[1])[0].T @ _unit(difference))
        spread = max(_angle(directions[0], v) for v in directions)
        if spread > _MAX_BRANCH_SPREAD_DEG:
            raise ValueError(f"competing PnP poses disagree by {spread:.1f} deg")
        return directions[0], errors, spread

    def _reference(self, path, field, label):
        report = json.loads(path.read_text())
        if report.get(field) != label or tuple(report["image_size"]) != self.size:
            raise ValueError(f"reference {path} is not a labelled {label} capture at {self.size}")
        directions = []
        for frame in report["frames"]:
            detections = {int(i): np.asarray(c) for i, c in frame["corners_px"].items()}
            try:
                direction, _, _ = self._directions(detections)
            except ValueError:
                continue
            directions.append(direction)
        if len(directions) < 4:
            raise ValueError(f"{path} has fewer than four reliable frames")
        center = _unit(np.median(directions, axis=0))
        if np.quantile([_angle(center, v) for v in directions], .9) > _MAX_BRANCH_SPREAD_DEG:
            raise ValueError(f"{path} did not hold a stable pose")
        return center

    def observe(self, detections):
        direction, errors, spread = self._directions(detections)
        x, y = direction @ self.neutral, direction @ self.forward
        if np.hypot(x, y) < .5:
            raise ValueError("finger points too far out of the calibrated flexion plane")
        return {"flexion_deg": float(np.degrees(np.arctan2(y, x))),
                "out_of_plane_deg": float(np.degrees(np.arcsin(np.clip(direction @ self.plane_normal, -1., 1.)))),
                "pnp_rmse_px": errors, "pnp_branch_spread_deg": spread}
