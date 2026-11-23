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


def _capture_frames(path, size, field, label):
    report = json.loads(path.read_text())
    if report.get(field) != label or tuple(report["image_size"]) != size:
        raise ValueError(f"reference {path} is not a labelled {label} capture at {size}")
    return [{int(i): np.asarray(c) for i, c in frame["corners_px"].items()}
            for frame in report["frames"]]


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
        neutral_frames = _capture_frames(neutral_path, self.size, "reference",
                                         "operator_confirmed_mechanical_zero")
        forward_frames = _capture_frames(forward_path, self.size, "operator_label", "forward_flexion")
        self.neutral = self._reference(neutral_path, neutral_frames)
        forward = self._reference(forward_path, forward_frames)
        tilt = _angle(self.neutral, forward)
        if not 5. <= tilt < 60.:
            raise ValueError(f"forward example must be distinct from neutral (measured {tilt:.1f} deg)")
        self.forward = _unit(forward - (forward @ self.neutral) * self.neutral)
        self.plane_normal = np.cross(self.neutral, self.forward)
        self.base_neutral_lean_deg = self._base_reference(neutral_path, neutral_frames)
        self.reference = {"neutral_capture": str(neutral_path), "forward_capture": str(forward_path),
                          "neutral_chord_in_id0": self.neutral.tolist(),
                          "base_neutral_lean_deg": self.base_neutral_lean_deg,
                          "forward_direction_in_id0": self.forward.tolist(),
                          "forward_example_deg": tilt}

    def _poses(self, tag, pixels):
        candidates = _pnp_candidates(self.points[tag], pixels, self.K, self.distortion)
        if not candidates or candidates[0][0] > _MAX_REPROJECTION_PX:
            raise ValueError(f"unreliable PnP for ID{tag}")
        ceiling = min(_MAX_REPROJECTION_PX, candidates[0][0] + _BRANCH_MARGIN_PX)
        return [p for p in candidates if p[0] <= ceiling]

    def _directions(self, detections):
        missing = set(_IDS) - detections.keys()
        if missing:
            raise ValueError(f"missing marker(s) {sorted(missing)}")
        options = {}
        errors = {}
        for tag in _IDS:
            options[tag] = self._poses(tag, detections[tag])
            errors[tag] = options[tag][0][0]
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

    def _reference(self, path, frames):
        directions = []
        for detections in frames:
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

    def _base_reference(self, path, frames):
        # On this rig ID0 lies flat on the table and ID1's normal is
        # approximately parallel to the horizontal J1 hinge. Use that
        # constraint to reject the reflected planar ID1 pose.
        max_axis_tilt = np.sin(np.radians(12.))
        angles = []
        for detections in frames:
            if not {0, 1} <= detections.keys():
                continue
            try:
                bases = self._poses(0, detections[0])
                links = self._poses(1, detections[1])
            except ValueError:
                continue
            options = []
            for base, link in itertools.product(bases, links):
                marker = cv2.Rodrigues(base[1])[0].T @ cv2.Rodrigues(link[1])[0]
                up, axis = marker[:, 1], marker[:, 2]
                alignment = axis @ self.plane_normal
                if abs(axis[2]) > max_axis_tilt or abs(alignment) < .25:
                    continue
                # ID0 +Z is up; pick the sign of the hinge that points
                # toward increasing optical flexion.
                sine = (up[0] * axis[1] - up[1] * axis[0]) * np.sign(alignment)
                options.append(np.degrees(np.arctan2(sine, up[2])))
            if options and np.ptp(options) <= _MAX_BRANCH_SPREAD_DEG:
                angles.append(np.median(options))
        if len(angles) < 4 or np.ptp(angles) > _MAX_BRANCH_SPREAD_DEG:
            raise ValueError(f"{path} has no stable base-link lean; check ID0/ID1 mounts")
        return float(np.median(angles))

    def observe(self, detections):
        direction, errors, spread = self._directions(detections)
        x, y = direction @ self.neutral, direction @ self.forward
        if np.hypot(x, y) < .5:
            raise ValueError("finger points too far out of the calibrated flexion plane")
        return {"flexion_deg": float(np.degrees(np.arctan2(y, x))),
                "out_of_plane_deg": float(np.degrees(np.arcsin(np.clip(direction @ self.plane_normal, -1., 1.)))),
                "pnp_rmse_px": errors, "pnp_branch_spread_deg": spread}
