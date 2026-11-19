"""Measured camera intrinsics from square-tag views; camera pose is never persisted.

Square ArUco/AprilTag detections are the only input. Every visible tag is its own
planar calibration view: the metric square size is known, the relative placement
of tags is NOT required, and each accepted observation contributes exactly one
4-point plane-to-image correspondence set in native pixels.

Novelty (normalized polygon shape, image center and apparent scale) rejects
repeated static frames, so streaming identical or jittering images can never
manufacture a calibration. All acceptance thresholds below are conservative
constants fixed a priori; none were tuned on any recorded video.

``calibrate()`` solves with ``cv2.calibrateCameraExtended`` (zero-skew pinhole,
5-coefficient Brown-Conrady distortion estimated freely, never forced to zero)
and returns ``status`` ``"ready"``, ``"insufficient_views"`` or
``"ill_conditioned"`` with progress/quality reasons. Non-ready results never
contain ``K`` or ``distortion``.

The ready profile (schema ``finger-camera-intrinsics-1``) carries only intrinsic
quantities: image size, marker sizes, K, distortion and measured fit quality.
No rvec/tvec and no camera-to-arm/world transform is stored anywhere; those are
re-estimated online from the base marker on every placement.
"""
from __future__ import annotations

import copy
import math
from collections.abc import Mapping
from dataclasses import dataclass

import cv2
import numpy as np

__all__ = ["INTRINSICS_PROFILE_SCHEMA", "SquareTagCalibration", "apply_camera_intrinsics"]

INTRINSICS_PROFILE_SCHEMA = "finger-camera-intrinsics-1"

# Readiness criteria, fixed a priori and conservative.
_MIN_DISTINCT_VIEWS = 12      # distinct kept square observations
_MIN_COVERAGE_CELLS = 2       # occupied cells of a 3x3 grid over view centers
_MIN_CENTER_SPREAD = 0.025    # std of normalized view centers per axis
_MIN_RADIAL_EXTENT = 0.30     # max center distance from image center (half-diagonal units)
_MIN_SCALE_RATIO = 1.25       # max/min apparent marker size (distance diversity)

# Per-observation usability and novelty thresholds (normalized coordinates).
_MIN_SIDE_PX = 6.0
_CORNER_MARGIN_PX = 1.0
_NOVELTY_SHAPE_TOL = 8e-3
_NOVELTY_CENTER_TOL = 0.01
_NOVELTY_SCALE_TOL = 0.03     # |log apparent-size ratio|
_MAX_SAMPLES = 100

# Post-solve physical/quality gates.
_F_RANGE_REL = (0.2, 50.0)    # focal length relative to the larger image side
_F_ASPECT_TOL = 0.05          # |fx - fy| / mean(fx, fy); square pixels
_PRINCIPAL_MARGIN = 0.05      # principal point inside the image plus 5% margin
_K1_LIMIT = 1.0
_K2_LIMIT = 1.5
_K3_LIMIT = 1.0
_TANGENTIAL_LIMIT = 0.1
_MAX_RMS_PX = 1.5
_MAX_VIEW_RMS_PX = 3.0
_STD_F_REL = 0.05             # reject focal uncertainty above 5%, not just low residuals
_STD_PRINCIPAL_REL = 0.05     # std(cx), std(cy) relative to width/height
_STD_RADIAL_MAX = 0.5
_STD_TANGENTIAL_MAX = 0.2

# apply_camera_intrinsics() resolution compatibility.
_RESOLUTION_ASPECT_TOL = 0.005  # allow integer resize rounding, not a different camera crop
_SOLVE_CRITERIA = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 200, 1e-12)


@dataclass
class _Sample:
    tag_id: int
    corners: np.ndarray   # (4, 2) native pixels
    timestamp_s: float
    center_norm: np.ndarray  # (2,) centroid / (w, h)
    scale_norm: float        # mean side length / image diagonal
    shape: np.ndarray        # (6,) similarity-invariant polygon descriptor


def _validated_size(value: object, name: str) -> tuple[int, int]:
    if isinstance(value, (tuple, list)) and len(value) == 2:
        out = []
        for v in value:
            if isinstance(v, bool) or not isinstance(v, (int, np.integer)) or int(v) <= 0:
                break
            out.append(int(v))
        else:
            return out[0], out[1]
    raise ValueError(f"{name} must be two positive integers, got {value!r}")


def _object_corners(tag_size_m: float) -> np.ndarray:
    """Marker-plane corners matching the detector's TL,TR,BR,BL corner order."""
    half = 0.5 * tag_size_m
    return np.array([[-half, half, 0.0], [half, half, 0.0],
                     [half, -half, 0.0], [-half, -half, 0.0]])


def _is_convex(corners: np.ndarray) -> bool:
    edges = np.roll(corners, -1, axis=0) - corners
    nxt = np.roll(edges, -1, axis=0)
    cross = edges[:, 0] * nxt[:, 1] - edges[:, 1] * nxt[:, 0]
    return bool(np.all(cross > 1e-9) or np.all(cross < -1e-9))


def _sides(corners: np.ndarray) -> np.ndarray:
    return np.linalg.norm(np.roll(corners, -1, axis=0) - corners, axis=1)


def _shape_descriptor(corners: np.ndarray) -> np.ndarray:
    """Similarity-and-rotation invariant quadrilateral shape (projective evidence)."""
    diagonals = np.array([np.linalg.norm(corners[0] - corners[2]),
                          np.linalg.norm(corners[1] - corners[3])])
    total = float(_sides(corners).sum())
    return np.concatenate([np.sort(_sides(corners)), np.sort(diagonals)]) / total


class SquareTagCalibration:
    """Accumulates diverse square-tag planar views and solves measured intrinsics.

    Not thread-safe. ``observe()`` accepts one frame's ``{marker_id: (4, 2)
    corners}`` dict in native pixels (OpenCV ArUco corner order); it returns True
    only when at least one new diverse sample was kept. Structurally malformed
    input raises ``TypeError``/``ValueError``; usable-but-rejected observations
    (unknown id, degenerate, out of image, duplicate of a kept sample) return
    False and record a reason in ``last_observation``.
    """

    def __init__(self, marker_sizes: dict[int, float], image_size: tuple[int, int]):
        if not isinstance(marker_sizes, Mapping) or not marker_sizes:
            raise ValueError("marker_sizes must be a non-empty mapping of marker id to metric square size")
        sizes: dict[int, float] = {}
        for key, value in marker_sizes.items():
            try:
                tag = int(key)
            except (TypeError, ValueError) as exc:
                raise ValueError(f"marker id {key!r} must be an integer") from exc
            size = float(value)
            if not math.isfinite(size) or size <= 0:
                raise ValueError(f"marker {tag} size must be a positive metric length")
            sizes[tag] = size
        self._marker_sizes = sizes
        self._w, self._h = _validated_size(image_size, "image_size")
        self._samples: list[_Sample] = []
        self._observations_total = 0
        self._observations_accepted = 0
        self._rejections: dict[str, int] = {}
        self.last_observation: dict = {}

    # ------------------------------------------------------------------ input
    def observe(self, detections: dict[int, np.ndarray], timestamp_s: float) -> bool:
        timestamp = float(timestamp_s)
        if not math.isfinite(timestamp):
            raise ValueError("timestamp_s must be finite")
        if not isinstance(detections, Mapping):
            raise TypeError("detections must be a mapping of marker id to (4, 2) corners")
        self._observations_total += 1
        try:
            keys = sorted(detections)
        except TypeError:
            keys = list(detections)
        reasons: list[str] = []
        added = 0
        for key in keys:
            try:
                tag = int(key)
            except (TypeError, ValueError) as exc:
                raise ValueError(f"detection key {key!r} must be an integer marker id") from exc
            try:
                corners = np.asarray(detections[key], dtype=float).reshape(4, 2)
            except (TypeError, ValueError) as exc:
                raise ValueError(f"corners for marker {tag} must be a (4, 2) array") from exc
            reason = self._usability_reason(tag, corners)
            if reason is not None:
                reason = f"marker_{tag}:{reason}"
                self._rejections[reason] = self._rejections.get(reason, 0) + 1
                reasons.append(reason)
                continue
            sample = self._make_sample(tag, corners, timestamp)
            duplicate = self._find_duplicate(sample)
            if duplicate is not None:
                # Same geometry as a kept sample: refresh it, never grow diversity.
                self._samples[duplicate] = sample
                reason = f"marker_{tag}:duplicate_of_kept_sample"
                self._rejections[reason] = self._rejections.get(reason, 0) + 1
                reasons.append(reason)
                continue
            self._samples.append(sample)
            added += 1
            if len(self._samples) > _MAX_SAMPLES:
                self._evict_most_redundant()
        self._observations_accepted += added
        accepted = added > 0
        self.last_observation = {"accepted": accepted, "reasons": reasons,
                                 "kept_samples": len(self._samples)}
        return accepted

    def _usability_reason(self, tag: int, corners: np.ndarray) -> str | None:
        if tag not in self._marker_sizes:
            return "unknown_marker_id"
        if not np.all(np.isfinite(corners)):
            return "nonfinite_corners"
        if (corners[:, 0].min() < -_CORNER_MARGIN_PX
                or corners[:, 0].max() > self._w + _CORNER_MARGIN_PX
                or corners[:, 1].min() < -_CORNER_MARGIN_PX
                or corners[:, 1].max() > self._h + _CORNER_MARGIN_PX):
            return "corners_outside_image"
        if not _is_convex(corners):
            return "degenerate_polygon"
        sides = _sides(corners)
        if float(sides.min()) < _MIN_SIDE_PX:
            return "marker_too_small"
        if float(sides.max()) > 0.9 * math.hypot(self._w, self._h):
            return "marker_implausibly_large"
        return None

    def _make_sample(self, tag: int, corners: np.ndarray, timestamp_s: float) -> _Sample:
        center = corners.mean(axis=0) / np.array([float(self._w), float(self._h)])
        scale = float(_sides(corners).mean()) / math.hypot(self._w, self._h)
        return _Sample(tag_id=tag, corners=corners.copy(), timestamp_s=timestamp_s,
                       center_norm=center, scale_norm=scale,
                       shape=_shape_descriptor(corners))

    def _find_duplicate(self, sample: _Sample) -> int | None:
        for i, kept in enumerate(self._samples):
            if kept.tag_id != sample.tag_id:
                continue
            if (np.linalg.norm(kept.shape - sample.shape) < _NOVELTY_SHAPE_TOL
                    and np.linalg.norm(kept.center_norm - sample.center_norm) < _NOVELTY_CENTER_TOL
                    and abs(math.log(sample.scale_norm / kept.scale_norm)) < _NOVELTY_SCALE_TOL):
                return i
        return None

    @staticmethod
    def _redundancy(a: _Sample, b: _Sample) -> float:
        return (float(np.linalg.norm(a.shape - b.shape)) / _NOVELTY_SHAPE_TOL
                + float(np.linalg.norm(a.center_norm - b.center_norm)) / _NOVELTY_CENTER_TOL
                + abs(math.log(a.scale_norm / b.scale_norm)) / _NOVELTY_SCALE_TOL)

    def _evict_most_redundant(self) -> None:
        best: tuple[float, int, int] | None = None
        for i in range(len(self._samples)):
            for j in range(i + 1, len(self._samples)):
                score = self._redundancy(self._samples[i], self._samples[j])
                if best is None or score < best[0]:
                    best = (score, i, j)
        _, i, j = best
        a, b = self._samples[i], self._samples[j]
        drop = min((a.timestamp_s, a.tag_id, i), (b.timestamp_s, b.tag_id, j))[2]
        del self._samples[drop]

    # ------------------------------------------------------------- diagnostics
    def _coverage(self) -> dict:
        n = len(self._samples)
        if n == 0:
            return {"distinct_samples": 0, "center_std_x": 0.0, "center_std_y": 0.0,
                    "grid3x3_cells": 0, "max_radius_norm": 0.0, "scale_ratio_max_min": 1.0}
        centers = np.array([s.center_norm for s in self._samples])
        cells = {(min(int(c[0] * 3), 2), min(int(c[1] * 3), 2)) for c in centers}
        scales = [s.scale_norm for s in self._samples]
        return {"distinct_samples": n,
                "center_std_x": float(centers[:, 0].std()),
                "center_std_y": float(centers[:, 1].std()),
                "grid3x3_cells": len(cells),
                "max_radius_norm": float(np.linalg.norm(centers - [0.5, 0.5], axis=1).max()),
                "scale_ratio_max_min": float(max(scales) / min(scales))}

    def _readiness_checks(self, coverage: dict) -> list[tuple[str, float, float]]:
        return [("distinct_views", coverage["distinct_samples"], _MIN_DISTINCT_VIEWS),
                ("coverage_cells_3x3", coverage["grid3x3_cells"], _MIN_COVERAGE_CELLS),
                ("center_spread_x", coverage["center_std_x"], _MIN_CENTER_SPREAD),
                ("center_spread_y", coverage["center_std_y"], _MIN_CENTER_SPREAD),
                ("radial_extent", coverage["max_radius_norm"], _MIN_RADIAL_EXTENT),
                ("scale_diversity", coverage["scale_ratio_max_min"], _MIN_SCALE_RATIO)]

    def _criteria_report(self, checks: list[tuple[str, float, float]]) -> dict:
        return {name: {"required": required, "observed": observed, "met": observed >= required}
                for name, observed, required in checks}

    def _progress(self, coverage: dict, checks: list[tuple[str, float, float]]) -> dict:
        per_tag: dict[str, int] = {}
        for s in self._samples:
            per_tag[str(s.tag_id)] = per_tag.get(str(s.tag_id), 0) + 1
        return {"observations_total": self._observations_total,
                "observations_accepted": self._observations_accepted,
                "distinct_samples": len(self._samples),
                "per_tag_samples": {k: per_tag[k] for k in sorted(per_tag)},
                "rejections": {k: self._rejections[k] for k in sorted(self._rejections)},
                "coverage": coverage,
                "criteria": self._criteria_report(checks)}

    # --------------------------------------------------------------- calibration
    def calibrate(self) -> dict:
        coverage = self._coverage()
        checks = self._readiness_checks(coverage)
        progress = self._progress(coverage, checks)
        failed = [name for name, observed, required in checks if observed < required]
        if failed:
            return {"status": "insufficient_views", "reasons": failed, "progress": progress}

        samples = list(self._samples)
        object_points = [_object_corners(self._marker_sizes[s.tag_id]).astype(np.float32)
                         for s in samples]
        image_points = [s.corners.astype(np.float32) for s in samples]
        f0 = 0.83 * max(self._w, self._h)
        k0 = np.array([[f0, 0., self._w/2.], [0., f0, self._h/2.], [0., 0., 1.]])
        flags = (cv2.CALIB_FIX_ASPECT_RATIO | cv2.CALIB_ZERO_TANGENT_DIST
                 | cv2.CALIB_FIX_K1 | cv2.CALIB_FIX_K2 | cv2.CALIB_FIX_K3
                 | cv2.CALIB_FIX_PRINCIPAL_POINT)
        try:
            rms, k_mat, dist, _rvecs, _tvecs, std_intr, _std_extr, per_view = (
                cv2.calibrateCameraExtended(
                    object_points, image_points, (self._w, self._h),
                    k0, np.zeros((1, 5), dtype=np.float64),
                    flags=flags, criteria=_SOLVE_CRITERIA))
        except cv2.error as exc:
            detail = " ".join(str(exc).split())[:200]
            return {"status": "ill_conditioned", "reasons": ["calibration_solver_failed"],
                    "progress": progress, "quality": {"solver_error": detail}}

        # OpenCV reports Euclidean reprojection RMS (not coordinate RMS / sqrt(2)).
        rms = float(rms)
        view_rms = np.asarray(per_view, dtype=float).reshape(-1).tolist()
        quality = {"reprojection_rms_px": rms, "max_view_rms_px": max(view_rms)}

        reasons: list[str] = []
        k_mat = np.asarray(k_mat, dtype=float)
        dist_vec = np.asarray(dist, dtype=float).ravel()
        std = np.asarray(std_intr, dtype=float).ravel()
        if not (np.all(np.isfinite(k_mat)) and np.all(np.isfinite(dist_vec))):
            reasons.append("nonfinite_calibration_solution")
        if not math.isfinite(rms):
            reasons.append("nonfinite_reprojection_residual")
        elif not reasons:
            fx, fy = float(k_mat[0, 0]), float(k_mat[1, 1])
            cx, cy = float(k_mat[0, 2]), float(k_mat[1, 2])
            f_ref = max(self._w, self._h)
            if not (all(_F_RANGE_REL[0] * f_ref < f < _F_RANGE_REL[1] * f_ref for f in (fx, fy))):
                reasons.append("focal_length_out_of_physical_range")
            if abs(fx - fy) > _F_ASPECT_TOL * 0.5 * (fx + fy):
                reasons.append("focal_aspect_inconsistent_with_square_pixels")
            if not (-_PRINCIPAL_MARGIN * self._w <= cx <= (1.0 + _PRINCIPAL_MARGIN) * self._w
                    and -_PRINCIPAL_MARGIN * self._h <= cy <= (1.0 + _PRINCIPAL_MARGIN) * self._h):
                reasons.append("principal_point_outside_image")
            if rms > _MAX_RMS_PX:
                reasons.append("reprojection_rms_too_high")
            if max(view_rms) > _MAX_VIEW_RMS_PX:
                reasons.append("per_view_reprojection_rms_too_high")
            k1, k2, p1, p2, k3 = (float(v) for v in dist_vec[:5])
            if abs(k1) > _K1_LIMIT or abs(k2) > _K2_LIMIT or abs(k3) > _K3_LIMIT:
                reasons.append("radial_distortion_out_of_physical_range")
            if abs(p1) > _TANGENTIAL_LIMIT or abs(p2) > _TANGENTIAL_LIMIT:
                reasons.append("tangential_distortion_out_of_physical_range")
            if std.size >= 9 and np.all(np.isfinite(std[:9])):
                std_fx, std_fy, std_cx, std_cy, sk1, sk2, sp1, sp2, sk3 = (float(v) for v in std[:9])
                std_dist = [sk1, sk2, sp1, sp2, sk3]
                if std_fx > _STD_F_REL * abs(fx) or std_fy > _STD_F_REL * abs(fy):
                    reasons.append("focal_uncertainty_too_large")
            else:
                reasons.append("uncertainty_unavailable")
                std_fx = std_fy = std_cx = std_cy = 0.0
                std_dist = [0.0]*5
        if reasons:
            return {"status": "ill_conditioned", "reasons": sorted(reasons),
                    "progress": progress, "quality": quality}

        timestamps = [s.timestamp_s for s in samples]
        return {
            "status": "ready",
            "schema": INTRINSICS_PROFILE_SCHEMA,
            "image_size": [int(self._w), int(self._h)],
            "marker_sizes_m": {str(t): float(v) for t, v in sorted(self._marker_sizes.items())},
            "K": [[float(v) for v in row] for row in k_mat],
            "distortion": [float(v) for v in dist_vec],
            "measured": {
                "method": "cv2.calibrateCameraExtended, constrained pinhole: principal point fixed "
                          "at image center, zero distortion, square pixels, one focal length",
                "input": "square-tag corner observations in native pixels",
                "views_used": len(samples),
                "tag_ids": sorted({s.tag_id for s in samples}),
                "first_timestamp_s": min(timestamps),
                "last_timestamp_s": max(timestamps),
                "reprojection_rms_px": rms,
                "max_view_rms_px": max(view_rms),
                "std_fx_px": std_fx,
                "std_fy_px": std_fy,
                "std_cx_px": std_cx,
                "std_cy_px": std_cy,
                "std_distortion": std_dist,
            },
            "diagnostics": {"coverage": coverage,
                            "criteria": self._criteria_report(checks),
                            "per_view_rms_px": view_rms},
        }


# --------------------------------------------------------------------- consumer
def _validated_K(value: object) -> np.ndarray:
    try:
        k = np.asarray(value, dtype=float)
    except (TypeError, ValueError) as exc:
        raise ValueError("profile K must be a 3x3 matrix") from exc
    if k.shape != (3, 3) or not np.all(np.isfinite(k)):
        raise ValueError("profile K must be a finite 3x3 matrix")
    if (abs(k[0, 1]) > 1e-9 or abs(k[1, 0]) > 1e-9 or abs(k[2, 0]) > 1e-9
            or abs(k[2, 1]) > 1e-9 or abs(k[2, 2] - 1.0) > 1e-9):
        raise ValueError("profile K must be a zero-skew pinhole matrix [[fx,0,cx],[0,fy,cy],[0,0,1]]")
    if k[0, 0] <= 0.0 or k[1, 1] <= 0.0:
        raise ValueError("profile K focal lengths must be positive")
    return k


def _validated_distortion(value: object) -> np.ndarray:
    try:
        d = np.asarray(value, dtype=float).ravel()
    except (TypeError, ValueError) as exc:
        raise ValueError("profile distortion must be a numeric vector") from exc
    if d.size not in (4, 5, 8, 12, 14) or not np.all(np.isfinite(d)):
        raise ValueError("profile distortion must be a finite vector with 4, 5, 8, 12 or 14 coefficients")
    return d


def nominal_intrinsics(image_size: tuple[int, int], focal_ratio: float = 0.83) -> dict:
    """Explicitly NON-measured pinhole guess for an interim closed loop.

    The IMX219-class lens has roughly 0.83x-width focal length at full frame.
    Principal point is the image center and distortion is zero; the profile is
    labelled so callers cannot mistake it for a calibrated result.
    """
    w, h = _validated_size(image_size, "image_size")
    if not math.isfinite(focal_ratio) or not 0.5 <= focal_ratio <= 1.5:
        raise ValueError("focal_ratio must be finite and within 0.5..1.5")
    f = focal_ratio * max(w, h)
    return {
        "status": "ready",
        "schema": INTRINSICS_PROFILE_SCHEMA,
        "image_size": [w, h],
        "marker_sizes_m": {},
        "K": [[f, 0., w/2.], [0., f, h/2.], [0., 0., 1.]],
        "distortion": [0., 0., 0., 0., 0.],
        "measured": False,
        "source": "nominal_sensor_geometry_not_calibrated",
        "note": ("Interim intrinsics: focal ratio %.3f of the larger side, centered "
                 "principal point, zero distortion. Replace with a measured profile."
                 % focal_ratio),
    }


def apply_camera_intrinsics(manifest: dict, profile: dict,
                            image_size: tuple[int, int]) -> dict:
    """Validated deep copy of ``manifest`` carrying measured K/distortion.

    Rejects invalid or non-ready profiles and aspect-ratio-incompatible
    resolutions with ``ValueError`` (the input is never modified). Scaling to a
    different uniform resolution is permitted and recorded explicitly as
    ``camera["intrinsics_rescaled_from"]``. The evaluation-only simulated camera
    pose keys ``world_from_camera_cv`` and ``mujoco`` are removed from the copy:
    an online camera has no persisted extrinsics. Kinematics/CAD sections are
    untouched and no marker-mounting or IMU calibration is claimed here.
    """
    if not isinstance(manifest, dict):
        raise ValueError("manifest must be a dict")
    if not isinstance(manifest.get("camera"), dict):
        raise ValueError("manifest['camera'] must be a dict")
    if not isinstance(profile, dict):
        raise ValueError("profile must be a dict")
    if profile.get("schema") != INTRINSICS_PROFILE_SCHEMA:
        raise ValueError(f"profile schema must be {INTRINSICS_PROFILE_SCHEMA!r}, "
                         f"got {profile.get('schema')!r}")
    if profile.get("status") != "ready":
        raise ValueError(f"profile is not a ready calibration (status={profile.get('status')!r})")
    pw, ph = _validated_size(profile.get("image_size"), "profile image_size")
    k_mat = _validated_K(profile.get("K"))
    dist = _validated_distortion(profile.get("distortion"))
    w, h = _validated_size(image_size, "image_size")
    aspect_profile = pw / ph
    aspect_requested = w / h
    if abs(aspect_requested - aspect_profile) > _RESOLUTION_ASPECT_TOL * aspect_profile:
        raise ValueError(
            f"resolution aspect mismatch: profile {pw}x{ph} (aspect {aspect_profile:.4f}) "
            f"vs requested {w}x{h} (aspect {aspect_requested:.4f})")

    out = copy.deepcopy(manifest)
    camera = out["camera"]
    sx, sy = w / pw, h / ph
    scaled = k_mat.copy()
    scaled[0, 0] *= sx
    scaled[1, 1] *= sy
    scaled[0, 2] *= sx
    scaled[1, 2] *= sy
    camera["width"] = w
    camera["height"] = h
    camera["K"] = [[float(v) for v in row] for row in scaled]
    camera["distortion"] = [float(v) for v in dist]
    for pose_key in ("world_from_camera_cv", "mujoco"):
        camera.pop(pose_key, None)
    if sx != 1.0 or sy != 1.0:
        camera["intrinsics_rescaled_from"] = [pw, ph]
    return out
