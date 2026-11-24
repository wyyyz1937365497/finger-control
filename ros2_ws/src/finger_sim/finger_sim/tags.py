"""Render one ArUco marker into a frame at a projected quad.

The emulator needs the same black-and-white pattern a printed tag would have,
so apriltag/aruco detection sees exactly the geometry it sees on the bench.
"""
from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np

_ASSET_DIRS = [Path(__file__).resolve().parents[1] / "assets"]
try:  # installed share directory
    from ament_index_python.packages import get_package_share_directory
    _ASSET_DIRS.insert(0, Path(get_package_share_directory("finger_sim")) / "assets")
except Exception:  # noqa: BLE001 - plain python use outside ROS
    pass

_DICTIONARIES = {
    "DICT_4X4_50": cv2.aruco.DICT_4X4_50,
    "DICT_5X5_50": cv2.aruco.DICT_5X5_50,
    "DICT_6X6_50": cv2.aruco.DICT_6X6_50,
}

_cache: dict[tuple[str, int, int], np.ndarray] = {}


def _asset_bitmap(family: str, marker_id: int, size_px: int):
    for base in _ASSET_DIRS:
        path = base / family / f"tag36h11_{marker_id}.png"
        if path.is_file():
            image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
            if image is None:
                continue
            # The shipped PNGs include a white quiet-zone cell; the physical
            # marker size the manifest records is the black square only.
            dark = image < 128
            rows = np.flatnonzero(dark.any(axis=1))
            cols = np.flatnonzero(dark.any(axis=0))
            if len(rows) == 0 or len(cols) == 0:
                continue
            image = image[rows[0]:rows[-1] + 1, cols[0]:cols[-1] + 1]
            return cv2.resize(image, (size_px, size_px), interpolation=cv2.INTER_NEAREST)
    return None


def marker_bitmap(dictionary: str, marker_id: int, size_px: int = 300) -> np.ndarray:
    """Render tag pattern. ``dictionary`` accepts AprilTag families and ArUco names."""
    key = (dictionary, marker_id, size_px)
    if key not in _cache:
        if dictionary.startswith("36h11") or dictionary.startswith("tag36h11"):
            bitmap = _asset_bitmap("tag36h11", marker_id, size_px)
            if bitmap is None:
                raise FileNotFoundError(f"no asset for tag36h11 id {marker_id}")
            _cache[key] = bitmap
            return bitmap
        aruco = getattr(cv2, "aruco", None)
        if aruco is None:
            raise RuntimeError("OpenCV was built without aruco; cannot render tags")
        dict_ = aruco.getPredefinedDictionary(_DICTIONARIES.get(dictionary, aruco.DICT_4X4_50))
        if hasattr(aruco, "generateImageMarker"):
            bitmap = aruco.generateImageMarker(dict_, marker_id, size_px)
        else:  # OpenCV < 4.7, e.g. Ubuntu 24.04's 4.6
            bitmap = aruco.drawMarker(dict_, marker_id, size_px)
        _cache[key] = bitmap
    return _cache[key]


def draw_quad(frame: np.ndarray, bitmap: np.ndarray, corners_px: np.ndarray,
              shadow: bool = True, quiet_ratio: float = 0.25) -> None:
    """Warp ``bitmap`` (TL,TR,BR,BL) onto ``corners_px`` and blend it in.

    A printed tag carries a white quiet zone; without it the detector sees a
    black blob on whatever the background happens to be. ``quiet_ratio`` is
    the quiet-zone width as a fraction of the tag side.
    """
    if not np.all(np.isfinite(corners_px)):
        return
    n = bitmap.shape[0]
    src = np.array([[0, 0], [n - 1, 0], [n - 1, n - 1], [0, n - 1]], dtype=np.float32)
    dst = corners_px.astype(np.float32)
    if cv2.contourArea(dst) < 30.:
        return
    if quiet_ratio > 0.:
        centre = dst.mean(axis=0)
        outer = (centre + (dst - centre) * (1. + 2. * quiet_ratio)).astype(np.int32)
        cv2.fillConvexPoly(frame, outer, (255, 255, 255))
    homography = cv2.getPerspectiveTransform(src, dst)
    h, w = frame.shape[:2]
    warped = cv2.warpPerspective(bitmap, homography, (w, h), flags=cv2.INTER_LINEAR)
    if frame.ndim == 3 and warped.ndim == 2:
        warped = cv2.cvtColor(warped, cv2.COLOR_GRAY2BGR)
    mask = cv2.warpPerspective(np.full_like(bitmap, 255), homography, (w, h),
                               flags=cv2.INTER_NEAREST)
    visible = mask > 0
    frame[visible] = warped[visible]
    if shadow:
        cv2.polylines(frame, [dst.astype(np.int32)], True, (0, 0, 0), 1, cv2.LINE_AA)
