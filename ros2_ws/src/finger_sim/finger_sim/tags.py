"""Render one AprilTag 36h11 marker into a frame at a projected quad.

The emulator needs the same black-and-white pattern a printed tag would have,
so apriltag_ros sees exactly the geometry it sees on the bench. The tag is
warped as a complete board (pattern plus white quiet zone) through the tag's
planar homography, which keeps the quiet zone perspective-correct and the
black-pattern corners on the projected pixels.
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

_cache: dict[tuple[int, int], np.ndarray] = {}


def _round_cells(size_px: int, cells: int) -> int:
    """Use an integer number of pixels per cell so tag edges stay uniform."""
    cells = max(1, int(cells))
    return max(cells, int(round(float(size_px) / cells)) * cells)


def _asset_bitmap(marker_id: int, size_px: int):
    for base in _ASSET_DIRS:
        path = base / "tag36h11" / f"tag36h11_{marker_id}.png"
        if not path.is_file():
            continue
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


def marker_bitmap(marker_id: int, size_px: int = 300) -> np.ndarray:
    """Return the 36h11 black pattern for ``marker_id`` at ``size_px``."""
    key = (marker_id, size_px)
    if key not in _cache:
        bitmap = _asset_bitmap(marker_id, _round_cells(size_px, 8))
        if bitmap is None:
            raise FileNotFoundError(f"no asset for tag36h11 id {marker_id}")
        _cache[key] = bitmap
    return _cache[key]


def draw_quad(frame: np.ndarray, bitmap: np.ndarray, corners_px: np.ndarray,
              shadow: bool = False, quiet_ratio: float = 0.25) -> None:
    """Warp ``bitmap`` (TL,TR,BR,BL) onto ``corners_px`` and blend it in.

    A printed tag carries a white quiet zone; the board is extended around the
    tag in the marker plane and transformed through the same homography, so
    the quiet zone is correct under perspective.  The blend is anti-aliased
    and limited to the projected bounding box.
    """
    if not np.all(np.isfinite(corners_px)):
        return
    dst = np.asarray(corners_px, dtype=np.float32)
    if cv2.contourArea(dst) < 30.0:
        return
    n = bitmap.shape[0]
    # Pixel centers are integers; the black square starts half a pixel out.
    src = np.array([[-.5, -.5], [n - .5, -.5], [n - .5, n - .5], [-.5, n - .5]],
                   dtype=np.float32)
    homography = cv2.getPerspectiveTransform(src, dst)
    if quiet_ratio > 0.0:
        pad = int(round(quiet_ratio * n))
        texture = np.full((n + 2 * pad, n + 2 * pad), 255, np.uint8)
        texture[pad:pad + n, pad:pad + n] = bitmap
        m = texture.shape[0]
        source = np.array([[-.5, -.5], [m - .5, -.5], [m - .5, m - .5], [-.5, m - .5]],
                          dtype=np.float32)
        # H maps the *black pattern* coordinates, not the padded board.
        board_dst = cv2.perspectiveTransform(
            (source - pad).reshape(1, -1, 2), homography).reshape(-1, 2)
    else:
        texture = bitmap
        source = src
        board_dst = dst
    h, w = frame.shape[:2]
    x0 = max(0, int(np.floor(board_dst[:, 0].min())) - 1)
    y0 = max(0, int(np.floor(board_dst[:, 1].min())) - 1)
    x1 = min(w, int(np.ceil(board_dst[:, 0].max())) + 2)
    y1 = min(h, int(np.ceil(board_dst[:, 1].max())) + 2)
    if x1 <= x0 or y1 <= y0:
        return
    roi_dst = board_dst - np.array([x0, y0], dtype=np.float32)
    warp = cv2.getPerspectiveTransform(source, roi_dst)
    size = (x1 - x0, y1 - y0)
    warped = cv2.warpPerspective(texture, warp, size, flags=cv2.INTER_LINEAR)
    mask = cv2.warpPerspective(np.full_like(texture, 255), warp, size,
                               flags=cv2.INTER_LINEAR)
    roi = frame[y0:y1, x0:x1]
    if roi.ndim == 3 and warped.ndim == 2:
        warped = cv2.cvtColor(warped, cv2.COLOR_GRAY2BGR)
    alpha = mask.astype(np.float32) / 255.0
    if roi.ndim == 3:
        alpha = alpha[..., None]
    blended = roi.astype(np.float32) * (1.0 - alpha) + warped.astype(np.float32) * alpha
    roi[:] = np.clip(blended, 0.0, 255.0).astype(np.uint8)
    if shadow:
        cv2.polylines(frame, [dst.astype(np.int32)], True, (0, 0, 0), 1, cv2.LINE_AA)
