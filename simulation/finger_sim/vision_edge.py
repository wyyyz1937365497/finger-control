"""CAD-edge visual tracking for the articulated finger rig (no ArUco).

Analysis-by-synthesis against a calibrated view: the supplied ``project``
callable renders the *fixed reference CAD* surface edge points at a candidate
``q``; this module aligns those projected points to **real image** Canny edges
through a distance transform, using scipy's bounded robust ``least_squares``.

Honesty contract
----------------
- Inputs are only ``image_bgr``, the supplied reference-CAD projector, the
  declared joint bounds and the previous accepted estimate. No ground-truth
  images, labels, pose, or current-frame masks are used anywhere.
- ``edge_cost_px`` is the *image* fit error only (bilinear-sampled distance-
  transform distances of projected CAD points). Any weak prior rows used for
  conditioning are excluded from it and from the rank check.
- ``rank`` comes exclusively from the image-residual Jacobian (robust-weighted,
  SVD), never from the regularizer.
- Occluded contours are handled by the robust loss (outlier points are
  downweighted, not clamped onto wrong edges); heavily occluded or degenerate
  frames are *rejected*: ``accepted=False``, ``q_rad`` is the prediction (last
  accepted estimate), and ``edge_cost_px`` reports what was actually measured
  (``None`` — JSON null — when no fit was possible, e.g. black frames; all
  computed costs are finite floats).
- The class owns the last *accepted* estimate; rejected frames never move it.
- Built for cluttered real backgrounds (photographic clutter, similar-gray
  distractors, partial occlusion, blackout). Rejection is preferred over a
  doubtful pose. A foreground-masked image (background zeroed) is processed
  identically: Canny thresholds come from active (nonzero) pixels only.

Bilinear sampling is implemented here in float coordinates (numpy), not with
``cv2.remap``: OpenCV's remap quantizes subpixel offsets, which flattens
finite-difference Jacobians. The sampler below is piecewise-bilinear and
continuous, so central-difference Jacobians w.r.t. ``q`` are meaningful.
"""

from __future__ import annotations

import time

import cv2
import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.optimize import least_squares

__all__ = ["CadEdgeTracker"]


class CadEdgeTracker:
    """Align projected reference-CAD surface edges to real Canny edges.

    Parameters
    ----------
    project:
        Callable ``project(q_rad) -> (N, 2) float`` returning the projected
        fixed reference-CAD surface edge points for the calibrated view, in
        ``(x, y)`` pixel coordinates (x = column, y = row). Must be identical
        for every frame: the CAD reference is fixed; only ``q`` varies.
    points_count:
        Expected ``N`` of points returned by ``project``.
    bounds:
        ``(4, 2)`` array of ``[q_min, q_max]`` in radians per joint.
    initial_q:
        Length-4 starting estimate in radians (clipped into ``bounds``).

    Keyword-only tuning parameters keep the default behavior conservative:
    a weak prior toward the prediction regularizes the bounded solve, but
    acceptance is decided purely by image residuals (cost, inlier fraction)
    and the image-Jacobian rank.

    Acceptance gates (defaults, all image-based; tune via attributes/kwargs):
    - ``accept_cost_px=2.0``: capped-RMS image edge distance must not exceed.
    - ``min_inlier_frac=0.65`` of CAD points within ``inlier_px=4.0`` px of
      an image edge.
    - ``min_rank=4``: full rank of the image-residual Jacobian (singular
      values above ``rank_rel_tol=0.01`` of s_max and
      ``rank_abs_tol_px_per_rad=0.5`` px/rad).
    - ``ambiguity_ratio=1.3``: if the prediction already sits in a high-cost
      region (> ``inlier_px``) and the solve barely improves it, the image is
      judged uninformative (flat/cluttered edge field) and the frame is
      rejected rather than accepted onto clutter.
    Gate values actually applied each frame are echoed in ``last_info``.
    """

    def __init__(
        self,
        project,
        points_count,
        bounds,
        initial_q,
        *,
        # robust solver
        f_scale_px: float = 2.0,
        coarse_f_scale_px: float = 6.0,
        max_nfev_coarse: int = 40,
        max_nfev_fine: int = 40,
        diff_step: float = 1e-2,
        min_step_rad: float = 2e-3,
        # weak prior (conditioning only; never used for cost/rank/acceptance)
        prior_weight_px: float = 0.75,
        prior_sigma_rad: float = 0.25,
        # acceptance gates (all image-based)
        accept_cost_px: float = 2.0,
        inlier_px: float = 4.0,
        min_inlier_frac: float = 0.65,
        min_rank: int = 4,
        rank_rel_tol: float = 0.01,
        rank_abs_tol_px_per_rad: float = 0.5,
        ambiguity_ratio: float = 1.3,
        # image preprocessing / sampling
        canny_sigma: float = 1.2,
        dt_pad_px: int = 24,
        max_residual_points: int = 1500,
        min_edge_pixels: int | None = None,
    ):
        if not callable(project):
            raise TypeError("project must be callable: project(q_rad) -> (N, 2)")
        bounds = np.asarray(bounds, dtype=np.float64)
        if bounds.shape != (4, 2) or not np.isfinite(bounds).all():
            raise ValueError("bounds must be a finite (4, 2) [q_min, q_max] array in radians")
        lo, hi = bounds[:, 0], bounds[:, 1]
        if np.any(hi <= lo):
            raise ValueError("bounds must satisfy q_min < q_max for every joint")

        q0 = np.asarray(initial_q, dtype=np.float64).reshape(-1)
        if q0.size != 4 or not np.isfinite(q0).all():
            raise ValueError("initial_q must be a finite length-4 radian vector")
        q0 = np.clip(q0, lo, hi)

        self._project_fn = project
        self._n_points = int(points_count)
        if self._n_points <= 0:
            raise ValueError("points_count must be positive")
        self._lo = lo
        self._hi = hi
        self._q_est = q0.copy()

        self.f_scale_px = float(f_scale_px)
        self.coarse_f_scale_px = float(coarse_f_scale_px)
        self.max_nfev_coarse = int(max_nfev_coarse)
        self.max_nfev_fine = int(max_nfev_fine)
        self.diff_step = float(diff_step)
        self.min_step_rad = float(min_step_rad)
        self.prior_weight_px = float(prior_weight_px)
        self.prior_sigma_rad = float(prior_sigma_rad)
        self.accept_cost_px = float(accept_cost_px)
        self.inlier_px = float(inlier_px)
        self.min_inlier_frac = float(min_inlier_frac)
        self.min_rank = int(min_rank)
        self.rank_rel_tol = float(rank_rel_tol)
        self.rank_abs_tol_px_per_rad = float(rank_abs_tol_px_per_rad)
        self.ambiguity_ratio = float(ambiguity_ratio)
        self.canny_sigma = float(canny_sigma)
        self.dt_pad_px = int(dt_pad_px)
        self.max_residual_points = int(max_residual_points)
        self._min_edge_pixels_hint = min_edge_pixels

        # Fail fast if the supplied projector does not honor the contract.
        pts = self._project(q0)
        if pts.shape != (self._n_points, 2):
            raise ValueError(
                f"project(q) returned shape {pts.shape}, expected ({self._n_points}, 2)"
            )
        # Solver residuals may use a uniform stride subset of the CAD points
        # when the set is very large; metrics/rank always use every point.
        if self._n_points > self.max_residual_points:
            self._res_idx = np.unique(
                np.linspace(0, self._n_points - 1, self.max_residual_points).astype(np.int64)
            )
        else:
            self._res_idx = None

        # Filled by update() for diagnostics (not part of the result contract).
        self.last_info: dict = {}

    # ------------------------------------------------------------------
    # projection / sampling primitives
    # ------------------------------------------------------------------

    def _project(self, q) -> np.ndarray:
        pts = np.asarray(self._project_fn(np.asarray(q, dtype=np.float64)), dtype=np.float64)
        if pts.shape != (self._n_points, 2) or not np.isfinite(pts).all():
            raise ValueError("project(q) returned a non-finite or wrongly shaped array")
        return pts

    @staticmethod
    def _bilinear_sample(grid: np.ndarray, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        """Float-coordinate bilinear sampling (no fixed-point quantization).

        Piecewise-bilinear and continuous, so finite-difference Jacobians of
        sampled values are meaningful.
        """
        h, w = grid.shape
        x = np.clip(np.asarray(x, dtype=np.float64), 0.0, w - 1.0 - 1e-9)
        y = np.clip(np.asarray(y, dtype=np.float64), 0.0, h - 1.0 - 1e-9)
        x0 = np.floor(x).astype(np.int64)
        y0 = np.floor(y).astype(np.int64)
        x1 = np.minimum(x0 + 1, w - 1)
        y1 = np.minimum(y0 + 1, h - 1)
        tx = x - x0
        ty = y - y0
        top = grid[y0, x0] * (1.0 - tx) + grid[y0, x1] * tx
        bottom = grid[y1, x0] * (1.0 - tx) + grid[y1, x1] * tx
        return top * (1.0 - ty) + bottom * ty

    def _sample_image_distances(self, dist: np.ndarray, q: np.ndarray) -> np.ndarray:
        """Distance-transform values at the projected CAD points."""
        pts = self._project(q)
        return self._bilinear_sample(
            dist, pts[:, 0] + self.dt_pad_px, pts[:, 1] + self.dt_pad_px
        )

    # ------------------------------------------------------------------
    # image preprocessing
    # ------------------------------------------------------------------

    def _prepare_frame(self, image_bgr):
        """Return ``(distance_transform, edge_pixel_count)`` or ``None``.

        Real Canny edges of the provided frame only; the distance transform is
        padded so points projecting slightly outside the image still get a
        meaningful, growing distance instead of a flat clamp.
        """
        arr = np.asarray(image_bgr)
        if arr.ndim == 2:
            gray = arr
        elif arr.ndim == 3 and arr.shape[2] >= 3:
            gray = arr[..., :3]
        else:
            return None
        if gray.dtype != np.uint8:
            g = gray.astype(np.float64)
            if g.size and float(g.max()) <= 1.5:
                g = g * 255.0
            gray = np.clip(np.rint(g), 0, 255).astype(np.uint8)
        if gray.ndim == 3:
            gray = cv2.cvtColor(gray, cv2.COLOR_BGR2GRAY)

        blurred = cv2.GaussianBlur(gray, (5, 5), self.canny_sigma)
        # Thresholds from active (nonzero) pixels so a foreground-masked
        # image (background zeroed) thresholds on the foreground, not on the
        # black background; a blacked-out frame has too few active pixels.
        active = blurred[blurred > 0]
        if active.size < 64:
            return None  # blackout / empty frame: no usable image evidence
        med = float(np.median(active))
        low = int(max(0.0, 0.66 * med))
        high = int(min(255.0, 1.33 * med))
        if high <= low:
            high = min(255, low + 1)
        edges = cv2.Canny(blurred, low, high)

        n_edges = int(cv2.countNonZero(edges))
        if self._min_edge_pixels_hint is not None:
            min_edges = int(self._min_edge_pixels_hint)
        else:
            min_edges = max(150, int(round(3e-4 * gray.shape[0] * gray.shape[1])))
        if n_edges < min_edges:
            return None

        pad = self.dt_pad_px
        padded = np.pad(edges, pad, mode="constant")
        dist = distance_transform_edt(padded == 0)
        return dist, n_edges

    # ------------------------------------------------------------------
    # robust bounded fit
    # ------------------------------------------------------------------

    def _residuals(self, dist: np.ndarray, q_prior: np.ndarray, q: np.ndarray) -> np.ndarray:
        d = self._sample_image_distances(dist, q)
        if self._res_idx is not None:
            d = d[self._res_idx]
        prior_rows = (self.prior_weight_px / self.prior_sigma_rad) * (q - q_prior)
        return np.concatenate([d, prior_rows])

    def _fit(self, dist: np.ndarray, q_start: np.ndarray) -> np.ndarray:
        """Two-stage coarse-to-fine bounded robust solve; returns a proposal."""
        q_prior = self._q_est.copy()  # prior center is the frame prediction
        solver_kw = dict(
            bounds=(self._lo, self._hi),
            method="trf",
            loss="soft_l1",
            x_scale="jac",
            diff_step=self.diff_step,
        )
        q = np.clip(np.asarray(q_start, dtype=np.float64), self._lo, self._hi)
        try:
            coarse = least_squares(
                lambda qq: self._residuals(dist, q_prior, qq),
                q,
                f_scale=self.coarse_f_scale_px,
                max_nfev=self.max_nfev_coarse,
                **solver_kw,
            )
            q = np.clip(np.asarray(coarse.x, dtype=np.float64), self._lo, self._hi)
        except Exception:
            pass  # keep prediction proposal; acceptance gates decide below
        try:
            fine = least_squares(
                lambda qq: self._residuals(dist, q_prior, qq),
                q,
                f_scale=self.f_scale_px,
                max_nfev=self.max_nfev_fine,
                **solver_kw,
            )
            q = np.clip(np.asarray(fine.x, dtype=np.float64), self._lo, self._hi)
        except Exception:
            pass
        return q

    # ------------------------------------------------------------------
    # image-only metrics and observability
    # ------------------------------------------------------------------

    def _image_metrics(self, dist: np.ndarray, q: np.ndarray):
        """Robust image fit error (px) and inlier fraction at ``q``."""
        d = self._sample_image_distances(dist, q)
        if not np.isfinite(d).all():
            raise ValueError("non-finite image distances")
        cap = 3.0 * self.f_scale_px
        cost = float(np.sqrt(np.mean(np.minimum(d, cap) ** 2)))
        inlier_frac = float(np.mean(d <= self.inlier_px))
        return cost, inlier_frac, d

    def _image_jacobian_rank(self, dist: np.ndarray, q: np.ndarray, base_d: np.ndarray) -> int:
        """Conservative observability rank from the IMAGE residual Jacobian.

        Central differences of the bilinear-sampled distance transform at the
        projected CAD points, robust-weighted exactly like the solver's image
        rows (soft-L1 at ``f_scale_px``). Prior rows are excluded. A singular
        value counts toward the rank only if it exceeds both a relative floor
        and an absolute floor in px/rad, so barely-moving joints do not fake
        observability.
        """
        n = q.size
        jac = np.empty((base_d.size, n), dtype=np.float64)
        for j in range(n):
            h = max(self.diff_step * abs(float(q[j])), self.min_step_rad)
            q_plus = q.copy()
            q_minus = q.copy()
            q_plus[j] += h
            q_minus[j] -= h
            try:
                d_plus = self._sample_image_distances(dist, q_plus)
                d_minus = self._sample_image_distances(dist, q_minus)
                if not (np.isfinite(d_plus).all() and np.isfinite(d_minus).all()):
                    raise ValueError("non-finite perturbed distances")
                jac[:, j] = (d_plus - d_minus) / (2.0 * h)
            except Exception:
                # One-sided fallback (e.g. step left the projector's domain).
                try:
                    d_plus = self._sample_image_distances(dist, q_plus)
                    if not np.isfinite(d_plus).all():
                        raise ValueError
                    jac[:, j] = (d_plus - base_d) / h
                except Exception:
                    try:
                        d_minus = self._sample_image_distances(dist, q_minus)
                        if not np.isfinite(d_minus).all():
                            raise ValueError
                        jac[:, j] = (base_d - d_minus) / h
                    except Exception:
                        return 0  # conservative: unmeasurable direction
        f = max(self.f_scale_px, 1e-9)
        weights = 1.0 / np.sqrt(1.0 + (base_d / f) ** 2)
        sv = np.linalg.svd(weights[:, None] * jac, compute_uv=False)
        if sv.size == 0 or not np.isfinite(sv).all() or sv[0] <= 0.0:
            return 0
        tol = max(self.rank_rel_tol * float(sv[0]), self.rank_abs_tol_px_per_rad)
        return int(np.count_nonzero(sv > tol))

    # ------------------------------------------------------------------
    # public API
    # ------------------------------------------------------------------

    def update(self, image_bgr) -> dict:
        """Fit the CAD edges to one frame; never raises on bad frames."""
        t0 = time.perf_counter()
        q_pred = self._q_est.copy()

        def rejected(cost, rank: int) -> dict:
            # cost is a finite float when measured, or None when no fit was
            # possible (JSON null; the parent serializer forbids NaN).
            return {
                "q_rad": [float(v) for v in q_pred],
                "accepted": False,
                "edge_cost_px": None if cost is None else float(cost),
                "elapsed_ms": (time.perf_counter() - t0) * 1000.0,
                "rank": int(rank),
            }

        prepared = self._prepare_frame(image_bgr)
        if prepared is None:
            self.last_info = {"reason": "degenerate_frame"}
            return rejected(None, 0)
        dist, n_edges = prepared

        try:
            q_prop = self._fit(dist, q_pred)
            cost, inlier_frac, base_d = self._image_metrics(dist, q_prop)
            rank = self._image_jacobian_rank(dist, q_prop, base_d)
            try:
                cost_pred = self._image_metrics(dist, q_pred)[0]
            except Exception:
                cost_pred = None
        except Exception:
            self.last_info = {"reason": "fit_failed", "edge_pixels": n_edges}
            return rejected(None, 0)

        # Uninformative-image guard: if the prediction sits in a high-cost
        # region and the solve barely improves on it, the edge field carries
        # no usable evidence (flat/cluttered) — reject instead of snapping
        # onto clutter. Image-only, cheap (one extra distance sampling).
        no_evidence = (
            cost_pred is not None
            and cost_pred > self.inlier_px
            and cost_pred < self.ambiguity_ratio * cost
        )
        accepted = bool(
            np.isfinite(cost)
            and rank >= self.min_rank
            and cost <= self.accept_cost_px
            and inlier_frac >= self.min_inlier_frac
            and not no_evidence
        )
        if accepted:
            self._q_est = np.clip(q_prop, self._lo, self._hi).copy()

        q_out = q_prop if accepted else q_pred
        self.last_info = {
            "reason": (
                "accepted"
                if accepted
                else "rejected_no_evidence"
                if no_evidence
                else "rejected_by_gates"
            ),
            "edge_pixels": n_edges,
            "inlier_frac": inlier_frac,
            "cost_px": cost,
            "cost_pred_px": cost_pred,
            "rank": rank,
            "gates": {
                "accept_cost_px": self.accept_cost_px,
                "inlier_px": self.inlier_px,
                "min_inlier_frac": self.min_inlier_frac,
                "min_rank": self.min_rank,
                "rank_rel_tol": self.rank_rel_tol,
                "rank_abs_tol_px_per_rad": self.rank_abs_tol_px_per_rad,
                "ambiguity_ratio": self.ambiguity_ratio,
                "f_scale_px": self.f_scale_px,
            },
        }
        return {
            "q_rad": [float(v) for v in q_out],
            "accepted": bool(accepted),
            "edge_cost_px": float(cost),
            "elapsed_ms": (time.perf_counter() - t0) * 1000.0,
            "rank": int(rank),
        }
