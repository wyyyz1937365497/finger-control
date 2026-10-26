"""Vision (+ optional IMU) pose estimation for the CAD single-finger rig.

Shared-contract API (runner-facing):
  * ``PoseEstimator(manifest, use_imu=True, calibration=None).update(...)``:
    an optional fitted calibration profile (schema ``finger-calibration-1``)
    applies the calibrated marker1..4 mount transforms to the estimator's
    PRIVATE manifest copy; the camera stays nominal and is relocalized from
    fresh ID0 pixels (a persisted profile never seeds the camera).
    ``set_camera_calibration(camera_from_world, source='micro_calibration')``
    installs a CURRENT-SESSION pixel-derived extrinsic solution explicitly
    (never manifest ground truth); once a valid fixed-camera solution exists
    it stays cached, and the setter is the relocalization path.
  * ``PoseEstimator.detect_markers(image_bgr)`` and module-level
    ``detect_markers(image_bgr, dictionary_name)``: real cv2.aruco detection
    from rendered pixels; never forwards simulated projections.
  * All forward kinematics / Jacobians come from the shared Pinocchio module
    ``finger_sim.kinematics.Kinematics`` (URDF-loaded).  No hand-written POE /
    DH FK path exists in this file; ``PoseEstimator.body_pose`` and
    ``PoseEstimator.marker_corners_world`` are thin forwarders to the shared
    ``Kinematics`` instance owned by each estimator.

Honesty rules implemented here:
  * Camera extrinsics come from PnP on the fixed ID0 board using rendered
    pixels only (cv2 4.14 ``solvePnPGeneric`` + ``SOLVEPNP_IPPE_SQUARE``,
    positive-depth branch filter, reprojection threshold, temporal
    tie-break); extrinsics are cached while the camera stays fixed.
    ``manifest["camera"]["world_from_camera_cv"]`` is NEVER used in the
    estimation path; ``truth_world_from_camera`` exists for evaluation only.
  * Active-marker corners are predicted from Pinocchio FK for candidate ``q``
    and matched to detected pixels inside a bounded least-squares problem over
    ``q1..q4`` (bounded by the manifest exploration ranges).
  * ``"tracked"`` is declared only when the converged problem's Jacobian has
    full numerical rank over all 4 joints (observable DOF), NOT by marker
    count.  Rank-deficient observations yield ``"predicted"`` with a
    ``partial_observable:rank=k/4`` note; insufficient observations give
    ``"predicted"`` / ``"uninitialized"`` with visible-id counts.  PnP or
    least-squares failure never yields a fake ``"tracked"`` and there is no
    ground-truth fallback.
  * ``use_imu=True`` consumes only runner-supplied sensor packets (noise is
    added by the runner).  Gyro is mapped through the known sensor mounting
    rotation and the shared angular Jacobian ``J_omega(q)``; it is never
    hard-coded to a single joint axis.  Accelerometer gravity direction is
    used only through a quasi-static gate, so large dynamic linear
    acceleration is not mistaken for gravity.  No magnetometer.
"""

from __future__ import annotations

from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

try:
    import cv2
except ImportError as _exc:  # pragma: no cover
    raise ImportError(
        "finger_sim.estimation requires opencv-contrib-python-headless (cv2.aruco)"
    ) from _exc

try:
    from scipy.optimize import least_squares
except ImportError as _exc:  # pragma: no cover
    raise ImportError("finger_sim.estimation requires scipy") from _exc

from .kinematics import Kinematics

__all__ = ["PoseEstimator", "detect_markers", "truth_world_from_camera"]

DEFAULT_DICTIONARY = "DICT_4X4_50"


# ---------------------------------------------------------------------------
# small helpers
# ---------------------------------------------------------------------------
def _invert(T: np.ndarray) -> np.ndarray:
    R = T[:3, :3]
    out = np.eye(4)
    out[:3, :3] = R.T
    out[:3, 3] = -R.T @ T[:3, 3]
    return out


def _vec3(value: Any, name: str) -> np.ndarray:
    a = np.asarray(value, dtype=float).reshape(-1)
    if a.size != 3 or not np.all(np.isfinite(a)):
        raise ValueError(f"{name} must be a finite length-3 vector, got {value!r}")
    return a


# ---------------------------------------------------------------------------
# aruco detection (OpenCV >= 4.7 / locked 4.14 API)
# ---------------------------------------------------------------------------
class _Aruco:
    def __init__(self, dictionary_name: str):
        dictionary = getattr(cv2.aruco, dictionary_name)
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self._detector = cv2.aruco.ArucoDetector(
            cv2.aruco.getPredefinedDictionary(dictionary), params
        )

    def detect(self, image_bgr: np.ndarray) -> Dict[int, np.ndarray]:
        corners, ids, _ = self._detector.detectMarkers(image_bgr)
        out: Dict[int, np.ndarray] = {}
        if ids is None:
            return out
        for c, i in zip(corners, np.asarray(ids).reshape(-1)):
            out[int(i)] = np.asarray(c, dtype=np.float64).reshape(4, 2)
        return out


def detect_markers(
    image_bgr: np.ndarray, dictionary_name: str = DEFAULT_DICTIONARY
) -> Dict[int, np.ndarray]:
    """Module-level ArUco detection: id -> (4,2) pixel corners (ArUco order).

    Prefer ``PoseEstimator.detect_markers`` in loops so the detector is reused.
    """
    if image_bgr is None:
        return {}
    return _Aruco(dictionary_name).detect(image_bgr)


def truth_world_from_camera(manifest: Dict[str, Any]) -> np.ndarray:
    """Manifest camera pose, for EVALUATION ONLY (never used by the estimator)."""
    return np.asarray(manifest["camera"]["world_from_camera_cv"], dtype=float).reshape(4, 4)


# ---------------------------------------------------------------------------
# estimator
# ---------------------------------------------------------------------------
class PoseEstimator:
    """Marker-based 4-DOF finger pose estimator with optional IMU fusion.

    Statuses: ``"tracked"`` (vision update accepted AND the converged
    Jacobian has full rank over all 4 joints), ``"predicted"`` (propagated /
    weakly / partially observed state; drift is expected and reported),
    ``"uninitialized"`` (no camera calibration or no lock yet; output stays
    at the rest configuration).
    """

    def __init__(self, manifest: Dict[str, Any], use_imu: bool = True,
                 calibration: Optional[Dict[str, Any]] = None, **cfg: Any):
        if calibration is not None:
            # validated deep copy with fitted marker1..4 mounts (REPLACE
            # semantics, idempotent); pass the NOMINAL manifest here --
            # pre-applying apply_marker_calibration is redundant.  The camera
            # stays nominal and MUST be relocalized from fresh pixels (the
            # profile's session_camera_from_world is intentionally ignored)
            from .calibration import calibrated_manifest
            manifest = calibrated_manifest(manifest, calibration)
        self.manifest = manifest

        # Shared Pinocchio kinematics (URDF-loaded), one instance per estimator.
        self.kin = Kinematics(manifest)

        # --- camera intrinsics: calibrated input, trusted as given -------
        cam = manifest["camera"]
        self._K = np.asarray(cam["K"], dtype=float).reshape(3, 3)
        self._dist = np.asarray(cam.get("distortion", np.zeros(5)), dtype=float).reshape(-1)

        # --- markers (manifest is authoritative; no shape guessing) ------
        self._markers = list(manifest["markers"])
        self._marker_by_id = {int(m["id"]): m for m in self._markers}

        # --- joints / exploration bounds ---------------------------------
        self._joints = list(manifest["joints"])
        self._n = len(self._joints)
        rng = np.array(
            [np.asarray(j["range_rad"], dtype=float).reshape(-1)[:2] for j in self._joints]
        )
        self._q_lo = rng[:, 0]
        self._q_hi = rng[:, 1]

        # --- IMU mounting (packets themselves come from the runner) ------
        imu = manifest["imu"]
        T_ls = np.asarray(imu["T_link4_sensor"], dtype=float).reshape(4, 4)
        self._R_ls = T_ls[:3, :3]
        self._imu_body = str(imu["body"])
        self.use_imu = bool(use_imu)
        self._g = np.asarray(
            manifest["reference_dynamics"]["gravity_m_s2"], dtype=float
        ).reshape(3)

        # --- fixed ID0 board geometry (q-independent) --------------------
        m0 = self._marker_by_id[0]
        T_w_m0 = self.kin.body_pose(np.zeros(self._n), str(m0["body"])) @ np.asarray(
            m0["T_body_marker"], dtype=float
        ).reshape(4, 4)
        self._T_m0_w = _invert(T_w_m0)  # marker0-frame <- world
        self._obj0 = np.asarray(m0["corners_marker_m"], dtype=float).reshape(4, 1, 3)

        # --- aruco ---------------------------------------------------------
        self._aruco = _Aruco(str(manifest["marker_dictionary"]))

        # --- state ---------------------------------------------------------
        self._q = np.zeros(self._n)
        self._qdot = np.zeros(self._n)
        self._t_prev: Optional[float] = None
        self._ever_tracked = False
        self._rvec: Optional[np.ndarray] = None  # world -> camera (from pixels)
        self._tvec: Optional[np.ndarray] = None
        self._extr_source: Optional[str] = None
        self._pnp_rmse: Optional[float] = None

        # --- tunables --------------------------------------------------------
        self.pixel_sigma = float(cfg.get("pixel_sigma", 1.0))
        self.accel_dir_sigma = float(cfg.get("accel_dir_sigma", 0.03))
        self.gyro_gate_rad_s = float(cfg.get("gyro_gate_rad_s", 0.35))
        self.accel_gate_frac = float(cfg.get("accel_gate_frac", 0.12))
        self.pnp_rmse_thresh_px = float(cfg.get("pnp_rmse_thresh_px", 2.0))
        self.pnp_ambiguity_tol_px = float(cfg.get("pnp_ambiguity_tol_px", 0.75))
        self.max_pixel_rmse_px = float(cfg.get("max_pixel_rmse_px", 10.0))
        self.max_nfev = int(cfg.get("max_nfev", 80))
        # singular-value floor (px per rad, residuals are scaled by pixel_sigma)
        self.obs_sv_min_px_per_rad = float(cfg.get("obs_sv_min_px_per_rad", 1.0))
        self.qdot_ridge_tracked = float(cfg.get("qdot_ridge_tracked", 1.0))
        self.qdot_ridge_predicted = float(cfg.get("qdot_ridge_predicted", 6.0))
        self.qdot_limit_rad_s = float(cfg.get("qdot_limit_rad_s", 8.0))
        self.qdot_lowpass_alpha = float(cfg.get("qdot_lowpass_alpha", 0.5))
        self.cache_extrinsics = bool(cfg.get("cache_extrinsics", True))

    # ------------------------------------------------------------------ #
    # kinematics forwarders (shared Pinocchio instance; no local FK)
    # ------------------------------------------------------------------ #
    def set_camera_calibration(
        self, camera_from_world: Sequence[float], source: str = "micro_calibration"
    ) -> None:
        """Install pixel-derived world->camera extrinsics explicitly.

        ``camera_from_world`` is a 4x4 pose (e.g. a calibration session's
        fitted ``session_camera_from_world``) -- NEVER the manifest ground
        truth.  The solution is kept cached like a PnP result; a later call
        re-localizes.  A persisted profile loaded WITHOUT this setter simply
        obtains a fresh ID0 PnP from the first pixels.
        """
        T = np.asarray(camera_from_world, dtype=float).reshape(4, 4)
        if not np.all(np.isfinite(T)):
            raise ValueError("camera_from_world must be a finite 4x4 matrix")
        if np.linalg.norm(T[:3, :3].T @ T[:3, :3] - np.eye(3)) > 1e-6:
            raise ValueError("camera_from_world rotation is not orthonormal")
        rvec, _ = cv2.Rodrigues(T[:3, :3])
        self._rvec = rvec.reshape(3)
        self._tvec = T[:3, 3].copy()
        self._extr_source = str(source)
        self._pnp_rmse = None

    def body_pose(self, q_rad: Sequence[float], body: str) -> np.ndarray:
        """World-from-body 4x4 via the shared ``Kinematics`` (Pinocchio URDF)."""
        return self.kin.body_pose(q_rad, body)

    def marker_corners_world(
        self, q_rad: Sequence[float], marker: Any
    ) -> np.ndarray:
        """4x3 world coordinates of a marker's corners (ArUco order) at ``q_rad``.

        ``marker`` may be the manifest marker dict or a marker id.
        """
        if isinstance(marker, (int, np.integer)):
            marker = self._marker_by_id[int(marker)]
        T_wb = self.kin.body_pose(q_rad, str(marker["body"]))
        T_wm = T_wb @ np.asarray(marker["T_body_marker"], dtype=float).reshape(4, 4)
        pts = np.asarray(marker["corners_marker_m"], dtype=float).reshape(4, 3)
        return (T_wm[:3, :3] @ pts.T + T_wm[:3, 3:4]).T

    # ------------------------------------------------------------------ #
    # detection
    # ------------------------------------------------------------------ #
    def detect_markers(self, image_bgr: np.ndarray) -> Dict[int, np.ndarray]:
        """Real ArUco detection on rendered pixels: id -> (4,2) corners."""
        if image_bgr is None:
            return {}
        return self._aruco.detect(image_bgr)

    # ------------------------------------------------------------------ #
    # per-frame update
    # ------------------------------------------------------------------ #
    def update(
        self,
        image_bgr: Optional[np.ndarray],
        gyro_sensor_rad_s: Optional[Sequence[float]] = None,
        accel_sensor_m_s2: Optional[Sequence[float]] = None,
        timestamp_s: Optional[float] = None,
    ) -> Dict[str, Any]:
        """One estimator step.  Returns q/qdot/status + observation quality.

        ``gyro_sensor_rad_s`` / ``accel_sensor_m_s2`` are raw sensor-frame
        packets (runner adds noise).  Ground-truth simulator state is never
        consumed.
        """
        notes: List[str] = []
        vis = self.detect_markers(image_bgr) if image_bgr is not None else {}
        known_vis = sorted(i for i in vis if i in self._marker_by_id)
        gyro = _vec3(gyro_sensor_rad_s, "gyro_sensor_rad_s") if self.use_imu else None
        accel = _vec3(accel_sensor_m_s2, "accel_sensor_m_s2") if self.use_imu else None
        dt = self._step_dt(timestamp_s, notes)
        q_prev = self._q.copy()
        if self._ever_tracked:
            self._propagate(dt, gyro, notes)

        calibrated = self._ensure_extrinsic(vis, notes)
        active = [(self._marker_by_id[i], vis[i]) for i in known_vis if i != 0]
        gate_hat = self._gravity_gate(accel, gyro)

        if not calibrated:
            if self._ever_tracked:
                status = "predicted"
                notes.append("extrinsic_lost")
            else:
                self._q[:] = 0.0
                self._qdot[:] = 0.0
                status = "uninitialized"
            return self._pack(status, known_vis, None, notes, 0, dt, gate_hat, None, None)

        obs_rank: Optional[int] = None
        obs_sv_min: Optional[float] = None

        if active:
            x0 = np.clip(self._q, self._q_lo, self._q_hi)
            sol = least_squares(
                self._residual,
                x0,
                args=(active, gate_hat),
                bounds=(self._q_lo, self._q_hi),
                method="trf",
                x_scale="jac",
                max_nfev=self.max_nfev,
            )
            rmse = float(self._pixel_rmse_px(sol.x, active))
            if sol.success and np.isfinite(rmse) and rmse <= self.max_pixel_rmse_px:
                # Observability of all 4 DOF from the converged Jacobian
                # (rows: pixel residuals px/sigma + gated accel direction).
                sv = np.linalg.svd(np.asarray(sol.jac, dtype=float), compute_uv=False)
                if sv.size:
                    sv_min = float(sv[-1])
                    sv_floor = max(float(sv[0]) * 1e-6, self.obs_sv_min_px_per_rad)
                    obs_rank = int(np.sum(sv > sv_floor))
                    obs_sv_min = sv_min
                else:  # pragma: no cover - jac always has 4 columns here
                    obs_rank = 0
                    obs_sv_min = 0.0

                self._q = np.clip(sol.x, self._q_lo, self._q_hi)
                fd = (self._q - q_prev) / dt if (dt is not None and self._ever_tracked) else None
                first_lock = not self._ever_tracked
                self._ever_tracked = True
                self._update_qdot(self._q, fd, gyro, tracking=obs_rank == self._n)
                if obs_rank == self._n:
                    status = "tracked"
                else:
                    status = "predicted"
                    notes.append(f"partial_observable:rank={obs_rank}/{self._n}")
                    if first_lock:
                        notes.append("initial_lock_from_partial_observation")
                return self._pack(
                    status, known_vis, rmse, notes, len(active), dt, gate_hat,
                    obs_rank, obs_sv_min,
                )
            if not sol.success:
                notes.append("lsq_not_converged")
            if not np.isfinite(rmse):
                notes.append("lsq_invalid_residual")
            else:
                notes.append(f"vision_rejected:pixel_rmse={rmse:.2f}px")

        if self._ever_tracked:
            status = "predicted"
            if active:
                notes.append("degenerate_observation")
        else:
            status = "uninitialized"
        return self._pack(status, known_vis, None, notes, 0, dt, gate_hat, obs_rank, obs_sv_min)

    # ------------------------------------------------------------------ #
    # camera extrinsics from pixels only (PnP on fixed ID0 board)
    # ------------------------------------------------------------------ #
    def _ensure_extrinsic(self, vis: Dict[int, np.ndarray], notes: List[str]) -> bool:
        # fixed camera: once a valid pixel-derived solution exists (PnP or an
        # explicit ``set_camera_calibration``), keep it cached; the explicit
        # setter is the re-localization path
        if self._rvec is not None and self.cache_extrinsics:
            if self._extr_source == "pnp":
                self._extr_source = "cache"
            return True
        if 0 in vis:
            sol = self._solve_board_pnp(vis[0])
            if sol is not None:
                self._rvec, self._tvec = sol
                self._extr_source = "pnp"
                return True
            notes.append(f"pnp_rejected:rmse={self._pnp_rmse}")
        if self._rvec is not None and self.cache_extrinsics:
            self._extr_source = "cache"
            return True
        self._rvec = None
        self._extr_source = None
        return False

    def _solve_board_pnp(
        self, corners_img: np.ndarray
    ) -> Optional[Tuple[np.ndarray, np.ndarray]]:
        """PnP on the planar ID0 square; returns world->camera (rvec, tvec)."""
        img = np.asarray(corners_img, dtype=np.float64).reshape(4, 1, 2)
        ok, rvecs, tvecs, errs = cv2.solvePnPGeneric(
            self._obj0, img, self._K, self._dist, flags=cv2.SOLVEPNP_IPPE_SQUARE
        )
        if not ok:
            self._pnp_rmse = None
            return None
        cands = [
            (
                np.asarray(r, dtype=float).reshape(3),
                np.asarray(t, dtype=float).reshape(3),
                float(e),
            )
            for r, t, e in zip(rvecs, tvecs, np.asarray(errs, dtype=float).reshape(-1))
        ]
        # planar two-fold ambiguity: keep only positive-depth branches
        valid = [c for c in cands if self._marker_depth_ok(c[0], c[1])]
        if not valid:
            self._pnp_rmse = None
            return None
        valid.sort(key=lambda c: c[2])

        if len(valid) > 1 and self._tvec is not None:
            lo, hi = valid[0], valid[1]
            if (hi[2] - lo[2]) <= self.pnp_ambiguity_tol_px:
                # both branches reproject equally well: keep temporal continuity
                _, t_lo = self._to_world_frame(lo[0], lo[1])
                _, t_hi = self._to_world_frame(hi[0], hi[1])
                if np.linalg.norm(t_hi - self._tvec) < np.linalg.norm(t_lo - self._tvec):
                    valid = [hi]

        rvec_m, tvec_m, err = valid[0]
        self._pnp_rmse = float(err)
        if not np.isfinite(err) or err > self.pnp_rmse_thresh_px:
            return None
        return self._to_world_frame(rvec_m, tvec_m)

    def _marker_depth_ok(self, rvec: np.ndarray, tvec: np.ndarray) -> bool:
        R, _ = cv2.Rodrigues(np.asarray(rvec, dtype=float).reshape(3))
        X_c = R @ self._obj0.reshape(4, 3).T + np.asarray(tvec, dtype=float).reshape(3, 1)
        return bool(np.all(X_c[2, :] > 1e-6))

    def _to_world_frame(
        self, rvec_m: np.ndarray, tvec_m: np.ndarray
    ) -> Tuple[np.ndarray, np.ndarray]:
        """Compose marker0->camera with known marker0<-world to get world->camera."""
        R_cm, _ = cv2.Rodrigues(np.asarray(rvec_m, dtype=float).reshape(3))
        T_c_m = np.eye(4)
        T_c_m[:3, :3] = R_cm
        T_c_m[:3, 3] = np.asarray(tvec_m, dtype=float).reshape(3)
        T_c_w = T_c_m @ self._T_m0_w
        rvec_w, _ = cv2.Rodrigues(T_c_w[:3, :3])
        return rvec_w.reshape(3), T_c_w[:3, 3].copy()

    # ------------------------------------------------------------------ #
    # residuals / projection
    # ------------------------------------------------------------------ #
    def _project(self, X_w: np.ndarray) -> np.ndarray:
        uv, _ = cv2.projectPoints(
            np.asarray(X_w, dtype=float).reshape(-1, 1, 3),
            self._rvec,
            self._tvec,
            self._K,
            self._dist,
        )
        return uv.reshape(-1, 2)

    def _pixel_rmse_px(
        self, q: np.ndarray, active: Sequence[Tuple[Dict[str, Any], np.ndarray]]
    ) -> float:
        sq = []
        for m, obs in active:
            uv = self._project(self.marker_corners_world(q, m))
            d = obs - uv
            sq.append(np.sum(d * d, axis=1))
        return float(np.sqrt(np.mean(np.concatenate(sq))))

    def _residual(
        self,
        q: np.ndarray,
        active: Sequence[Tuple[Dict[str, Any], np.ndarray]],
        gate_hat: Optional[np.ndarray],
    ) -> np.ndarray:
        parts: List[np.ndarray] = []
        for m, obs in active:
            uv = self._project(self.marker_corners_world(q, m))
            parts.append(((obs - uv) / self.pixel_sigma).ravel())
        if gate_hat is not None:
            parts.append((gate_hat - self._specific_force_dir(q)) / self.accel_dir_sigma)
        return np.concatenate(parts)

    # ------------------------------------------------------------------ #
    # IMU helpers (sensor-frame packets only; no simulator state)
    # ------------------------------------------------------------------ #
    def _gyro_jacobian(self, q: np.ndarray) -> np.ndarray:
        """3xN map qdot -> angular velocity of the IMU body, in sensor frame."""
        J_world = np.asarray(
            self.kin.angular_jacobian(q, self._imu_body), dtype=float
        ).reshape(3, self._n)
        R_w4 = self.kin.body_pose(q, self._imu_body)[:3, :3]
        return self._R_ls.T @ R_w4.T @ J_world

    def _qdot_from_gyro(
        self, q: np.ndarray, omega_s: np.ndarray, prior: np.ndarray, lam: float
    ) -> np.ndarray:
        """Damped least squares: A(q) qdot ~= omega_measured, pulled to prior."""
        A = self._gyro_jacobian(q)
        M = A.T @ A + lam * np.eye(self._n) + 1e-9 * np.eye(self._n)
        rhs = A.T @ omega_s + lam * prior
        x = np.linalg.solve(M, rhs)
        return np.clip(x, -self.qdot_limit_rad_s, self.qdot_limit_rad_s)

    def _specific_force_dir(self, q: np.ndarray) -> np.ndarray:
        """Predicted accelerometer direction at rest (specific force = -g)."""
        R_w4 = self.kin.body_pose(q, self._imu_body)[:3, :3]
        v = self._R_ls.T @ (R_w4.T @ (-self._g))
        n = float(np.linalg.norm(v))
        return v / n if n > 1e-9 else v

    def _gravity_gate(
        self, accel: Optional[np.ndarray], gyro: Optional[np.ndarray]
    ) -> Optional[np.ndarray]:
        """Quasi-static gate: accel usable as gravity direction only then."""
        if accel is None:
            return None
        g = float(np.linalg.norm(self._g))
        if abs(float(np.linalg.norm(accel)) - g) > self.accel_gate_frac * g:
            return None  # dynamic linear acceleration: do NOT treat as gravity
        if gyro is not None and float(np.linalg.norm(gyro)) > self.gyro_gate_rad_s:
            return None  # moving too fast for a gravity-direction update
        n = float(np.linalg.norm(accel))
        return accel / n if n > 1e-9 else None

    # ------------------------------------------------------------------ #
    # propagation / qdot bookkeeping
    # ------------------------------------------------------------------ #
    def _update_qdot(
        self,
        q: np.ndarray,
        fd: Optional[np.ndarray],
        gyro: Optional[np.ndarray],
        tracking: bool,
    ) -> None:
        if gyro is not None:
            prior = fd if fd is not None else self._qdot
            lam = self.qdot_ridge_tracked if tracking else self.qdot_ridge_predicted
            self._qdot = self._qdot_from_gyro(q, gyro, prior, lam)
            return
        if fd is not None:
            a = self.qdot_lowpass_alpha
            self._qdot = np.clip(
                a * fd + (1.0 - a) * self._qdot,
                -self.qdot_limit_rad_s,
                self.qdot_limit_rad_s,
            )

    def _propagate(
        self, dt: Optional[float], gyro: Optional[np.ndarray], notes: List[str]
    ) -> None:
        if gyro is not None:
            self._qdot = self._qdot_from_gyro(
                self._q, gyro, self._qdot, self.qdot_ridge_predicted
            )
        if dt is not None:
            q_new = self._q + self._qdot * dt
            clipped = np.any(q_new < self._q_lo) or np.any(q_new > self._q_hi)
            self._q = np.clip(q_new, self._q_lo, self._q_hi)
            if clipped:
                notes.append("propagation_clipped_to_range")

    def _step_dt(self, timestamp_s: Optional[float], notes: List[str]) -> Optional[float]:
        if timestamp_s is None:
            return None
        ts = float(timestamp_s)
        dt = None if self._t_prev is None else ts - self._t_prev
        self._t_prev = ts
        if dt is not None and (dt <= 0.0 or dt > 0.5):
            notes.append(f"dt_skipped:{dt:.3f}s")
            return None
        return dt

    # ------------------------------------------------------------------ #
    # output packing
    # ------------------------------------------------------------------ #
    def _pack(
        self,
        status: str,
        known_vis: List[int],
        pixel_rmse: Optional[float],
        notes: List[str],
        n_used: int,
        dt: Optional[float],
        gate: Optional[np.ndarray],
        obs_rank: Optional[int],
        obs_sv_min: Optional[float],
    ) -> Dict[str, Any]:
        return {
            "q_rad": [float(v) for v in self._q],
            "qdot_rad_s": [float(v) for v in self._qdot],
            "status": status,
            "observed_ids": [int(i) for i in known_vis],
            "pixel_rmse": None if pixel_rmse is None else float(pixel_rmse),
            "camera_calibrated": self._rvec is not None,
            # -- extras for the runner / evaluation -------------------------
            "n_markers_used": int(n_used),
            "obs_rank": obs_rank,
            "obs_sv_min_px_per_rad": obs_sv_min,
            "extrinsic_source": self._extr_source,
            "pnp_rmse_px": self._pnp_rmse,
            "gravity_gate": None if gate is None else True,
            "dt_s": dt,
            "imu_active": bool(self.use_imu),
            "notes": notes,
        }
