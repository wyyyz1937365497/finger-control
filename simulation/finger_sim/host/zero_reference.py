"""Build the mechanical zero fingerprint from an operator-confirmed capture."""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares

from ..calibration import _profile_binding
from ..camera_intrinsics import apply_camera_intrinsics
from ..kinematics import Kinematics

_SCHEMA = "finger-mechanical-zero-1"
_BASE_MAX_PX = 2.5
_ZERO_MAX_PX = 5.0
_GRAVITY_TOL_DEG = 4.0
_IMU_MAX_GYRO_RAD_S = 0.12
_CHANNELS = tuple(f"imu_ch{i}" for i in range(4))


def _transform(rvec, tvec):
    T = np.eye(4)
    T[:3, :3] = cv2.Rodrigues(rvec)[0]
    T[:3, 3] = np.asarray(tvec).reshape(3)
    return T


def _pnp_candidates(points, pixels, K, distortion):
    ok, rvecs, tvecs, _ = cv2.solvePnPGeneric(
        points, pixels, K, distortion, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    candidates = []
    for r, t in zip(rvecs, tvecs) if ok else ():
        T = _transform(r, t)
        if np.all((points @ T[:3, :3].T + T[:3, 3])[:, 2] > 0):
            projected = cv2.projectPoints(points, r, t, K, distortion)[0].reshape(4, 2)
            candidates.append((_rmse(projected, pixels), r, t.reshape(3)))
    return sorted(candidates, key=lambda candidate: candidate[0])


def _rmse(predicted, observed):
    return float(np.sqrt(np.mean(np.sum(np.square(predicted - observed), axis=1))))


def _write_json(path, record):
    path.write_text(json.dumps(record, indent=2, allow_nan=False) + "\n")


class ZeroReference:
    """Locate the rig from the base tag with translation and planar yaw only.

    Tag poses are stored in ID0 coordinates. IMUs supply a stationary gravity
    check in their native sensor frames, not an absolute heading estimate.
    """

    def __init__(self, manifest, profile):
        if profile["schema"] != _SCHEMA or profile["model_binding"] != _profile_binding(manifest):
            raise ValueError("zero reference does not match the mechanism and marker layout")
        self.profile = profile
        self.size = tuple(profile["intrinsics"]["image_size"])
        self.manifest = apply_camera_intrinsics(manifest, profile["intrinsics"], self.size)
        camera = self.manifest["camera"]
        self.K = np.asarray(camera["K"])
        self.distortion = np.asarray(camera["distortion"])
        self.orientation = np.asarray(profile["R_camera_base_tag"])
        self.points = {int(m["id"]): np.asarray(m["corners_marker_m"])
                       for m in manifest["markers"]}
        self.ids = set(self.points)
        kin = Kinematics(manifest)
        q0 = np.zeros(len(manifest["joints"]))
        base = next(m for m in manifest["markers"] if m["id"] == 0)
        T_world_base_tag = kin.body_pose(q0, base["body"]) @ np.asarray(base["T_body_marker"])
        self.base_tag_from_world = np.linalg.inv(T_world_base_tag)
        self.points_at_zero = {}
        for m in self.manifest["markers"]:
            tag = int(m["id"])
            T = np.asarray(profile["tags"][str(tag)]["T_base_tag_from_tag"])
            self.points_at_zero[tag] = self.points[tag] @ T[:3, :3].T + T[:3, 3]
            if tag:
                m["T_body_marker"] = (np.linalg.inv(kin.body_pose(q0, m["body"]))
                                      @ T_world_base_tag @ T).tolist()
        self.accel = np.array([profile["imu"][name]["accel_m_s2"] for name in _CHANNELS])
        self.gyro_bias = np.array([profile["imu"][name]["gyro_bias_rad_s"] for name in _CHANNELS])

    def _base_pose(self, pixels):
        points = self.points[0]
        candidates = _pnp_candidates(points, pixels, self.K, self.distortion)
        if not candidates:
            raise ValueError("no positive-depth base-tag pose")
        _, seed_rvec, seed_t = candidates[0]
        # The plane normal is ID0's +Z, not the optical axis or a CAD axis.
        # Project the PnP seed onto yaw, then fit only yaw and translation.
        relative = self.orientation.T @ cv2.Rodrigues(seed_rvec)[0]
        seed_yaw = np.arctan2(relative[1, 0] - relative[0, 1], relative[0, 0] + relative[1, 1])

        def rotation(yaw):
            return self.orientation @ cv2.Rodrigues(np.array([0., 0., yaw]))[0]

        def residual(x):
            rvec = cv2.Rodrigues(rotation(x[3]))[0]
            projected = cv2.projectPoints(points, rvec, x[:3], self.K, self.distortion)[0]
            return (projected.reshape(4, 2) - pixels).ravel()

        fit = least_squares(residual, np.r_[seed_t, seed_yaw], max_nfev=30)
        t, yaw = fit.x[:3], fit.x[3]
        R = rotation(yaw)
        error = float(np.linalg.norm(fit.fun) / 2.)
        if (not fit.success or not np.isfinite(error) or error > _BASE_MAX_PX or
                np.any((points @ R.T + t)[:, 2] <= 0)):
            raise ValueError(f"base planar pose rejected ({error:.2f}px); check tilt or ID0 mounting")
        return cv2.Rodrigues(R)[0], t, float(np.degrees(np.arctan2(np.sin(yaw), np.cos(yaw))))

    def visual(self, detections):
        missing = sorted(self.ids - detections.keys())
        if missing:
            raise ValueError(f"missing ArUco IDs {missing}")
        rvec, translation, yaw_deg = self._base_pose(np.asarray(detections[0], dtype=float))
        errors = {tag: _rmse(cv2.projectPoints(points, rvec, translation,
                                               self.K, self.distortion)[0].reshape(4, 2), detections[tag])
                  for tag, points in self.points_at_zero.items()}
        return _transform(rvec, translation) @ self.base_tag_from_world, {
            "base_pose_mode": "translation_and_yaw", "base_yaw_deg": yaw_deg,
            "base_translation_camera_m": translation.tolist(), "zero_marker_rmse_px": errors,
            "vision_at_zero": max(errors.values()) <= _ZERO_MAX_PX,
        }

    def inertial(self, packets):
        if not all(len(packets.get(name, ())) >= 4 for name in _CHANNELS):
            raise ValueError("four fresh IMU channels with at least four samples each required")
        a = np.array([np.median([p["accel_sensor_m_s2"] for p in packets[n]], axis=0)
                      for n in _CHANNELS])
        speeds = np.array([np.quantile(np.linalg.norm(
            np.array([p["gyro_sensor_rad_s"] for p in packets[n]]) - b, axis=1), .9)
            for n, b in zip(_CHANNELS, self.gyro_bias)])
        norm = np.linalg.norm(a, axis=1)
        ref_norm = np.linalg.norm(self.accel, axis=1)
        if np.any(norm < 1e-6) or not np.isfinite(a).all() or not np.isfinite(speeds).all():
            raise ValueError("invalid IMU packets")
        cosine = np.sum(a*self.accel, axis=1) / (norm*ref_norm)
        deg = np.degrees(np.arccos(np.clip(cosine, -1, 1)))
        stationary = bool(np.all(speeds <= _IMU_MAX_GYRO_RAD_S) and
                          np.all(np.abs(norm - ref_norm) <= 0.75))
        return {"gravity_error_deg_ch0_to_ch3": deg.tolist(), "imu_stationary": stationary,
                "imu_at_zero": stationary and bool(np.all(deg <= _GRAVITY_TOL_DEG))}


def _build(manifest, intrinsics, capture, packets):
    if capture["reference"] != "operator_confirmed_mechanical_zero":
        raise ValueError("capture must be from an independently positioned mechanical zero")
    size = tuple(capture["image_size"])
    if size != tuple(intrinsics["image_size"]):
        raise ValueError("reference capture must use the intrinsic profile's image size")
    camera = apply_camera_intrinsics(manifest, intrinsics, size)["camera"]
    K, distortion = np.asarray(camera["K"]), np.asarray(camera["distortion"])
    points = {int(m["id"]): np.asarray(m["corners_marker_m"]) for m in manifest["markers"]}
    frames = [{int(i): np.asarray(c, dtype=float) for i, c in f["corners_px"].items()}
              for f in capture["frames"]]
    complete = [f for f in frames if points.keys() <= f.keys()]
    if len(complete) < 6:
        raise ValueError("need at least six complete zero frames (fit and holdout)")
    fit, holdout = complete[::2], complete[1::2]
    tag_poses = {}
    for tag, obj in points.items():
        pixels = np.median([f[tag] for f in fit], axis=0)
        candidates = _pnp_candidates(obj, pixels, K, distortion)
        if not candidates or candidates[0][0] > _BASE_MAX_PX:
            raise ValueError(f"unusable reference pose for tag {tag}")
        _, r, t = candidates[0]
        tag_poses[tag] = _transform(r, t)
    T_base_camera = np.linalg.inv(tag_poses[0])
    tags = {}
    for tag, pose in tag_poses.items():
        T = T_base_camera @ pose if tag else np.eye(4)
        tags[str(tag)] = {"T_base_tag_from_tag": T.tolist(), "position_base_m": T[:3, 3].tolist(),
                          "rotation_vector_base_deg": np.degrees(cv2.Rodrigues(T[:3, :3])[0]).ravel().tolist()}
    imu = {}
    holdout_packets = {}
    for name in _CHANNELS:
        rows = [p for p in packets if p["sensor"] == name]
        if len({p["seq"] for p in rows}) < 20:
            raise ValueError(f"need at least 20 distinct samples from {name}")
        fit_rows = rows[::2]
        a = np.array([p["accel_sensor_m_s2"] for p in fit_rows])
        w = np.array([p["gyro_sensor_rad_s"] for p in fit_rows])
        mean_a, bias = np.median(a, axis=0), np.median(w, axis=0)
        if not 8.0 <= np.linalg.norm(mean_a) <= 11.5 or np.max(np.linalg.norm(w, axis=1)) > 0.20:
            raise ValueError(f"{name} moved or has invalid acceleration during zero capture")
        imu[name] = {"accel_m_s2": mean_a.tolist(), "gyro_bias_rad_s": bias.tolist(),
                     "accel_std_m_s2": a.std(axis=0).tolist(), "gyro_std_rad_s": w.std(axis=0).tolist(),
                     "fit_samples": len(a)}
        holdout_packets[name] = rows[1::2]
    profile = {"schema": _SCHEMA, "model_binding": _profile_binding(manifest),
               "reference": capture["reference"], "cad_equivalence_independently_verified": False,
               "camera_motion_model": "translation_and_yaw_about_id0_normal", "intrinsics": intrinsics,
               "R_camera_base_tag": tag_poses[0][:3, :3].tolist(), "tags": tags, "imu": imu}
    reference = ZeroReference(manifest, profile)
    visual_checks = [reference.visual(f)[1] for f in holdout]
    # Group by host receipt time in stationary windows, not by channel index
    # or by pretending that an individual noisy sample is a gravity estimate.
    start = max(rows[0]["timestamp_s"] for rows in holdout_packets.values())
    end = min(rows[-1]["timestamp_s"] for rows in holdout_packets.values())
    imu_checks = [reference.inertial({
        n: [p for p in rows if t <= p["timestamp_s"] < t + .5]
        for n, rows in holdout_packets.items()
    }) for t in np.arange(start, end - .5, .5)]
    if not all(row["vision_at_zero"] for row in visual_checks):
        raise ValueError("held-out images do not agree with the captured zero")
    stationary = [row for row in imu_checks if row["imu_stationary"]]
    if len(stationary) < 4 or not all(row["imu_at_zero"] for row in stationary):
        raise ValueError("insufficient or inconsistent stationary IMU windows at zero")
    profile["holdout"] = {
        "frames": len(visual_checks), "imu_windows": len(stationary),
        "imu_nonstationary_windows": len(imu_checks) - len(stationary),
        "max_marker_rmse_px": max(max(row["zero_marker_rmse_px"].values()) for row in visual_checks),
        "max_gravity_error_deg": max(max(row["gravity_error_deg_ch0_to_ch3"]) for row in stationary),
    }
    return profile


def main():
    sim = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path, help="directory with capture.json and imu.jsonl")
    parser.add_argument("--manifest", type=Path, default=sim / "models/manifest.json")
    parser.add_argument("--intrinsics", type=Path, default=sim / "results/jetson-camera-intrinsics-nominal.json")
    args = parser.parse_args()
    manifest = json.loads(args.manifest.read_text())
    capture = json.loads((args.capture / "capture.json").read_text())
    packets = [json.loads(line) for line in (args.capture / "imu.jsonl").read_text().splitlines()]
    profile = _build(manifest, json.loads(args.intrinsics.read_text()), capture, packets)
    path = args.capture / "zero-reference.json"
    _write_json(path, profile)
    print(f"ZERO_REFERENCE {path} {json.dumps(profile['holdout'])}")


if __name__ == "__main__":
    main()
