"""Single-axis error-state EKF for a fixed-upstream bench experiment."""
from math import atan2, isfinite, pi, radians, sqrt

import cv2
import numpy as np

NS = 1_000_000_000


def wrap(q):
    return (q + pi) % (2 * pi) - pi


def vector(values):
    v = np.asarray(values, dtype=float)
    if v.shape != (3,) or not np.isfinite(v).all():
        raise ValueError("expected a finite 3-vector")
    return v


def unit(v):
    norm = np.linalg.norm(v)
    if norm < 1e-6:
        raise ValueError("unobservable vector direction")
    return v / norm


class HingeEKF:
    """Two-state Kalman filter with a visual resolution interval on the circle."""

    def __init__(self, bias, deadband=radians(5)):
        self.t = self.cursor = self.last_vision = None
        self.angle = self.imu_angle = None
        self.rate = 0.0
        self.bias = self.initial_bias = bias
        self.deadband = deadband
        self.p00, self.p01, self.p11 = 0., 0., radians(2)**2
        self.innovation = self.vision_sigma = None
        self.status = "awaiting_vision"
        self.candidate = None

    def _advance(self, stamp, rate):
        dt = (stamp - self.cursor) / NS
        self.cursor = stamp
        if self.angle is not None:
            self.angle = wrap(self.angle + (rate - self.bias) * dt)
            self.imu_angle = wrap(self.imu_angle + (rate - self.initial_bias) * dt)
            self.p00 += dt * (dt * self.p11 - 2 * self.p01 + radians(1.5)**2)
            self.p01 -= dt * self.p11
            self.p11 += dt * radians(.3)**2

    def predict(self, stamp, rate):
        if not isfinite(rate) or self.t is not None and stamp <= self.t:
            return False
        if self.t is None or stamp - self.t > 90_000_000:
            self.cursor = stamp
            self.angle = self.imu_angle = self.last_vision = self.candidate = None
            self.status = "awaiting_vision"
        else:
            fraction = (self.cursor - self.t) / (stamp - self.t)
            self._advance(stamp, self.rate + (rate - self.rate) * (1 + fraction) / 2)
        self.t, self.rate = stamp, rate
        return True

    def correct(self, stamp, angle, sigma):
        if (self.t is None or not self.cursor <= stamp <= self.t + 90_000_000
                or not (isfinite(angle) and isfinite(sigma) and sigma > 0)
                or self.last_vision is not None and stamp <= self.last_vision):
            return False
        self._advance(stamp, self.rate)
        self.vision_sigma = sigma
        if self.angle is None:
            self.angle = self.imu_angle = wrap(angle)
            self.p00, self.p01 = sigma**2 + self.deadband**2 / 3, 0.
            self.innovation = 0.
            self.status = "initialized"
        else:
            innovation = self.innovation = wrap(angle - self.angle)
            # No directional evidence inside the unresolved interval.
            residual = innovation - min(self.deadband, max(-self.deadband, innovation))
            if residual == 0:
                # Compatible vision bounds uncertainty without moving the
                # estimate. Use the interval's second moment about our
                # prediction (not about the camera's center).
                variance = sigma**2 + self.deadband**2 / 3 + innovation**2
                if self.p00 > variance:
                    scale = variance / self.p00
                    self.p11 -= (1 - scale) * self.p01**2 / self.p00
                    self.p00 = variance
                    self.p01 *= scale
                self.candidate = None
                self.last_vision = stamp
                self.status = "inside_interval"
                return True
            s = self.p00 + sigma**2
            if abs(residual) > 4 * sqrt(s):
                previous = self.candidate
                count = (previous[2] + 1 if previous and 0 < stamp - previous[0] < .5 * NS
                         and abs(wrap(innovation - previous[1])) < radians(4) else 1)
                self.candidate = (stamp, innovation, count)
                if count < 3:
                    self.status = "awaiting_consensus"
                    return False
            else:
                self.candidate = None
            # Inflate R instead of clipping state independently of covariance.
            s = max(s, self.p00 * abs(residual) / radians(2))
            k0, k1 = self.p00 / s, self.p01 / s
            self.angle = wrap(self.angle + k0 * residual)
            self.bias += k1 * residual
            self.p11 -= k1 * self.p01
            self.p01 *= 1 - k0
            self.p00 *= 1 - k0
            self.status = "corrected"
        self.last_vision = stamp
        return True

    def fresh(self, stamp):
        return self.angle is not None and 0 <= stamp - self.t <= .12 * NS


class Calibration:
    """Mechanical zero and signed gyro/AprilTag axes for the selected hinge."""

    def __init__(self, zero, trials, joint=4):
        if joint not in (1, 2, 3, 4):
            raise ValueError("joint must be J1, J2, J3 or J4")
        if joint == 2:
            if zero.get("reference") != "operator_indicated_stationary_j2_zero":
                raise ValueError("J2 needs an operator-indicated stationary j2-zero capture")
        elif zero.get("reference") != "operator_confirmed_mechanical_zero":
            raise ValueError("an operator-confirmed mechanical zero is required")
        self.camera = zero["camera"]
        self.k = np.array(self.camera["p"], dtype=float).reshape(3, 4)[:, :3].copy()
        self.joint = joint
        self.ids = (joint - 1, joint)
        self.imu_links = (joint,) if joint == 1 else self.ids
        # Operator forward poses and archived gravity/pulses establish the
        # polarity: M4 (J1) and M1 (J2) are negative forward, M3/M2 positive.
        self.forward_motor_sign = -1 if joint in (1, 2) else 1
        imu = zero["imu"]
        links = (joint,) if joint == 1 else (joint - 1, joint)
        if joint == 2:
            bias = {i: vector(imu[f"link{i}"]["gyro_bias_rad_s"]) for i in links}
            gravity = {i: vector(imu[f"link{i}"]["gravity_m_s2"]) for i in links}
        else:
            bias = {i: vector(imu[f"link{i}"]["gyro_bias_sensor_rad_s"]) for i in links}
            gravity = {i: vector(imu[f"link{i}"]["gravity_sensor_m_s2"]) for i in links}
        self.child_bias = bias[joint]
        gc = gravity[joint]
        if joint != 1:
            self.parent_bias = bias[joint - 1]
            self.parent_gravity = unit(gravity[joint - 1])
        self.gravity_norm = float(np.linalg.norm(gc))
        signed_axes = {}
        for trial in trials:
            sign = trial["command_sign"]
            if (trial["joint"] != joint or sign not in (-1, 1) or not trial["stop_ack"]
                    or trial["modeled_delta_rad"] * sign < .05):
                continue
            start, stop = trial["switch_ns"], trial["stop_ns"]
            samples = [row for row in trial["imu"][f"link{joint}"]
                       if start - 650_000_000 < row["stamp_ns"] < stop + 450_000_000]
            pre = [vector(row["gyro_rad_s"]) for row in samples if row["stamp_ns"] < start - 120_000_000]
            motion = sorted((row["stamp_ns"], vector(row["gyro_rad_s"])) for row in samples
                            if row["stamp_ns"] > start - 30_000_000)
            if len(pre) < 5 or len(motion) < 5:
                continue
            stamps = np.array([stamp - start for stamp, _ in motion]) / NS
            if np.any((np.diff(stamps) <= 0) | (np.diff(stamps) > .09)):
                continue
            gyro = np.stack([gyro for _, gyro in motion]) - np.median(pre, axis=0)
            delta = np.diff(stamps) @ ((gyro[1:] + gyro[:-1]) / 2)
            if np.linalg.norm(delta) >= radians(1):
                signed_axes.setdefault(sign, []).append(sign * unit(delta))
        if set(signed_axes) != {-1, 1}:
            raise ValueError(f"need back-and-forth J{joint} gyro pulses with confirmed STOP")
        forward, reverse = [unit(np.mean(signed_axes[sign], axis=0)) for sign in (1, -1)]
        if forward @ reverse < .92:
            raise ValueError(f"J{joint} gyro axis disagrees between motor directions")
        self.axis = self.forward_motor_sign * unit(forward + reverse)
        transverse = self.project(unit(gc))
        if np.linalg.norm(transverse) < .5:
            raise ValueError(f"J{joint} gravity cross-check is unobservable")
        self.gravity_plane = unit(transverse)
        if joint == 2:
            vision = zero["vision"]
            sizes = {i: float(vision["black_side_m"][str(i)]) for i in self.ids}
            self.relative_zero = np.asarray(
                vision["pose_hypotheses_by_reprojection"][0]["T_ID1_from_ID2"],
                dtype=float)[:3, :3]
        else:
            tags = [zero["tags"][str(i)] for i in self.ids]
            sizes = {i: float(tag["black_side_m"]) for i, tag in zip(self.ids, tags)}
            rp, rc = [np.array(tag["T_id0_from_tag"], dtype=float)[:3, :3] for tag in tags]
            self.relative_zero = rp.T @ rc
        # Fixed marker geometry measured on the bench. J1 and J2 turn about
        # -X in the parent tag; J3/J4 share -Z in the zero ID3 frame.
        if joint in (1, 2):
            self.optical_axis = np.array([-1., 0., 0.])
        else:
            forward_axis = np.array([0., 0., -1.])
            self.optical_axis = self.relative_zero @ forward_axis if joint == 3 else forward_axis
        # J2's relative tilt reaches about 32 degrees at its verified forward
        # limit, so its twist gate is wider; the other hinges stay at 26.
        self.tilt_limit = radians(40) if joint == 2 else radians(26)
        # J2's nearly coplanar tags leave two twist branches about 10 degrees
        # apart at some poses; this is the resolution the rig already accepts.
        self.spread_limit = radians(14) if joint == 2 else radians(10)
        self.ekf_deadband = radians(5)
        quad = np.array([[-1., 1., 0.], [1., 1., 0.], [1., -1., 0.], [-1., -1., 0.]])
        self.objects = [quad * sizes[i] / 2 for i in self.ids]

    def project(self, g):
        return g - self.axis * (self.axis @ g)

    def inclination(self, accel):
        norm = np.linalg.norm(accel)
        if not .88 * self.gravity_norm < norm < 1.12 * self.gravity_norm:
            return None
        transverse = self.project(accel / norm)
        if np.linalg.norm(transverse) < .5:
            return None
        # Gravity in the rotating sensor frame turns opposite to the joint.
        return -atan2(self.axis @ np.cross(self.gravity_plane, transverse),
                      self.gravity_plane @ transverse)

    def _poses(self, points, corners):
        q = np.asarray(corners, dtype=float)
        if (q.shape != (4, 2) or not np.isfinite(q).all()
                or not cv2.isContourConvex(q.astype(np.float32))
                or abs(cv2.contourArea(q.astype(np.float32))) < 120):
            return []
        ok, rotations, translations, errors = cv2.solvePnPGeneric(
            points, q, self.k, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            return []
        return [(cv2.Rodrigues(r)[0], float(e)) for r, t, e in zip(rotations, translations, errors.ravel())
                if isfinite(e) and e <= 1. and t[2, 0] > 0.]

    def optical(self, corners):
        """Twist about the calibrated forward axis in the parent tag frame.

        The planar branches are resolved by reprojection and deviation from
        the measured hinge. A frame that implies different twists for two
        plausible branches is not an absolute anchor.
        """
        if not all(i in corners for i in self.ids):
            return None
        parent, child = [self._poses(obj, corners[i]) for i, obj in zip(self.ids, self.objects)]
        a = self.optical_axis
        candidates = []
        for r3, e3 in parent:
            for r4, e4 in child:
                r = r3.T @ r4 @ self.relative_zero.T
                axial = a @ r @ a
                tilt = float(np.arccos(np.clip(axial, -1., 1.)))
                if tilt <= self.tilt_limit:
                    skew = (r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1])
                    angle = atan2(a @ skew, np.trace(r) - axial)
                    candidates.append((e3 + e4 + tilt, angle, tilt, max(e3, e4)))
        if not candidates:
            return None
        candidates.sort()
        score, angle, tilt, reprojection = candidates[0]
        spread = max(abs(wrap(a - angle)) for s, a, _, _ in candidates if s <= score + .20)
        if spread > self.spread_limit:
            return None
        size = min(sqrt(abs(cv2.contourArea(np.asarray(corners[i], dtype=np.float32)))) for i in self.ids)
        return angle, radians(1.5) + (1 + reprojection) / size + spread / 2 + tilt / 6


class CADCalibration(Calibration):
    """CAD/MuJoCo hinge calibration derived from the model manifest and IMU mounts."""

    def __init__(self, manifest, imu_mount, joint=4, forward_motor_sign=1):
        if joint not in (1, 2, 3, 4):
            raise ValueError("joint must be J1, J2, J3 or J4")
        if forward_motor_sign not in (-1, 1):
            raise ValueError("forward_motor_sign must be -1 or 1")
        joints = {j["name"]: j for j in manifest["joints"]}
        joint_info = joints.get(f"J{joint}")
        if joint_info is None:
            raise ValueError(f"manifest missing joint J{joint}")
        markers = {int(m["id"]): m for m in manifest["markers"]}
        self.joint = joint
        self.ids = (joint - 1, joint)
        if not all(i in markers for i in self.ids):
            raise ValueError(f"manifest missing markers {self.ids} for J{joint}")
        self.imu_links = (joint,) if joint == 1 else self.ids
        self.forward_motor_sign = int(forward_motor_sign)

        cam = manifest["camera"]
        k = np.asarray(cam["K"], dtype=float)
        if k.shape != (3, 3) or not np.all(np.isfinite(k)):
            raise ValueError("manifest camera K must be a finite 3x3 matrix")
        self.k = k.copy()
        self.camera = {
            "frame_id": "camera_optical_frame",
            "width": int(cam["width"]),
            "height": int(cam["height"]),
            "p": [
                float(k[0, 0]), 0.0, float(k[0, 2]), 0.0,
                0.0, float(k[1, 1]), float(k[1, 2]), 0.0,
                0.0, 0.0, 1.0, 0.0,
            ],
        }

        mounts = {
            int(str(ch["joint"])[1:]): np.asarray(ch["R_body_sensor"], dtype=float)
            for ch in imu_mount["channels"]
        }
        if not all(i in mounts for i in self.imu_links):
            raise ValueError(f"imu_mount missing links {self.imu_links} for J{joint}")

        axis_body = unit(vector(joint_info["axis_direction_cad"]))
        world_from_cad = np.asarray(manifest["world_from_cad"], dtype=float)[:3, :3]
        # Stationary proper acceleration points along world +Z.
        g_body = unit(world_from_cad.T @ np.array([0.0, 0.0, 1.0]))

        r_child = mounts[joint]
        self.axis = unit(r_child.T @ axis_body)
        self.child_bias = np.zeros(3)
        self.gravity_norm = 9.81
        if joint != 1:
            r_parent = mounts[joint - 1]
            self.parent_bias = np.zeros(3)
            self.parent_gravity = unit(r_parent.T @ g_body)
        transverse = self.project(unit(r_child.T @ g_body))
        if np.linalg.norm(transverse) < 0.5:
            raise ValueError(f"J{joint} gravity cross-check is unobservable")
        self.gravity_plane = unit(transverse)

        mp, mc = markers[self.ids[0]], markers[self.ids[1]]
        rp = np.asarray(mp["T_body_marker"], dtype=float)[:3, :3]
        rc = np.asarray(mc["T_body_marker"], dtype=float)[:3, :3]
        self.relative_zero = rp.T @ rc
        self.optical_axis = unit(rp.T @ axis_body)
        self.tilt_limit = radians(26)
        self.spread_limit = radians(14) if joint == 2 else radians(10)
        # CAD simulation markers have exact geometry, so let EKF learn gyro bias immediately.
        self.ekf_deadband = 0.0
        quad = np.array([[-1., 1., 0.], [1., 1., 0.], [1., -1., 0.], [-1., -1., 0.]])
        self.objects = [
            quad * float(mp["marker_size_m"]) / 2.0,
            quad * float(mc["marker_size_m"]) / 2.0,
        ]
