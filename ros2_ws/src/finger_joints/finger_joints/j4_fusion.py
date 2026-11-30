"""J4-only error-state EKF for the fixed-upstream bench experiment."""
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
    """Mechanical zero, motor-positive gyro axis, and ID3/ID4 optical twist."""

    def __init__(self, zero, trials):
        if zero.get("reference") != "operator_confirmed_mechanical_zero":
            raise ValueError("J4 needs an operator-confirmed mechanical zero")
        self.camera = zero["camera"]
        self.k = np.array(self.camera["p"], dtype=float).reshape(3, 4)[:, :3].copy()
        self.bias3, self.bias4 = [vector(zero["imu"][f"link{i}"]["gyro_bias_sensor_rad_s"])
                                  for i in (3, 4)]
        g3, g4 = [vector(zero["imu"][f"link{i}"]["gravity_sensor_m_s2"]) for i in (3, 4)]
        self.g3, self.g4_norm = unit(g3), float(np.linalg.norm(g4))
        signed_axes = {}
        for trial in trials:
            sign = trial["command_sign"]
            if (trial["joint"] != 4 or sign not in (-1, 1) or not trial["stop_ack"]
                    or trial["modeled_delta_rad"] * sign < .05):
                continue
            start, stop = trial["switch_ns"], trial["stop_ns"]
            samples = [row for row in trial["imu"]["link4"]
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
            raise ValueError("need back-and-forth J4 gyro pulses with confirmed STOP")
        forward, reverse = [unit(np.mean(signed_axes[sign], axis=0)) for sign in (1, -1)]
        if forward @ reverse < .92:
            raise ValueError("J4 gyro axis disagrees between motor directions")
        self.axis = unit(forward + reverse)
        transverse = self.project(unit(g4))
        if np.linalg.norm(transverse) < .5:
            raise ValueError("J4 axis too close to gravity to anchor the angle")
        self.g4_plane = unit(transverse)
        tags = [zero["tags"][str(i)] for i in (3, 4)]
        r3, r4 = [np.array(tag["T_id0_from_tag"], dtype=float)[:3, :3] for tag in tags]
        self.relative_zero = r3.T @ r4
        quad = np.array([[-1., 1., 0.], [1., 1., 0.], [1., -1., 0.], [-1., -1., 0.]])
        self.objects = [quad * float(tag["black_side_m"]) / 2 for tag in tags]

    def project(self, g):
        return g - self.axis * (self.axis @ g)

    def inclination(self, accel):
        norm = np.linalg.norm(accel)
        if not .88 * self.g4_norm < norm < 1.12 * self.g4_norm:
            return None
        transverse = self.project(accel / norm)
        if np.linalg.norm(transverse) < .5:
            return None
        # Gravity is expressed in a rotating sensor frame: opposite to the
        # gyro-positive physical rotation, after projection on the hinge plane.
        return -atan2(self.axis @ np.cross(self.g4_plane, transverse), self.g4_plane @ transverse)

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
        """Twist about -ID3 Z, measured on the large-angle bench pose.

        The planar branches are resolved by reprojection and deviation from
        the measured hinge. A frame that implies different twists for two
        plausible branches is not an absolute anchor.
        """
        if not {3, 4} <= corners.keys():
            return None
        parent, child = [self._poses(obj, corners[i]) for i, obj in zip((3, 4), self.objects)]
        candidates = []
        for r3, e3 in parent:
            for r4, e4 in child:
                r = r3.T @ r4 @ self.relative_zero.T
                tilt = float(np.arccos(np.clip(r[2, 2], -1., 1.)))
                if tilt <= radians(26):
                    angle = atan2(r[0, 1] - r[1, 0], r[0, 0] + r[1, 1])
                    candidates.append((e3 + e4 + tilt, angle, tilt, max(e3, e4)))
        if not candidates:
            return None
        candidates.sort()
        score, angle, tilt, reprojection = candidates[0]
        spread = max(abs(wrap(a - angle)) for s, a, _, _ in candidates if s <= score + .20)
        if spread > radians(10):
            return None
        size = min(sqrt(abs(cv2.contourArea(np.asarray(corners[i], dtype=np.float32)))) for i in (3, 4))
        return angle, radians(1.5) + (1 + reprojection) / size + spread / 2 + tilt / 6
