"""Fuse a single optical chord angle with a projected four-gyro rate.

State is [chord angle, residual rate bias]. Do not turn the optical scalar
into four invented joint measurements. Timing uses the firmware clock for
integration and its host receipt offset for matching delayed optical solves.
"""
from __future__ import annotations

from collections import deque

import numpy as np

IMU_MAX_AGE_S = .25
VISION_MAX_LAG_S = 1.2
_NAMES = tuple(f"imu_ch{i}" for i in range(4))
_RAD = np.pi / 180.


def _wrapped(angle):
    return (angle + np.pi) % (2. * np.pi) - np.pi


class FlexionFusion:
    def __init__(self, rate_projection, magnitude_only=False, vision_r_scale=3.):
        self.projection = np.asarray(rate_projection, dtype=float)
        self.magnitude_only = bool(magnitude_only)
        self.vision_r_scale = float(vision_r_scale)
        self.stationary = deque()
        self.gyro_bias = None
        self.last_device = None
        self.last_receipt = None
        self.clock_offset = None
        self.history = deque()
        self.integral = 0.
        self.previous_rate = 0.
        self.x = np.zeros(2)
        self.P = np.diag(np.square([2. * _RAD, 2. * _RAD]))
        self.anchored = False

    def _clear_timing(self):
        self.history.clear()
        # The flexion channel re-anchors from the next optical frame; the
        # sideways channel has no signed optical reference, so keep its value.
        if not self.magnitude_only:
            self.anchored = False
        self.integral = 0.

    def update_imu(self, packets):
        if not all(name in packets for name in _NAMES):
            return False
        rows = [packets[name] for name in _NAMES]
        stamps = [row["device_t_us"] for row in rows]
        # Four readings from the same IMUALL, not a partial frame mixed with
        # retained data from the previous 50 ms packet.
        if max(stamps) - min(stamps) > 20_000:
            return False
        device = max(stamps) * 1e-6
        receipt = max(row["timestamp_s"] for row in rows)
        gyro = np.asarray([row["gyro_sensor_rad_s"] for row in rows])
        accel = np.asarray([row["accel_sensor_m_s2"] for row in rows])
        if not np.isfinite(gyro).all() or not np.isfinite(accel).all():
            return False
        dt = 0. if self.last_device is None else device - self.last_device
        if self.last_device is not None and dt == 0.:
            return False
        if dt < 0. or dt > IMU_MAX_AGE_S:
            self._clear_timing()
            self.stationary.clear()
            if dt < 0.:
                self.gyro_bias = self.clock_offset = None
            dt = 0.
        self.last_device, self.last_receipt = device, receipt
        offset = receipt - device
        self.clock_offset = offset if self.clock_offset is None else min(offset, self.clock_offset)
        if self.gyro_bias is None:
            self.stationary.append((device, gyro, accel))
            while device - self.stationary[0][0] > 2.2:
                self.stationary.popleft()
            if len(self.stationary) < 20 or device - self.stationary[0][0] < 1.8:
                return False
            rates = np.asarray([row[1] for row in self.stationary])
            force = np.asarray([row[2] for row in self.stationary])
            mean = rates.mean(axis=0)
            if (np.max(rates.std(axis=0)) > .05 or np.max(force.std(axis=0)) > .30
                    or np.max(np.linalg.norm(mean, axis=1)) > .20
                    or np.max(np.abs(np.linalg.norm(force.mean(axis=0), axis=1) - 9.81)) > 1.2):
                return False
            self.gyro_bias = mean
            self.stationary.clear()
            dt = 0.
            if self.magnitude_only:
                # The rig is at rest when the bias is measured, so the
                # sideways lean starts at zero; only its magnitude is
                # corrected from vision afterwards.
                self.x[:] = 0.
                self.anchored = True
        rate = float(np.sum(self.projection * (gyro - self.gyro_bias)))
        delta = (rate + self.previous_rate) * .5 * dt
        self.integral += delta
        self.previous_rate = rate
        self.history.append((device, self.integral))
        while device - self.history[0][0] > VISION_MAX_LAG_S + IMU_MAX_AGE_S:
            self.history.popleft()
        if self.anchored:
            self.x[0] = _wrapped(self.x[0] + delta - self.x[1] * dt)
            transition = np.array([[1., -dt], [0., 1.]])
            self.P = transition @ self.P @ transition.T + np.diag(np.square([3. * _RAD, .3 * _RAD]) * dt)
        return True

    def imu_fresh(self, now):
        return (self.gyro_bias is not None and self.last_receipt is not None
                and 0. <= now - self.last_receipt <= IMU_MAX_AGE_S
                and now - (self.last_device + self.clock_offset) <= IMU_MAX_AGE_S)

    def update_vision(self, angle_deg, stamp, now):
        if not self.imu_fresh(now):
            self._clear_timing()
            return False
        device = min(self.last_device, stamp - self.clock_offset)
        if not self.history or device < self.history[0][0]:
            return False  # never apply an out-of-history correction at the wrong time
        lag = self.last_device - device
        at_frame = np.interp(device, *zip(*self.history))
        delta = self.integral - at_frame
        z = angle_deg * _RAD
        if self.magnitude_only:
            # The optical sideways lean fixes the amount but not which
            # physical direction the CAD axis calls positive; the integrated
            # cad-axis rate already carries that sign.
            if abs(self.x[0]) < np.radians(.5):
                return False
            z = np.copysign(abs(z), self.x[0])
        if not self.anchored:
            self.x[:] = _wrapped(z + delta), 0.
            self.P[:] = np.diag(np.square([2. * _RAD, 2. * _RAD]))
            self.anchored = True
            return True
        # Angle at the optical frame = current angle − integrated rate + bias×lag.
        H = np.array([1., lag])
        error = _wrapped(z - (H @ self.x - delta))
        r = ((1.5 * _RAD)**2 + (self.previous_rate * .12)**2
             + lag * (3. * _RAD)**2) * self.vision_r_scale
        K = self.P @ H / (H @ self.P @ H + r)
        self.x += K * error
        self.x[0] = _wrapped(self.x[0])
        residual = np.eye(2) - np.outer(K, H)
        self.P = residual @ self.P @ residual.T + r * np.outer(K, K)
        return True

    def angle(self, now):
        return float(self.x[0] / _RAD) if self.anchored and self.imu_fresh(now) else None
