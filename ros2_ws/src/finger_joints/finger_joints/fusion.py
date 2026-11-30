"""Acquisition-time fusion of tag angles and differential link gyros."""
from __future__ import annotations

from collections import deque

import numpy as np

NS_PER_S = 1_000_000_000
MAX_IMU_GAP_NS = 40_000_000
MAX_VISION_GAP_NS = 500_000_000
MAX_HOLD_NS = 220_000_000


class JointFusion:
    def __init__(self, axes, mounts):
        # A hinge axis is invariant under the parent-to-child hinge rotation.
        # Project each link onto that axis in its own body frame before taking
        # the difference. The fixed base needs no IMU.
        self.axes = axes
        self.mounts = mounts
        self.samples = [deque(maxlen=256) for _ in axes]
        self.t = None
        self.last_vision = None
        self.angle = np.zeros(len(axes))
        self.bias = np.zeros(len(axes))
        self.p00 = np.zeros(len(axes))
        self.p01 = np.zeros(len(axes))
        self.p11 = np.full(len(axes), 0.035**2)
        self.velocity = None
        self.without_gyro_ns = np.zeros(len(axes), dtype=np.int64)

    def imu(self, index, stamp, gyro, accel):
        samples = self.samples[index]
        if not (np.isfinite(gyro).all() and np.isfinite(accel).all()):
            return
        if not samples or stamp > samples[-1][0]:
            samples.append((stamp, self.mounts[index] @ gyro))

    def _gyro(self, stamp):
        for samples in self.samples:
            while len(samples) >= 2 and samples[1][0] <= stamp:
                samples.popleft()
            if not samples or samples[0][0] > stamp:
                yield None
                continue
            start, g0 = samples[0]
            if start == stamp:
                yield g0
            elif len(samples) >= 2 and samples[1][0] - start <= MAX_IMU_GAP_NS:
                end, g1 = samples[1]
                yield g0 + (g1 - g0) * ((stamp - start) / (end - start))
            else:
                yield None

    def advance(self, stamp):
        if self.t is None or stamp <= self.t:
            return
        elapsed = stamp - self.t
        gyro = list(self._gyro(self.t + elapsed // 2))
        rates = np.zeros(len(gyro))
        valid = np.zeros(len(gyro), dtype=bool)
        for j, axis in enumerate(self.axes):
            if gyro[j] is not None and (j == 0 or gyro[j - 1] is not None):
                rates[j] = axis @ gyro[j] - (axis @ gyro[j - 1] if j else 0.)
                valid[j] = True
        self.t = stamp
        self.without_gyro_ns[~valid] += elapsed
        self.velocity = rates - self.bias if np.all(valid) else None
        dt = elapsed / NS_PER_S
        drive = dt * valid
        self.angle += (rates - self.bias) * drive
        # F = [[1, -dt], [0, 1]]. Without a gyro, hold the angle but
        # increase its uncertainty so the next camera observation dominates.
        self.p00 += drive**2 * self.p11 - 2 * drive * self.p01
        self.p00 += dt * np.where(valid, 0.014**2, 0.35**2)
        self.p01 -= drive * self.p11
        self.p11 += dt * 0.006**2

    def vision(self, stamp, angle, sigma):
        self.advance(stamp)
        variance = sigma**2
        if self.last_vision is None or stamp - self.last_vision > MAX_VISION_GAP_NS:
            self.t = stamp
            self.angle[:] = angle
            self.p00[:] = variance
            self.p01.fill(0.)
            self.velocity = None
        else:
            innovation = angle - self.angle
            s = self.p00 + variance
            if np.any(np.abs(innovation) > 5.0 * np.sqrt(s)):
                return
            k0, k1 = self.p00 / s, self.p01 / s
            self.angle += k0 * innovation
            self.bias += k1 * innovation
            self.p11 -= k1 * self.p01
            self.p01 *= 1. - k0
            self.p00 *= 1. - k0
        self.last_vision = stamp
        self.without_gyro_ns.fill(0)

    def fresh(self, stamp):
        return (self.last_vision is not None and stamp - self.last_vision <= MAX_VISION_GAP_NS
                and np.all(self.without_gyro_ns <= MAX_HOLD_NS))

