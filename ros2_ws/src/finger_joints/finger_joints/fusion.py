"""Bounded Kalman filter for one hinge angle driven by a projected gyro rate.

Same model the hand-written viewer used: two states (angle, gyro bias), gyro
propagation between optical corrections, bias learned while the link is still.
Times are Unix seconds; the estimator never assumes a fixed camera rate.
"""
from __future__ import annotations

from collections import deque

import numpy as np

RAD2DEG = 57.29577951308232
DEG2RAD = 1. / RAD2DEG
VISION_R_STD_DEG = 1.5      # single-frame tag-pair angle noise, measured 1-3 deg
BIAS_RW = 1e-3              # rad^2/s^3, generous drift allowance
ANGLE_RW = 0.15 * DEG2RAD   # rad^2/s^3
MAX_PREDICT_S = 1.0
STILL_WINDOW_S = 2.2
STILL_MIN_S = 1.5


class HingeFilter:
    def __init__(self, projection, vision_std_deg=VISION_R_STD_DEG):
        # projection: 3-vector that turns sensor gyro into this hinge's rate
        self.projection = np.asarray(projection, dtype=float)
        self.vision_r = np.square(vision_std_deg * DEG2RAD)
        self.x = np.zeros(2)
        self.P = np.diag(np.square([3. * DEG2RAD, 0.02]))
        self.anchored = False
        self.last_t = None
        self.integrated_deg = 0.
        self.rate_rad_s = 0.
        self.still = deque()
        self.bias_ready = False

    def reset_anchor(self):
        self.anchored = False
        self.integrated_deg = 0.

    def propagate(self, t, gyro_sensor_rad_s, accel_sensor_m_s2, still_hint=True):
        """Integrate to time ``t`` (Unix seconds). Returns True on a new sample."""
        gyro = np.asarray(gyro_sensor_rad_s, dtype=float)
        accel = np.asarray(accel_sensor_m_s2, dtype=float)
        if not (np.isfinite(gyro).all() and np.isfinite(accel).all()):
            return False
        if self.last_t is None:
            self.last_t = t
            self._collect(t, gyro, accel)
            return False
        dt = t - self.last_t
        if dt <= 0.:
            return False
        if dt > MAX_PREDICT_S:
            self.last_t = t
            self.still.clear()
            self.P = np.diag(np.square([3. * DEG2RAD, 0.05]))
            return False
        self.last_t = t
        if not self.bias_ready:
            self._collect(t, gyro, accel)
            if self.bias_ready:
                dt = 0.
            else:
                return False
        # The bias state is a scalar along the projection axis; projecting the
        # raw gyro first is the only correct order (subtracting a scalar from
        # all three axes changes the direction of the vector).
        rate = float(self.projection @ gyro) - float(self.x[1])
        new_rate = .5 * (rate + self.rate_rad_s)
        self.rate_rad_s = rate
        self.x[0] += new_rate * dt
        self.integrated_deg += new_rate * dt * RAD2DEG
        q = np.diag([ANGLE_RW * dt * dt, BIAS_RW * dt * dt])
        self.P = self.P + q
        return True

    def _collect(self, t, gyro, accel):
        self.still.append((t, gyro, accel))
        while t - self.still[0][0] > STILL_WINDOW_S:
            self.still.popleft()
        if len(self.still) < 15 or t - self.still[0][0] < STILL_MIN_S:
            return
        rates = np.asarray([row[1] for row in self.still])
        force = np.asarray([row[2] for row in self.still])
        if (np.max(rates.std(axis=0)) > .05 or np.max(force.std(axis=0)) > .35
                or np.max(np.abs(np.linalg.norm(force.mean(axis=0)) - 9.81)) > 1.5):
            return
        # A slow but steady motion has a low standard deviation; require every
        # sample to look like rest before trusting the window as a bias.
        if float(np.max(np.abs(self.projection @ rates.T))) > .03:
            return
        self.x[1] = float(np.mean(self.projection @ rates.T))
        self.bias_ready = True
        self.still.clear()

    def correct(self, angle_deg, stamp_s):
        """Optical angle correction, interpolated to the sample time."""
        if not self.anchored:
            self.x[0] = angle_deg * DEG2RAD
            self.P[0, 0] = self.vision_r
            self.anchored = True
            return
        z = angle_deg * DEG2RAD
        innovation = z - self.x[0]
        s = self.P[0, 0] + self.vision_r
        gate = 4. * np.sqrt(s)
        if abs(innovation) > gate:
            # A planar tag can jump a whole branch; drop the frame instead of
            # snapping the model. The floor keeps slow bias drift correctable.
            return
        k = self.P[:, 0] / s
        self.x += k * innovation
        self.P -= np.outer(k, self.P[0, :])

    def angle_deg(self, now_s):
        if not self.anchored or self.last_t is None:
            return None
        dt = max(0., min(now_s - self.last_t, MAX_PREDICT_S))
        return (self.x[0] + self.rate_rad_s * dt) * RAD2DEG
