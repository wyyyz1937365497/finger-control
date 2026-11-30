import math
import unittest

from finger_joints.single_joint_fusion import HingeEKF


class FusionTest(unittest.TestCase):
    def start(self, deadband=5):
        filt = HingeEKF(0., math.radians(deadband))
        filt.predict(0, 0.)
        filt.correct(0, 0., math.radians(.8))
        return filt

    def test_unresolved_motion_and_return_are_not_pulled_to_visual_zero(self):
        for target in (1, 2, 3, 5):
            with self.subTest(target=target):
                interval, point = self.start(), self.start(0)
                for k in range(1, 12001):
                    rate = target if k <= 100 else -target if 11000 < k <= 11100 else 0
                    for filt in (interval, point):
                        filt.predict(k * 10_000_000, math.radians(rate))
                        if k % 10 == 0:
                            filt.correct(k * 10_000_000, 0., math.radians(.8))
                    if k == 11000:
                        self.assertAlmostEqual(math.degrees(interval.angle), target, places=5)
                        self.assertLess(abs(math.degrees(point.angle)), target / 10)
                self.assertAlmostEqual(interval.angle, 0., places=6)

    def test_resolved_motion_uses_absolute_angle(self):
        filt = self.start()
        for k in range(1, 401):
            rate = 30 if k <= 200 else -30
            angle = min(k, 400 - k) * .3
            filt.predict(k * 10_000_000, math.radians(rate))
            if k % 10 == 0:
                filt.correct(k * 10_000_000, math.radians(angle), math.radians(1.5))
            if k in (100, 200):
                self.assertLess(abs(math.degrees(filt.angle) - angle), .4)
        self.assertLess(abs(math.degrees(filt.angle)), .5)

    def test_visual_correction_bounds_drift_and_estimates_bias(self):
        filt = self.start()
        for k in range(1, 12001):
            filt.predict(k * 10_000_000, math.radians(.35))
            if k % 10 == 0:
                filt.correct(k * 10_000_000, 0., math.radians(1))
        self.assertGreater(math.degrees(filt.imu_angle), 40)
        self.assertLess(abs(math.degrees(filt.angle)), 5.5)
        self.assertLess(abs(math.degrees(filt.bias) - .35), .12)
        self.assertGreaterEqual(filt.p00 * filt.p11 - filt.p01**2, 0.)

    def test_dropout_and_consistent_large_residual_return_smoothly(self):
        filt = self.start()
        for k in range(1, 301):
            filt.predict(k * 10_000_000, math.radians(10))
        self.assertTrue(filt.fresh(3_000_000_000))
        self.assertGreater(math.degrees(filt.angle), 29.)
        self.assertFalse(filt.correct(3_000_000_000, math.radians(-60), math.radians(1)))
        for k in range(301, 701):
            filt.predict(k * 10_000_000, 0.)
            if k % 10 == 0:
                before = filt.angle
                filt.correct(k * 10_000_000, 0., math.radians(1))
                self.assertLessEqual(abs(math.degrees(filt.angle - before)), 2.00001)
        self.assertLess(abs(math.degrees(filt.angle)), 6.)
        filt.predict(7_200_000_000, 0.)
        self.assertFalse(filt.fresh(7_200_000_000))
        self.assertFalse(filt.correct(7_100_000_000, 0., .02))

    def test_quality_controls_correction_from_the_same_visual_residual(self):
        high, low = self.start(), self.start()
        for k in range(1, 51):
            for filt in (high, low):
                filt.predict(k * 10_000_000, 0.)
        high.correct(500_000_000, math.radians(8), math.radians(1))
        low.correct(500_000_000, math.radians(8), math.radians(8))
        self.assertGreater(high.angle, 3 * low.angle)

    def test_asynchronous_visual_updates_do_not_distort_slow_or_fast_periods(self):
        for period_s in (1., 8.):
            with self.subTest(period_s=period_s):
                filt = self.start()
                w = 2 * math.pi / period_s
                sample_ns = 10_000_000
                # Continuous trajectory starts at zero with zero velocity.
                for k in range(1, round(period_s / .01) + 1):
                    t = k * .01
                    filt.predict(k * sample_ns, math.radians(15) * w * math.sin(w * t))
                    if k % 9 == 0:
                        truth = 15 * (1 - math.cos(w * (t + .004)))
                        filt.correct(k * sample_ns + 4_000_000, math.radians(truth), math.radians(2))
                    truth = 15 * (1 - math.cos(w * filt.cursor / 1e9))
                    self.assertLess(abs(math.degrees(filt.angle) - truth), .1)
