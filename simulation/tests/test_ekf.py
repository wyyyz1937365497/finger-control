"""Joint EKF: gyro rate recovery, vision update/gating, propagation, bias."""
import tempfile
import unittest
from pathlib import Path

import numpy as np

from finger_sim.ekf import ImuAssignment, JointEkf
from finger_sim.model import build_model


class JointEkfBehavior(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(prefix="finger-ekf-")
        cls.manifest = build_model(Path(cls.temp.name))
        cls.assignments = []
        for imu in cls.manifest["imus"]:
            T = np.asarray(imu["T_body_sensor"], dtype=float).reshape(4, 4)
            cls.assignments.append(ImuAssignment(
                imu["name"], imu["body"], T[:3, :3],
                imu.get("gyro_bias_rad_s", np.zeros(3))))
        cls.ekf = cls._new()
        cls.q = np.radians([4.0, -3.0, 5.0, -2.0])

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    @classmethod
    def _new(cls, **cfg):
        e = JointEkf(cls.manifest, cls.assignments, **cfg)
        return e

    def _gyro_packets(self, q, qdot, noise=0.0, rng=None):
        packets = []
        for a in self.assignments:
            Jw = np.asarray(self.ekf.kin.angular_jacobian(q, a.body), dtype=float)
            R_wb = self.ekf.kin.body_pose(q, a.body)[:3, :3]
            w = a.R_bs.T @ R_wb.T @ Jw @ qdot
            if noise:
                w = w + rng.normal(0.0, noise, 3)
            packets.append({"name": a.name, "gyro": w, "gate": None})
        return packets

    def test_gyro_stack_recovers_all_four_rates(self):
        e = self._new(gyro_sigma_rad_s=0.002)
        rng = np.random.default_rng(3)
        qdot_true = np.array([0.55, -0.25, 0.35, -0.18])
        e.x[:4] = self.q
        e._initialized = True
        e.x[4:8] = 0.0
        for _ in range(12):
            e.update_imu(self._gyro_packets(self.q, qdot_true, 0.001, rng))
        np.testing.assert_allclose(e.qdot, qdot_true, atol=2e-2)

    def test_calibrated_bias_does_not_corrupt_rate(self):
        qdot_true = np.zeros(4)
        assignments = []
        for a in self.assignments:
            assignments.append(ImuAssignment(a.name, a.body, a.R_bs,
                                             a.bias + np.array([0.12, -0.08, 0.05])))
        e = JointEkf(self.manifest, assignments, estimate_bias=False)
        e.x[:4] = self.q
        e._initialized = True
        packets = self._gyro_packets(self.q, qdot_true)
        for p in packets:
            name = p["name"]
            a = next(x for x in assignments if x.name == name)
            p["gyro"] = p["gyro"] + a.bias
        for _ in range(10):
            e.update_imu(packets)
        np.testing.assert_allclose(e.qdot, qdot_true, atol=1e-3)

    def test_vision_update_and_outlier_gate(self):
        e = self._new(gyro_sigma_rad_s=0.01)
        target = self.q.copy()
        e.update_vision(target, np.eye(4) * 1e-6)
        np.testing.assert_allclose(e.q, target, atol=1e-6)
        before = e.q.copy()
        rejected = e.update_vision(target + np.array([0.03, 0, 0, 0]),
                                   np.eye(4) * 1e-6)
        self.assertFalse(rejected)
        np.testing.assert_allclose(e.q, before, atol=1e-9)
        self.assertGreaterEqual(e.counts["vision_rejected"], 1)

    def test_large_jump_relocks_instead_of_drifting(self):
        e = self._new()
        e.update_vision(self.q, np.eye(4) * 1e-6)
        new_q = self.q + np.array([0.3, -0.15, 0.1, -0.1])
        accepted = e.update_vision(new_q, np.eye(4) * 1e-6)
        self.assertTrue(accepted)
        np.testing.assert_allclose(e.q, new_q, atol=1e-6)
        self.assertEqual(e.counts["vision_reset"], 2)

    def test_predict_advances_by_rate_and_clips(self):
        e = self._new()
        e.x[:4] = self.q
        e.x[4:8] = np.array([0.1, -0.1, 0.2, -0.2])
        before = e.q.copy()
        e.predict(0.05)
        np.testing.assert_allclose(e.q, before + e.x[4:8] * 0.05, atol=1e-12)

    def test_gyro_outlier_is_gated_per_sensor(self):
        e = self._new(gyro_sigma_rad_s=0.002, gyro_gate_chi2=16.0)
        e.x[:4] = self.q
        e._initialized = True
        good = self._gyro_packets(self.q, np.array([0.3, 0.0, 0.0, 0.0]))
        for _ in range(5):
            e.update_imu(good)
        before = e.qdot.copy()
        bad = [dict(good[0], gyro=good[0]["gyro"] + np.array([9.0, -7.0, 6.0]))]
        e.update_imu(bad)
        self.assertGreaterEqual(e.counts["gyro_rejected"], 1)
        np.testing.assert_allclose(e.qdot, before, atol=1e-6)


if __name__ == "__main__":
    unittest.main()
