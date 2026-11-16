"""Camera-free adapter: real Pinocchio measurement geometry, no serial device."""
import tempfile
import unittest
from pathlib import Path

import numpy as np

from finger_sim.host.imu import LiveImuEstimator
from finger_sim.kinematics import Kinematics
from finger_sim.model import build_model


class LiveImuBehavior(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(prefix="finger-live-imu-")
        cls.manifest = build_model(Path(cls.temp.name))
        cls.kin = Kinematics(cls.manifest)
        cls.biases = np.array([[0.01, -0.02, 0.005]]) * np.arange(1, 5)[:, None]

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def packets(self, t, q=None, qdot=None):
        q = np.zeros(4) if q is None else np.asarray(q)
        qdot = np.zeros(4) if qdot is None else np.asarray(qdot)
        packets = {}
        for channel, imu in enumerate(self.manifest["imus"]):
            body = imu["body"]
            R_bs = np.asarray(imu["T_body_sensor"])[:3, :3]
            R_wb = self.kin.body_pose(q, body)[:3, :3]
            gyro = R_bs.T @ R_wb.T @ self.kin.angular_jacobian(q, body) @ qdot
            accel = R_bs.T @ R_wb.T @ np.array([0.0, 0.0, 9.81])
            packets[f"imu_ch{channel}"] = {
                "timestamp_s": 100.0 + t,
                "device_t_us": 1_000_000 + int(t * 1e6) + channel * 50,
                "seq": int(t * 1000) + 1,
                "gyro_sensor_rad_s": (gyro + self.biases[channel]).tolist(),
                "accel_sensor_m_s2": accel.tolist(),
            }
        return packets

    def initialized(self):
        estimator = LiveImuEstimator(self.manifest, stationary_s=0.5)
        for t in np.arange(0, 0.61, 0.05):
            result = estimator.update(self.packets(t), 100.0 + t)
        self.assertEqual(result["status"], "imu_relative")
        return estimator

    def test_reference_uses_measured_bias_and_does_not_claim_vision_or_heading(self):
        estimator = self.initialized()
        np.testing.assert_allclose(estimator.ekf.bias, self.biases, atol=1e-10)
        np.testing.assert_allclose(estimator.ekf.qdot, 0.0, atol=1e-9)
        self.assertEqual(estimator.ekf.counts["vision_ok"], 0)
        self.assertEqual(estimator.ekf.counts["vision_reset"], 0)
        self.assertFalse(estimator.reference["heading_observed"])
        for assignment in estimator.ekf.assignments:
            np.testing.assert_allclose(assignment.R_bs.T @ assignment.R_bs,
                                       np.eye(3), atol=1e-10)
            self.assertAlmostEqual(np.linalg.det(assignment.R_bs), 1.0)

    def test_four_joint_motion_reaches_existing_ekf_without_camera(self):
        estimator = self.initialized()
        rate = np.array([0.06, -0.05, 0.08, -0.04])
        for step in range(1, 31):
            t = 0.6 + step * 0.05
            q = rate * (t - 0.6)
            result = estimator.update(self.packets(t, q, rate), 100 + t)
        self.assertEqual(result["status"], "imu_relative")
        self.assertFalse(result["camera_calibrated"])
        np.testing.assert_allclose(result["q_rad"], q, atol=np.radians(0.8))
        np.testing.assert_allclose(result["qdot_rad_s"], rate, atol=0.01)
        self.assertGreater(estimator.ekf.counts["gyro_ok"], 100)

    def test_missing_sensor_prevents_reference_then_stale_data_freezes_motion(self):
        estimator = LiveImuEstimator(self.manifest, stationary_s=0.5)
        for t in np.arange(0, 1.0, 0.05):
            packets = self.packets(t)
            del packets["imu_ch2"]
            result = estimator.update(packets, 100 + t)
        self.assertEqual(result["status"], "calibrating")
        self.assertIsNone(result["q_rad"])
        estimator = self.initialized()
        packets = self.packets(0.7, np.zeros(4), [0.1, 0, 0, 0])
        result = estimator.update(packets, 100.7)
        q = np.array(result["q_rad"])
        counts = list(result["samples"])
        duplicate = estimator.update(packets, 100.71)
        self.assertFalse(duplicate["updated"])
        self.assertEqual(duplicate["samples"], counts)
        stale = estimator.update(packets, 101.1)
        self.assertEqual(stale["status"], "stale")
        np.testing.assert_array_equal(stale["q_rad"], q)
        np.testing.assert_array_equal(stale["qdot_rad_s"], np.zeros(4))
        later = estimator.update({}, 102.0)
        np.testing.assert_array_equal(later["q_rad"], q)

    def test_device_restart_requires_a_new_reference(self):
        estimator = self.initialized()
        packets = self.packets(0.7)
        packets["imu_ch1"]["device_t_us"] = 1
        with self.assertRaisesRegex(RuntimeError, "device clock reset"):
            estimator.update(packets, 100.7)


if __name__ == "__main__":
    unittest.main()
