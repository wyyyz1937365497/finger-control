"""Unknown wiring/mounts, reversals and observability against real CAD geometry."""
import copy
import tempfile
import unittest
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from finger_sim.host.calibrate_imu import fit_profile
from finger_sim.host.imu import LiveImuEstimator
from finger_sim.kinematics import Kinematics
from finger_sim.model import build_model


class ImuCalibrationBehavior(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(prefix="finger-imu-cal-")
        cls.manifest = build_model(Path(cls.temp.name))
        cls.kin = Kinematics(cls.manifest)

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def setUp(self):
        self.rng = np.random.default_rng(73)
        self.channel_to_joint = [3, 1, 4, 2]
        self.motor_to_joint = [4, 2, 1, 3]
        self.signs = [-1, 1, -1, 1]
        self.rotations = Rotation.random(4, random_state=self.rng).as_matrix()
        self.bias = self.rng.normal(0, 0.012, (4, 3))
        self.gravity = []
        self.baseline = []
        for c, joint in enumerate(self.channel_to_joint):
            body = self.manifest["joints"][joint - 1]["body"]
            R = self.kin.body_pose(np.zeros(4), body)[:3, :3]
            gravity = self.rotations[c].T @ R.T @ np.array([0, 0, 9.81])
            self.gravity.append(gravity)
            t = np.arange(61) * 0.05
            accel = gravity + self.rng.normal(0, 0.006, (len(t), 3))
            gyro = self.bias[c] + self.rng.normal(0, 0.0003, (len(t), 3))
            self.baseline.append(np.column_stack((t, accel, gyro)))
        self.probes = []
        t = np.arange(37) * 0.05
        speed = sum(0.2 * np.exp(-0.5 * ((t - center) / 0.03) ** 2)
                    for center in (0.15, 0.55, 0.95, 1.35))
        for m, motor_joint in enumerate(self.motor_to_joint):
            probe = {}
            for direction, label in ((1, "forward"), (-1, "reverse")):
                channels = []
                for c, sensor_joint in enumerate(self.channel_to_joint):
                    body = self.manifest["joints"][sensor_joint - 1]["body"]
                    R = self.kin.body_pose(np.zeros(4), body)[:3, :3]
                    axis = self.rotations[c].T @ R.T @ self.kin.angular_jacobian(np.zeros(4), body)[:, motor_joint - 1]
                    gyro = self.bias[c] + direction * self.signs[m] * speed[:, None] * axis
                    gyro += self.rng.normal(0, 0.0003, gyro.shape)
                    accel = np.repeat(np.array(self.gravity[c])[None, :], len(t), axis=0)
                    channels.append(np.column_stack((t + 5 + m * 5 + (direction < 0) * 2, accel, gyro)))
                probe[label] = channels
            self.probes.append(probe)

    def profile(self):
        return fit_profile(self.manifest, self.baseline, self.probes)

    def test_recovers_unknown_wiring_polarity_and_arbitrary_sensor_mounts(self):
        profile = self.profile()
        self.assertEqual(profile["channel_to_joint"], self.channel_to_joint)
        self.assertEqual(profile["motor_to_joint"], self.motor_to_joint)
        self.assertEqual(profile["motor_direction_signs"], self.signs)
        self.assertFalse(profile["reference_pose_verified"])
        for c, entry in enumerate(profile["channels"]):
            error = Rotation.from_matrix(np.array(entry["R_body_sensor"]) @ self.rotations[c].T).magnitude()
            self.assertLess(error, np.radians(0.5))
            np.testing.assert_allclose(entry["gyro_bias_rad_s"], self.bias[c], atol=0.0002)

    def test_calibrated_assignments_drive_existing_ekf_and_refresh_bias(self):
        profile = self.profile()
        session = LiveImuEstimator(self.manifest, stationary_s=0.5, calibration=profile)
        fresh_bias = self.bias + [0.02, -0.01, 0.005]
        for index in range(220):
            t = index * 0.05
            moving = max(0, t - 0.8)
            rate = np.array([0.015, -0.010, 0.012, -0.009]) if moving else np.zeros(4)
            q = rate * moving
            packets = {}
            for c, joint in enumerate(self.channel_to_joint):
                body = self.manifest["joints"][joint - 1]["body"]
                R = self.kin.body_pose(q, body)[:3, :3]
                mount = self.rotations[c]
                w = mount.T @ R.T @ self.kin.angular_jacobian(q, body) @ rate + fresh_bias[c]
                a = mount.T @ R.T @ np.array([0, 0, 9.81])
                packets[f"imu_ch{c}"] = {"timestamp_s": 100 + t,
                    "device_t_us": int(t * 1e6), "gyro_sensor_rad_s": w.tolist(),
                    "accel_sensor_m_s2": a.tolist()}
            result = session.update(packets, 100 + t)
        self.assertTrue(result["channel_mapping_verified"])
        self.assertTrue(result["heading_observed"])
        np.testing.assert_allclose(session.ekf.q, q, atol=0.025)
        for c, assignment in enumerate(session.ekf.assignments):
            np.testing.assert_allclose(assignment.bias, fresh_bias[c], atol=0.0002)

    def test_coupled_motion_does_not_force_a_permutation(self):
        probes = copy.deepcopy(self.probes)
        # M1 should move only link4; now link1 also moves with the same waveform.
        for label in ("forward", "reverse"):
            source = probes[0][label][2][:, 4:7] - self.bias[2]
            probes[0][label][1][:, 4:7] = self.bias[1] + source
        with self.assertRaisesRegex(ValueError, "non-identifiable|nested"):
            fit_profile(self.manifest, self.baseline, probes)

    def test_non_reversing_motor_is_rejected(self):
        probes = copy.deepcopy(self.probes)
        for channel in range(4):
            probes[0]["reverse"][channel][:, 4:7] = probes[0]["forward"][channel][:, 4:7]
        with self.assertRaisesRegex(ValueError, "reverse did not reverse"):
            fit_profile(self.manifest, self.baseline, probes)

    def test_collinear_gravity_axis_does_not_claim_mount_heading(self):
        baseline = copy.deepcopy(self.baseline)
        c = self.channel_to_joint.index(1)
        baseline[c][:, 1:4] = self.rotations[c].T @ np.array([9.81, 0, 0])
        with self.assertRaisesRegex(ValueError, "do not constrain mounting heading"):
            fit_profile(self.manifest, baseline, self.probes)


if __name__ == "__main__":
    unittest.main()
