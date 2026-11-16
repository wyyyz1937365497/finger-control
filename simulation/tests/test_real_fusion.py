"""Geometry/clock regressions for real-input fusion; no camera or motor I/O."""
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

from finger_sim.estimation import PoseEstimator
from finger_sim.host.calibrate_imu import SCHEMA, model_binding
from finger_sim.host.imu import LiveImuEstimator
from finger_sim.kinematics import Kinematics
from finger_sim.model import build_model


class RealFusionBehavior(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(prefix="finger-real-fusion-")
        cls.manifest = build_model(Path(cls.temp.name))
        cls.kin = Kinematics(cls.manifest)

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def observations(self, estimator, q, world_from_camera):
        camera_from_world = np.linalg.inv(world_from_camera)
        rvec = cv2.Rodrigues(camera_from_world[:3, :3])[0]
        K = np.array(self.manifest["camera"]["K"])
        dist = np.array(self.manifest["camera"]["distortion"])
        return {m["id"]: cv2.projectPoints(
            estimator.marker_corners_world(q, m), rvec, camera_from_world[:3, 3], K, dist)[0].reshape(4, 2)
            for m in self.manifest["markers"]}

    def test_camera_placement_changes_do_not_become_joint_motion(self):
        estimator = PoseEstimator(self.manifest, use_imu=False, cache_extrinsics=False)
        q = np.radians([4., -3., 5., -2.])
        first = np.array(self.manifest["camera"]["world_from_camera_cv"])
        second = first.copy()
        second[:3, 3] += [.025, -.015, .01]
        for stamp, camera in enumerate((first, second)):
            result = estimator.update(None, timestamp_s=float(stamp),
                                      detections=self.observations(estimator, q, camera))
            self.assertEqual(result["status"], "tracked")
            self.assertEqual(result["extrinsic_source"], "pnp")
            np.testing.assert_allclose(result["q_rad"], q, atol=1e-3)
            covariance = np.array(result["vision_covariance_rad2"])
            self.assertGreater(np.linalg.eigvalsh(covariance).min(), 0.)
        without_base = self.observations(estimator, q, second)
        without_base.pop(0)
        lost = estimator.update(None, timestamp_s=2., detections=without_base)
        self.assertFalse(lost["camera_calibrated"])
        self.assertIsNone(lost["vision_covariance_rad2"])

    def measured_fixture(self):
        mapping = [4, 1, 3, 2]
        channels = []
        for channel, joint in enumerate(mapping):
            body = self.manifest["joints"][joint-1]["body"]
            imu = next(i for i in self.manifest["imus"] if i["body"] == body)
            channels.append({"channel": channel, "joint": f"J{joint}", "body": body,
                             "R_body_sensor": np.array(imu["T_body_sensor"])[:3, :3].tolist()})
        return {"schema": SCHEMA, "binding": model_binding(self.manifest),
                "channel_to_joint": mapping, "channel_mapping_verified": True,
                "heading_observed": True, "reference_q_rad": [0.]*4, "channels": channels}

    def imu_packets(self, profile, t, q, qdot):
        packets = {}
        gravity = -np.array(self.manifest["reference_dynamics"]["gravity_m_s2"])
        for channel, item in enumerate(profile["channels"]):
            R_bs = np.array(item["R_body_sensor"])
            R_wb = self.kin.body_pose(q, item["body"])[:3, :3]
            J = self.kin.angular_jacobian(q, item["body"])
            bias = np.array([.01, -.015, .005])*(channel+1)
            packets[f"imu_ch{channel}"] = {
                "timestamp_s": 100.+t+.02,
                "device_t_us": 5_000_000+round(t*1e6)+channel*50,
                "seq": round(t*1000)+1,
                "gyro_sensor_rad_s": (R_bs.T@R_wb.T@J@qdot+bias).tolist(),
                "accel_sensor_m_s2": (R_bs.T@R_wb.T@gravity).tolist()}
        return packets

    def test_delayed_host_timestamp_corrects_the_same_permuted_sensor_ekf(self):
        profile = self.measured_fixture()
        session = LiveImuEstimator(self.manifest, stationary_s=.5, calibration=profile,
                                   fusion_history_s=2.)
        for t in np.arange(0., .61, .05):
            session.update(self.imu_packets(profile, t, np.zeros(4), np.zeros(4)), 100.+t+.02)
        rate = np.array([.03, -.02, .025, -.015])
        for t in np.arange(.65, 1.01, .05):
            session.update(self.imu_packets(profile, t, (t-.6)*rate, rate), 100.+t+.02)
        before_count = session.ekf.counts["gyro_ok"]
        observation = {"camera_calibrated": True, "pixel_rmse": .2, "obs_rank": 4,
                       "vision_covariance_rad2": (np.eye(4)*1e-5).tolist(),
                       "q_rad": (.15*rate).tolist(), "timestamp_s": 100.77,
                       "measurement_id": "delayed-frame", "observed_ids": [0, 1, 2, 3, 4]}
        self.assertTrue(session.update_vision(observation, time_uncertainty_s=0.))
        np.testing.assert_allclose(session.ekf.q, .4*rate, atol=.003)
        np.testing.assert_allclose(session.ekf.qdot, rate, atol=.005)
        self.assertEqual(session.ekf.counts["gyro_ok"], before_count)
        before = session.ekf.x.copy()
        self.assertFalse(session.update_vision(observation, time_uncertainty_s=0.))
        np.testing.assert_array_equal(session.ekf.x, before)

    def test_unmeasured_mounts_cannot_masquerade_as_calibrated_fusion(self):
        with self.assertRaisesRegex(ValueError, "measured IMU"):
            LiveImuEstimator(self.manifest, fusion_history_s=2.)


if __name__ == "__main__":
    unittest.main()
