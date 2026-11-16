"""Startup extrinsics must come from current pixels, not a saved camera pose."""
import json
import tempfile
import unittest
from pathlib import Path

import cv2
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from finger_sim.calibration import CalibrationSession, apply_simulated_mount_errors
from finger_sim.control import PulseCommand, PulseScheduler
from finger_sim.estimation import PoseEstimator
from finger_sim.model import build_model


class StartupCameraCalibration(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(prefix="finger-startup-test-")
        cls.manifest = build_model(cls.temp.name)

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def setUp(self):
        self.model = mujoco.MjModel.from_xml_path(self.manifest["mjcf_path"])
        self.data = mujoco.MjData(self.model)

    def render(self):
        camera = self.manifest["camera"]
        mujoco.mj_forward(self.model, self.data)
        with mujoco.Renderer(self.model, camera["height"], camera["width"]) as renderer:
            renderer.update_scene(self.data, camera=camera["name"])
            return cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2BGR)

    def test_new_startup_uses_changed_camera_position_and_orientation(self):
        first = PoseEstimator(self.manifest, use_imu=False)
        first_result = first.update(self.render(), timestamp_s=0.)
        self.assertEqual(first_result["status"], "tracked")
        camera_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_CAMERA, self.manifest["camera"]["name"])
        self.model.cam_pos[camera_id] += [.02, -.015, .01]
        old_rotation = Rotation.from_quat(self.model.cam_quat[camera_id], scalar_first=True)
        change = Rotation.from_euler("xyz", [3., -4., 2.], degrees=True)
        self.model.cam_quat[camera_id] = (change * old_rotation).as_quat(scalar_first=True)
        # The manifest's evaluation-only camera pose is deliberately unchanged.
        restarted = PoseEstimator(self.manifest, use_imu=False)
        result = restarted.update(self.render(), timestamp_s=0.)
        self.assertEqual(result["status"], "tracked")
        np.testing.assert_allclose(result["q_rad"], 0., atol=np.deg2rad(3.))

    def test_missing_fixed_reference_does_not_bootstrap_from_true_camera(self):
        image = self.render()
        estimator = PoseEstimator(self.manifest, use_imu=False)
        detected = estimator.detect_markers(image)
        self.assertIn(0, detected)
        x, y, width, height = cv2.boundingRect(detected[0].astype(np.float32))
        image[max(0, y - 5):y + height + 5, max(0, x - 5):x + width + 5] = 0
        result = estimator.update(image, timestamp_s=0.)
        self.assertFalse(result["camera_calibrated"])
        self.assertEqual(result["status"], "uninitialized")
        self.assertNotIn(0, result["observed_ids"])
        self.assertTrue(set(result["observed_ids"]) & {1, 2, 3, 4})


class MicroMountCalibration(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(prefix="finger-mount-test-")
        cls.manifest = build_model(cls.temp.name)
        cls.scene = json.loads((Path(__file__).resolve().parents[1] / "scene_config.json").read_text())
        cls.model = mujoco.MjModel.from_xml_path(cls.manifest["mjcf_path"])
        apply_simulated_mount_errors(cls.model, cls.manifest, seed=7)
        cls.data = mujoco.MjData(cls.model)
        mujoco.mj_forward(cls.model, cls.data)
        cls.torque = np.asarray(cls.scene["reference_dynamics"]["drive_torque_Nm"])
        tip = next(m for m in cls.manifest["imus"] if m["name"] == "imu_j4")
        gyro_id = mujoco.mj_name2id(cls.model, mujoco.mjtObj.mjOBJ_SENSOR,
                                    tip["sensor_names"]["gyro"])
        gyro_address = cls.model.sensor_adr[gyro_id]

        def tip_packets(t):
            """Runner-style packet dict; the session consumes imu_j4 only."""
            gyro = np.asarray(
                cls.data.sensordata[gyro_address:gyro_address + 3]).copy()
            gyro = gyro + cls.imu_rng.normal(0., tip["gyro_noise_std_rad_s"], 3)
            return {"imu_j4": {"gyro_sensor_rad_s": gyro,
                               "accel_sensor_m_s2": np.zeros(3),
                               "timestamp_s": float(t)}}
        session = CalibrationSession(
            cls.manifest, cls.scene, np.zeros(4), cls.scene["pulse_control"]["direction_signs"])
        camera = cls.manifest["camera"]
        peak = np.zeros(4)
        contacts = 0
        cls.imu_rng = np.random.default_rng(20261026)
        with mujoco.Renderer(cls.model, camera["height"], camera["width"]) as renderer:
            def capture():
                renderer.update_scene(cls.data, camera=camera["name"])
                return cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2BGR)
            session.observe_imu(tip_packets(0.), 0.)
            cls.reference_pixels = capture()
            session.observe_image(cls.reference_pixels, 0.)
            next_frame = 1. / 30
            try:
                while not session.done and not session.failed_reason and cls.data.time < 10:
                    session.tick(cls.data.time)
                    cls.data.ctrl[:] = session.scheduler.directions * cls.torque
                    mujoco.mj_step(cls.model, cls.data)
                    session.observe_imu(tip_packets(cls.data.time), cls.data.time)
                    peak = np.maximum(peak, np.abs(np.rad2deg(cls.data.qpos)))
                    contacts = max(contacts, cls.data.ncon)
                    if cls.data.time + 1e-9 >= next_frame:
                        session.observe_image(capture(), cls.data.time)
                        next_frame += 1. / 30
            finally:
                cls.data.ctrl[:] = 0.
            if not session.done or session.failed_reason:
                raise AssertionError(session.snapshot())
            cls.peak_deg, cls.contacts = peak, contacts
            cls.return_pose_deg = np.rad2deg(cls.data.qpos).copy()
            cls.profile = json.loads(json.dumps(session.result()))
            # Larger held-out motion is commanded only by fixed timed pulses.
            scheduler = PulseScheduler(cls.scene["pulse_control"])
            command_id = 0
            for joint, direction in enumerate((1, -1, 1, 1)):
                for _ in range(3):
                    command_id += 1
                    scheduler.start(PulseCommand(command_id, joint, direction, .08), cls.data.time)
                    until = cls.data.time + .2
                    while cls.data.time < until - 1e-9:
                        scheduler.tick(cls.data.time)
                        cls.data.ctrl[:] = scheduler.directions * cls.torque
                        mujoco.mj_step(cls.model, cls.data)
            cls.data.ctrl[:] = 0.
            cls.heldout_pixels = capture()
            cls.q_true = cls.data.qpos.copy()  # evaluator only, never a fitting label
            cls.true_tcp = cls.data.site("tip_tcp").xpos.copy()

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def test_micro_motion_is_bounded_contact_free_and_returns_to_reference(self):
        self.assertLessEqual(float(np.max(self.peak_deg)),
                             self.scene["calibration"]["max_excursion_deg"])
        self.assertEqual(self.contacts, 0)
        np.testing.assert_allclose(self.return_pose_deg, 0., atol=.1)

    def test_saved_mount_fit_improves_independent_heldout_pose(self):
        before_estimator = PoseEstimator(self.manifest, use_imu=False)
        before = before_estimator.update(self.heldout_pixels, timestamp_s=0.)
        after_estimator = PoseEstimator(self.manifest, use_imu=False, calibration=self.profile)
        after_estimator.set_camera_calibration(self.profile["session_camera_from_world"])
        after = after_estimator.update(self.heldout_pixels, timestamp_s=0.)
        self.assertEqual(after["status"], "tracked")
        before_error = np.asarray(before["q_rad"]) - self.q_true
        after_error = np.asarray(after["q_rad"]) - self.q_true
        self.assertLess(float(np.linalg.norm(after_error)), float(np.linalg.norm(before_error)))
        after_tcp = after_estimator.kin.tcp_pose(after["q_rad"])[:3, 3]
        before_tcp = before_estimator.kin.tcp_pose(before["q_rad"])[:3, 3]
        self.assertLess(np.linalg.norm(after_tcp - self.true_tcp),
                        np.linalg.norm(before_tcp - self.true_tcp))
        self.assertLess(np.linalg.norm(after_tcp - self.true_tcp), .002)

    def test_profile_load_relocalizes_after_camera_moves_again(self):
        model = mujoco.MjModel.from_xml_path(self.manifest["mjcf_path"])
        apply_simulated_mount_errors(model, self.manifest, seed=7)
        camera = self.manifest["camera"]
        camera_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, camera["name"])
        model.cam_pos[camera_id] += [.015, 0., -.005]
        rotation = Rotation.from_quat(model.cam_quat[camera_id], scalar_first=True)
        model.cam_quat[camera_id] = (
            rotation * Rotation.from_euler("XYZ", [0., 0., 8.], degrees=True)
        ).as_quat(scalar_first=True)
        data = mujoco.MjData(model)
        data.qpos[:] = self.q_true  # test fixture only, not runtime control
        mujoco.mj_forward(model, data)
        with mujoco.Renderer(model, camera["height"], camera["width"]) as renderer:
            renderer.update_scene(data, camera=camera["name"])
            image = cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2BGR)
        estimator = PoseEstimator(self.manifest, use_imu=False, calibration=self.profile)
        result = estimator.update(image, timestamp_s=0.)
        self.assertEqual(result["status"], "tracked")
        np.testing.assert_allclose(result["q_rad"], self.q_true, atol=np.deg2rad(3.))

    def _armed_session(self):
        session = CalibrationSession(self.manifest, self.scene, np.zeros(4), [1, 1, 1, 1])

        def quiet_packets(t):
            return {"imu_j4": {"gyro_sensor_rad_s": np.zeros(3),
                               "accel_sensor_m_s2": np.zeros(3),
                               "timestamp_s": float(t)}}

        for step in range(200):
            now = step * .002
            session.observe_imu(quiet_packets(now), now)
            if step % 16 == 0:
                session.observe_image(self.reference_pixels, now)
            session.tick(now)
            if session.scheduler.active is not None:
                return session, now, quiet_packets
        raise AssertionError(session.snapshot())

    def test_lost_marker_cancels_a_probe_and_cannot_resume_implicitly(self):
        session, now, quiet_packets = self._armed_session()
        session.observe_image(np.zeros_like(self.reference_pixels), now + .004)
        self.assertIsNotNone(session.failed_reason)
        self.assertIsNone(session.scheduler.active)
        np.testing.assert_array_equal(session.scheduler.directions, np.zeros(4))
        session.observe_imu(quiet_packets(now + .04), now + .04)
        session.observe_image(self.reference_pixels, now + .04)
        session.tick(now + .04)
        self.assertIsNone(session.scheduler.active)

    def test_missing_camera_frames_abort_probing_even_with_fresh_imu(self):
        session, now, quiet_packets = self._armed_session()
        for step in range(1, 110):
            stamp = now + step * .002
            session.observe_imu(quiet_packets(stamp), stamp)
            session.tick(stamp)
            if session.failed_reason:
                break
        self.assertIsNotNone(session.failed_reason)
        self.assertIsNone(session.scheduler.active)
        np.testing.assert_array_equal(session.scheduler.directions, np.zeros(4))

    def test_reference_without_excursion_margin_is_rejected_before_motion(self):
        reference = np.zeros(4)
        reference[0] = self.manifest["joints"][0]["range_rad"][1] - .001
        with self.assertRaises(ValueError):
            CalibrationSession(self.manifest, self.scene, reference, [1, 1, 1, 1])


if __name__ == "__main__":
    unittest.main()
