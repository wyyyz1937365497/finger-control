"""Consumer-visible checks: Pinocchio/MuJoCo motion, CAD zero, real sensors."""
import json
from pathlib import Path
import tempfile
import unittest

import cv2
import mujoco
import numpy as np

from finger_sim.model import build_model
from finger_sim.kinematics import Kinematics
from finger_sim.estimation import PoseEstimator

ROOT = Path(__file__).resolve().parents[1]




class SceneContract(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(prefix="finger-model-test-")
        cls.manifest = build_model(Path(cls.temp.name))
        cls.model = mujoco.MjModel.from_xml_path(str(cls.manifest["mjcf_path"]))
        cls.kinematics = Kinematics(cls.manifest)
        cls.cad_reference = json.loads((ROOT / "analysis/hand_dh.json").read_text())

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def set_pose(self, model, q):
        data = mujoco.MjData(model)
        for name, value in zip(("J1", "J2", "J3", "J4"), q):
            jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
            self.assertGreaterEqual(jid, 0, f"Missing joint {name}")
            data.qpos[model.jnt_qposadr[jid]] = value
        if model.nu == 4:
            # Motor actuators: a parked pose means zero electrical drive (signed
            # reference torque input), not a position-servo target.
            data.ctrl[:] = 0.0
        mujoco.mj_forward(model, data)
        return data

    def test_cad_zero_and_nonzero_pinocchio_mujoco_agreement(self):
        cad_zero = np.array(self.cad_reference["toolframe"]["world_pose_at_q0"])
        cad_zero[:3, 3] *= 0.001
        expected_zero = np.array(self.manifest["world_from_cad"]) @ cad_zero
        np.testing.assert_allclose(self.kinematics.tcp_pose(np.zeros(4)), expected_zero, atol=1e-7)
        for q in ([0., 0., 0., 0.], [.1, -.15, .2, -.1], [-.15, .05, -.1, .25]):
            expected = self.kinematics.tcp_pose(q)
            data = self.set_pose(self.model, q)
            sid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "tip_tcp")
            self.assertGreaterEqual(sid, 0)
            np.testing.assert_allclose(data.site_xpos[sid], expected[:3, 3], atol=1e-7)
            np.testing.assert_allclose(data.site_xmat[sid].reshape(3, 3), expected[:3, :3], atol=1e-7)
            position_jacobian = np.zeros((3, self.model.nv))
            rotation_jacobian = np.zeros_like(position_jacobian)
            mujoco.mj_jacSite(self.model, data, position_jacobian, rotation_jacobian, sid)
            velocity_columns = [
                self.model.jnt_dofadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)]
                for name in ("J1", "J2", "J3", "J4")
            ]
            np.testing.assert_allclose(
                self.kinematics.tcp_jacobian(q), position_jacobian[:, velocity_columns], atol=1e-7
            )

    def test_stationary_imu_keeps_gravity_and_uses_mounting_frame(self):
        for q in ([0., 0., 0., 0.], [.1, -.1, .1, -.1]):
            data = self.set_pose(self.model, q)
            site = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "tip_imu")
            rotation = data.site_xmat[site].reshape(3, 3)
            aid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SENSOR, "tip_accel")
            gid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SENSOR, "tip_gyro")
            actual = data.sensordata[self.model.sensor_adr[aid]:self.model.sensor_adr[aid] + 3]
            gyro = data.sensordata[self.model.sensor_adr[gid]:self.model.sensor_adr[gid] + 3]
            np.testing.assert_allclose(actual, rotation.T @ -self.model.opt.gravity, atol=1e-5)
            np.testing.assert_allclose(gyro, 0., atol=1e-8)

    def test_zero_command_holds_still_through_physics_steps(self):
        data = self.set_pose(self.model, np.zeros(4))
        for _ in range(250):
            mujoco.mj_step(self.model, data)
        np.testing.assert_allclose(data.qpos, 0., atol=1e-5)
        np.testing.assert_allclose(data.qvel, 0., atol=1e-4)

    def test_rendered_aruco_corners_are_not_mirrored(self):
        manifest = self.manifest
        camera = manifest["camera"]
        data = self.set_pose(self.model, [0., 0., 0., 0.])
        with mujoco.Renderer(self.model, camera["height"], camera["width"]) as renderer:
            renderer.update_scene(data, camera=camera["name"])
            bgr = cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2BGR)
        detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
        corners, ids, _ = detector.detectMarkers(bgr)
        self.assertIsNotNone(ids, "No fiducials detected in the real renderer output")
        observed = {int(i): c.reshape(4, 2) for i, c in zip(ids.ravel(), corners)}
        self.assertEqual(set(observed), {0, 1, 2, 3, 4}, "Default view must show the base and all four link tags")
        camera_from_world = np.linalg.inv(np.array(camera["world_from_camera_cv"]))
        for marker in manifest["markers"]:
            bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, marker["body"])
            body = np.eye(4)
            body[:3, :3] = data.xmat[bid].reshape(3, 3)
            body[:3, 3] = data.xpos[bid]
            pose = camera_from_world @ body @ np.array(marker["T_body_marker"])
            points = np.array(marker["corners_marker_m"])
            xyz = points @ pose[:3, :3].T + pose[:3, 3]
            projected = xyz @ np.array(camera["K"]).T
            projected = projected[:, :2] / projected[:, 2:]
            np.testing.assert_allclose(observed[marker["id"]], projected, atol=3.)

    def test_occlusion_does_not_claim_unobserved_distal_joints_are_tracked(self):
        camera = self.manifest["camera"]
        data = self.set_pose(self.model, np.zeros(4))
        with mujoco.Renderer(self.model, camera["height"], camera["width"]) as renderer:
            renderer.update_scene(data, camera=camera["name"])
            bgr = cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2BGR)
        estimator = PoseEstimator(self.manifest, use_imu=False)
        detected = estimator.detect_markers(bgr)
        self.assertEqual(set(detected), {0, 1, 2, 3, 4})
        tracked = estimator.update(bgr, timestamp_s=0.)
        self.assertEqual(tracked["status"], "tracked")
        self.assertEqual(tracked["obs_rank"], 4)
        np.testing.assert_allclose(tracked["q_rad"], 0., atol=np.deg2rad(3.))

        partial_image = bgr.copy()
        for marker_id in (3, 4):
            x, y, w, h = cv2.boundingRect(detected[marker_id].astype(np.float32))
            partial_image[max(y - 4, 0):y + h + 4, max(x - 4, 0):x + w + 4] = 0
        partial = estimator.update(partial_image, timestamp_s=1. / 30)
        self.assertEqual(set(partial["observed_ids"]), {0, 1, 2})
        self.assertEqual(partial["status"], "predicted")
        self.assertLess(partial["obs_rank"], 4)
        self.assertTrue(any("partial_observable" in note for note in partial["notes"]))

        lost = estimator.update(np.zeros_like(bgr), timestamp_s=2. / 30)
        self.assertEqual(lost["status"], "predicted")
        self.assertEqual(lost["observed_ids"], [])
        self.assertIsNone(lost["pixel_rmse"])

    def test_partial_visibility_preserves_distal_motion_prediction(self):
        camera = self.manifest["camera"]
        partial_estimator = PoseEstimator(self.manifest, use_imu=False)
        black_estimator = PoseEstimator(self.manifest, use_imu=False)
        with mujoco.Renderer(self.model, camera["height"], camera["width"]) as renderer:
            for step in range(3):
                data = self.set_pose(self.model, [0., 0., .04 * step, -.02 * step])
                renderer.update_scene(data, camera=camera["name"])
                image = cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2BGR)
                before = partial_estimator.update(image, timestamp_s=.05 * step)
                baseline = black_estimator.update(image, timestamp_s=.05 * step)
                self.assertEqual(before["status"], "tracked")
                self.assertEqual(baseline["status"], "tracked")
        self.assertGreater(np.max(np.abs(before["qdot_rad_s"][2:])), .1)
        partial_image = image.copy()
        detected = partial_estimator.detect_markers(image)
        for marker_id in (3, 4):
            x, y, w, h = cv2.boundingRect(detected[marker_id].astype(np.float32))
            partial_image[max(y - 4, 0):y + h + 4, max(x - 4, 0):x + w + 4] = 0
        partial = partial_estimator.update(partial_image, timestamp_s=.15)
        black = black_estimator.update(np.zeros_like(image), timestamp_s=.15)
        self.assertEqual(set(partial["observed_ids"]), {0, 1, 2})
        self.assertEqual(partial["status"], "predicted")
        np.testing.assert_allclose(partial["q_rad"][2:], black["q_rad"][2:], atol=1e-6)
        np.testing.assert_allclose(partial["qdot_rad_s"][2:], black["qdot_rad_s"][2:], atol=1e-5)


if __name__ == "__main__":
    unittest.main()
