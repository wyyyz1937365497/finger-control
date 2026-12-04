from math import degrees, radians
import json
from pathlib import Path
from types import SimpleNamespace
import unittest

import cv2
import numpy as np
import rclpy
from rclpy.node import Node

from finger_joints.joint_controller import JointController
from finger_joints.pose_controller import PoseController
from finger_joints.single_joint_fusion import CADCalibration

REPO = Path(__file__).resolve().parents[4]
MANIFEST = REPO / "simulation/models/manifest.json"
IMU_MOUNT = REPO / "simulation/imu_mount_cad_20261123.json"


def _project_markers(manifest, q_rad):
    joints = manifest["joints"]
    bodies = ["base"] + [j["body"] for j in joints]
    offsets = [np.asarray(manifest["bodies"][b]["pos_in_parent_m"], float) for b in bodies[1:]]
    axes = [np.asarray(j["axis_direction_cad"], float) for j in joints]
    axes = [a / np.linalg.norm(a) for a in axes]
    world_from_cad = np.asarray(manifest["world_from_cad"], float)
    k = np.asarray(manifest["camera"]["K"], float)
    cam_from_world = np.linalg.inv(np.asarray(manifest["camera"]["world_from_camera_cv"], float))

    rots = [world_from_cad[:3, :3]]
    poss = [world_from_cad[:3, 3]]
    for axis, offset, q in zip(axes, offsets, q_rad):
        r_p, p_p = rots[-1], poss[-1]
        poss.append(p_p + r_p @ offset)
        rots.append(r_p @ cv2.Rodrigues(axis * q)[0])

    corners = {}
    for marker in manifest["markers"]:
        bi = bodies.index(marker["body"])
        t_wm = np.eye(4)
        t_wm[:3, :3] = rots[bi]
        t_wm[:3, 3] = poss[bi]
        t_wm = t_wm @ np.asarray(marker["T_body_marker"], float)
        t_cm = cam_from_world @ t_wm
        rvec = cv2.Rodrigues(t_cm[:3, :3])[0]
        pts = np.asarray(marker["corners_marker_m"], float)
        proj, _ = cv2.projectPoints(pts, rvec, t_cm[:3, 3], k, None)
        corners[int(marker["id"])] = proj.reshape(4, 2)
    return corners


class CADCalibrationAndSimNamespaceTest(unittest.TestCase):
    def setUp(self):
        self.manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))
        self.imu_mount = json.loads(IMU_MOUNT.read_text(encoding="utf-8"))

    def test_cad_calibration_recovers_exact_joint_angles(self):
        cals = [CADCalibration(self.manifest, self.imu_mount, j) for j in range(1, 5)]
        for j, cal in enumerate(cals, 1):
            self.assertEqual(cal.joint, j)
            self.assertEqual(cal.forward_motor_sign, 1)
            self.assertEqual(cal.ids, (j - 1, j))
            self.assertAlmostEqual(np.linalg.norm(cal.axis), 1.0, places=6)
            self.assertAlmostEqual(np.linalg.norm(cal.optical_axis), 1.0, places=6)

        for pose_deg in (
            (0.0, 0.0, 0.0, 0.0),
            (20.0, 10.0, 30.0, 15.0),
            (-25.0, -15.0, -30.0, -20.0),
            (30.0, -12.0, 18.0, -25.0),
        ):
            corners = _project_markers(self.manifest, [radians(v) for v in pose_deg])
            for j, cal in enumerate(cals):
                obs = cal.optical(corners)
                self.assertIsNotNone(obs, f"J{j + 1} optical missing at {pose_deg}")
                angle, sigma = obs
                self.assertGreater(sigma, 0.0)
                self.assertAlmostEqual(degrees(angle), pose_deg[j], delta=0.1)

    def test_sim_motor_prefix_never_touches_real_hardware_endpoints(self):
        rclpy.init(domain_id=192)
        self.addCleanup(rclpy.try_shutdown)
        probe = Node("sim_isolation_probe")
        self.addCleanup(probe.destroy_node)

        cals = [CADCalibration(self.manifest, self.imu_mount, j) for j in range(1, 5)]
        controllers = [
            JointController(cal, (radians(-35.0), radians(35.0)), motor_prefix="/finger/sim")
            for cal in cals
        ]
        for node in controllers:
            self.addCleanup(node.destroy_node)

        pose = PoseController(
            [(-35.0, 35.0), (-20.0, 20.0), (-35.0, 35.0), (-35.0, 35.0)],
            motor_prefix="/finger/sim",
        )
        self.addCleanup(pose.destroy_node)

        for _ in range(5):
            rclpy.spin_once(probe, timeout_sec=0.02)

        for j in range(1, 5):
            self.assertEqual(probe.count_publishers(f"/finger/motor/J{j}"), 0)
            self.assertEqual(probe.count_publishers(f"/finger/sim/motor/J{j}"), 1)
        self.assertEqual(probe.count_publishers("/finger/arm"), 0)
        self.assertEqual(probe.count_publishers("/finger/sim/arm"), 1)
        self.assertEqual(pose.stop_client.srv_name, "/finger/sim/stop")
        self.assertEqual(probe.count_subscribers("/finger/motors/state"), 0)
        self.assertEqual(probe.count_subscribers("/finger/sim/motors/state"), 4)
        self.assertEqual(probe.count_subscribers("/finger/motors/armed"), 0)
        self.assertEqual(probe.count_subscribers("/finger/sim/motors/armed"), 5)
        self.assertEqual(probe.count_subscribers("/finger/motors/fault"), 0)
        self.assertEqual(probe.count_subscribers("/finger/sim/motors/fault"), 5)


if __name__ == "__main__":
    unittest.main()
