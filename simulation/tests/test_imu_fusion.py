"""4-IMU fusion behavior tests (real renders + real MuJoCo sensor channels).

Covers the closed-loop contract without ever touching mock echoes or source
text:
  * stacked sensor-frame gyro equations (Pinocchio body angular Jacobians)
    separate the PARALLEL flexion axes J1/J3/J4 -- impossible for a single
    tip IMU, whose gyro rows for parallel axes are identical;
  * per-sensor packet admission: a missing sensor, a stale packet, a
    future/out-of-order stamp each exclude exactly that channel and are
    reported (``notes`` + ``imu_sensors``), never silently filled;
  * losing vision keeps the honest ``predicted`` status while the fused gyro
    propagation follows the true motion, and vision recovery relocks to
    ``tracked``;
  * the quasi-static accel gate is per sensor: fast rotation gates every
    accelerometer out while the gyro fusion keeps working.

Fixture truth (qpos/qvel) is only used to DRIVE the plant state so the real
MuJoCo gyro/accel sensors produce physical readings; the estimator and the
packet path never see it.  Packets are built with the runner's own
``noisy_imu_packets`` on real ``data.sensordata`` channels.
"""
import tempfile
import unittest

import cv2
import mujoco
import numpy as np

from finger_sim.estimation import PoseEstimator
from finger_sim.model import build_model
from finger_sim.run import imu_sensor_channels, manifest_imus, noisy_imu_packets


class ImuFusionBehavior(unittest.TestCase):
    SEED = 20261026

    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(prefix="finger-imu-fusion-")
        cls.manifest = build_model(cls.temp.name)
        cls.model = mujoco.MjModel.from_xml_path(cls.manifest["mjcf_path"])
        cls.data = mujoco.MjData(cls.model)
        mujoco.mj_forward(cls.model, cls.data)
        cls.imus = manifest_imus(cls.manifest)
        cls.channels = imu_sensor_channels(cls.model, cls.imus)
        cls.camera = cls.manifest["camera"]
        cls.rng = np.random.default_rng(cls.SEED)
        renderer = mujoco.Renderer(cls.model, cls.camera["height"],
                                   cls.camera["width"])
        cls.addClassCleanup(renderer.close)
        cls.renderer = renderer

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    # -- fixture helpers (plant driving only; never estimator inputs) ---- #
    @classmethod
    def place(cls, q_rad, qdot_rad_s):
        """Set the plant state so the real velocity/accel sensors read it."""
        for i, joint in enumerate(cls.manifest["joints"]):
            jid = mujoco.mj_name2id(cls.model, mujoco.mjtObj.mjOBJ_JOINT,
                                    str(joint["name"]))
            cls.data.qpos[cls.model.jnt_qposadr[jid]] = q_rad[i]
            cls.data.qvel[cls.model.jnt_dofadr[jid]] = qdot_rad_s[i]
        mujoco.mj_forward(cls.model, cls.data)

    @classmethod
    def render(cls):
        cls.renderer.update_scene(cls.data, camera=cls.camera["name"])
        return cv2.cvtColor(cls.renderer.render(), cv2.COLOR_RGB2BGR)

    @classmethod
    def packets(cls, t_s):
        """The runner's real measurement path: sensordata + seeded noise."""
        return noisy_imu_packets(cls.data, cls.imus, cls.channels,
                                 cls.rng, t_s)

    @classmethod
    def track_at(cls, estimator, q_rad, t0=0.0):
        """Vision-lock the estimator at ``q_rad``; returns the first result."""
        cls.place(q_rad, np.zeros(4))
        result = estimator.update(cls.render(), cls.packets(t0), t0)
        return result

    # -- 1) stacked equations separate the parallel axes ----------------- #
    def test_stacked_gyro_separates_parallel_flexion_axes(self):
        q0 = np.deg2rad([6.0, -3.0, 8.0, 9.0])
        qdot_true = np.array([0.40, -0.22, 0.55, -0.34])  # J1/J3 same axis
        dt = 1.0 / 30.0

        fused = PoseEstimator(self.manifest, use_imu=True)
        first = self.track_at(fused, q0)
        self.assertEqual(first["status"], "tracked")

        self.place(q0, qdot_true)
        # Gyro-only frames converge to the stacked least-squares solution.
        result = None
        for k in range(1, 26):
            result = fused.update(None, self.packets(k * dt), k * dt)
            self.assertEqual(result["status"], "predicted")
        qdot_est = np.asarray(result["qdot_rad_s"], dtype=float)
        # Every component recovered INDIVIDUALLY: this is the separation a
        # single tip IMU cannot deliver for the parallel J1/J3/J4 axes.
        np.testing.assert_allclose(qdot_est, qdot_true, atol=0.05)

        # Control: the same motion through ONLY the tip IMU (the historical
        # single-sensor configuration) leaves the parallel components badly
        # split -- the fused error on J1/J3 must be far smaller.
        tip_only = PoseEstimator(self.manifest, use_imu=True)
        self.track_at(tip_only, q0, t0=100.0)
        for k in range(1, 26):
            tip_result = tip_only.update(
                None, {"imu_j4": self.packets(100.0 + k * dt)["imu_j4"]},
                100.0 + k * dt)
        tip_est = np.asarray(tip_result["qdot_rad_s"], dtype=float)
        fused_err = float(np.linalg.norm(qdot_est[[0, 2]] - qdot_true[[0, 2]]))
        tip_err = float(np.linalg.norm(tip_est[[0, 2]] - qdot_true[[0, 2]]))
        self.assertLess(fused_err, 0.05)
        self.assertGreater(tip_err, 3.0 * fused_err)

    # -- 2) missing channel degrades gracefully and is reported ---------- #
    def test_missing_channel_degrades_and_is_reported(self):
        q0 = np.deg2rad([5.0, -2.0, 6.0, 7.0])
        qdot_true = np.array([0.0, 0.5, 0.0, 0.0])  # J2 only
        dt = 1.0 / 30.0

        estimator = PoseEstimator(self.manifest, use_imu=True)
        self.assertEqual(self.track_at(estimator, q0)["status"], "tracked")

        self.place(q0, qdot_true)
        result = None
        for k in range(1, 26):
            packets = self.packets(k * dt)
            packets.pop("imu_j2")  # this channel died
            result = estimator.update(None, packets, k * dt)
            self.assertEqual(result["status"], "predicted")
        self.assertIn("imu_missing:imu_j2", result["notes"])
        self.assertEqual(result["imu_sensors"]["imu_j2"]["excluded"], "missing")
        self.assertFalse(result["imu_sensors"]["imu_j2"]["gyro_used"])
        self.assertEqual(result["n_imu_gyro_used"], 3)
        # J2 stays observable through the link3/link4 sensors: degraded, not
        # fabricated.
        np.testing.assert_allclose(np.asarray(result["qdot_rad_s"]),
                                   qdot_true, atol=0.05)

    # -- 3) stale / future / replayed packets are excluded ---------------- #
    def test_stale_future_and_replayed_packets_are_excluded(self):
        q0 = np.deg2rad([4.0, 2.0, 5.0, 6.0])
        dt = 1.0 / 30.0
        estimator = PoseEstimator(self.manifest, use_imu=True)
        self.assertEqual(self.track_at(estimator, q0)["status"], "tracked")
        self.place(q0, np.zeros(4))

        # Clean sample: all four channels admitted.
        t1 = dt
        result = estimator.update(None, self.packets(t1), t1)
        self.assertEqual(result["n_imu_gyro_used"], 4)

        # Replayed sample: the SAME stamps arrive again at a later simulation
        # time.  Old enough to be fresh, but not newer than the last accepted
        # stamp of any sensor: all four are rejected, none pollutes state.
        t2 = 2 * dt
        replay = self.packets(t1)
        result = estimator.update(None, replay, t2)
        rejected = [n for n in result["notes"]
                    if n.startswith("imu_out_of_order:")]
        self.assertEqual(len(rejected), 4, result["notes"])
        for diag in result["imu_sensors"].values():
            self.assertEqual(diag["excluded"], "out_of_order")
        self.assertEqual(result["n_imu_gyro_used"], 0)

        # Fresh stamps are admitted again: the rejection was per packet,
        # nothing was latched or fabricated in between.
        t3 = 3 * dt
        result = estimator.update(None, self.packets(t3), t3)
        self.assertEqual(result["n_imu_gyro_used"], 4)
        for diag in result["imu_sensors"].values():
            self.assertIsNone(diag["excluded"])

        # Stale: imu_j3's stamp is far behind the simulation sample time.
        t4 = 4 * dt
        packets = self.packets(t4)
        packets["imu_j3"]["timestamp_s"] = t4 - 0.5
        result = estimator.update(None, packets, t4)
        self.assertTrue(any(n.startswith("imu_stale:imu_j3")
                            for n in result["notes"]), result["notes"])
        self.assertEqual(result["imu_sensors"]["imu_j3"]["excluded"], "stale")
        self.assertEqual(result["n_imu_gyro_used"], 3)

        # Future stamp: a packet from "after now" is a wrong packet.
        t5 = 5 * dt
        packets = self.packets(t5)
        packets["imu_j4"]["timestamp_s"] = t5 + 0.01
        result = estimator.update(None, packets, t5)
        self.assertTrue(any(n.startswith("imu_out_of_order:imu_j4")
                            for n in result["notes"]), result["notes"])
        self.assertEqual(result["imu_sensors"]["imu_j4"]["excluded"],
                         "future_stamp")
        self.assertEqual(result["n_imu_gyro_used"], 3)

    # -- 4) vision dropout predicts, recovery relocks --------------------- #
    def test_vision_dropout_predicts_and_recovers(self):
        q_a = np.deg2rad([5.0, -2.0, 6.0, 8.0])
        q_b = q_a + np.deg2rad([4.0, 0.0, 5.0, 0.0])
        blackout_s = 0.5
        dt = 1.0 / 30.0
        n_frames = int(round(blackout_s / dt))

        estimator = PoseEstimator(self.manifest, use_imu=True)
        self.assertEqual(self.track_at(estimator, q_a)["status"], "tracked")

        qdot_true = (q_b - q_a) / blackout_s
        black = np.zeros_like(self.render())
        statuses, q_est = [], None
        for k in range(1, n_frames + 1):
            t = k * dt
            self.place(q_a + (q_b - q_a) * (t / blackout_s), qdot_true)
            # Full-frame dropout: the estimator sees black pixels only.
            result = estimator.update(black, self.packets(t), t)
            self.assertEqual(result["status"], "predicted")
            statuses.append(result["status"])
            q_est = np.asarray(result["q_rad"], dtype=float)
        self.assertNotIn("tracked", statuses)
        self.assertGreater(float(np.max(np.abs(q_est - q_a))),
                           0.5 * float(np.max(np.abs(q_b - q_a))))
        np.testing.assert_allclose(q_est, q_b, atol=np.deg2rad(2.5))

        # Vision returns: relock to tracked at the true pose.
        self.place(q_b, np.zeros(4))
        result = estimator.update(self.render(), self.packets(3.0), 3.0)
        self.assertEqual(result["status"], "tracked")
        np.testing.assert_allclose(np.asarray(result["q_rad"], dtype=float),
                                   q_b, atol=np.deg2rad(3.0))

    # -- 5) per-sensor accel gate under fast rotation ---------------------- #
    def test_fast_rotation_gates_every_accel_but_keeps_gyro_fusion(self):
        q0 = np.deg2rad([6.0, -2.0, 7.0, 8.0])
        dt = 1.0 / 30.0
        estimator = PoseEstimator(self.manifest, use_imu=True)
        self.assertEqual(self.track_at(estimator, q0)["status"], "tracked")

        self.place(q0, np.array([1.5, 0.0, 1.5, 0.0]))
        result = None
        for k in range(1, 6):
            result = estimator.update(None, self.packets(k * dt), k * dt)
        self.assertFalse(result["gravity_gate"])
        for name, diag in result["imu_sensors"].items():
            self.assertFalse(diag["accel_gated_in"], name)
            self.assertTrue(diag["gyro_used"], name)
        qdot_est = np.asarray(result["qdot_rad_s"], dtype=float)
        # Gyro fusion is unaffected by the accel gate.
        self.assertGreater(abs(qdot_est[0]), 0.5)
        self.assertGreater(abs(qdot_est[2]), 0.5)
        self.assertLess(abs(qdot_est[1]), 0.2)

    # -- 6) absent packet dict degrades honestly --------------------------- #
    def test_absent_packet_dict_reports_and_survives(self):
        q0 = np.deg2rad([3.0, 1.0, 4.0, 5.0])
        estimator = PoseEstimator(self.manifest, use_imu=True)
        self.assertEqual(self.track_at(estimator, q0)["status"], "tracked")
        self.place(q0, np.zeros(4))
        result = estimator.update(None, None, 1.0 / 30.0)
        self.assertIn("imu_packets_absent", result["notes"])
        self.assertEqual(result["n_imu_gyro_used"], 0)
        for diag in result["imu_sensors"].values():
            self.assertEqual(diag["excluded"], "no_packet")
        self.assertEqual(result["status"], "predicted")
        # An unknown packet name is a caller error and is reported, never
        # silently consumed.
        result = estimator.update(
            None, {"imu_jx": {"gyro_sensor_rad_s": np.zeros(3),
                              "accel_sensor_m_s2": np.zeros(3),
                              "timestamp_s": 0.1}},
            2.0 / 30.0)
        self.assertIn("imu_unknown_packet:imu_jx", result["notes"])


if __name__ == "__main__":
    unittest.main()
