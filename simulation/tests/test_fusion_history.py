"""FixedLagFusion: delayed vision + chronological IMU replay in the real JointEkf.

Behavioral coverage against the real filter (no mocks, no second algorithm):
  * delayed and chronological delivery of the SAME measurement script produce
    bitwise-identical fused state, covariance and EKF diagnostic counters --
    replay must neither change results nor double-count updates;
  * a visual frame landing exactly on an IMU timestamp replays AFTER that IMU
    batch (canonical IMU-before-vision order), also bitwise identical;
  * missing, repeated, too-old and future frames never touch the state and
    are reported with explicit reasons, while the filter keeps tracking;
  * nonfinite/ill-formed measurements, covariances, ranks, ids and timestamps
    are rejected before the EKF is touched;
  * the IMU stream demands finite, nondecreasing host timestamps and drops
    invalid/unknown packets before they reach the EKF;
  * over a long stream the retained history, snapshots and per-replay span
    stay bounded while the real EKF keeps tracking the true trajectory.

Fixture truth drives only the scripted measurements; the fusion path never
sees ground truth as an input.
"""
import tempfile
import unittest
from collections import deque
from pathlib import Path

import numpy as np

from finger_sim.ekf import ImuAssignment, JointEkf
from finger_sim.host.fusion_history import FixedLagFusion
from finger_sim.kinematics import Kinematics
from finger_sim.model import build_model


class FusionHistoryBehavior(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(prefix="finger-fusion-history-")
        cls.manifest = build_model(Path(cls.temp.name))
        cls.kin = Kinematics(cls.manifest)
        cls.assignments = []
        for imu in cls.manifest["imus"]:
            T = np.asarray(imu["T_body_sensor"], dtype=float).reshape(4, 4)
            cls.assignments.append(ImuAssignment(
                imu["name"], imu["body"], T[:3, :3]))
        cls.gravity = np.asarray(
            cls.manifest["reference_dynamics"]["gravity_m_s2"], dtype=float)
        cls.q0 = np.radians([4.0, -3.0, 5.0, -2.0])
        cls.AMP = np.radians([3.0, 2.0, 4.0, 2.5])
        cls.FREQ = 0.4
        cls.PHASE = np.arange(4) * 0.7

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    # -- scripted truth (drives measurements only) ---------------------- #
    @classmethod
    def _trajectory(cls, t):
        fade = min(1.0, t / 0.6)
        phase = 2.0 * np.pi * cls.FREQ * t + cls.PHASE
        q = cls.q0 + fade * cls.AMP * np.sin(phase)
        qdot = cls.AMP * (2.0 * np.pi * cls.FREQ * np.cos(phase)) * fade
        return q, qdot

    @classmethod
    def _gyro_packets(cls, q, qdot, noise, rng, quasi_static):
        packets = []
        for a in cls.assignments:
            Jw = np.asarray(cls.kin.angular_jacobian(q, a.body), dtype=float)
            R_wb = np.asarray(cls.kin.body_pose(q, a.body)[:3, :3], dtype=float)
            gyro = a.R_bs.T @ R_wb.T @ Jw @ qdot
            if noise:
                gyro = gyro + rng.normal(0.0, noise, 3)
            gate = None
            if quasi_static:
                gate = a.R_bs.T @ (R_wb.T @ (-cls.gravity))
            packets.append({"name": a.name, "gyro": gyro, "gate": gate})
        return packets

    @classmethod
    def build_script(cls, t_end=4.0, dt_imu=0.1, seed=11):
        """One concrete measurement script shared by every delivery schedule."""
        rng = np.random.default_rng(seed)
        n_imu = int(round(t_end / dt_imu))
        imu = []
        for k in range(1, n_imu + 1):
            t = round(k * dt_imu, 6)
            q, qdot = cls._trajectory(t)
            imu.append({"t": t, "packets": cls._gyro_packets(
                q, qdot, 0.002, rng, quasi_static=(t <= 0.5))})
        vision = []
        k = 0
        while True:
            t = round(0.3 + 0.7 * k, 6)
            if t >= t_end - 0.1:
                break
            q, _ = cls._trajectory(t)
            z = q + rng.normal(0.0, 0.004, 4)
            if k == 3:
                # one partially observable solve: two joints occluded, the
                # solver reports large variances in the unobserved directions
                cov = np.diag([4e-4, 4e-4, 4.0, 4.0])
                rank = 2
            else:
                scale = rng.uniform(0.015, 0.03)
                cov = np.eye(4) * scale ** 2
                rank = 4
            vision.append({"t": t, "q": z, "cov": cov, "rank": rank,
                           "id": f"frame-{k}"})
            k += 1
        return {"imu": imu, "vision": vision}

    @classmethod
    def deliver(cls, script, history_s, delay_s=0.0):
        """Feed the script through FixedLagFusion, holding each visual frame
        back by ``delay_s`` of stream time before insertion."""
        ekf = JointEkf(cls.manifest, cls.assignments)
        fusion = FixedLagFusion(ekf, timestamp_s=0.0, history_s=history_s)
        pending = deque(sorted(script["vision"], key=lambda v: v["t"]))
        accepted = {}
        for batch in script["imu"]:
            fusion.push_imu(batch["t"], batch["packets"])
            horizon = fusion.now_s - delay_s
            while pending and pending[0]["t"] <= horizon + 1e-9:
                v = pending.popleft()
                accepted[v["id"]] = fusion.push_vision(
                    v["t"], v["q"], v["cov"], v["rank"], v["id"])
        while pending and pending[0]["t"] <= fusion.now_s + 1e-9:
            v = pending.popleft()
            accepted[v["id"]] = fusion.push_vision(
                v["t"], v["q"], v["cov"], v["rank"], v["id"])
        return fusion, accepted

    # -- 1) delayed == chronological, bitwise --------------------------- #
    def test_delayed_delivery_reproduces_chronological_filter_bitwise(self):
        script = self.build_script()
        ref, ref_acc = self.deliver(script, history_s=8.0, delay_s=0.0)
        self.assertEqual(set(ref_acc), {v["id"] for v in script["vision"]})
        self.assertTrue(all(ref_acc.values()))
        for history_s, delay_s in ((8.0, 0.9), (1.2, 0.35)):
            with self.subTest(history_s=history_s, delay_s=delay_s):
                fusion, acc = self.deliver(script, history_s=history_s,
                                           delay_s=delay_s)
                # same event set, same per-frame EKF verdicts
                self.assertEqual(acc, ref_acc)
                # identical fused state, covariance and counters: replay must
                # neither perturb results nor double-count diagnostics
                np.testing.assert_array_equal(fusion.ekf.x, ref.ekf.x,
                                              err_msg="fused state diverged")
                np.testing.assert_array_equal(fusion.ekf.P, ref.ekf.P,
                                              err_msg="covariance diverged")
                self.assertEqual(fusion.ekf.counts, ref.ekf.counts)
                self.assertEqual(fusion.ekf.diagnostics(), ref.ekf.diagnostics())
                diag = fusion.diagnostics()
                self.assertEqual(diag["rejected"], {})
                self.assertGreater(diag["replays"], 0)

    def test_delayed_first_frame_at_initial_time_replays_without_a_snapshot(self):
        reference = FixedLagFusion(JointEkf(self.manifest, self.assignments), 0.)
        delayed = FixedLagFusion(JointEkf(self.manifest, self.assignments), 0.)
        covariance = np.eye(4)*.0004
        reference.push_vision(0., self.q0, covariance, 4, "initial")
        packets = self._gyro_packets(*self._trajectory(.1), 0., None, False)
        reference.push_imu(.1, packets)
        delayed.push_imu(.1, packets)
        self.assertTrue(delayed.push_vision(0., self.q0, covariance, 4, "initial"))
        np.testing.assert_array_equal(delayed.ekf.x, reference.ekf.x)
        np.testing.assert_array_equal(delayed.ekf.P, reference.ekf.P)

    # -- 2) identical timestamps: IMU first ----------------------------- #
    def test_vision_at_imu_timestamp_replays_after_that_imu_batch(self):
        # frames at 1.0 / 2.4 / 3.8 share timestamps with IMU batches
        script = self.build_script()
        colliding = [v["id"] for v in script["vision"]
                     if any(v["t"] == b["t"] for b in script["imu"])]
        self.assertGreaterEqual(len(colliding), 3)
        ref, ref_acc = self.deliver(script, history_s=8.0, delay_s=0.0)
        fusion, acc = self.deliver(script, history_s=8.0, delay_s=0.9)
        self.assertEqual(acc, ref_acc)
        np.testing.assert_array_equal(fusion.ekf.x, ref.ekf.x)
        np.testing.assert_array_equal(fusion.ekf.P, ref.ekf.P)
        self.assertEqual(fusion.ekf.counts, ref.ekf.counts)
        self.assertEqual(fusion.diagnostics()["rejected"], {})

    # -- 3) missing frames degrade without corruption ------------------- #
    def test_missing_frames_do_not_corrupt_tracking(self):
        script = self.build_script()
        dropped = {"frame-1", "frame-4", "frame-6"}
        reduced = {"imu": script["imu"],
                   "vision": [v for v in script["vision"]
                              if v["id"] not in dropped]}
        fusion, acc = self.deliver(reduced, history_s=8.0, delay_s=0.4)
        self.assertEqual(set(acc), {v["id"] for v in reduced["vision"]})
        ekf = fusion.ekf
        self.assertTrue(np.all(np.isfinite(ekf.x)))
        self.assertTrue(np.all(np.isfinite(ekf.P)))
        self.assertTrue(np.all(ekf.q >= ekf.q_lo) and np.all(ekf.q <= ekf.q_hi))
        q_true, _ = self._trajectory(fusion.now_s)
        np.testing.assert_allclose(ekf.q, q_true, atol=np.deg2rad(2.0),
                                   err_msg="missing frames broke tracking")

    # -- 4) repeated / future / too-old frames are inert ---------------- #
    def test_duplicate_future_and_too_old_frames_are_inert(self):
        script = self.build_script()
        fusion, _ = self.deliver(script, history_s=8.0, delay_s=0.0)
        ekf = fusion.ekf
        self.assertIsInstance(ekf, JointEkf)

        def frozen():
            return ekf.x.copy(), ekf.P.copy(), dict(ekf.counts)

        x0, P0, counts0 = frozen()

        v = script["vision"][1]
        self.assertFalse(fusion.push_vision(v["t"], v["q"], v["cov"],
                                            v["rank"], v["id"]))
        diag = fusion.diagnostics()
        self.assertEqual(diag["rejected"].get("vision_duplicate_id"), 1)

        self.assertFalse(fusion.push_vision(fusion.now_s + 0.5,
                                            script["vision"][0]["q"],
                                            script["vision"][0]["cov"], 4,
                                            "frame-future"))
        self.assertEqual(fusion.diagnostics()["rejected"]
                         .get("vision_future_timestamp"), 1)

        # tiny window so the base discards the early part of the stream
        tight, _ = self.deliver(script, history_s=0.8, delay_s=0.0)
        base_t = tight.diagnostics()["base_time_s"]
        xt, Pt = tight.ekf.x.copy(), tight.ekf.P.copy()
        self.assertFalse(tight.push_vision(base_t - 1.0,
                                           script["vision"][0]["q"],
                                           script["vision"][0]["cov"], 4,
                                           "frame-ancient"))
        self.assertFalse(tight.push_vision(base_t,
                                           script["vision"][0]["q"],
                                           script["vision"][0]["cov"], 4,
                                           "frame-at-base"))
        tight_diag = tight.diagnostics()
        self.assertEqual(tight_diag["rejected"].get("vision_too_old"), 2)
        np.testing.assert_array_equal(tight.ekf.x, xt)
        np.testing.assert_array_equal(tight.ekf.P, Pt)

        # rejected pushes left the live filter bitwise untouched, and a fresh
        # on-time measurement is still accepted
        self.assertFalse(fusion.push_vision(fusion.now_s, v["q"], v["cov"],
                                            v["rank"], v["id"]))
        np.testing.assert_array_equal(ekf.x, x0)
        np.testing.assert_array_equal(ekf.P, P0)
        self.assertEqual(ekf.counts, counts0)
        q_now, _ = self._trajectory(fusion.now_s)
        self.assertTrue(fusion.push_vision(
            fusion.now_s, q_now + 0.001, np.eye(4) * 0.02 ** 2, 4, "frame-new"))
        self.assertFalse(np.array_equal(ekf.x, x0))

    # -- 5) invalid measurements never reach the filter ----------------- #
    def test_invalid_measurement_data_is_rejected_before_the_filter(self):
        ekf = JointEkf(self.manifest, self.assignments)
        fusion = FixedLagFusion(ekf, timestamp_s=0.0, history_s=8.0)
        fusion.push_imu(0.1, self._gyro_packets(*self._trajectory(0.1),
                                                0.0, None, False))
        x0, P0, counts0 = ekf.x.copy(), ekf.P.copy(), dict(ekf.counts)
        good_q = self.q0.copy()
        good_cov = np.eye(4) * 0.02 ** 2
        asymmetric = good_cov.copy()
        asymmetric[0, 1] = .001
        cases = [
            ("vision_invalid_measurement", float("nan"), good_cov, 4, "bad-q"),
            ("vision_invalid_measurement", good_q[:2], good_cov, 4, "short-q"),
            ("vision_invalid_covariance", good_q,
             np.full(4, np.inf), 4, "inf-cov"),
            ("vision_invalid_covariance", good_q,
             np.diag([1e-4, 1e-4, 1e-4, -1e-4]), 4, "neg-cov"),
            ("vision_invalid_covariance", good_q, asymmetric, 4, "asymmetric-cov"),
            ("vision_invalid_covariance", good_q,
             np.ones((2, 4)), 4, "shape-cov"),
            ("vision_invalid_obs_rank", good_q, good_cov, -1, "rank-low"),
            ("vision_invalid_obs_rank", good_q, good_cov, 0, "rank-zero"),
            ("vision_invalid_obs_rank", good_q, good_cov, 5, "rank-high"),
            ("vision_invalid_obs_rank", good_q, good_cov, 2.5, "rank-float"),
            ("vision_invalid_obs_rank", good_q, good_cov, True, "rank-bool"),
            ("vision_invalid_measurement_id", good_q, good_cov, 4, ""),
            ("vision_invalid_timestamp", good_q, good_cov, 4, "ts-nan"),
            ("vision_invalid_timestamp", good_q, good_cov, 4, "ts-text"),
        ]
        for i, (reason, q, cov, rank, mid) in enumerate(cases):
            ts = fusion.now_s if not mid.startswith("ts-") else (
                float("nan") if mid == "ts-nan" else "later")
            before_rejected = fusion.diagnostics()["rejected"].get(reason, 0)
            result = fusion.push_vision(ts, q, cov, rank, mid)
            self.assertFalse(result, f"case {mid} was accepted")
            diag = fusion.diagnostics()
            self.assertEqual(diag["rejected"].get(reason), before_rejected+1,
                             f"case {mid}: reason {diag['rejected']}")
            np.testing.assert_array_equal(ekf.x, x0, f"case {mid} moved x")
            np.testing.assert_array_equal(ekf.P, P0, f"case {mid} moved P")
            self.assertEqual(ekf.counts, counts0, f"case {mid} touched counts")
        # the stream continues normally afterwards
        self.assertTrue(fusion.push_vision(fusion.now_s, good_q, good_cov,
                                           4, "ok-1"))

    # -- 6) IMU stream discipline --------------------------------------- #
    def test_imu_stream_requires_nondecreasing_finite_host_time(self):
        ekf = JointEkf(self.manifest, self.assignments)
        fusion = FixedLagFusion(ekf, timestamp_s=0.0, history_s=8.0)
        fusion.push_imu(0.1, self._gyro_packets(*self._trajectory(0.1),
                                                0.0, None, False))
        x0, P0 = ekf.x.copy(), ekf.P.copy()
        with self.assertRaises(ValueError):
            fusion.push_imu(0.05, [])
        with self.assertRaises(ValueError):
            fusion.push_imu(float("nan"), [])
        np.testing.assert_array_equal(ekf.x, x0)
        np.testing.assert_array_equal(ekf.P, P0)
        # only the backward timestamp is counted; the nonfinite one raises
        # inside timestamp coercion
        self.assertEqual(fusion.diagnostics()["rejected"]
                         .get("imu_nonmonotonic_timestamp"), 1)

        # bad packets are dropped before the EKF sees them
        counts_before_bad = dict(ekf.counts)
        good = self._gyro_packets(*self._trajectory(0.2), 0.0, None, False)
        fusion.push_imu(0.2, [
            {"name": good[0]["name"], "gyro": [float("nan"), 0.0, 0.0]},
            {"name": "imu_ghost", "gyro": [0.0, 0.0, 0.0]},
        ])
        diag = fusion.diagnostics()
        self.assertEqual(diag["rejected"].get("imu_invalid_packet"), 1)
        self.assertEqual(diag["rejected"].get("imu_unknown_sensor"), 1)
        # Invalid packets never become measurements, but their host timestamp
        # still advances prediction exactly like an explicit empty batch.
        self.assertEqual(ekf.counts["gyro_ok"], counts_before_bad["gyro_ok"])
        self.assertEqual(ekf.counts["gyro_rejected"], counts_before_bad["gyro_rejected"])
        self.assertEqual(ekf.counts["predict"], counts_before_bad["predict"] + 1)
        self.assertEqual(fusion.now_s, 0.2)

        fusion.push_imu(0.3, good)
        self.assertEqual(ekf.counts["gyro_ok"],
                         counts_before_bad["gyro_ok"] + len(self.assignments))
        # an empty batch is a valid pure time marker for later replays
        fusion.push_imu(0.35, [])
        self.assertEqual(fusion.now_s, 0.35)

    # -- 7) bounded history over a long stream --------------------------- #
    def test_history_stays_bounded_over_long_stream(self):
        script = self.build_script(t_end=10.0, dt_imu=0.05, seed=5)
        fusion, acc = self.deliver(script, history_s=4.0, delay_s=0.35)
        self.assertEqual(len(acc), len(script["vision"]))
        self.assertTrue(all(acc.values()))
        diag = fusion.diagnostics()
        # occupancy bounded by the window plus one snapshot interval of slack
        self.assertLessEqual(diag["events"]["imu"],
                             4.0 / 0.05 + 12)
        self.assertLessEqual(diag["events"]["vision"],
                             4.0 / 0.7 + 4)
        self.assertLessEqual(diag["snapshots"], 4.0 / 0.25 + 3)
        self.assertLessEqual(diag["retained_s"], 4.0 + 0.25 + 0.25)
        self.assertGreaterEqual(diag["base_time_s"],
                                fusion.now_s - 4.0 - 0.25 - 0.25)
        self.assertEqual(diag["lag_s"], 0.0)
        # retained events all sit strictly after the discarded base time
        self.assertTrue(all(ev["t"] > diag["base_time_s"]
                            for ev in fusion._events))
        # replay work stayed local: bounded span per insertion
        self.assertGreaterEqual(diag["replays"], len(script["vision"]))
        self.assertLessEqual(diag["events_replayed"] / diag["replays"], 25.0)
        # a frame from the discarded region is rejected explicitly
        self.assertFalse(fusion.push_vision(0.3, script["vision"][0]["q"],
                                            script["vision"][0]["cov"], 4,
                                            "frame-long-lost"))
        self.assertEqual(fusion.diagnostics()["rejected"]
                         .get("vision_too_old"), 1)
        # the real filter tracked the whole stream
        ekf = fusion.ekf
        self.assertTrue(np.all(np.isfinite(ekf.x)))
        q_true, _ = self._trajectory(fusion.now_s)
        np.testing.assert_allclose(ekf.q, q_true, atol=np.deg2rad(2.0),
                                   err_msg="long bounded stream lost tracking")


if __name__ == "__main__":
    unittest.main()
