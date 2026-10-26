"""Consumer-visible regressions for the single-finger pulse control loop.

Only the public pulse API is exercised — ``PulseScheduler``, ``PulseController``,
``PulseCommand``, ``Observation`` — exactly the way the runtime loop consumes it:
feedback arrives as plain estimate packets at physics rate (the same packet
object is re-passed between camera frames), scheduler deadlines are judged in
the physics clock, and the controller never sees MuJoCo or ground-truth state.
The single real-model test schedules one motor pulse and verifies through real
MuJoCo dynamics that the mapped joint moves under the reference torque and
stops once the pulse expires.  All model builds go to a temporary directory.

Contract names that the spec fixes only loosely live in the constants below so
a vocabulary change is a one-line edit.
"""
import json
import tempfile
import unittest
from pathlib import Path

import mujoco
import numpy as np

from finger_sim.control import (
    Observation,
    PulseCommand,
    PulseController,
    PulseScheduler,
    joint_ranges_rad,
)
from finger_sim.model import build_model

ROOT = Path(__file__).resolve().parents[1]
DT = 0.002            # physics step (scene_config.reference_dynamics.timestep_s)
CAMERA_DT = 1.0 / 30  # real estimator frame interval
CONVERGED_STATE = "converged"
TIMEOUT_STATE = "timeout"
REJECTED_TARGET = ValueError

JOINT_NAMES = ("J1", "J2", "J3", "J4")


def make_observation(q_rad, timestamp_s, status="tracked", camera_calibrated=True, obs_rank=4):
    return Observation(
        q_rad=np.array(q_rad, dtype=float),
        qdot_rad_s=np.zeros(4),
        timestamp_s=float(timestamp_s),
        status=status,
        camera_calibrated=camera_calibrated,
        obs_rank=obs_rank,
    )


class PulseControlContract(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(prefix="finger-pulse-test-")
        cls.manifest = build_model(Path(cls.temp.name))
        cls.model = mujoco.MjModel.from_xml_path(str(cls.manifest["mjcf_path"]))
        cls.scene = json.loads((ROOT / "scene_config.json").read_text())
        cls.pulse_config = cls.scene["pulse_control"]

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    # ----------------------------------------------------------- fixtures
    def controller(self, **overrides):
        config = dict(self.pulse_config)
        config.update(overrides)
        return PulseController(self.manifest, config)

    def frames(self, q_rad, start_s, count, step=CAMERA_DT, **overrides):
        """Distinct fresh estimator packets spaced one camera frame apart."""
        return [make_observation(q_rad, round(start_s + i * step, 9), **overrides)
                for i in range(count)]

    def tick_with(self, controller, packet, start_s, ticks):
        """Re-pass one packet object for ``ticks`` physics steps, runner-style."""
        now = start_s
        if packet is not None and packet.timestamp_s > now:
            now = packet.timestamp_s
        for _ in range(ticks):
            controller.tick(now, packet)
            now = round(now + DT, 9)
        return now

    def feed(self, controller, packets, start_s, ticks_per_frame=15):
        now = start_s
        for packet in packets:
            now = self.tick_with(controller, packet, now, ticks_per_frame)
        return now

    def pulse_when_authorized(self, controller, q_rad, start_s=0.0):
        """Feed up to three distinct fresh packets one tick apart; return the
        active command (or None) at the first tick that authorizes motion."""
        now = start_s
        for _ in range(3):
            packet = make_observation(q_rad, now)
            controller.tick(now, packet)
            now = round(now + DT, 9)
            if controller.scheduler.active is not None:
                return controller.scheduler.active, now
        return None, now

    def test_feedback_gap_cancels_drive_without_another_packet(self):
        controller = self.controller(
            max_pulse_s=.2, max_observation_age_s=.08, settle_s=.02)
        controller.set_target([.15, 0., 0., 0.], 0.)
        command, _ = self.pulse_when_authorized(controller, np.zeros(4))
        self.assertIsNotNone(command)
        controller.tick(.1)
        self.assertIsNone(controller.scheduler.active)
        np.testing.assert_array_equal(controller.scheduler.directions, np.zeros(4))
        for stamp in (.12, .14):
            controller.tick(stamp, make_observation(np.zeros(4), stamp))
            self.assertIsNone(controller.scheduler.active)
        controller.tick(.16, make_observation(np.zeros(4), .16))
        self.assertIsNotNone(controller.scheduler.active)

    def test_goal_cannot_converge_while_drive_or_settling_is_active(self):
        controller = self.controller(
            max_pulse_s=.2, max_observation_age_s=.08, settle_s=.02)
        target = np.array([.15, 0., 0., 0.])
        controller.set_target(target, 0.)
        command, _ = self.pulse_when_authorized(controller, np.zeros(4))
        self.assertIsNotNone(command)
        for stamp in (.02, .04, .06):
            controller.tick(stamp, make_observation(target, stamp))
        self.assertNotEqual(controller.state, CONVERGED_STATE)
        self.assertIsNone(controller.scheduler.active)
        controller.tick(.08, make_observation(target, .08))
        self.assertEqual(controller.state, CONVERGED_STATE)

    # ---------------------------------------------------------- scheduler
    def test_scheduler_expires_at_deadline_in_physics_clock_without_feedback(self):
        scheduler = PulseScheduler(self.pulse_config)
        scheduler.start(PulseCommand(command_id=1, motor=0, direction=1, duration_s=0.010), 0.0)
        np.testing.assert_array_equal(scheduler.directions, [1.0, 0.0, 0.0, 0.0])
        for now in (0.002, 0.004, 0.006, 0.008):
            scheduler.tick(now)
            self.assertIsNotNone(scheduler.active, f"pulse ended early at t={now}")
        scheduler.tick(0.010)  # deadline itself: at most one dt of lateness
        self.assertIsNone(scheduler.active)
        np.testing.assert_array_equal(scheduler.directions, np.zeros(4))
        self.assertAlmostEqual(scheduler.last_stop_s, 0.010)

    def test_scheduler_rejects_start_while_busy_and_never_queues(self):
        scheduler = PulseScheduler(self.pulse_config)
        scheduler.start(PulseCommand(command_id=1, motor=2, direction=-1, duration_s=0.080), 0.0)
        self.assertFalse(
            scheduler.start(PulseCommand(command_id=2, motor=1, direction=1, duration_s=0.010), 0.004),
            "a busy scheduler must reject a second pulse instead of queueing it",
        )
        self.assertEqual(scheduler.active.motor, 2, "the first pulse still owns the output")
        np.testing.assert_array_equal(scheduler.directions, [0.0, 0.0, -1.0, 0.0])
        now = 0.0
        while now < 0.080:
            now = round(now + DT, 9)
            scheduler.tick(now)
        self.assertIsNone(scheduler.active, "no queued follow-up pulse may take over after expiry")
        np.testing.assert_array_equal(scheduler.directions, np.zeros(4))
        self.assertAlmostEqual(scheduler.last_stop_s, 0.080)

    def test_scheduler_stop_cancels_immediately_and_stays_stopped(self):
        scheduler = PulseScheduler(self.pulse_config)
        scheduler.start(PulseCommand(command_id=3, motor=3, direction=-1, duration_s=0.080), 0.0)
        events_after_start = len(scheduler.events)
        self.assertGreater(events_after_start, 0, "starting a pulse must be recorded")
        scheduler.tick(0.004)
        scheduler.stop(0.006, "user_stop")
        self.assertIsNone(scheduler.active)
        np.testing.assert_array_equal(scheduler.directions, np.zeros(4))
        self.assertAlmostEqual(scheduler.last_stop_s, 0.006)
        self.assertGreater(len(scheduler.events), events_after_start, "the cancel must be recorded")
        for now in (0.008, 0.010, 0.012):
            scheduler.tick(now)
            self.assertIsNone(scheduler.active, "stop must not be undone by later ticks")
            np.testing.assert_array_equal(scheduler.directions, np.zeros(4))

    # -------------------------------------------------- feedback gating
    def test_controller_holds_goal_without_feedback_and_never_reports_convergence(self):
        controller = self.controller()
        controller.set_target(np.array([0.030, 0.0, 0.0, 0.0]), 0.0)
        now = 0.0
        for _ in range(100):  # 0.2 s of physics with no estimator packets at all
            controller.tick(now, None)
            now = round(now + DT, 9)
        self.assertIsNone(controller.scheduler.active)
        np.testing.assert_array_equal(controller.scheduler.directions, np.zeros(4))
        self.assertNotEqual(controller.state, CONVERGED_STATE)
        self.assertIsNotNone(controller.target_rad, "the goal must survive a feedback gap")

    def test_invalid_packet_quality_never_authorizes_motion(self):
        cases = [
            {"camera_calibrated": False},
            {"obs_rank": 2},
            {"status": "predicted"},
            {"status": "uninitialized"},
        ]
        for case in cases:
            with self.subTest(**case):
                controller = self.controller()
                controller.set_target(np.array([0.030, 0.0, 0.0, 0.0]), 0.0)
                now = self.feed(controller, self.frames(np.zeros(4), 0.0, 4, **case), 0.0)
                self.assertIsNone(controller.scheduler.active)
                np.testing.assert_array_equal(controller.scheduler.directions, np.zeros(4))
                self.assertNotEqual(controller.state, CONVERGED_STATE)

    def test_any_invalid_observation_cancels_the_active_pulse_immediately(self):
        cases = [
            {"status": "predicted"},
            {"status": "uninitialized"},
            {"camera_calibrated": False},
            {"obs_rank": 3},
        ]
        for case in cases:
            with self.subTest(**case):
                controller = self.controller()
                controller.set_target(np.array([0.030, 0.0, 0.0, 0.0]), 0.0)
                command, now = self.pulse_when_authorized(controller, np.zeros(4))
                self.assertIsNotNone(command, "valid feedback must authorize a pulse first")
                invalid = make_observation(np.zeros(4), round(now + CAMERA_DT, 9), **case)
                now = self.tick_with(controller, invalid, now, 1)
                self.assertIsNone(controller.scheduler.active)
                np.testing.assert_array_equal(controller.scheduler.directions, np.zeros(4))
                self.assertIsNone(controller.error_rad,
                                  "an invalid packet must not leave a stale error vector")

    def test_out_of_order_packet_cancels_even_when_fresh(self):
        controller = self.controller()
        controller.set_target(np.array([0.030, 0.0, 0.0, 0.0]), 0.0)
        command, now = self.pulse_when_authorized(controller, np.zeros(4))
        self.assertIsNotNone(command)
        self.assertGreater(now, 0.0)
        old_but_fresh = make_observation(np.zeros(4), 0.0)  # not newer than what is stored
        now = self.tick_with(controller, old_but_fresh, now, 1)
        self.assertIsNone(controller.scheduler.active, "out-of-order input must cancel the pulse")
        np.testing.assert_array_equal(controller.scheduler.directions, np.zeros(4))

    def test_recovery_after_loss_requires_three_distinct_fresh_frames(self):
        controller = self.controller()
        controller.set_target(np.array([0.030, 0.0, 0.0, 0.0]), 0.0)
        command, now = self.pulse_when_authorized(controller, np.zeros(4))
        self.assertIsNotNone(command)
        stale = make_observation(np.zeros(4), -0.5)  # far beyond max_observation_age_s
        now = self.tick_with(controller, stale, now, 1)
        self.assertIsNone(controller.scheduler.active, "stale input must cancel the pulse at once")
        self.assertIsNone(controller.error_rad, "the stale packet must invalidate the stored error")
        eligible = controller.scheduler.last_stop_s + self.pulse_config["settle_s"]
        # One fresh packet, re-passed far past the settle window: reuse must not
        # be mistaken for new frames.
        first = make_observation(np.zeros(4), eligible)
        now = self.tick_with(controller, first, now, 40)
        self.assertIsNone(
            controller.scheduler.active,
            "reused packets must not be counted as new frames",
        )
        second = make_observation(np.zeros(4), round(now + CAMERA_DT, 9))
        now = self.tick_with(controller, second, now, 15)
        self.assertIsNone(controller.scheduler.active, "two distinct frames are not enough to recover")
        third = make_observation(np.zeros(4), round(now + CAMERA_DT, 9))
        now = self.tick_with(controller, third, now, 1)
        self.assertIsNotNone(
            controller.scheduler.active,
            "the third distinct fresh frame must authorize motion again",
        )
        self.assertEqual(controller.scheduler.active.motor, command.motor)

    # ------------------------------------------------------- goal handling
    def test_controller_commands_largest_error_joint_with_bounded_proportional_pulse(self):
        controller = self.controller()
        target = np.array([0.020, -0.030, 0.080, 0.010])
        controller.set_target(target, 0.0)
        command, now = self.pulse_when_authorized(controller, np.zeros(4))
        self.assertIsNotNone(command, "valid fresh feedback must authorize motion")
        self.assertEqual(command.motor, 2)
        self.assertEqual(command.direction, 1)
        self.assertGreaterEqual(command.duration_s, self.pulse_config["min_pulse_s"])
        self.assertLessEqual(command.duration_s, self.pulse_config["max_pulse_s"])
        self.assertEqual(np.count_nonzero(controller.scheduler.directions), 1,
                         "at most one joint may be driven at a time")
        self.assertEqual(controller.scheduler.directions[2], 1.0)

    def test_pulse_respects_bounds_and_configured_direction_signs(self):
        controller = self.controller(direction_signs=[-1.0, 1.0, 1.0, 1.0])
        target = np.array([0.060, 0.0, 0.0, 0.0])
        controller.set_target(target, 0.0)
        command, _ = self.pulse_when_authorized(controller, np.zeros(4))
        self.assertIsNotNone(command)
        self.assertEqual(command.direction, -1,
                         "electrical direction must follow the configured sign, not raw error")
        self.assertEqual(controller.scheduler.directions[0], -1.0)

    def test_convergence_needs_distinct_in_tolerance_frames_and_corrects_later_drift(self):
        target = np.array([0.008, 0.0, 0.0, 0.0])  # ~0.46 deg, inside the 1 deg tolerance
        controller = self.controller()
        controller.set_target(target, 0.0)
        now = self.feed(controller, self.frames(target, 0.0, 2), 0.0)
        self.assertNotEqual(controller.state, CONVERGED_STATE,
                            "two in-tolerance frames must not converge the goal")
        now = self.feed(controller, self.frames(target, round(now + CAMERA_DT, 9), 1), now)
        self.assertEqual(controller.state, CONVERGED_STATE)
        self.assertIsNone(controller.scheduler.active)
        np.testing.assert_array_equal(controller.scheduler.directions, np.zeros(4))
        drift = self.frames(
            target - np.array([0.030, 0.0, 0.0, 0.0]), round(now + CAMERA_DT, 9), 3
        )
        now = self.feed(controller, drift, now)
        resumed = controller.scheduler.active
        self.assertIsNotNone(resumed, "tracked drift under a held goal must trigger a correction pulse")
        self.assertEqual(resumed.motor, 0)
        self.assertEqual(resumed.direction, 1)

    def test_goal_replacement_cancels_active_pulse_and_honors_settle_before_resuming(self):
        controller = self.controller()
        controller.set_target(np.array([0.030, 0.0, 0.0, 0.0]), 0.0)
        command, now = self.pulse_when_authorized(controller, np.zeros(4))
        self.assertIsNotNone(command)
        replacement = np.array([-0.030, 0.0, 0.0, 0.0])
        controller.set_target(replacement, now)
        self.assertIsNone(
            controller.scheduler.active,
            "a replaced goal must cancel the running pulse instead of queueing it",
        )
        np.testing.assert_array_equal(controller.scheduler.directions, np.zeros(4))
        np.testing.assert_allclose(controller.target_rad, replacement)
        self.assertIsNone(controller.error_rad,
                          "a replaced goal must not keep the previous goal's error vector")
        eligible = controller.scheduler.last_stop_s + self.pulse_config["settle_s"]
        early = self.frames(np.zeros(4), round(eligible - 3 * DT, 9), 3, step=DT)
        now = self.feed(controller, early, now, ticks_per_frame=1)
        self.assertIsNone(
            controller.scheduler.active,
            "measurements stamped inside the settle window must not start a pulse",
        )
        np.testing.assert_allclose(controller.error_rad, replacement,
                                   err_msg="valid post-replacement frames must recompute the error")
        fresh = self.frames(np.zeros(4), round(eligible + CAMERA_DT, 9), 3)
        now = self.feed(controller, fresh, now)
        self.assertTrue(any(
            event["type"] == "start" and event["motor"] == 0
            and event["direction"] == -1 and event["time_s"] >= eligible
            for event in controller.scheduler.events
        ), "fresh post-settle feedback must produce a negative correction")

    def test_stop_latch_clears_goal_and_blocks_motion_until_new_explicit_goal(self):
        controller = self.controller()
        controller.set_target(np.array([0.030, 0.0, 0.0, 0.0]), 0.0)
        command, now = self.pulse_when_authorized(controller, np.zeros(4))
        self.assertIsNotNone(command)
        controller.stop(now)
        self.assertIsNone(controller.scheduler.active)
        np.testing.assert_array_equal(controller.scheduler.directions, np.zeros(4))
        self.assertIsNone(controller.target_rad, "stop must clear the goal, not pause it")
        self.assertIsNone(controller.error_rad)
        self.assertAlmostEqual(controller.scheduler.last_stop_s, now)
        eligible = controller.scheduler.last_stop_s + self.pulse_config["settle_s"]
        later = self.frames(np.zeros(4), round(eligible + CAMERA_DT, 9), 3)
        now = self.feed(controller, later, now)
        self.assertIsNone(
            controller.scheduler.active,
            "the stop latch must hold even with perfect fresh feedback",
        )
        self.assertNotEqual(controller.state, CONVERGED_STATE)
        reenabled_at = now
        controller.set_target(np.array([0.0, 0.020, 0.0, 0.0]), now)
        now = self.feed(controller, self.frames(np.zeros(4), round(now + CAMERA_DT, 9), 3), now)
        self.assertTrue(any(
            event["type"] == "start" and event["motor"] == 1
            and event["direction"] == 1 and event["time_s"] >= reenabled_at
            for event in controller.scheduler.events
        ), "an explicit new goal must re-enable the requested joint")

    def test_goal_timeout_disables_motion_and_is_not_success(self):
        controller = self.controller(goal_timeout_s=0.5)
        controller.set_target(np.array([0.030, 0.0, 0.0, 0.0]), 0.0)
        command, now = self.pulse_when_authorized(controller, np.zeros(4))
        self.assertIsNotNone(command, "motion must be authorized before the timeout")
        packets = self.frames(np.zeros(4), round(now + CAMERA_DT, 9), 20)
        now = self.feed(controller, packets, now)
        self.assertGreater(now, 0.5, "the shortened timeout must actually have been crossed")
        self.assertEqual(controller.state, TIMEOUT_STATE)
        self.assertIsNone(controller.target_rad, "timeout must clear the goal")
        self.assertIsNone(controller.scheduler.active)
        np.testing.assert_array_equal(controller.scheduler.directions, np.zeros(4))
        later = self.frames(np.zeros(4), round(now + CAMERA_DT, 9), 3)
        now = self.feed(controller, later, now)
        self.assertIsNone(controller.scheduler.active, "timeout must keep motion disabled")

    def test_out_of_range_goal_is_rejected_not_clamped(self):
        ranges = joint_ranges_rad(self.manifest)
        controller = self.controller()
        beyond = np.zeros(4)
        beyond[1] = ranges[1][1] + 0.01
        with self.assertRaises(REJECTED_TARGET):
            controller.set_target(beyond, 0.0)
        self.assertIsNone(controller.target_rad,
                          "a rejected goal must not be silently clamped into range")
        now = self.feed(controller, self.frames(np.zeros(4), 0.0, 3), 0.0)
        self.assertIsNone(controller.scheduler.active,
                          "no pulse may follow an out-of-range goal rejection")
        inside = 0.5 * (ranges[:, 0] + ranges[:, 1])
        controller.set_target(inside, 0.0)
        np.testing.assert_allclose(controller.target_rad, inside)

    # -------------------------------------------------- real plant physics
    def test_real_motor_pulse_moves_mapped_joint_and_stops_after_expiry(self):
        model = self.model
        dynamics = self.scene["reference_dynamics"]
        dt = float(dynamics["timestep_s"])
        torque = np.resize(np.asarray(dynamics["drive_torque_Nm"], dtype=float), 4)
        jadr = [model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)]
                for n in JOINT_NAMES]
        vadr = [model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)]
                for n in JOINT_NAMES]
        ctrl_adr = [
            int(model.actuator_ctrladr[
                mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"ACT_{n}")])
            for n in JOINT_NAMES
        ]
        self.assertEqual(model.nu, 4, "the plant must expose the four motor actuators")

        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        q_start = np.array([data.qpos[a] for a in jadr])

        scheduler = PulseScheduler(self.pulse_config)
        scheduler.start(PulseCommand(command_id=1, motor=0, direction=1, duration_s=0.050), 0.0)
        peak_qvel = 0.0
        now = 0.0
        while scheduler.active is not None:
            scheduler.tick(now)
            for channel, adr in enumerate(ctrl_adr):
                data.ctrl[adr] = scheduler.directions[channel] * torque[channel]
            mujoco.mj_step(model, data)
            now = round(now + dt, 9)
            peak_qvel = max(peak_qvel, abs(data.qvel[vadr[0]]))
        np.testing.assert_array_equal(
            scheduler.directions, np.zeros(4),
            "the pulse must expire in the physics clock without any observation",
        )

        q_after_pulse = np.array([data.qpos[a] for a in jadr])
        moved = q_after_pulse - q_start
        self.assertGreater(moved[0], 5e-4, "a real motor pulse must move its joint")
        others = np.delete(moved, 0)
        self.assertLess(
            np.max(np.abs(others)), 0.2 * moved[0] + 1e-6,
            "only the driven joint may move appreciably during the pulse",
        )

        q_settled = None
        while now < 0.30:
            scheduler.tick(now)
            data.ctrl[:] = 0.0
            mujoco.mj_step(model, data)
            now = round(now + dt, 9)
            if q_settled is None and now >= 0.25:
                q_settled = data.qpos[jadr[0]]
        drift = data.qpos[jadr[0]] - q_settled
        self.assertLess(abs(drift), 0.10 * moved[0],
                        "the joint must stop after the pulse instead of coasting")
        self.assertLess(abs(data.qvel[vadr[0]]), 0.05 * peak_qvel + 1e-9)


if __name__ == "__main__":
    unittest.main()
