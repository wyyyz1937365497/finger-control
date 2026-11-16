"""End-to-end motor identification tests: inferred wiring from pixels + gyro only.

Every scrambled channel assignment, electrical polarity, gear anomaly and
camera perturbation lives in the fixture plants below.  The identification
session receives only BGR renders, noisy gyro packets and the nominal
manifest; plant truth (channel->joint routing, channel signs, gears, qpos)
is used exclusively to drive MuJoCo and for independent assertions.  No
decoded-corner fakes and no truth labels reach the inference path.

Owned API under test (finger_sim.motor_mapping):
  MotorIdentificationSession(manifest, full_scene, reference_q_rad)
      observe_imu / observe_image / tick / abort / result / snapshot
      scheduler (PulseScheduler in RAW electrical channel slots), done,
      failed_reason, phase, events, expected_duration_s
  MotorMapping(joint_to_channel, direction_signs)
      route_joint_drives (permutation only), apply_scene (signs on a copy),
      from_profile (schema finger-motor-mapping-1 validation)
"""

import atexit
import copy
import functools
import json
import tempfile
import unittest
from pathlib import Path

import cv2
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from finger_sim.calibration import apply_simulated_mount_errors
from finger_sim.control import Observation, PulseController
from finger_sim.motor_mapping import (
    PROFILE_SCHEMA,
    MotorIdentificationSession,
    MotorMapping,
)
from finger_sim.model import build_model

# --------------------------------------------------------------------------- #
# Fixture plant truth (NEVER passed to the identification session)
# --------------------------------------------------------------------------- #

# Per raw electrical channel: tuple of (joint-actuator index, electrical sign).
# Matches the runner scramble fixture: channel_to_joint=[2,0,3,1],
# channel signs=[-1,1,-1,1].
SCRAMBLE_TARGETS = (((2, -1.0),), ((0, 1.0),), ((3, -1.0),), ((1, 1.0),))
# Truth implied by the scramble, used only for independent assertions.
EXPECTED_JOINT_TO_CHANNEL = (1, 3, 0, 2)
EXPECTED_DIRECTION_SIGNS = (1.0, 1.0, -1.0, -1.0)

IDENTITY_TARGETS = (((0, 1.0),), ((1, 1.0),), ((2, 1.0),), ((3, 1.0),))
# Raw channel 2 drives BOTH parallel flexion joints J3 and J4: the scalar
# gates (0.25 px / 0.06 px margin) alone would accept it; the full-joint
# cross-check must reject it.
COUPLED_J3J4_TARGETS = (((0, 1.0),), ((1, 1.0),), ((2, 1.0), (3, 1.0)), ())
# Raw channels 0 and 3 both drive J1; J4 has no driver at all.
DUPLICATE_TARGETS = (((0, 1.0),), ((1, 1.0),), ((2, 1.0),), ((0, 1.0),))

# Documented session defaults; the runner may override via the scene block.
MOTOR_IDENT_DEFAULTS = {
    "stationary_s": 0.3,
    "pulse_s": 0.012,
    "pulse_count": 3,
    "settle_s": 0.12,
    "max_excursion_deg": 1.5,
    "min_excitation_deg": 0.3,
    "max_on_time_per_channel_s": 0.10,
    "required_good_frames": 3,
    "max_fit_rmse_px": 0.25,
    "min_candidate_margin_px": 0.06,
}

_ASSETS = tempfile.TemporaryDirectory(prefix="finger-motor-map-test-")
atexit.register(_ASSETS.cleanup)


@functools.lru_cache(maxsize=None)
def shared_manifest():
    return build_model(_ASSETS.name)


@functools.lru_cache(maxsize=None)
def shared_scene():
    path = Path(__file__).resolve().parents[1] / "scene_config.json"
    return json.loads(path.read_text())


def ident_cfg():
    """Effective identification config: documented defaults under runner keys."""
    cfg = dict(MOTOR_IDENT_DEFAULTS)
    cfg.update(shared_scene().get("motor_identification", {}))
    return cfg


class FixturePlant:
    """Hidden electrical wiring: raw channel directions -> MuJoCo actuators.

    Test-only truth injection.  The session sees none of this; it only ever
    supplies its raw-channel scheduler directions to :meth:`apply`.
    """

    def __init__(self, model, channel_targets):
        self.model = model
        self.targets = tuple(
            tuple((int(joint), float(sign)) for joint, sign in channel)
            for channel in channel_targets
        )
        self.torque = np.asarray(
            shared_scene()["reference_dynamics"]["drive_torque_Nm"], dtype=float
        )
        tip = next(m for m in shared_manifest()["imus"] if m["name"] == "imu_j4")
        gyro_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR,
                                    tip["sensor_names"]["gyro"])
        self.gyro_adr = int(model.sensor_adr[gyro_id])
        self.gyro_std = float(tip["gyro_noise_std_rad_s"])

    def tip_packets(self, data, rng, t):
        """Runner-style multi-IMU packet dict (real gyro sensor + noise)."""
        gyro = np.asarray(
            data.sensordata[self.gyro_adr:self.gyro_adr + 3]).copy()
        gyro = gyro + rng.normal(0.0, self.gyro_std, 3)
        return {"imu_j4": {"gyro_sensor_rad_s": gyro,
                           "accel_sensor_m_s2": np.zeros(3),
                           "timestamp_s": float(t)}}

    def apply(self, raw_channel_directions, data):
        ctrl = np.zeros(4)
        for channel, targets in enumerate(self.targets):
            drive = float(raw_channel_directions[channel])
            if drive == 0.0:
                continue
            for joint, sign in targets:
                ctrl[joint] += sign * drive
        data.ctrl[:] = ctrl * self.torque


def run_discovery(
    channel_targets,
    plant_model=None,
    seed=20261026,
    max_sim_s=25.0,
    probe_frame_interval_s=None,
    stop_gyro_in_probe=False,
):
    """Drive a full identification session on real MuJoCo renders + noisy gyro.

    Renders at ~30 Hz (or at ``probe_frame_interval_s`` once probing starts),
    adds scene-level gyro noise, steps the hidden fixture plant from the
    session's raw-channel scheduler directions.  qpos is read only for the
    returned fixture-side measurements; the session never sees it.
    """
    manifest = shared_manifest()
    scene = copy.deepcopy(shared_scene())
    model = mujoco.MjModel.from_xml_path(manifest["mjcf_path"])
    if plant_model is not None:
        plant_model(model, manifest)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    session = MotorIdentificationSession(manifest, scene, np.zeros(4))
    plant = FixturePlant(model, channel_targets)
    camera = manifest["camera"]
    rng = np.random.default_rng(seed)
    peak_deg = np.zeros(4)
    contacts = 0
    probing = False
    next_frame = 1.0 / 30.0
    with mujoco.Renderer(model, camera["height"], camera["width"]) as renderer:

        def capture():
            renderer.update_scene(data, camera=camera["name"])
            return cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2BGR)

        try:
            while not session.done and not session.failed_reason and data.time < max_sim_s:
                session.tick(data.time)
                plant.apply(session.scheduler.directions, data)
                mujoco.mj_step(model, data)
                peak_deg = np.maximum(peak_deg, np.abs(np.rad2deg(data.qpos)))
                contacts = max(contacts, data.ncon)
                if session.phase == "probe":
                    if not probing:
                        probing = True
                        if probe_frame_interval_s is not None:
                            next_frame = data.time + probe_frame_interval_s
                gyro = None
                if not (stop_gyro_in_probe and probing):
                    session.observe_imu(
                        plant.tip_packets(data, rng, data.time), data.time)
                if data.time + 1e-9 >= next_frame:
                    session.observe_image(capture(), data.time)
                    next_frame += (
                        probe_frame_interval_s
                        if probing and probe_frame_interval_s is not None
                        else 1.0 / 30.0
                    )
        finally:
            data.ctrl[:] = 0.0
    if not (session.done or session.failed_reason):
        raise AssertionError(
            f"identification neither done nor failed within {max_sim_s}s: "
            f"{json.dumps(session.snapshot(), default=str)}"
        )
    return {
        "session": session,
        "peak_deg": peak_deg,
        "contacts": contacts,
        "return_q_rad": data.qpos.copy(),
        "sim_s": data.time,
    }


@functools.lru_cache(maxsize=None)
def scrambled_run():
    return run_discovery(SCRAMBLE_TARGETS, seed=101)


@functools.lru_cache(maxsize=None)
def identity_run():
    return run_discovery(IDENTITY_TARGETS, seed=102)


def _perturbed_plant(model, manifest):
    """Marker-mount errors + a moved camera, in the rendered model only."""
    apply_simulated_mount_errors(model, manifest, seed=7)
    camera_id = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_CAMERA, manifest["camera"]["name"]
    )
    model.cam_pos[camera_id] += [0.02, -0.015, 0.01]
    old = Rotation.from_quat(model.cam_quat[camera_id], scalar_first=True)
    model.cam_quat[camera_id] = (
        old * Rotation.from_euler("xyz", [3.0, -4.0, 2.0], degrees=True)
    ).as_quat(scalar_first=True)


@functools.lru_cache(maxsize=None)
def perturbed_run():
    return run_discovery(SCRAMBLE_TARGETS, plant_model=_perturbed_plant, seed=103)


def _dead_j4_plant(model, manifest):
    """Zero transmission on J4's actuator: its raw channel cannot move it."""
    actuator_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "ACT_J4")
    model.actuator_gear[actuator_id, 0] = 0.0


@functools.lru_cache(maxsize=None)
def dead_channel_run():
    return run_discovery(IDENTITY_TARGETS, plant_model=_dead_j4_plant, seed=104)


def _mount_error_plant(model, manifest):
    """Marker-mount errors only (seed 7): the coupled fixture's counterexample
    where the scalar gates alone do NOT reject the coupled channel."""
    apply_simulated_mount_errors(model, manifest, seed=7)


@functools.lru_cache(maxsize=None)
def coupled_run():
    return run_discovery(
        COUPLED_J3J4_TARGETS, plant_model=_mount_error_plant, seed=105
    )


@functools.lru_cache(maxsize=None)
def duplicate_run():
    return run_discovery(DUPLICATE_TARGETS, seed=106)


@functools.lru_cache(maxsize=None)
def rest_pose_frame():
    manifest = shared_manifest()
    model = mujoco.MjModel.from_xml_path(manifest["mjcf_path"])
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    camera = manifest["camera"]
    with mujoco.Renderer(model, camera["height"], camera["width"]) as renderer:
        renderer.update_scene(data, camera=camera["name"])
        return cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2BGR)


def armed_probe_session():
    """Session advanced through bias into an active raw-channel pulse.

    Feeds the static rest-pose frame and a quiet gyro on the physics tick
    without stepping any plant, so the first pulse is still energised (or
    barely expired) when this returns.  Raises if the stage never arms.
    """
    session = MotorIdentificationSession(
        shared_manifest(), copy.deepcopy(shared_scene()), np.zeros(4)
    )
    frame = rest_pose_frame()
    now = 0.0
    for step in range(500):  # bias 0.3 s + baseline frames + first pulse
        session.observe_imu(quiet_packets(now), now)
        if step % 16 == 0:
            session.observe_image(frame, now)
        session.tick(now)
        if session.failed_reason or session.scheduler.active is not None:
            break
        now += 0.002
    if session.failed_reason or session.scheduler.active is None:
        raise AssertionError(json.dumps(session.snapshot(), default=str))
    return session, now, frame


def quiet_packets(t):
    """Exact-zero tip packet on the absolute clock (no noise)."""
    return {"imu_j4": {"gyro_sensor_rad_s": np.zeros(3),
                       "accel_sensor_m_s2": np.zeros(3),
                       "timestamp_s": float(t)}}


def feed_quiet_stream(session, start_s, steps, frame):
    """Continue the quiet reference stream; the latched session ignores it."""
    for step in range(1, steps + 1):
        t = start_s + step * 0.002
        session.observe_imu(quiet_packets(t), t)
        if step % 16 == 0:
            session.observe_image(frame, t)
        session.tick(t)


def fixed_board_corners(image_bgr):
    """ArUco corners of the fixed board (ID 0), for fixture-side masking only."""
    detector = cv2.aruco.ArucoDetector(
        cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, "DICT_4X4_50")),
        cv2.aruco.DetectorParameters(),
    )
    corners, ids, _ = detector.detectMarkers(image_bgr)
    if ids is not None:
        for corner, marker_id in zip(corners, np.asarray(ids).reshape(-1)):
            if int(marker_id) == 0:
                return np.asarray(corner, dtype=np.float64).reshape(4, 2)
    raise AssertionError("rest pose frame lost the fixed board marker")


# --------------------------------------------------------------------------- #
# Success: scrambled wiring identified from pixels + gyro
# --------------------------------------------------------------------------- #


class ScrambledDiscoverySuccess(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.discovery = scrambled_run()
        cls.session = cls.discovery["session"]
        cls.profile = cls.session.result()  # raises RuntimeError if not ready

    def test_discovers_scrambled_channels_and_polarities(self):
        self.assertTrue(self.session.done)
        self.assertIsNone(self.session.failed_reason)
        self.assertEqual(self.session.phase, "ready")
        self.assertEqual(self.profile["schema"], PROFILE_SCHEMA)
        self.assertEqual(
            self.profile["joint_names"],
            [joint["name"] for joint in shared_manifest()["joints"]],
        )
        self.assertEqual(
            tuple(self.profile["joint_to_channel"]), EXPECTED_JOINT_TO_CHANNEL
        )
        np.testing.assert_allclose(
            self.profile["direction_signs"], EXPECTED_DIRECTION_SIGNS
        )
        np.testing.assert_allclose(self.profile["reference_q_rad"], 0.0, atol=1e-12)
        self.assertGreater(self.session.expected_duration_s, 0.0)
        self.assertTrue(self.session.events)

    def test_micro_motion_bounded_contact_free_and_returns_to_reference(self):
        cfg = ident_cfg()
        self.assertLessEqual(
            float(self.discovery["peak_deg"].max()), cfg["max_excursion_deg"]
        )
        self.assertEqual(self.discovery["contacts"], 0)
        np.testing.assert_allclose(
            np.rad2deg(self.discovery["return_q_rad"]), 0.0, atol=0.1
        )

    def test_per_channel_evidence_complete_and_within_budget(self):
        cfg = ident_cfg()
        quality = self.profile["quality"]
        self.assertIs(quality["verified"], True)
        per_channel = quality["per_channel"]
        self.assertEqual(sorted(per_channel), ["0", "1", "2", "3"])
        for channel, entry in per_channel.items():
            with self.subTest(channel=channel):
                # Evidence assignment agrees with the hidden fixture wiring:
                # raw channel -> the joint actuator it really drives.
                self.assertEqual(
                    entry["assigned_joint"], SCRAMBLE_TARGETS[int(channel)][0][0]
                )
                self.assertGreaterEqual(
                    abs(entry["outgoing"]["angle_rad"]),
                    np.deg2rad(cfg["min_excitation_deg"]),
                )
                self.assertLessEqual(
                    entry["outgoing"]["rmse_px"], cfg["max_fit_rmse_px"]
                )
                self.assertGreaterEqual(
                    entry["outgoing"]["margin_px"], cfg["min_candidate_margin_px"]
                )
                self.assertLessEqual(entry["on_time_s"], cfg["max_on_time_per_channel_s"] + 1e-9)
                fit = entry["full_fit"]
                # Healthy single-axis response: no large secondary joint motion.
                self.assertLessEqual(
                    float(fit["secondary_max_rad"]), np.deg2rad(0.30)
                )

    def test_pulse_journal_bounded_both_directions_no_extension(self):
        cfg = ident_cfg()
        bounds = shared_scene()["pulse_control"]
        starts = [e for e in self.session.scheduler.events if e["type"] == "start"]
        for channel in range(4):
            with self.subTest(channel=channel):
                channel_starts = [e for e in starts if e["motor"] == channel]
                # Outgoing AND return legs were both actually energised.
                self.assertEqual(
                    {e["direction"] for e in channel_starts}, {1, -1}
                )
                # Cumulative on-time respects the per-channel budget...
                on_time = sum(e["duration_s"] for e in channel_starts)
                self.assertLessEqual(
                    on_time, cfg["max_on_time_per_channel_s"] + 1e-9
                )
                # ...and no pulse was ever stretched beyond the declared size.
                for event in channel_starts:
                    self.assertGreaterEqual(
                        event["duration_s"], bounds["min_pulse_s"] - 1e-9
                    )
                    self.assertLessEqual(event["duration_s"], cfg["pulse_s"] + 1e-9)


class IdentityReferencePlant(unittest.TestCase):
    """Regression: default wiring is measured, not hardcoded to the scramble."""

    def test_identity_wiring_is_confirmed(self):
        run = identity_run()
        session = run["session"]
        self.assertTrue(session.done)
        profile = session.result()
        self.assertEqual(tuple(profile["joint_to_channel"]), (0, 1, 2, 3))
        np.testing.assert_allclose(profile["direction_signs"], (1.0, 1.0, 1.0, 1.0))
        self.assertLessEqual(
            float(run["peak_deg"].max()), ident_cfg()["max_excursion_deg"]
        )


class PerturbedMountsAndCamera(unittest.TestCase):
    """Marker-mount errors + moved camera: mapping still identified."""

    def test_discovery_survives_mount_and_camera_perturbation(self):
        run = perturbed_run()
        session = run["session"]
        self.assertIsNone(session.failed_reason)
        self.assertTrue(session.done)
        profile = session.result()
        self.assertEqual(
            tuple(profile["joint_to_channel"]), EXPECTED_JOINT_TO_CHANNEL
        )
        np.testing.assert_allclose(
            profile["direction_signs"], EXPECTED_DIRECTION_SIGNS
        )
        self.assertLessEqual(
            float(run["peak_deg"].max()), ident_cfg()["max_excursion_deg"]
        )


# --------------------------------------------------------------------------- #
# Independent mapped electrical actuation (real physics, no perception)
# --------------------------------------------------------------------------- #


class MappedElectricalActuation(unittest.TestCase):
    """The saved+reloaded profile drives the REAL closed-loop controller.

    Learned polarity enters only through ``apply_scene``'s controller signs
    and the ``route_joint_drives`` permutation; the test never re-applies a
    sign by hand.  Correctness shows up as real MuJoCo joint motion.
    """

    @classmethod
    def setUpClass(cls):
        # JSON roundtrip: what gets saved is what actuates.
        profile = json.loads(json.dumps(scrambled_run()["session"].result()))
        cls.mapping = MotorMapping.from_profile(profile, shared_manifest())
        cls.scene = shared_scene()

    def drive(self, joint, goal_sign):
        """Closed-loop pulse toward a small goal on one joint.

        Three distinct healthy reference observations authorize the first
        pulse; afterwards no further frames are supplied, the pulse runs to
        its scheduler deadline and the plant settles.
        """
        model = mujoco.MjModel.from_xml_path(shared_manifest()["mjcf_path"])
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        plant = FixturePlant(model, SCRAMBLE_TARGETS)
        mapped = self.mapping.apply_scene(self.scene)
        controller = PulseController(shared_manifest(), mapped["pulse_control"])
        target = np.zeros(4)
        target[joint] = goal_sign * np.deg2rad(2.0)
        q_before = data.qpos.copy()
        controller.set_target(target, data.time)
        stamp = 0.0
        for _ in range(3):  # required_good_frames distinct tracked frames
            controller.tick(stamp, observation=Observation(
                q_rad=np.zeros(4), qdot_rad_s=np.zeros(4), timestamp_s=stamp,
                status="tracked", camera_calibrated=True, obs_rank=4))
            stamp += 1.0 / 30.0
        issued = [e for e in controller.events if e["type"] == "pulse_issued"]
        self.assertEqual(len(issued), 1, controller.events)
        self.assertEqual(issued[0]["motor"], joint)
        # The controller's electrical choice reflects the learned polarity.
        self.assertEqual(
            issued[0]["direction"], int(goal_sign * EXPECTED_DIRECTION_SIGNS[joint])
        )
        contacts = 0
        while data.time < stamp + 0.6:  # pulse to deadline, then settle
            controller.tick(data.time)
            plant.apply(
                self.mapping.route_joint_drives(controller.scheduler.directions),
                data,
            )
            mujoco.mj_step(model, data)
            contacts = max(contacts, data.ncon)
        data.ctrl[:] = 0.0
        self.assertEqual(controller.counts["pulses_issued"], 1)
        return data.qpos - q_before, contacts

    def test_logical_positive_command_moves_correct_real_joint(self):
        for joint in range(4):
            with self.subTest(joint=joint):
                delta, contacts = self.drive(joint, +1)
                self.assertEqual(contacts, 0)
                delta_deg = np.rad2deg(delta)
                self.assertGreater(float(delta_deg[joint]), 0.5)
                others = np.delete(delta_deg, joint)
                self.assertLessEqual(float(np.abs(others).max()), 0.15)

    def test_logical_negative_command_reverses_same_real_joint(self):
        for joint in range(4):
            with self.subTest(joint=joint):
                delta, _ = self.drive(joint, -1)
                self.assertLess(float(np.rad2deg(delta[joint])), -0.5)


# --------------------------------------------------------------------------- #
# Saved profile: validation of malformed input
# --------------------------------------------------------------------------- #


class ProfileValidation(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.profile = json.loads(json.dumps(scrambled_run()["session"].result()))
        cls.manifest = shared_manifest()

    def test_mapping_constructor_rejects_invalid_permutation_or_signs(self):
        bad = [
            ((0, 0, 2, 3), (1, 1, 1, 1)),  # duplicate channel
            ((0, 1, 2), (1, 1, 1, 1)),  # short permutation
            ((0, 1, 2, 4), (1, 1, 1, 1)),  # channel out of range
            ((0, 1, 2, 3), (1, 0, 1, 1)),  # zero sign
            ((0, 1, 2, 3), (1, 2, -1, -1)),  # sign out of domain
            ((0, 1, 2, 3), (1, 1.5, -1, -1)),  # fractional sign
            ((0, 1, 2, 3), (True, 1, 1, 1)),  # bool sign
            ((0, 1, 2, 3), (1, 1, 1, float("nan"))),  # NaN sign
        ]
        for joint_to_channel, direction_signs in bad:
            with self.subTest(
                joint_to_channel=joint_to_channel, direction_signs=direction_signs
            ):
                with self.assertRaises(ValueError):
                    MotorMapping(joint_to_channel, direction_signs)

    def test_from_profile_rejects_malformed_saved_profiles(self):
        def mutate(key=None, value=None, remove=None, nested=None):
            def apply(profile):
                if nested is not None:
                    target = profile[nested[0]]
                    for part in nested[1:-1]:
                        target = target[part]
                    if remove:
                        target.pop(nested[-1])
                    else:
                        target[nested[-1]] = value
                    return
                if remove:
                    profile.pop(key)
                else:
                    profile[key] = value

            return apply

        cases = {
            "wrong_schema": mutate(key="schema", value="finger-model-1"),
            "missing_schema": mutate(key="schema", remove=True),
            "joint_names_wrong_order": mutate(
                key="joint_names", value=["J1", "J2", "J4", "J3"]
            ),
            "joint_names_short": mutate(key="joint_names", value=["J1", "J2", "J3"]),
            "duplicate_channel": mutate(
                key="joint_to_channel", value=[0, 0, 2, 3]
            ),
            "channel_out_of_range": mutate(
                key="joint_to_channel", value=[0, 1, 2, 4]
            ),
            "channel_short": mutate(key="joint_to_channel", value=[0, 1, 2]),
            "sign_zero": mutate(key="direction_signs", value=[1, 0, -1, -1]),
            "sign_fractional": mutate(
                key="direction_signs", value=[1, 1.5, -1, -1]
            ),
            "sign_bool": mutate(key="direction_signs", value=[True, 1, -1, -1]),
            "sign_nan": mutate(
                key="direction_signs", value=[1, 1, float("nan"), -1]
            ),
            "missing_reference": mutate(key="reference_q_rad", remove=True),
            "reference_short": mutate(
                key="reference_q_rad", value=[0.0, 0.0, 0.0]
            ),
            "reference_nan": mutate(
                key="reference_q_rad", value=[0.0, 0.0, 0.0, float("nan")]
            ),
            "not_verified": mutate(
                nested=("quality", "verified"), value=False
            ),
            "verified_missing": mutate(nested=("quality", "verified"), remove=True),
            "per_channel_incomplete": mutate(
                nested=("quality", "per_channel", "3"), remove=True
            ),
            "quality_missing": mutate(key="quality", remove=True),
            "bijection_inconsistent": mutate(
                nested=("quality", "per_channel", "2", "assigned_joint"), value=1
            ),
        }
        for name, mutation in cases.items():
            with self.subTest(case=name):
                profile = copy.deepcopy(self.profile)
                mutation(profile)
                with self.assertRaises(ValueError):
                    MotorMapping.from_profile(profile, self.manifest)


# --------------------------------------------------------------------------- #
# Failure: safety rejection paths, all externally visible
# --------------------------------------------------------------------------- #


class NoMotionRejection(unittest.TestCase):
    def test_dead_channel_fails_without_pulse_extension(self):
        run = dead_channel_run()
        session = run["session"]
        cfg = ident_cfg()
        self.assertFalse(session.done)
        self.assertIsNotNone(session.failed_reason)
        with self.assertRaises(RuntimeError):
            session.result()
        # Drive fully released while the stage refuses to force a bijection.
        self.assertIsNone(session.scheduler.active)
        np.testing.assert_array_equal(session.scheduler.directions, np.zeros(4))
        starts = [e for e in session.scheduler.events if e["type"] == "start"]
        dead = [e for e in starts if e["motor"] == 3]
        # Aborted instead of increasing the budget: the dead channel was
        # probed with normal-size pulses in both the running legs, never
        # stretched, and its cumulative on-time stayed inside the budget.
        self.assertGreaterEqual(len(dead), 1)
        self.assertLessEqual(
            sum(e["duration_s"] for e in dead),
            cfg["max_on_time_per_channel_s"] + 1e-9,
        )
        for event in dead:
            self.assertLessEqual(event["duration_s"], cfg["pulse_s"] + 1e-9)
        # Abnormal plant stayed inside the safety envelope while probed.
        self.assertLessEqual(float(run["peak_deg"].max()), cfg["max_excursion_deg"])


class CoupledParallelResponseRejection(unittest.TestCase):
    """One channel driving BOTH parallel flexion joints J3+J4.

    With seed-7 marker-mount errors the scalar per-candidate gates do NOT
    reject this fixture; the full-joint displacement cross-check is the gate
    under test (parent-observed: coupled_response:channel2, secondary joint
    ~0.67 deg, all-channel peak ~0.62 deg).
    """

    def test_coupled_parallel_channel_is_refused(self):
        run = coupled_run()
        session = run["session"]
        cfg = ident_cfg()
        self.assertFalse(session.done)
        self.assertTrue(
            session.failed_reason.startswith("coupled_response:channel"),
            session.failed_reason,
        )
        with self.assertRaises(RuntimeError):
            session.result()
        # Consumer-visible safety invariants only: the drive is fully
        # released, every issued pulse stayed at its declared size, each
        # channel's cumulative on-time is inside the budget, and the coupled
        # probing never left the plant excursion envelope.
        self.assertIsNone(session.scheduler.active)
        np.testing.assert_array_equal(session.scheduler.directions, np.zeros(4))
        on_time_by_channel = {channel: 0.0 for channel in range(4)}
        for event in session.scheduler.events:
            if event["type"] != "start":
                continue
            on_time_by_channel[event["motor"]] += event["duration_s"]
            self.assertLessEqual(event["duration_s"], cfg["pulse_s"] + 1e-9)
        for on_time in on_time_by_channel.values():
            self.assertLessEqual(on_time, cfg["max_on_time_per_channel_s"] + 1e-9)
        self.assertLessEqual(float(run["peak_deg"].max()), cfg["max_excursion_deg"])


class DuplicateResponseRejection(unittest.TestCase):
    def test_two_channels_on_one_joint_reject_the_bijection(self):
        run = duplicate_run()
        session = run["session"]
        self.assertFalse(session.done)
        self.assertTrue(
            session.failed_reason.startswith("duplicate_assignment:"),
            session.failed_reason,
        )
        with self.assertRaises(RuntimeError):
            session.result()
        # Every probed channel produced healthy-looking motion; the stage still
        # refused to force a bijection and stayed inside the excursion envelope.
        self.assertLessEqual(
            float(run["peak_deg"].max()), ident_cfg()["max_excursion_deg"]
        )


class ActiveStageTelemetryLoss(unittest.TestCase):
    """Camera/marker loss and stream staleness cancel an active probe."""

    @classmethod
    def setUpClass(cls):
        cls.frame = rest_pose_frame()

    def test_losing_fixed_board_cancels_probe_and_latches(self):
        session, now, frame = armed_probe_session()
        image = frame.copy()
        corners = fixed_board_corners(image)
        x, y, w, h = cv2.boundingRect(corners.astype(np.float32))
        image[max(0, y - 5):y + h + 5, max(0, x - 5):x + w + 5] = 0
        session.observe_image(image, now + 0.004)
        self.assertIsNotNone(session.failed_reason)
        self.assertTrue(
            session.failed_reason.startswith("marker_lost:")
            or session.failed_reason.startswith("camera_or_base_motion"),
            session.failed_reason,
        )
        self.assertIsNone(session.scheduler.active)
        np.testing.assert_array_equal(session.scheduler.directions, np.zeros(4))
        # Latched: fresh pixels and gyro cannot implicitly resume the stage.
        feed_quiet_stream(session, now + 0.004, 100, self.frame)
        self.assertIsNotNone(session.failed_reason)
        self.assertIsNone(session.scheduler.active)
        with self.assertRaises(RuntimeError):
            session.result()

    def test_slow_probe_frames_abort_with_stale_image_stream(self):
        # Physics-driven so bias/baseline complete; in the probe phase frames
        # arrive slower than the observation age budget.
        run = run_discovery(
            SCRAMBLE_TARGETS,
            seed=107,
            probe_frame_interval_s=ident_cfg()["settle_s"] + 0.05,
        )
        session = run["session"]
        self.assertIsNotNone(session.failed_reason)
        self.assertTrue(
            session.failed_reason.startswith("image_stream_stale"),
            session.failed_reason,
        )
        self.assertFalse(session.done)
        self.assertIsNone(session.scheduler.active)
        np.testing.assert_array_equal(session.scheduler.directions, np.zeros(4))
        with self.assertRaises(RuntimeError):
            session.result()

    def test_silent_gyro_in_probe_aborts_promptly(self):
        run = run_discovery(SCRAMBLE_TARGETS, seed=108, stop_gyro_in_probe=True)
        session = run["session"]
        self.assertIsNotNone(session.failed_reason)
        self.assertTrue(
            session.failed_reason.startswith("imu_stream_stale"),
            session.failed_reason,
        )
        # Strict 20 ms gyro age: must trip long before the 150 ms frame budget.
        self.assertLessEqual(run["sim_s"], 2.0)
        self.assertFalse(session.done)
        self.assertIsNone(session.scheduler.active)
        with self.assertRaises(RuntimeError):
            session.result()

    def test_out_of_order_gyro_stamp_latches_failure(self):
        session, now, _ = armed_probe_session()
        # Regressed stamp mid-probe, carried by the packet itself.
        session.observe_imu(quiet_packets(now - 0.05), now)
        self.assertIsNotNone(session.failed_reason)
        self.assertTrue(
            session.failed_reason.startswith("nonmonotonic_imu"),
            session.failed_reason,
        )
        self.assertIsNone(session.scheduler.active)
        np.testing.assert_array_equal(session.scheduler.directions, np.zeros(4))
        with self.assertRaises(RuntimeError):
            session.result()


class StopLatch(unittest.TestCase):
    def test_abort_midpulse_cancels_and_latches(self):
        session, now, frame = armed_probe_session()
        self.assertIsNotNone(session.scheduler.active)
        session.abort(now + 0.004, reason="user_stop")  # pulse still energised
        self.assertTrue(
            session.failed_reason.startswith("aborted:"), session.failed_reason
        )
        self.assertIsNone(session.scheduler.active)
        np.testing.assert_array_equal(session.scheduler.directions, np.zeros(4))
        # No implicit resume on any later observation.
        feed_quiet_stream(session, now + 0.004, 120, frame)
        self.assertIsNone(session.scheduler.active)
        self.assertTrue(
            session.failed_reason.startswith("aborted:"), session.failed_reason
        )
        with self.assertRaises(RuntimeError):
            session.result()

    def test_abort_during_settle_is_also_terminal(self):
        session, now, frame = armed_probe_session()
        for step in range(1, 10):  # 18 ms: first 12 ms pulse expires, settling
            t = now + step * 0.002
            session.observe_imu(quiet_packets(t), t)
            if step % 8 == 0:
                session.observe_image(frame, t)
            session.tick(t)
        self.assertIsNone(session.scheduler.active)
        session.abort(now + 0.02)  # default reason
        self.assertTrue(
            session.failed_reason.startswith("aborted:"), session.failed_reason
        )
        with self.assertRaises(RuntimeError):
            session.result()


class SessionConstructionSafety(unittest.TestCase):
    def test_reference_without_double_sided_margin_rejected_before_motion(self):
        reference = np.zeros(4)
        reference[0] = shared_manifest()["joints"][0]["range_rad"][1] - 0.001
        with self.assertRaises(ValueError):
            MotorIdentificationSession(
                shared_manifest(), copy.deepcopy(shared_scene()), reference
            )

    def test_reference_shape_is_validated(self):
        with self.assertRaises(ValueError):
            MotorIdentificationSession(
                shared_manifest(), copy.deepcopy(shared_scene()), np.zeros(3)
            )


def duplicated_id0_frame():
    """Rest frame with a second real ID0 marker in an empty corner.

    The duplicate is a genuine DICT_4X4_50 ID0 pattern (cv2.aruco.
    generateImageMarker) at the rendered board's on-image size, composited
    onto a white quiet-zone tile and pasted into the corner farthest from
    every detected marker.  The live detector must then see ID0 exactly
    twice; no synthetic decoded corners are involved.
    """
    frame = rest_pose_frame().copy()
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, "DICT_4X4_50"))
    detector = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
    corners, ids, _ = detector.detectMarkers(frame)
    if ids is None:
        raise AssertionError("rest pose frame lost all markers")
    centers = np.stack(
        [np.asarray(c).reshape(4, 2).mean(axis=0) for c in corners]
    )
    # The rendered board marker's on-image size keeps the duplicate to scale.
    _, _, board_w, board_h = cv2.boundingRect(
        fixed_board_corners(frame).astype(np.float32)
    )
    marker_px = max(board_w, board_h)
    quiet = max(1, marker_px // 4)  # white quiet zone around the pattern
    tile = np.full((marker_px + 2 * quiet, marker_px + 2 * quiet), 255, np.uint8)
    tile[quiet:quiet + marker_px, quiet:quiet + marker_px] = (
        cv2.aruco.generateImageMarker(dictionary, 0, marker_px)
    )
    tile_bgr = cv2.cvtColor(tile, cv2.COLOR_GRAY2BGR)
    tile_h, tile_w = tile_bgr.shape[:2]
    image_h, image_w = frame.shape[:2]
    inset = quiet  # keep the quiet zone clear of the image borders
    origins = (
        (inset, inset),
        (image_w - tile_w - inset, inset),
        (inset, image_h - tile_h - inset),
        (image_w - tile_w - inset, image_h - tile_h - inset),
    )
    ox, oy = max(
        origins,
        key=lambda o: float(np.min(np.linalg.norm(
            centers - np.array([o[0] + tile_w / 2.0, o[1] + tile_h / 2.0]),
            axis=1,
        ))),
    )
    if ox < inset or oy < inset:
        raise AssertionError("duplicate marker tile does not fit the frame")
    frame[oy:oy + tile_h, ox:ox + tile_w] = tile_bgr
    _, ids2, _ = detector.detectMarkers(frame)
    count0 = 0 if ids2 is None else int(np.sum(np.asarray(ids2).reshape(-1) == 0))
    if count0 != 2:
        raise AssertionError(f"fixture expected ID0 twice, detector saw {count0}")
    return frame


class DuplicateRequiredIdRejection(unittest.TestCase):
    """A frame showing a required ID twice must never read as healthy."""

    def test_duplicate_board_id_blocks_motor_authorization(self):
        session = MotorIdentificationSession(
            shared_manifest(), copy.deepcopy(shared_scene()), np.zeros(4)
        )
        frame = duplicated_id0_frame()
        now = 0.0
        for step in range(300):  # well past the 0.3 s bias window
            session.observe_imu(quiet_packets(now), now)
            if step % 16 == 0:
                session.observe_image(frame, now)
            session.tick(now)
            if session.failed_reason:
                break
            now += 0.002
        self.assertIsNotNone(session.failed_reason)
        self.assertFalse(session.done)
        # No motor was ever authorized: no pulse start exists at all.
        self.assertNotIn("start", [e["type"] for e in session.scheduler.events])
        np.testing.assert_array_equal(session.scheduler.directions, np.zeros(4))
        with self.assertRaises(RuntimeError):
            session.result()

    def test_duplicate_board_id_cancels_an_active_probe(self):
        session, now, _ = armed_probe_session()
        self.assertIsNotNone(session.scheduler.active)
        session.observe_image(duplicated_id0_frame(), now + 0.004)
        self.assertIsNotNone(session.failed_reason)
        self.assertIsNone(session.scheduler.active)
        np.testing.assert_array_equal(session.scheduler.directions, np.zeros(4))
        with self.assertRaises(RuntimeError):
            session.result()


if __name__ == "__main__":
    unittest.main()
