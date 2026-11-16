"""Static repeats cannot manufacture a calibration; diverse square views recover measured intrinsics."""
import copy
import json
import unittest

import cv2
import numpy as np

from finger_sim.camera_intrinsics import (
    INTRINSICS_PROFILE_SCHEMA,
    SquareTagCalibration,
    apply_camera_intrinsics,
)

MARKER_SIZES = {0: 0.030, 1: 0.014}
IMAGE_SIZE = (1280, 960)
K_TRUE = np.array([[910.0, 0.0, 641.0], [0.0, 905.0, 472.0], [0.0, 0.0, 1.0]])
DIST_TRUE = np.array([-0.15, 0.03, 0.002, -0.001, -0.01])
# Genuinely inconsistent-with-any-sane-lens data still solves, but must be refused.
DIST_EXTREME = np.array([-1.8, 0.10, 0.001, -0.001, 0.05])


def _object_corners(size_m):
    half = 0.5 * size_m
    return np.array([[-half, half, 0.0], [half, half, 0.0],
                     [half, -half, 0.0], [-half, -half, 0.0]])


def _project(tag, rotvec, tvec, k, dist):
    pts, _ = cv2.projectPoints(_object_corners(MARKER_SIZES[tag]), rotvec, tvec, k, dist)
    return pts.reshape(4, 2)


def _usable_placement(corners):
    w, h = IMAGE_SIZE
    if not np.all(np.isfinite(corners)):
        return False
    if (corners[:, 0].min() < 4.0 or corners[:, 0].max() > w - 4.0
            or corners[:, 1].min() < 4.0 or corners[:, 1].max() > h - 4.0):
        return False
    edges = np.roll(corners, -1, axis=0) - corners
    nxt = np.roll(edges, -1, axis=0)
    cross = edges[:, 0] * nxt[:, 1] - edges[:, 1] * nxt[:, 0]
    if not (np.all(cross > 0) or np.all(cross < 0)):
        return False
    return float(np.linalg.norm(edges, axis=1).min()) >= 12.0


def _place(tag, u, v, z, rotvec, k, dist):
    x = (u - 0.5) * z * IMAGE_SIZE[0] / k[0, 0]
    y = (v - 0.5) * z * IMAGE_SIZE[1] / k[1, 1]
    corners = _project(tag, rotvec, np.array([x, y, z]), k, dist)
    return corners if _usable_placement(corners) else None


def _generate_views(k, dist, n_total=70):
    """Deterministic frames spanning image positions, depths, tilts and both tags."""
    rng = np.random.default_rng(20261116)
    frames = []
    pair = {}
    for tag, (u, v, z) in ((0, (0.40, 0.50, 0.50)), (1, (0.62, 0.52, 0.35))):
        corners = _place(tag, u, v, z, rng.normal(0.0, 0.3, 3), k, dist)
        if corners is not None:
            pair[tag] = corners
    if pair:
        frames.append(pair)
    targets = [(0.15, 0.15), (0.85, 0.15), (0.15, 0.85), (0.85, 0.85),
               (0.50, 0.12), (0.50, 0.88), (0.12, 0.50), (0.88, 0.50),
               (0.32, 0.62), (0.68, 0.38), (0.50, 0.50), (0.30, 0.30)]
    for i, (u, v) in enumerate(targets):
        tag = 0 if i % 2 == 0 else 1
        z = 0.35 if i % 3 == 0 else 0.85
        rotvec = rng.normal(0.0, 0.45, 3)
        corners = _place(tag, u, v, z, rotvec, k, dist)
        if corners is not None:
            frames.append({tag: corners})
    attempts = 0
    while len(frames) < n_total and attempts < 4000:
        attempts += 1
        tag = 0 if rng.random() < 0.5 else 1
        z = float(rng.uniform(0.28, 1.05))
        u = float(rng.uniform(0.10, 0.90))
        v = float(rng.uniform(0.10, 0.90))
        rotvec = rng.normal(0.0, 0.5, 3)
        if np.linalg.norm(rotvec) > 0.95:
            rotvec *= 0.95 / np.linalg.norm(rotvec)
        corners = _place(tag, u, v, z, rotvec, k, dist)
        if corners is not None:
            frames.append({tag: corners})
    if len(frames) < 45:
        raise AssertionError(f"synthetic view generator produced only {len(frames)} usable frames")
    return frames


def _feed(k, dist):
    cal = SquareTagCalibration(dict(MARKER_SIZES), IMAGE_SIZE)
    for i, frame in enumerate(_generate_views(k, dist)):
        cal.observe(frame, 0.5 * i)
    return cal


def _manifest_fixture():
    return {
        "schema": "finger-model-1",
        "joints": [{"name": "j1", "range_rad": [-1.0, 1.0]}],
        "camera": {
            "name": "phone_oblique",
            "width": 1280,
            "height": 960,
            "fovy_deg": 38.0,
            "K": [[1000.0, 0.0, 640.0], [0.0, 1000.0, 480.0], [0.0, 0.0, 1.0]],
            "distortion": [0.0, 0.0, 0.0, 0.0, 0.0],
            "world_from_camera_cv": [[1.0, 0.0, 0.0, 0.3], [0.0, 1.0, 0.0, -0.2],
                                     [0.0, 0.0, 1.0, 0.4], [0.0, 0.0, 0.0, 1.0]],
            "mujoco": {"pos": [0.3, -0.2, 0.4], "quat": [1.0, 0.0, 0.0, 0.0]},
            "note": "simulation truth, evaluation only",
        },
    }


class SquareTagCalibrationBehavior(unittest.TestCase):
    def test_static_repeats_cannot_manufacture_calibration(self):
        cal = SquareTagCalibration({0: 0.030}, IMAGE_SIZE)
        base = np.array([[400.0, 300.0], [460.0, 300.0], [460.0, 360.0], [400.0, 360.0]])
        self.assertTrue(cal.observe({0: base}, 0.0))
        jitter = np.random.default_rng(1).uniform(-0.2, 0.2, (30, 4, 2))
        for i in range(30):
            self.assertFalse(cal.observe({0: base + jitter[i]}, 1.0 + i))
        result = cal.calibrate()
        self.assertEqual(result["status"], "insufficient_views")
        self.assertNotIn("K", result)
        self.assertNotIn("distortion", result)
        self.assertNotIn("schema", result)
        self.assertTrue(result["reasons"])
        self.assertLess(result["progress"]["distinct_samples"], 20)
        self.assertIn("criteria", result["progress"])
        # Unusable observations are refused without crashing the session.
        self.assertFalse(cal.observe({7: base}, 99.0))
        self.assertFalse(cal.observe({}, 100.0))

    def test_diverse_synthetic_views_recover_intrinsics(self):
        profile = _feed(K_TRUE, DIST_TRUE).calibrate()
        self.assertEqual(profile["status"], "ready")
        self.assertEqual(profile["schema"], INTRINSICS_PROFILE_SCHEMA)
        self.assertEqual(profile["image_size"], [1280, 960])
        self.assertEqual(profile["marker_sizes_m"], {"0": 0.03, "1": 0.014})
        np.testing.assert_allclose(profile["K"], K_TRUE, rtol=0.03, atol=20.0)
        for actual, expected, tolerance in zip(profile["distortion"], DIST_TRUE,
                                                [0.06, 0.10, 0.02, 0.02, 0.10]):
            self.assertAlmostEqual(actual, expected, delta=tolerance)
        self.assertLess(profile["measured"]["reprojection_rms_px"], 0.5)
        self.assertTrue(all(np.isfinite(v) for v in profile["measured"]["std_distortion"]))
        self.assertEqual(json.loads(json.dumps(profile)), profile)  # persistable as plain JSON

    def test_unphysical_views_do_not_produce_usable_intrinsics(self):
        result = _feed(K_TRUE, DIST_EXTREME).calibrate()
        self.assertNotEqual(result["status"], "ready")
        self.assertTrue(result["reasons"])
        self.assertNotIn("K", result)
        self.assertNotIn("distortion", result)
        self.assertNotIn("schema", result)
        self.assertIn("progress", result)


class ApplyCameraIntrinsicsBehavior(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.profile = _feed(K_TRUE, DIST_TRUE).calibrate()
        assert cls.profile["status"] == "ready"

    def test_measured_intrinsics_replace_simulation_truth_and_strip_pose(self):
        manifest = _manifest_fixture()
        snapshot = copy.deepcopy(manifest)
        out = apply_camera_intrinsics(manifest, self.profile, (1280, 960))
        self.assertIsNot(out, manifest)
        self.assertEqual(manifest, snapshot)  # input never modified
        camera = out["camera"]
        self.assertEqual((camera["width"], camera["height"]), (1280, 960))
        self.assertEqual(camera["K"], self.profile["K"])
        self.assertEqual(camera["distortion"], self.profile["distortion"])
        self.assertNotIn("world_from_camera_cv", camera)
        self.assertNotIn("mujoco", camera)
        self.assertEqual(out["joints"], snapshot["joints"])  # kinematics untouched

    def test_uniform_rescale_is_explicit(self):
        out = apply_camera_intrinsics(_manifest_fixture(), self.profile, (640, 480))
        camera = out["camera"]
        self.assertEqual(camera["intrinsics_rescaled_from"], [1280, 960])
        points = np.array([[0.02, -0.01, 0.4], [-0.1, 0.08, 0.7]], dtype=float)
        before = cv2.projectPoints(points, np.zeros(3), np.zeros(3),
                                   np.array(self.profile["K"]), np.array(self.profile["distortion"]))[0]
        after = cv2.projectPoints(points, np.zeros(3), np.zeros(3),
                                  np.array(camera["K"]), np.array(camera["distortion"]))[0]
        np.testing.assert_allclose(after, .5*before, atol=1e-9)
        self.assertEqual((camera["width"], camera["height"]), (640, 480))

    def test_aspect_mismatch_and_invalid_profiles_are_rejected(self):
        manifest = _manifest_fixture()
        with self.assertRaises(ValueError):
            apply_camera_intrinsics(manifest, self.profile, (640, 360))  # 16:9 vs 4:3
        bad_schema = dict(self.profile)
        bad_schema["schema"] = "finger-camera-intrinsics-0"
        with self.assertRaises(ValueError):
            apply_camera_intrinsics(manifest, bad_schema, (1280, 960))
        missing_k = {k: v for k, v in self.profile.items() if k != "K"}
        with self.assertRaises(ValueError):
            apply_camera_intrinsics(manifest, missing_k, (1280, 960))
        nonfinite = copy.deepcopy(self.profile)
        nonfinite["K"][0][0] = float("nan")
        with self.assertRaises(ValueError):
            apply_camera_intrinsics(manifest, nonfinite, (1280, 960))
        with self.assertRaises(ValueError):
            apply_camera_intrinsics(manifest, {}, (1280, 960))
        not_ready = SquareTagCalibration({0: 0.03}, IMAGE_SIZE)
        not_ready.observe({0: np.array([[400.0, 300.0], [460.0, 300.0],
                                       [460.0, 360.0], [400.0, 360.0]])}, 0.0)
        with self.assertRaises(ValueError):
            apply_camera_intrinsics(manifest, not_ready.calibrate(), (1280, 960))


if __name__ == "__main__":
    unittest.main()
