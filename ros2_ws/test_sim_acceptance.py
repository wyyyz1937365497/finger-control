#!/usr/bin/env python3
"""Deadline-based sim2sim acceptance for the finger ROS 2 stack.

Run it next to ``ros2 launch finger_bringup sim.launch.py view_mode:=headless``.
It never commands the plant and never records a bag.  It only listens:

  /finger/camera/image_rect      acquisition stamp, frame, exact pairing
  /finger/camera/camera_info     same stamp/frame as the image
  /finger/tags                   detection header must carry the image stamp
  /finger/imu/link1..4           Unix stamps from every link
  /finger/controller/joints      applied simplified-model state, input stamp
  /finger/sim/ground_truth       simulated truth, acquisition stamp

The controller state is compared with the truth *interpolated to the
controller header stamp*, never with the latest truth sample.  Availability is
matched controller messages per 50 Hz expected over the truth-backed post-warmup
window, with a 0.3 s truth end guard for the ~200 ms playout; this catches a
frozen or intermittent controller.  Motion is provided by the launch file; this
script fails if truth does not move each joint independently.  Exit status is
non-zero on any contract violation.
"""
from __future__ import annotations

import argparse
import bisect
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState

NS = 1_000_000_000
UNIX_MIN_SEC = 1_500_000_000
JOINTS = tuple(f"J{j}" for j in range(1, 5))


def stamp_ns(header) -> int:
    return int(header.stamp.sec) * NS + int(header.stamp.nanosec)


def joint_positions(msg: JointState) -> np.ndarray | None:
    index = {name: i for i, name in enumerate(msg.name)}
    if not all(name in index for name in JOINTS):
        return None
    values = np.asarray([msg.position[index[name]] for name in JOINTS], dtype=float)
    return values if np.all(np.isfinite(values)) else None


class Acceptance(Node):
    def __init__(self, args):
        super().__init__("sim_acceptance")
        self.args = args
        self.images: list[tuple[int, str]] = []
        self.infos: dict[int, str] = {}
        self.info_sizes: set[tuple[int, int]] = set()
        self.info_valid = False
        self.detections: list[tuple[int, str, int]] = []
        self.imus = {j: [] for j in range(1, 5)}
        self.controller: list[tuple[int, np.ndarray]] = []
        self.truth: list[tuple[int, np.ndarray]] = []
        self.bad_names = 0

        self.create_subscription(Image, args.camera_topic, self.on_image, 20)
        self.create_subscription(CameraInfo, args.info_topic, self.on_info, 20)
        from apriltag_msgs.msg import AprilTagDetectionArray
        self.create_subscription(AprilTagDetectionArray, args.detections_topic,
                                 self.on_april, qos_profile_sensor_data)
        for j in range(1, 5):
            self.create_subscription(
                Imu, f"{args.imu_prefix}{j}",
                lambda msg, index=j: self.on_imu(index, msg), qos_profile_sensor_data)
        self.create_subscription(JointState, args.controller_topic, self.on_controller, 20)
        self.create_subscription(JointState, args.truth_topic, self.on_truth, 20)

    # ------------------------------------------------------------- callbacks
    def on_image(self, msg: Image):
        self.images.append((stamp_ns(msg.header), msg.header.frame_id))

    def on_info(self, msg: CameraInfo):
        stamp = stamp_ns(msg.header)
        self.infos[stamp] = msg.header.frame_id
        if msg.width > 1 and msg.height > 1 and msg.p[0] > 0. and msg.p[5] > 0.:
            self.info_sizes.add((int(msg.width), int(msg.height)))
            self.info_valid = True

    def _detections(self, header, count):
        self.detections.append((stamp_ns(header), header.frame_id, int(count)))

    def on_april(self, msg):
        self._detections(msg.header, len(msg.detections))

    def on_imu(self, index, msg: Imu):
        self.imus[index].append((stamp_ns(msg.header), msg.header.frame_id))

    def on_controller(self, msg: JointState):
        positions = joint_positions(msg)
        if positions is None:
            self.bad_names += 1
            return
        self.controller.append((stamp_ns(msg.header), positions))

    def on_truth(self, msg: JointState):
        positions = joint_positions(msg)
        if positions is None:
            self.bad_names += 1
            return
        self.truth.append((stamp_ns(msg.header), positions))

    # -------------------------------------------------------------- readiness
    def missing(self) -> list[str]:
        gaps = []
        if not self.controller:
            gaps.append(self.args.controller_topic)
        if not self.truth:
            gaps.append(self.args.truth_topic)
        if not self.images:
            gaps.append(self.args.camera_topic)
        if not self.infos:
            gaps.append(self.args.info_topic)
        if not self.detections:
            gaps.append(self.args.detections_topic)
        for j in range(1, 5):
            if not self.imus[j]:
                gaps.append(f"{self.args.imu_prefix}{j}")
        return gaps

    def spin_until(self, ready, timeout_s: float) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if ready():
                return True
        return ready()


def _monotonic(stamps: list[int]) -> bool:
    return all(b > a for a, b in zip(stamps, stamps[1:]))


def _unix(stamps: list[int]) -> bool:
    return all(stamp // NS >= UNIX_MIN_SEC for stamp in stamps)


def evaluate(node: Acceptance, args) -> tuple[bool, list[str]]:
    failures: list[str] = []
    if node.bad_names:
        failures.append(f"{node.bad_names} JointState messages lack finite J1..J4 names/positions")

    # ---- camera / CameraInfo / detections: one acquisition stamp, one frame
    image_stamps = [stamp for stamp, _ in node.images]
    info_stamps = sorted(node.infos)
    det_stamps = [stamp for stamp, _, _ in node.detections]
    image_set, info_set = set(image_stamps), set(info_stamps)
    frames = {frame for _, frame in node.images}
    frames |= {frame for frame in node.infos.values()}
    frames |= {frame for _, frame, _ in node.detections}
    pair_coverage = (sum(stamp in info_set for stamp in image_stamps) / len(image_stamps)
                     if image_stamps else 0.)
    detection_coverage = (sum(stamp in image_set for stamp in det_stamps) / len(det_stamps)
                          if det_stamps else 0.)
    detected = sum(count > 0 for _, _, count in node.detections)
    now_ns = time.time_ns()
    camera_age = (now_ns - image_stamps[-1]) / NS if image_stamps else float("inf")
    print(f"[camera] images={len(node.images)} info={len(node.infos)} "
          f"pair_coverage={pair_coverage:.3f} sizes={sorted(node.info_sizes)} "
          f"frame={sorted(frames)}")
    print(f"[tags] messages={len(node.detections)} nonempty={detected} "
          f"stamp_coverage={detection_coverage:.3f}")
    if len(node.images) < args.min_camera:
        failures.append(f"only {len(node.images)} images (< {args.min_camera})")
    if not node.info_valid:
        failures.append("no valid CameraInfo (width/height/K)")
    if frames != {args.frame_id}:
        failures.append(f"image/CameraInfo/detection frames are {sorted(frames)}, "
                        f"expected {args.frame_id!r}")
    if pair_coverage < args.pair_coverage:
        failures.append(f"image/CameraInfo stamp pairing {pair_coverage:.3f} < {args.pair_coverage}")
    if detection_coverage < args.pair_coverage:
        failures.append(f"detection/image stamp pairing {detection_coverage:.3f} < {args.pair_coverage}")
    if detected < args.min_detections:
        failures.append(f"only {detected} non-empty detection arrays (< {args.min_detections})")
    if not _unix(image_stamps):
        failures.append("camera stamps are not Unix acquisition stamps")
    if image_stamps and not _monotonic(image_stamps):
        failures.append("camera stamps are not monotonic")
    if camera_age > args.max_stamp_age:
        failures.append(f"last camera stamp is {camera_age:.1f}s old (clock/stamp mismatch)")

    # ---- IMU: every link publishes Unix stamps
    for j in range(1, 5):
        samples = node.imus[j]
        stamps = [stamp for stamp, _ in samples]
        imu_frames = {frame for _, frame in samples}
        print(f"[imu] link{j} n={len(samples)} unix={_unix(stamps)} "
              f"monotonic={_monotonic(stamps)} frames={sorted(imu_frames)}")
        if len(samples) < args.min_imu:
            failures.append(f"imu link{j} only {len(samples)} samples (< {args.min_imu})")
        if not _unix(stamps):
            failures.append(f"imu link{j} lacks Unix stamps")
        if not _monotonic(stamps):
            failures.append(f"imu link{j} stamps not monotonic")
        if not all(imu_frames):
            failures.append(f"imu link{j} empty frame_id")

    # ---- truth and applied controller state
    raw_truth_stamps = [stamp for stamp, _ in node.truth]
    raw_controller_stamps = [stamp for stamp, _ in node.controller]
    truth = sorted({stamp: positions for stamp, positions in node.truth}.items())
    controller = sorted({stamp: positions for stamp, positions in node.controller}.items())
    truth_stamps = [stamp for stamp, _ in truth]
    controller_stamps = [stamp for stamp, _ in controller]
    if len(truth) < 10 or len(controller) < 10:
        failures.append("not enough controller/truth samples")
        return False, failures
    if not _unix(truth_stamps + controller_stamps):
        failures.append("controller/truth stamps are not Unix")
    if not _monotonic(raw_truth_stamps):
        failures.append("truth stamps are not monotonic before sorting")
    if not _monotonic(raw_controller_stamps):
        failures.append("controller stamps are not monotonic before sorting")

    # Truth-backed post-warmup interval.  Do not end at the last controller
    # sample: a frozen controller must show up as missing availability.  The
    # 0.3 s guard covers the normal ~200 ms fusion playout at the tail.
    window_start = max(truth_stamps[0], controller_stamps[0]) + int(args.warmup * NS)
    window_end = truth_stamps[-1] - int(args.end_guard * NS)
    if window_end <= window_start:
        failures.append("warmup/end-guard leaves no truth-backed window")
        return False, failures
    truth_window = [(stamp, pos) for stamp, pos in truth if window_start <= stamp <= window_end]
    if len(truth_window) < 20:
        failures.append("warmup leaves no truth window")
        return False, failures
    truth_window_stamps = [stamp for stamp, _ in truth_window]
    truth_window_pos = np.stack([pos for _, pos in truth_window])
    truth_range_deg = np.degrees(truth_window_pos.max(axis=0) - truth_window_pos.min(axis=0))
    pairwise_deg = np.degrees(np.max(
        np.abs(truth_window_pos[:, :, None] - truth_window_pos[:, None, :]), axis=0))
    independent = [pairwise_deg[a, b] >= args.min_pairwise_deg
                   for a in range(4) for b in range(a + 1, 4)]
    print(f"[truth] window={window_start / NS:.3f}..{window_end / NS:.3f}s "
          f"n={len(truth_window)} range_deg={np.array2string(truth_range_deg, precision=1)}")
    print(f"[truth] max pairwise difference_deg="
          f"{np.array2string(pairwise_deg[np.triu_indices(4, 1)], precision=1)}")
    if np.any(truth_range_deg < args.min_truth_range_deg):
        failures.append(f"truth does not move every joint: {truth_range_deg}")
    if not all(independent):
        failures.append("truth joints are not independent (identical motion)")

    # Availability: a controller that freezes or drops most of its messages
    # must fail even if the few it did publish were accurate.
    in_window = [stamp for stamp in controller_stamps
                 if window_start <= stamp <= window_end]
    expected = max(1, int(round((window_end - window_start) / NS * args.expected_hz)))
    availability = min(1.0, len(in_window) / expected)
    print(f"[availability] matched={len(in_window)} expected={expected} "
          f"coverage={availability:.3f} ({args.expected_hz:.0f} Hz, "
          f"end_guard={args.end_guard:.2f}s)")
    if availability < args.coverage:
        failures.append(f"controller availability {availability:.3f} < {args.coverage}")

    # Bracketing truth interpolation at each controller acquisition stamp.
    errors, error_pairs = [], 0
    for stamp, applied in controller:
        if not window_start <= stamp <= window_end:
            continue
        right = bisect.bisect_left(truth_window_stamps, stamp)
        if right == 0 or right == len(truth_window_stamps):
            continue
        t0, p0 = truth_window[right - 1]
        t1, p1 = truth_window[right]
        if t1 == t0 or t1 - t0 > args.max_bracket * NS:
            continue
        alpha = (stamp - t0) / (t1 - t0)
        interpolated = p0 + (p1 - p0) * alpha
        errors.append(np.degrees(applied - interpolated))
        error_pairs += 1
    if error_pairs < args.min_controller_samples:
        failures.append(f"only {error_pairs} bracketed controller/truth pairs "
                        f"(< {args.min_controller_samples})")
        return False, failures
    errors = np.asarray(errors)
    absolute = np.abs(errors)
    p95 = np.percentile(absolute, 95, axis=0)
    coverage = np.mean(absolute <= args.p95_deg, axis=0)
    overall_coverage = float(np.mean(np.all(absolute <= args.p95_deg, axis=1)))
    print(f"[track] pairs={error_pairs} mean_deg={np.array2string(np.mean(absolute, axis=0), precision=2)} "
          f"p95_deg={np.array2string(p95, precision=2)}")
    print(f"[track] tolerance_coverage={np.array2string(coverage, precision=3)} "
          f"all_joints={overall_coverage:.3f} target={args.p95_deg:.2f}deg "
          "(reported, not separately enforced)")
    if np.any(p95 > args.p95_deg):
        failures.append(f"per-joint abs p95 exceeds {args.p95_deg} deg: {p95}")
    return not failures, failures


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=float, default=14.0,
                        help="seconds of motion to collect after all topics are alive")
    parser.add_argument("--warmup", type=float, default=4.0,
                        help="seconds discarded before tracking metrics")
    parser.add_argument("--startup-timeout", type=float, default=30.0)
    parser.add_argument("--p95-deg", type=float, default=2.0)
    parser.add_argument("--coverage", type=float, default=0.90,
                        help="minimum controller availability (tolerance coverage is reported only)")
    parser.add_argument("--expected-hz", type=float, default=50.0,
                        help="nominal controller rate used for availability")
    parser.add_argument("--end-guard", type=float, default=0.3,
                        help="seconds trimmed from truth latest for playout tail")
    parser.add_argument("--pair-coverage", type=float, default=0.90)
    parser.add_argument("--max-stamp-age", type=float, default=5.0)
    parser.add_argument("--max-bracket", type=float, default=0.10)
    parser.add_argument("--min-camera", type=int, default=10)
    parser.add_argument("--min-detections", type=int, default=3)
    parser.add_argument("--min-imu", type=int, default=50)
    parser.add_argument("--min-controller-samples", type=int, default=50)
    parser.add_argument("--min-truth-range-deg", type=float, default=2.0)
    parser.add_argument("--min-pairwise-deg", type=float, default=1.0)
    parser.add_argument("--frame-id", default="camera_optical_frame")
    parser.add_argument("--camera-topic", default="/finger/camera/image_rect")
    parser.add_argument("--info-topic", default="/finger/camera/camera_info")
    parser.add_argument("--detections-topic", default="/finger/tags")
    parser.add_argument("--imu-prefix", default="/finger/imu/link")
    parser.add_argument("--controller-topic", default="/finger/controller/joints")
    parser.add_argument("--truth-topic", default="/finger/sim/ground_truth")
    args = parser.parse_args(argv)

    rclpy.init(args=None)
    node = Acceptance(args)
    ok = node.spin_until(lambda: not node.missing(), args.startup_timeout)
    if not ok:
        gaps = node.missing()
        print(f"[startup] missing topics after {args.startup_timeout:.0f}s: {gaps}", file=sys.stderr)
        node.destroy_node()
        rclpy.shutdown()
        print("RESULT FAIL startup")
        return 1

    print(f"[startup] alive; collecting {args.duration:.0f}s "
          f"(warmup {args.warmup:.0f}s)")
    deadline = time.monotonic() + args.duration
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)

    passed, failures = evaluate(node, args)
    node.destroy_node()
    rclpy.shutdown()
    if passed:
        print("RESULT PASS")
        return 0
    for reason in failures:
        print(f"FAIL: {reason}", file=sys.stderr)
    print("RESULT FAIL")
    return 1


if __name__ == "__main__":
    sys.exit(main())
