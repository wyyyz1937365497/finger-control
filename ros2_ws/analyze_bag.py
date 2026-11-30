"""Compare applied controller joints in a bag against simulated ground truth.

    python3 /ws/ros2_ws/analyze_bag.py /ws/ros2_ws/bags/run1

The bag must contain /finger/controller/joints and /finger/sim/ground_truth.
Both are aligned by their *header acquisition stamps* (never the rosbag
reception stamp): truth is linearly interpolated between the two bracketing
samples at each controller stamp.  Prints per-joint RMSE, p95, max, and the
fraction of samples within the 2 deg target.  Runs inside the ROS container
(rosbag2_py).
"""
from __future__ import annotations

import bisect
import sys

import numpy as np
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from sensor_msgs.msg import JointState

NS = 1_000_000_000
JOINTS = tuple(f"J{j}" for j in range(1, 5))
TARGET_DEG = 2.0


def stamp_ns(msg: JointState) -> int:
    return int(msg.header.stamp.sec) * NS + int(msg.header.stamp.nanosec)


def positions(msg: JointState):
    index = {name: i for i, name in enumerate(msg.name)}
    if not all(name in index for name in JOINTS):
        return None
    values = np.asarray([msg.position[index[name]] for name in JOINTS], dtype=float)
    return values if np.all(np.isfinite(values)) else None


def load(path):
    reader = SequentialReader()
    reader.open(StorageOptions(uri=path, storage_id=""),
                ConverterOptions("cdr", "cdr"))
    controller, truth = {}, {}
    while reader.has_next():
        topic, data, _reception_stamp = reader.read_next()
        if topic not in ("/finger/controller/joints", "/finger/sim/ground_truth"):
            continue
        msg = deserialize_message(data, JointState)
        values = positions(msg)
        if values is None:
            continue
        target = controller if topic == "/finger/controller/joints" else truth
        target[stamp_ns(msg)] = values
    return controller, truth


def align(controller, truth):
    truth_items = sorted(truth.items())
    truth_stamps = [stamp for stamp, _ in truth_items]
    pairs = []
    for stamp, applied in sorted(controller.items()):
        right = bisect.bisect_left(truth_stamps, stamp)
        if right == 0 or right == len(truth_stamps):
            continue
        t0, p0 = truth_items[right - 1]
        t1, p1 = truth_items[right]
        if t1 == t0 or t1 - t0 > 100_000_000:
            continue
        alpha = (stamp - t0) / (t1 - t0)
        pairs.append((applied, p0 + (p1 - p0) * alpha))
    return pairs


def main():
    if len(sys.argv) != 2:
        raise SystemExit(__doc__)
    controller, truth = load(sys.argv[1])
    if not truth:
        raise SystemExit("bag has no /finger/sim/ground_truth: recorded on the real bench?")
    if not controller:
        raise SystemExit("bag has no /finger/controller/joints: rebuild/relaunch with joint_view")
    pairs = align(controller, truth)
    if not pairs:
        raise SystemExit("no bracketing controller/truth pairs by header stamp")
    error = np.degrees(np.asarray([a - t for a, t in pairs]))
    absolute = np.abs(error)
    coverage = np.mean(absolute <= TARGET_DEG, axis=0)
    print(f"{len(pairs)} bracketed pairs, header-stamp aligned")
    print(f"{'joint':>6} {'rmse':>7} {'p95':>7} {'max':>7} {f'<={TARGET_DEG:g}deg':>8} {'cov':>6}")
    for index, name in enumerate(JOINTS):
        column = absolute[:, index]
        print(f"{name:>6} {np.sqrt(np.mean(column**2)):7.2f} {np.quantile(column, .95):7.2f}"
              f" {column.max():7.2f} {np.mean(column <= TARGET_DEG) * 100:7.1f}%"
              f" {coverage[index]:6.3f}")
    print(f"overall coverage (all joints <= {TARGET_DEG:g} deg): "
          f"{np.mean(np.all(absolute <= TARGET_DEG, axis=1)):.3f}")


if __name__ == "__main__":
    main()
