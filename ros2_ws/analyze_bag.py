"""Compare an estimated-joint bag against simulated ground truth.

    python3 /ws/ros2_ws/analyze_bag.py /ws/ros2_ws/bags/smoke

Prints per-joint RMSE/p95/max in degrees and the fraction of frames whose
error exceeds 5 degrees. Runs inside the ROS container (rosbag2_py).
"""
from __future__ import annotations

import sys

import numpy as np
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from sensor_msgs.msg import JointState


def load(path):
    reader = SequentialReader()
    reader.open(StorageOptions(uri=path, storage_id=""),
                ConverterOptions("cdr", "cdr"))
    estimate, truth = {}, {}
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic not in ("/finger/joints", "/finger/sim/ground_truth"):
            continue
        msg = deserialize_message(data, JointState)
        values = dict(zip(msg.name, msg.position))
        target = estimate if topic == "/finger/joints" else truth
        target[stamp] = np.array([values.get(f"J{j}", np.nan) for j in range(1, 5)])
    return estimate, truth


def main():
    if len(sys.argv) != 2:
        raise SystemExit(__doc__)
    estimate, truth = load(sys.argv[1])
    if not truth:
        raise SystemExit("bag has no ground truth: recorded on the real bench?")
    pairs = []
    truth_keys = sorted(truth)
    for stamp, value in sorted(estimate.items()):
        nearest = min(truth_keys, key=lambda k: abs(k - stamp))
        if abs(nearest - stamp) < 30_000_000:      # 30 ms in ns
            pairs.append((value, truth[nearest]))
    if not pairs:
        raise SystemExit("no time-aligned estimate/truth pairs")
    error = np.degrees(np.array([e - t for e, t in pairs]))
    names = [f"J{j}" for j in range(1, 5)]
    print(f"{len(pairs)} aligned pairs")
    print(f"{'joint':>6} {'rmse':>7} {'p95':>7} {'max':>7} {'>5deg':>7}")
    for index, name in enumerate(names):
        column = np.abs(error[:, index])
        print(f"{name:>6} {np.sqrt(np.mean(column**2)):7.2f} {np.quantile(column, .95):7.2f}"
              f" {column.max():7.2f} {np.mean(column > 5.) * 100:6.1f}%")


if __name__ == "__main__":
    main()
