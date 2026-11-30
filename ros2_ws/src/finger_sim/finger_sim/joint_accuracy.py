"""Accuracy of the applied controller state against bracketing sim truth.

Only useful when ``hardware_sim`` runs; on the real bench there is no truth
topic and the node says so once.

For every ``/finger/controller/joints`` message the truth is linearly
interpolated at that message's Unix header stamp (the estimator's acquisition
time), never at "latest".  Messages are held until a later truth sample
arrives, so the comparison is a true bracket.

Reports per-joint absolute p95 and coverage (matched / received).  Also
publishes ``/finger/sim/accuracy`` as Float64MultiArray:
``[p95_J1, p95_J2, p95_J3, p95_J4, coverage, total, matched, pending]``
(p95 in degrees, coverage in 0..1).
"""
from __future__ import annotations

import bisect
import collections

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


def _stamp(msg: JointState) -> float:
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def _vector(msg: JointState):
    index = {name: i for i, name in enumerate(msg.name)}
    try:
        values = [float(msg.position[index[f"J{j}"]]) for j in range(1, 5)]
    except (KeyError, IndexError):
        return None
    values = np.asarray(values, dtype=float)
    return values if np.all(np.isfinite(values)) else None


class JointAccuracy(Node):
    def __init__(self):
        super().__init__("joint_accuracy")
        self.declare_parameter("window", 500)
        self.declare_parameter("report_hz", 1.0)
        self.declare_parameter("history_s", 5.0)
        p = lambda name: self.get_parameter(name).value
        self.history = max(0.5, float(p("history_s")))
        self.truth = collections.deque()       # (stamp, np.array J1..J4)
        self.pending = collections.deque(maxlen=2000)  # controller states awaiting a bracket
        self.errors = collections.deque(maxlen=max(1, int(p("window"))))
        self.total = 0
        self.matched = 0
        self.missing = False
        self.create_subscription(JointState, "/finger/controller/joints",
                                 self.on_state, 10)
        self.create_subscription(JointState, "/finger/sim/ground_truth",
                                 self.on_truth, 10)
        self.publisher = self.create_publisher(
            Float64MultiArray, "/finger/sim/accuracy", 10)
        self.create_timer(1.0 / max(1e-3, float(p("report_hz"))), self.report)
        self.get_logger().info("joint accuracy up")

    # ------------------------------------------------------------------ inputs
    def on_state(self, msg: JointState):
        values = _vector(msg)
        if values is None:
            return
        stamp = _stamp(msg)
        if stamp <= 0.0:
            return
        if not self.truth:
            if not self.missing:
                self.get_logger().info(
                    "no /finger/sim/ground_truth: real bench, nothing to compare")
                self.missing = True
            return
        self.pending.append((stamp, values))
        self.total += 1
        self._drain()

    def on_truth(self, msg: JointState):
        values = _vector(msg)
        if values is None:
            return
        stamp = _stamp(msg)
        if stamp <= 0.0:
            return
        if not self.truth or stamp >= self.truth[-1][0]:
            self.truth.append((stamp, values))
        else:
            self.truth.append((stamp, values))
            self.truth = collections.deque(sorted(self.truth, key=lambda item: item[0]))
        self.missing = False
        self._trim()
        self._drain()

    # ----------------------------------------------------------------- helpers
    def _trim(self):
        cutoff = self.truth[-1][0] - self.history
        while self.truth and self.truth[0][0] < cutoff:
            self.truth.popleft()

    def _drain(self):
        if not self.truth:
            return
        latest = self.truth[-1][0]
        while self.pending and self.pending[0][0] <= latest:
            stamp, values = self.pending.popleft()
            truth_at = self._interpolate(stamp)
            if truth_at is not None:
                self.errors.append(np.degrees(values - truth_at))
                self.matched += 1

    def _interpolate(self, stamp: float):
        if stamp < self.truth[0][0] or stamp > self.truth[-1][0]:
            return None
        stamps = [entry[0] for entry in self.truth]
        index = bisect.bisect_left(stamps, stamp)
        if index == 0:
            return self.truth[0][1]
        if index >= len(self.truth):
            return self.truth[-1][1]
        before_stamp, before = self.truth[index - 1]
        after_stamp, after = self.truth[index]
        if after_stamp <= before_stamp:
            return before
        alpha = (stamp - before_stamp) / (after_stamp - before_stamp)
        return before + alpha * (after - before)

    # ----------------------------------------------------------------- outputs
    def report(self):
        if not self.truth:
            if not self.missing:
                self.get_logger().info(
                    "no /finger/sim/ground_truth: real bench, nothing to compare")
                self.missing = True
            return
        if self.total == 0:
            self.get_logger().info(
                "waiting for /finger/controller/joints",
                throttle_duration_sec=5.0)
            return
        if self.errors:
            recent = np.asarray(self.errors)
            p95 = np.quantile(np.abs(recent), 0.95, axis=0)
        else:
            p95 = np.zeros(4)
        coverage = self.matched / self.total
        message = Float64MultiArray()
        message.data = ([float(value) for value in p95]
                        + [float(coverage), float(self.total),
                           float(self.matched), float(len(self.pending))])
        self.publisher.publish(message)
        self.get_logger().info(
            "p95_deg=" + np.array2string(p95, precision=2)
            + f" coverage={coverage * 100.0:.1f}% samples={self.total}"
            + f" matched={self.matched} pending={len(self.pending)}")


def main(argv=None):
    rclpy.init(args=argv)
    node = JointAccuracy()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
