"""Live accuracy of the estimated joints against simulated ground truth.

Only useful when ``hardware_sim`` runs; on the real bench there is no truth
topic and the node says so once.
"""
from __future__ import annotations

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class JointAccuracy(Node):
    def __init__(self):
        super().__init__("joint_accuracy")
        self.estimate = None
        self.truth = None
        self.errors = []
        self.create_subscription(JointState, "/finger/joints", self.on_estimate, 10)
        self.create_subscription(JointState, "/finger/sim/ground_truth", self.on_truth, 10)
        self.create_timer(1.0, self.report)
        self.missing = False

    def on_estimate(self, msg: JointState):
        index = {name: i for i, name in enumerate(msg.name)}
        values = [msg.position[index[f"J{j}"]] if f"J{j}" in index else np.nan
                  for j in range(1, 5)]
        self.estimate = np.array(values, dtype=float)

    def on_truth(self, msg: JointState):
        index = {name: i for i, name in enumerate(msg.name)}
        self.truth = np.array([msg.position[index[f"J{j}"]] for j in range(1, 5)])

    def report(self):
        if self.truth is None:
            if not self.missing:
                self.get_logger().info("no /finger/sim/ground_truth: real bench, nothing to compare")
                self.missing = True
            return
        if self.estimate is None or np.any(np.isnan(self.estimate)):
            self.get_logger().info("waiting for the estimator")
            return
        self.errors.append(np.degrees(self.estimate - self.truth))
        recent = np.asarray(self.errors[-30:])
        p95 = np.quantile(np.abs(recent), .95, axis=0)
        self.get_logger().info(
            "err_deg now=" + np.array2string(np.degrees(self.estimate - self.truth), precision=1)
            + " p95=" + np.array2string(p95, precision=1))


def main(argv=None):
    rclpy.init(args=argv)
    node = JointAccuracy()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
