"""Dispatch one overall finger pose to the four joint controllers.

This node owns no motors and publishes no firmware command. It converts a
desired absolute pose into the per-joint absolute targets (degrees,
forward-positive) and sends them one joint at a time, because the joint nodes
share exclusive ownership of the motor interface. It waits for each joint's
terminal status before commanding the next joint.
"""
from __future__ import annotations

import argparse
import json
from math import isfinite, isnan
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray, String

NAMES = ("J1", "J2", "J3", "J4")
JOINTS = (1, 2, 3, 4)
# Operator-verified ranges for this rig, in FWD-positive degrees.
LIMITS = ((-90., 90.), (-12.3, 32.), (0., 90.), (-10., 90.))
SKIP_DEG = 2.0
ESTIMATE_AGE_S = .5
TERMINAL = {"succeeded", "failed", "rejected"}
PER_JOINT_TIMEOUT_S = 35.


class PoseController(Node):
    def __init__(self):
        super().__init__("pose_controller")
        self.target = None
        self.pending = None
        self.statuses = {j: [] for j in JOINTS}
        self.estimates = {}
        for j in JOINTS:
            self.create_subscription(String, f"/finger/j{j}/target_status",
                                     lambda msg, j=j: self.statuses[j].append(json.loads(msg.data)), 10)
            self.create_subscription(JointState, f"/finger/j{j}/estimate",
                                     lambda msg, j=j: self.estimates.update(
                                         {j: (time.monotonic(), float(msg.position[0]))})
                                     if msg.position else None, 5)
        self.pubs = {j: self.create_publisher(Float64, f"/finger/j{j}/target_deg", 10) for j in JOINTS}
        self.create_subscription(Float64MultiArray, "/finger/pose/target", self.on_target, 10)
        self.status_pub = self.create_publisher(String, "/finger/pose/status", 10)

    @staticmethod
    def jsonable(value):
        if isinstance(value, float):
            return value if isfinite(value) else None
        if isinstance(value, dict):
            return {k: PoseController.jsonable(v) for k, v in value.items()}
        if isinstance(value, (list, tuple)):
            return [PoseController.jsonable(v) for v in value]
        return value

    def report(self, state, message="", results=None):
        record = self.jsonable({"state": state, "target_deg": self.target, "message": message,
                                "results": results or {}})
        self.status_pub.publish(String(data=json.dumps(record, allow_nan=False)))
        self.get_logger().info(f"pose {state}: {message}" if message else f"pose {state}")

    def on_target(self, msg):
        values = list(msg.data)
        if self.target is not None:
            self.report("rejected", "a pose is already active")
            return
        if len(values) != 4 or not all(isnan(v) or isfinite(v) for v in values):
            self.report("rejected", "pose needs four finite degrees or NaN to hold")
            return
        for (lo, hi), value in zip(LIMITS, values):
            if not isnan(value) and not lo <= value <= hi:
                self.report("rejected", f"{value:+.1f}° outside [{lo:+.1f}, {hi:+.1f}]°")
                return
        self.pending = [float(v) for v in values]
        self.report("accepted")

    def wait_status(self, j, target):
        end = time.monotonic() + PER_JOINT_TIMEOUT_S
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=.05)
            for row in self.statuses[j]:
                if (abs(row.get("target_deg", 1e9) - target) < 1e-6
                        and row.get("state") in TERMINAL):
                    self.statuses[j].remove(row)
                    return row
        return None

    def dispatch(self):
        results = {}
        try:
            for j, name, target in zip(JOINTS, NAMES, self.target):
                if isnan(target):
                    results[name] = {"state": "held", "target_deg": None}
                    continue
                estimate = self.estimates.get(j)
                if estimate and time.monotonic() - estimate[0] <= ESTIMATE_AGE_S:
                    if abs(estimate[1] - target) <= SKIP_DEG:
                        results[name] = {"state": "already_there", "estimate_deg": estimate[1]}
                        self.get_logger().info(f"pose {name} already {estimate[1]:+.1f}°")
                        continue
                self.statuses[j].clear()
                self.get_logger().info(f"pose -> {name} {target:+.1f}°")
                self.pubs[j].publish(Float64(data=target))
                row = self.wait_status(j, target)
                if row is None:
                    self.report("failed", f"{name} produced no terminal status", results)
                    return
                results[name] = row
                if row.get("state") != "succeeded":
                    self.report("failed", f"{name}: {row.get('message', row.get('state'))}", results)
                    return
            self.report("succeeded", "all joints confirmed", results)
        except Exception as exc:
            self.report("failed", f"{type(exc).__name__}: {exc}", results)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.parse_args()
    rclpy.init(args=[])
    node = PoseController()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.05)
            if node.pending is not None:
                node.target, node.pending = node.pending, None
                node.dispatch()
                node.target = None
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
