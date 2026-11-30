"""Estimate finger joint angles from stamped AprilTag corners and link gyros.

The chain pose is solved by full-chain CAD reprojection of all marker corners;
each link's differential gyro then carries the estimate between camera frames.
Only the primary AprilTag path is provided. The output is published at
``publish_hz`` on the playout stamp ``now - fusion_lag_s``.
"""
from __future__ import annotations

import json
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Imu, JointState

from apriltag_msgs.msg import AprilTagDetectionArray

from .fusion import NS_PER_S, JointFusion
from .solver import JointSolver


def _stamp_ns(header):
    return header.stamp.sec * NS_PER_S + header.stamp.nanosec


class JointEstimator(Node):
    def __init__(self):
        super().__init__("joint_estimator")
        here = Path(__file__).resolve()
        repo = here.parents[4]
        self.declare_parameter("manifest", str(repo / "simulation/models/manifest.json"))
        self.declare_parameter("marker_layout", "")
        self.declare_parameter("imu_mount", str(repo / "simulation/imu_mount_cad_20261123.json"))
        self.declare_parameter("min_decision_margin", 20.0)
        self.declare_parameter("max_reprojection_px", 2.0)
        self.declare_parameter("publish_hz", 50.0)
        self.declare_parameter("fusion_lag_s", 0.20)
        p = lambda name: self.get_parameter(name).value
        self.min_margin = p("min_decision_margin")
        self.lag_ns = int(NS_PER_S * p("fusion_lag_s"))
        if not 0 < self.lag_ns < NS_PER_S:
            raise ValueError("fusion_lag_s must be between 0 and 1 s")
        self.solver = JointSolver(p("manifest"), p("marker_layout"),
                                  float(p("max_reprojection_px")))
        self.names = list(self.solver.names)
        mount = json.loads(Path(p("imu_mount")).read_text())
        by_joint = {channel["joint"]: np.asarray(channel["R_body_sensor"], dtype=float)
                    for channel in mount["channels"]}
        mounts = np.stack([by_joint[name] for name in self.solver.names])
        self.fusion = JointFusion(self.solver.axes, mounts)
        tag_ids = list(self.solver.markers)

        self.info = {}
        self.frames = {}
        self.vision = deque()
        self.last_frame = 0
        self.create_subscription(CameraInfo, "/finger/camera/camera_info", self.on_camera_info,
                                 qos_profile_sensor_data)
        self.create_subscription(AprilTagDetectionArray, "/finger/tags", self.on_april,
                                 qos_profile_sensor_data)
        for j in range(len(self.names)):
            self.create_subscription(Imu, f"/finger/imu/link{j + 1}",
                                     lambda msg, index=j: self.on_imu(msg, index),
                                     qos_profile_sensor_data)
        self.publisher = self.create_publisher(JointState, "/finger/joints", 5)
        self.create_timer(1. / p("publish_hz"), self.publish)
        self.get_logger().info(f"CAD tracking {self.names} using tag IDs {tag_ids}")

    def _current(self, stamp):
        now = time.time_ns()
        return now - NS_PER_S < stamp <= now + 50_000_000

    def _prune_pending(self):
        oldest = time.time_ns() - NS_PER_S
        for pending in (self.info, self.frames):
            for key in tuple(pending):
                if key[0] <= oldest:
                    del pending[key]

    def on_imu(self, msg: Imu, index):
        stamp = _stamp_ns(msg.header)
        if not self._current(stamp) or msg.header.frame_id != f"link{index + 1}_imu":
            return
        gyro = msg.angular_velocity
        accel = msg.linear_acceleration
        self.fusion.imu(index, stamp, np.array([gyro.x, gyro.y, gyro.z]),
                        np.array([accel.x, accel.y, accel.z]))

    def on_camera_info(self, msg: CameraInfo):
        stamp = _stamp_ns(msg.header)
        try:
            p = np.asarray(msg.p, dtype=float).reshape(-1)
        except (TypeError, ValueError):
            return
        if p.size != 12:
            return
        k = p.reshape(3, 4)[:, :3].copy()
        if (self._current(stamp) and msg.width > 1 and msg.height > 1
                and k[0, 0] > 0 and k[1, 1] > 0 and np.all(np.isfinite(k))):
            key = (stamp, msg.header.frame_id)
            self.info[key] = k
            self._prune_pending()
            self._observe(key)

    def on_april(self, msg: AprilTagDetectionArray):
        # AprilTag 3 gives BL, BR, TR, TL in the decoded tag orientation;
        # reverse to the canonical TL, TR, BR, BL pixel order.
        detections = {
            d.id: np.array([(p.x, p.y) for p in reversed(d.corners)], dtype=float)
            for d in sorted(msg.detections, key=lambda det: det.decision_margin)
            if d.hamming == 0 and d.decision_margin >= self.min_margin
        }
        stamp = _stamp_ns(msg.header)
        if self._current(stamp) and stamp > self.last_frame:
            key = (stamp, msg.header.frame_id)
            self.frames[key] = {i: p for i, p in detections.items() if np.isfinite(p).all()}
            self._prune_pending()
            self._observe(key)

    def _observe(self, key):
        if key not in self.info or key not in self.frames:
            return
        k, pixels = self.info.pop(key), self.frames.pop(key)
        stamp = key[0]
        if stamp <= max(self.last_frame, self.fusion.t or 0):
            return
        self.last_frame = stamp
        try:
            obs = self.solver.observe(pixels, k)
        except (ValueError, cv2.error, np.linalg.LinAlgError) as exc:
            self.get_logger().debug(f"invalid optical frame: {exc}")
            return
        if obs is not None:
            self.vision.append((stamp, *obs))

    def publish(self):
        target = time.time_ns() - self.lag_ns
        for pending in (self.info, self.frames):
            for key in tuple(pending):
                if key[0] <= target:
                    del pending[key]
        while self.vision and self.vision[0][0] <= target:
            self.fusion.vision(*self.vision.popleft())
        self.fusion.advance(target)
        if not self.fusion.fresh(target) or self.fusion.t != target:
            return
        msg = JointState()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(target, NS_PER_S)
        msg.header.frame_id = "base"
        msg.name = self.solver.names
        msg.position = np.clip(self.fusion.angle, *self.solver.limits).tolist()
        if self.fusion.velocity is not None:
            msg.velocity = self.fusion.velocity.tolist()
        self.publisher.publish(msg)


def main(argv=None):
    rclpy.init(args=argv)
    node = JointEstimator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
