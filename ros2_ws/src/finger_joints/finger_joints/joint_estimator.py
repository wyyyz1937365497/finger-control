"""Joint estimator node: adjacent tags give the angle, one gyro per link keeps
it moving between camera frames.

Inputs
  /finger/tags                apriltag_msgs/AprilTagDetectionArray
  /finger/imu/link1..link4    sensor_msgs/Imu (angular_velocity, linear_acceleration)

Output
  /finger/joints              sensor_msgs/JointState, radians, J1..J4
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Imu, JointState

from apriltag_msgs.msg import AprilTagDetectionArray

from .fusion import DEG2RAD, RAD2DEG, HingeFilter
from .solver import JointSolver


def _unit(v):
    return v / max(float(np.linalg.norm(v)), 1e-12)


class JointEstimator(Node):
    def __init__(self):
        super().__init__("joint_estimator")
        here = Path(__file__).resolve()
        default_ws = here.parents[3]
        self.declare_parameter("manifest", str(default_ws.parent / "simulation/models/manifest.json"))
        self.declare_parameter("joint_reference",
                               str(default_ws / "src/finger_bringup/config/joint_reference.json"))
        self.declare_parameter("imu_mount", str(default_ws.parent / "simulation/imu_mount_cad_20261123.json"))
        self.declare_parameter("image_size", [960, 720])
        self.declare_parameter("publish_hz", 50.0)
        self.declare_parameter("auto_sign", True)
        self.declare_parameter("use_imu", True)
        self.declare_parameter("sign", [1.0, 1.0, 1.0, 1.0])

        p = lambda name: self.get_parameter(name).value
        self.solver = JointSolver(p("manifest"), p("joint_reference"))
        self.size = tuple(int(v) for v in p("image_size"))
        self.auto_sign = bool(p("auto_sign"))
        self.sign = np.asarray(p("sign"), dtype=float)

        axes = {j: _unit(np.asarray(self.solver.manifest["joints"][j - 1]["axis_direction_cad"]))
                for j in range(1, 5)}
        mount = json.loads(Path(p("imu_mount")).read_text())
        self.channel_of = {}
        projections = {}
        for channel in mount["channels"]:
            joint = int(str(channel["joint"])[1:])
            rotation = np.asarray(channel["R_body_sensor"], dtype=float)
            # One hinge reads one gyro: the projection is a 3-vector in that
            # sensor's frame, not a 4-channel mixing matrix.
            projection = rotation.T @ axes[joint]
            projections[joint] = projection
            self.channel_of[joint] = channel["channel"]
        self.filters = {j: HingeFilter(projections[j]) for j in range(1, 5)}
        self.joint_channel = {j: self.channel_of[j] for j in range(1, 5)}

        # Absolute body rates are not hinge rates: a distal link carries its
        # parents' motion too. The parent link's IMU subtracts that, leaving
        # only this joint's rotation (J1 has no parent IMU; the base is fixed).
        self.latest_gyro = {}
        self.correlation = np.zeros(4)
        self.samples = np.zeros(4, dtype=int)
        self.sign_known = np.zeros(4, dtype=bool)
        self.previous_optical = np.full(4, np.nan)
        self.last_optical = np.full(4, np.nan)

        self.create_subscription(AprilTagDetectionArray, "/finger/tags", self.on_tags,
                                 qos_profile_sensor_data)
        self.create_subscription(CameraInfo, "/finger/camera/camera_info", self.on_camera_info,
                                 qos_profile_sensor_data)
        self.use_imu = bool(p("use_imu"))
        if self.use_imu:
            for j in range(1, 5):
                self.create_subscription(Imu, f"/finger/imu/link{j}",
                                         lambda msg, joint=j: self.on_imu(msg, joint),
                                         qos_profile_sensor_data)
        self.publisher = self.create_publisher(JointState, "/finger/joints", 10)
        self.create_timer(1. / float(p("publish_hz")), self.publish)
        self.get_logger().info(
            f"joint estimator up: tags={self.solver.tags} channels={self.joint_channel}")

    # ------------------------------------------------------------------ inputs
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_camera_info(self, msg: CameraInfo):
        """Adopt the live calibration instead of the CAD model's nominal one."""
        k = np.asarray(msg.k, dtype=float).reshape(3, 3)
        if msg.width > 1 and msg.height > 1:
            self.size = (int(msg.width), int(msg.height))
        if not np.allclose(k, self.solver.K):
            self.solver.K = k
            self.solver.distortion = np.asarray(msg.d, dtype=float)
            self.get_logger().info(f"camera calibration adopted for {self.size}")

    def on_imu(self, msg: Imu, joint: int):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        gyro = np.array([msg.angular_velocity.x, msg.angular_velocity.y,
                         msg.angular_velocity.z])
        accel = np.array([msg.linear_acceleration.x, msg.linear_acceleration.y,
                          msg.linear_acceleration.z])
        parent = self.latest_gyro.get(joint - 1)
        relative = gyro
        if parent is not None and abs(stamp - parent[0]) < 0.03:
            relative = gyro - parent[1]
        self.latest_gyro[joint] = (stamp, gyro)
        self.filters[joint].propagate(stamp, relative, accel)

    def on_tags(self, msg: AprilTagDetectionArray):
        # apriltag_ros publishes ``float64[8] corners`` copied straight from the
        # detector, i.e. pixels in TL,TR,BR,BL order. Some forks use a Point[]
        # and normalise; accept both and never trust a flag.
        raw = {}
        for detection in msg.detections:
            try:
                corners = np.asarray(detection.corners, dtype=float).reshape(4, 2)
            except (TypeError, ValueError):
                corners = np.array([[p.x, p.y] for p in detection.corners], dtype=float)
            raw[int(detection.id)] = corners
        detections = raw
        if raw and max(float(np.max(np.abs(v))) for v in raw.values()) <= 1.5:
            scale = np.array(self.size, dtype=float)
            detections = {i: v * scale for i, v in raw.items()}
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp <= 0.:
            stamp = self.now()
        # The mirrored PnP branch is more than 60 deg away and the solver
        # already rejects it; feeding the previous angle back in let one bad
        # frame lock the estimator onto the wrong branch.
        try:
            angles, _ = self.solver.observe(detections)
        except ValueError as error:
            self.get_logger().debug(f"tags rejected: {error}")
            return
        for index, j in enumerate(range(1, 5)):
            angle = angles[j]
            if np.isnan(self.previous_optical[index]):
                pass
            else:
                filt = self.filters[j]
                change = angle - self.previous_optical[index]
                self.correlation[index] += filt.rate_rad_s * change * DEG2RAD
                self.samples[index] += 1
                if (self.auto_sign and not self.sign_known[index] and self.samples[index] >= 8
                        and abs(self.correlation[index]) > .02):
                    self.sign_known[index] = True
                    if self.correlation[index] < 0:
                        filt.projection = -filt.projection
                        filt.reset_anchor()
                        self.get_logger().warn(f"J{j}: flipped gyro axis sign")
            self.previous_optical[index] = angle
            self.last_optical[index] = angle
            self.filters[j].correct(angle, stamp)

    # ----------------------------------------------------------------- outputs
    def publish(self):
        now = self.now()
        positions = []
        for index, j in enumerate(range(1, 5)):
            value = self.filters[j].angle_deg(now) if self.use_imu else None
            if value is None:
                value = self.last_optical[index]
            positions.append(math.nan if value is None else
                             float(value) * self.sign[index] * DEG2RAD)
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ["J1", "J2", "J3", "J4"]
        msg.position = positions
        msg.velocity = [float(self.filters[j].rate_rad_s) for j in range(1, 5)]
        self.publisher.publish(msg)


def main(argv=None):
    rclpy.init(args=argv)
    node = JointEstimator()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
