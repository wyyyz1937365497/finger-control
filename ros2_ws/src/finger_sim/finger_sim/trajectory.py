"""Slow sinusoidal joint command for bench checks.

The mechanism (real or simulated) is disarmed at boot, so this node publishes
``/finger/arm`` first and disarms on shutdown. Amplitudes stay inside the CAD
exploration bounds.
"""
from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float64MultiArray


class Trajectory(Node):
    def __init__(self):
        super().__init__("joint_trajectory")
        self.declare_parameter("amplitude", 0.18)
        self.declare_parameter("period_s", 24.0)
        self.declare_parameter("arm", True)
        self.amplitude = float(self.get_parameter("amplitude").value)
        self.period = float(self.get_parameter("period_s").value)
        self.should_arm = bool(self.get_parameter("arm").value)
        self.phase = [0., 0.7, 1.4, 2.1]
        self.start = self.get_clock().now().nanoseconds * 1e-9
        self.armed = False
        self.arm_publisher = self.create_publisher(Bool, "/finger/arm", 1)
        self.publisher = self.create_publisher(Float64MultiArray, "/finger/motors/cmd_array", 10)
        self.create_timer(0.02, self.tick)
        self.create_timer(1.0, self.ensure_armed)

    def ensure_armed(self):
        if self.should_arm and not self.armed:
            message = Bool()
            message.data = True
            self.arm_publisher.publish(message)
            self.armed = True
            self.get_logger().info("requested arm")

    def tick(self):
        if not self.armed:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        omega = 2. * math.pi / self.period
        msg = Float64MultiArray()
        msg.data = [self.amplitude * math.sin(omega * (now - self.start) + phase)
                    for phase in self.phase]
        self.publisher.publish(msg)

    def shutdown(self):
        message = Bool()
        message.data = False
        self.arm_publisher.publish(message)


def main(argv=None):
    rclpy.init(args=argv)
    node = Trajectory()
    try:
        rclpy.spin(node)
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()
