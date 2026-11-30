"""Slow sinusoidal joint command for the simulated bench.

The mechanism (real or simulated) is disarmed at boot, so this node publishes
the sim-scoped ``/finger/sim/arm`` first and disarms on shutdown.  Commands go
only to ``/finger/sim/motors/command`` as stamped J1..J4 JointState messages;
the real motor endpoints are never touched.  Amplitudes stay inside the CAD
exploration bounds.
"""
from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

from .contract import SIM_ARM_TOPIC, SIM_COMMAND_TOPIC, command_qos, make_command


class Trajectory(Node):
    def __init__(self):
        super().__init__("joint_trajectory")
        self.declare_parameter("amplitude", 0.18)
        self.declare_parameter("period_s", 24.0)
        self.declare_parameter("arm", True)
        self.declare_parameter("rate_hz", 50.0)
        self.amplitude = float(self.get_parameter("amplitude").value)
        self.period = max(1e-3, float(self.get_parameter("period_s").value))
        self.should_arm = bool(self.get_parameter("arm").value)
        self.rate = max(1.0, float(self.get_parameter("rate_hz").value))
        self.phase = [0.0, 0.7, 1.4, 2.1]
        self.start = self.get_clock().now().nanoseconds * 1e-9
        self.armed = False
        self.arm_publisher = self.create_publisher(Bool, SIM_ARM_TOPIC, 1)
        self.publisher = self.create_publisher(
            JointState, SIM_COMMAND_TOPIC, command_qos())
        self.create_timer(1.0 / self.rate, self.tick)
        self.create_timer(1.0, self.ensure_armed)

    def ensure_armed(self):
        if (not self.should_arm or self.armed
                or self.arm_publisher.get_subscription_count() == 0):
            return
        message = Bool()
        message.data = True
        self.arm_publisher.publish(message)
        self.armed = True
        self.get_logger().info("requested arm")

    def tick(self):
        if not self.armed:
            return
        now = self.get_clock().now()
        now_s = now.nanoseconds * 1e-9
        omega = 2.0 * math.pi / self.period
        positions = [self.amplitude * math.sin(omega * (now_s - self.start) + phase)
                     for phase in self.phase]
        self.publisher.publish(make_command(positions, stamp=now.to_msg()))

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
