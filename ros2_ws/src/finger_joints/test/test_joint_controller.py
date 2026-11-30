import json
from math import radians
import time
from types import SimpleNamespace
import unittest

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, String

from finger_joints.joint_controller import (
    JointController, drive_step, extrapolate, feedback_mode, target_reached,
)


class ContinuousDriveTest(unittest.TestCase):
    def test_only_overlapping_sensor_outage_triggers_feedback_stop(self):
        self.assertEqual(feedback_mode(True, False, 6., None), ("imu", None))
        self.assertEqual(feedback_mode(False, True, 7., None), ("camera", None))
        self.assertEqual(feedback_mode(False, False, 8., None), ("hold", 8.))
        self.assertEqual(feedback_mode(False, False, 8.79, 8.), ("hold", 8.))
        self.assertEqual(feedback_mode(False, True, 8.79, 8.), ("camera", None))
        self.assertEqual(feedback_mode(False, False, 9., None), ("hold", 9.))
        self.assertEqual(feedback_mode(False, False, 9.81, 9.), ("stop", 9.))

    def test_agreeing_absolute_sensors_can_confirm_zero_inside_visual_dead_zone(self):
        self.assertTrue(target_reached(*map(radians, (-5.65, -.84, 1.93, 0))))
        self.assertFalse(target_reached(*map(radians, (-8, -.84, 1.93, 0))))
        self.assertFalse(target_reached(*map(radians, (-5.65, -.84, 7, 0))))

    def test_uses_post_playout_gyro_and_rejects_a_gap(self):
        rate, bias = radians(42), radians(2)
        tail = [(k * 10_000_000, rate) for k in range(1, 26)]
        angle, speed = extrapolate(0., bias, 0, rate, tail, 250_000_000)
        self.assertAlmostEqual(angle, radians(10))
        self.assertAlmostEqual(speed, radians(40))
        self.assertIsNone(extrapolate(0., bias, 0, rate, tail[10:], 250_000_000))
        self.assertIsNone(extrapolate(0., bias, 0, rate, tail, 400_000_000))

    def test_moves_continuously_then_stops_before_the_target_or_travel_edge(self):
        target, bounds = radians(90), (0., radians(98))
        stop, lookahead = drive_step(radians(45), radians(55), target, 1, bounds)
        self.assertFalse(stop)
        self.assertGreater(lookahead, .05)
        self.assertTrue(drive_step(radians(87), radians(55), target, 1, bounds)[0])
        self.assertTrue(drive_step(radians(96), radians(55), radians(98), 1, bounds)[0])
        self.assertFalse(drive_step(radians(100), 0., target, -1, bounds)[0])
        with self.assertRaisesRegex(RuntimeError, 'outside verified travel'):
            drive_step(radians(108), 0., target, -1, bounds)


class JointControllerTest(unittest.TestCase):
    def setUp(self):
        rclpy.init(domain_id=191)
        self.addCleanup(rclpy.try_shutdown)
        self.probe = Node('controller_contract_test')
        self.addCleanup(self.probe.destroy_node)

    def controller(self, joint, travel):
        cal = SimpleNamespace(joint=joint, imu_links=tuple(range(max(1, joint - 1), joint + 1)),
                              axis=np.array([0., 1., 0.]), child_bias=np.zeros(3))
        node = JointController(cal, travel)
        self.addCleanup(node.destroy_node)
        self.addCleanup(node.release_motors)
        return node

    def test_j1_fixed_base_needs_no_nonexistent_imu(self):
        j1 = self.controller(1, (0., radians(94)))
        self.assertTrue(j1.parent_ok(time.time_ns()))
        self.assertEqual(j1.count_subscribers('/finger/imu/link0'), 0)
        self.assertEqual(j1.count_subscribers('/finger/imu/link1'), 1)

    def test_motor_lease_is_shared_across_joint_nodes(self):
        j3 = self.controller(3, (0., radians(98)))
        j4 = self.controller(4, (0., radians(85)))
        j3.acquire_motors()
        with self.assertRaisesRegex(RuntimeError, 'motor interface is busy'):
            j4.acquire_motors()
        j3.release_motors()
        j4.acquire_motors()

    def test_out_of_travel_and_busy_targets_are_not_queued(self):
        controller = self.controller(3, (0., radians(98)))
        publisher = self.probe.create_publisher(Float64, '/finger/j3/target_deg', 10)
        events = []
        self.probe.create_subscription(String, '/finger/j3/target_status',
                                       lambda msg: events.append(json.loads(msg.data)), 10)

        def wait_until(predicate):
            end = time.monotonic() + 1.5
            while time.monotonic() < end and not predicate():
                rclpy.spin_once(controller, timeout_sec=.01)
                rclpy.spin_once(self.probe, timeout_sec=.01)
            self.assertTrue(predicate())

        wait_until(lambda: publisher.get_subscription_count() and controller.result.get_subscription_count())
        for i, (target, state) in enumerate(((99., 'rejected'), (90., 'accepted'), (0., 'rejected')), 1):
            publisher.publish(Float64(data=target))
            wait_until(lambda: len(events) >= i)
            self.assertEqual((events[-1]['target_deg'], events[-1]['state']), (target, state))
        self.assertEqual(controller.goal, 90.)
        self.assertEqual(self.probe.count_publishers('/finger/motors/command'), 0)
