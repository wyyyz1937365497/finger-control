import json
from math import degrees, isfinite, isnan, radians
import time
from types import SimpleNamespace
import unittest

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64, Float64MultiArray, String
from std_srvs.srv import Trigger

from finger_joints.joint_controller import LAG, POSE_LEASE, JointController, stamp_ns
from finger_joints.pose_controller import PoseController


class JointControllerTest(unittest.TestCase):
    def setUp(self):
        rclpy.init(domain_id=191)
        self.addCleanup(rclpy.try_shutdown)
        self.probe = Node('controller_contract_test')
        self.addCleanup(self.probe.destroy_node)
        self.armed_pub = self.probe.create_publisher(Bool, '/finger/motors/armed', 10)
        self.fault_pub = self.probe.create_publisher(Bool, '/finger/motors/fault', 10)
        self.estimate_pubs = [
            self.probe.create_publisher(JointState, f'/finger/j{joint}/estimate', 5)
            for joint in range(1, 5)]

    def controller(self, joint, travel, sign=1.):
        cal = SimpleNamespace(joint=joint, imu_links=tuple(range(max(1, joint - 1), joint + 1)),
                              axis=np.array([0., 1., 0.]), child_bias=np.zeros(3),
                              parent_bias=np.zeros(3), parent_gravity=np.array([1., 0., 0.]),
                              forward_motor_sign=sign)
        node = JointController(cal, travel)
        if travel is not None:
            for timer in node.timers:
                timer.cancel()
        self.addCleanup(node.destroy_node)
        return node

    def spin_until(self, controller, predicate, timeout=1.5):
        end = time.monotonic() + timeout
        while time.monotonic() < end and not predicate():
            rclpy.spin_once(controller, timeout_sec=.01)
            rclpy.spin_once(self.probe, timeout_sec=.01)
        self.assertTrue(predicate())

    def spin_for(self, controller, duration=.15):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            rclpy.spin_once(controller, timeout_sec=.01)
            rclpy.spin_once(self.probe, timeout_sec=.01)

    def set_motion(self, controller, armed=True, fault=False):
        self.spin_until(controller, lambda: self.armed_pub.get_subscription_count() == 1
                        and self.fault_pub.get_subscription_count() == 1)
        self.armed_pub.publish(Bool(data=armed))
        self.fault_pub.publish(Bool(data=fault))
        self.spin_until(controller, lambda: controller.motion_enabled() == (armed and not fault))

    def setpoint_sinks(self):
        sinks = [[] for _ in range(4)]
        for sink in sinks:
            self.probe.create_subscription(
                JointState, '/finger/pose/setpoint',
                lambda msg, sink=sink: sink.append(msg), 10)
        return sinks

    @staticmethod
    def finite_setpoints(sinks):
        return [message for sink in sinks for message in sink
                if any(isfinite(value) for value in message.position)]

    @staticmethod
    def dispatched(sinks):
        return all(any(any(isfinite(value) for value in message.position)
                       for message in sink) for sink in sinks)

    def pose_setup(self, travel):
        sinks = self.setpoint_sinks()
        statuses, arms = [], []
        self.probe.create_subscription(
            String, '/finger/pose/status',
            lambda msg: statuses.append(json.loads(msg.data)), 10)
        self.probe.create_subscription(Bool, '/finger/arm',
                                       lambda msg: arms.append(msg.data), 10)
        target = self.probe.create_publisher(Float64MultiArray, '/finger/pose/target', 10)
        controller = PoseController(travel)
        self.addCleanup(controller.destroy_node)
        self.spin_until(controller, lambda: target.get_subscription_count() == 1
                        and controller.setpoints.get_subscription_count() == len(sinks)
                        and self.probe.count_publishers('/finger/arm') == 1
                        and all(pub.get_subscription_count() == 1
                                for pub in self.estimate_pubs))
        self.spin_for(controller, .05)
        return controller, target, statuses, arms, sinks

    def group_flags(self, controller, armed=False, fault=False):
        for _ in range(3):
            self.armed_pub.publish(Bool(data=armed))
            self.fault_pub.publish(Bool(data=fault))
            self.spin_for(controller, .05)

    def publish_estimates(self, controller, angles, ages=None):
        now = time.time_ns()
        for joint, angle in enumerate(angles, 1):
            if angle is None:
                continue
            age = 0. if ages is None else ages[joint - 1]
            message = JointState(name=[f'J{joint}'], position=[angle])
            stamp = now - int(age * 1e9)
            message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
            self.estimate_pubs[joint - 1].publish(message)
        self.spin_for(controller, .1)

    def wait_state(self, controller, statuses, state, start=0, timeout=1.5):
        self.spin_until(controller, lambda: any(
            record['state'] == state for record in statuses[start:]), timeout)

    def test_group_target_arms_only_after_validation_then_dispatches_when_armed(self):
        controller, target, statuses, arms, sinks = self.pose_setup(
            [(-90., 90.), (-10., 70.), (0., 45.), (0., 45.)])
        self.group_flags(controller)

        target.publish(Float64MultiArray(data=[10., 5., 99., 20.]))
        self.wait_state(controller, statuses, 'rejected')
        self.assertEqual(arms, [])
        self.assertEqual(self.finite_setpoints(sinks), [])

        target.publish(Float64MultiArray(data=[float('nan')] * 4))
        self.spin_until(controller, lambda: len(statuses) >= 2)
        self.assertEqual(statuses[-1]['state'], 'released')
        self.assertEqual(arms, [])
        self.assertEqual(self.finite_setpoints(sinks), [])

        angles = [radians(2.), radians(-3.), radians(7.), radians(1.)]
        self.publish_estimates(controller, angles)
        target.publish(Float64MultiArray(data=[10., 5., 20., 20.]))
        self.wait_state(controller, statuses, 'arming')
        self.publish_estimates(controller, angles)
        self.spin_until(controller, lambda: arms == [True])
        self.spin_for(controller, .1)
        self.assertEqual(self.finite_setpoints(sinks), [])
        self.assertNotIn('accepted', [record['state'] for record in statuses])

        self.publish_estimates(controller, angles)
        self.armed_pub.publish(Bool(data=True))
        self.fault_pub.publish(Bool(data=False))
        self.spin_until(controller, lambda: self.dispatched(sinks))
        self.wait_state(controller, statuses, 'accepted')
        accepted = next(record for record in statuses if record['state'] == 'accepted')
        for actual, expected in zip(accepted['start_deg'], (2., -3., 7., 1.)):
            self.assertAlmostEqual(actual, expected)
        for actual, expected in zip(accepted['delta_deg'], (8., 8., 13., 19.)):
            self.assertAlmostEqual(actual, expected)
        first = [next(message for message in sink
                      if any(isfinite(value) for value in message.position))
                 for sink in sinks]
        self.assertEqual(len({stamp_ns(message) for message in first}), 1)
        self.assertEqual(accepted['active_joint'], 'J1')
        self.assertEqual(accepted['results']['J1']['state'], 'tracking')
        for queued in ('J2', 'J3', 'J4'):
            self.assertEqual(accepted['results'][queued]['state'], 'queued')
        for message in first:
            self.assertAlmostEqual(message.position[0], radians(10.))
            self.assertTrue(all(isnan(v) for v in message.position[1:]))
        self.assertEqual(arms, [True])
        for message in self.finite_setpoints(sinks):
            self.assertEqual(stamp_ns(message), stamp_ns(first[0]))
            self.assertAlmostEqual(message.position[0], radians(10.))
            self.assertTrue(all(isnan(v) for v in message.position[1:]))

    def test_read_only_group_target_does_not_arm(self):
        controller, target, statuses, arms, sinks = self.pose_setup([None] * 4)
        self.group_flags(controller)
        target.publish(Float64MultiArray(data=[10., 5., 20., 20.]))
        self.wait_state(controller, statuses, 'rejected')
        self.assertIn('outside configured travel', statuses[-1]['message'])
        self.spin_for(controller, .1)
        self.assertEqual(arms, [])
        self.assertEqual(self.finite_setpoints(sinks), [])

    def test_faulted_group_target_does_not_arm_and_healthy_request_recovers(self):
        controller, target, statuses, arms, sinks = self.pose_setup(
            [(-90., 90.), (-10., 70.), (0., 45.), (0., 45.)])
        self.group_flags(controller, fault=True)
        angles = [radians(2.), radians(-3.), radians(7.), radians(1.)]
        self.publish_estimates(controller, angles)
        target.publish(Float64MultiArray(data=[10., 5., 20., 20.]))
        self.wait_state(controller, statuses, 'rejected')
        self.assertEqual(arms, [])
        self.assertEqual(self.finite_setpoints(sinks), [])

        self.group_flags(controller, fault=False)
        self.publish_estimates(controller, angles)
        target.publish(Float64MultiArray(data=[10., 5., 20., 20.]))
        self.wait_state(controller, statuses, 'arming')
        self.publish_estimates(controller, angles)
        self.spin_until(controller, lambda: arms == [True])
        self.publish_estimates(controller, angles)
        self.armed_pub.publish(Bool(data=True))
        self.fault_pub.publish(Bool(data=False))
        self.spin_until(controller, lambda: self.dispatched(sinks))
        self.wait_state(controller, statuses, 'accepted')

    def test_manual_stop_cancels_pending_arm_without_dispatch(self):
        controller, target, statuses, arms, sinks = self.pose_setup(
            [(-90., 90.), (-10., 70.), (0., 45.), (0., 45.)])
        requests = []

        def stop(request, response):
            requests.append(request)
            response.success = True
            response.message = 'stopped'
            return response

        self.probe.create_service(Trigger, '/finger/stop', stop)
        self.spin_until(controller, lambda: controller.stop_client.service_is_ready())
        self.group_flags(controller)
        angles = [radians(2.), radians(-3.), radians(7.), radians(1.)]
        self.publish_estimates(controller, angles)
        target.publish(Float64MultiArray(data=[10., 5., 20., 20.]))
        self.wait_state(controller, statuses, 'arming')
        self.publish_estimates(controller, angles)
        self.spin_until(controller, lambda: arms == [True])
        self.spin_for(controller, .05)

        stop_pub = self.probe.create_publisher(Bool, '/finger/pose/stop', 10)
        self.spin_until(controller, lambda: stop_pub.get_subscription_count() == 1)
        stop_pub.publish(Bool(data=True))
        self.spin_until(controller, lambda: requests)
        self.wait_state(controller, statuses, 'stopped')

        self.armed_pub.publish(Bool(data=True))
        self.fault_pub.publish(Bool(data=False))
        self.spin_for(controller, .2)
        self.assertEqual(arms, [True])
        self.assertEqual(self.finite_setpoints(sinks), [])
        self.assertNotIn('accepted', [record['state'] for record in statuses])

    def test_release_cancels_pending_arm_and_new_request_arms_again(self):
        controller, target, statuses, arms, sinks = self.pose_setup(
            [(-90., 90.), (-10., 70.), (0., 45.), (0., 45.)])
        self.group_flags(controller)
        angles = [radians(2.), radians(-3.), radians(7.), radians(1.)]
        self.publish_estimates(controller, angles)
        target.publish(Float64MultiArray(data=[10., 5., 20., 20.]))
        self.wait_state(controller, statuses, 'arming')
        self.publish_estimates(controller, angles)
        self.spin_until(controller, lambda: arms == [True])

        mark = len(statuses)
        target.publish(Float64MultiArray(data=[float('nan')] * 4))
        self.wait_state(controller, statuses, 'released', mark)
        self.armed_pub.publish(Bool(data=True))
        self.fault_pub.publish(Bool(data=False))
        self.spin_for(controller, .2)
        self.assertEqual(self.finite_setpoints(sinks), [])
        self.assertNotIn('accepted', [record['state'] for record in statuses])

        self.group_flags(controller, armed=False, fault=False)
        self.publish_estimates(controller, angles)
        mark = len(statuses)
        target.publish(Float64MultiArray(data=[10., 5., 20., 20.]))
        self.wait_state(controller, statuses, 'arming', mark)
        self.publish_estimates(controller, angles)
        self.spin_until(controller, lambda: arms == [True, True])
        self.publish_estimates(controller, angles)
        self.armed_pub.publish(Bool(data=True))
        self.fault_pub.publish(Bool(data=False))
        self.spin_until(controller, lambda: self.dispatched(sinks))
        self.wait_state(controller, statuses, 'accepted', mark)
        self.assertEqual(self.finite_setpoints(sinks)[0].position[0], radians(10.))

    def test_pending_arm_expires_without_confirmation(self):
        controller, target, statuses, arms, sinks = self.pose_setup(
            [(-90., 90.), (-10., 70.), (0., 45.), (0., 45.)])
        self.group_flags(controller)
        angles = [radians(2.), radians(-3.), radians(7.), radians(1.)]
        self.publish_estimates(controller, angles)
        mark = len(statuses)
        target.publish(Float64MultiArray(data=[10., 5., 20., 20.]))
        self.wait_state(controller, statuses, 'arming', mark)
        self.publish_estimates(controller, angles)
        self.spin_until(controller, lambda: arms == [True])
        self.wait_state(controller, statuses, 'rejected', mark, timeout=3.4)

        self.armed_pub.publish(Bool(data=True))
        self.fault_pub.publish(Bool(data=False))
        self.spin_for(controller, .2)
        self.assertEqual(arms, [True])
        self.assertEqual(self.finite_setpoints(sinks), [])
        self.assertNotIn('accepted', [record['state'] for record in statuses])

    def test_late_result_subscriber_sees_rejected_pending_arm_diagnosis(self):
        controller, target, statuses, arms, sinks = self.pose_setup(
            [(-90., 90.), (-10., 70.), (0., 45.), (0., 45.)])
        self.group_flags(controller)
        angles = [radians(3.), radians(-4.), radians(8.), radians(2.)]
        self.publish_estimates(controller, angles)
        mark = len(statuses)
        target.publish(Float64MultiArray(data=[10., float('nan'), 20., 20.]))
        self.wait_state(controller, statuses, 'arming', mark)
        self.spin_until(controller, lambda: arms == [True])
        end = time.monotonic() + 3.4
        while time.monotonic() < end and not any(
                record['state'] == 'rejected' for record in statuses[mark:]):
            self.publish_estimates(controller, angles)
        self.wait_state(controller, statuses, 'rejected', mark, timeout=.5)
        self.assertEqual(self.finite_setpoints(sinks), [])

        # Arming must not replace the retained terminal record.
        self.group_flags(controller)
        self.publish_estimates(controller, angles)
        mark = len(statuses)
        target.publish(Float64MultiArray(data=[10., 5., 20., 20.]))
        self.wait_state(controller, statuses, 'arming', mark)

        results = []
        self.probe.create_subscription(
            String, '/finger/pose/result',
            lambda msg: results.append(json.loads(msg.data)),
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.spin_until(controller, lambda: results)
        result = results[-1]
        self.assertEqual(result['state'], 'rejected')
        self.assertIn('timed out', result['message'])
        self.assertEqual(result['target_deg'], [10., None, 20., 20.])
        self.assertEqual(result['results']['J2']['state'], 'skipped')
        for name, target_deg, estimate in zip(
                ('J1', 'J3', 'J4'), (10., 20., 20.), (angles[0], angles[2], angles[3])):
            axis = result['results'][name]
            self.assertEqual(axis['state'], 'not_dispatched')
            self.assertAlmostEqual(axis['estimate_deg'], degrees(estimate), delta=.1)
            self.assertAlmostEqual(axis['error_deg'], target_deg - degrees(estimate), delta=.1)
        self.assertTrue(arms and all(arms))

    def test_missing_or_stale_estimates_do_not_arm_and_state_reports_nan(self):
        controller, target, statuses, arms, sinks = self.pose_setup(
            [(-90., 90.), (-10., 70.), (0., 45.), (0., 45.)])
        states = []
        self.probe.create_subscription(JointState, '/finger/pose/state', states.append, 5)
        self.spin_until(controller, lambda: states)
        self.group_flags(controller)
        self.publish_estimates(controller, [radians(2.), None, radians(7.), radians(1.)],
                               ages=[0., 0., 0., 2.])
        self.spin_until(controller, lambda: any(
            list(message.name) == ['J1', 'J2', 'J3', 'J4']
            and all(isnan(value) for value in message.position[1::2])
            and abs(message.position[0] - radians(2.)) < 1e-9
            and abs(message.position[2] - radians(7.)) < 1e-9
            for message in states))

        target.publish(Float64MultiArray(data=[10., 5., 20., 20.]))
        self.wait_state(controller, statuses, 'rejected')
        self.assertIn('fresh angle estimate', statuses[-1]['message'])
        self.assertEqual(arms, [])
        self.assertEqual(self.finite_setpoints(sinks), [])

    def test_j1_fixed_base_needs_no_nonexistent_imu(self):
        j1 = self.controller(1, (0., radians(94)))
        self.assertTrue(j1.parent_ok(time.time_ns()))
        self.assertEqual(j1.count_subscribers('/finger/imu/link0'), 0)
        self.assertEqual(j1.count_subscribers('/finger/imu/link1'), 1)

    def test_target_requires_fresh_arming_and_nan_clears_it(self):
        controller = self.controller(3, (0., radians(98)))
        events = []
        self.probe.create_subscription(String, '/finger/j3/target_status',
                                       lambda msg: events.append(json.loads(msg.data)), 10)
        publisher = self.probe.create_publisher(Float64, '/finger/j3/target_deg', 10)
        self.spin_until(controller, lambda: publisher.get_subscription_count()
                        and controller.result.get_subscription_count())
        for i, (target, state) in enumerate(((90., 'rejected'), (99., 'rejected'),
                                              (90., 'accepted'), (float('nan'), 'held')), 1):
            if i == 2:
                self.set_motion(controller)
            publisher.publish(Float64(data=target))
            self.spin_until(controller, lambda i=i: len(events) == i)
            self.assertEqual(events[-1]['state'], state)
        self.assertIsNone(controller.target_rad)

    def test_50hz_stream_reports_missing_data_then_optical_during_parent_motion(self):
        controller = self.controller(3, None)
        published = []
        self.probe.create_subscription(JointState, '/finger/j3/estimate', published.append, 20)
        self.spin_until(controller, lambda: len(published) >= 8)
        self.assertTrue(all(isnan(msg.position[0]) for msg in published))
        elapsed = (stamp_ns(published[-1]) - stamp_ns(published[0])) / 1e9
        self.assertAlmostEqual(elapsed / (len(published) - 1), .02, delta=.008)

        stamp = time.time_ns() - LAG + 20_000_000
        controller.queue(stamp, 2, (np.array([0., 1., 0.]), np.array([0., 0., 9.81])))
        controller.queue(stamp, 5, (.2, .04))
        self.spin_until(controller, lambda: stamp_ns(published[-1]) == stamp)
        self.assertEqual(published[-1].position[0], .2)
        self.assertTrue(isnan(published[-1].velocity[0]))
        self.spin_until(controller, lambda: isnan(published[-1].position[0]))

    def test_absolute_goal_reaches_without_holding_then_drifted_goal_is_accepted(self):
        self.check_absolute_goal('drift')

    def test_absolute_goal_after_rearm_is_accepted(self):
        self.check_absolute_goal('rearm')

    def check_absolute_goal(self, mode):
        controller = self.controller(3, (0., radians(98)), sign=-1.)
        motors, statuses = [], []
        self.probe.create_subscription(
            Float64, '/finger/motor/J3', lambda msg: motors.append(msg.data), 10)
        self.probe.create_subscription(
            String, '/finger/j3/target_status',
            lambda msg: statuses.append(json.loads(msg.data)), 10)
        target_pub = self.probe.create_publisher(Float64, '/finger/j3/target_deg', 10)
        self.spin_until(controller, lambda: controller.motor.get_subscription_count() == 1
                        and controller.result.get_subscription_count() == 1
                        and target_pub.get_subscription_count() == 1)
        self.set_motion(controller)
        target_pub.publish(Float64(data=15.))
        self.spin_until(controller, lambda: controller.target_rad is not None)
        self.assertAlmostEqual(controller.target_rad, radians(15))

        now = time.time_ns()
        controller.state.append((now, now, (0., 0., 0., 0.)))
        controller.feedback = (now - LAG, radians(7), 0., "fused")
        controller.ekf.last_vision = now - LAG
        controller.raw_vision = (now - LAG, radians(7), .04)
        controller.control()
        self.spin_until(controller, lambda: bool(motors))
        self.assertLess(motors[-1], 0.)  # FWD motion with a negative motor sign

        controller.feedback = (now - LAG, radians(15), 0., "fused")
        controller.raw_vision = (now - LAG, radians(15), .04)
        controller.ekf.last_vision = now - LAG
        controller.control()
        self.spin_until(controller, lambda: len(motors) >= 2 and isnan(motors[-1]))
        self.assertIsNone(controller.target_rad)
        self.spin_until(controller, lambda: any(r['state'] == 'reached' for r in statuses))
        released = len(motors)
        for _ in range(3):
            controller.control()
            rclpy.spin_once(controller, timeout_sec=.01)
            rclpy.spin_once(self.probe, timeout_sec=.01)
        self.assertEqual(len(motors), released)  # arrival releases and stops driving

        if mode == 'drift':
            now = time.time_ns()
            controller.state.append((now, now, (0., 0., 0., 0.)))
            controller.feedback = (now - LAG, radians(5), 0., "fused")
            controller.ekf.last_vision = now - LAG
            controller.raw_vision = (now - LAG, radians(5), .04)
            target_pub.publish(Float64(data=15.))
            self.spin_until(controller, lambda: controller.target_rad is not None)
            self.assertGreater(controller.direct_deadline, time.monotonic())
            controller.control()
            self.spin_until(controller, lambda: len(motors) > released)
            self.assertLess(motors[-1], 0.)
        else:
            self.set_motion(controller, armed=False)
            before = len(statuses)
            target_pub.publish(Float64(data=15.))
            self.spin_until(controller, lambda: len(statuses) > before)
            self.assertEqual(statuses[-1]['state'], 'rejected')
            self.assertIsNone(controller.target_rad)
            self.set_motion(controller, armed=True)
            target_pub.publish(Float64(data=15.))
            self.spin_until(controller, lambda: controller.target_rad is not None)
            self.assertAlmostEqual(controller.target_rad, radians(15))

    def test_pose_routes_one_absolute_group_and_rejects_unconfigured_axis(self):
        controller = PoseController([(-90., 90.), None, (-10., 70.), (0., 45.)])
        self.addCleanup(controller.destroy_node)
        sinks = self.setpoint_sinks()
        statuses = []
        self.probe.create_subscription(
            String, '/finger/pose/status',
            lambda msg: statuses.append(json.loads(msg.data)), 10)
        target_pub = self.probe.create_publisher(Float64MultiArray, '/finger/pose/target', 10)
        self.spin_until(controller, lambda: controller.setpoints.get_subscription_count() == len(sinks)
                        and target_pub.get_subscription_count() == 1
                        and controller.status_pub.get_subscription_count() == 1
                        and all(pub.get_subscription_count() == 1 for pub in self.estimate_pubs))
        self.set_motion(controller)
        self.publish_estimates(controller, [0., None, radians(10.), radians(5.)])
        target_pub.publish(Float64MultiArray(data=[10., float('nan'), 30., 20.]))
        self.spin_until(controller, lambda: all(sinks))
        first = [sink[0] for sink in sinks]
        command_id = stamp_ns(first[0])
        self.assertEqual(command_id, controller.last_id)
        for message in first:
            self.assertEqual(list(message.name), ['J1', 'J2', 'J3', 'J4'])
            self.assertAlmostEqual(message.position[0], radians(10.))
            self.assertTrue(all(isnan(v) for v in message.position[1:]))
            self.assertEqual(stamp_ns(message), command_id)
        self.spin_until(controller, lambda: sum(
            record['state'] == 'accepted' for record in statuses) == 1)
        accepted = next(record for record in statuses if record['state'] == 'accepted')
        self.assertEqual(accepted['active_joint'], 'J1')
        self.assertEqual(accepted['results']['J2']['state'], 'skipped')
        self.assertEqual(accepted['results']['J3']['state'], 'queued')
        self.assertEqual(accepted['results']['J4']['state'], 'queued')

        before = len(statuses)
        target_pub.publish(Float64MultiArray(data=[15., 1., float('nan'), 20.]))
        self.spin_until(controller, lambda: any(
            r['state'] == 'rejected' for r in statuses[before:]))
        self.assertEqual(controller.last_id, command_id)
        self.assertIsNotNone(controller.active)

    def test_pose_completion_requires_sequential_matching_command_ids_and_finish_never_stops(self):
        controller = PoseController([(-90., 90.), (-10., 30.), (0., 90.), (-90., 90.)])
        self.addCleanup(controller.destroy_node)
        sinks = self.setpoint_sinks()
        statuses, stop_requests = [], []

        def stop(request, response):
            stop_requests.append(request)
            response.success = True
            response.message = 'stopped'
            return response

        self.probe.create_service(Trigger, '/finger/stop', stop)
        self.probe.create_subscription(
            String, '/finger/pose/status',
            lambda msg: statuses.append(json.loads(msg.data)), 10)
        target_pub = self.probe.create_publisher(Float64MultiArray, '/finger/pose/target', 10)
        status_pubs = [self.probe.create_publisher(String, f'/finger/j{j}/target_status', 10)
                       for j in range(1, 5)]
        self.spin_until(controller, lambda: controller.setpoints.get_subscription_count() == len(sinks)
                        and controller.stop_client.service_is_ready()
                        and all(pub.get_subscription_count() == 1 for pub in status_pubs)
                        and target_pub.get_subscription_count() == 1
                        and controller.status_pub.get_subscription_count() == 1
                        and all(pub.get_subscription_count() == 1 for pub in self.estimate_pubs))
        self.set_motion(controller)
        self.publish_estimates(controller, [0., 0., radians(10.), radians(-5.)])
        target_pub.publish(Float64MultiArray(data=[10., 0., 20., -5.]))
        self.spin_until(controller, lambda: all(sinks))
        command_id = controller.last_id
        self.assertEqual(stamp_ns(sinks[0][0]), command_id)
        self.assertAlmostEqual(sinks[0][0].position[0], radians(10.))
        self.assertTrue(all(isnan(v) for v in sinks[0][0].position[1:]))

        # Wrong command_id and out-of-order downstream reached messages must be ignored.
        status_pubs[0].publish(String(data=json.dumps(
            {"joint": "J1", "state": "reached", "command_id": command_id - 1,
             "estimate_deg": 10.0})))
        status_pubs[1].publish(String(data=json.dumps(
            {"joint": "J2", "state": "reached", "command_id": command_id,
             "estimate_deg": 0.0})))
        self.spin_for(controller)
        self.assertEqual(controller.results, {})
        self.assertEqual(controller.active.active_index, 0)

        # Advance strictly J1 -> J2 -> J3 -> J4, activating only one joint at a time.
        goals = [10., 0., 20., -5.]
        for index in range(4):
            status_pubs[index].publish(String(data=json.dumps(
                {"joint": f"J{index + 1}", "state": "reached",
                 "command_id": command_id, "estimate_deg": goals[index]})))
            if index < 3:
                next_idx = index + 1
                self.spin_until(controller, lambda idx=next_idx: any(
                    stamp_ns(msg) == command_id and isfinite(msg.position[idx])
                    and all(isnan(msg.position[k]) for k in range(4) if k != idx)
                    for msg in sinks[0]))
                self.assertEqual(len(controller.results), index + 1)
                self.assertIsNotNone(controller.active)
                self.assertEqual(stop_requests, [])
        self.spin_until(controller, lambda: controller.active is None)
        self.spin_until(controller, lambda: any(r['state'] == 'reached' for r in statuses))
        self.assertEqual(stop_requests, [])
        self.spin_until(controller, lambda: all(
            sink and all(isnan(v) for v in sink[-1].position) for sink in sinks))

        self.set_motion(controller)
        self.publish_estimates(controller, [0., 0., radians(10.), radians(-5.)])
        target_pub.publish(Float64MultiArray(data=[5., 0., 5., 5.]))
        self.spin_until(controller, lambda: controller.active is not None)
        self.set_motion(controller, armed=False)
        self.spin_until(controller, lambda: controller.active is None
                        and any(r['state'] == 'interrupted' for r in statuses))
        self.assertEqual(stop_requests, [])
        self.spin_until(controller, lambda: all(
            sink and all(isnan(v) for v in sink[-1].position) for sink in sinks))

    def test_one_way_pass_releases_on_overshoot_without_reversing(self):
        # FWD pass with sign=-1 -> motor < 0, overshoots past 15° to 21°
        self.check_one_way_overshoot(7., 15., 21., -1.)

    def test_one_way_rev_pass_releases_on_overshoot_without_reversing(self):
        # REV pass with sign=-1 -> motor > 0, overshoots past 15° to 9°
        self.check_one_way_overshoot(25., 15., 9., 1.)

    def check_one_way_overshoot(self, start_deg, target_deg, overshoot_deg, expected_sign):
        controller = self.controller(3, (0., radians(98)), sign=-1.)
        motors, statuses = [], []
        self.probe.create_subscription(
            Float64, '/finger/motor/J3', lambda msg: motors.append(msg.data), 10)
        self.probe.create_subscription(
            String, '/finger/j3/target_status',
            lambda msg: statuses.append(json.loads(msg.data)), 10)
        target_pub = self.probe.create_publisher(Float64, '/finger/j3/target_deg', 10)
        self.spin_until(controller, lambda: controller.motor.get_subscription_count() == 1
                        and controller.result.get_subscription_count() == 1
                        and target_pub.get_subscription_count() == 1)
        self.set_motion(controller)
        target_pub.publish(Float64(data=target_deg))
        self.spin_until(controller, lambda: controller.target_rad is not None)

        now = time.time_ns()
        controller.state.append((now, now, (0., 0., 0., 0.)))
        controller.feedback = (now - LAG, radians(start_deg), 0., "fused")
        controller.ekf.last_vision = now - LAG
        controller.raw_vision = (now - LAG, radians(start_deg), .04)
        controller.control()
        self.spin_until(controller, lambda: bool(motors))
        self.assertGreater(motors[-1] * expected_sign, 0.)

        # Loose shaft overshoots past target + tolerance: must release immediately, never reverse.
        controller.feedback = (now - LAG, radians(overshoot_deg), 0., "fused")
        controller.raw_vision = (now - LAG, radians(overshoot_deg), .04)
        controller.ekf.last_vision = now - LAG
        controller.control()
        self.spin_until(controller, lambda: len(motors) >= 2 and isnan(motors[-1]))
        self.assertIsNone(controller.target_rad)
        self.assertIsNone(controller.travel_dir)
        self.spin_until(controller, lambda: any(r['state'] == 'reached' for r in statuses))
        finite_cmds = [v for v in motors if isfinite(v)]
        self.assertTrue(all(v * expected_sign > 0. for v in finite_cmds))

    def test_joint_activates_on_same_command_id_after_waiting_and_ignores_post_reach_renewal(self):
        controller = self.controller(2, (-radians(10), radians(30)), sign=1.)
        motors, statuses = [], []
        self.probe.create_subscription(
            Float64, '/finger/motor/J2', lambda msg: motors.append(msg.data), 10)
        self.probe.create_subscription(
            String, '/finger/j2/target_status',
            lambda msg: statuses.append(json.loads(msg.data)), 10)
        self.spin_until(controller, lambda: controller.motor.get_subscription_count() == 1
                        and controller.result.get_subscription_count() == 1)
        self.set_motion(controller)

        command_id = time.time_ns()
        # Step 1: J1 is active, J2 gets NaN under command_id.
        step1 = JointState(name=['J1', 'J2', 'J3', 'J4'],
                           position=[radians(10.), float('nan'), float('nan'), float('nan')])
        step1.header.stamp.sec, step1.header.stamp.nanosec = divmod(command_id, 1_000_000_000)
        controller.on_pose_target(step1)
        self.assertIsNone(controller.target_rad)
        self.assertEqual(controller.pose_id, command_id)

        # Step 2: PoseController advances to J2 with the same command_id.
        step2 = JointState(name=['J1', 'J2', 'J3', 'J4'],
                           position=[float('nan'), radians(15.), float('nan'), float('nan')])
        step2.header.stamp.sec, step2.header.stamp.nanosec = divmod(command_id, 1_000_000_000)
        controller.on_pose_target(step2)
        self.assertAlmostEqual(controller.target_rad, radians(15.))
        self.assertIsNotNone(controller.pose_deadline)

        # J2 reaches target on one-way pass.
        now = time.time_ns()
        controller.state.append((now, now, (0., 0., 0., 0.)))
        controller.feedback = (now - LAG, radians(15.), 0., "fused")
        controller.ekf.last_vision = now - LAG
        controller.raw_vision = (now - LAG, radians(15.), .04)
        controller.control()
        self.assertIsNone(controller.target_rad)
        self.spin_until(controller, lambda: any(
            r['state'] == 'reached' and r.get('command_id') == command_id for r in statuses))
        self.assertEqual(motors, [])  # already within tolerance -> no drive pulse

        # A late in-flight renewal for J2 with the same command_id must not re-activate J2.
        controller.on_pose_target(step2)
        self.assertIsNone(controller.target_rad)

    def test_sequential_timeout_stops_entire_pose_without_advancing(self):
        controller = PoseController([(-90., 90.), (-10., 30.), (0., 90.), (-90., 90.)])
        self.addCleanup(controller.destroy_node)
        sinks = self.setpoint_sinks()
        results = []
        self.probe.create_subscription(
            String, '/finger/pose/result',
            lambda msg: results.append(json.loads(msg.data)),
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        target_pub = self.probe.create_publisher(Float64MultiArray, '/finger/pose/target', 10)
        status_pubs = [self.probe.create_publisher(String, f'/finger/j{j}/target_status', 10)
                       for j in range(1, 5)]
        self.spin_until(controller, lambda: controller.setpoints.get_subscription_count() == len(sinks)
                        and all(pub.get_subscription_count() == 1 for pub in status_pubs)
                        and target_pub.get_subscription_count() == 1
                        and all(pub.get_subscription_count() == 1 for pub in self.estimate_pubs))
        self.set_motion(controller)
        self.publish_estimates(controller, [0., 0., radians(10.), radians(-5.)])
        target_pub.publish(Float64MultiArray(data=[10., 15., 20., 5.]))
        self.spin_until(controller, lambda: controller.active is not None)
        command_id = controller.last_id

        # Finish J1, advance to J2, then force J2 deadline expiry.
        status_pubs[0].publish(String(data=json.dumps(
            {"joint": "J1", "state": "reached", "command_id": command_id, "estimate_deg": 10.0})))
        self.spin_until(controller, lambda: controller.active.active_index == 1)
        controller.active.deadline = time.monotonic() - .1
        self.spin_until(controller, lambda: controller.active is None and results)
        result = results[-1]
        self.assertEqual(result['state'], 'incomplete')
        self.assertIn('J2', result['message'])
        self.assertEqual(result['results']['J1']['state'], 'reached')
        self.assertEqual(result['results']['J2']['state'], 'not_reached')
        self.assertEqual(result['results']['J3']['state'], 'not_dispatched')
        self.assertEqual(result['results']['J4']['state'], 'not_dispatched')
        # Neither J3 nor J4 was ever given a finite setpoint.
        self.assertFalse(any(
            isfinite(msg.position[2]) or isfinite(msg.position[3])
            for sink in sinks for msg in sink))

    def test_manual_stop_requests_firmware_service_and_releases_all_axes(self):
        controller = PoseController([None] * 4)
        self.addCleanup(controller.destroy_node)
        statuses, requests, releases = [], [], {j: [] for j in range(1, 5)}

        def stop(request, response):
            requests.append(request)
            response.success = True
            response.message = 'stopped'
            return response

        self.probe.create_service(Trigger, '/finger/stop', stop)
        self.probe.create_subscription(
            String, '/finger/pose/status',
            lambda msg: statuses.append(json.loads(msg.data)), 10)
        for j in range(1, 5):
            self.probe.create_subscription(
                Float64, f'/finger/j{j}/target_deg',
                lambda msg, j=j: releases[j].append(msg.data), 10)
        setpoints = []
        self.probe.create_subscription(JointState, '/finger/pose/setpoint', setpoints.append, 10)
        stop_pub = self.probe.create_publisher(Bool, '/finger/pose/stop', 10)
        self.spin_until(controller, lambda: controller.stop_client.service_is_ready()
                        and all(pub.get_subscription_count() == 1 for pub in controller.release_pubs)
                        and stop_pub.get_subscription_count() == 1
                        and controller.status_pub.get_subscription_count() == 1)
        self.set_motion(controller)
        stop_pub.publish(Bool(data=False))
        self.spin_for(controller)
        self.assertEqual(requests, [])
        self.assertTrue(all(not values for values in releases.values()))

        stop_pub.publish(Bool(data=True))
        self.spin_until(controller, lambda: requests and any(
            record['state'] == 'stopped' for record in statuses))
        self.assertEqual(len(requests), 1)
        self.assertIsNone(controller.active)
        self.spin_until(controller, lambda: all(releases[j] for j in range(1, 5)))
        self.assertTrue(all(isnan(releases[j][-1]) for j in range(1, 5)))
        self.spin_until(controller, lambda: setpoints
                        and all(isnan(v) for v in setpoints[-1].position))

    def test_joint_releases_when_pose_lease_stops_renewing(self):
        controller = self.controller(3, (0., radians(98)))
        self.set_motion(controller)
        command_id = time.time_ns()
        command = JointState(name=['J1', 'J2', 'J3', 'J4'],
                             position=[float('nan'), float('nan'), radians(30), float('nan')])
        command.header.stamp.sec, command.header.stamp.nanosec = divmod(command_id, 1_000_000_000)
        controller.on_pose_target(command)
        self.assertAlmostEqual(controller.target_rad, radians(30))
        self.assertIsNotNone(controller.pose_deadline)
        controller.on_pose_target(command)
        self.assertAlmostEqual(controller.target_rad, radians(30))
        time.sleep(POSE_LEASE + .05)
        controller.control()
        self.assertIsNone(controller.target_rad)
