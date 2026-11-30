"""Persistent, one-axis ROS controller for the fixed-upstream finger bench."""
from __future__ import annotations

import argparse
from collections import deque
import fcntl
import heapq
import json
from math import degrees, isfinite, radians
import os
from pathlib import Path
import signal
import time

from apriltag_msgs.msg import AprilTagDetectionArray
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo, Imu, JointState
from std_msgs.msg import Bool, Float64, String
from std_srvs.srv import Trigger

from .single_joint_fusion import Calibration, HingeEKF, NS, wrap

MOTORS = "/finger/motors"
JOINTS = ["J1", "J2", "J3", "J4"]
LAG = 250_000_000
TOLERANCE = radians(2.5)
VISION_AGE = 1.25 * NS
COMMAND_PERIOD = .05
VIDEO_SETTLE_NS = 1_050_000_000
DUAL_LOSS_S = .8


def stamp_ns(msg):
    return msg.header.stamp.sec * NS + msg.header.stamp.nanosec


def extrapolate(angle, bias, stamp, rate, samples, now):
    """Replay IMU samples newer than the delayed EKF state; never bridge a gap."""
    if not samples or not -.05 * NS <= now - samples[-1][0] <= .14 * NS:
        return None
    for end, next_rate in samples:
        if end <= stamp:
            continue
        dt = (end - stamp) / NS
        if dt > .09:
            return None
        angle += ((rate + next_rate) / 2 - bias) * dt
        stamp, rate = end, next_rate
    return wrap(angle + (rate - bias) * max(0., min(.035, (now - stamp) / NS))), rate - bias


def drive_step(angle, rate, target, direction, travel):
    remaining = direction * wrap(target - angle)
    if not travel[0] - radians(6) <= angle <= travel[1] + radians(6):
        raise RuntimeError("joint pose outside verified travel")
    coast = max(0., direction * rate) * .065
    boundary = travel[1] if direction > 0 else travel[0]
    if direction * (boundary - angle) <= coast + radians(.6):
        return True, 0.
    if remaining <= coast + radians(.7):
        return True, 0.
    return False, min(.13, max(.065, remaining / 1.5))


def feedback_mode(imu, camera, now, lost_since):
    if imu:
        return "imu", None
    if camera:
        return "camera", None
    lost_since = now if lost_since is None else lost_since
    return ("stop" if now - lost_since >= DUAL_LOSS_S else "hold"), lost_since


def target_reached(angle, optical, gravity, target, tolerance=TOLERANCE):
    ekf_error, optical_error = abs(wrap(angle - target)), abs(wrap(optical - target))
    vision_limit = max(radians(5), 1.25 * tolerance)
    if gravity is None:
        return (ekf_error <= tolerance and optical_error <= vision_limit
                and abs(wrap(angle - optical)) <= vision_limit)
    gravity_error = abs(wrap(gravity - target))
    gravity_limit = max(radians(6), 1.5 * tolerance)
    return (ekf_error <= tolerance and optical_error <= vision_limit and gravity_error <= gravity_limit
            or optical_error <= tolerance and gravity_error <= tolerance
            and abs(wrap(angle - optical)) <= vision_limit)


class JointController(Node):
    def __init__(self, cal, travel, tolerance=TOLERANCE):
        self.joint = cal.joint
        self.tolerance = tolerance
        self.name = f"J{self.joint}"
        super().__init__(f"j{self.joint}_controller")
        self.travel = travel
        self.goal = None
        self.lease = None
        self.stop_latched = False
        self.next_clock_check = 0.
        self.cal = cal
        self.ekf = HingeEKF(float(cal.axis @ cal.child_bias))
        self.offset = None
        self.sequence = 0
        self.events = []
        self.moving = False
        self.gyro_tail = deque(maxlen=80)
        self.parent_live = None
        self.parent_bad_since = None
        self.parent_level = True
        self.infos, self.frames = set(), {}
        self.state = deque(maxlen=80)
        self.flags = {}
        self.parent = None
        self.quiet_since = None
        self.vision = None
        self.processed = 0
        self.last_output = 0
        self.raw_vision = None
        self.inclination = None
        self.last_diagnostic = 0
        self.block_vision_until = 0
        topic = f"/finger/{self.name.lower()}"
        self.out = self.create_publisher(JointState, topic + "/estimate", 5)
        self.diagnostics = self.create_publisher(DiagnosticArray, topic + "/diagnostics", 5)
        self.result = self.create_publisher(String, topic + "/target_status", 10)
        self.create_subscription(Float64, topic + "/target_deg", self.on_target, 10)
        self.arm = self.command = self.stop_service = None
        self.needs_stop = False
        for i in self.cal.imu_links:
            self.create_subscription(Imu, f"/finger/imu/link{i}",
                                     lambda msg, i=i: self.on_imu(i, msg), qos_profile_sensor_data)
        self.create_subscription(CameraInfo, "/finger/camera/camera_info", self.on_info,
                                 qos_profile_sensor_data)
        self.create_subscription(AprilTagDetectionArray, "/finger/tags", self.on_tags,
                                 qos_profile_sensor_data)
        self.create_subscription(JointState, MOTORS + "/state", self.on_state, qos_profile_sensor_data)
        for key in ("armed", "fault"):
            self.create_subscription(Bool, MOTORS + "/" + key,
                                     lambda msg, key=key: self.flags.update({key: (time.monotonic(), msg.data)}),
                                     qos_profile_sensor_data)
        self.create_timer(.02, self.tick)

    def on_state(self, msg):
        stamp, now = stamp_ns(msg), time.time_ns()
        if (0 < stamp and msg.name == JOINTS and len(msg.position) == 4
                and all(map(isfinite, msg.position)) and (not self.state or stamp > self.state[-1][0])):
            self.state.append((stamp, now, tuple(msg.position)))

    def on_target(self, msg):
        target = msg.data
        if self.stop_latched:
            reason = "STOP was not confirmed; inspect hardware and restart the controller"
        elif self.goal is not None:
            reason = "a target is already active; wait for its terminal status"
        elif self.travel is None:
            reason = "controller is read-only without independently verified travel"
        elif not isfinite(target) or not self.travel[0] <= radians(target) <= self.travel[1]:
            reason = "target is outside verified mechanical travel"
        else:
            self.goal = target
            self.status("accepted", target)
            return
        self.status("rejected", target if isfinite(target) else None, reason)

    def status(self, state, target, message="", obs=None):
        result = {"joint": self.name, "state": state, "target_deg": target, "message": message}
        if obs is not None:
            result.update(ekf_deg=degrees(obs[0]), tag_deg=degrees(obs[1]),
                          gravity_deg=(degrees(self.inclination)
                                       if self.inclination is not None else None))
        self.result.publish(String(data=json.dumps(result, allow_nan=False)))
        if state != "accepted":
            self.get_logger().info(json.dumps(result, allow_nan=False))

    def clock_offset(self):
        now = time.time_ns()
        recent = [(stamp, recv) for stamp, recv, _ in self.state if now - recv < 2 * NS]
        if len(recent) < 12 or recent[-1][0] - recent[0][0] < .5 * NS:
            return None
        offsets = [recv - stamp for stamp, recv in recent]
        low, high = np.quantile(offsets, [.1, .9])
        if high - low > .15 * NS or abs(low) > 3 * NS:
            return None
        return int(low)

    def queue(self, stamp, kind, payload):
        now = time.time_ns()
        if max(self.processed, now - .6 * NS) < stamp <= now + .05 * NS:
            self.sequence += 1
            heapq.heappush(self.events, (stamp, kind, self.sequence, payload))

    def on_imu(self, i, msg):
        if self.offset is None or msg.header.frame_id != f"link{i}_imu":
            return
        w, a = msg.angular_velocity, msg.linear_acceleration
        gyro, accel = np.array([w.x, w.y, w.z]), np.array([a.x, a.y, a.z])
        if np.isfinite(gyro).all() and np.isfinite(accel).all():
            stamp, now = stamp_ns(msg) + self.offset, time.time_ns()
            if not max(self.processed, now - .6 * NS) < stamp <= now + .05 * NS:
                return
            if i == self.joint:
                if not self.gyro_tail or stamp > self.gyro_tail[-1][0]:
                    self.gyro_tail.append((stamp, float(self.cal.axis @ gyro)))
            elif self.parent_live is None or stamp > self.parent_live[0]:
                quiet = self.parent_quiet(accel, gyro)
                self.parent_level = self.parent_at_zero(accel)
                if quiet:
                    self.parent_bad_since = None
                elif self.parent_bad_since is None:
                    self.parent_bad_since = stamp
                self.parent_live = (stamp, self.parent_bad_since is None
                                    or stamp - self.parent_bad_since < .12 * NS)
            self.queue(stamp, i, (gyro, accel))

    def on_info(self, msg):
        camera = self.cal.camera
        if (msg.header.frame_id == camera["frame_id"] and (msg.width, msg.height) ==
                (camera["width"], camera["height"]) and np.allclose(msg.p, camera["p"], rtol=1e-6, atol=.001)):
            key = stamp_ns(msg)
            self.infos.add(key)
            self.pair(key)

    def on_tags(self, msg):
        if msg.header.frame_id != self.cal.camera["frame_id"]:
            return
        key = stamp_ns(msg)
        self.frames[key] = {det.id: [(p.x, p.y) for p in reversed(det.corners)]
                            for det in sorted(msg.detections, key=lambda d: d.decision_margin)
                            if det.id in self.cal.ids and det.hamming == 0 and det.decision_margin >= 20}
        self.pair(key)

    def pair(self, stamp):
        if stamp in self.infos and stamp in self.frames:
            self.infos.remove(stamp)
            obs = self.cal.optical(self.frames.pop(stamp))
            if obs is not None:
                self.queue(stamp, 5, obs)

    def tick(self):
        # Freeze the IMU clock mapping while moving. Between goals, recover
        # from offset changes by dropping queued samples and re-anchoring.
        if self.lease is None and time.monotonic() >= self.next_clock_check:
            self.next_clock_check = time.monotonic() + 1.
            offset = self.clock_offset()
            if offset is not None and (self.offset is None or abs(offset - self.offset) > .025 * NS):
                self.offset = offset
                self.events.clear()
                self.gyro_tail.clear()
                self.parent_live = None
                self.parent_bad_since = None
                self.ekf = HingeEKF(float(self.cal.axis @ self.cal.child_bias))
                self.parent = self.vision = self.quiet_since = self.inclination = None
        target = time.time_ns() - LAG
        self.infos = {stamp for stamp in self.infos if stamp > target}
        self.frames = {stamp: frame for stamp, frame in self.frames.items() if stamp > target}
        while self.events and self.events[0][0] <= target:
            stamp, kind, _, payload = heapq.heappop(self.events)
            if kind == self.joint - 1:
                gyro, accel = payload
                self.parent = (stamp, self.parent_quiet(accel, gyro))
                self.parent_level = self.parent_at_zero(accel)
            elif kind == self.joint:
                gyro, accel = payload
                if not (self.parent_ok(stamp) or self.moving):
                    self.quiet_since = None
                    continue
                rate = float(self.cal.axis @ gyro)
                if not self.ekf.predict(stamp, rate):
                    continue
                if np.linalg.norm(gyro - self.cal.child_bias) >= .09:
                    self.quiet_since = None
                    continue
                if self.quiet_since is None:
                    self.quiet_since = stamp
                if stamp - self.quiet_since >= .14 * NS:
                    # The child inclination includes upstream rotation about
                    # parallel axes. It is only an absolute joint check while
                    # the parent sits at its zero orientation.
                    self.inclination = (self.cal.inclination(accel)
                                        if self.joint == 1 or self.parent_level else None)
            else:
                self.raw_vision = (stamp, *payload)
                if (not self.moving and stamp >= self.block_vision_until and self.parent_ok(stamp)
                        and self.ekf.correct(stamp, *payload)):
                    self.vision = (stamp, payload[0])
        self.processed = target
        if target - self.last_diagnostic >= NS // 8:
            self.publish_diagnostics(target)
            self.last_diagnostic = target
        if not self.ekf.fresh(target) or not self.parent_ok(target) or self.ekf.t <= self.last_output:
            return
        msg = JointState()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(self.ekf.cursor, NS)
        msg.header.frame_id = "base"
        msg.name, msg.position = [self.name], [self.ekf.angle]
        msg.velocity = [self.ekf.rate - self.ekf.bias]
        self.out.publish(msg)
        self.last_output = self.ekf.t

    def publish_diagnostics(self, stamp):
        ekf = self.ekf
        imu_ok = ekf.fresh(stamp) and self.parent_ok(stamp)
        vision_age = None if ekf.last_vision is None else (stamp - ekf.last_vision) / NS
        vision_ok = vision_age is not None and vision_age <= .65
        raw = self.raw_vision
        status = DiagnosticStatus(name=f"finger/{self.name} fusion", hardware_id=self.name)
        status.level = DiagnosticStatus.OK if imu_ok and vision_ok else DiagnosticStatus.WARN
        status.message = (ekf.status if imu_ok and vision_ok
                          else "gyro prediction only" if imu_ok else "no valid estimate")
        values = {
            "vision_stamp_ns": raw[0] if raw else None,
            "vision_rad": raw[1] if raw else None,
            "vision_sigma_rad": raw[2] if raw else None,
            "vision_age_s": vision_age, "vision_update": ekf.status,
            "imu_only_rad": ekf.imu_angle, "fused_rad": ekf.angle,
            "axis_rate_rad_s": ekf.rate, "bias_rad_s": ekf.bias,
            "innovation_rad": ekf.innovation, "cov_angle_rad2": ekf.p00,
            "cov_angle_bias_rad2_s": ekf.p01, "cov_bias_rad2_s2": ekf.p11,
            "gravity_check_rad": self.inclination if self.quiet_since is not None and imu_ok else None,
        }
        status.values = [KeyValue(key=key, value=str(value)) for key, value in values.items() if value is not None]
        msg = DiagnosticArray(status=[status])
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, NS)
        self.diagnostics.publish(msg)

    def parent_ok(self, stamp):
        return (self.joint == 1 or self.parent is not None and self.parent[1]
                and 0 <= stamp - self.parent[0] <= .08 * NS)

    def parent_quiet(self, accel, gyro):
        norm = np.linalg.norm(accel)
        return (np.isfinite(norm) and .85 * 9.81 < norm < 1.15 * 9.81
                and np.linalg.norm(gyro - self.cal.parent_bias) < .12)

    def parent_at_zero(self, accel):
        norm = np.linalg.norm(accel)
        return (np.isfinite(norm) and norm > 0.
                and self.cal.parent_gravity @ (accel / norm) > np.cos(radians(3)))

    def spin(self, seconds, predicate=lambda: False):
        end = time.monotonic() + seconds
        while rclpy.ok() and (remaining := end - time.monotonic()) > 0:
            rclpy.spin_once(self, timeout_sec=min(.01, remaining))
            if predicate():
                return True
        return False

    def observation(self, after=0):
        """Return a usable angle; degrade with warnings, never stop control."""
        now = time.time_ns()
        if self.ekf.angle is None:
            return None
        if not self.ekf.fresh(now - LAG):
            self.get_logger().warn("stale IMU prediction; holding last estimate",
                                   throttle_duration_sec=2.0)
        if self.ekf.p00 > radians(8)**2:
            self.get_logger().warn(
                f"EKF angle sigma {degrees(self.ekf.p00 ** .5):.1f}°", throttle_duration_sec=2.0)
        if self.vision is None or now - self.vision[0] > VISION_AGE:
            self.get_logger().warn("AprilTag angle stale; using gyro estimate",
                                   throttle_duration_sec=2.0)
        if self.vision is not None and abs(wrap(self.ekf.angle - self.vision[1])) > radians(12):
            self.get_logger().warn(
                f"EKF/AprilTag disagree {degrees(wrap(self.ekf.angle - self.vision[1])):+.1f}°",
                throttle_duration_sec=2.0)
        return self.ekf.angle, (self.vision[1] if self.vision is not None else self.ekf.angle)

    def flag_is(self, key, expected, after=None):
        row = self.flags.get(key)
        return (row is not None and row[1] == expected and time.monotonic() - row[0] <= 2.
                and (after is None or row[0] >= after))

    def acquire_motors(self):
        # Both joint nodes run on the same ROS host. DDS graph checks alone
        # cannot arbitrate simultaneous goals before discovery has converged.
        domain = self.context.get_domain_id()
        path = f"/tmp/finger-motor-domain-{domain}.lock"
        lease = os.open(path, os.O_CREAT | os.O_RDONLY | os.O_NOFOLLOW, 0o644)
        try:
            fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            os.close(lease)
            raise RuntimeError("the shared motor interface is busy") from None
        self.lease = lease

    def release_motors(self):
        if self.arm is not None:
            self.destroy_publisher(self.arm)
            self.destroy_publisher(self.command)
            self.destroy_client(self.stop_service)
            self.arm = self.command = self.stop_service = None
        if self.lease is not None:
            os.close(self.lease)
            self.lease = None

    def exclusive(self):
        return (self.count_publishers(MOTORS + "/command") == 1
                and self.count_publishers("/finger/arm") == 1
                and self.count_publishers(MOTORS + "/state") == 1
                and self.arm.get_subscription_count() == self.command.get_subscription_count() == 1)

    def enable_commands(self):
        if not self.flag_is("armed", False) or not self.flag_is("fault", False):
            raise RuntimeError("firmware must report disarmed and fault-free")
        if self.count_publishers(MOTORS + "/command") or self.count_publishers("/finger/arm"):
            raise RuntimeError("another command or ARM publisher exists")
        self.arm = self.create_publisher(Bool, "/finger/arm", 1)
        self.command = self.create_publisher(JointState, MOTORS + "/command", 1)
        self.stop_service = self.create_client(Trigger, "/finger/stop")
        if not self.spin(2., lambda: self.stop_service.service_is_ready()
                         and self.arm.get_subscription_count() == self.command.get_subscription_count() == 1):
            raise RuntimeError("ARM, command or STOP firmware endpoint unavailable")
        if not self.exclusive():
            raise RuntimeError("firmware command endpoints are not exclusive")

    def stop(self):
        now = time.monotonic()
        acknowledged = False
        for _ in range(3):
            self.arm.publish(Bool(data=False))
            future = (self.stop_service.call_async(Trigger.Request())
                      if not acknowledged and self.stop_service.service_is_ready() else None)
            self.spin(.65, lambda: (acknowledged and self.flag_is("armed", False, now))
                      or (future is not None and future.done()))
            if future is not None:
                if future.done():
                    acknowledged = bool(future.result().success)
                else:
                    self.stop_service.remove_pending_request(future)
            if acknowledged and self.flag_is("armed", False, now):
                self.needs_stop = False
                return
        if self.flag_is("armed", False, now):
            self.get_logger().warn("STOP reply missing, but the board reports disarmed",
                                   throttle_duration_sec=2.0)
            self.needs_stop = False
            return
        raise RuntimeError("STOP/disarm not confirmed")

    def pulse_inputs(self):
        now = time.time_ns()
        offset = self.clock_offset() or self.offset
        if offset is None:
            return None, "no board clock yet"
        if now - self.state[-1][1] > .5 * NS:
            return None, "motor state is stale"
        if self.observation() is None:
            return None, "no fused angle yet"
        return (now, offset, self.state[-1][2]), ""

    def live_angle(self, now):
        ekf = self.ekf
        if not ekf.fresh(now - LAG):
            return None
        if (self.joint != 1 and (self.parent_live is None or not self.parent_live[1]
                                 or not -.05 * NS <= now - self.parent_live[0] <= .14 * NS)):
            return None
        return extrapolate(ekf.angle, ekf.bias, ekf.cursor, ekf.rate, self.gyro_tail, now)

    def drive(self, initial, reference, target, direction):
        j = self.joint - 1
        if self.observation() is None:
            raise RuntimeError("no fused angle yet")
        if not self.flag_is("fault", False) or not self.exclusive():
            self.get_logger().warn("motor endpoint set is non-exclusive", throttle_duration_sec=2.)
        try:
            start = time.monotonic()
            self.needs_stop = True
            self.arm.publish(Bool(data=True))
            if not self.spin(1.5, lambda: self.flag_is("armed", True, start)):
                raise RuntimeError("ARM not confirmed")
            inputs, reason = self.pulse_inputs()
            if inputs is None:
                self.spin(.30, lambda: self.pulse_inputs()[0] is not None)
                inputs, reason = self.pulse_inputs()
            if inputs is None:
                raise RuntimeError(f"no safe command snapshot after ARM: {reason}")
            anchor = inputs[2]
            self.moving = True
            deadline = time.monotonic() + 8.
            lost_since, previous_mode = None, None
            last_command, last_camera_stamp = None, None
            while time.monotonic() < deadline:
                iteration = time.monotonic()
                now = time.time_ns()
                live = self.live_angle(now)
                camera = self.raw_vision
                camera_ok = camera is not None and 0 <= now - camera[0] <= .55 * NS
                mode, lost_since = feedback_mode(live is not None, camera_ok, iteration, lost_since)
                if mode != previous_mode:
                    self.get_logger().info(f"motion feedback: {mode}")
                    previous_mode = mode
                if mode == "stop":
                    raise RuntimeError("IMU and AprilTag both unavailable for 0.8 s during drive")
                offset = self.clock_offset() or self.offset
                if offset is None:
                    self.get_logger().warn("no board clock; holding", throttle_duration_sec=2.)
                    self.spin(COMMAND_PERIOD)
                    continue
                if abs(offset - self.offset) > .12 * NS:
                    self.offset = offset
                    self.get_logger().warn("board clock re-anchored", throttle_duration_sec=2.)
                faulty = self.flags.get("fault")
                if faulty is not None and faulty[1]:
                    raise RuntimeError("firmware fault")
                if not self.flag_is("armed", True):
                    self.arm.publish(Bool(data=True))
                    self.get_logger().warn("ARM re-asserted", throttle_duration_sec=2.)
                if not self.exclusive():
                    self.get_logger().warn("motor endpoint set changed; continuing",
                                           throttle_duration_sec=2.)
                if now - self.state[-1][1] > .5 * NS:
                    self.get_logger().warn("motor state stale; holding", throttle_duration_sec=2.)
                    self.spin(COMMAND_PERIOD)
                    continue
                model = self.state[-1][2]
                if any(abs(model[i] - anchor[i]) > .004 for i in range(4) if i != j):
                    self.get_logger().warn("another modeled joint moved", throttle_duration_sec=2.)
                if mode == "imu":
                    angle, rate = live
                    reached, lookahead = drive_step(wrap(angle + reference - initial),
                                                     rate, target, direction, self.travel)
                elif mode == "camera" and camera[0] != last_camera_stamp:
                    # The H.264 receiver stamp is not the exposure time.
                    # Near an edge/target, wait for a live gyro before
                    # extending the setpoint; never drive on old video alone.
                    last_camera_stamp = camera[0]
                    distance = direction * wrap(target - camera[1])
                    edge = self.travel[1] if direction > 0 else self.travel[0]
                    lookahead = .055 if min(distance, direction * (edge - camera[1])) > radians(12) else 0.
                    reached = False
                else:
                    reached, lookahead = False, 0.
                if reached:
                    break
                if lookahead:
                    last_command = model[j] + self.cal.forward_motor_sign * direction * lookahead
                if last_command is not None:
                    # During the grace interval keep the same finite target,
                    # not a moving target advanced from every motor sample.
                    msg = JointState()
                    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(now - offset - 4_000_000, NS)
                    msg.name, msg.position = JOINTS, list(anchor)
                    msg.position[j] = last_command
                    self.command.publish(msg)
                self.spin(max(0., COMMAND_PERIOD - (time.monotonic() - iteration)))
            else:
                raise RuntimeError("continuous drive timed out before reaching target")
        finally:
            try:
                self.stop()
            finally:
                self.moving = False
                self.block_vision_until = time.time_ns() + VIDEO_SETTLE_NS
        if not self.spin(3.8, lambda: self.observation(self.block_vision_until) is not None):
            raise RuntimeError("no settled visual and IMU confirmation after STOP")
        return self.observation(self.block_vision_until)

    def move(self, obs, target):
        deadline = time.monotonic() + 25.
        for correction in range(40):
            if time.monotonic() > deadline:
                break
            angle, optical = obs
            gravity = self.inclination
            self.get_logger().info(f"settled EKF {degrees(angle):+.2f}°, "
                                   f"AprilTag {degrees(optical):+.2f}°, gravity "
                                   f"{degrees(gravity):+.2f}°" if gravity is not None
                                   else "settled gravity check unavailable")
            if gravity is not None and abs(wrap(gravity - optical)) > radians(8):
                raise RuntimeError("settled AprilTag and gravity do not agree")
            # A settled error inside the accepted band is not a command to
            # skip motion: a 10-degree step must still move. Only a gap at or
            # below two degrees may be confirmed without commanding.
            reference = optical if gravity is None else (optical + gravity) / 2
            if ((correction > 0 or abs(wrap(target - reference)) <= radians(2))
                    and target_reached(angle, optical, gravity, target, self.tolerance)):
                if not self.flag_is("armed", False) or not self.flag_is("fault", False):
                    raise RuntimeError("cannot confirm disarmed and fault-free at target")
                return obs
            # The absolute channels can differ from the EKF within the visual
            # dead zone. Carry that settled offset into the short live leg.
            error = wrap(target - reference)
            direction = 1 if error > 0 else -1
            self.get_logger().info(f"continuous {'FWD' if direction > 0 else 'REV'}: "
                                   f"{degrees(reference):+.2f}° toward {degrees(target):+.2f}°")
            obs = self.drive(angle, reference, target, direction)
        raise RuntimeError("settled feedback is outside target tolerance after two drive legs")

    def run(self):
        self.get_logger().info("waiting for target_deg (degrees, FWD positive)"
                               if self.travel is not None else "read-only; verified travel not configured")
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=.1)
            if self.goal is not None:
                self.run_goal(self.goal)
                self.goal = None

    def run_goal(self, goal):
        try:
            # Wait without holding the motor lease so the idle clock mapping
            # can settle after the node starts or reconnects.
            if not self.spin(5., lambda: self.observation() is not None):
                raise RuntimeError("no settled, agreeing AprilTag and IMU feedback")
            self.acquire_motors()
            obs = self.observation()
            if obs is None:
                raise RuntimeError("feedback expired before motor ownership")
            self.enable_commands()
            obs = self.observation()
            if obs is None:
                raise RuntimeError("feedback expired during command discovery")
            self.status("moving", goal)
            final = self.move(obs, radians(goal))
            self.release_motors()
            self.status("succeeded", goal, "inside target tolerance; firmware disarmed", final)
        except (RuntimeError, OSError) as exc:
            message = str(exc)
            if self.needs_stop:
                try:
                    self.stop()
                except RuntimeError as stop_error:
                    self.stop_latched = True
                    message += f"; {stop_error}"
            self.status("failed", goal, message)
        finally:
            if not self.needs_stop:
                self.release_motors()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--zero", type=Path, required=True, help="archived zero-reference.json")
    p.add_argument("--joint", type=int, choices=(1, 2, 3, 4), default=4)
    p.add_argument("--trial", type=Path, action="append", required=True, help="signed pulse record; repeat")
    p.add_argument("--verified-travel-deg", type=float, nargs=2, metavar=("LOW", "HIGH"),
                   help="independently checked free travel; omitted means read-only")
    p.add_argument("--tolerance-deg", type=float, default=degrees(TOLERANCE),
                   help="settled target tolerance (default 2.5)")
    args = p.parse_args()
    travel = args.verified_travel_deg
    tolerance = radians(args.tolerance_deg)
    if not 1. <= args.tolerance_deg <= 15. or not isfinite(tolerance):
        p.error("tolerance-deg must be between 1 and 15")
    if travel is not None:
        if os.getenv("RMW_IMPLEMENTATION") != "rmw_fastrtps_cpp":
            p.error("motor control needs Fast DDS for the firmware's STOP service")
        if not (-170 < travel[0] <= 0 <= travel[1] < 170 and travel[0] < travel[1]):
            p.error("verified travel must be a finite increasing interval containing mechanical zero")
    load = lambda path: json.loads(path.read_text())
    cal = Calibration(load(args.zero), [load(path) for path in args.trial], args.joint)

    def interrupt(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    signal.signal(signal.SIGHUP, interrupt)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = JointController(cal, tuple(map(radians, travel)) if travel is not None else None, tolerance)
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if node.needs_stop:
                node.stop()
        finally:
            node.release_motors()
            node.destroy_node()
            rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
