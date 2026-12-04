"""Estimate and control one calibrated joint independently."""
from __future__ import annotations

import argparse
from collections import deque
import heapq
import json
from math import degrees, isfinite, isnan, radians
import os
from pathlib import Path
import signal
import sys
import time

from apriltag_msgs.msg import AprilTagDetectionArray
import cv2
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import CameraInfo, Imu, JointState
from std_msgs.msg import Bool, Float64, String

from .single_joint_fusion import CADCalibration, Calibration, HingeEKF, NS, wrap

MOTORS = "/finger/motors"
JOINTS = ["J1", "J2", "J3", "J4"]
LAG = 250_000_000
TOLERANCE = radians(2.5)
ESTIMATE_PERIOD = .02
COMMAND_PERIOD = .05
POSE_LEASE = .35  # seconds; coordinated setpoints must be renewed by the pose node
MOTION_VISION_AGE = .65 * NS
GYRO_ANCHOR_AGE = 1.25 * NS
OPTICAL_AGE = MOTION_VISION_AGE - LAG
MODEL_STEP = .015  # rad of dead-reckoned lead beyond the firmware deadband
MODEL_LIMIT = 2.6
MODEL_DEADBAND = .02  # firmware JOINT_STOP_DEADBAND_RAD
NAN = float("nan")

GATE_MESSAGES = {
    "motor_state": "motor state is stale or missing",
    "no_estimate": "no fresh joint estimate",
    "no_tag": "no AprilTag observation",
    "tag_stale": "AprilTag observation is stale",
    "fused_tag_stale": "fused estimate has no recent AprilTag update",
    "disagreement": "estimate disagrees with AprilTag by more than 12 deg",
    "optical_offset": "estimate is within tolerance but AprilTag is not within 5 deg of target",
    "direction": "estimate and AprilTag disagree on the direction of travel",
    "travel_margin": "no verified travel margin remains",
    "model_limit": "motor model is saturated and cannot advance",
}


def stamp_ns(msg):
    return msg.header.stamp.sec * NS + msg.header.stamp.nanosec


class JointController(Node):
    def __init__(self, cal, travel, tolerance=TOLERANCE, motor_prefix="/finger"):
        self.joint = cal.joint
        self.tolerance = tolerance
        self.name = f"J{self.joint}"
        super().__init__(f"j{self.joint}_controller")
        self.travel = travel
        self.motor_prefix = motor_prefix.rstrip("/")
        motors_prefix = f"{self.motor_prefix}/motors"
        self.target_rad = None
        self.travel_dir = None  # locked +1/-1 direction for the active one-way pass
        self.pose_deadline = None
        self.pose_id = 0
        self.completed_pose_id = 0
        self.direct_deadline = 0.
        self.driving = False
        self.blocked = None  # (command_id, gate) of the active goal's motion block
        self.next_clock_check = 0.
        self.cal = cal
        self.ekf_deadband = float(getattr(cal, "ekf_deadband", radians(5)))
        self.ekf = HingeEKF(float(cal.axis @ cal.child_bias), deadband=self.ekf_deadband)
        self.offset = None
        self.sequence = 0
        self.events = []
        self.infos, self.frames = set(), {}
        self.state = deque(maxlen=80)
        self.flags = {}
        self.parent = None
        self.quiet_since = None
        self.processed = 0
        self.raw_vision = None
        self.inclination = None
        self.last_diagnostic = 0
        self.parent_level = True
        self.feedback = None
        topic = f"/finger/{self.name.lower()}"
        self.out = self.create_publisher(JointState, topic + "/estimate", 5)
        self.diagnostics = self.create_publisher(DiagnosticArray, topic + "/diagnostics", 5)
        self.result = self.create_publisher(String, topic + "/target_status", 10)
        self.motor = (self.create_publisher(Float64, f"{self.motor_prefix}/motor/{self.name}", 1)
                      if self.travel is not None else None)
        self.create_subscription(Float64, topic + "/target_deg", self.on_target, 10)
        self.create_subscription(JointState, "/finger/pose/setpoint", self.on_pose_target, 1)
        for i in self.cal.imu_links:
            self.create_subscription(Imu, f"/finger/imu/link{i}",
                                     lambda msg, i=i: self.on_imu(i, msg), qos_profile_sensor_data)
        self.create_subscription(CameraInfo, "/finger/camera/camera_info", self.on_info,
                                 qos_profile_sensor_data)
        self.create_subscription(AprilTagDetectionArray, "/finger/tags", self.on_tags,
                                 qos_profile_sensor_data)
        self.create_subscription(JointState, motors_prefix + "/state", self.on_state, qos_profile_sensor_data)
        if self.motor is not None:
            for key in ("armed", "fault"):
                self.create_subscription(Bool, motors_prefix + "/" + key,
                                         lambda msg, key=key: self.on_flag(key, msg),
                                         qos_profile_sensor_data)
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(ESTIMATE_PERIOD, self.tick, clock=steady)
        if self.motor is not None:
            self.create_timer(COMMAND_PERIOD, self.control, clock=steady)

    def on_state(self, msg):
        stamp, now = stamp_ns(msg), time.time_ns()
        if (0 < stamp and msg.name == JOINTS and len(msg.position) == 4
                and all(map(isfinite, msg.position)) and (not self.state or stamp > self.state[-1][0])):
            self.state.append((stamp, now, tuple(msg.position)))

    def on_target(self, msg):
        if (self.pose_deadline is not None and self.pose_deadline > time.monotonic()
                and not isnan(msg.data)):
            self.status("rejected", msg.data if isfinite(msg.data) else None, "pose command active")
            return
        self.set_target(msg.data, leased=False)

    def on_pose_target(self, msg):
        command = stamp_ns(msg)
        if command < self.pose_id or command <= 0 or msg.name != JOINTS or len(msg.position) != len(JOINTS):
            return
        target = msg.position[self.joint - 1]
        if command == self.pose_id:
            if isnan(target):
                if self.pose_deadline is not None:
                    self.set_target(NAN, leased=True)
                return
            if self.pose_deadline is not None:
                self.pose_deadline = time.monotonic() + POSE_LEASE
                return
            if command == self.completed_pose_id:
                return
            if self.travel is not None and not self.motion_enabled():
                return
            self.set_target(degrees(target), leased=True)
            return
        # A newly armed controller can receive the pose before its arm status.
        if isfinite(target) and self.travel is not None and not self.motion_enabled():
            return
        self.pose_id = command
        self.set_target(degrees(target), leased=True)

    def set_target(self, target, *, leased):
        if isnan(target):
            was_active = self.target_rad is not None
            self.pose_deadline = None
            self.target_rad = None
            self.travel_dir = None
            self.blocked = None
            self.release()
            if not leased or was_active:
                self.status("held", None, "axis released")
            return
        if self.travel is None:
            reason = "controller is read-only without independently verified travel"
        elif not isfinite(target) or not self.travel[0] <= radians(target) <= self.travel[1]:
            reason = "target is outside verified mechanical travel"
        elif not self.motion_enabled():
            reason = "motor is not armed or its status is stale"
        else:
            self.pose_deadline = time.monotonic() + POSE_LEASE if leased else None
            self.direct_deadline = time.monotonic() + 20. if not leased else 0.
            self.target_rad = radians(target)
            self.travel_dir = None
            self.blocked = None
            self.status("accepted", target)
            return
        if leased:
            self.completed_pose_id = self.pose_id
        self.status("rejected", target if isfinite(target) else None, reason)

    def status(self, state, target, message="", *, command_id=None, estimate=None):
        result = {"joint": self.name, "state": state, "target_deg": target, "message": message}
        if state == "reached":
            result.update(command_id=command_id, estimate_deg=degrees(estimate))
        elif state in ("blocked", "resumed"):
            result["command_id"] = command_id
            if estimate is not None and isfinite(estimate):
                result["estimate_deg"] = degrees(estimate)
        self.result.publish(String(data=json.dumps(result, allow_nan=False)))
        if state != "accepted":
            self.get_logger().info(json.dumps(result, allow_nan=False))

    def active_id(self):
        """Command ID of the current goal, matching the one reported on reached."""
        return self.pose_id if self.pose_deadline is not None else None

    def note_gate(self, gate, detail=None, *, estimate=None):
        """Report one motion-gate transition for the active goal; None clears it."""
        command_id = self.active_id()
        previous = self.blocked
        if gate is None:
            if previous is None:
                return
            self.blocked = None
            if previous[0] == command_id:
                self.status("resumed", self.target_deg(), "motion gate cleared",
                            command_id=command_id, estimate=estimate)
            return
        if previous == (command_id, gate):
            return
        self.blocked = (command_id, gate)
        message = GATE_MESSAGES[gate]
        if detail:
            message = f"{message}: {detail}"
        self.status("blocked", self.target_deg(), message,
                    command_id=command_id, estimate=estimate)

    def target_deg(self):
        return degrees(self.target_rad) if self.target_rad is not None else None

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

    def current(self, stamp):
        now = time.time_ns()
        return max(self.processed, now - .6 * NS) < stamp <= now + .05 * NS

    def queue(self, stamp, kind, payload):
        self.sequence += 1
        heapq.heappush(self.events, (stamp, kind, self.sequence, payload))

    def on_imu(self, i, msg):
        if self.offset is None or msg.header.frame_id != f"link{i}_imu":
            return
        stamp = stamp_ns(msg) + self.offset
        if not self.current(stamp):
            return
        w, a = msg.angular_velocity, msg.linear_acceleration
        gyro, accel = np.array([w.x, w.y, w.z]), np.array([a.x, a.y, a.z])
        if np.isfinite(gyro).all() and np.isfinite(accel).all():
            self.queue(stamp, i, (gyro, accel))

    def on_info(self, msg):
        camera = self.cal.camera
        key = stamp_ns(msg)
        if not self.current(key):
            return
        if (msg.header.frame_id == camera["frame_id"] and (msg.width, msg.height) ==
                (camera["width"], camera["height"]) and np.allclose(msg.p, camera["p"], rtol=1e-6, atol=.001)):
            self.infos.add(key)
            self.pair(key)

    def on_tags(self, msg):
        if msg.header.frame_id != self.cal.camera["frame_id"]:
            return
        key = stamp_ns(msg)
        if not self.current(key):
            return
        self.frames[key] = {det.id: [(p.x, p.y) for p in reversed(det.corners)]
                            for det in sorted(msg.detections, key=lambda d: d.decision_margin)
                            if det.id in self.cal.ids and det.hamming == 0 and det.decision_margin >= 20}
        self.pair(key)

    def pair(self, stamp):
        if stamp in self.infos and stamp in self.frames:
            self.infos.remove(stamp)
            try:
                obs = self.cal.optical(self.frames.pop(stamp))
            except (cv2.error, ValueError, np.linalg.LinAlgError) as exc:
                self.get_logger().warn(f"invalid tag observation: {exc}", throttle_duration_sec=2.)
                return
            if obs is not None and all(map(isfinite, obs)) and obs[1] > 0:
                self.queue(stamp, 5, obs)

    def tick(self):
        target = time.time_ns() - LAG
        if target < self.processed:
            self.offset = self.raw_vision = self.parent = None
            self.events.clear()
            self.state.clear()
            self.infos.clear()
            self.frames.clear()
            self.reset_gyro()
            self.last_diagnostic = 0
            self.next_clock_check = 0.
        now = time.monotonic()
        if now >= self.next_clock_check:
            self.next_clock_check = now + 1.
            offset = self.clock_offset()
            if offset is not None and (self.offset is None or abs(offset - self.offset) > .025 * NS):
                self.offset = offset
                self.events = [event for event in self.events if event[1] == 5]
                heapq.heapify(self.events)
                self.parent = None
                self.reset_gyro()
        self.infos = {stamp for stamp in self.infos if stamp > target}
        self.frames = {stamp: frame for stamp, frame in self.frames.items() if stamp > target}
        while self.events and self.events[0][0] <= target:
            stamp, kind, _, payload = heapq.heappop(self.events)
            if kind == self.joint - 1:
                gyro, accel = payload
                self.parent = (stamp, self.parent_quiet(accel, gyro))
                if not self.parent[1] and self.ekf.t is not None:
                    self.reset_gyro()
                self.parent_level = self.parent_at_zero(accel)
            elif kind == self.joint:
                gyro, accel = payload
                if not self.parent_ok(stamp):
                    if self.ekf.t is not None:
                        self.reset_gyro()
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
                if self.parent_ok(stamp):
                    self.ekf.correct(stamp, *payload)
        self.processed = target
        self.feedback = self.estimate(target)
        sample_stamp, angle, velocity, _ = self.feedback
        msg = JointState(name=[self.name], position=[angle], velocity=[velocity])
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(sample_stamp, NS)
        msg.header.frame_id = "base"
        self.out.publish(msg)
        if target - self.last_diagnostic >= NS // 8:
            self.publish_diagnostics(target)
            self.last_diagnostic = target

    def reset_gyro(self):
        self.ekf = HingeEKF(float(self.cal.axis @ self.cal.child_bias), deadband=self.ekf_deadband)
        self.quiet_since = self.inclination = None

    def estimate(self, stamp):
        ekf = self.ekf
        if (self.parent_ok(stamp) and ekf.fresh(stamp) and ekf.last_vision is not None
                and stamp - ekf.last_vision <= GYRO_ANCHOR_AGE):
            rate = ekf.rate - ekf.bias
            # Project to the 50 Hz playout time without mutating the filter or
            # integrating past the IMU freshness bound.
            angle = wrap(ekf.angle + rate * (stamp - ekf.cursor) / NS)
            return stamp, angle, rate, "fused"
        if self.raw_vision is not None and 0 <= stamp - self.raw_vision[0] <= OPTICAL_AGE:
            # Adjacent-tag twist is independent of upstream movement. The
            # archived gyro calibration is not; don't propagate it in this case.
            optical_stamp, angle, _ = self.raw_vision
            return optical_stamp, angle, NAN, "optical"
        return stamp, NAN, NAN, "unavailable"

    def publish_diagnostics(self, stamp):
        ekf = self.ekf
        _, angle, _, source = self.feedback
        vision_age = None if ekf.last_vision is None else (stamp - ekf.last_vision) / NS
        raw = self.raw_vision
        status = DiagnosticStatus(name=f"finger/{self.name} fusion", hardware_id=self.name)
        status.level = DiagnosticStatus.WARN
        if source == "unavailable":
            status.level = DiagnosticStatus.STALE
            status.message = "no valid estimate"
        elif source == "optical":
            status.message = "optical only"
        elif vision_age <= .65:
            status.level = DiagnosticStatus.OK
            status.message = ekf.status
        else:
            status.message = "gyro prediction only"
        values = {
            "estimate_source": source,
            "estimate_rad": angle if isfinite(angle) else None,
            "vision_stamp_ns": raw[0] if raw else None,
            "vision_rad": raw[1] if raw else None,
            "vision_sigma_rad": raw[2] if raw else None,
            "vision_age_s": vision_age, "vision_update": ekf.status,
            "imu_only_rad": ekf.imu_angle, "fused_rad": ekf.angle,
            "axis_rate_rad_s": ekf.rate, "bias_rad_s": ekf.bias,
            "innovation_rad": ekf.innovation, "cov_angle_rad2": ekf.p00,
            "cov_angle_bias_rad2_s": ekf.p01, "cov_bias_rad2_s2": ekf.p11,
            "gravity_check_rad": self.inclination if self.quiet_since is not None and source == "fused" else None,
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

    def on_flag(self, key, msg):
        self.flags[key] = (time.monotonic(), msg.data)
        if (key == "armed" and not msg.data) or (key == "fault" and msg.data):
            self.clear_target()

    def clear_target(self, reason="motor disarmed, faulted or status timed out"):
        if self.pose_deadline is not None:
            self.completed_pose_id = self.pose_id
        self.pose_deadline = None
        self.blocked = None
        self.travel_dir = None
        if self.target_rad is not None:
            self.target_rad = None
            self.release()
            self.status("held", None, reason)

    def flag_is(self, key, expected):
        row = self.flags.get(key)
        return row is not None and row[1] == expected and time.monotonic() - row[0] <= 2.

    def motion_enabled(self):
        return self.flag_is("armed", True) and self.flag_is("fault", False)

    def release(self):
        if self.driving:
            self.motor.publish(Float64(data=NAN))
            self.driving = False

    def control(self):
        """Apply a one-way bounded model step towards the target; release at arrival or pass-through."""
        if self.target_rad is None:
            return
        if self.pose_deadline is not None and time.monotonic() >= self.pose_deadline:
            self.clear_target("pose target lease expired")
            return
        if self.pose_deadline is None and time.monotonic() >= self.direct_deadline:
            self.clear_target("target timed out")
            return
        if not self.motion_enabled():
            self.clear_target()
            return
        now_ns = time.time_ns()
        if not self.state or now_ns - self.state[-1][1] > .2 * NS:
            self.release()
            self.note_gate("motor_state",
                           estimate=None if self.feedback is None else self.feedback[1])
            return
        if self.feedback is None:
            self.release()
            self.note_gate("no_estimate")
            return
        stamp, angle, _, source = self.feedback
        vision = self.raw_vision
        estimate = angle if isfinite(angle) else None
        if not isfinite(angle) or not 0 <= now_ns - stamp <= MOTION_VISION_AGE:
            gate = ("no_estimate", None)
        elif vision is None:
            gate = ("no_tag", None)
        elif not 0 <= now_ns - vision[0] <= MOTION_VISION_AGE:
            gate = ("tag_stale", f"last observation {(now_ns - vision[0]) / NS:.2f} s old")
        elif (source == "fused" and
              (self.ekf.last_vision is None or now_ns - self.ekf.last_vision > MOTION_VISION_AGE)):
            gate = ("fused_tag_stale", None)
        elif abs(wrap(angle - vision[1])) > radians(12):
            gate = ("disagreement", f"{degrees(abs(wrap(angle - vision[1]))):.1f} deg apart")
        else:
            gate = None
        if gate is not None:
            self.release()
            self.note_gate(*gate, estimate=estimate)
            return
        error = self.target_rad - angle
        lo, hi = self.travel
        tag_error = self.target_rad - vision[1]
        if self.travel_dir is None:
            if abs(error) <= self.tolerance:
                self.release()
                if abs(tag_error) <= radians(5):
                    command_id = self.active_id()
                    target = degrees(self.target_rad)
                    if command_id is not None:
                        self.completed_pose_id = command_id
                    self.target_rad = self.pose_deadline = None
                    self.blocked = None
                    self.status("reached", target, command_id=command_id, estimate=angle)
                else:
                    self.note_gate("optical_offset",
                                   f"AprilTag {degrees(abs(tag_error)):.1f} deg from target",
                                   estimate=angle)
                return
            if error * tag_error < 0 and abs(tag_error) > self.tolerance:
                self.release()
                self.note_gate("direction",
                               f"estimate {degrees(error):+.1f} deg, AprilTag "
                               f"{degrees(tag_error):+.1f} deg from target",
                               estimate=angle)
                return
            self.travel_dir = 1. if error > 0 else -1.
        # Strict one-way pass: never reverse if a loose shaft coasts past target.
        remaining = self.travel_dir * error
        tag_remaining = self.travel_dir * tag_error
        if remaining <= self.tolerance:
            self.release()
            if tag_remaining <= radians(5):
                command_id = self.active_id()
                target = degrees(self.target_rad)
                message = (f"passed target by {degrees(-remaining):.1f} deg; released without reversing"
                           if remaining < -self.tolerance else "")
                if command_id is not None:
                    self.completed_pose_id = command_id
                self.target_rad = self.pose_deadline = None
                self.travel_dir = None
                self.blocked = None
                self.status("reached", target, message, command_id=command_id, estimate=angle)
            else:
                self.note_gate("optical_offset",
                               f"AprilTag {degrees(tag_remaining):.1f} deg short of target",
                               estimate=angle)
            return
        if tag_remaining < -self.tolerance:
            self.release()
            self.note_gate("direction",
                           f"estimate {degrees(error):+.1f} deg, AprilTag "
                           f"{degrees(tag_error):+.1f} deg from target",
                           estimate=angle)
            return
        # Use both angles for the outward limit. No check depends on the old
        # starting pose: a released axis may drift, and can always move inward.
        margin = min(hi - angle, hi - vision[1]) if self.travel_dir > 0 else min(angle - lo, vision[1] - lo)
        step = MODEL_STEP * max(0., min(1., margin / radians(6)))
        if step <= 0:
            self.release()
            self.note_gate("travel_margin",
                           f"estimate {degrees(error):+.1f} deg from target",
                           estimate=angle)
            return
        model = self.state[-1][2][self.joint - 1]
        lead = self.cal.forward_motor_sign * self.travel_dir * (MODEL_DEADBAND + step)
        target = max(-MODEL_LIMIT, min(MODEL_LIMIT, model + lead))
        if (target - model) * lead <= 0:
            self.release()
            self.note_gate("model_limit", estimate=angle)
            return
        self.note_gate(None, estimate=angle)
        self.driving = True
        self.motor.publish(Float64(data=target))

    def run(self):
        self.get_logger().info(
            "one-shot per-joint feedback; publish /finger/%s/target_deg (degrees, FWD positive)"
            % self.name.lower() if self.travel is not None else
            "read-only; verified travel not configured")
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=.1)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--zero", type=Path, help="archived zero-reference.json (real hardware mode)")
    p.add_argument("--joint", type=int, choices=(1, 2, 3, 4), default=4)
    p.add_argument("--trial", type=Path, action="append", default=[],
                   help="signed pulse record; repeat (real hardware mode)")
    p.add_argument("--sim-manifest", type=Path,
                   help="MuJoCo CAD manifest.json (sim mode; restricts motors to /finger/sim/*)")
    p.add_argument("--imu-mount", type=Path,
                   help="CAD IMU mount JSON paired with --sim-manifest")
    p.add_argument("--verified-travel-deg", type=float, nargs=2, metavar=("LOW", "HIGH"),
                   help="independently checked free travel; omitted means read-only")
    p.add_argument("--tolerance-deg", type=float, default=degrees(TOLERANCE),
                   help="settled target tolerance (default 2.5)")
    args = p.parse_args(remove_ros_args(args=sys.argv)[1:])
    sim_mode = args.sim_manifest is not None
    if sim_mode:
        if args.zero is not None or args.trial:
            p.error("--sim-manifest cannot be combined with --zero/--trial")
        if args.imu_mount is None:
            p.error("--sim-manifest requires --imu-mount")
    else:
        if args.imu_mount is not None:
            p.error("--imu-mount requires --sim-manifest")
        if args.zero is None or not args.trial:
            p.error("real hardware mode requires --zero and at least one --trial")
    travel = args.verified_travel_deg
    tolerance = radians(args.tolerance_deg)
    if not 1. <= args.tolerance_deg <= 15. or not isfinite(tolerance):
        p.error("tolerance-deg must be between 1 and 15")
    if travel is not None:
        if not sim_mode and os.getenv("RMW_IMPLEMENTATION") != "rmw_fastrtps_cpp":
            p.error("motor control needs Fast DDS for the firmware's STOP service")
        if not (-170 < travel[0] <= 0 <= travel[1] < 170 and travel[0] < travel[1]):
            p.error("verified travel must be a finite increasing interval containing mechanical zero")
    load = lambda path: json.loads(path.read_text())
    if sim_mode:
        cal = CADCalibration(load(args.sim_manifest), load(args.imu_mount), args.joint)
        motor_prefix = "/finger/sim"
    else:
        cal = Calibration(load(args.zero), [load(path) for path in args.trial], args.joint)
        motor_prefix = "/finger"

    def interrupt(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    signal.signal(signal.SIGHUP, interrupt)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = JointController(
        cal,
        tuple(map(radians, travel)) if travel is not None else None,
        tolerance,
        motor_prefix=motor_prefix,
    )
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.release()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
