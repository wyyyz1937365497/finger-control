"""Read-only J4 EKF by default; --execute-zero opts into physical pulses."""
from __future__ import annotations

import argparse
from collections import deque
import heapq
import json
from math import degrees, isfinite, radians
import os
from pathlib import Path
import time

from apriltag_msgs.msg import AprilTagDetectionArray
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Imu, JointState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from .j4_fusion import Calibration, HingeEKF, NS, wrap

MOTORS = "/finger/motors"
JOINTS = ["J1", "J2", "J3", "J4"]
LAG = 250_000_000
TOLERANCE = radians(2.5)
VISION_AGE = 1.25 * NS


def stamp_ns(msg):
    return msg.header.stamp.sec * NS + msg.header.stamp.nanosec


class Experiment(Node):
    def __init__(self, cal):
        super().__init__("j4_experiment")
        self.cal = cal
        self.ekf = HingeEKF(float(cal.axis @ cal.bias4))
        self.offset = None
        self.sequence = 0
        self.events = []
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
        self.out = self.create_publisher(JointState, "/finger/j4/estimate", 5)
        self.diagnostics = self.create_publisher(DiagnosticArray, "/finger/j4/diagnostics", 5)
        self.arm = self.command = self.stop_service = None
        self.needs_stop = False
        for i in (3, 4):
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

    def clock_offset(self):
        now = time.time_ns()
        recent = [(stamp, recv) for stamp, recv, _ in self.state if now - recv < 2 * NS]
        if len(recent) < 12 or recent[-1][0] - recent[0][0] < .5 * NS:
            return None
        offsets = [recv - stamp for stamp, recv in recent]
        low, high = np.quantile(offsets, [.1, .9])
        if high - low > .06 * NS or abs(low) > 3 * NS:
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
            self.queue(stamp_ns(msg) + self.offset, i, (gyro, accel))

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
                            if det.id in (3, 4) and det.hamming == 0 and det.decision_margin >= 20}
        self.pair(key)

    def pair(self, stamp):
        if stamp in self.infos and stamp in self.frames:
            self.infos.remove(stamp)
            obs = self.cal.optical(self.frames.pop(stamp))
            if obs is not None:
                self.queue(stamp, 5, obs)

    def tick(self):
        if self.offset is None:
            self.offset = self.clock_offset()
        target = time.time_ns() - LAG
        self.infos = {stamp for stamp in self.infos if stamp > target}
        self.frames = {stamp: frame for stamp, frame in self.frames.items() if stamp > target}
        while self.events and self.events[0][0] <= target:
            stamp, kind, _, payload = heapq.heappop(self.events)
            if kind == 3:
                gyro, accel = payload
                norm = np.linalg.norm(accel)
                self.parent = (stamp, .85 * 9.81 < norm < 1.15 * 9.81
                               and self.cal.g3 @ (accel / norm) > np.cos(radians(12))
                               and np.linalg.norm(gyro - self.cal.bias3) < .12)
            elif kind == 4:
                gyro, accel = payload
                if not self.parent_ok(stamp):
                    self.quiet_since = None
                    continue
                rate = float(self.cal.axis @ gyro)
                if not self.ekf.predict(stamp, rate):
                    continue
                if np.linalg.norm(gyro - self.cal.bias4) >= .09:
                    self.quiet_since = None
                    continue
                if self.quiet_since is None:
                    self.quiet_since = stamp
                if stamp - self.quiet_since >= .14 * NS:
                    self.inclination = self.cal.inclination(accel)  # independent check, never fused
            else:
                self.raw_vision = (stamp, *payload)
                if (stamp >= self.block_vision_until and self.parent_ok(stamp)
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
        msg.name, msg.position = ["J4"], [self.ekf.angle]
        msg.velocity = [self.ekf.rate - self.ekf.bias]
        self.out.publish(msg)
        self.last_output = self.ekf.t

    def publish_diagnostics(self, stamp):
        ekf = self.ekf
        imu_ok = ekf.fresh(stamp) and self.parent_ok(stamp)
        vision_age = None if ekf.last_vision is None else (stamp - ekf.last_vision) / NS
        vision_ok = vision_age is not None and vision_age <= .65
        raw = self.raw_vision
        status = DiagnosticStatus(name="finger/J4 fusion", hardware_id="J4")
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
        return self.parent is not None and self.parent[1] and 0 <= stamp - self.parent[0] <= .08 * NS

    def spin(self, seconds, predicate=lambda: False):
        end = time.monotonic() + seconds
        while rclpy.ok() and (remaining := end - time.monotonic()) > 0:
            rclpy.spin_once(self, timeout_sec=min(.01, remaining))
            if predicate():
                return True
        return False

    def observation(self, after=0):
        now = time.time_ns()
        if (not self.ekf.fresh(now - LAG) or not self.parent_ok(now - LAG)
                or self.quiet_since is None or self.ekf.t - self.quiet_since < .15 * NS
                or self.ekf.p00 > radians(8)**2
                or self.vision is None or self.ekf.last_vision != self.vision[0]
                or not after < self.vision[0] or now - self.vision[0] > VISION_AGE
                or self.ekf.status == "awaiting_consensus"
                or abs(wrap(self.ekf.angle - self.vision[1])) > radians(12)):
            return None
        return self.ekf.angle, self.vision[1]

    def flag_is(self, key, expected, after=None):
        row = self.flags.get(key)
        return (row is not None and row[1] == expected and time.monotonic() - row[0] <= 2.
                and (after is None or row[0] >= after))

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

    def stop(self):
        now = time.monotonic()
        self.arm.publish(Bool(data=False))
        future = self.stop_service.call_async(Trigger.Request())
        if not self.spin(1.5, lambda: future.done() and self.flag_is("armed", False, now)):
            raise RuntimeError("STOP/disarm not confirmed")
        if not future.result().success:
            raise RuntimeError("STOP was rejected")
        self.needs_stop = False

    def pulse(self, direction, duration):
        if (self.observation() is None or not self.flag_is("armed", False)
                or not self.flag_is("fault", False) or self.count_publishers(MOTORS + "/command") != 1
                or self.count_publishers("/finger/arm") != 1 or self.count_publishers(MOTORS + "/state") != 1):
            raise RuntimeError("pulse refused: feedback, motor flags, or DDS publishers changed")
        try:
            start = time.monotonic()
            self.needs_stop = True
            self.arm.publish(Bool(data=True))
            if not self.spin(1.5, lambda: self.flag_is("armed", True, start)):
                raise RuntimeError("ARM not confirmed")
            now = time.time_ns()
            offset = self.clock_offset()
            if (offset is None or abs(offset - self.offset) > .035 * NS
                    or now - self.state[-1][1] > .15 * NS or self.observation() is None
                    or not self.flag_is("fault", False)):
                raise RuntimeError("fresh feedback, state and stable board clock required after ARM")
            anchor = self.state[-1][2]
            msg = JointState()
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(now - offset - 4_000_000, NS)
            msg.name, msg.position = JOINTS, list(anchor)
            # Firmware has a model-angle interface; aim just beyond the pulse
            # and terminate it explicitly with STOP, without streaming commands.
            msg.position[3] += direction * (duration + .04)
            self.block_vision_until = now + int((duration + .38) * NS)
            self.command.publish(msg)
            if self.spin(duration, lambda: not self.flag_is("armed", True) or not self.flag_is("fault", False)):
                raise RuntimeError("ARM dropped or fault reported during pulse")
        finally:
            self.stop()
        stop_ns = time.time_ns()
        if not self.spin(2.8, lambda: self.observation(stop_ns + .30 * NS) is not None
                         and self.state[-1][1] > stop_ns):
            raise RuntimeError("fresh post-pulse visual/IMU feedback not available")
        moved = np.asarray(self.state[-1][2]) - anchor
        if moved[3] * direction < .005 or np.max(np.abs(moved[:3])) > .004:
            raise RuntimeError("J4 command not accepted, or another modeled joint moved")
        return self.observation()

    def zero(self, obs):
        if abs(obs[0]) > radians(105):
            raise RuntimeError("pose outside the tested J4 return envelope")
        self.enable_commands()
        for index in range(38):
            angle, optical = obs
            print(f"{index:02}: J4 EKF {degrees(angle):+.2f}°, AprilTag {degrees(optical):+.2f}°", flush=True)
            if abs(angle) <= TOLERANCE:
                if abs(optical) > radians(5):
                    raise RuntimeError("inside EKF zero tolerance, but AprilTag disagrees")
                if self.inclination is None or abs(self.inclination) > radians(6):
                    raise RuntimeError("inside EKF zero tolerance, but gravity cross-check disagrees")
                return
            direction = -1 if angle > 0 else 1
            duration = .10 if abs(angle) > radians(6) else .055
            obs = self.pulse(direction, duration)
            progress = wrap(obs[0] - angle) * direction
            if not radians(.25) <= progress <= radians(12) or abs(obs[0]) >= abs(angle):
                raise RuntimeError(f"unexpected J4 response: signed progress {degrees(progress):.2f}°")
        raise RuntimeError("pulse budget exhausted without confirming zero")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--zero", type=Path, required=True, help="archived zero-reference.json")
    p.add_argument("--trial", type=Path, action="append", required=True, help="signed J4 pulse record; repeat")
    p.add_argument("--execute-zero", action="store_true")
    args = p.parse_args()
    if args.execute_zero and os.getenv("RMW_IMPLEMENTATION") != "rmw_fastrtps_cpp":
        p.error("--execute-zero needs Fast DDS for the firmware's STOP service")
    load = lambda path: json.loads(path.read_text())
    cal = Calibration(load(args.zero), [load(path) for path in args.trial])
    rclpy.init(args=[])
    node = Experiment(cal)
    try:
        if args.execute_zero:
            if not node.spin(6., lambda: node.observation() is not None
                             and node.flag_is("armed", False) and node.flag_is("fault", False)):
                raise RuntimeError("no settled, agreeing J4 IMU/AprilTag feedback and disarmed status")
            obs = node.observation()
            print(f"ready: EKF {degrees(obs[0]):+.2f}°, AprilTag {degrees(obs[1]):+.2f}°, "
                  f"board offset {node.offset / 1e6:+.1f} ms", flush=True)
            node.zero(obs)
            check = f"; gravity check {degrees(node.inclination):+.2f}°" if node.inclination is not None else ""
            print(f"J4 inside EKF return tolerance; firmware disarmed{check}", flush=True)
        else:
            rclpy.spin(node)
    except (RuntimeError, KeyboardInterrupt) as exc:
        print(f"J4 stopped: {exc}", flush=True)
        return 1
    finally:
        try:
            if node.needs_stop:
                node.stop()
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
