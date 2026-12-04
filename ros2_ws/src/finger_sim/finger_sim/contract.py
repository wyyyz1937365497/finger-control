"""Stamped aggregate command contract for the MuJoCo bench only."""
from __future__ import annotations

import numpy as np
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState

JOINT_NAMES = ("J1", "J2", "J3", "J4")
MAX_AGE_S = 0.25
MAX_FUTURE_S = 0.05

SIM_COMMAND_TOPIC = "/finger/sim/motors/command"
SIM_ARM_TOPIC = "/finger/sim/arm"
SIM_STOP_SERVICE = "/finger/sim/stop"
SIM_MOTOR_TOPIC = "/finger/sim/motor/J{}"
SIM_STATE_TOPIC = "/finger/sim/motors/state"
SIM_ARMED_TOPIC = "/finger/sim/motors/armed"
SIM_FAULT_TOPIC = "/finger/sim/motors/fault"
SIM_COAST_TOPIC = "/finger/sim/coast_s"
SIM_STALL_TOPIC = "/finger/sim/stall_joint"


def command_qos() -> QoSProfile:
    """Reliable keep-last depth 1."""
    return QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)


def stamp_seconds(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def validate_command(msg: JointState, now_s: float):
    """Return ``(positions, "")`` for a valid command, else ``(None, reason)``."""
    if list(msg.name) != list(JOINT_NAMES):
        return None, f"names must be {list(JOINT_NAMES)}, got {list(msg.name)}"
    if len(msg.position) != len(JOINT_NAMES):
        return None, f"position must have 4 values, got {len(msg.position)}"
    values = np.asarray(msg.position, dtype=float)
    if not np.all(np.isfinite(values)):
        return None, "position contains a non-finite value"
    stamp = stamp_seconds(msg.header.stamp)
    if stamp <= 0.0:
        return None, "missing Unix header stamp"
    age = now_s - stamp
    if age > MAX_AGE_S:
        return None, f"stale command ({age * 1e3:.0f} ms old)"
    if age < -MAX_FUTURE_S:
        return None, f"command from the future ({-age * 1e3:.0f} ms)"
    return values, ""


def make_command(positions, stamp=None, frame_id: str = "") -> JointState:
    """Build the exact message shape the motor wire expects."""
    msg = JointState()
    if stamp is not None:
        msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.name = list(JOINT_NAMES)
    msg.position = [float(value) for value in positions]
    return msg
