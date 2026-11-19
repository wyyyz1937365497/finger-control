"""Measure each IMU's mounting rotation with bounded single-joint pulses.

For a pulse on one joint, every IMU that moves reports angular velocity along
that joint's body-frame axis. Stacking the axes a sensor sees (its link is
moved by all proximal joints) determines R_body_sensor by Wahba/SVD. No
declared mounting direction is trusted; the result is written as a measured
profile that LiveImuEstimator validates like any motor-probe profile.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import time
from pathlib import Path

import numpy as np

from ..ekf import ImuAssignment  # noqa: F401  (documents the consumed transform)
from ..kinematics import Kinematics
from .calibrate_imu import SCHEMA, model_binding
from .protocol import SerialTransport

SIM_DIR = Path(__file__).resolve().parents[2]
# Confirmed by the operator: motor -> joint (1-based).
MOTOR_JOINT = {4: 1, 1: 2, 3: 3, 2: 4}
CHANNEL_JOINT = [4, 3, 2, 1]  # IMU channel -> link/joint from the support sets


def _reply(transport, command, prefix, timeout=1.5):
    sent = time.monotonic()
    transport.send(command)
    while time.monotonic() - sent < timeout:
        lines = [e.fields.get("line", "") for e in transport.recent_events(80)
                 if e.fields.get("receipt_time_s", 0) >= sent
                 and e.fields.get("line", "").startswith(prefix)]
        if lines:
            return lines[-1].split("IMUALL")[0]
        time.sleep(0.005)
    raise RuntimeError(f"no reply to {command!r}")


def _collect(transport, seconds):
    rows = []
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        packets = transport.imu_packets(0.15)
        if len(packets) == 4:
            rows.append([np.asarray(packets[f"imu_ch{c}"]["gyro_sensor_rad_s"])
                         for c in range(4)])
        time.sleep(0.005)
    return np.asarray(rows) if rows else np.zeros((0, 4, 3))


def _pulse_axis(transport, motor, direction, pulse_ms):
    _reply(transport, f"MOVE {motor} {direction} {pulse_ms}",
           f"OK MOVE {motor} {direction} {pulse_ms}")
    rows = _collect(transport, pulse_ms / 1000 + 0.35)
    if len(rows) == 0:
        raise RuntimeError("no IMU samples during pulse")
    speed = np.linalg.norm(rows, axis=2)  # (samples, channels)
    axis = []
    for c in range(4):
        moving = rows[speed[:, c] > max(0.05, 0.5 * speed[:, c].max()), c]
        axis.append(moving.mean(axis=0) if len(moving) else np.zeros(3))
    return axis


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--manifest", type=Path, default=SIM_DIR / "models/manifest.json")
    parser.add_argument("--pulse-ms", type=int, default=40)
    parser.add_argument("--output", type=Path, default=SIM_DIR / "results/imu-mounts/profile.json")
    args = parser.parse_args(argv)
    manifest = json.loads(args.manifest.read_text())
    kin = Kinematics(manifest)
    transport = SerialTransport(args.port, stream_hz=0, auto_arm=False, threaded=False)
    measured = {}
    stationary_accel = None
    try:
        _reply(transport, "STOP", "OK STOPPED")
        _reply(transport, "STREAM 20", "OK STREAM 20")
        deadline = time.monotonic() + 2
        while len(transport.imu_packets(0.15)) != 4:
            if time.monotonic() > deadline:
                raise RuntimeError("four IMUs did not become fresh")
            time.sleep(0.01)
        accel_rows = []
        end = time.monotonic() + 0.8
        while time.monotonic() < end:
            packets = transport.imu_packets(0.15)
            if len(packets) == 4:
                accel_rows.append([np.asarray(packets[f"imu_ch{c}"]["accel_sensor_m_s2"])
                                   for c in range(4)])
            time.sleep(0.01)
        if not accel_rows:
            raise RuntimeError("no stationary accelerometer samples")
        stationary_accel = np.asarray(accel_rows).mean(axis=0)
        _reply(transport, "ARM", "OK ARMED")
        q = np.zeros(4)
        for motor, joint in sorted(MOTOR_JOINT.items(), key=lambda kv: kv[1]):
            axes = {}
            for direction in ("FWD", "REV"):
                axes[direction] = _pulse_axis(transport, motor, direction, args.pulse_ms)
            measured[joint] = axes
            print(f"joint J{joint} (motor {motor}) captured", flush=True)
        _reply(transport, "STOP", "OK STOPPED")
    finally:
        try:
            _reply(transport, "STOP", "OK STOPPED")
            _reply(transport, "STREAM 0", "OK STREAM 0")
        finally:
            transport.close()

    # Differential FWD-REV cancels gyro bias and doubles the rotation signal.
    differential = {}
    for joint, axes in measured.items():
        differential[joint] = [axes["FWD"][c] - axes["REV"][c] for c in range(4)]

    # Body-frame joint axes at the (rest) pose used for the pulses.
    body_axis = {}
    for motor, joint in MOTOR_JOINT.items():
        body = manifest["joints"][joint - 1]["body"]
        R_wb = kin.body_pose(q, body)[:3, :3]
        body_axis[joint] = R_wb.T @ kin.angular_jacobian(q, body)[:, joint - 1]

    signs = {}
    for joint in differential:
        strengths = [np.linalg.norm(v) for v in differential[joint]]
        best = int(np.argmax(strengths))
        if strengths[best] < 0.02:
            raise RuntimeError(f"J{joint}: no differential IMU response")
        signs[joint] = 1 if float(differential[joint][best] @ body_axis[joint]) >= 0 else -1

    world_g = -np.asarray(manifest["reference_dynamics"]["gravity_m_s2"], dtype=float)
    world_g /= np.linalg.norm(world_g)
    channels = []
    for c, joint in enumerate(CHANNEL_JOINT):
        body = manifest["joints"][joint - 1]["body"]
        R_wb = kin.body_pose(q, body)[:3, :3]
        expected_gravity = R_wb.T @ world_g
        measured_gravity = stationary_accel[c]
        measured_gravity /= np.linalg.norm(measured_gravity)
        axis_pairs = []
        for m_joint in range(1, joint + 1):
            vec = differential[m_joint][c]
            if np.linalg.norm(vec) < 0.02:
                continue
            axis_pairs.append((vec / np.linalg.norm(vec),
                               signs[m_joint] * body_axis[m_joint], f"J{m_joint}"))
        best = None
        for gsign in (1.0, -1.0):
            pairs = [(measured_gravity, gsign * expected_gravity, "gravity")] + axis_pairs
            M = sum(np.outer(target, source) for source, target, _ in pairs)
            U, _, Vt = np.linalg.svd(M)
            D = np.diag([1.0, 1.0, np.sign(np.linalg.det(U @ Vt))])
            R_bs = U @ D @ Vt
            errors = [(name, float(np.degrees(np.arccos(np.clip((R_bs @ source) @ target, -1, 1)))))
                      for source, target, name in pairs]
            score = max(e for _, e in errors)
            if best is None or score < best[0]:
                best = (score, R_bs, errors, gsign)
        max_error, R_bs, errors, gsign = best
        if max_error > 25.0:
            raise RuntimeError(f"MPU{c}: mount fit rejected, max axis error {max_error:.1f} deg "
                               f"({[f'{n}:{e:.0f}' for n, e in errors]})")
        body = manifest["joints"][joint - 1]["body"]
        channels.append({"channel": c, "joint": f"J{joint}", "body": body,
                         "R_body_sensor": R_bs.tolist(),
                         "gyro_bias_rad_s": [0.0, 0.0, 0.0],
                         "axes_used": len(pairs),
                         "max_axis_error_deg": float(max(errors))})
        print(f"MPU{c} -> J{joint} ({body}): axes={len(pairs)} "
              f"max_error={max(errors):.1f} deg", flush=True)

    profile = {"schema": SCHEMA, "binding": model_binding(manifest),
               "method": "bounded_single_joint_pulses_wahba",
               "reference_q_rad": [0.0] * 4, "reference_pose_verified": False,
               "base_assumption": "operator-declared rest pose; joints near zero during pulses",
               "channel_mapping_verified": True, "heading_observed": True,
               "accel_bias_calibrated": False, "accel_scale_calibrated": False,
               "channel_to_joint": CHANNEL_JOINT,
               "motor_to_joint": [MOTOR_JOINT[m] for m in (1, 2, 3, 4)],
               "motor_direction_signs": [signs[j] for j in (1, 2, 3, 4)],
               "channels": channels}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(profile, indent=2) + "\n")
    print("IMU_MOUNTS_SAVED " + str(args.output), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
