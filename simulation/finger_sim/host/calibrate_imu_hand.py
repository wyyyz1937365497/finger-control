"""Turn the hand-measured manifest mounts into the EKF calibration profile.

The manifest stores each IMU's hand-measured mount as T_body_sensor. This
script measures the stationary accelerometer/gyro, checks that each mount is
consistent with gravity at the declared reference pose (q = 0), and applies
the minimal residual rotation so gravity matches exactly. The result is the
finger-imu-calibration-1 profile consumed by LiveImuEstimator/JointEkf.
"""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from ..kinematics import Kinematics
from .calibrate_imu import SCHEMA, model_binding
from .protocol import SerialTransport

SIM_DIR = Path(__file__).resolve().parents[2]


def _reply(transport, command, prefix, timeout=1.5):
    sent = time.monotonic()
    transport.send(command)
    while time.monotonic() - sent < timeout:
        for event in transport.recent_events(80):
            if (float(event.fields.get("receipt_time_s", 0)) >= sent
                    and event.fields.get("line", "").startswith(prefix)):
                return event.fields["line"].split("IMUALL")[0]
        time.sleep(0.005)
    raise RuntimeError(f"no reply to {command!r}")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--manifest", type=Path, default=SIM_DIR / "models/manifest.json")
    parser.add_argument("--seconds", type=float, default=3.0)
    parser.add_argument("--max-correction-deg", type=float, default=15.0)
    parser.add_argument("--output", type=Path,
                        default=SIM_DIR / "results/imu-mounts/profile-hand.json")
    args = parser.parse_args(argv)
    manifest = json.loads(args.manifest.read_text())
    kin = Kinematics(manifest)
    mapping = {}
    mounts = {}
    for imu in manifest["imus"]:
        measurement = imu.get("manual_measurement")
        if not measurement:
            raise RuntimeError(f"{imu['name']}: no hand measurement in the manifest")
        channel = int(measurement["channel"])
        mapping[channel] = int(imu["joint"][1:])
        mounts[channel] = imu
    if sorted(mapping) != [0, 1, 2, 3]:
        raise RuntimeError(f"manifest channel mapping is not a permutation: {mapping}")

    transport = SerialTransport(args.port, stream_hz=0, auto_arm=False, threaded=False)
    rows = [[] for _ in range(4)]
    try:
        time.sleep(2.5)  # opening the port resets the ESP32; wait for its boot
        _reply(transport, "STOP", "OK STOPPED")
        _reply(transport, "STREAM 20", "OK STREAM 20")
        deadline = time.monotonic() + 8
        while len(transport.imu_packets(0.15)) != 4:
            if time.monotonic() > deadline:
                raise RuntimeError("four IMUs did not become fresh")
            time.sleep(0.01)
        end = time.monotonic() + args.seconds
        while time.monotonic() < end:
            packets = transport.imu_packets(0.15)
            if len(packets) == 4:
                for channel in range(4):
                    packet = packets[f"imu_ch{channel}"]
                    rows[channel].append(np.concatenate([
                        packet["accel_sensor_m_s2"], packet["gyro_sensor_rad_s"]]))
            time.sleep(0.01)
        _reply(transport, "STOP", "OK STOPPED")
        _reply(transport, "STREAM 0", "OK STREAM 0")
    finally:
        transport.close()

    gravity = -np.asarray(manifest["reference_dynamics"]["gravity_m_s2"], dtype=float)
    gravity /= np.linalg.norm(gravity)
    reference = np.zeros(4)
    channels = []
    worst = 0.0
    for channel in range(4):
        values = np.asarray(rows[channel])
        if len(values) < 20:
            raise RuntimeError(f"MPU{channel}: too few stationary samples ({len(values)})")
        accel = values[:, :3].mean(axis=0)
        bias = values[:, 3:].mean(axis=0)
        joint = mapping[channel]
        body = manifest["joints"][joint - 1]["body"]
        R_hand = np.asarray(mounts[channel]["T_body_sensor"], dtype=float)[:3, :3]
        expected = kin.body_pose(reference, body)[:3, :3].T @ gravity
        expected /= np.linalg.norm(expected)
        measured = R_hand @ (accel / np.linalg.norm(accel))
        correction, _ = Rotation.align_vectors(expected[None, :], measured[None, :])
        angle = float(np.degrees(np.arccos(np.clip(measured @ expected, -1, 1))))
        # Gravity fixes two degrees of freedom; the hand measurement supplies
        # the heading. align_vectors applies the minimal (heading-preserving)
        # residual, so no heading is invented.
        R_bs = correction.as_matrix() @ R_hand
        worst = max(worst, angle)
        channels.append({
            "channel": channel, "joint": f"J{joint}", "body": body,
            "R_body_sensor": R_bs.tolist(),
            "gyro_bias_rad_s": bias.tolist(),
            "mean_accel_m_s2": accel.tolist(),
            "mean_accel_norm_m_s2": float(np.linalg.norm(accel)),
            "hand_mount_euler_deg": [mounts[channel]["manual_measurement"]["euler_x_deg"],
                                     mounts[channel]["manual_measurement"]["euler_y_deg"]],
            "gravity_correction_deg": angle,
        })
        print(f"MPU{channel} -> J{joint}: |a|={np.linalg.norm(accel):.3f} m/s^2 "
              f"correction={angle:.2f} deg bias={np.round(bias, 4).tolist()}", flush=True)
    if worst > args.max_correction_deg:
        raise RuntimeError(
            f"hand mount disagrees with gravity by {worst:.1f} deg (> {args.max_correction_deg}); "
            "check the Euler order/sign or hold the declared zero pose")

    profile = {
        "schema": SCHEMA, "binding": model_binding(manifest),
        "method": "hand_measured_manifest_mounts_plus_stationary_gravity",
        "reference_q_rad": reference.tolist(), "reference_pose_verified": False,
        "base_assumption": "finger held at the declared reference pose during the measurement",
        "channel_mapping_verified": True, "heading_observed": True,
        "accel_bias_calibrated": False, "accel_scale_calibrated": False,
        "channel_to_joint": [mapping[c] for c in range(4)],
        "motor_to_joint": [2, 4, 3, 1],
        "motor_direction_signs": [1, 1, 1, 1],
        "channels": channels,
        "max_gravity_correction_deg": worst,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(profile, indent=2) + "\n")
    print(f"PROFILE_SAVED {args.output} (worst correction {worst:.2f} deg)", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
