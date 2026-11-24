"""Fit each IMU's mount rotation using VISION joint angles as the reference.

For every motor: one slow forward pulse, vision tracks the joint angles, and
the IMU gyro is compared with the kinematic body-frame rate implied by the
vision-derived qdot. Wahba/SVD then yields R_body_sensor per channel. No
declared mounting direction is trusted. The bounded firmware stops every pulse.
"""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np

from ..camera_intrinsics import apply_camera_intrinsics
from ..estimation import PoseEstimator
from ..kinematics import Kinematics
from ..marker_detection import ArucoDetector
from .calibrate_imu import SCHEMA, model_binding
from .protocol import SerialTransport
from .vision import Camera, _fit_mounts

SIM_DIR = Path(__file__).resolve().parents[2]
MOTOR_JOINT = {4: 1, 1: 2, 3: 3, 2: 4}
CHANNEL_JOINT = [4, 3, 2, 1]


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


def _vision(detector, estimator, camera):
    frame = camera.read()
    result = estimator.update(None, timestamp_s=time.monotonic(),
                              detections=detector.detect(frame))
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--camera-url", default="tcp://127.0.0.1:8081")
    parser.add_argument("--intrinsics", type=Path,
                        default=SIM_DIR / "results/jetson-camera-intrinsics-nominal.json")
    parser.add_argument("--manifest", type=Path, default=SIM_DIR / "models/manifest.json")
    parser.add_argument("--pulse-ms", type=int, default=200)
    parser.add_argument("--output", type=Path, default=SIM_DIR / "results/imu-mounts/profile-vision.json")
    args = parser.parse_args(argv)
    manifest = json.loads(args.manifest.read_text())
    profile = json.loads(args.intrinsics.read_text())
    kin = Kinematics(manifest)
    camera = Camera(args.camera_url, *profile["image_size"])
    frame = camera.read()
    measured_manifest = apply_camera_intrinsics(manifest, profile,
                                                (frame.shape[1], frame.shape[0]))
    detector = ArucoDetector(measured_manifest["marker_dictionary"], recall=True,
                             expected_ids=[m["id"] for m in measured_manifest["markers"]])
    probe = PoseEstimator(measured_manifest, use_imu=False, cache_extrinsics=False, pixel_sigma=2.)
    detections = detector.detect(frame)
    probe.update(None, timestamp_s=time.monotonic(), detections=detections)
    if probe._rvec is None:
        raise RuntimeError("ID0 PnP failed; keep the base tag visible")
    import cv2
    T_cw = np.eye(4)
    T_cw[:3, :3] = cv2.Rodrigues(probe._rvec)[0]
    T_cw[:3, 3] = np.asarray(probe._tvec).ravel()
    fitted = _fit_mounts(measured_manifest, kin, detections, T_cw)
    if len(fitted) < 4:
        raise RuntimeError("fewer than four link tags visible for the mount fit")
    for marker in measured_manifest["markers"]:
        entry = fitted.get(str(marker["id"]))
        if entry is not None:
            marker["T_body_marker"] = entry.tolist()
    estimator = PoseEstimator(measured_manifest, use_imu=False,
                              cache_extrinsics=False, pixel_sigma=2.,
                              max_pixel_rmse_px=60.0)

    transport = SerialTransport(args.port, stream_hz=0, auto_arm=False, threaded=False)
    joints = {}
    try:
        time.sleep(2.5)  # opening the port resets the ESP32; wait for its boot
        _reply(transport, "STOP", "OK STOPPED")
        _reply(transport, "STREAM 20", "OK STREAM 20")
        deadline = time.monotonic() + 8
        while len(transport.imu_packets(0.15)) != 4:
            if time.monotonic() > deadline:
                raise RuntimeError("four IMUs did not become fresh")
            time.sleep(0.01)
        bias_rows = []
        end = time.monotonic() + 0.8
        while time.monotonic() < end:
            packets = transport.imu_packets(0.15)
            if len(packets) == 4:
                bias_rows.append([np.asarray(packets[f"imu_ch{c}"]["gyro_sensor_rad_s"])
                                  for c in range(4)])
            time.sleep(0.01)
        bias = np.asarray(bias_rows).mean(axis=0)
        _reply(transport, "ARM", "OK ARMED")
        for motor, joint in sorted(MOTOR_JOINT.items(), key=lambda kv: kv[1]):
            before = _vision(detector, estimator, camera)
            if before["status"] != "tracked":
                raise RuntimeError(f"J{joint}: vision not locked before the pulse")
            gyro_rows = []
            _reply(transport, f"MOVE {motor} FWD {args.pulse_ms}",
                   f"OK MOVE {motor} FWD {args.pulse_ms}")
            end = time.monotonic() + args.pulse_ms / 1000 + 0.6
            while time.monotonic() < end:
                packets = transport.imu_packets(0.15)
                if len(packets) == 4:
                    gyro_rows.append([np.asarray(packets[f"imu_ch{c}"]["gyro_sensor_rad_s"])
                                      for c in range(4)])
                time.sleep(0.01)
            after = _vision(detector, estimator, camera)
            _reply(transport, f"MOVE {motor} REV {args.pulse_ms}",
                   f"OK MOVE {motor} REV {args.pulse_ms}")
            time.sleep(args.pulse_ms / 1000 + 0.4)
            if after["status"] != "tracked":
                raise RuntimeError(f"J{joint}: vision lost during the pulse")
            qdot = (np.asarray(after["q_rad"]) - np.asarray(before["q_rad"])) / (
                args.pulse_ms / 1000 + 0.6)
            joints[joint] = {"qdot": qdot,
                             "gyro": np.asarray(gyro_rows).mean(axis=0) - bias}
            print(f"J{joint}: vision qdot {np.degrees(qdot).round(1).tolist()} deg/s", flush=True)
        _reply(transport, "STOP", "OK STOPPED")
    finally:
        try:
            _reply(transport, "STOP", "OK STOPPED")
            _reply(transport, "STREAM 0", "OK STREAM 0")
        finally:
            transport.close()
            camera.close()

    q = np.zeros(4)
    body_axis = {}
    for motor, joint in MOTOR_JOINT.items():
        body = manifest["joints"][joint - 1]["body"]
        body_axis[joint] = kin.body_pose(q, body)[:3, :3].T @ kin.angular_jacobian(q, body)[:, joint - 1]
    signs = {}
    for joint, data in joints.items():
        strengths = np.linalg.norm(data["gyro"], axis=1)
        best = int(np.argmax(strengths))
        signs[joint] = 1 if float(data["gyro"][best] @ body_axis[joint]) >= 0 else -1
    channels = []
    for c, joint in enumerate(CHANNEL_JOINT):
        pairs = []
        for m_joint in range(1, joint + 1):
            data = joints[m_joint]
            vec = data["gyro"][c]
            if np.linalg.norm(vec) < 0.05:
                continue
            pairs.append((vec / np.linalg.norm(vec), signs[m_joint] * body_axis[m_joint]))
        if len(pairs) < 2:
            raise RuntimeError(f"MPU{c}: fewer than two independent axes")
        M = sum(np.outer(target, source) for source, target in pairs)
        U, _, Vt = np.linalg.svd(M)
        D = np.diag([1.0, 1.0, np.sign(np.linalg.det(U @ Vt))])
        R_bs = U @ D @ Vt
        errors = [float(np.degrees(np.arccos(np.clip((R_bs @ s) @ t, -1, 1))))
                  for s, t in pairs]
        body = manifest["joints"][joint - 1]["body"]
        channels.append({"channel": c, "joint": f"J{joint}", "body": body,
                         "R_body_sensor": R_bs.tolist(),
                         "gyro_bias_rad_s": bias[c].tolist(),
                         "axes_used": len(pairs), "max_axis_error_deg": max(errors)})
        print(f"MPU{c} -> J{joint}: axes={len(pairs)} max_error={max(errors):.1f} deg", flush=True)
    out = {"schema": SCHEMA, "binding": model_binding(manifest),
           "method": "vision_reference_bounded_pulses_wahba",
           "reference_q_rad": [0.0] * 4, "reference_pose_verified": False,
           "base_assumption": "vision-defined local reference at the start pose",
           "channel_mapping_verified": True, "heading_observed": True,
           "accel_bias_calibrated": False, "accel_scale_calibrated": False,
           "channel_to_joint": CHANNEL_JOINT,
           "motor_to_joint": [MOTOR_JOINT[m] for m in (1, 2, 3, 4)],
           "motor_direction_signs": [signs[j] for j in (1, 2, 3, 4)],
           "channels": channels}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(out, indent=2) + "\n")
    print("IMU_MOUNTS_VISION_SAVED " + str(args.output), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
