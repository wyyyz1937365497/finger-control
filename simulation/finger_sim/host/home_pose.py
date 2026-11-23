"""Check or return to a recorded mechanical zero using vision and four IMUs."""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np

from ..estimation import PoseEstimator
from ..marker_detection import ArucoDetector
from .protocol import SerialTransport
from .vision import Camera
from .zero_reference import ZeroReference, _write_json

SIM_DIR = Path(__file__).resolve().parents[2]
# Confirmed by the operator: M4=J1 base, M1=J2 abduction, M3=J3, M2=J4 tip.
DEFAULT_MOTOR_JOINT = {4: 1, 1: 2, 3: 3, 2: 4}


def _reply(transport, command, prefix, timeout=1.5):
    sent = time.monotonic()
    transport.send(command)
    while time.monotonic() - sent < timeout:
        lines = [e.fields.get("line", "") for e in transport.recent_events(80)
                 if e.fields.get("receipt_time_s", 0) >= sent
                 and e.fields.get("line", "").startswith(prefix)]
        if lines:
            return lines[-1]
        time.sleep(0.005)
    raise RuntimeError(f"no reply to {command!r}")


def _stopped(transport):
    _reply(transport, "STOP", "OK STOPPED")
    status = _reply(transport, "STATUS", "STATUS").split("IMUALL")[0].strip()
    fields = dict(token.split("=", 1) for token in status.split()[1:] if "=" in token)
    if any(fields.get(key) != "0" for key in ("armed", "active", "remaining_ms")):
        raise RuntimeError(f"firmware is not stopped: {status}")
    return status, fields


def _imu_window(transport):
    start = time.monotonic()
    rows = {}
    while time.monotonic() - start < .5:
        for name, packet in transport.imu_packets(.15).items():
            if packet["timestamp_s"] >= start:
                rows.setdefault(name, {})[packet["seq"]] = packet
        time.sleep(.005)
    return {name: list(packets.values()) for name, packets in rows.items()}


def _observe(camera, detector, estimator, reference, transport, preview, show):
    packets = _imu_window(transport)
    frame = camera.read()
    stamp = camera.host_read_complete_s
    if frame.shape[1::-1] != reference.size:
        raise ValueError(f"camera image does not match reference size {reference.size}")
    if any(abs(stamp - rows[-1]["timestamp_s"]) > .20 for rows in packets.values()):
        raise ValueError("IMU window and camera frame are too far apart in host time")
    detections = detector.detect(frame)
    if detections:
        cv2.aruco.drawDetectedMarkers(
            frame, [corners.astype(np.float32).reshape(1, 4, 2) for corners in detections.values()],
            np.array(list(detections), np.int32).reshape(-1, 1))
    cv2.imwrite(str(preview), frame)
    if show:
        cv2.imshow("Mechanical zero - Q/Esc to stop", frame)
        if cv2.waitKey(1) & 255 in (ord("q"), 27):
            raise RuntimeError("operator aborted homing")
    pose, visual = reference.visual(detections)
    imu = reference.inertial(packets)
    estimator.set_camera_calibration(pose, source=visual["base_pose_mode"])
    # The IMUs are deliberately not used to invent a joint angle or fill lost vision.
    solve = estimator.update(None, detections=detections, joint_prior=np.zeros(len(reference.manifest["joints"])))
    q = np.degrees(solve["q_rad"])
    good = solve["status"] == "tracked" and solve["obs_rank"] == len(q)
    return {
        **visual, **imu, "host_frame_receipt_s": stamp, "marker_ids": sorted(detections),
        "q_deg": q.tolist() if good else None, "solve_status": solve["status"],
        "solve_pixel_rmse": solve["pixel_rmse"], "notes": solve["notes"],
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--camera-url", default="tcp://127.0.0.1:8081")
    parser.add_argument("--manifest", type=Path, default=SIM_DIR / "models/manifest.json")
    parser.add_argument("--zero-reference", type=Path, required=True)
    parser.add_argument("--move", action="store_true", help="allow short motor pulses; default is stopped check")
    parser.add_argument("--tolerance-deg", type=float, default=4.0)
    parser.add_argument("--pulse-ms", type=int, default=20)
    parser.add_argument("--max-pulses", type=int, default=24)
    parser.add_argument("--show", action="store_true")
    parser.add_argument("--output", type=Path, default=SIM_DIR / "results/physical-motion/home")
    args = parser.parse_args(argv)
    if not (1 <= args.pulse_ms <= 20 and 1 <= args.max_pulses <= 24 and 0 < args.tolerance_deg <= 4):
        parser.error("bounds: pulse 1..20 ms, max-pulses 1..24, tolerance 0..4 deg")
    args.output.mkdir(parents=True, exist_ok=True)
    manifest = json.loads(args.manifest.read_text())
    reference = ZeroReference(manifest, json.loads(args.zero_reference.read_text()))
    detector = ArucoDetector(manifest["marker_dictionary"], recall=True, expected_ids=sorted(reference.ids))
    estimator = PoseEstimator(reference.manifest, use_imu=False, max_pixel_rmse_px=5.)
    bounds = np.degrees([j["range_rad"] for j in manifest["joints"]])
    report = {"status": "failed", "zero_reference": str(args.zero_reference),
              "move_enabled": args.move, "pulses": [], "history": []}
    transport = camera = None
    try:
        transport = SerialTransport(args.port, auto_arm=False, stream_hz=0, threaded=False)
        time.sleep(2.5)  # opening some ESP32 ports resets the board
        report["initial_motor_status"], fields = _stopped(transport)
        if args.move and args.pulse_ms > int(fields.get("max_ms", "0")):
            raise RuntimeError("firmware does not support the requested bounded pulse")
        camera = Camera(args.camera_url, *reference.size)
        _reply(transport, "STREAM 20", "OK STREAM 20")
        polarity = {}
        previous = None
        confirmations = 0
        while True:
            row = _observe(camera, detector, estimator, reference, transport,
                           args.output / "preview.jpg", args.show)
            report["history"].append(row)
            if row["q_deg"] is None or not row["imu_stationary"]:
                raise RuntimeError("visual pose or stationary IMU check unavailable")
            q = np.asarray(row["q_deg"])
            if previous is not None:
                joint, direction, before = previous
                delta = q - before
                if np.max(np.abs(delta)) > 5.:
                    raise RuntimeError("post-pulse pose changed by more than 5 degrees")
                if abs(delta[joint]) < .5:
                    raise RuntimeError("pulse response too small to verify direction")
                measured_polarity = int(np.sign(delta[joint])) * direction
                if joint in polarity and (polarity[joint] != measured_polarity or
                                          abs(q[joint]) >= abs(before[joint])):
                    raise RuntimeError("pulse did not reduce the selected joint error")
                polarity[joint] = measured_polarity
                previous = None
            joint = int(np.argmax(np.abs(q)))
            near = abs(q[joint]) <= args.tolerance_deg
            if near and row["vision_at_zero"] and row["imu_at_zero"]:
                confirmations += 1
                if confirmations == 3:
                    report.update(status="homed" if args.move else "at_zero", q_deg=q.tolist())
                    break
                continue
            confirmations = 0
            if not args.move:
                status = "zero_unconfirmed" if near or row["vision_at_zero"] else "not_at_zero"
                report.update(status=status, q_deg=q.tolist())
                break
            if near or row["vision_at_zero"]:
                raise RuntimeError("inconsistent visual, joint-angle or gravity zero checks")
            if np.any(q <= bounds[:, 0] + 1.) or np.any(q >= bounds[:, 1] - 1.):
                raise RuntimeError("visual solution too close to a joint limit")
            if len(report["pulses"]) >= args.max_pulses:
                report.update(status="limit_reached", q_deg=q.tolist())
                break
            if time.monotonic() - row["host_frame_receipt_s"] > 1.5:
                raise RuntimeError("visual observation too old to drive")
            sign = -int(np.sign(q[joint])) * polarity.get(joint, 1)
            motor = next(m for m, j in DEFAULT_MOTOR_JOINT.items() if j == joint + 1)
            direction = "FWD" if sign > 0 else "REV"
            previous = (joint, sign, q)
            _reply(transport, "ARM", "OK ARMED")
            command = f"MOVE {motor} {direction} {args.pulse_ms}"
            report["pulses"].append({"command": command, "joint": joint + 1,
                                     "before_deg": q.tolist()})
            _reply(transport, command, f"OK {command}")
            time.sleep(args.pulse_ms / 1000)
            _stopped(transport)
            time.sleep(.3)
    except (OSError, RuntimeError, ValueError, cv2.error, KeyboardInterrupt) as error:
        report.update(status="failed", error=f"{type(error).__name__}: {error}")
    finally:
        if transport is not None:
            try:
                report["final_motor_status"], _ = _stopped(transport)
                _reply(transport, "STREAM 0", "OK STREAM 0")
            except (OSError, RuntimeError) as error:
                report.update(status="failed", stop_error=str(error))
            finally:
                transport.close()
        if camera is not None:
            try:
                camera.close()
            except RuntimeError as error:
                report.update(status="failed", camera_error=str(error))
        if args.show:
            cv2.destroyAllWindows()
        _write_json(args.output / "report.json", report)
    print("HOME_DONE " + json.dumps(report), flush=True)
    return 0 if report["status"] in ("at_zero", "homed") else 1


if __name__ == "__main__":
    raise SystemExit(main())
