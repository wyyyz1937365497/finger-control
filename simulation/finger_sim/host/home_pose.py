"""Drive the finger to the declared upright pose using marker vision.

Each correction is a balanced forward/reverse pulse pair, so the mechanism
returns to the same place if the guess is wrong. Requires the bounded firmware;
always sends STOP on exit. Motor->joint mapping defaults to the measured
support order from the single-pulse probes (M1..M4 -> J1..J4 is NOT assumed).
"""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np

from ..camera_intrinsics import apply_camera_intrinsics
from ..estimation import PoseEstimator
from ..marker_detection import ArucoDetector
from .protocol import SerialTransport
from .vision import Camera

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


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--camera-url", default="tcp://127.0.0.1:8081")
    parser.add_argument("--intrinsics", type=Path,
                        default=SIM_DIR / "results/jetson-camera-intrinsics-nominal.json")
    parser.add_argument("--manifest", type=Path, default=SIM_DIR / "models/manifest.json")
    parser.add_argument("--marker-calibration", type=Path,
                        help="fitted marker-mount profile; required for physical use")
    parser.add_argument("--joints", type=int, nargs="+", default=[1, 2, 3, 4])
    parser.add_argument("--unbalanced", action="store_true",
                        help="correct in one direction only (no return half)")
    parser.add_argument("--tolerance-deg", type=float, default=4.0)
    parser.add_argument("--pulse-ms", type=int, default=20)
    parser.add_argument("--max-pulses", type=int, default=24)
    parser.add_argument("--show", action="store_true", help="keep a live camera window open")
    parser.add_argument("--output", type=Path, default=SIM_DIR / "results/physical-motion/home")
    args = parser.parse_args(argv)
    if not (1 <= args.pulse_ms <= 120 and 1 <= args.max_pulses <= 60 and 0 < args.tolerance_deg <= 15):
        parser.error("bounds: pulse 1..120, max-pulses 1..60, tolerance 0..15 deg")
    args.output.mkdir(parents=True, exist_ok=True)
    manifest = json.loads(args.manifest.read_text())
    profile = json.loads(args.intrinsics.read_text())
    camera = Camera(args.camera_url, *profile["image_size"])
    frame = camera.read()
    for _ in range(3):
        frame = camera.read()
    measured = apply_camera_intrinsics(manifest, profile, (frame.shape[1], frame.shape[0]))
    estimator = PoseEstimator(measured, use_imu=False, cache_extrinsics=False, pixel_sigma=2.,
                              calibration=(None if args.marker_calibration is None else
                                           json.loads(args.marker_calibration.read_text())))
    detector = ArucoDetector(measured["marker_dictionary"], recall=True,
                             expected_ids=[m["id"] for m in measured["markers"]])
    transport = SerialTransport(args.port, stream_hz=0, auto_arm=False, threaded=False)
    report = {"status": "running", "mapping": DEFAULT_MOTOR_JOINT}
    history = []
    try:
        _reply(transport, "STOP", "OK STOPPED")
        status = _reply(transport, "STATUS", "STATUS").split("IMUALL")[0]
        fields = dict(t.split("=", 1) for t in status.split()[1:] if "=" in t)
        max_ms = int(fields.get("max_ms", "0"))
        if max_ms < args.pulse_ms:
            raise RuntimeError(f"firmware max_ms={max_ms} < requested pulse {args.pulse_ms}: {status}")
        if fields.get("armed") != "0" or fields.get("active") != "0":
            raise RuntimeError(f"not idle at start: {status}")
        _reply(transport, "ARM", "OK ARMED")
        sign = {j: 1 for j in range(1, 5)}
        pulses = 0
        for iteration in range(12):
            detections = detector.detect(frame)
            result = estimator.update(None, timestamp_s=time.monotonic(),
                                      detections=detections)
            q = np.degrees(result["q_rad"])
            annotated = frame.copy()
            if detections:
                cv2.aruco.drawDetectedMarkers(
                    annotated, [c.astype(np.float32).reshape(1, 4, 2)
                                for c in detections.values()],
                    np.array(list(detections), np.int32).reshape(-1, 1))
            cv2.putText(annotated, f"q_deg {np.round(q,1).tolist()} {result['status']}",
                        (20, 40), cv2.FONT_HERSHEY_SIMPLEX, .9, (0, 255, 255), 2)
            cv2.imwrite(str(args.output / "preview.jpg"), annotated,
                        [cv2.IMWRITE_JPEG_QUALITY, 92])
            if args.show:
                cv2.imshow("Finger homing - Q/Esc to abort", annotated)
                key = cv2.waitKey(1) & 255
                if key in (ord("q"), 27):
                    raise RuntimeError("operator aborted homing")
            history.append({"q_deg": q.tolist(), "status": result["status"]})
            print(json.dumps({"q_deg": np.round(q, 2).tolist(), "status": result["status"]}), flush=True)
            if not result["camera_calibrated"] or result["status"] != "tracked":
                print(json.dumps({"visual_solve": "unavailable", "notes": result.get("notes")}), flush=True)
                time.sleep(0.3)
                frame = camera.read()
                continue
            worst = max((j for j in args.joints if j - 1 < len(q)),
                        key=lambda j: abs(q[j - 1]), default=0)
            if worst == 0 or abs(q[worst - 1]) <= args.tolerance_deg:
                report.update(status="homed", q_deg=q.tolist(), pulses=pulses)
                break
            joint = worst
            before = abs(q[worst - 1])
            motor = next(m for m, j in DEFAULT_MOTOR_JOINT.items() if j == joint)
            direction = "FWD" if sign[joint] > 0 else "REV"
            halves = (direction,) if args.unbalanced else (direction, "REV" if direction == "FWD" else "FWD")
            for d in halves:
                _reply(transport, f"MOVE {motor} {d} {args.pulse_ms}",
                       f"OK MOVE {motor} {d} {args.pulse_ms}")
                time.sleep(args.pulse_ms/1000 + 0.25)
                pulses += 1
                if pulses >= args.max_pulses:
                    break
            frame = camera.read()
            result = estimator.update(None, timestamp_s=time.monotonic(),
                                      detections=detector.detect(frame))
            after = abs(np.degrees(result["q_rad"][worst - 1]))
            if after > before:
                sign[joint] = -sign[joint]
            print(json.dumps({"joint": joint, "motor": motor, "before_deg": round(before, 2),
                              "after_deg": round(after, 2), "sign": sign[joint]}), flush=True)
            if pulses >= args.max_pulses:
                report.update(status="limit_reached", q_deg=np.degrees(result["q_rad"]).tolist(),
                              pulses=pulses)
                break
    except (OSError, RuntimeError, ValueError) as error:
        report.update(status="failed", error=f"{type(error).__name__}: {error}")
        print(f"[home] ERROR: {error}", flush=True)
    finally:
        try:
            _reply(transport, "STOP", "OK STOPPED")
            _reply(transport, "STREAM 0", "OK STREAM 0")
        finally:
            transport.close()
            camera.close()
            if args.show:
                cv2.destroyAllWindows()
        report["history"] = history
        (args.output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print("HOME_DONE " + json.dumps(report), flush=True)
    return 0 if report["status"] == "homed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
