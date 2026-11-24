"""Which physical tag moves for each motor? Model-free wiring check.

Pulses one motor forward then back and compares each tag's detected corner
centroid before/after. No CAD kinematics, mounts or joint angles are used.
"""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np

from ..marker_detection import ArucoDetector
from .protocol import SerialTransport
from .vision import Camera

SIM_DIR = Path(__file__).resolve().parents[2]
MOTOR_JOINT = {4: 1, 1: 2, 3: 3, 2: 4}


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


def _detect(detector, camera):
    for _ in range(3):
        frame = camera.read()
    return detector.detect(frame), frame


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--camera-url", default="tcp://127.0.0.1:8081")
    parser.add_argument("--intrinsics", type=Path,
                        default=SIM_DIR / "results/jetson-camera-intrinsics-nominal.json")
    parser.add_argument("--manifest", type=Path, default=SIM_DIR / "models/manifest.json")
    parser.add_argument("--pulse-ms", type=int, default=60)
    parser.add_argument("--output", type=Path, default=SIM_DIR / "results/tag-motion")
    args = parser.parse_args(argv)
    args.output.mkdir(parents=True, exist_ok=True)
    manifest = json.loads(args.manifest.read_text())
    profile = json.loads(args.intrinsics.read_text())
    camera = Camera(args.camera_url, *profile["image_size"])
    detector = ArucoDetector(manifest["marker_dictionary"], recall=True,
                             expected_ids=[m["id"] for m in manifest["markers"]])
    transport = SerialTransport(args.port, stream_hz=0, auto_arm=False, threaded=False)
    rows = []
    try:
        _reply(transport, "STOP", "OK STOPPED")
        _reply(transport, "ARM", "OK ARMED")
        for motor, joint in sorted(MOTOR_JOINT.items(), key=lambda kv: kv[1]):
            before, frame = _detect(detector, camera)
            _reply(transport, f"MOVE {motor} FWD {args.pulse_ms}",
                   f"OK MOVE {motor} FWD {args.pulse_ms}")
            time.sleep(args.pulse_ms/1000 + 0.30)
            after_fwd, _ = _detect(detector, camera)
            _reply(transport, f"MOVE {motor} REV {args.pulse_ms}",
                   f"OK MOVE {motor} REV {args.pulse_ms}")
            time.sleep(args.pulse_ms/1000 + 0.30)
            after_rev, _ = _detect(detector, camera)
            fwd, rev = {}, {}
            for tag in sorted(set(before) & set(after_fwd)):
                fwd[str(tag)] = round(float(np.linalg.norm(
                    after_fwd[tag].mean(axis=0) - before[tag].mean(axis=0))), 2)
            for tag in sorted(set(after_fwd) & set(after_rev)):
                rev[str(tag)] = round(float(np.linalg.norm(
                    after_rev[tag].mean(axis=0) - after_fwd[tag].mean(axis=0))), 2)
            rows.append({"motor": motor, "joint_assumed": f"J{joint}",
                         "fwd_px": fwd, "rev_px": rev})
            print(json.dumps(rows[-1]), flush=True)
        _reply(transport, "STOP", "OK STOPPED")
    finally:
        try:
            _reply(transport, "STOP", "OK STOPPED")
        finally:
            transport.close()
            camera.close()
    (args.output / "report.json").write_text(json.dumps(rows, indent=2) + "\n")
    print("TAG_MOTION_DONE", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
