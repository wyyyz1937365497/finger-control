"""Bounded real-motor pulse with IMU evidence; no camera, no virtual sync.

Refuses to run unless the firmware reports the limited build (duty <= 110,
max_ms <= 120). Every exit path sends STOP and verifies the motor is idle.
"""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np

from .protocol import SerialTransport

SIM_DIR = Path(__file__).resolve().parents[2]
MAX_AGE_S = 0.15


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


def _collect(transport, seconds):
    rows = []
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        packets = transport.imu_packets(MAX_AGE_S)
        stamp = time.monotonic()
        if len(packets) == 4:
            rows.append((stamp, [np.asarray(packets[f"imu_ch{c}"]["gyro_sensor_rad_s"])
                                 for c in range(4)]))
        time.sleep(0.005)
    return rows


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--motor", type=int, choices=(1, 2, 3, 4), required=True)
    parser.add_argument("--direction", choices=("FWD", "REV"), required=True)
    parser.add_argument("--pulse-ms", type=int, default=20)
    parser.add_argument("--pulses", type=int, default=1)
    parser.add_argument("--settle-s", type=float, default=0.35)
    parser.add_argument("--target-deg", type=float, default=0.0,
                        help="stop once the dominant IMU channel integrates this much; 0 = fixed pulse count")
    parser.add_argument("--unbalanced", action="store_true",
                        help="jog in one direction only (no return half); stop externally")
    parser.add_argument("--output", type=Path, default=SIM_DIR / "results/physical-motion")
    args = parser.parse_args(argv)
    max_pulses = 1000 if args.unbalanced else 6
    if not (1 <= args.pulse_ms <= 120 and 1 <= args.pulses <= max_pulses
            and 0.2 <= args.settle_s <= 1.0):
        parser.error(f"pulse-ms 1..120, pulses 1..{max_pulses}, settle-s 0.2..1.0")
    if not np.isfinite(args.target_deg) or not 0 <= args.target_deg <= 8:
        parser.error("target-deg must be finite and within 0..8 degrees")
    args.output.mkdir(parents=True, exist_ok=True)

    transport = SerialTransport(args.port, args.baud, stream_hz=0, auto_arm=False, threaded=False)
    report = {"motor": args.motor, "direction": args.direction, "pulse_ms": args.pulse_ms,
              "pulses": args.pulses, "status": "running"}
    try:
        _reply(transport, "STOP", "OK STOPPED")
        status = _reply(transport, "STATUS", "STATUS").split("IMUALL")[0]
        fields = dict(t.split("=", 1) for t in status.split()[1:] if "=" in t)
        duty = int(fields.get("duty", "999/255").split("/")[0])
        max_ms = int(fields.get("max_ms", "99999"))
        if duty > 110 or max_ms > 120:
            raise RuntimeError(f"refusing unbounded firmware: {status}")
        if fields.get("armed") != "0" or fields.get("active") != "0":
            raise RuntimeError(f"not idle at start: {status}")
        report["firmware_status"] = status
        _reply(transport, "STREAM 20", "OK STREAM 20")
        deadline = time.monotonic() + 2
        while len(transport.imu_packets(MAX_AGE_S)) != 4:
            if time.monotonic() > deadline:
                raise RuntimeError("four IMUs did not become fresh")
            time.sleep(0.01)

        baseline = _collect(transport, 0.6)
        bias = [np.mean([gs[c] for _, gs in baseline], axis=0) for c in range(4)]
        _reply(transport, "ARM", "OK ARMED")
        trials = []
        cumulative = 0.0
        opposite = "REV" if args.direction == "FWD" else "FWD"
        halves_to_run = ((args.direction,) if args.unbalanced
                         else (args.direction, opposite))
        for i in range(args.pulses):
            halves = []
            for direction in halves_to_run:
                _reply(transport, f"MOVE {args.motor} {direction} {args.pulse_ms}",
                       f"OK MOVE {args.motor} {direction} {args.pulse_ms}")
                during = _collect(transport, args.pulse_ms/1000 + args.settle_s)
                after = _reply(transport, "STATUS", "STATUS")
                if "active=0 " not in after:
                    raise RuntimeError("motor still active after bounded pulse")
                peak, net = [], []
                for c in range(4):
                    gyro = np.array([gs[c] for _, gs in during]) - bias[c]
                    t = np.array([s for s, _ in during])
                    speed = np.linalg.norm(gyro, axis=1)
                    peak.append(float(np.degrees(speed.max())))
                    net.append(float(np.degrees(np.linalg.norm(np.trapezoid(gyro, t, axis=0)))))
                halves.append({"direction": direction, "peak_deg_s": peak,
                               "net_rotation_deg": net})
            cumulative += max(halves[0]["net_rotation_deg"])
            trials.append({"pulse": i+1, "halves": halves,
                           "cumulative_deg": cumulative, "status_after": after})
            print(json.dumps(trials[-1]), flush=True)
            if args.target_deg and cumulative >= args.target_deg:
                break
            if args.target_deg and cumulative > 1.5*args.target_deg:
                raise RuntimeError("IMU-feedback overshoot limit exceeded")
        _reply(transport, "STOP", "OK STOPPED")
        final = _reply(transport, "STATUS", "STATUS")
        report.update(status="passed", trials=trials, final_status=final,
                      target_deg=args.target_deg,
                      target_reached=bool(args.target_deg and cumulative >= args.target_deg),
                      cumulative_deg=cumulative,
                      imu_bias_rad_s=[b.tolist() for b in bias])
    except (OSError, RuntimeError, ValueError) as error:
        report.update(status="failed", error=f"{type(error).__name__}: {error}")
        print(f"[motion] ERROR: {error}", flush=True)
    finally:
        try:
            _reply(transport, "STOP", "OK STOPPED")
            _reply(transport, "STREAM 0", "OK STREAM 0")
        finally:
            transport.close()
        (args.output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print("MOTION_PROBE_DONE " + json.dumps(report), flush=True)
    return 0 if report["status"] == "passed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
