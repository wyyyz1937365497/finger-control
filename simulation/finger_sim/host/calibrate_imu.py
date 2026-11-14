"""Bounded real-motor experiment: identify IMU/link and motor/joint permutations.

A fixed serial four-link chain has nested gyro supports: J1 moves all four
sensors, J4 only the tip. No nominal sensor orientation is used to classify
channels. Opposite electrical probes verify the supports; signed axes and
stationary gravity then fit body<-sensor rotations against the CAD reference.
The declared reference and upright/fixed base are not an absolute pose measurement.
"""
from __future__ import annotations

import argparse
import hashlib
import itertools
import json
import time
from pathlib import Path

import numpy as np
from scipy.integrate import trapezoid
from scipy.spatial.transform import Rotation

from ..kinematics import Kinematics
from .protocol import SerialTransport

SIM_DIR = Path(__file__).resolve().parents[2]
SCHEMA = "finger-imu-calibration-1"
MAX_AGE_S = 0.15


def model_binding(manifest):
    return {"joints": [j["name"] for j in manifest["joints"]],
            "bodies": [j["body"] for j in manifest["joints"]],
            "urdf_sha256": hashlib.sha256(Path(manifest["urdf_path"]).read_bytes()).hexdigest()}


def baseline_statistics(baseline):
    biases, gravity, noise, stats = [], [], [], []
    for channel, rows in enumerate(baseline):
        rows = np.asarray(rows, dtype=float)
        if rows.ndim != 2 or rows.shape[1] != 7 or len(rows) < 30 or not np.all(np.isfinite(rows)):
            raise ValueError(f"MPU{channel}: insufficient stationary samples")
        if np.any(np.diff(rows[:, 0]) <= 0) or np.max(np.diff(rows[:, 0])) > MAX_AGE_S:
            raise ValueError(f"MPU{channel}: baseline sample clock/gap invalid")
        accel, gyro = rows[:, 1:4], rows[:, 4:7]
        a, b = accel.mean(axis=0), gyro.mean(axis=0)
        ast, gst = accel.std(axis=0), gyro.std(axis=0)
        if (np.max(ast) > 0.25 or np.max(gst) > 0.035 or np.linalg.norm(b) > 0.20
                or abs(np.linalg.norm(a) - 9.81) > 1.0):
            raise ValueError(f"MPU{channel}: not stationary or acceleration scale invalid")
        biases.append(b)
        gravity.append(a / np.linalg.norm(a))
        noise.append(max(float(np.linalg.norm(gst)), 1e-4))
        stats.append({"channel": channel, "samples": len(rows), "gyro_bias_rad_s": b.tolist(),
                      "gyro_std_rad_s": gst.tolist(), "accel_mean_m_s2": a.tolist(),
                      "accel_std_m_s2": ast.tolist()})
    return np.asarray(biases), np.asarray(gravity), np.asarray(noise), stats


def _leg_axis(rows, bias, noise):
    rows = np.asarray(rows, dtype=float)
    if rows.ndim != 2 or rows.shape[1] != 7 or len(rows) < 4 or not np.all(np.isfinite(rows)):
        raise ValueError("insufficient motor-probe samples")
    dt = np.diff(rows[:, 0])
    if np.any(dt <= 0) or np.max(dt) > MAX_AGE_S:
        raise ValueError("motor-probe samples have a clock reset or gap")
    w = rows[:, 4:7] - bias
    speed = np.linalg.norm(w, axis=1)
    gate = max(6 * float(noise), 0.035)
    angle_vector = trapezoid(w, rows[:, 0], axis=0)
    angle = float(np.linalg.norm(angle_vector))
    path = float(trapezoid(np.maximum(speed - gate, 0), rows[:, 0]))
    moving = w[speed > gate]
    active = angle >= np.radians(0.25) and path >= np.radians(0.20) and len(moving) >= 3
    coherence = 0.0
    axis = None
    if active:
        _, singular, _ = np.linalg.svd(moving, full_matrices=False)
        coherence = float(singular[0] ** 2 / np.sum(singular ** 2))
        if coherence < 0.90:
            raise ValueError("probe does not contain a coherent single rotation axis")
        axis = angle_vector / angle
    return {"active": bool(active), "angle_rad": angle, "path_rad": path,
            "axis": axis, "moving_samples": len(moving), "coherence": coherence}


def _measure_mapping(baseline, probes):
    """Measure nested gyro supports without any base-up/reference-pose assumption."""
    if len(baseline) != 4 or len(probes) != 4:
        raise ValueError("exactly four IMUs and four raw motor probes are required")
    biases, measured_g, noise, statistics = baseline_statistics(baseline)
    supports, axes, diagnostics = [], {}, []
    for motor, probe in enumerate(probes):
        support, detail = set(), []
        for channel in range(4):
            forward = _leg_axis(probe["forward"][channel], biases[channel], noise[channel])
            reverse = _leg_axis(probe["reverse"][channel], biases[channel], noise[channel])
            detail.append({"channel": channel,
                           "forward_angle_deg": float(np.degrees(forward["angle_rad"])),
                           "reverse_angle_deg": float(np.degrees(reverse["angle_rad"])),
                           "forward_moving_samples": forward["moving_samples"],
                           "reverse_moving_samples": reverse["moving_samples"]})
            if forward["active"] != reverse["active"]:
                raise ValueError(f"M{motor+1}/MPU{channel}: forward/reverse support disagreement")
            if not forward["active"]:
                continue
            f, r = forward["axis"], reverse["axis"]
            if float(f @ r) > -0.90:
                raise ValueError(f"M{motor+1}/MPU{channel}: reverse did not reverse the measured axis")
            ratio = reverse["angle_rad"] / forward["angle_rad"]
            residual = np.linalg.norm(f * forward["angle_rad"] + r * reverse["angle_rad"])
            if not 0.4 <= ratio <= 2.5 or residual > max(np.radians(0.8), 0.5 * forward["angle_rad"]):
                raise ValueError(f"M{motor+1}/MPU{channel}: excessive return error/backlash")
            support.add(channel)
            axis = f - r
            axes[motor, channel] = axis / np.linalg.norm(axis)
        supports.append(support)
        diagnostics.append({"motor": motor + 1, "active_channels": sorted(support), "channels": detail})
    counts = [len(s) for s in supports]
    if sorted(counts) != [1, 2, 3, 4]:
        raise ValueError(f"non-identifiable serial-chain supports: {counts}; check excitation, mounting or coupling")
    motor_to_joint = [5 - count for count in counts]
    channel_to_joint = [sum(c in s for s in supports) for c in range(4)]
    if sorted(channel_to_joint) != [1, 2, 3, 4] or any(
            (c in supports[m]) != (channel_to_joint[c] >= motor_to_joint[m])
            for m in range(4) for c in range(4)):
        raise ValueError("gyro supports are not a nested one-IMU-per-link chain")
    return biases, measured_g, statistics, motor_to_joint, channel_to_joint, axes, diagnostics


def fit_mapping(manifest, baseline, probes):
    _, _, statistics, motor_to_joint, channel_to_joint, _, diagnostics = _measure_mapping(baseline, probes)
    return {"schema": "finger-imu-mapping-1", "binding": model_binding(manifest),
            "method": "bidirectional_nested_gyro_supports",
            "channel_mapping_verified": True, "heading_observed": False,
            "reference_pose_verified": False,
            "channel_to_joint": channel_to_joint, "motor_to_joint": motor_to_joint,
            "channels": [{**statistics[c], "joint": f"J{joint}",
                          "body": manifest["joints"][joint - 1]["body"]}
                         for c, joint in enumerate(channel_to_joint)],
            "probes": diagnostics}


def fit_profile(manifest, baseline, probes, reference_deg=(0, 0, 0, 0)):
    """Fit mounts only when the fixed/upright base and declared reference are applicable."""
    biases, measured_g, statistics, motor_to_joint, channel_to_joint, axes, diagnostics = _measure_mapping(baseline, probes)
    reference = np.radians(np.asarray(reference_deg, dtype=float))
    bounds = np.asarray([j["range_rad"] for j in manifest["joints"]])
    if (reference.shape != (4,) or not np.all(np.isfinite(reference))
            or np.any(reference < bounds[:, 0]) or np.any(reference > bounds[:, 1])):
        raise ValueError("reference pose is outside the model bounds")
    kin = Kinematics(manifest)
    world_g = -np.asarray(manifest["reference_dynamics"]["gravity_m_s2"], dtype=float)
    world_g /= np.linalg.norm(world_g)
    candidates = []
    for signs in itertools.product((-1, 1), repeat=4):
        rotations, errors, conditioning = [], [], []
        for channel, link in enumerate(channel_to_joint):
            body = manifest["joints"][link - 1]["body"]
            R_wb = kin.body_pose(reference, body)[:3, :3]
            J_body = R_wb.T @ kin.angular_jacobian(reference, body)
            source, target = [measured_g[channel]], [R_wb.T @ world_g]
            for motor, joint in enumerate(motor_to_joint):
                if joint <= link:
                    source.append(axes[motor, channel])
                    target.append(signs[motor] * J_body[:, joint - 1])
            source, target = np.asarray(source), np.asarray(target)
            singular = np.linalg.svd(source, compute_uv=False)
            if singular[1] < 0.15:
                raise ValueError(f"MPU{channel}: gravity and excited axes do not constrain mounting heading")
            rotation, _ = Rotation.align_vectors(target, source)
            mapped = rotation.apply(source)
            err = np.arccos(np.clip(np.sum(mapped * target, axis=1), -1, 1))
            rotations.append(rotation.as_matrix())
            errors.extend(err.tolist())
            conditioning.append(float(singular[1]))
        candidates.append((float(np.sqrt(np.mean(np.square(errors)))), signs, rotations, errors, conditioning))
    candidates.sort(key=lambda item: item[0])
    best, runner = candidates[:2]
    rms, signs, rotations, errors, conditioning = best
    if rms > np.radians(5) or max(errors) > np.radians(10):
        raise ValueError(f"mount/reference fit rejected: rms={np.degrees(rms):.2f} deg")
    if runner[0] - rms < np.radians(2):
        raise ValueError("motor polarity/mount fit is ambiguous at this reference pose")
    channels = []
    for c, link in enumerate(channel_to_joint):
        channels.append({**statistics[c], "joint": f"J{link}",
                         "body": manifest["joints"][link - 1]["body"],
                         "R_body_sensor": rotations[c].tolist(),
                         "heading_observed": True, "axis_rank_second_singular": conditioning[c]})
    return {"schema": SCHEMA, "binding": model_binding(manifest),
            "method": "nested_gyro_supports_then_signed_axes_and_stationary_gravity",
            "reference_q_rad": reference.tolist(), "reference_pose_verified": False,
            "base_assumption": "fixed, CAD base upright; reference pose is declared",
            "channel_mapping_verified": True, "heading_observed": True,
            "accel_bias_calibrated": False, "accel_scale_calibrated": False,
            "channel_to_joint": channel_to_joint, "motor_to_joint": motor_to_joint,
            "motor_direction_signs": list(signs), "channels": channels,
            "fit_rms_deg": float(np.degrees(rms)),
            "polarity_margin_deg": float(np.degrees(runner[0] - rms)),
            "probes": diagnostics}


def validate_profile(manifest, profile):
    if profile.get("schema") != SCHEMA or profile.get("binding") != model_binding(manifest):
        raise ValueError("IMU calibration schema or CAD model binding mismatch")
    mapping = profile.get("channel_to_joint", [])
    if sorted(mapping) != [1, 2, 3, 4] or not profile.get("channel_mapping_verified"):
        raise ValueError("IMU calibration must contain a measured four-link permutation")
    if not profile.get("heading_observed") or len(profile.get("channels", [])) != 4:
        raise ValueError("IMU calibration mount rotation is incomplete")
    for channel, entry in enumerate(profile["channels"]):
        R = np.asarray(entry["R_body_sensor"], dtype=float)
        if (entry["channel"] != channel or entry["joint"] != f"J{mapping[channel]}"
                or entry["body"] != manifest["joints"][mapping[channel] - 1]["body"]
                or R.shape != (3, 3) or not np.all(np.isfinite(R))
                or np.linalg.norm(R.T @ R - np.eye(3)) > 1e-6 or abs(np.linalg.det(R) - 1) > 1e-6):
            raise ValueError(f"MPU{channel}: invalid calibrated assignment/rotation")
    return profile


class MotorExperiment:
    def __init__(self, transport, output, max_excursion_deg):
        self.transport, self.output = transport, output
        self.measurements = (output / "measurements.jsonl").open("w")
        self.events = (output / "events.jsonl").open("w")
        self.previous = {}
        self.bias = None
        self.limit_rad = np.radians(max_excursion_deg)
        self.leg_paths = np.zeros(4)
        self.previous_gyro = {}

    def log(self, event, **fields):
        data = {"host_s": time.monotonic(), "event": event, **fields}
        self.events.write(json.dumps(data) + "\n")
        self.events.flush()
        print(json.dumps(data), flush=True)

    def command(self, line, expected, timeout=0.8):
        sent = time.monotonic()
        self.transport.send(line)
        while time.monotonic() - sent < timeout:
            for event in self.transport.recent_events(100):
                if float(event.fields.get("receipt_time_s", 0)) < sent:
                    continue
                if event.kind == "err":
                    raise RuntimeError(event.fields["line"])
                reply = event.fields.get("line", "")
                if reply == expected or expected == "STATUS" and reply.startswith("STATUS "):
                    self.log("command", command=line, reply=reply)
                    return reply
            time.sleep(0.005)
        raise RuntimeError(f"no acknowledgement for {line!r}")

    def collect(self, seconds, stage):
        rows = [[] for _ in range(4)]
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            packets = self.transport.imu_packets(MAX_AGE_S)
            if len(packets) != 4:
                raise RuntimeError(f"{stage}: missing/stale IMU; aborting motor experiment")
            now = time.monotonic()
            for channel in range(4):
                packet = packets[f"imu_ch{channel}"]
                stamp = int(packet["device_t_us"])
                previous = self.previous.get(channel)
                if previous is not None and stamp < previous:
                    raise RuntimeError("device clock reset during calibration")
                if stamp == previous:
                    continue
                self.previous[channel] = stamp
                a = np.asarray(packet["accel_sensor_m_s2"], dtype=float)
                w = np.asarray(packet["gyro_sensor_rad_s"], dtype=float)
                row = [stamp * 1e-6, *a.tolist(), *w.tolist()]
                if not np.all(np.isfinite(row)):
                    raise RuntimeError("nonfinite IMU measurement")
                rows[channel].append(row)
                self.measurements.write(json.dumps({"host_s": now, "stage": stage,
                                                     "channel": channel, "row": row}) + "\n")
                if self.bias is not None:
                    corrected = w - self.bias[channel]
                    speed = float(np.linalg.norm(corrected))
                    if speed > 2.0:
                        raise RuntimeError(f"MPU{channel}: angular speed exceeds 2 rad/s")
                    old = self.previous_gyro.get(channel)
                    if old is not None:
                        dt = (stamp - old[0]) * 1e-6
                        if dt > MAX_AGE_S:
                            raise RuntimeError("IMU gap during motor excitation")
                        self.leg_paths[channel] += 0.5 * (speed + old[1]) * dt
                    self.previous_gyro[channel] = (stamp, speed)
                    if self.leg_paths[channel] > self.limit_rad:
                        raise RuntimeError(f"MPU{channel}: measured excursion exceeds experiment limit")
            time.sleep(0.005)
        self.measurements.flush()
        return rows

    def run(self, stationary_s, pulse_ms, pulse_count, settle_s):
        self.command("STOP", "OK STOPPED")
        status = self.command("STATUS", "STATUS")
        fields = dict(token.split("=", 1) for token in status.split()[1:] if "=" in token)
        if (fields.get("imu") != "tca9548a" or fields.get("armed") != "0" or fields.get("active") != "0"
                or int(fields.get("max_ms", "99999")) > 120
                or int(fields.get("duty", "999/255").split("/")[0]) > 110):
            raise RuntimeError("requires bounded imu_motor_calibration firmware, idle/disarmed")
        self.command("STREAM 20", "OK STREAM 20")
        deadline = time.monotonic() + 3
        while len(self.transport.imu_packets(MAX_AGE_S)) != 4:
            if time.monotonic() > deadline:
                raise RuntimeError("four IMUs did not become fresh before motor authorization")
            time.sleep(0.01)
        self.log("stationary", seconds=stationary_s)
        baseline = self.collect(stationary_s, "bias")
        self.bias, _, _, _ = baseline_statistics(baseline)
        probes = []
        for motor in range(1, 5):
            probe = {}
            for direction, label in ((1, "forward"), (-1, "reverse")):
                self.leg_paths[:] = 0
                self.previous_gyro.clear()
                merged = [[] for _ in range(4)]
                self.command("ARM", "OK ARMED")
                for pulse in range(pulse_count):
                    duration = min(20, pulse_ms) if pulse == 0 else pulse_ms
                    word = "FWD" if direction > 0 else "REV"
                    self.log("pulse", motor=motor, direction=word, duration_ms=duration,
                             pulse=pulse + 1, total=pulse_count)
                    self.command(f"MOVE {motor} {word} {duration}", f"OK MOVE {motor} {word} {duration}")
                    batch = self.collect(duration * 1e-3 + settle_s, f"M{motor}:{label}:{pulse+1}")
                    for channel in range(4):
                        merged[channel].extend(batch[channel])
                    reply = self.command("STATUS", "STATUS")
                    if "active=0 " not in reply:
                        raise RuntimeError("motor did not report idle after its bounded pulse")
                self.command("STOP", "OK STOPPED")
                probe[label] = merged
            probes.append(probe)
        self.bias = None
        self.log("final_stationary")
        self.collect(1.0, "final_stationary")
        return baseline, probes

    def close(self):
        try:
            self.command("STOP", "OK STOPPED")
        finally:
            self.measurements.close()
            self.events.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--execute", action="store_true", help="authorize the bounded physical motor experiment")
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--mapping-only", action="store_true",
                        help="identify IMU/link and motor/joint order only; no camera, base-up or joint-zero assumption")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--manifest", type=Path, default=SIM_DIR / "models/manifest.json")
    parser.add_argument("--reference-pose-deg", nargs=4, type=float, default=[0, 0, 0, 0])
    parser.add_argument("--stationary-s", type=float, default=3.0)
    parser.add_argument("--pulse-ms", type=int, default=40)
    parser.add_argument("--pulses", type=int, default=4)
    parser.add_argument("--settle-s", type=float, default=0.35)
    parser.add_argument("--max-excursion-deg", type=float, default=5.0)
    parser.add_argument("--output", type=Path, default=SIM_DIR / "results/imu-calibration" / time.strftime("%Y%m%d-%H%M%S"))
    args = parser.parse_args(argv)
    if not args.execute:
        parser.error("--execute is required for physical motor excitation")
    if not (10 <= args.pulse_ms <= 80 and 2 <= args.pulses <= 6 and 2 <= args.stationary_s <= 8
            and 0.2 <= args.settle_s <= 1 and 1 <= args.max_excursion_deg <= 8):
        parser.error("experiment bounds exceeded")
    manifest = json.loads(args.manifest.read_text())
    args.output.mkdir(parents=True, exist_ok=False)
    report = {"schema": "finger-imu-calibration-report-1", "status": "running",
              "parameters": {k: str(v) if isinstance(v, Path) else v for k, v in vars(args).items()}}
    transport = experiment = None
    try:
        transport = SerialTransport(args.port, args.baud, stream_hz=0, auto_arm=False, threaded=False)
        experiment = MotorExperiment(transport, args.output, args.max_excursion_deg)
        baseline, probes = experiment.run(args.stationary_s, args.pulse_ms, args.pulses, args.settle_s)
        result = (fit_mapping(manifest, baseline, probes) if args.mapping_only else
                  fit_profile(manifest, baseline, probes, args.reference_pose_deg))
        result["created_unix_s"] = time.time()
        result["experiment_directory"] = str(args.output.resolve())
        name = "mapping.json" if args.mapping_only else "profile.json"
        if not args.mapping_only:
            validate_profile(manifest, result)
        (args.output / name).write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
        report.update(status="success", channel_to_joint=result["channel_to_joint"],
                      motor_to_joint=result["motor_to_joint"])
        if args.mapping_only:
            report["mapping"] = str(args.output / name)
        else:
            report.update(profile=str(args.output / name),
                          motor_direction_signs=result["motor_direction_signs"],
                          fit_rms_deg=result["fit_rms_deg"])
        print(("IMU_MAPPING_READY " if args.mapping_only else "IMU_CALIBRATION_READY ")
              + json.dumps(report), flush=True)
    except (OSError, RuntimeError, ValueError, KeyboardInterrupt) as error:
        report.update(status="failed", error=type(error).__name__ + ": " + str(error))
        print("IMU_CALIBRATION_FAILED " + json.dumps(report), flush=True)
    finally:
        if experiment is not None:
            try:
                experiment.close()
                report["stop_acknowledged"] = True
            except (OSError, RuntimeError) as error:
                report.update(status="failed", stop_acknowledged=False, stop_error=str(error))
        if transport is not None:
            transport.close()
        (args.output / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    return 0 if report["status"] == "success" else 1


if __name__ == "__main__":
    raise SystemExit(main())
