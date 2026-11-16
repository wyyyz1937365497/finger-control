"""ESP32 IMUALL -> the existing JointEkf -> kinematic CAD display.

The EKF and POSIX transport originate in ~/WS/finger-control on the remote
workstation. No camera, motor controller, synthetic measurement or MjData
sensor enters this path. Startup measures gyro bias; an optional measured
motor-experiment profile supplies the channel mapping and full mount rotations.
"""
from __future__ import annotations

import argparse
import contextlib
import csv
import json
import os
import threading
import time
import weakref
from collections import deque
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from ..ekf import ImuAssignment, JointEkf
from ..kinematics import Kinematics
from .calibrate_imu import validate_profile
from .protocol import SerialTransport

SIM_DIR = Path(__file__).resolve().parents[2]
MAX_AGE_S = 0.25


class LiveImuEstimator:
    """Relative-reference adapter for JointEkf, not another fusion algorithm."""

    def __init__(self, manifest, channel_joints=(1, 2, 3, 4),
                 reference_deg=(0, 0, 0, 0), stationary_s=2.0, calibration=None):
        self.manifest = manifest
        self.calibration = None if calibration is None else validate_profile(manifest, calibration)
        self.channel_joints = tuple(channel_joints if calibration is None else calibration["channel_to_joint"])
        if sorted(self.channel_joints) != [1, 2, 3, 4]:
            raise ValueError("channel-joints must be a permutation of 1 2 3 4")
        self.reference_q = np.radians(np.asarray(reference_deg, dtype=float))
        bounds = np.asarray([j["range_rad"] for j in manifest["joints"]])
        if (self.reference_q.shape != (4,) or not np.all(np.isfinite(self.reference_q))
                or np.any(self.reference_q < bounds[:, 0])
                or np.any(self.reference_q > bounds[:, 1])):
            raise ValueError("reference pose must be four finite angles within model bounds")
        self.stationary_s = float(stationary_s)
        if not np.isfinite(self.stationary_s) or not 0.5 <= self.stationary_s <= 10:
            raise ValueError("stationary-s must be between 0.5 and 10 seconds")
        self.windows = [deque(maxlen=512) for _ in range(4)]
        self.last_stamp = {}
        self.samples = [0] * 4
        self.ekf = None
        self.reference = None
        self.last_device_s = None
        self.updates = 0
        self.reference_resets = 0
        self.motion_resets = 0

    def _initialize(self):
        kin = Kinematics(self.manifest)
        gravity = -np.asarray(self.manifest["reference_dynamics"]["gravity_m_s2"])
        assignments = []
        channels = []
        for channel, joint in enumerate(self.channel_joints):
            body = self.manifest["joints"][joint - 1]["body"]
            nominal = next(i for i in self.manifest["imus"] if i["body"] == body)
            values = np.asarray([entry[1] for entry in self.windows[channel]])
            accel = values[:, :3].mean(axis=0)
            bias = values[:, 3:].mean(axis=0)
            expected = kin.body_pose(self.reference_q, body)[:3, :3].T @ gravity
            expected /= np.linalg.norm(expected)
            if self.calibration is not None:
                R_bs = np.asarray(self.calibration["channels"][channel]["R_body_sensor"])
                measured = R_bs @ (accel / np.linalg.norm(accel))
                if float(measured @ expected) < np.cos(np.radians(15)):
                    raise RuntimeError("IMU mount/reference gravity disagrees with calibration; return to reference pose")
            else:
                R_nominal = np.asarray(nominal["T_body_sensor"])[:3, :3]
                measured = R_nominal @ (accel / np.linalg.norm(accel))
                correction, _ = Rotation.align_vectors(expected[None, :], measured[None, :])
                R_bs = correction.as_matrix() @ R_nominal
            name = f"imu_ch{channel}"
            assignments.append(ImuAssignment(name, body, R_bs, bias))
            channels.append({"channel": channel, "joint": f"J{joint}", "body": body,
                             "R_body_sensor": R_bs.tolist(),
                             "gyro_bias_rad_s": bias.tolist(),
                             "mean_accel_m_s2": accel.tolist()})
        self.ekf = JointEkf(self.manifest, assignments, estimate_bias=False)
        # User-declared startup reference, never a fake vision measurement.
        self.ekf.x[:4] = self.reference_q
        self.reference = {
            "schema": "finger-live-imu-reference-1",
            "reference_q_rad": self.reference_q.tolist(),
            "reference_pose_verified": False,
            "channel_mapping_verified": self.calibration is not None,
            "heading_observed": self.calibration is not None,
            "mount_source": ("motor_probe_profile" if self.calibration is not None
                             else "stationary_gravity_alignment_to_nominal_heading"),
            "base_assumption": "fixed, no base IMU",
            "channels": channels,
        }

    def update(self, packets, now_s=None):
        now_s = time.monotonic() if now_s is None else float(now_s)
        admitted = {}
        new = {}
        for channel in range(4):
            packet = packets.get(f"imu_ch{channel}")
            if packet is None:
                continue
            age = now_s - float(packet["timestamp_s"])
            if not 0 <= age <= MAX_AGE_S:
                continue
            accel = np.asarray(packet["accel_sensor_m_s2"], dtype=float)
            gyro = np.asarray(packet["gyro_sensor_rad_s"], dtype=float)
            if (accel.shape != (3,) or gyro.shape != (3,)
                    or not np.all(np.isfinite(accel)) or not np.all(np.isfinite(gyro))):
                continue
            stamp = int(packet["device_t_us"])
            previous = self.last_stamp.get(channel)
            if previous is not None and stamp < previous:
                raise RuntimeError(f"MPU{channel}: device clock reset; restart the reference")
            admitted[channel] = (packet, accel, gyro, age)
            if previous is None or stamp > previous:
                new[channel] = (packet, accel, gyro, age)
                self.last_stamp[channel] = stamp
                self.samples[channel] += 1

        if self.ekf is None:
            for channel, (packet, accel, gyro, _) in new.items():
                self.windows[channel].append((packet["device_t_us"] * 1e-6,
                                               np.concatenate((accel, gyro))))
            complete = len(admitted) == 4 and all(
                len(w) >= 10 and w[-1][0] - w[0][0] >= self.stationary_s
                for w in self.windows)
            if complete:
                values = [np.asarray([entry[1] for entry in w]) for w in self.windows]
                stationary = all(
                    np.max(v[:, :3].std(axis=0)) < 0.30
                    and np.max(v[:, 3:].std(axis=0)) < 0.05
                    and np.linalg.norm(v[:, 3:].mean(axis=0)) < 0.20
                    and abs(np.linalg.norm(v[:, :3].mean(axis=0)) - 9.81) < 1.2
                    for v in values)
                if stationary:
                    self._initialize()
                    self.last_device_s = max(p[0]["device_t_us"] for p in admitted.values()) * 1e-6
                else:
                    for w in self.windows:
                        w.clear()
                    self.motion_resets += 1
            if self.ekf is None:
                return self._result("calibrating", admitted, bool(new))

        if new:
            device_s = max(p[0]["device_t_us"] for p in new.values()) * 1e-6
            dt = None if self.last_device_s is None else device_s - self.last_device_s
            self.ekf.last_notes.clear()
            if dt is not None and 0 < dt <= MAX_AGE_S:
                self.ekf.predict(dt)
            elif dt is not None and dt > MAX_AGE_S:
                self.ekf.x[4:8] = 0
                self.ekf.last_notes.append("gap_skipped_no_stale_extrapolation")
            self.last_device_s = device_s
            measurements = []
            for channel, (_, accel, gyro, _) in new.items():
                bias = self.ekf.assignments[channel].bias
                norm = float(np.linalg.norm(accel))
                gate = None
                if abs(norm - self.ekf.g_norm) <= self.ekf.accel_gate_frac * self.ekf.g_norm:
                    if np.linalg.norm(gyro - bias) <= self.ekf.gyro_static_rad_s:
                        gate = accel / max(norm, 1e-9)
                measurements.append({"name": f"imu_ch{channel}", "gyro": gyro, "gate": gate})
            self.ekf.update_imu(measurements)
            self.updates += 1
        if not admitted:
            # A display must not animate from a remembered gyro after cable loss.
            self.ekf.x[4:8] = 0
        status = "imu_relative" if len(admitted) == 4 else "degraded" if admitted else "stale"
        return self._result(status, admitted, bool(new))

    def _result(self, status, admitted, updated):
        result = {
            "status": status, "updated": updated,
            "q_rad": None if self.ekf is None else self.ekf.q.tolist(),
            "qdot_rad_s": None if self.ekf is None else self.ekf.qdot.tolist(),
            "fresh_channels": sorted(admitted),
            "age_s": {str(c): p[3] for c, p in admitted.items()},
            "samples": list(self.samples), "updates": self.updates,
            "camera_calibrated": False, "heading_observed": self.calibration is not None,
            "channel_mapping_verified": self.calibration is not None,
            "ekf": None if self.ekf is None else self.ekf.diagnostics(),
        }
        return result


def _save(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")


def _open_viewer(cleanup, model, data, reset_requested):
    import mujoco
    import mujoco.viewer

    viewer = mujoco.viewer.launch_passive(
        model, data, key_callback=lambda key: reset_requested.set() if key == ord("R") else None)
    # Same MuJoCo 3.17 native-thread lifetime handling as run.py.
    done = threading.Event()
    native = viewer._sim()
    if native is None:
        done.set()
    else:
        weakref.finalize(native, done.set)
    del native
    cleanup.callback(done.wait)
    cleanup.callback(viewer.close)
    with viewer.lock():
        camera = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "phone_oblique")
        if camera >= 0:
            viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
            viewer.cam.fixedcamid = camera
    return viewer


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--viewer", action="store_true")
    parser.add_argument("--seconds", type=float, default=0,
                        help="0 runs until the viewer closes or Ctrl+C")
    parser.add_argument("--stationary-s", type=float, default=2.0)
    parser.add_argument("--channel-joints", type=int, nargs=4, default=None,
                        help="declared J index for MPU0..3 when no calibration profile is supplied")
    parser.add_argument("--reference-pose-deg", type=float, nargs=4, default=None)
    parser.add_argument("--calibration", type=Path, help="profile.json from the bounded real-motor experiment")
    parser.add_argument("--manifest", type=Path, default=SIM_DIR / "models/manifest.json")
    parser.add_argument("--output", type=Path, default=SIM_DIR / "results/live-imu")
    args = parser.parse_args(argv)
    if not np.isfinite(args.seconds) or args.seconds < 0:
        parser.error("seconds must be finite and non-negative")
    manifest = json.loads(args.manifest.read_text())
    calibration = None if args.calibration is None else json.loads(args.calibration.read_text())
    if calibration is not None and args.channel_joints is not None:
        parser.error("--channel-joints cannot override a measured calibration")
    args.channel_joints = (calibration["channel_to_joint"] if calibration is not None
                           else args.channel_joints or [1, 2, 3, 4])
    if args.reference_pose_deg is None:
        args.reference_pose_deg = (np.degrees(calibration["reference_q_rad"]).tolist()
                                   if calibration is not None else [0, 0, 0, 0])
    session = LiveImuEstimator(manifest, args.channel_joints,
                               args.reference_pose_deg, args.stationary_s, calibration)
    args.output.mkdir(parents=True, exist_ok=True)
    started = time.monotonic()
    reset_requested = threading.Event()
    report = {"schema": "finger-live-imu-report-1", "port": args.port,
              "estimator_source": "remote ~/WS/finger-control/simulation/finger_sim/ekf.py",
              "camera_used": False, "mode": "imu_read_only",
              "channel_joints": args.channel_joints, "reference_pose_deg": args.reference_pose_deg}
    result = session.update({})
    last_status = None
    last_print = 0.0
    reference_saved = False
    model = data = viewer = None
    if args.viewer:
        os.environ.setdefault("PYGLFW_LIBRARY_VARIANT", "x11")
        import mujoco
        model = mujoco.MjModel.from_xml_path(manifest["mjcf_path"])
        data = mujoco.MjData(model)
        joint_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, j["name"])
                     for j in manifest["joints"]]
        qadr = [model.jnt_qposadr[j] for j in joint_ids]
        vadr = [model.jnt_dofadr[j] for j in joint_ids]
        data.qpos[qadr] = session.reference_q
        mujoco.mj_forward(model, data)
    print(f"[imu] {args.port} @ {args.baud}; read-only, no camera, no ARM/MOVE/STOP", flush=True)
    print(f"[reference] Keep the base fixed and all IMUs still for {args.stationary_s:g}s. "
          f"MPU0..3 -> J{args.channel_joints}; current pose = {args.reference_pose_deg} deg. "
          + ("Measured IMU mapping/mounts loaded. R refreshes bias at the reference pose."
           if calibration is not None else "Heading and channel assignment are not measured. R re-zeros the viewer."),
          flush=True)
    transport = None
    try:
        with contextlib.ExitStack() as cleanup:
            transport = SerialTransport(args.port, args.baud, stream_hz=20, auto_arm=False)
            cleanup.callback(transport.close)
            raw_log = cleanup.enter_context((args.output / "measurements.jsonl").open("w"))
            trace_file = cleanup.enter_context((args.output / "trace.csv").open("w", newline=""))
            trace = csv.writer(trace_file)
            trace.writerow(["host_s", "status", "fresh_channels", "J1_deg", "J2_deg", "J3_deg", "J4_deg"])
            if args.viewer:
                viewer = _open_viewer(cleanup, model, data, reset_requested)
                print("IMU_VIEWER_READY", flush=True)
            while True:
                now = time.monotonic()
                if args.seconds and now - started >= args.seconds:
                    break
                if viewer is not None and not viewer.is_running():
                    break
                if reset_requested.is_set():
                    resets = session.reference_resets + 1
                    session = LiveImuEstimator(manifest, args.channel_joints,
                                               args.reference_pose_deg, args.stationary_s, calibration)
                    session.reference_resets = resets
                    reference_saved = False
                    reset_requested.clear()
                    print("[reference] R pressed; keep all IMUs still again", flush=True)
                packets = transport.imu_packets(MAX_AGE_S)
                result = session.update(packets, now)
                if session.ekf is None and now - started > 30 and session.reference_resets == 0:
                    raise RuntimeError("stationary reference not acquired in 30s; check four channels and hold still")
                if session.reference is not None and not reference_saved:
                    _save(args.output / "reference.json", session.reference)
                    reference_saved = True
                    print("IMU_REFERENCE_READY", flush=True)
                angles = None if result["q_rad"] is None else np.degrees(result["q_rad"]).tolist()
                status_changed = result["status"] != last_status
                if result["updated"] or status_changed:
                    raw_log.write(json.dumps({"host_s": now, "packets": packets}) + "\n")
                    trace.writerow([now, result["status"], len(result["fresh_channels"]),
                                    *(angles if angles is not None else [None] * 4)])
                if viewer is not None:
                    with viewer.lock():
                        if angles is not None:
                            data.qpos[qadr] = result["q_rad"]
                            data.qvel[vadr] = result["qdot_rad_s"]
                        else:
                            data.qpos[qadr] = session.reference_q
                            data.qvel[vadr] = 0
                        data.ctrl[:] = 0
                        mujoco.mj_forward(model, data)  # kinematic display, no plant stepping
                    # set_texts takes the viewer mutex internally.
                    viewer.set_texts((mujoco.mjtFontScale.mjFONTSCALE_100,
                                      mujoco.mjtGridPos.mjGRID_TOPLEFT,
                                      "LIVE ESP32 IMU / NO CAMERA / READ ONLY\n"
                                      "Status\nFresh channels\nJ1 J2 J3 J4 (deg)\nReference",
                                      "\n" + result["status"] + "\n"
                                      + str(result["fresh_channels"]) + "\n"
                                      + ("waiting" if angles is None else str(np.round(angles, 2).tolist()))
                                      + ("\nCalibrated mounts; R: refresh bias at reference"
                                         if calibration is not None else "\nRelative only; heading unmeasured. R: re-zero")))
                    viewer.sync()
                if now - last_print >= 1 or status_changed:
                    _save(args.output / "live.json", result)
                    print(f"[imu] {result['status']} fresh={result['fresh_channels']} "
                          f"samples={result['samples']} q_deg={None if angles is None else np.round(angles, 2).tolist()}",
                          flush=True)
                    raw_log.flush()
                    trace_file.flush()
                    last_print = now
                last_status = result["status"]
                time.sleep(0.01)
    except KeyboardInterrupt:
        report["exit_reason"] = "interrupted"
    except (OSError, RuntimeError, ValueError) as error:
        report["error"] = str(error)
        print(f"[imu] ERROR: {error}", flush=True)
    finally:
        report["elapsed_s"] = time.monotonic() - started
        report["result"] = result
        report["stationary_motion_resets"] = session.motion_resets
        report["reference_resets"] = session.reference_resets
        _save(args.output / "report.json", report)
    return 1 if "error" in report else 0 if session.ekf is not None else 2


if __name__ == "__main__":
    raise SystemExit(main())
