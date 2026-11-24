"""Live four-joint readout from adjacent ArUco tags fused with one gyro per link."""
from __future__ import annotations

import argparse
import contextlib
import json
import os
import queue
import sys
import threading
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np

from vision.live_benchmark import Camera
from ..marker_detection import ArucoDetector
from .flexion_fusion import FlexionFusion, IMU_MAX_AGE_S
from .imu import _open_viewer
from .joint_tracking import JointTracker
from .protocol import SerialTransport
from .vision import _Hub
from .vision_live import _preview, _rotate_display_joint

_SIM = Path(__file__).resolve().parents[2]
_MAX_AGE_S = 1.2


class _Worker:
    """Detect and solve joints off the display loop; keep only the newest frame."""

    def __init__(self, hub, tracker, dictionary, output, rotate):
        self.slot = queue.Queue(maxsize=1)
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True,
                                       args=(hub, tracker, dictionary, output, rotate))
        self.thread.start()

    def take(self):
        try:
            return self.slot.get_nowait()
        except queue.Empty:
            return None

    def _put(self, item):
        self.take()
        self.slot.put_nowait(item)

    def _run(self, hub, tracker, dictionary, output, rotate):
        detector = ArucoDetector(dictionary)
        recall = ArucoDetector(dictionary, recall=True, expected_ids=tracker.ids)
        seq = 0
        preview_at = 0.
        prior = None
        try:
            while not self.stop.is_set():
                frame, stamp, seq = hub.latest(seq, timeout=.1)
                if frame is None:
                    continue
                started = time.monotonic()
                detections = detector.detect(frame)
                if set(tracker.ids) - detections.keys():
                    recovery = cv2.resize(frame, None, fx=.5, fy=.5, interpolation=cv2.INTER_AREA)
                    for i, corners in recall.detect(recovery).items():
                        detections.setdefault(i, 2. * (corners + .5) - .5)
                angles, detail = {}, ""
                try:
                    if (frame.shape[1], frame.shape[0]) != tracker.size:
                        raise ValueError(f"expected {tracker.size}, got {frame.shape[1::-1]}")
                    angles, _ = tracker.observe(detections, prior)
                    prior = angles
                except ValueError as error:
                    detail = str(error)
                now = time.monotonic()
                self._put((stamp, sorted(detections), angles, detail,
                           1000. * (now - started), getattr(hub.camera, "host_read_unix_s", None)))
                if now >= preview_at:
                    _preview(output, frame, detections, "LOST" if detail else "TRACKED",
                             angles.get(1), rotate)
                    preview_at = now + .10
        except Exception as error:
            self._put(error)

    def close(self):
        self.stop.set()
        self.thread.join(timeout=3)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera-url", default="tcp://127.0.0.1:8081")
    parser.add_argument("--intrinsics", type=Path, default=_SIM / "results/jetson-camera-intrinsics-nominal.json")
    parser.add_argument("--manifest", type=Path, default=_SIM / "models/manifest.json")
    parser.add_argument("--neutral-capture", type=Path, required=True)
    parser.add_argument("--forward-capture", type=Path, required=True)
    parser.add_argument("--imu-mount", type=Path, help="CAD IMU mounting profile; enables fusion")
    parser.add_argument("--imu-port", default="/dev/ttyACM0")
    parser.add_argument("--rotate-preview-180", action="store_true")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)

    cv2.setNumThreads(1)
    os.environ.setdefault("PYGLFW_LIBRARY_VARIANT", "x11")
    import mujoco

    manifest = json.loads(args.manifest.read_text())
    intrinsics = json.loads(args.intrinsics.read_text())
    tracker = JointTracker(manifest, intrinsics, args.neutral_capture, args.forward_capture)
    model = mujoco.MjModel.from_xml_path(manifest["mjcf_path"])
    data = mujoco.MjData(model)
    qadr = [int(model.jnt_qposadr[model.joint(j["name"]).id]) for j in manifest["joints"]]
    ranges = np.degrees([model.jnt_range[model.joint(j["name"]).id] for j in manifest["joints"]])
    reset = threading.Event()
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / "reference.json").write_text(json.dumps(tracker.reference, indent=2) + "\n")
    # The labelled forward capture is the positive direction; in this model the
    # flexion joints turn negative for that direction. J2's sign is not verified.
    signs = (-1., 1., -1., -1.)
    fusion = {}
    if args.imu_mount is not None:
        profile = json.loads(args.imu_mount.read_text())
        cad = {}
        for j in range(1, 5):
            axis = np.asarray(manifest["joints"][j - 1]["axis_direction_cad"], dtype=float)
            cad[j] = axis / np.linalg.norm(axis)
        for entry in profile["channels"]:
            joint = int(entry["joint"][1:])
            rate = np.zeros((4, 3))
            rate[entry["channel"]] = np.asarray(entry["R_body_sensor"], float).T @ cad[joint]
            fusion[joint] = FlexionFusion(rate)
    print("[joints] Hold still until TRACKED. R re-zeros the displayed joints.", flush=True)

    with contextlib.ExitStack() as cleanup, (args.output / "observations.jsonl").open("w") as log:
        viewer = _open_viewer(cleanup, model, data, reset)
        with viewer.lock():
            mujoco.mjv_defaultFreeCamera(model, viewer.cam)
            mujoco.mj_forward(model, data)
            base, tip = data.body("base").xpos, data.site(manifest["tcp"]["site_name"]).xpos
            viewer.cam.lookat[:] = (base + tip) / 2.
            viewer.cam.distance = max(.28, 2.1 * np.linalg.norm(tip - base))
        camera = Camera(args.camera_url, *tracker.size)
        hub = _Hub(camera)
        cleanup.callback(hub.close)
        worker = _Worker(hub, tracker, manifest["marker_dictionary"], args.output,
                         args.rotate_preview_180)
        cleanup.callback(worker.close)
        state, reason, tags, latest = "WAITING FOR TAGS", "", [], None
        if fusion:
            print(f"[joints] {args.imu_port} read-only; hold all links still for 2 s.", flush=True)
            transport = SerialTransport(args.imu_port, auto_arm=False)

            def _stop_stream():
                with contextlib.suppress(OSError):
                    transport.send("STREAM 0")
                transport.close()

            cleanup.callback(_stop_stream)
            fuse_log = cleanup.enter_context((args.output / "fusion.jsonl").open("w"))
            correlation = np.zeros(4)
            samples = np.zeros(4, dtype=int)
            sign_known = np.zeros(4, dtype=bool)
            previous = np.full(4, np.nan)
        offset = np.zeros(4)
        shown = np.zeros(4)
        pending = np.zeros(4, dtype=int)
        recent_raw = deque(maxlen=5)
        last_optical = np.full(4, np.nan)
        previous_s = time.monotonic()
        last_report = None
        while viewer.is_running():
            packets = transport.imu_packets(IMU_MAX_AGE_S) if fusion else {}
            if fusion:
                for filt in fusion.values():
                    filt.update_imu(packets)
            event = worker.take()
            now = time.monotonic()
            if isinstance(event, Exception):
                state, reason = "CAMERA LOST", str(event)
            elif event is not None:
                stamp, tags, angles, reason, processing_ms, stamp_unix = event
                latest = stamp
                state = "VISION LOST" if reason else "TRACKED"
                if not reason and now - stamp > _MAX_AGE_S:
                    state, reason = "VISION LOST", "camera frame is stale"
                fused = np.full(4, np.nan)
                note = reason
                if not reason:
                    values = np.array([angles[j] for j in range(1, 5)])
                    if reset.is_set():
                        offset = values
                    values = values - offset
                    recent_raw.append(values)
                    values = np.median(np.asarray(recent_raw), axis=0)
                    for index, j in enumerate(range(1, 5)):
                        if j not in fusion:
                            continue
                        filt = fusion[j]
                        if not np.isnan(previous[index]):
                            change = values[index] - previous[index]
                            correlation[index] += filt.previous_rate * np.radians(change)
                            samples[index] += 1
                            if (not sign_known[index] and samples[index] >= 8
                                    and abs(correlation[index]) > .02):
                                sign_known[index] = True
                                if correlation[index] < 0:
                                    # The CAD axis and the fitted optical axis
                                    # disagree; flip and re-anchor this joint.
                                    filt.projection *= -1.
                                    filt.anchored = False
                        previous[index] = values[index]
                        filt.update_vision(values[index], stamp, now)
                    # A 14 mm planar tag can jump by more than 10 deg on a single
                    # frame. Treat that as a candidate outlier until it repeats.
                    accepted = np.abs(values - shown) <= 8.
                    pending = np.where(accepted, 0, pending + 1)
                    accepted |= pending >= 3
                    pending = np.where(accepted, 0, pending)
                    optical = np.where(accepted, values, np.nan)
                    if np.any(np.isnan(optical)):
                        note = "holding " + ",".join(
                            f"J{j}" for j in range(1, 5) if np.isnan(optical[j - 1]))
                    last_optical = np.where(np.isnan(optical), last_optical, optical)
                # Render every loop: the gyro path must keep the model moving
                # even when no optical frame has arrived.
                if fusion:
                    for index, j in enumerate(range(1, 5)):
                        predicted = fusion[j].angle(now) if j in fusion else None
                        if predicted is not None:
                            fused[index] = predicted
                target_values = np.where(np.isnan(fused), last_optical - offset, fused)
                if not np.all(np.isnan(target_values)):
                    target = np.clip(target_values * np.array(signs), ranges[:, 0], ranges[:, 1])
                    dt = max(0., min(now - previous_s, .2))
                    previous_s = now
                    alpha = 1. - np.exp(-dt / (0.06 if fusion else .25))
                    shown = shown + (target - shown) * alpha
                    with viewer.lock():
                        data.qpos[qadr] = np.radians(shown)
                        mujoco.mj_forward(model, data)
                reason = note
                log.write(json.dumps({"applied": state == "TRACKED", "timestamp_s": stamp,
                                      "unix_s": stamp_unix,
                                      "status": state, "detail": reason, "observed_ids": tags,
                                      "processing_ms": processing_ms,
                                      "joints_deg": {f"J{j}": angles.get(j) for j in range(1, 5)},
                                      "fused_deg": [None if np.isnan(v) else float(v) for v in fused],
                                      "displayed_deg": shown.tolist()}, allow_nan=False) + "\n")
                log.flush()
                if fusion:
                    fuse_log.write(json.dumps({"host_s": now, "joints": [None if np.isnan(v) else float(v) for v in fused],
                                               "sign_known": sign_known.tolist()}, allow_nan=False) + "\n")
                    fuse_log.flush()
            if reset.is_set():
                if state != "TRACKED":
                    reason = "R ignored: wait for fresh tracking"
                reset.clear()
            report = (state, reason)
            if report != last_report:
                print(f"[joints] {state} {reason} tags={tags}", flush=True)
                last_report = report
            columns = "J1\nJ2\nJ3\nJ4"
            rows = "\n".join(f"{shown[i]:+.1f} deg" for i in range(4))
            viewer.set_texts((mujoco.mjtFontScale.mjFONTSCALE_100,
                              mujoco.mjtGridPos.mjGRID_TOPLEFT,
                              f"ADJACENT-TAG JOINTS\nStatus\nDetail\nTags\n{columns}",
                              f"\n{state}\n{reason or '-'}\n{tags}\n{rows}"))
            viewer.sync()
            time.sleep(.015)
    return 0


if __name__ == "__main__":
    sys.exit(main())
