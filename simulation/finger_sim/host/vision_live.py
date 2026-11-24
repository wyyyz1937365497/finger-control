"""Show direct optical whole-finger flexion with optional read-only IMU prediction."""
from __future__ import annotations

import argparse
import contextlib
from collections import deque
import json
import os
import queue
import threading
import time
from pathlib import Path

import cv2
import numpy as np

from vision.live_benchmark import Camera
from ..marker_detection import ArucoDetector
from .flexion_fusion import FlexionFusion, IMU_MAX_AGE_S
from .flexion_mount import flexion_projection
from .protocol import SerialTransport
from .optical_flexion import OpticalFlexion, _IDS
from .vision import _Hub
from .imu import _open_viewer

_SIM = Path(__file__).resolve().parents[2]
_MAX_FRAME_AGE_S = 1.2
_FRESH_VISION_S = .35


def _rotate_display_joint(mujoco, model, joint, offset_rad):
    # Both display hinges lie at their respective body origins. Update only
    # the viewer's model so its neutral still corresponds to zero qpos.
    body = model.jnt_bodyid[joint]
    delta = np.empty(4)
    mujoco.mju_axisAngle2Quat(delta, model.jnt_axis[joint], offset_rad)
    mujoco.mju_mulQuat(model.body_quat[body], model.body_quat[body].copy(), delta)


def _align_display_base(mujoco, model, forward_lean_deg):
    data = mujoco.MjData(model)
    mujoco.mj_kinematics(model, data)
    j1 = model.joint("J1").id
    up = data.geom("ground").xmat.reshape(3, 3)[:, 2]
    marker_up = data.site("marker_1").xmat.reshape(3, 3)[:, 1]
    current = np.arctan2(np.cross(up, marker_up) @ -data.xaxis[j1], up @ marker_up)
    # The model's positive J1 is opposite to increasing optical flexion.
    offset = current - np.radians(forward_lean_deg)
    _rotate_display_joint(mujoco, model, j1, offset)
    return float(np.degrees(offset))


def _straighten_display_tip(mujoco, model, tcp):
    """Align the distal mesh to link3 at the optical viewer's neutral pose."""
    data = mujoco.MjData(model)
    j3, j4 = model.joint("J3").id, model.joint("J4").id
    mujoco.mj_kinematics(model, data)
    axis = data.xaxis[j4]
    hinge = data.xanchor[j4]
    parent = hinge - data.xanchor[j3]
    tip = data.site(tcp).xpos - hinge
    parent -= (parent @ axis) * axis
    tip -= (tip @ axis) * axis
    correction = np.arctan2(np.cross(tip, parent) @ axis, tip @ parent)
    _rotate_display_joint(mujoco, model, j4, correction)
    return float(np.degrees(correction))


def _display_motion(mujoco, model, manifest):
    """A single illustrative curl; its simulated chord matches the measured tilt."""
    data = mujoco.MjData(model)
    joints = [model.joint(j["name"]) for j in manifest["joints"] if j["role"] == "flexion"]
    addrs = [int(joint.qposadr[0]) for joint in joints]
    # The prior forward sample moved toward negative CAD J1. This convention
    # affects the illustration only, not the PnP angle or its sign.
    mujoco.mj_kinematics(model, data)
    axis = -data.xaxis[joints[0].id].copy()

    def chord():
        v = data.site("marker_4").xpos - data.site("marker_1").xpos
        return v - (v @ axis) * axis

    neutral = chord()
    low = max(-joint.range[1] for joint in joints)
    high = min(-joint.range[0] for joint in joints)
    curl = np.linspace(low, high, 141)
    angles = []
    for bend in curl:
        data.qpos[addrs] = -bend
        mujoco.mj_kinematics(model, data)
        v = chord()
        angles.append(np.degrees(np.arctan2(np.cross(neutral, v) @ axis, neutral @ v)))
    if not np.all(np.diff(angles) > 0):
        raise ValueError("MuJoCo illustrative flexion path is not monotonic")
    return addrs, np.asarray(angles), -curl


def _preview(output, image, detections, state, angle, rotate):
    frame = cv2.rotate(image, cv2.ROTATE_180) if rotate else image.copy()
    if detections:
        if rotate:
            detections = {i: np.array([frame.shape[1] - 1, frame.shape[0] - 1]) - c
                          for i, c in detections.items()}
        cv2.aruco.drawDetectedMarkers(frame, [c.astype(np.float32).reshape(1, 4, 2)
                                              for c in detections.values()],
                                      np.array(list(detections), np.int32).reshape(-1, 1))
    text = state if angle is None else f"{state} | flexion {angle:+.1f} deg"
    cv2.putText(frame, text, (15, 34), cv2.FONT_HERSHEY_SIMPLEX, .85, (0, 255, 255), 2)
    temporary = output / ".preview.jpg"
    if cv2.imwrite(str(temporary), frame, [cv2.IMWRITE_JPEG_QUALITY, 85]):
        temporary.replace(output / "preview.jpg")


class _OpticalWorker:
    """Keep marker recovery and preview encoding out of the gyro/display loop."""

    def __init__(self, hub, optical, dictionary, output, rotate):
        self.pending = queue.Queue(maxsize=1)
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True,
                                       args=(hub, optical, dictionary, output, rotate))
        self.thread.start()

    def _put(self, event):
        self.take()
        self.pending.put_nowait(event)

    def take(self):
        try:
            return self.pending.get_nowait()
        except queue.Empty:
            return None

    def _run(self, hub, optical, dictionary, output, rotate):
        detector = ArucoDetector(dictionary)
        recall = ArucoDetector(dictionary, recall=True, expected_ids=_IDS)
        seq = 0
        preview_at = 0.
        try:
            while not self.stop.is_set():
                frame, stamp, seq = hub.latest(seq, timeout=.1)
                if frame is None:
                    continue
                started = time.monotonic()
                detections = detector.detect(frame)
                if not all(i in detections for i in _IDS):
                    recovery = cv2.resize(frame, None, fx=.5, fy=.5, interpolation=cv2.INTER_AREA)
                    for i, corners in recall.detect(recovery).items():
                        detections.setdefault(i, 2. * (corners + .5) - .5)
                result = {}
                try:
                    size = frame.shape[1], frame.shape[0]
                    if size != optical.size:
                        raise ValueError(f"expected detection size {optical.size}, got {size}")
                    result = optical.observe(detections)
                except ValueError as error:
                    detail = str(error)
                else:
                    detail = ""
                now = time.monotonic()
                self._put((stamp, sorted(detections), result, detail, 1000. * (now - started),
                           getattr(hub.camera, "host_read_unix_s", None)))
                if now >= preview_at:
                    _preview(output, frame, detections, "LOST" if detail else "TRACKED",
                             result.get("flexion_deg"), rotate)
                    preview_at = now + .10
        except Exception as error:
            self._put(error)

    def close(self):
        self.stop.set()
        self.thread.join(timeout=3)


def _stop_imu(transport):
    with contextlib.suppress(OSError):
        transport.send("STREAM 0")
    transport.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera-url", default="tcp://127.0.0.1:8081")
    parser.add_argument("--intrinsics", type=Path, default=_SIM / "results/jetson-camera-intrinsics-nominal.json")
    parser.add_argument("--manifest", type=Path, default=_SIM / "models/manifest.json")
    parser.add_argument("--neutral-capture", type=Path, required=True)
    parser.add_argument("--forward-capture", type=Path, required=True)
    parser.add_argument("--imu-mount", type=Path, help="CAD IMU mounting profile; enables fusion")
    parser.add_argument("--imu-port", default="/dev/ttyACM0")
    parser.add_argument("--rotate-preview-180", action="store_true",
                        help="rotate preview.jpg (not the pose-estimator input)")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)

    cv2.setNumThreads(1)
    os.environ.setdefault("PYGLFW_LIBRARY_VARIANT", "x11")
    import mujoco

    manifest = json.loads(args.manifest.read_text())
    intrinsics = json.loads(args.intrinsics.read_text())
    optical = OpticalFlexion(manifest, intrinsics, args.neutral_capture, args.forward_capture)
    model = mujoco.MjModel.from_xml_path(manifest["mjcf_path"])
    fusion = lean = None
    if args.imu_mount is not None:
        # Calculate in the original CAD model. Visual neutral offsets below
        # change the illustration, never the sensor mounting or projection.
        projections, imu_reference = flexion_projection(mujoco, model, manifest, args.imu_mount)
        fusion = FlexionFusion(projections["flexion"])
        lean = FlexionFusion(projections["abduction"], magnitude_only=True)
    base_correction_deg = _align_display_base(mujoco, model, optical.base_neutral_lean_deg)
    tip_correction_deg = _straighten_display_tip(mujoco, model, manifest["tcp"]["site_name"])
    data = mujoco.MjData(model)
    mujoco.mj_setConst(model, data)
    qadr, model_angles, model_curl = _display_motion(mujoco, model, manifest)
    abduction_addr = int(model.jnt_qposadr[model.joint("J2").id])
    reset = threading.Event()
    args.output.mkdir(parents=True, exist_ok=True)

    reference = {**optical.reference, "display_only_base_correction_deg": base_correction_deg,
                 "display_only_tip_correction_deg": tip_correction_deg}
    if fusion is not None:
        reference["imu"] = imu_reference
    (args.output / "reference.json").write_text(json.dumps(reference, indent=2) + "\n")

    with contextlib.ExitStack() as cleanup, (args.output / "observations.jsonl").open("w") as log:
        viewer = _open_viewer(cleanup, model, data, reset)
        with viewer.lock():
            mujoco.mjv_defaultFreeCamera(model, viewer.cam)
            mujoco.mj_forward(model, data)
            base = data.body("base").xpos
            tip = data.site(manifest["tcp"]["site_name"]).xpos
            viewer.cam.lookat[:] = (base + tip) / 2.
            viewer.cam.distance = max(.28, 2.1 * np.linalg.norm(tip - base))
        camera = Camera(args.camera_url, *optical.size)
        hub = _Hub(camera)
        cleanup.callback(hub.close)
        worker = _OpticalWorker(hub, optical, manifest["marker_dictionary"], args.output,
                                args.rotate_preview_180)
        cleanup.callback(worker.close)
        if fusion is not None:
            print(f"[imu] {args.imu_port} read-only; hold all links still for 2s to measure gyro bias.",
                  flush=True)
            transport = SerialTransport(args.imu_port, auto_arm=False)
            cleanup.callback(_stop_imu, transport)
            imu_log = cleanup.enter_context((args.output / "fusion.jsonl").open("w"))
        state, reason = "WAITING FOR TAGS", ""
        last_report = None
        tags = []
        received = optical_angle = last_correction = shown = angle = None
        offset = 0.
        lean_offset = 0.
        lean_shown = 0.
        smooth_flex = smooth_lean = None
        result = {}
        previous_s = time.monotonic()
        recent = deque()
        while viewer.is_running():
            packets = transport.imu_packets(IMU_MAX_AGE_S) if fusion is not None else {}
            gyro_update = fusion.update_imu(packets) if fusion is not None else False
            if lean is not None:
                lean.update_imu(packets)
            now = time.monotonic()
            event = worker.take()
            optical_row = None
            if isinstance(event, Exception):
                state = "CAMERA LOST"
                reason = str(event)
                recent.clear()
            elif event is not None:
                stamp, tags, result, reason, processing_ms, stamp_unix = event
                received = stamp
                if now - stamp > _MAX_FRAME_AGE_S:
                    reason = "camera frame is stale"
                admitted = not reason
                if not admitted:
                    state = "VISION LOST"
                    recent.clear()
                else:
                    state = "TRACKED"
                    optical_angle = result["flexion_deg"]
                    if fusion is not None and fusion.update_vision(optical_angle, stamp, now):
                        last_correction = stamp
                    if lean is not None:
                        lean.update_vision(result["out_of_plane_deg"], stamp, now)
                    recent.append((stamp, optical_angle))
                    while recent and stamp - recent[0][0] > .6:
                        recent.popleft()
                    if reset.is_set():
                        samples = np.asarray([v for _, v in recent])
                        if len(samples) >= 4 and recent[-1][0] - recent[0][0] >= .2 and np.ptp(samples) <= 2.:
                            offset = float(np.median(samples))
                            if lean is not None and lean.angle(now) is not None:
                                lean_offset = float(lean.angle(now))
                        else:
                            reason = "R ignored: hold the finger still and try again"
                reset.clear()
                optical_row = {"applied": admitted, "timestamp_s": stamp, "unix_s": stamp_unix,
                               "timestamp_kind": "host_read_complete_not_exposure",
                               "processing_ms": processing_ms, "status": state,
                               "detail": reason, "observed_ids": tags, **result}
            elif state == "TRACKED" and now - received > _MAX_FRAME_AGE_S:
                state, reason = "CAMERA STALE", "no fresh optical solution"
                recent.clear()
            if reset.is_set() and state != "TRACKED":
                reason = "R ignored: wait for fresh optical tracking"
                reset.clear()

            optical_ok = state == "TRACKED"
            predicted = fusion.angle(now) if fusion is not None else None
            if predicted is not None:
                recent_correction = last_correction is not None and now - last_correction <= _FRESH_VISION_S
                mode = "FUSED" if optical_ok and recent_correction else "IMU PREDICTED"
                raw = predicted
            elif optical_ok:
                mode = "OPTICAL ONLY" if fusion is not None else "TRACKED"
                raw = optical_angle
            else:
                mode, raw = "HOLDING", None
            lean_angle = lean.angle(now) if lean is not None else None
            if lean_angle is not None:
                lean_angle = (lean_angle - lean_offset + 180.) % 360. - 180.
            elif optical_ok:
                lean_angle = float(result.get("out_of_plane_deg", 0.)) if result else 0.
            # A short exponential fade removes optical and gyro jitter without
            # hiding real motion; only visible changes touch the model.
            dt = max(0., min(now - previous_s, .2))
            previous_s = now
            alpha = 1. - np.exp(-dt / .06)
            targets = []
            if raw is not None:
                angle = (raw - offset + 180.) % 360. - 180.
                targets.append(float(np.clip(angle, model_angles[0], model_angles[-1])))
            elif shown is not None:
                targets.append(shown)
            if lean_angle is not None:
                targets.append(float(np.clip(lean_angle, -20., 20.)))
            elif lean_shown is not None:
                targets.append(lean_shown)
            if smooth_flex is None and targets:
                smooth_flex = targets[0]
                smooth_lean = targets[1] if len(targets) > 1 else 0.
            elif targets:
                smooth_flex += (targets[0] - smooth_flex) * alpha
                if len(targets) > 1:
                    smooth_lean += (targets[1] - smooth_lean) * alpha
            if targets:
                limit = 150. * dt
                if shown is not None:
                    smooth_flex = shown + float(np.clip(smooth_flex - shown, -limit, limit))
                    smooth_lean = lean_shown + float(np.clip(smooth_lean - lean_shown, -limit, limit))
                if (shown is None or abs(smooth_flex - shown) > .05
                        or abs(smooth_lean - lean_shown) > .05):
                    shown, lean_shown = float(smooth_flex), float(smooth_lean)
                    with viewer.lock():
                        data.qpos[qadr] = np.interp(shown, model_angles, model_curl)
                        data.qpos[abduction_addr] = np.radians(lean_shown)
                        mujoco.mj_forward(model, data)
            if optical_row is not None:
                optical_row.update(display_mode=mode, displayed_deg=shown, zero_offset_deg=offset)
                log.write(json.dumps(optical_row, allow_nan=False) + "\n")
                log.flush()
            report = (mode, state, reason)
            if fusion is not None and (gyro_update or optical_row is not None or report != last_report):
                imu_log.write(json.dumps({"host_s": now, "mode": mode, "vision": state,
                                          "fused_angle_deg": predicted, "displayed_deg": shown,
                                          "packets": packets if gyro_update else None},
                                         allow_nan=False) + "\n")
                imu_log.flush()
            if report != last_report:
                print(f"[vision] {mode} [{state}] {reason} tags={tags} flexion_deg={angle}", flush=True)
                last_report = report
            direction = "FORWARD" if angle is not None and angle > 1. else (
                "BACKWARD" if angle is not None and angle < -1. else "NEAR ZERO")
            measurement = "--" if angle is None else f"{angle:+.1f} deg ({direction})"
            illustration = "--" if shown is None else f"{shown:+.1f} deg"
            if angle != shown and angle is not None:
                illustration += " (model limit)"
            imu_state = ("OFF" if fusion is None else "BIAS: HOLD STILL" if fusion.gyro_bias is None
                         else "FRESH" if fusion.imu_fresh(now) else "STALE")
            viewer.set_texts((mujoco.mjtFontScale.mjFONTSCALE_100,
                              mujoco.mjtGridPos.mjGRID_TOPLEFT,
                              "WHOLE-FINGER\nMode\nCamera\nIMU\nTags\n"
                              "Flexion (+ forward)\nLateral (sideways)\n"
                              "Illustration\nZero",
                              f"\n{mode}\n{reason or state}\n{imu_state}\n{tags}\n"
                              f"{measurement}\n{lean_shown:+.1f} deg\n"
                              f"{illustration}\nR at a steady neutral pose"))
            viewer.sync()
            time.sleep(.015)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
