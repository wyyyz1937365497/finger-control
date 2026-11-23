"""Show direct optical whole-finger flexion live in MuJoCo; no IMU or motor I/O."""
from __future__ import annotations

import argparse
import contextlib
from collections import deque
import json
import os
import threading
import time
from pathlib import Path

import cv2
import numpy as np

from vision.live_benchmark import Camera
from ..marker_detection import ArucoDetector
from .optical_flexion import OpticalFlexion, _IDS
from .vision import _Hub
from .imu import _open_viewer

_SIM = Path(__file__).resolve().parents[2]
_MAX_FRAME_AGE_S = 1.2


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


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera-url", default="tcp://127.0.0.1:8081")
    parser.add_argument("--intrinsics", type=Path, default=_SIM / "results/jetson-camera-intrinsics-nominal.json")
    parser.add_argument("--manifest", type=Path, default=_SIM / "models/manifest.json")
    parser.add_argument("--neutral-capture", type=Path, required=True)
    parser.add_argument("--forward-capture", type=Path, required=True)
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
    detector = ArucoDetector(manifest["marker_dictionary"])
    recall = ArucoDetector(manifest["marker_dictionary"], recall=True, expected_ids=_IDS)
    model = mujoco.MjModel.from_xml_path(manifest["mjcf_path"])
    base_correction_deg = _align_display_base(mujoco, model, optical.base_neutral_lean_deg)
    tip_correction_deg = _straighten_display_tip(mujoco, model, manifest["tcp"]["site_name"])
    data = mujoco.MjData(model)
    mujoco.mj_setConst(model, data)
    qadr, model_angles, model_curl = _display_motion(mujoco, model, manifest)
    reset = threading.Event()
    args.output.mkdir(parents=True, exist_ok=True)

    reference = {**optical.reference, "display_only_base_correction_deg": base_correction_deg,
                 "display_only_tip_correction_deg": tip_correction_deg}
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
        state, reason = "WAITING FOR TAGS", ""
        last_report = None
        tags = []
        received = None
        shown = None
        angle = None
        seq = 0
        offset = 0.
        recent = deque()
        preview_at = 0.
        camera_failed = False
        while viewer.is_running():
            frame = None
            if not camera_failed:
                try:
                    frame, stamp, seq = hub.latest(seq, timeout=.03)
                except RuntimeError as error:
                    camera_failed = True
                    state, reason = "CAMERA LOST - HOLDING", str(error)
            else:
                time.sleep(.03)
            now = time.monotonic()
            if frame is not None:
                received = stamp
                detections = detector.detect(frame)
                if not all(i in detections for i in _IDS):
                    # A full-size high-recall sweep can exceed the freshness
                    # deadline. Keep full-size corners where already decoded.
                    recovery = cv2.resize(frame, None, fx=.5, fy=.5, interpolation=cv2.INTER_AREA)
                    for i, corners in recall.detect(recovery).items():
                        detections.setdefault(i, 2. * (corners + .5) - .5)
                tags = sorted(detections)
                result = {}
                try:
                    size = frame.shape[1], frame.shape[0]
                    if size != optical.size:
                        raise ValueError(f"expected detection size {optical.size}, got {size}")
                    result = optical.observe(detections)
                    if time.monotonic() - stamp > _MAX_FRAME_AGE_S:
                        raise ValueError("camera frame is stale")
                except ValueError as error:
                    state, reason = "VISION LOST - HOLDING", str(error)
                    recent.clear()
                else:
                    raw = result["flexion_deg"]
                    recent.append((stamp, raw))
                    while recent and stamp - recent[0][0] > .6:
                        recent.popleft()
                    state, reason = "TRACKED", ""
                    if reset.is_set():
                        samples = np.asarray([v for _, v in recent])
                        if len(samples) >= 4 and recent[-1][0] - recent[0][0] >= .2 and np.ptp(samples) <= 2.:
                            offset = float(np.median(samples))
                        else:
                            reason = "R ignored: hold the finger still and try again"
                    angle = (raw - offset + 180.) % 360. - 180.
                    shown = float(np.clip(angle, model_angles[0], model_angles[-1]))
                    with viewer.lock():
                        data.qpos[qadr] = np.interp(shown, model_angles, model_curl)
                        mujoco.mj_forward(model, data)
                reset.clear()
                log.write(json.dumps({"applied": state == "TRACKED", "timestamp_s": stamp,
                                      "timestamp_kind": "host_read_complete_not_exposure",
                                      "processing_ms": (time.monotonic() - now) * 1000.,
                                      "status": state, "detail": reason, "observed_ids": tags,
                                      "displayed_deg": shown, "zero_offset_deg": offset,
                                      **result}, allow_nan=False) + "\n")
                log.flush()
                if now >= preview_at:
                    _preview(args.output, frame, detections, state, angle, args.rotate_preview_180)
                    preview_at = now + .10
            elif not camera_failed and received is not None and now - received > _MAX_FRAME_AGE_S:
                state, reason = "CAMERA STALE - HOLDING", "no fresh camera frame"
                recent.clear()
            if reset.is_set() and state != "TRACKED":
                reason = "R ignored: wait for fresh optical tracking"
                reset.clear()
            if (state, reason) != last_report:
                print(f"[vision] {state} {reason} tags={tags} flexion_deg={angle}", flush=True)
                last_report = (state, reason)
            direction = "FORWARD" if angle is not None and angle > 1. else (
                "BACKWARD" if angle is not None and angle < -1. else "NEAR ZERO")
            measurement = "--" if angle is None else f"{angle:+.1f} deg ({direction})"
            illustration = "--" if shown is None else f"{shown:+.1f} deg"
            if angle != shown and angle is not None:
                illustration += " (model limit)"
            viewer.set_texts((mujoco.mjtFontScale.mjFONTSCALE_100,
                              mujoco.mjtGridPos.mjGRID_TOPLEFT,
                              "OPTICAL PNP / WHOLE-FINGER FLEXION\nStatus\nDetail\nTags\n"
                              "Optical (+ forward)\nIllustration (not joint estimates)\nZero",
                              f"\n{state}\n{reason or '-'}\n{tags}\n{measurement}\n"
                              f"{illustration}\nR at a steady neutral pose"))
            viewer.sync()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
