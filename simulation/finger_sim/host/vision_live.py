"""Display live ArUco pose in MuJoCo without opening serial or running IMU fusion."""
from __future__ import annotations

import argparse
import contextlib
import json
import os
import threading
import time
from pathlib import Path

import numpy as np

from .imu import _open_viewer
from .vision import VisualObservations

_SIM = Path(__file__).resolve().parents[2]
_MAX_FRAME_AGE_S = 1.2


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera-url", default="tcp://127.0.0.1:8081")
    parser.add_argument("--intrinsics", type=Path, default=_SIM / "results/jetson-camera-intrinsics-nominal.json")
    parser.add_argument("--manifest", type=Path, default=_SIM / "models/manifest.json")
    parser.add_argument("--rotate-preview-180", action="store_true",
                        help="rotate preview.jpg (not the pose-estimator input)")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)

    os.environ.setdefault("PYGLFW_LIBRARY_VARIANT", "x11")
    import mujoco

    manifest = json.loads(args.manifest.read_text())
    intrinsics = json.loads(args.intrinsics.read_text())
    model = mujoco.MjModel.from_xml_path(manifest["mjcf_path"])
    data = mujoco.MjData(model)
    joint_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, j["name"])
                 for j in manifest["joints"]]
    if any(j < 0 for j in joint_ids):
        raise ValueError("MuJoCo is missing a manifest joint")
    qadr = model.jnt_qposadr[joint_ids]
    zero = np.zeros(len(qadr))
    required_ids = {int(m["id"]) for m in manifest["markers"]}
    reset = threading.Event()
    args.output.mkdir(parents=True, exist_ok=True)

    def start_camera(stack):
        print("[vision] Hold the hand still until TRACKED. R captures a new relative zero.", flush=True)
        vision = VisualObservations(manifest, args.camera_url, intrinsics, args.output,
                                    zero, relative_zero=True,
                                    rotate_preview_180=args.rotate_preview_180)
        stack.callback(vision.close)
        return vision

    with contextlib.ExitStack() as cleanup, (args.output / "observations.jsonl").open("w") as log:
        viewer = _open_viewer(cleanup, model, data, reset)
        with viewer.lock():
            mujoco.mjv_defaultFreeCamera(model, viewer.cam)
            mujoco.mj_forward(model, data)
            base = data.body("base").xpos
            tip = data.site(manifest["tcp"]["site_name"]).xpos
            viewer.cam.lookat[:] = (base + tip) / 2.
            viewer.cam.distance = max(.28, 2.1 * np.linalg.norm(tip - base))
        camera_cleanup = cleanup.enter_context(contextlib.ExitStack())
        vision = start_camera(camera_cleanup)
        state = "WAITING FOR REFERENCE"
        last_state = None
        last_frame_s = None
        last = None
        while viewer.is_running():
            if reset.is_set():
                reset.clear()
                camera_cleanup.close()
                vision = start_camera(camera_cleanup)
                last_frame_s = last = None
                state = "WAITING FOR REFERENCE"
                with viewer.lock():
                    data.qpos[qadr] = zero
                    mujoco.mj_forward(model, data)
            observation = vision.take_latest()
            if observation is not None:
                last = observation
                last_frame_s = observation["timestamp_s"]
                accepted = (observation["status"] == "tracked" and
                            observation["obs_rank"] == len(zero) and
                            required_ids <= set(observation["observed_ids"]) and
                            time.monotonic() - last_frame_s <= _MAX_FRAME_AGE_S)
                log.write(json.dumps({"applied": accepted, **observation}, allow_nan=False) + "\n")
                log.flush()
                if accepted:
                    with viewer.lock():
                        data.qpos[qadr] = observation["q_rad"]
                        mujoco.mj_forward(model, data)
                    state = "TRACKED"
                else:
                    state = "VISION LOST - HOLDING LAST POSE"
                print(f"[vision] {state} tags={observation['observed_ids']} "
                      f"rmse={observation['pixel_rmse']} "
                      f"J1..J4={np.degrees(data.qpos[qadr]).round(2).tolist()}", flush=True)
            elif last_frame_s is not None and time.monotonic() - last_frame_s > _MAX_FRAME_AGE_S:
                state = "VISION STALE - HOLDING LAST POSE"
            if observation is not None or state != last_state:
                viewer.set_texts((mujoco.mjtFontScale.mjFONTSCALE_100,
                                  mujoco.mjtGridPos.mjGRID_TOPLEFT,
                                  "LIVE ARUCO / VISION ONLY / FREE CAMERA\nStatus\nTags\nJ1 J2 J3 J4 (deg)",
                                  f"\n{state}\n{[] if last is None else last['observed_ids']}\n"
                                  f"{np.degrees(data.qpos[qadr]).round(2).tolist()}"))
                viewer.sync()
                last_state = state
            time.sleep(.02)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
