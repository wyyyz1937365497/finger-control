"""Fit a joint reference directly from the MuJoCo model (bench-emulator only).

The estimator's axes come from a labelled neutral/forward capture on the real
rig. The emulator has its own geometry, so it needs its own reference: render
the tags at the CAD zero pose, move every joint by the same angle, and fit the
same quantities the hardware capture produces.

This does NOT validate the hardware calibration; it makes the emulator
reproduce the pipeline faithfully.

    python3 make_sim_reference.py --output .../joint_reference_sim.json
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import cv2
import mujoco
import numpy as np

try:
    from finger_joints.solver import pnp_candidates
except ImportError:  # direct script use outside the installed workspace
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "finger_joints"))
    from finger_joints.solver import pnp_candidates

STEPS = 6
FORWARD_RAD = 0.35
CORNER_ORDER = [3, 2, 1, 0]   # apriltag order vs the CAD corner order


def _project(model, data, manifest, camera_from_world, k, dist):
    qadr = [model.joint(f"J{j}").qposadr[0] for j in range(1, 5)]
    out = {}
    for marker in manifest["markers"]:
        body = model.body(marker["body"]).id
        world_from_body = np.eye(4)
        world_from_body[:3, :3] = data.body(body).xmat.reshape(3, 3)
        world_from_body[:3, 3] = data.body(body).xpos
        world_from_marker = world_from_body @ np.asarray(marker["T_body_marker"], float)
        rotation = camera_from_world[:3, :3] @ world_from_marker[:3, :3]
        translation = (camera_from_world[:3, :3] @ world_from_marker[:3, 3]
                       + camera_from_world[:3, 3])
        points = np.asarray(marker["corners_marker_m"], float)
        projected, _ = cv2.projectPoints(points, cv2.Rodrigues(rotation)[0],
                                         translation, k, dist)
        out[int(marker["id"])] = projected.reshape(4, 2)
    return out, qadr


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--manifest", default="/ws/simulation/models/manifest.json")
    ap.add_argument("--output", required=True)
    args = ap.parse_args()
    manifest = json.loads(Path(args.manifest).read_text())
    model = mujoco.MjModel.from_xml_path(str(Path(args.manifest).parent / Path(
        manifest["mjcf_path"]).name))
    data = mujoco.MjData(model)
    k = np.asarray(manifest["camera"]["K"], float)
    dist = np.asarray(manifest["camera"]["distortion"], float)
    camera_from_world = np.linalg.inv(np.asarray(manifest["camera"]["world_from_camera_cv"], float))
    points = {int(m["id"]): np.asarray(m["corners_marker_m"], float)
              for m in manifest["markers"]}
    order = [int(m["id"]) for m in manifest["markers"]]

    def relative(q):
        data.qpos[:] = q
        mujoco.mj_forward(model, data)
        detections, _ = _project(model, data, manifest, camera_from_world, k, dist)
        options = {}
        for marker_id, pixels in detections.items():
            found = [r for error, r in pnp_candidates(points[marker_id], pixels, k, dist)
                     if error <= 3.]
            if not found:
                raise RuntimeError(f"no PnP solution for tag {marker_id}")
            # A rendered tag has no sensor noise, so the best-reprojection
            # solution is the physical one; the hardware capture keeps the
            # two-branch logic because its corners are noisy.
            options[marker_id] = found[0]
        return [options[order[j - 1]].T @ options[order[j]] for j in range(1, 5)]

    zero = relative(np.zeros(4))
    forward = relative(np.full(4, FORWARD_RAD))
    axes = {}
    for j in range(1, 5):
        vector = cv2.Rodrigues(forward[j - 1] @ zero[j - 1].T)[0].reshape(3)
        axes[str(j)] = (vector / np.linalg.norm(vector)).tolist()
    record = {
        "schema": "finger_joint_reference/1",
        "source": {"kind": "mujoco_model", "manifest": args.manifest},
        "tag_order": order,
        "corner_order": CORNER_ORDER,
        "zero_rotations": [r.tolist() for r in zero],
        "axes": axes,
        "note": "emulator reference; the hardware rig needs its own labelled capture",
    }
    Path(args.output).parent.mkdir(parents=True, exist_ok=True)
    Path(args.output).write_text(json.dumps(record, indent=2) + "\n")
    print(f"wrote {args.output}")


if __name__ == "__main__":
    main()
