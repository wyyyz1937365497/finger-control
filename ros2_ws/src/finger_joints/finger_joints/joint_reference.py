"""Generate ``joint_reference.json`` from two labelled captures.

The axes and zero rotations are the ones the hand-written viewer fitted; this
script only serialises them so the ROS node does not depend on capture files.
Run it once from the repo root with the pixi environment:

    simulation/.pixi/envs/default/bin/python \
        ros2_ws/src/finger_joints/finger_joints/joint_reference.py \
        --neutral .../zero-reference-*/capture.json \
        --forward .../known-forward-flex-*/capture.json \
        --output ros2_ws/src/finger_bringup/config/joint_reference.json
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / "simulation"))

from finger_sim.host.joint_tracking import JointTracker  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--neutral", required=True)
    ap.add_argument("--forward", required=True)
    ap.add_argument("--manifest", default=str(REPO / "simulation/models/manifest.json"))
    ap.add_argument("--intrinsics",
                    default=str(REPO / "simulation/results/jetson-camera-intrinsics-nominal.json"))
    ap.add_argument("--output", required=True)
    args = ap.parse_args()
    manifest = json.loads(Path(args.manifest).read_text())
    intrinsics = json.loads(Path(args.intrinsics).read_text())
    tracker = JointTracker(manifest, intrinsics, args.neutral, args.forward)
    record = {
        "schema": "finger_joint_reference/1",
        "source": {"neutral": args.neutral, "forward": args.forward,
                   "manifest": args.manifest},
        "tag_order": [0, 1, 2, 3, 4],
        "zero_rotations": [r.tolist() for r in tracker.zero],
        "axes": {str(j): a.tolist() for j, a in tracker.axes.items()},
        "axis_quality": tracker.axis_quality,
    }
    Path(args.output).parent.mkdir(parents=True, exist_ok=True)
    Path(args.output).write_text(json.dumps(record, indent=2) + "\n")
    print(f"wrote {args.output}")


if __name__ == "__main__":
    main()
