"""Prepare one gyro rate projection for the direct optical chord angle."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

import numpy as np


def flexion_projection(mujoco, model, manifest, path):
    """Map body angular velocities to the chord's instantaneous tilt at neutral.

    Only neutral segment lengths and directions come from the model; this is
    not inverse kinematics and never generates a joint-angle measurement.
    The mounting profile is specific to this physical rig and channel order.
    """
    profile = json.loads(path.read_text())
    if profile.get("schema") != "finger-flexion-imu-mount-1":
        raise ValueError(f"{path}: expected a flexion IMU mounting profile")
    binding = hashlib.sha256(Path(manifest["urdf_path"]).read_bytes()).hexdigest()
    if profile.get("urdf_sha256") != binding:
        raise ValueError(f"{path}: profile belongs to another model")
    channels = profile["channels"]
    joints = [channel["joint"] for channel in channels]
    if (len(channels) != 4 or [c["channel"] for c in channels] != list(range(4))
            or set(joints) != {"J1", "J2", "J3", "J4"}):
        raise ValueError(f"{path}: expected CH0..3 with distinct joints")
    data = mujoco.MjData(model)
    mujoco.mj_kinematics(model, data)
    joints_by_name = {j["name"]: j["body"] for j in manifest["joints"]}
    # The vector ID1→ID4 is the sum of four vectors rigidly carried by the
    # four links. If link i rotates at ω_i, its vector changes at ω_i × d_i.
    nodes = np.array([data.site("marker_1").xpos, data.xanchor[model.joint("J2").id],
                      data.xanchor[model.joint("J3").id], data.xanchor[model.joint("J4").id],
                      data.site("marker_4").xpos])
    normal = -data.xaxis[model.joint("J1").id]
    chord = nodes[-1] - nodes[0]
    in_plane = chord - (chord @ normal) * normal
    length = float(np.linalg.norm(in_plane))
    # Fore/aft tilt inside the flexion plane, and the sideways lean normal to
    # it. Both are first-order chord rates, not joint angles.
    tangents = (np.cross(normal, in_plane) / length ** 2, normal / length)
    differentials = [np.cross(np.diff(nodes, axis=0), tangent) for tangent in tangents]
    flexion, abduction = [], []
    up = -np.asarray(manifest["reference_dynamics"]["gravity_m_s2"], dtype=float)
    up /= np.linalg.norm(up)
    raw_up = []
    offsets = []
    for ch, joint in zip(channels, joints):
        R_bs = np.asarray(ch["R_body_sensor"], dtype=float)
        if (R_bs.shape != (3, 3) or not np.allclose(R_bs.T @ R_bs, np.eye(3), atol=1e-6)
                or not np.isclose(np.linalg.det(R_bs), 1.)):
            raise ValueError(f"{path}: CH{ch['channel']} is not a right-handed rotation")
        rotation = data.body(joints_by_name[joint]).xmat.reshape(3, 3) @ R_bs
        flexion.append(differentials[0][int(joint[1:]) - 1] @ rotation)
        abduction.append(differentials[1][int(joint[1:]) - 1] @ rotation)
        offset = np.asarray(ch["offset_body_m"], dtype=float)
        if offset.shape != (3,) or not np.isfinite(offset).all():
            raise ValueError(f"{path}: CH{ch['channel']} has an invalid joint-axis offset")
        offsets.append(offset.tolist())
        raw_up.append((rotation.T @ up).tolist())
    flexion, abduction = np.asarray(flexion), np.asarray(abduction)
    return {"flexion": flexion, "abduction": abduction}, {
        "profile": str(path), "method": profile["method"], "channel_joints": joints,
        "offsets_from_joint_axes_m": offsets, "cad_neutral_up_sensor": raw_up,
        "flexion_rate_projection": flexion.tolist(),
        "abduction_rate_projection": abduction.tolist()}
