"""Generate the simplified kinematics-only MJCF used by the joint display.

The model is built from ``simulation/models/manifest.json``: the same hinge
chain, joint axes, TCP and camera as the CAD model, but with coarse box geoms
and no mesh assets, no actuators and no sensors.  There is exactly one source
of truth (the manifest); nothing here needs the STL files.
"""
from __future__ import annotations

import numpy as np

import mujoco

_COLORS = {
    "base": "0.30 0.32 0.36 1",
    "link1": "0.72 0.74 0.78 1",
    "link2": "0.66 0.70 0.75 1",
    "link3": "0.60 0.66 0.72 1",
    "link4": "0.55 0.62 0.70 1",
}


def _fmt(value) -> str:
    return f"{float(value):.12g}"


def _vec(values) -> str:
    return " ".join(_fmt(value) for value in values)


def _quat_from_matrix(rotation) -> np.ndarray:
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, np.asarray(rotation, dtype=float).ravel())
    return quat


def build_model_xml(manifest, width: int = 960, height: int = 720) -> str:
    """Return an MJCF string for the kinematics-only display model."""
    world_from_cad = np.asarray(manifest["world_from_cad"], dtype=float)
    base_quat = _quat_from_matrix(world_from_cad[:3, :3])
    bodies = manifest["bodies"]
    joint_of_body = {joint["body"]: joint for joint in manifest["joints"]}
    children: dict[str, list[str]] = {}
    for name, body in bodies.items():
        children.setdefault(body["parent"], []).append(name)

    def body_xml(name: str, pos, quat=None, indent: int = 4) -> list[str]:
        pad = " " * indent
        lines = [f'{pad}<body name="{name}" pos="{_vec(pos)}"'
                 + (f' quat="{_vec(quat)}"' if quat is not None else "") + ">"]
        body = bodies[name]
        mass = float(body.get("mass_kg", 1e-3))
        inertia = np.asarray(body.get("inertia_diag_kg_m2", [1e-6, 1e-6, 1e-6]), dtype=float)
        joint = joint_of_body.get(name)
        if joint is not None:
            axis = np.asarray(joint["axis_direction_cad"], dtype=float)
            axis = axis / max(float(np.linalg.norm(axis)), 1e-12)
            low, high = joint["range_rad"]
            lines.append(f'{pad}  <joint name="{joint["name"]}" type="hinge" pos="0 0 0" '
                         f'axis="{_vec(axis)}" range="{_fmt(low)} {_fmt(high)}" damping="0"/>')
        lines.append(f'{pad}  <inertial pos="0 0 0" mass="{_fmt(mass)}" '
                     f'diaginertia="{_vec(inertia)}"/>')
        if joint is not None:
            lines.append(f'{pad}  <geom name="joint_{name}" type="sphere" size="0.003" '
                         f'pos="0 0 0" rgba="0.85 0.25 0.15 1" contype="0" conaffinity="0"/>')
        proxy = body.get("collision_proxy", {})
        center = proxy.get("center_body_m", [0.0, 0.0, 0.0])
        half = proxy.get("half_extents_m", [0.01, 0.01, 0.01])
        lines.append(f'{pad}  <geom name="vis_{name}" type="box" pos="{_vec(center)}" '
                     f'size="{_vec(half)}" rgba="{_COLORS.get(name, "0.6 0.6 0.6 1")}" '
                     f'contype="0" conaffinity="0"/>')
        if name == "link4":
            tcp = np.asarray(manifest["tcp"]["T_link4_tcp"], dtype=float)[:3, 3]
            lines.append(f'{pad}  <site name="tip_tcp" pos="{_vec(tcp)}" size="0.004" '
                         f'rgba="0.9 0.2 0.2 1"/>')
            lines.append(f'{pad}  <geom name="tcp_marker" type="sphere" size="0.004" '
                         f'pos="{_vec(tcp)}" rgba="0.9 0.2 0.2 1" '
                         f'contype="0" conaffinity="0"/>')
        for child in children.get(name, []):
            child_body = bodies[child]
            pos_in_parent = child_body.get("pos_in_parent_m")
            if pos_in_parent is None:
                parent_origin = np.asarray(bodies[name].get("origin_cad_m", [0, 0, 0]),
                                           dtype=float)
                origin = np.asarray(child_body.get("origin_cad_m", [0, 0, 0]), dtype=float)
                pos_in_parent = (origin - parent_origin) / 1000.0
            lines.extend(body_xml(child, pos_in_parent, indent=indent + 2))
        lines.append(f"{pad}</body>")
        return lines

    camera = manifest.get("camera", {})
    camera_mj = camera.get("mujoco", {})
    camera_name = camera.get("name", "camera")
    camera_pos = camera_mj.get("pos", [0.32, -0.22, 0.21])
    camera_quat = camera_mj.get("quat", [0.696200949897, 0.546414356332,
                                         0.287430611569, 0.366222926767])
    ground_z = float(world_from_cad[2, 3]) - 1e-4

    lines = [
        '<mujoco model="finger_kinematics">',
        '  <compiler angle="radian" autolimits="true"/>',
        '  <option timestep="0.002" gravity="0 0 0" integrator="implicitfast"/>',
        "  <visual>",
        f'    <global offwidth="{int(width)}" offheight="{int(height)}"/>',
        "  </visual>",
        "  <worldbody>",
        f'    <geom name="ground" type="plane" size="0.8 0.8 0.05" '
        f'pos="0 0 {_fmt(ground_z)}" rgba="0.35 0.37 0.4 1" contype="0" conaffinity="0"/>',
        '    <light name="key_light" directional="true" pos="0.6 -0.5 0.9" '
        'dir="-0.55 0.45 -0.7" diffuse="0.9 0.9 0.9" specular="0.2 0.2 0.2"/>',
        f'    <camera name="{camera_name}" mode="fixed" pos="{_vec(camera_pos)}" '
        f'quat="{_vec(camera_quat)}" fovy="{_fmt(camera.get("fovy_deg", 38.0))}"/>',
    ]
    lines.extend(body_xml("base", world_from_cad[:3, 3], base_quat, indent=4))
    lines.extend(["  </worldbody>", "</mujoco>"])
    return "\n".join(lines) + "\n"
