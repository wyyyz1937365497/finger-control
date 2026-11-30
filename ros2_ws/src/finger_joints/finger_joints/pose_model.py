"""Joint identity contract read from the CAD manifest.

The pose controller only needs the names of the four actuated hinges and their
order.  Geometry, kinematics and dynamics stay out of this adapter: the manifest
``joints`` list is the single ordered source of those names.
"""
from __future__ import annotations

import json
from pathlib import Path

EXPECTED_JOINT_COUNT = 4

__all__ = ["EXPECTED_JOINT_COUNT", "load_joint_names"]


def load_joint_names(manifest_path):
    """Return the ordered hinge names from ``manifest["joints"]``.

    The manifest must list exactly four entries, each a mapping with a unique
    non-empty string ``name`` and ``type`` equal to ``"hinge"``.  Any violation
    raises ``ValueError`` naming the offending entry.
    """
    path = Path(manifest_path)
    manifest = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(manifest, dict):
        raise ValueError(f"{path}: manifest root must be a JSON object")

    joints = manifest.get("joints")
    if not isinstance(joints, list):
        raise ValueError(f"{path}: 'joints' must be a list")
    if len(joints) != EXPECTED_JOINT_COUNT:
        raise ValueError(
            f"{path}: expected exactly {EXPECTED_JOINT_COUNT} joints, "
            f"got {len(joints)}")

    names = []
    for index, joint in enumerate(joints):
        if not isinstance(joint, dict):
            raise ValueError(f"{path}: joints[{index}] must be an object")
        name = joint.get("name")
        if not isinstance(name, str) or not name.strip():
            raise ValueError(
                f"{path}: joints[{index}] needs a non-empty string 'name'")
        if joint.get("type") != "hinge":
            raise ValueError(
                f"{path}: joint {name!r} must have type 'hinge', "
                f"got {joint.get('type')!r}")
        if name in names:
            raise ValueError(f"{path}: duplicate joint name {name!r}")
        names.append(name)

    return tuple(names)
