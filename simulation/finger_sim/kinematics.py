"""Pinocchio-backed kinematics: the single runtime FK/Jacobian implementation.

Loads the URDF emitted by ``finger_sim.model`` (kinematics only; meshes are
never parsed) and exposes world-frame poses and Jacobians keyed by the
manifest joint order J1..J4.  Every pose and every Jacobian comes from the
standard Pinocchio algorithms (``forwardKinematics`` /
``computeJointJacobians`` / ``getFrameJacobian``); there is deliberately no
hand-written POE/DH/rotation-chain code and no fallback path.

Contract notes:
  * ``manifest["urdf_path"]`` is an absolute path; the URDF carries a fixed
    world->base joint holding the CAD-to-world transform, so all outputs are
    already in world frame and agree with the MuJoCo scene.
  * Manifest joint order is mapped onto the Pinocchio q/v columns explicitly;
    URDF traversal order is never assumed.
  * Each instance owns its mutable ``Model``/``Data``; results are cached per
    instance while ``q`` stays equal (single-entry cache).  No global cache.
  * Mismatched URDF joints/frames fail fast with explicit errors and no
    alias guessing.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any, Dict, List

import numpy as np
import pinocchio as pin

__all__ = ["Kinematics"]

_TCP_FRAME_NAME = "tip_tcp"  # optional URDF operational frame for the TCP


def _require(mapping: Any, key: str, context: str) -> Any:
    if not isinstance(mapping, dict) or key not in mapping:
        raise KeyError(f"manifest is missing '{key}' ({context}); model/manifest "
                       "contract violated")
    return mapping[key]


class Kinematics:
    """World-frame FK and Jacobians for one built finger manifest.

    Parameters
    ----------
    manifest:
        Model-builder manifest with ``urdf_path``, ``joints`` (ordered
        J1..J4, each with a ``name`` matching its URDF joint), ``bodies``
        (URDF link frames, e.g. ``base``/``link1..link4``) and
        ``tcp``/``T_link4_tcp``.
    """

    def __init__(self, manifest: Dict[str, Any]):
        urdf_path = Path(str(_require(manifest, "urdf_path", "kinematics")))
        if not urdf_path.is_file():
            raise FileNotFoundError(f"URDF not found: {urdf_path}")
        self._model = pin.buildModelFromXML(urdf_path.read_text(encoding="utf-8"))
        self._data = self._model.createData()

        joints = _require(manifest, "joints", "kinematics")
        if not isinstance(joints, list) or not joints:
            raise KeyError("manifest['joints'] must be a non-empty list")

        # Manifest joint order -> Pinocchio q/v columns.  The URDF traversal
        # order is whatever the builder emitted; never assume it matches.
        # Both standard encodings are handled: bounded revolute stores theta
        # (nq=1), continuous revolute stores (cos, sin) (nq=2).
        q_cols: List[List[int]] = []
        v_cols: List[int] = []
        seen_names: set = set()
        manifest_jids = set()
        for i, joint in enumerate(joints):
            name = str(_require(joint, "name", f"joints[{i}]"))
            if name in seen_names:
                raise ValueError(f"duplicate manifest joint {name!r}")
            seen_names.add(name)
            if not self._model.existJointName(name):
                raise ValueError(
                    f"manifest joint {name!r} (joints[{i}]) has no URDF joint; "
                    f"URDF joints: {[str(n) for n in self._model.names]}")
            jid = self._model.getJointId(name)
            jmodel = self._model.joints[jid]
            short = jmodel.shortname()
            if int(jmodel.nv) != 1 or not short.startswith("JointModelR"):
                raise ValueError(
                    f"URDF joint {name!r} must be 1-dof revolute for the "
                    f"manifest contract, got nq={jmodel.nq} nv={jmodel.nv} "
                    f"({short})")
            nq = int(jmodel.nq)
            if nq == 1:
                cols = [int(jmodel.idx_q)]
            elif nq == 2:
                cols = [int(jmodel.idx_q), int(jmodel.idx_q) + 1]
            else:
                raise ValueError(
                    f"URDF joint {name!r} has unsupported revolute encoding "
                    f"nq={nq} ({short})")
            manifest_jids.add(jid)
            q_cols.append(cols)
            v_cols.append(int(jmodel.idx_v))
        extra = [str(n) for jid, n in enumerate(self._model.names)
                 if jid > 0 and jid not in manifest_jids
                 and self._model.joints[jid].nv > 0]
        if extra:
            raise ValueError(f"URDF has actuated joints missing from the "
                             f"manifest: {extra}")
        self._q_cols = q_cols
        self._v_cols = v_cols
        self._n = len(joints)

        bodies = _require(manifest, "bodies", "kinematics")
        if not isinstance(bodies, dict) or not bodies:
            raise KeyError("manifest['bodies'] must be a non-empty dict")
        by_name: Dict[str, List[int]] = {}
        for fid, frame in enumerate(self._model.frames):
            by_name.setdefault(str(frame.name), []).append(fid)
        self._frame_ids: Dict[str, int] = {}
        for body in bodies:
            name = str(body)
            cands = by_name.get(name)
            if not cands:
                raise ValueError(f"manifest body {name!r} has no URDF frame; "
                                 f"URDF frames: {sorted(by_name)}")
            body_frames = [f for f in cands
                           if self._model.frames[f].type == pin.FrameType.BODY]
            self._frame_ids[name] = body_frames[0] if body_frames else cands[0]

        # TCP: prefer an explicit URDF operational frame, else attach the
        # manifest T_link4_tcp to link4 as a standard OP_FRAME.
        tip = by_name.get(_TCP_FRAME_NAME)
        if tip:
            self._tcp_frame_id = tip[0]
        else:
            tcp_T = np.asarray(_require(_require(manifest, "tcp", "kinematics"),
                                        "T_link4_tcp", "tcp"),
                               dtype=float).reshape(4, 4)
            if "link4" not in self._frame_ids:
                raise KeyError("manifest['bodies'] lacks 'link4'; required to "
                               "attach the TCP frame")
            link4 = self._model.frames[self._frame_ids["link4"]]
            placement = link4.placement * pin.SE3(tcp_T[:3, :3], tcp_T[:3, 3])
            self._tcp_frame_id = self._model.addFrame(
                pin.Frame("tcp", link4.parentJoint, link4.parentFrame,
                          placement, pin.FrameType.OP_FRAME))

        # Per-instance cache: FK valid for _q_cache, Jacobians additionally
        # guarded by _jac_dirty.  Recomputed whenever q changes.
        self._q_cache: Any = None
        self._q_pin: Any = None
        self._jac_dirty = True

    # ------------------------------------------------------------------
    # public API (world frame throughout)
    # ------------------------------------------------------------------
    def body_pose(self, q_rad, body: str) -> np.ndarray:
        """World-from-body 4x4 pose at manifest-ordered ``q_rad``."""
        self._update(q_rad)
        return self._frame_pose(self._body_frame_id(body))

    def angular_jacobian(self, q_rad, body: str) -> np.ndarray:
        """World-aligned angular velocity Jacobian, 3xN in manifest order."""
        self._update(q_rad)
        return self._frame_jacobian(self._body_frame_id(body))[3:]

    def tcp_pose(self, q_rad) -> np.ndarray:
        """World-from-TCP 4x4 pose (``link4`` frame composed with the TCP)."""
        self._update(q_rad)
        return self._frame_pose(self._tcp_frame_id)

    def tcp_jacobian(self, q_rad) -> np.ndarray:
        """World-aligned linear TCP velocity Jacobian, 3xN in manifest order."""
        self._update(q_rad)
        return self._frame_jacobian(self._tcp_frame_id)[:3]

    # ------------------------------------------------------------------
    # internals
    # ------------------------------------------------------------------
    def _update(self, q_rad) -> None:
        q = np.asarray(q_rad, dtype=float).reshape(-1)
        if q.size != self._n:
            raise ValueError(f"expected {self._n} joint angles in manifest "
                             f"order J1..J{self._n}, got {q.size}")
        if self._q_cache is not None and np.array_equal(self._q_cache, q):
            return
        q_pin = np.zeros(self._model.nq)
        for theta, cols in zip(q, self._q_cols):
            if len(cols) == 1:
                q_pin[cols[0]] = theta
            else:  # continuous revolute: q stores (cos theta, sin theta)
                q_pin[cols] = (np.cos(theta), np.sin(theta))
        pin.forwardKinematics(self._model, self._data, q_pin)
        pin.updateFramePlacements(self._model, self._data)
        self._q_pin = q_pin
        self._q_cache = q.copy()
        self._jac_dirty = True

    def _ensure_jacobians(self) -> None:
        if self._jac_dirty:
            pin.computeJointJacobians(self._model, self._data, self._q_pin)
            self._jac_dirty = False

    def _frame_jacobian(self, fid: int) -> np.ndarray:
        self._ensure_jacobians()
        jac = pin.getFrameJacobian(self._model, self._data, fid,
                                   pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)
        return np.array(jac[:, self._v_cols], dtype=float)

    def _frame_pose(self, fid: int) -> np.ndarray:
        return np.array(self._data.oMf[fid].homogeneous, dtype=float)

    def _body_frame_id(self, body: str) -> int:
        fid = self._frame_ids.get(str(body))
        if fid is None:
            raise KeyError(f"unknown body {body!r}; manifest bodies: "
                           f"{sorted(self._frame_ids)}")
        return fid
