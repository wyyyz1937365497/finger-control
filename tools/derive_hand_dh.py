#!/usr/bin/env python3
"""Derive standard DH parameters for the 4-joint finger from CAD geometry.

Input : formal extractor JSON (simulation/analysis/step_geometry.json):
        meta.input_sha256, leaves[] {name,label,placement_global_4x4,
        cylinders[]{face_index,axis_local,point_on_axis_local,axis_global,
        point_on_axis_global,radius}, planes[]{face_index,area_mm2,
        center_local_mm,normal_local,center_global_mm,normal_global}}.
Output: traceable DH JSON (DH rows, frames, geometric evidence, verification
        statistics). No MuJoCo/dynamics output, no motor mapping.

Conventions (fixed):
  * standard DH: A_i = Rz(theta_i) Tz(d_i) Tx(a_i) Rx(alpha_i);
    joint i rotates about z_{i-1} of frame F_{i-1}.
  * q = 0 is the CAD export pose, NOT an electrical zero.
  * units: mm / rad (deg only in human-readable annotation fields).
  * axis direction u_i = R_motor @ [1,0,0] (motor local +X); the line sign is
    arbitrary, positive q is defined about +u_i (still NOT motor electrical
    direction).
  * F4 origin is the TCP: geometric center of the terminal part's distal end
    face (a Part.Plane). This is a geometric reference point, NOT a physical
    fingertip contact / IMU mounting point.
  * a4/d4 of row 4 describe the TCP offset from joint-4 axis; they are NOT
    physical link lengths.

Roles (M1 flexion / M2 yaw / M3, M4 flexion) are geometric inferences from
the adjacent-axis angle pattern (90, 90, 0 deg), NOT user-confirmed facts.

Unknown and intentionally NOT fabricated: joint limits, electrical mapping
M1..M4 <-> driver channels, electrical zero, sign of motor torque vs +u_i,
mass/inertia/friction.

Usage:
  python3 tools/derive_hand_dh.py \
      --geometry simulation/analysis/step_geometry.json \
      --output data/hand_dh.json
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from datetime import datetime, timezone

import numpy as np

# ---------------------------------------------------------------- constants

# Confirmed root->tip CAD sequence of the four output-shaft motors (GEOMETRY
# ordering, not a statement about electrical channels or motor roles).
DEFAULT_MOTORS = "Part__Feature,Part__Feature003,Part__Feature012,Part__Feature018"
DEFAULT_TERMINAL = "Part__Feature011"

# Output-shaft signature of the GM1812 gearmotor family used in this CAD:
# cylindrical faces coaxial with the line through local (0, 29, 0) parallel to
# local X, radii 1.5 (threaded neck) / 2.0 (shaft body). This local offset is
# part of the part signature, not a derived result.
SHAFT_LOCAL_POINT = np.array([0.0, 29.0, 0.0])
SHAFT_RADII = (1.5, 2.0)

# FreeCAD-measured reference for the terminal distal end face (user-editable
# reference): Face41 (1-based) == face_index 40 (0-based in extractor), plane,
# area 234 mm^2, normal local ~ +Y, center local = TCP candidate.
TCP_FACE_REF = {
    "face_index_0based": 40,
    "area_mm2": 234.0,
    "center_local_mm": [18.5, 47.01249219725, -2.5],
    "normal_local": [0.0, 1.0, 0.0],
}

# Tolerances for the run-time numerical self-checks (raise on failure).
TOL_SHAFT_LINE = 1e-6      # mm, evidence face center to shaft line
TOL_PATTERN = 1e-4         # rad, adjacent-axis angle pattern 90/90/0
TOL_RECON = 1e-9           # DH decomposition reconstruction
TOL_AXIS_ANG = 1e-9        # rad, DH axis vs raw CAD axis
TOL_AXIS_DIST = 1e-6       # mm, skew-line distance DH axis vs raw axis
TOL_FK_MAT = 1e-9          # max |DH_FK - screw_PoE| matrix element
TOL_FK_POS = 1e-9          # mm
TOL_FK_ROT = 1e-6          # rad
TOL_JAC = 1e-4             # mm/rad, analytic screw Jacobian vs finite diff
FD_H = 1e-6                # finite-difference step

DEFAULT_SAMPLES = 200      # random FK/Jacobian poses (>= 100 required)
DEFAULT_SEED = 20261026


# ------------------------------------------------------------- SE(3) helpers

def unit(v: np.ndarray) -> np.ndarray:
    n = float(np.linalg.norm(v))
    if n < 1e-12:
        raise ValueError("zero-length vector")
    return np.asarray(v, dtype=float) / n


def T_of(R: np.ndarray, t: np.ndarray) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(t, dtype=float)
    return T


def invT(T: np.ndarray) -> np.ndarray:
    R, t = T[:3, :3], T[:3, 3]
    Ti = np.eye(4)
    Ti[:3, :3] = R.T
    Ti[:3, 3] = -R.T @ t
    return Ti


def dh_A(theta: float, d: float, a: float, alpha: float) -> np.ndarray:
    ct, st = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return np.array([
        [ct, -st * ca,  st * sa, a * ct],
        [st,  ct * ca, -ct * sa, a * st],
        [0.0,       sa,       ca,      d],
        [0.0,     0.0,      0.0,    1.0],
    ])


def dh_decompose(T: np.ndarray):
    """T must equal Rz(theta)Tz(d)Tx(a)Rx(alpha); returns (theta,d,a,alpha,err)."""
    theta = math.atan2(T[1, 0], T[0, 0])
    alpha = math.atan2(T[2, 1], T[2, 2])
    d = float(T[2, 3])
    a = float(T[0, 3]) * math.cos(theta) + float(T[1, 3]) * math.sin(theta)
    err = float(np.max(np.abs(dh_A(theta, d, a, alpha) - T)))
    return theta, d, a, alpha, err


def line_rot(p: np.ndarray, u: np.ndarray, ang: float) -> np.ndarray:
    """World-frame rotation by `ang` about the line (p, u): exp of screw."""
    u = unit(u)
    K = np.array([[0.0, -u[2], u[1]], [u[2], 0.0, -u[0]], [-u[1], u[0], 0.0]])
    R = np.eye(3) + math.sin(ang) * K + (1.0 - math.cos(ang)) * (K @ K)
    return T_of(R, p) @ T_of(np.eye(3), -p)


def common_perp(p1, u1, p2, u2):
    """Feet and length of the common perpendicular of two lines; None if parallel."""
    n = np.cross(u1, u2)
    s = float(np.linalg.norm(n))
    if s < 1e-9:
        return None
    t1 = float(np.dot(np.cross(u2, n), p2 - p1)) / s ** 2
    t2 = float(np.dot(np.cross(u1, n), p2 - p1)) / s ** 2
    f1, f2 = p1 + t1 * u1, p2 + t2 * u2
    return f1, f2, float(np.linalg.norm(f2 - f1))


def skew_dist(p1, u1, p2, u2) -> float:
    cp = common_perp(p1, u1, p2, u2)
    if cp is not None:
        return cp[2]
    return float(np.linalg.norm(np.cross(p2 - p1, u1)) / np.linalg.norm(u1))


def frame_from_xz(x: np.ndarray, z: np.ndarray, origin: np.ndarray) -> np.ndarray:
    x, z = unit(x), unit(z)
    if abs(float(np.dot(x, z))) > 1e-9:
        raise ValueError("frame x not perpendicular to z")
    T = np.eye(4)
    T[:3, 0] = x
    T[:3, 1] = np.cross(z, x)
    T[:3, 2] = z
    T[:3, 3] = np.asarray(origin, dtype=float)
    return T


def rot_angle(R: np.ndarray) -> float:
    """Numerically stable rotation angle of R (no acos quantization)."""
    c = (np.trace(R) - 1.0) / 2.0
    s = math.sqrt(max(0.0, (R[2, 1] - R[1, 2]) ** 2 +
                           (R[0, 2] - R[2, 0]) ** 2 +
                           (R[1, 0] - R[0, 1]) ** 2)) / 2.0
    return math.atan2(s, c)


def axis_angle(u: np.ndarray, v: np.ndarray) -> float:
    return math.atan2(float(np.linalg.norm(np.cross(u, v))), float(np.dot(u, v)))


# -------------------------------------------------------------- geometry I/O

def load_geometry(path: str) -> dict:
    with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)
    if "leaves" not in data:
        raise SystemExit(f"{path}: unrecognized schema, expected formal extractor JSON with 'leaves[]'")
    return data


def shaft_signature_faces(leaf: dict) -> list:
    """Cylindrical faces coaxial with the motor output-shaft line (local X
    through SHAFT_LOCAL_POINT, radii 1.5/2)."""
    out = []
    for c in leaf.get("cylinders", []):
        ax = np.asarray(c["axis_local"], dtype=float)
        pl = np.asarray(c["point_on_axis_local"], dtype=float)
        coaxial = abs(abs(ax[0]) - 1.0) < 1e-9 and abs(ax[1]) < 1e-9 and abs(ax[2]) < 1e-9
        d = float(np.linalg.norm(np.cross(pl - SHAFT_LOCAL_POINT, ax)))
        r_ok = min(abs(c["radius"] - r) for r in SHAFT_RADII) < 1e-6
        if coaxial and d < TOL_SHAFT_LINE and r_ok:
            out.append(c)
    return out


def motor_axis(leaf: dict):
    """World output-axis point T@[0,29,0,1] and direction R@[1,0,0]."""
    M = np.asarray(leaf["placement_global_4x4"], dtype=float)
    pt = (M @ np.array([*SHAFT_LOCAL_POINT, 1.0]))[:3]
    u = unit(M[:3, 0])
    return pt, u


def terminal_tcp(leaf: dict, tcp_local_override):
    """TCP world point. Default: geometric center of the terminal part's
    distal end face (plane, normal ~ local +Y, largest center y), cross-checked
    against FreeCAD-measured reference constants. Returns (tcp_world, evidence)."""
    M = np.asarray(leaf["placement_global_4x4"], dtype=float)
    if tcp_local_override is not None:
        tcp_local = np.asarray(tcp_local_override, dtype=float)
        tcp = M[:3, :3] @ tcp_local + M[:3, 3]
        return tcp, {
            "source": "user-supplied --tcp-local (no plane cross-check performed)",
            "tcp_local_mm": [float(x) for x in tcp_local],
        }
    cands = [p for p in leaf.get("planes", [])
             if abs(float(np.dot(unit(p["normal_local"]), np.array([0.0, 1.0, 0.0])))) > 1.0 - 1e-6]
    if not cands:
        raise SystemExit(f"{leaf['name']}: no plane face with local normal ~ +Y found for TCP")
    face = max(cands, key=lambda p: float(p["center_local_mm"][1]))
    center = np.asarray(face["center_local_mm"], dtype=float)
    dc = float(np.linalg.norm(center - np.asarray(TCP_FACE_REF["center_local_mm"])))
    da = abs(float(face["area_mm2"]) - TCP_FACE_REF["area_mm2"])
    if dc > 1e-6 or da > 0.5:
        raise SystemExit(
            f"{leaf['name']}: TCP end-face mismatch (selected face_index {face['face_index']}, "
            f"dcenter={dc:.3e} mm, darea={da:.3e} mm^2 vs FreeCAD reference)")
    tcp = M[:3, :3] @ center + M[:3, 3]
    ev = {
        "source": "terminal part plane face (extractor, verified vs FreeCAD reference)",
        "face_index_0based": int(face["face_index"]),
        "freecad_face_name": f"Face{int(face['face_index']) + 1}",
        "surface": "plane (distal end face); TCP = its geometric center, NOT IMU/fingertip point",
        "area_mm2": float(face["area_mm2"]),
        "center_local_mm": [float(x) for x in center],
        "normal_local": [float(x) for x in face["normal_local"]],
        "center_global_mm": [float(x) for x in face.get("center_global_mm", M[:3, :3] @ center + M[:3, 3])],
        "reference": TCP_FACE_REF,
    }
    return tcp, ev


# --------------------------------------------------------------- kinematics

class Model:
    def __init__(self, base, rows, frames, T4tool, P, U, T_tcp0):
        self.base = base            # CADworld_T_base = F0
        self.rows = rows            # list of dicts theta_offset,d,a,alpha
        self.frames = frames        # F0..F4
        self.T4tool = T4tool
        self.P, self.U = P, U       # world zero-pose screw axes (point, dir)
        self.T_tcp0 = T_tcp0        # TCP pose at q=0 (CAD pose)

    def fk_dh(self, q: np.ndarray) -> np.ndarray:
        T = self.base.copy()
        for i, r in enumerate(self.rows):
            T = T @ dh_A(r["theta_offset"] + q[i], r["d"], r["a"], r["alpha"])
        return T @ self.T4tool

    def fk_poe(self, q: np.ndarray) -> np.ndarray:
        """Independent check: world-frame product of exponentials about the
        raw CAD axes (no DH frames involved)."""
        T = np.eye(4)
        for i in range(4):
            T = T @ line_rot(self.P[i], self.U[i], q[i])
        return T @ self.T_tcp0

    def jac_poe(self, q: np.ndarray) -> np.ndarray:
        """Analytic world linear Jacobian of the TCP origin: screw-axis cross
        products with upstream motion applied."""
        J = np.zeros((3, 4))
        G = np.eye(4)
        pe = self.fk_poe(q)[:3, 3]
        for i in range(4):
            w = G[:3, :3] @ self.U[i]
            p = G[:3, 3] + G[:3, :3] @ self.P[i]
            J[:, i] = np.cross(w, pe - p)
            G = G @ line_rot(self.P[i], self.U[i], q[i])
        return J

    def jac_numeric(self, q: np.ndarray, h: float = FD_H) -> np.ndarray:
        J = np.zeros((3, 4))
        for i in range(4):
            qp, qm = q.copy(), q.copy()
            qp[i] += h
            qm[i] -= h
            J[:, i] = (self.fk_poe(qp)[:3, 3] - self.fk_poe(qm)[:3, 3]) / (2.0 * h)
        return J


# ---------------------------------------------------------------- pipeline

def build_model(data: dict, motor_names, terminal_name, tcp_local_override):
    leaves = {l["name"]: l for l in data["leaves"]}
    missing = [n for n in (*motor_names, terminal_name) if n not in leaves]
    if missing:
        raise SystemExit(f"parts not found in geometry: {missing}")

    # -- motors: output-shaft axes from placement + shaft-face evidence
    P, U, motors = [], [], []
    for k, name in enumerate(motor_names):
        leaf = leaves[name]
        faces = shaft_signature_faces(leaf)
        if not faces:
            raise SystemExit(f"{name}: no output-shaft signature faces found")
        pt, u = motor_axis(leaf)
        ev = []
        for c in faces:
            pg = np.asarray(c["point_on_axis_global"], dtype=float)
            dist = float(np.linalg.norm(np.cross(pg - pt, u)))
            if dist > TOL_SHAFT_LINE:
                raise SystemExit(f"{name}: shaft face {c['face_index']} not collinear ({dist:.3e} mm)")
            ev.append({
                "face_index_0based": int(c["face_index"]),
                "freecad_face_name": f"Face{int(c['face_index']) + 1}",
                "radius_mm": float(c["radius"]),
                "point_on_axis_local": [float(x) for x in c["point_on_axis_local"]],
                "point_on_axis_global": [float(x) for x in pg],
                "axis_global": [float(x) for x in c["axis_global"]],
                "line_dist_mm": dist,
            })
        P.append(pt)
        U.append(u)
        motors.append({"order": k, "name": name, "label": leaf.get("label", ""),
                       "shaft_point_world": pt, "shaft_dir_world": u, "faces": ev})

    # -- ordering cross-check: greedy chain from the shaft line nearest CAD origin
    def line_dist_to_origin(i):
        return float(np.linalg.norm(np.cross(P[i], U[i])))

    order = [int(np.argmin([line_dist_to_origin(i) for i in range(4)]))]
    while len(order) < 4:
        cur = P[order[-1]]
        order.append(min((j for j in range(4) if j not in order),
                         key=lambda j: float(np.linalg.norm(P[j] - cur))))
    ordering = {"confirmed_sequence": list(motor_names),
                "geometric_chain_order": [motor_names[j] for j in order],
                "match": order == list(range(4))}
    if not ordering["match"]:
        if tuple(motor_names) == tuple(DEFAULT_MOTORS.split(",")):
            raise SystemExit(f"geometric chain order {ordering['geometric_chain_order']} "
                             f"contradicts confirmed CAD sequence {motor_names}")
        ordering["note"] = ("mismatch with user-supplied --motors sequence; proceeding with "
                            "user sequence (recorded, not fatal)")

    # -- adjacent-axis angle pattern -> role inference
    angles = [axis_angle(U[i], U[i + 1]) for i in range(3)]
    if not (abs(angles[0] - math.pi / 2) < TOL_PATTERN and
            abs(angles[1] - math.pi / 2) < TOL_PATTERN and angles[2] < TOL_PATTERN):
        raise SystemExit(f"adjacent-axis angle pattern "
                         f"{[math.degrees(a) for a in angles]} deg is not 90/90/0; "
                         f"motor ordering or geometry unsupported")

    # -- frames
    f1a, f1b, _ = common_perp(P[0], U[0], P[1], U[1])
    x0 = f1b - f1a
    F0 = frame_from_xz(x0, U[0], f1a)                 # base, origin on axis 1
    F1 = frame_from_xz(x0, U[1], f1b)                 # origin on axis 2
    q2, q3, _ = common_perp(P[1], U[1], P[2], U[2])
    F2 = frame_from_xz(q3 - q2, U[2], q3)             # origin on axis 3
    d2 = float(np.dot(q2 - F1[:3, 3], U[1]))          # axial offset along axis 2
    if float(np.linalg.norm(np.cross(U[2], U[3]))) >= 1e-6:
        raise SystemExit("axes 3/4 not parallel; this script implements the "
                         "parallel-axis construction of this finger only")
    F3o = P[3] + float(np.dot(F2[:3, 3] - P[3], U[3])) * U[3]   # project onto axis 4
    F3 = frame_from_xz(F3o - F2[:3, 3], U[3], F3o)
    tcp, tcp_ev = terminal_tcp(leaves[terminal_name], tcp_local_override)
    v = tcp - F3[:3, 3]
    d4 = float(np.dot(v, U[3]))
    radial = v - d4 * U[3]
    if float(np.linalg.norm(radial)) < 1e-9:
        raise SystemExit("TCP lies on joint-4 axis; degenerate x4")
    F4 = frame_from_xz(radial, U[3], tcp)             # origin = TCP
    frames = [F0, F1, F2, F3, F4]

    # -- DH rows from consecutive frame pairs (generic extraction)
    rows, recon = [], []
    for i in range(4):
        theta, d, a, alpha, err = dh_decompose(invT(frames[i]) @ frames[i + 1])
        if err > TOL_RECON:
            raise SystemExit(f"DH row {i + 1} reconstruction error {err:.3e}")
        rows.append({"theta_offset": theta, "d": d, "a": a, "alpha": alpha})
        recon.append(err)

    # -- tool transform: pure rotation (F4 origin == TCP)
    MT = np.asarray(leaves[terminal_name]["placement_global_4x4"], dtype=float)
    T_tcp0 = T_of(MT[:3, :3], tcp)
    T4tool = invT(F4) @ T_tcp0
    if float(np.max(np.abs(T4tool[:3, 3]))) > 1e-9:
        raise SystemExit("T_4tool has nonzero translation; F4 origin must equal TCP")

    model = Model(F0, rows, frames, T4tool, P, U, T_tcp0)
    return model, motors, ordering, angles, tcp_ev, recon, leaves, terminal_name


def verify(model: Model, samples: int, seed: int) -> dict:
    # joint sign alignment between DH z-axes and raw axis directions
    sigmas = []
    for i in range(4):
        c = float(np.dot(model.frames[i][:3, 2], model.U[i]))
        if abs(abs(c) - 1.0) > 1e-9:
            raise SystemExit(f"joint {i + 1}: DH z-axis not parallel to raw axis")
        sigmas.append(int(np.sign(c)))

    # DH joint axes vs raw CAD axes at q = 0 (angle + skew-line distance)
    axis_checks = []
    for i in range(4):
        org, z = model.frames[i][:3, 3], model.frames[i][:3, 2]
        ae = axis_angle(z, model.U[i])
        ld = skew_dist(org, z, model.P[i], model.U[i])
        if ae > TOL_AXIS_ANG or ld > TOL_AXIS_DIST:
            raise SystemExit(f"joint {i + 1} axis mismatch: {ae:.3e} rad, {ld:.3e} mm")
        axis_checks.append({"joint": i + 1, "angle_err_rad": ae, "line_dist_mm": ld})

    rng = np.random.default_rng(seed)
    Q = rng.uniform(-math.pi, math.pi, size=(samples, 4))
    perr, rerr, jerr, merr = [], [], [], []
    for q in Q:
        Td, Tp = model.fk_dh(q), model.fk_poe(q)
        merr.append(float(np.max(np.abs(Td - Tp))))
        perr.append(float(np.linalg.norm(Td[:3, 3] - Tp[:3, 3])))
        rerr.append(rot_angle(Td[:3, :3] @ Tp[:3, :3].T))
        jerr.append(float(np.max(np.abs(model.jac_poe(q) - model.jac_numeric(q)))))
    stats = {
        "samples": samples, "seed": seed, "q_range_rad": [-math.pi, math.pi],
        "fk_screw_vs_dh": {
            "max_pos_err_mm": max(perr), "mean_pos_err_mm": sum(perr) / len(perr),
            "max_rot_err_rad": max(rerr), "max_matrix_abs": max(merr),
        },
        "jacobian": {"method": "analytic screw cross-product vs central finite difference",
                     "h": FD_H, "max_err_mm_per_rad": max(jerr),
                     "mean_err_mm_per_rad": sum(jerr) / len(jerr)},
    }
    if max(merr) > TOL_FK_MAT or max(perr) > TOL_FK_POS or max(rerr) > TOL_FK_ROT or max(jerr) > TOL_JAC:
        raise SystemExit(f"FK/Jacobian verification failed: {stats}")
    return {"joint_sign_dh_vs_raw": sigmas, "axis_checks": axis_checks, **stats}


# -------------------------------------------------------------------- main

def mat(T: np.ndarray) -> list:
    return [[float(x) for x in row] for row in T]


def main() -> None:
    ap = argparse.ArgumentParser(description="Derive 4-joint finger DH parameters from CAD geometry")
    ap.add_argument("--geometry", default="simulation/analysis/step_geometry.json",
                    help="formal extractor JSON (leaves/cylinders/planes schema)")
    ap.add_argument("--output", required=True, help="output DH JSON path")
    ap.add_argument("--motors", default=DEFAULT_MOTORS,
                    help="comma-separated motor part names, confirmed root->tip CAD sequence")
    ap.add_argument("--terminal", default=DEFAULT_TERMINAL,
                    help="terminal part name providing the tool frame")
    ap.add_argument("--tcp-local", default=None, metavar="X,Y,Z",
                    help="override TCP in terminal local coords (default: distal end-face plane center)")
    ap.add_argument("--samples", type=int, default=DEFAULT_SAMPLES)
    ap.add_argument("--seed", type=int, default=DEFAULT_SEED)
    args = ap.parse_args()
    if args.samples < 100:
        raise SystemExit("--samples must be >= 100")

    motor_names = [s.strip() for s in args.motors.split(",") if s.strip()]
    if len(motor_names) != 4:
        raise SystemExit("--motors must list exactly 4 part names")
    tcp_local_override = ([float(x) for x in args.tcp_local.split(",")]
                          if args.tcp_local else None)

    data = load_geometry(args.geometry)
    sha256 = hashlib.sha256(open(args.geometry, "rb").read()).hexdigest()

    (model, motors, ordering, angles, tcp_ev, recon,
     leaves, terminal_name) = build_model(data, motor_names, args.terminal, tcp_local_override)
    ver = verify(model, args.samples, args.seed)

    def row_out(i, note):
        r = model.rows[i]
        return {
            "joint": i + 1, "source_frames": f"(F{i}, F{i + 1})",
            "theta_offset_rad": r["theta_offset"], "d_mm": r["d"], "a_mm": r["a"],
            "alpha_rad": r["alpha"],
            "theta_offset_deg": math.degrees(r["theta_offset"]),
            "alpha_deg": math.degrees(r["alpha"]),
            "reconstruction_err": recon[i],
            "construction": note,
        }

    fr = {}
    fr_notes = [
        "base: origin = common-perpendicular foot on axis 1 (axes 1/2), z0 = axis 1, x0 = x1",
        "origin = common-perpendicular foot on axis 2, x1 = x0, z1 = axis 2",
        "origin = common-perpendicular foot on axis 3 (axes 2/3), x2 = that perpendicular",
        "axes 3/4 parallel: origin = projection of F2 origin onto axis 4, x3 = (F3.origin-F2.origin)/|.|, d3 = 0",
        "origin = TCP at CAD zero pose (distal end-face center), z4 = axis 4, x4 = radial direction",
    ]
    for i, F in enumerate(model.frames):
        fr[f"F{i}"] = {"matrix_4x4": mat(F), "note": fr_notes[i]}

    out = {
        "schema": "finger-dh-1",
        "generated_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "source": {
            "geometry_file": args.geometry,
            "geometry_sha256": sha256,
            "step_input_sha256": (data.get("meta") or {}).get("input_sha256"),
            "extractor_meta": data.get("meta"),
            "units": {"length": "mm", "angle": "rad"},
            "cad_pose": "all quantities at CAD export pose (q = 0), not electrical zero",
        },
        "conventions": {
            "dh": "standard: A_i = Rz(theta_i) Tz(d_i) Tx(a_i) Rx(alpha_i), joint i rotates about z_(i-1)",
            "q_zero": "CAD export pose; NOT electrical zero",
            "axis_direction": "u_i = R_motor @ [1,0,0] (motor local +X); line sign arbitrary; "
                              "positive q about +u_i; motor electrical direction UNKNOWN",
            "forward_kinematics": "T_world_tcp(q) = CADworld_T_base * A_1(q_1)..A_4(q_4) * T_4tool",
        },
        "cadworld_T_base": mat(model.base),
        "motors": [{
            "order": m["order"], "name": m["name"], "label": m["label"],
            "shaft_point_world": [float(x) for x in m["shaft_point_world"]],
            "shaft_dir_world": [float(x) for x in m["shaft_dir_world"]],
            "shaft_signature": "cylinder faces coaxial with local-X line through (0,29,0), r in {1.5,2}",
            "n_evidence_faces": len(m["faces"]),
            "evidence_faces": m["faces"],
        } for m in motors],
        "ordering_check": ordering,
        "adjacent_axis_angle_deg": [math.degrees(a) for a in angles],
        "joint_roles": {
            "J1": {"part": motor_names[0], "role": "屈伸 flexion (proximal)",
                   "source": "user-confirmed; consistent with CAD axes", "user_confirmed": True},
            "J2": {"part": motor_names[1], "role": "横摆 abduction",
                   "source": "user-confirmed; perpendicular to both neighboring flexion axes", "user_confirmed": True},
            "J3": {"part": motor_names[2], "role": "屈伸 flexion",
                   "source": "user-confirmed; consistent with CAD axes",
                   "user_confirmed": True},
            "J4": {"part": motor_names[3], "role": "屈伸 flexion (distal)",
                   "source": "user-confirmed; parallel to axis 3", "user_confirmed": True},
        },
        "dh": {
            "note": "theta_offset/d/a/alpha extracted from consecutive frames, matrix rebuilt and "
                    "compared (see reconstruction_err). Row-4 a/d are TCP offsets from joint-4 axis, "
                    "NOT physical link lengths; a4 ~= 0 would NOT mean zero last-segment length.",
            "rows": [
                row_out(0, "x0 = x1 = common perpendicular of axes 1/2; F0 origin on axis 1; theta1 = 0, d1 = 0"),
                row_out(1, "x2 = common perpendicular of axes 2/3; d2 = signed axial offset from F1 origin "
                           "to that perpendicular's foot on axis 2"),
                row_out(2, "axes 3/4 parallel: F3 origin = projection of F2 origin onto axis 4; d3 = 0, alpha3 = 0"),
                row_out(3, "F4 origin = TCP (end-face center); alpha4 = 0, d4 = axial TCP offset, "
                           "a4 = radial TCP offset from axis 4"),
            ],
        },
        "axes_world": [{"joint": i + 1,
                        "point": [float(x) for x in model.P[i]],
                        "direction": [float(x) for x in model.U[i]]} for i in range(4)],
        "frames": fr,
        "toolframe": {
            "T_4tool": mat(model.T4tool),
            "translation": "zero by construction (F4 origin == TCP); T_4tool is a fixed rotation",
            "tcp_world_at_q0": [float(x) for x in model.T_tcp0[:3, 3]],
            "world_pose_at_q0": mat(model.T_tcp0),
            "tcp_definition": tcp_ev,
            "note": "TCP is the geometric center of the terminal part's distal end face "
                    "(geometric reference); it is NOT a physical fingertip contact or IMU "
                    "mounting point",
        },
        "verification": ver,
        "limitations": [
            "joint limits: unknown (not present in CAD); not fabricated",
            "electrical mapping from geometric J1..J4 to serial channels M1..M4 is unknown; "
            "no driver/channel association is inferred from the CAD order",
            "rotation direction / torque sign vs +u_i: unknown (electrical)",
            "electrical zero and any home offset: unknown; q = 0 is the CAD export pose",
            "mass, inertia, friction: not derivable from this geometry JSON; not fabricated",
            "TCP is a geometric end-face reference, not a measured fingertip/IMU point",
        ],
    }
    with open(args.output, "w", encoding="utf-8") as f:
        json.dump(out, f, ensure_ascii=False, indent=2)

    print(f"DH rows (theta_offset_deg, d_mm, a_mm, alpha_deg):")
    for r in out["dh"]["rows"]:
        print(f"  J{r['joint']}: {r['theta_offset_deg']:+.9f}, {r['d_mm']:.9f}, "
              f"{r['a_mm']:.9f}, {r['alpha_deg']:+.9f}   (recon {r['reconstruction_err']:.1e})")
    fk = ver["fk_screw_vs_dh"]
    print(f"verify: FK screw-vs-DH max {fk['max_pos_err_mm']:.3e} mm / matrix {fk['max_matrix_abs']:.3e}; "
          f"jacobian max {ver['jacobian']['max_err_mm_per_rad']:.3e} mm/rad "
          f"({ver['samples']} samples, seed {ver['seed']})")
    print(f"written: {args.output}")


if __name__ == "__main__":
    main()
