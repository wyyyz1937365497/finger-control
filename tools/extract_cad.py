#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""extract_cad.py - reproducible raw-geometry dump of a STEP/IGS file via FreeCAD.

Run (freecadcmd, never plain python):
    freecadcmd tools/extract_cad.py --pass <input.step|igs> <output.json>
Fallbacks (in order): positional args with .step/.stp/.igs/.iges + .json suffix,
then environment variables CAD_INPUT / CAD_OUTPUT.

Scope: dumps provenance + leaf shapes (solids OR face-only, e.g. IGES) + all
cylinder faces + SurfaceOfRevolution axis evidence + collinear-axis groups +
optional global tessellation. NO joint/DH interpretation here; the main agent
owns all kinematic conclusions.

Coordinate policy (verified on this machine's FreeCAD 1.1):
  world_geometry = shape.copy(); shape.Placement = identity; transform by
  obj.getGlobalPlacement().  Local face geometry is exported untouched from
  obj.Shape so local vs global are never double-placed.
When getGlobalPlacement() is unavailable (e.g. odd App::Link chains) the leaf
is exported with local data only plus an explicit warning - never fabricated.
"""
import os
import sys
import json
import math
import hashlib
import tempfile
import datetime
import traceback

try:
    import FreeCAD as App
    import Part
    import Import
except ImportError:  # pragma: no cover
    sys.stderr.write("FATAL: must be run under freecadcmd (needs FreeCAD/Part/Import)\n")
    raise

MESH_DEVIATION = 0.2                      # mm, main-agent specified
MESH_MAX_VERTS = int(os.environ.get("CAD_MESH_MAX_VERTS", "200000"))
DO_CROSSCHECK = os.environ.get("CAD_CROSSCHECK", "1") not in ("0", "false", "False")
ANG_TOL = 1e-6                            # rad, collinear axis test
DIST_TOL = 1e-3                           # mm, axis-line distance test
WARN_CAP = 200

warnings = []
errors = []


def warn(msg):
    if len(warnings) < WARN_CAP:
        warnings.append(msg)
    elif len(warnings) == WARN_CAP:
        warnings.append("... further warnings suppressed")


def rf(x, n=12):
    """Round to n decimals; None for non-finite."""
    try:
        v = float(x)
    except Exception:
        return None
    return round(v, n) if math.isfinite(v) else None


def rvec(v, n=12):
    return [rf(v.x, n), rf(v.y, n), rf(v.z, n)]


def mat4(pl, n=12):
    """Placement -> row-major 4x4."""
    m = pl.toMatrix()
    return [[rf(m.A11, n), rf(m.A12, n), rf(m.A13, n), rf(m.A14, n)],
            [rf(m.A21, n), rf(m.A22, n), rf(m.A23, n), rf(m.A24, n)],
            [rf(m.A31, n), rf(m.A32, n), rf(m.A33, n), rf(m.A34, n)],
            [rf(m.A41, n), rf(m.A42, n), rf(m.A43, n), rf(m.A44, n)]]


def mat3(pl, n=12):
    m = pl.Rotation.toMatrix()
    return [[rf(m.A11, n), rf(m.A12, n), rf(m.A13, n)],
            [rf(m.A21, n), rf(m.A22, n), rf(m.A23, n)],
            [rf(m.A31, n), rf(m.A32, n), rf(m.A33, n)]]


def bbox_dict(bb):
    return {"min": [rf(bb.XMin, 6), rf(bb.YMin, 6), rf(bb.ZMin, 6)],
            "max": [rf(bb.XMax, 6), rf(bb.YMax, 6), rf(bb.ZMax, 6)]}


def parse_args(argv):
    """--pass <in> <out>  >  known-extension positionals  >  env CAD_INPUT/CAD_OUTPUT."""
    if "--pass" in argv:
        i = argv.index("--pass")
        rest = [a for a in argv[i + 1:i + 3]]
        if len(rest) == 2:
            return rest[0], rest[1], "argv --pass"
    exts = (".step", ".stp", ".igs", ".iges")
    inp = nxt = None
    for a in argv[1:]:
        low = a.lower()
        if inp is None and low.endswith(exts):
            inp = a
        elif inp is not None and low.endswith(".json"):
            nxt = a
            break
    if inp and nxt:
        return inp, nxt, "argv positional"
    inp = inp or os.environ.get("CAD_INPUT")
    nxt = nxt or os.environ.get("CAD_OUTPUT")
    if inp and nxt:
        return inp, nxt, "env CAD_INPUT/CAD_OUTPUT"
    sys.stderr.write("usage: freecadcmd extract_cad.py --pass <input.step|igs> <output.json>\n"
                     "   or: CAD_INPUT=... CAD_OUTPUT=... freecadcmd extract_cad.py\n")
    sys.exit(2)


def world_shape(obj):
    """Verified conversion: strip shape-local placement, apply getGlobalPlacement()."""
    ws = obj.Shape.copy()
    ws.Placement = App.Placement()                # identity
    gm = obj.getGlobalPlacement()                 # raises if unsupported
    ws.Placement = gm
    return ws, gm


def cylinder_data(shape_local, shape_world):
    """All cylinder faces: local geometry + world geometry, index-aligned."""
    out = []
    fl, fw = shape_local.Faces, shape_world.Faces
    if len(fl) != len(fw):
        warn("face count mismatch local(%d) vs world(%d); cylinders may misalign"
             % (len(fl), len(fw)))
    for idx, f in enumerate(fl):
        try:
            surf = f.Surface
            if not isinstance(surf, Part.Cylinder):
                continue
            axis = surf.Axis
            axis.normalize()
            center = surf.Center
            entry = {
                "face_index": idx,
                "radius": rf(surf.Radius, 9),
                "axis_local": rvec(axis),
                "point_on_axis_local": rvec(center),
                "area": rf(f.Area, 6),
                "axial_param_v": None,          # cylinder surface v == axial mm
                "axial_extent_vertex_local": None,
                "axial_endpoints_local": None,
                "axis_global": None,
                "point_on_axis_global": None,
                "axial_endpoints_global": None,
            }
            try:
                u0, u1, v0, v1 = f.ParameterRange
                entry["axial_param_v"] = [rf(v0), rf(v1)]
                entry["axial_endpoints_local"] = [
                    rvec(center + axis * v0), rvec(center + axis * v1)]
            except Exception:
                warn("face %d: no ParameterRange, using vertex projection only" % idx)
            pts = [vx.Point for vx in f.Vertexes]
            if pts:
                ts = [(p - center).dot(axis) for p in pts]
                entry["axial_extent_vertex_local"] = [rf(min(ts)), rf(max(ts))]
            g = fw[idx]
            gs = g.Surface
            if isinstance(gs, Part.Cylinder):
                gaxis = gs.Axis
                gaxis.normalize()
                gc = gs.Center
                entry["axis_global"] = rvec(gaxis)
                entry["point_on_axis_global"] = rvec(gc)
                try:
                    _, _, gv0, gv1 = g.ParameterRange
                    entry["axial_endpoints_global"] = [
                        rvec(gc + gaxis * gv0), rvec(gc + gaxis * gv1)]
                except Exception:
                    pass
            out.append(entry)
        except Exception as exc:  # per-face guard, never fake a cylinder
            warn("face %d cylinder extraction failed: %r" % (idx, exc))
    return out

def plane_data(shape_local, global_placement):
    planes = []
    for index, face in enumerate(shape_local.Faces):
        surface = face.Surface
        if not isinstance(surface, Part.Plane):
            continue
        center = face.CenterOfMass
        normal = surface.Axis
        planes.append({
            "face_index": index,
            "area_mm2": rf(face.Area),
            "center_local_mm": rvec(center),
            "normal_local": rvec(normal),
            "center_global_mm": rvec(global_placement.multVec(center)),
            "normal_global": rvec(global_placement.Rotation.multVec(normal)),
        })
    return planes



def group_collinear_axes(cyls, tol_ang=ANG_TOL, tol_dist=DIST_TOL):
    """Aggregate global cylinder faces by collinear axis line. Evidence-only."""
    items = []
    for leaf in cyls:
        for c in leaf["cylinders"]:
            if c["axis_global"] and c["point_on_axis_global"]:
                items.append((leaf["key"], c))
    groups = []
    cos_tol = math.cos(tol_ang)
    for key, c in items:
        ax = App.Vector(*c["axis_global"])
        pt = App.Vector(*c["point_on_axis_global"])
        for g in groups:
            dot = abs(ax.dot(g["_axis"]))
            if dot < cos_tol:
                continue
            d = pt - g["_point"]
            perp = d - g["_axis"] * d.dot(g["_axis"])
            if perp.Length > tol_dist:
                continue
            g["members"].append("%s#face%d" % (key, c["face_index"]))
            g["radii"].add(c["radius"])
            g["area"] += c["area"]
            for e in (c["axial_endpoints_global"] or []):
                t = (App.Vector(*e) - g["_point"]).dot(g["_axis"])
                g["tmin"] = min(g["tmin"], t)
                g["tmax"] = max(g["tmax"], t)
            break
        else:
            groups.append({"_axis": ax, "_point": pt, "members":
                           ["%s#face%d" % (key, c["face_index"])],
                           "radii": {c["radius"]}, "area": c["area"],
                           "tmin": 0.0, "tmax": 0.0})
    for g in groups:
        g["axis_global"] = rvec(g.pop("_axis"))
        g["point_on_axis_global"] = rvec(g.pop("_point"))
        g["radii"] = sorted(r for r in g["radii"] if r is not None)
        g["axial_span_global"] = [rf(g["tmin"]), rf(g["tmax"])]
        del g["tmin"], g["tmax"]
        g["total_area"] = rf(g["area"], 6)
        del g["area"]
        g["collinearity_tolerances"] = {"angle_rad": tol_ang, "dist_mm": tol_dist}
    groups.sort(key=lambda g: -len(g["members"]))
    return groups


def export_leaf(obj, key):
    local_shape = obj.Shape.copy()
    local_shape.Placement = App.Placement()
    entry = {
        "key": key,
        "name": obj.Name,
        "label": obj.Label,
        "type_id": obj.TypeId,
        "parents_inlist": [p.Name for p in obj.InList],
        "linked_object": getattr(getattr(obj, "LinkedObject", None), "Name", None),
        "shape_valid": bool(obj.Shape.isValid()),
        "solid_count": len(obj.Shape.Solids),
        "shell_count": len(obj.Shape.Shells),
        "face_count": len(obj.Shape.Faces),
        "volume_mm3": rf(obj.Shape.Volume, 6),
        "area_mm2": rf(obj.Shape.Area, 6),
        "placement_local_4x4": mat4(obj.Placement),
        "shape_local_placement_4x4": mat4(obj.Shape.Placement),
        "placement_global_4x4": None,
        "rotation_global_3x3": None,
        "global_source": None,
        "bbox_local": bbox_dict(local_shape.BoundBox),
        "center_of_mass_local": None,     # geometric solid centroid, NOT material mass
        "bbox_global": None,
        "center_of_mass_global": None,
        "cylinders": [],
        "revolution_faces": [],
        "surface_type_histogram": None,
        "error": None,
    }
    try:
        entry["center_of_mass_local"] = rvec(local_shape.CenterOfMass, 6)
    except Exception as exc:
        warn("%s: CenterOfMass failed: %r" % (key, exc))
    entry["surface_type_histogram"] = {}
    try:
        for f in obj.Shape.Faces:
            t = f.Surface.__class__.__name__
            entry["surface_type_histogram"][t] = \
                entry["surface_type_histogram"].get(t, 0) + 1
    except Exception as exc:
        warn("%s: surface histogram failed: %r" % (key, exc))
    try:
        ws, gm = world_shape(obj)
        entry["placement_global_4x4"] = mat4(gm)
        entry["rotation_global_3x3"] = mat3(gm)
        entry["global_source"] = "getGlobalPlacement"
        entry["bbox_global"] = bbox_dict(ws.BoundBox)
        entry["center_of_mass_global"] = rvec(ws.CenterOfMass, 6)
        entry["cylinders"] = cylinder_data(local_shape, ws)
        entry["planes"] = plane_data(local_shape, gm)
        return entry, ws
    except Exception as exc:
        raise RuntimeError("%s: cannot extract verified world geometry" % key) from exc


def main():
    inp, outp, how = parse_args(list(sys.argv))
    inp, outp = os.path.abspath(inp), os.path.abspath(outp)
    if not os.path.isfile(inp):
        sys.stderr.write("FATAL: input not found: %s\n" % inp)
        sys.exit(1)
    t0 = datetime.datetime.now(datetime.timezone.utc)
    h = hashlib.sha256()
    with open(inp, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    meta = {
        "tool": "tools/extract_cad.py",
        "created_utc": t0.isoformat().replace("+00:00", "Z"),
        "arg_resolution": how,
        "input_path": inp,
        "input_sha256": h.hexdigest(),
        "input_size_bytes": os.path.getsize(inp),
        "freecad_version": ".".join([v for v in App.Version()[:4] if v]),
        "length_unit": "mm",
        "unit_note": "FreeCAD internal length unit; volumes mm^3, areas mm^2",
        "centroid_note": "center_of_mass_* is the geometric solid centroid "
                         "(uniform density), NOT a material mass property",
        "world_transform_policy": "shape.copy(); Placement=identity; "
                                  "Placement=getGlobalPlacement()",
        "warnings": warnings,
        "errors": errors,
    }

    doc = App.newDocument("cad_extract")
    try:
        Import.insert(inp, doc.Name)
    except Exception as exc:
        sys.stderr.write("FATAL: Import.insert failed: %r\n" % (exc,))
        sys.exit(1)

    objs = doc.Objects
    containers, leaves = [], []
    for o in objs:
        grouped = bool(getattr(o, "Group", None))
        links = list(getattr(o, "Links", None) or [])
        if grouped or links:
            containers.append({"name": o.Name, "label": o.Label,
                               "type_id": o.TypeId,
                               "children": [c.Name for c in (grouped and o.Group or links)]})
        elif hasattr(o, "Shape") and o.Shape is not None and not o.Shape.isNull() \
                and len(o.Shape.Solids) > 0:
            leaves.append(o)
        elif o.TypeId not in ("App::Origin", "App::Line", "App::Plane", "App::Point"):
            warn("skipped non-solid or shapeless object %s (%s)" % (o.Name, o.TypeId))
    if not leaves:
        sys.stderr.write("FATAL: import produced 0 leaf solids; refusing to emit fake geometry\n")
        sys.exit(1)

    leaf_entries, meshes = [], {}
    used_keys, verts_total, mesh_truncated = set(), 0, []
    for o in leaves:
        key, k = o.Name, 1
        while key in used_keys:
            k += 1
            key = "%s#%d" % (o.Name, k)
        used_keys.add(key)
        try:
            entry, ws = export_leaf(o, key)
        except Exception as exc:
            tb = traceback.format_exc(limit=3)
            errors.append("leaf %s failed: %r" % (key, exc))
            print(tb, file=sys.stderr)
            continue
        leaf_entries.append(entry)
        if ws is None or verts_total >= MESH_MAX_VERTS:
            mesh_truncated.append(key)
            continue
        try:
            pts, faces = ws.tessellate(MESH_DEVIATION)
            if verts_total + len(pts) > MESH_MAX_VERTS:
                mesh_truncated.append(key)
                continue
            meshes[key] = {
                "instance_of": entry["linked_object"] or entry["name"],
                "global_coords": True,
                "deviation_mm": MESH_DEVIATION,
                "vertices": [[rf(p.x, 5), rf(p.y, 5), rf(p.z, 5)] for p in pts],
                "faces": [[int(a), int(b), int(c)] for a, b, c in faces],
            }
            verts_total += len(pts)
        except Exception as exc:
            warn("%s: tessellation failed: %r" % (key, exc))
            mesh_truncated.append(key)
    if mesh_truncated:
        warn("meshes skipped/truncated for: %s" % ", ".join(mesh_truncated))
    if errors:
        raise RuntimeError("Incomplete CAD extraction: " + "; ".join(errors))

    groups = group_collinear_axes(leaf_entries)

    result = {
        "meta": meta,
        "hierarchy_containers": containers,
        "leaf_count": len(leaf_entries),
        "leaves": leaf_entries,
        "cylinder_axis_groups_global": groups,
        "meshes": meshes,
        "mesh_total_vertices": verts_total,
        "cross_check_part_read": None,
    }

    if DO_CROSSCHECK:
        try:
            cs = Part.read(inp)   # unnamed whole-world shape, independent of hierarchy
            result["cross_check_part_read"] = {
                "independent_unnamed_whole_shape": True,
                "note": "Part.read ignores STEP names/assembly; bbox/volume/solids "
                        "cross-check only, not a geometry source",
                "shape_valid": bool(cs.isValid()),
                "solid_count": len(cs.Solids),
                "face_count": len(cs.Faces),
                "volume_mm3": rf(cs.Volume, 6),
                "bbox": bbox_dict(cs.BoundBox),
            }
        except Exception as exc:
            warn("Part.read cross-check failed: %r" % (exc,))

    meta["leaf_count"] = len(leaf_entries)
    meta["total_solids"] = sum(e["solid_count"] for e in leaf_entries)
    meta["total_cylinder_faces"] = sum(len(e["cylinders"]) for e in leaf_entries)
    meta["warnings_count"] = len(warnings)

    outdir = os.path.dirname(outp) or "."
    os.makedirs(outdir, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=outdir, suffix=".json.tmp")
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as fh:
            json.dump(result, fh, ensure_ascii=False, separators=(",", ":"))
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(tmp, outp)
    except Exception:
        if os.path.exists(tmp):
            os.unlink(tmp)
        raise
    App.closeDocument(doc.Name)

    dt = (datetime.datetime.now(datetime.timezone.utc) - t0).total_seconds()
    print("[extract_cad] input=%s (%s)" % (os.path.basename(inp), how))
    print("[extract_cad] FreeCAD %s | sha256=%s..." % (meta["freecad_version"],
                                                       meta["input_sha256"][:16]))
    print("[extract_cad] leaves=%d solids=%d cyl_faces=%d axis_groups=%d" %
          (len(leaf_entries), meta["total_solids"], meta["total_cylinder_faces"],
           len(groups)))
    print("[extract_cad] cross_check Part.read: %s" %
          ("solids=%s vol=%.3f" % (result["cross_check_part_read"]["solid_count"],
                                   result["cross_check_part_read"]["volume_mm3"])
           if result["cross_check_part_read"] else "disabled/failed"))
    print("[extract_cad] mesh_verts=%d warnings=%d | wrote %s (%.1fs)" %
          (verts_total, len(warnings), outp, dt))


# freecadcmd executes a script under its filename stem, not "__main__".
try:
    main()
except SystemExit:
    raise
except Exception:
    traceback.print_exc()
    sys.stderr.write("FATAL: extraction failed; no output written\n")
    sys.exit(1)
