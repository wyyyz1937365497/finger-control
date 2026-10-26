"""Run with freecadcmd; independently compare IGS revolution axes with STEP."""
import hashlib
import json
import os
import sys
import tempfile
from pathlib import Path

import FreeCAD as App
import Part


def main():
    geometry_path = Path(os.environ["CAD_STEP_GEOMETRY"])
    iges_path = Path(os.environ["CAD_IGES"])
    output_path = Path(os.environ["CAD_OUTPUT"])
    geometry = json.loads(geometry_path.read_text(encoding="utf-8"))
    if geometry["meta"]["errors"]:
        raise ValueError("STEP geometry contains extraction errors")
    step_path = Path(geometry["meta"]["input_path"])
    if hashlib.sha256(step_path.read_bytes()).hexdigest() != geometry["meta"]["input_sha256"]:
        raise ValueError("STEP geometry is stale: source hash mismatch")
    axes = []
    for leaf in geometry["leaves"]:
        if not leaf["label"].startswith("GM1812-"):
            continue
        matrix = App.Matrix(*[v for row in leaf["placement_global_4x4"] for v in row])
        placement = App.Placement(matrix)
        axes.append({"object_name": leaf["name"], "label": leaf["label"],
                     "point": placement.multVec(App.Vector(0, 29, 0)),
                     "direction": placement.Rotation.multVec(App.Vector(1, 0, 0)),
                     "evidence": []})
    if len(axes) != 4:
        raise ValueError("Expected exactly four motor instances")
    iges = Part.read(str(iges_path.resolve()))
    for index, face in enumerate(iges.Faces):
        surface = face.Surface
        if isinstance(surface, Part.Cylinder):
            center, direction = surface.Center, surface.Axis
        elif type(surface).__name__ == "SurfaceOfRevolution":
            center, direction = surface.Location, surface.Direction
        else:
            continue
        for axis in axes:
            angular = direction.cross(axis["direction"]).Length
            distance = (center - axis["point"]).cross(axis["direction"]).Length
            if angular < 1e-7 and distance < 1e-5:
                axis["evidence"].append({"face_index_0based": index,
                                         "surface_type": type(surface).__name__,
                                         "line_distance_mm": distance,
                                         "direction_cross_norm": angular})
    for axis in axes:
        if not axis["evidence"]:
            raise ValueError("IGS has no matching axis for " + axis["label"])
    step = Part.read(str(step_path))
    result = {"units": "mm", "step_sha256": geometry["meta"]["input_sha256"],
              "iges_sha256": hashlib.sha256(iges_path.read_bytes()).hexdigest(),
              "iges_face_count": len(iges.Faces), "iges_solid_count": len(iges.Solids),
              "step_area_mm2": step.Area, "iges_area_mm2": iges.Area,
              "relative_area_difference": abs(iges.Area - step.Area) / step.Area,
              "joint_axes": [{"object_name": a["object_name"], "label": a["label"],
                              "point_world_mm": list(a["point"]),
                              "direction_world": list(a["direction"]),
                              "iges_evidence": a["evidence"]} for a in axes]}
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=output_path.parent,
                                     suffix=".tmp", delete=False) as stream:
        json.dump(result, stream, ensure_ascii=False, indent=2)
        temporary = stream.name
    os.replace(temporary, output_path)
    for axis in axes:
        worst = max(e["line_distance_mm"] for e in axis["evidence"])
        print(f"[IGS] {axis['label']}: {len(axis['evidence'])} matching faces, max axis distance {worst:.3g} mm")
    print(f"[IGS] area relative difference: {result['relative_area_difference']:.3g}; wrote {output_path}")


try:
    main()
except Exception:
    import traceback
    traceback.print_exc()
    sys.exit(1)
