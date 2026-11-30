#!/usr/bin/env python3
"""P001 v001: Multi-tolerance shelf groove hook test gauge (build123d).

Generates 5 independent print-in-place (zero-support, laid flat on side)
hook test pieces for 3-4mm office shelf grooves:
  2.6mm, 2.9mm, 3.2mm, 3.5mm, 3.8mm

Each piece shares the same dovetail interface planned for the final
modular tissue box body, and has its thickness embossed on the handle.
"""
from __future__ import annotations

import hashlib
import json
import math
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import trimesh
from build123d import (
    Align,
    Axis,
    Box,
    BuildLine,
    BuildPart,
    BuildSketch,
    Compound,
    ExportSVG,
    FontStyle,
    Line,
    Location,
    Locations,
    Mesher,
    Mode,
    Plane,
    Polyline,
    Text,
    export_gltf,
    export_step,
    export_stl,
    extrude,
    fillet,
    make_face,
)

PROJECT_DIR = Path(__file__).resolve().parents[2]
REVISION = "v001"
SRC_DIR = PROJECT_DIR / "Design" / REVISION
OUT_DIR = PROJECT_DIR / "Exports" / REVISION
PREVIEW_DIR = PROJECT_DIR / "Preview" / REVISION


def build_single_hook(tab_t: float, params: dict):
    """Build one L-hook test gauge laid flat on XY plane (Z = hook_width_mm).

    Profile is drawn on XY plane so printing flat on Z=0 gives:
    - Zero supports needed
    - Continuous filament layers along the bending load path (strongest)
    - Accurate groove tab thickness controlled in XY by nozzle path
    """
    w = float(params["hook_width_mm"])
    tab_d = float(params["tab_depth_mm"])
    neck_h = float(params["neck_height_mm"])
    neck_t = float(params["neck_thickness_mm"])
    arm_r = float(params["arm_reach_mm"])
    dt_h = float(params["dovetail_height_mm"])
    base_len = float(params["base_length_mm"])
    detent = float(params["detent_height_mm"])

    # Profile coordinates in XY:
    # Base handle sits at Y in [0, dt_h], X in [0, base_len]
    # Vertical neck rises at X in [0, neck_t], Y in [dt_h, dt_h + neck_h]
    # Horizontal top arm reaches right to X = neck_t + arm_r, then turns up into the groove tab
    # Actually for inserting upward into a bottom groove and hooking over a lip:
    # Base (handle / dovetail foot) at bottom Y=[0, dt_h], X=[0, base_len]
    # Neck rises at X=[0, neck_t] up to Y = dt_h + neck_h
    # Groove insertion tongue rises further at X=[0, tab_t] from Y = dt_h + neck_h to Y = dt_h + neck_h + tab_d
    # Plus a side-hook lip option: a small 4mm catch lip at the tip for testing lip engagement
    y0 = 0.0
    y_base = dt_h
    y_neck = y_base + neck_h
    y_top = y_neck + tab_d

    # Chamfered tip on the groove tongue for easy insertion
    chamfer = min(float(params["tab_tip_chamfer_mm"]), tab_t * 0.3)

    pts = [
        (0.0, y0),
        (base_len, y0),
        (base_len, y_base),
        (neck_t + 3.0, y_base),  # slight gusset shoulder
        (neck_t, y_base + 3.0),
        (neck_t, y_neck),
        # Step to exact groove tab thickness (tab_t)
        (tab_t, y_neck),
        # Subtle friction detent bump mid-way up the tab
        (tab_t, y_neck + tab_d * 0.45),
        (tab_t + detent, y_neck + tab_d * 0.60),
        (tab_t, y_neck + tab_d * 0.78),
        (tab_t, y_top - chamfer),
        (tab_t - chamfer, y_top),
        (chamfer, y_top),
        (0.0, y_top - chamfer),
        (0.0, y0),
    ]

    with BuildPart() as part:
        with BuildSketch(Plane.XY):
            with BuildLine():
                Polyline(*pts, close=True)
            make_face()
        extrude(amount=w)

        # Engrave thickness label on the top face (Z = w) of the base handle
        label = f"{tab_t:.1f}"
        with BuildSketch(Plane.XY.offset(w)):
            with Locations((base_len * 0.56, dt_h * 0.5)):
                Text(label, font_size=4.2, font_style=FontStyle.BOLD, align=(Align.CENTER, Align.CENTER))
        extrude(amount=-0.6, mode=Mode.SUBTRACT)

    return part.part


def build_all(params: dict) -> Compound:
    thicknesses = [float(t) for t in params["tab_thicknesses_mm"]]
    spacing = float(params["spacing_x_mm"])
    parts = []
    for idx, t in enumerate(thicknesses):
        p = build_single_hook(t, params)
        p.label = f"hook_{t:.1f}mm"
        parts.append(p.move(Location((idx * spacing, 0.0, 0.0))))
    return Compound(children=parts, label="P001_v001_hook_tolerance_gauge")


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def export_3mf_via_mesher(compound: Compound, out_3mf: Path) -> None:
    """Export multi-object 3MF in mm using build123d Mesher (lib3mf)."""
    mesher = Mesher()
    mesher.add_shape(compound)
    mesher.write(str(out_3mf))


def export_orthographic_svgs(compound: Compound, preview_dir: Path) -> None:
    for name, origin in [
        ("front", (0, -100, 0)),
        ("right", (100, 0, 0)),
        ("top", (0, 0, 100)),
    ]:
        visible, _ = compound.project_to_viewport(origin)
        exporter = ExportSVG(scale=2.0)
        exporter.add_layer("visible", line_weight=0.35)
        exporter.add_shape(visible, layer="visible")
        exporter.write(str(preview_dir / f"{name}.svg"))


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    PREVIEW_DIR.mkdir(parents=True, exist_ok=True)
    params = json.loads((SRC_DIR / "params.json").read_text(encoding="utf-8"))

    compound = build_all(params)
    if not compound.is_valid:
        raise RuntimeError("Generated CAD compound is not valid")

    stl_path = OUT_DIR / "model.stl"
    step_path = OUT_DIR / "model.step"
    threemf_path = OUT_DIR / "model.3mf"
    glb_path = OUT_DIR / "model.glb"

    export_stl(compound, str(stl_path), tolerance=0.02, angular_tolerance=0.1)
    export_step(compound, str(step_path))
    export_3mf_via_mesher(compound, threemf_path)

    # Create GLB in metres, Y-up (matching PrintLab ModelViewer expectation)
    mesh = trimesh.load(stl_path, force="mesh")
    presentation = mesh.copy()
    presentation.apply_scale(0.001)
    presentation.apply_transform(
        trimesh.transformations.rotation_matrix(-math.pi / 2, [1, 0, 0])
    )
    presentation.export(glb_path)

    # Orthographic SVG previews
    export_orthographic_svgs(compound, PREVIEW_DIR)

    # Verification checks
    a1_vol = params.get("printer_volume_mm", [256.0, 256.0, 256.0])
    checks = {
        "finite": bool(np.isfinite(mesh.vertices).all()),
        "watertight": bool(mesh.is_watertight),
        "consistent_winding": bool(mesh.is_winding_consistent),
        "positive_volume": bool(mesh.volume > 0),
        "nonzero_dimensions": bool((mesh.extents > 0).all()),
        "within_a1_volume": bool((mesh.extents <= a1_vol).all()),
    }

    import build123d

    build_data = {
        "engine": "build123d",
        "revision": REVISION,
        "built_at": datetime.now(timezone.utc).isoformat(),
        "units": {"parameters": "mm", "geometry_engine": "mm", "stl": "mm", "3mf": "mm", "glb": "m"},
        "dimensions_mm": [round(float(x), 3) for x in mesh.extents],
        "volume_mm3": round(float(mesh.volume), 3),
        "estimated_pla_grams": round(float(mesh.volume) * 0.00124 * 0.45, 1),
        "checks": checks,
        "verified": all(checks.values()),
        "verification_limits": [
            "Tolerance gauge only; physical groove fit requires test print on Bambu Lab A1"
        ],
        "tools": {
            "build123d": build123d.__version__,
            "trimesh": trimesh.__version__,
        },
        "source_sha256": {
            str(f.relative_to(PROJECT_DIR)): sha256(f)
            for f in sorted(SRC_DIR.rglob("*"))
            if f.is_file() and "__pycache__" not in f.parts
        },
        "artifacts": {
            str(f.relative_to(PROJECT_DIR)): sha256(f)
            for d in [OUT_DIR, PREVIEW_DIR]
            for f in sorted(d.glob("*"))
            if f.is_file()
        },
    }

    (OUT_DIR / "build.json").write_text(
        json.dumps(build_data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    (PREVIEW_DIR / "dimensions.json").write_text(
        json.dumps({"dimensions_mm": build_data["dimensions_mm"], "checks": checks}, indent=2)
        + "\n",
        encoding="utf-8",
    )
    print(json.dumps(build_data, ensure_ascii=False, indent=2))
    if not build_data["verified"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
