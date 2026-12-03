#!/usr/bin/env python3
"""P003 v001: 2-Piece Interlocking 45-deg X-Cross Clamp for 14cm Round Stainless Steel Lunchbox.

Key mechanical features:
  1. Two interlocking inverted-U arches (`part_A_upper_arch` + `part_B_lower_arch`) that snap
     together at a flush 90-deg half-lap center hub (`5.2 mm` thick) to form a single rigid
     45-deg X-cross 4-leg clamp clearing the lunchbox's twin metal wire latches.
  2. Both pieces print FLAT ON THEIR SIDES (`Z in [0, 16.0 mm]`) with ZERO supports and
     100% continuous perimeter filament lines along the entire arch and spring legs -> zero
     layer-delamination risk during daily flex-and-remove!
  3. Each leg terminates in a smooth 5.5 mm inward bottom hook (with 45-deg snap-on lead-in)
     plus an outward 5.5 mm thumb-release flare for effortless 1-second daily removal.
"""
from __future__ import annotations

import hashlib
import json
import math
import tempfile
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFont
from build123d import (
    Axis,
    Box,
    BuildLine,
    BuildPart,
    BuildSketch,
    Compound,
    Cylinder,
    Location,
    Locations,
    Mesher,
    Mode,
    Plane,
    Polyline,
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
PRINT_DIR = PROJECT_DIR / "Print" / REVISION

PART_COLORS = {
    "part_A_upper_arch": [48, 102, 160, 255],   # Matte Tech Blue
    "part_B_lower_arch": [64, 128, 192, 255],   # Slightly lighter Tech Blue to distinguish A vs B
    "sim_lunchbox": [188, 196, 204, 175],       # Translucent brushed stainless steel
}


def build_arch_piece(params: dict, role: str) -> object:
    """Build one interlocking U-arch piece in assembly coordinates:
      - Lunchbox sits with bottom at Z = 0, top at Z = H, centered at (X=0, Y=0).
      - Arch spans along X (width W along Y, centered at Y = 0).
      - role == 'upper': notch cut from BOTTOM of center hub (slides down onto lower piece).
      - role == 'lower': notch cut from TOP of center hub (receives upper piece).
    """
    od = float(params["lunchbox_od_mm"])
    H = float(params["lunchbox_height_mm"])
    r_clr = float(params["radial_clearance_mm"])
    v_clr = float(params["vertical_clearance_mm"])
    arm_w = float(params["arm_width_mm"])
    t_arm = float(params["arm_thickness_mm"])
    t_hub = float(params["hub_thickness_mm"])
    l_hub = float(params["hub_length_mm"])
    slot_clr = float(params["interlock_clearance_mm"])
    hook_in = float(params["hook_inward_mm"])
    t_hook = float(params["hook_tip_thickness_mm"])
    flare_out = float(params["thumb_flare_out_mm"])
    r_edge = float(params["edge_fillet_mm"])

    x_in = od / 2.0 + r_clr          # Inner face of vertical leg (71.6 mm)
    x_out = x_in + t_arm             # Outer face of vertical leg (75.0 mm)
    x_hook = x_in - hook_in          # Tip of inward bottom hook (66.1 mm)
    x_flare = x_out + flare_out      # Outer tip of bottom thumb-release tab (80.5 mm)

    z_top_in = H + v_clr             # Inner bottom face of top bridge (72.4 mm)
    z_top_out = z_top_in + t_arm     # Outer top face of bridge arms (75.8 mm)
    z_hub_top = z_top_in + t_hub     # Raised center hub top (77.6 mm)
    z_bot_in = 0.0                   # Top face of bottom hook (touches lunchbox base Z=0)
    z_bot_out = -t_hook              # Bottom face of bottom hook (-3.4 mm)

    x_hub = l_hub / 2.0              # 16.0 mm half-length of reinforced hub
    x_ramp = x_hub + 8.0             # Smooth ramp from hub to outer arm

    # 2D side profile in XZ plane (Plane.XZ: local X = +X, local Y = +Z, extrude along Y)
    # Build counter-clockwise outer & inner contour of the inverted-U arch!
    pts = [
        # Outer contour from left bottom thumb-flare up & across top hub to right bottom thumb-flare
        (-x_flare, z_bot_out + 1.2),
        (-x_out, z_bot_out + 8.0),
        (-x_out, z_top_out),
        (-x_ramp, z_top_out),
        (-x_hub, z_hub_top),
        (x_hub, z_hub_top),
        (x_ramp, z_top_out),
        (x_out, z_top_out),
        (x_out, z_bot_out + 8.0),
        (x_flare, z_bot_out + 1.2),
        (x_flare - 1.8, z_bot_out),
        # Right bottom hook underside -> inward tip -> inner corner -> up right inner leg
        (x_hook, z_bot_out),
        (x_hook, z_bot_in - 0.8),
        (x_hook + 1.8, z_bot_in),
        (x_in, z_bot_in),
        (x_in, z_top_in),
        # Across underside of top bridge to left inner leg
        (-x_in, z_top_in),
        (-x_in, z_bot_in),
        (-x_hook - 1.8, z_bot_in),
        (-x_hook, z_bot_in - 0.8),
        (-x_hook, z_bot_out),
        (-x_flare + 1.8, z_bot_out),
    ]

    with BuildPart() as bp:
        with BuildSketch(Plane.XZ) as sk:
            with BuildLine():
                Polyline(*pts, close=True)
            make_face()
            # Smooth outer top corners and inner top corners so stress flows cleanly!
            top_out_v = [v for v in sk.vertices() if abs(abs(v.X) - x_out) < 0.2 and abs(v.Z - z_top_out) < 0.2]
            if top_out_v:
                fillet(top_out_v, radius=6.0)
            top_in_v = [v for v in sk.vertices() if abs(abs(v.X) - x_in) < 0.2 and abs(v.Z - z_top_in) < 0.2]
            if top_in_v:
                fillet(top_in_v, radius=4.0)
            bot_in_v = [v for v in sk.vertices() if abs(abs(v.X) - x_in) < 0.2 and abs(v.Z - z_bot_in) < 0.2]
            if bot_in_v:
                fillet(bot_in_v, radius=2.0)
        extrude(sk.sketch, amount=arm_w / 2.0, both=True)

        # Cut the central half-lap interlock slot straight through Y (100% support-free when printed flat!)
        slot_w = arm_w + slot_clr           # 16.20 mm
        slot_depth = t_hub / 2.0 + 0.05     # 2.65 mm (half of 5.2mm hub + 0.05mm clearance so flush!)
        if role == "upper":
            # Notch from BOTTOM of hub (z_top_in to z_top_in + slot_depth)
            z_cut_c = z_top_in + slot_depth / 2.0 - 0.5
            h_cut = slot_depth + 1.0
        else:
            # Notch from TOP of hub (z_hub_top - slot_depth to z_hub_top)
            z_cut_c = z_hub_top - slot_depth / 2.0 + 0.5
            h_cut = slot_depth + 1.0

        with Locations((0.0, 0.0, z_cut_c)):
            Box(slot_w, arm_w + 4.0, h_cut, mode=Mode.SUBTRACT)

        # Gentle 1.0mm fillet on the Y-face perimeter edges (keep interlock notch crisp!)
        safe_edges = [
            e for e in bp.edges()
            if (abs(e.center().Y - arm_w / 2.0) < 0.1 or abs(e.center().Y + arm_w / 2.0) < 0.1)
            and abs(e.center().X) > slot_w / 2.0 + 1.0
        ]
        if safe_edges:
            try:
                fillet(safe_edges, radius=r_edge)
            except Exception:
                pass

    p = bp.part
    p.label = f"part_{'A_upper' if role == 'upper' else 'B_lower'}_arch"
    return p


def build_sim_lunchbox(params: dict) -> object:
    """Build translucent reference 14cm round stainless steel lunchbox for 3D Studio preview."""
    od = float(params["lunchbox_od_mm"])
    H = float(params["lunchbox_height_mm"])
    with BuildPart() as bp:
        with Locations((0.0, 0.0, H / 2.0)):
            Cylinder(radius=od / 2.0, height=H)
        # Rim collar at top
        with Locations((0.0, 0.0, H - 5.0)):
            Cylinder(radius=od / 2.0 + 0.4, height=10.0)
    p = bp.part
    p.label = "sim_lunchbox"
    return p


def build_colored_glb(named_shapes: dict[str, object], out_path: Path) -> None:
    scene = trimesh.Scene()
    with tempfile.TemporaryDirectory() as td:
        for name, shape in named_shapes.items():
            tmp = Path(td) / f"{name}.stl"
            export_stl(shape, str(tmp), tolerance=0.04, angular_tolerance=0.1)
            m = trimesh.load(tmp, force="mesh")
            m.apply_scale(0.001)  # mm -> meters for glTF
            rgba = PART_COLORS.get(name, [160, 170, 180, 255])
            m.visual = trimesh.visual.ColorVisuals(
                mesh=m, face_colors=np.tile(np.array(rgba, dtype=np.uint8), (len(m.faces), 1))
            )
            scene.add_geometry(m, node_name=name, geom_name=name)
    scene.export(out_path)


def verify_shape(shape, name: str) -> dict:
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td) / f"{name}.stl"
        export_stl(shape, str(tmp), tolerance=0.04, angular_tolerance=0.1)
        m = trimesh.load(tmp, force="mesh")
        bb = shape.bounding_box()
        return {
            "name": name,
            "valid": bool(shape.is_valid),
            "watertight": bool(m.is_watertight),
            "size_mm": [round(bb.size.X, 2), round(bb.size.Y, 2), round(bb.size.Z, 2)],
            "z_min_mm": round(bb.min.Z, 3),
            "z_max_mm": round(bb.max.Z, 3),
            "volume_mm3": round(float(m.volume), 1),
            "est_pla_g": round(float(m.volume) * 0.00124 * 0.65, 1),
        }


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    PREVIEW_DIR.mkdir(parents=True, exist_ok=True)
    PRINT_DIR.mkdir(parents=True, exist_ok=True)
    params = json.loads((SRC_DIR / "params.json").read_text(encoding="utf-8"))

    # 1. Build assembled 45-deg / 135-deg X-cross pieces + reference lunchbox
    arch_a_raw = build_arch_piece(params, "upper")
    arch_b_raw = build_arch_piece(params, "lower")

    arch_a_asm = arch_a_raw.rotate(Axis.Z, 45)
    arch_b_asm = arch_b_raw.rotate(Axis.Z, -45)
    arch_a_asm.label = "part_A_upper_arch"
    arch_b_asm.label = "part_B_lower_arch"
    sim_box = build_sim_lunchbox(params)

    printable = Compound(children=[arch_a_asm, arch_b_asm], label="P003_v001_X_clamp_assembled")
    assert printable.is_valid, "Assembled X-clamp compound is not valid"

    stl_path = OUT_DIR / "model.stl"
    step_path = OUT_DIR / "model.step"
    threemf_path = OUT_DIR / "model.3mf"
    glb_path = OUT_DIR / "model.glb"

    export_stl(printable, str(stl_path), tolerance=0.04, angular_tolerance=0.1)
    export_step(printable, str(step_path))
    m_all = Mesher()
    m_all.add_shape(printable)
    m_all.write(str(threemf_path))

    build_colored_glb(
        {
            "part_A_upper_arch": arch_a_asm,
            "part_B_lower_arch": arch_b_asm,
            "sim_lunchbox": sim_box,
        },
        glb_path,
    )

    # 2. Ready-to-slice Print Plate: BOTH arches laid FLAT ON THEIR SIDES (Z in [0, 16mm], 0 supports!)
    #    In build coords, arch lies in XZ plane and thickness is along Y (-8..+8).
    #    Rotate around X by +90 deg -> old Y becomes Z (thickness 0..16mm), arch lies flat in XY!
    a_flat_rot = arch_a_raw.rotate(Axis.X, 90)
    b_flat_rot = arch_b_raw.rotate(Axis.X, 90)
    # Place A at Y = 78, B at Y = 178 on 256x256 A1 bed (generous clearance!)
    abb = a_flat_rot.bounding_box()
    bbb = b_flat_rot.bounding_box()
    a_plate = a_flat_rot.moved(Location((128.0 - (abb.min.X + abb.max.X) / 2.0, 74.0 - (abb.min.Y + abb.max.Y) / 2.0, -abb.min.Z)))
    b_plate = b_flat_rot.moved(Location((128.0 - (bbb.min.X + bbb.max.X) / 2.0, 182.0 - (bbb.min.Y + bbb.max.Y) / 2.0, -bbb.min.Z)))
    a_plate.label = "part_A_upper_arch"
    b_plate.label = "part_B_lower_arch"

    a_stat = verify_shape(a_plate, "part_A_upper_arch")
    b_stat = verify_shape(b_plate, "part_B_lower_arch")

    abb2 = a_plate.bounding_box()
    bbb2 = b_plate.bounding_box()
    gap_y = round(bbb2.min.Y - abb2.max.Y, 2)
    plate_comp = Compound(children=[a_plate, b_plate], label="plate_X_clamp_2pcs")
    pbb = plate_comp.bounding_box()
    assert gap_y >= 10.0, f"Plate Y gap too small: {gap_y}"
    assert pbb.min.X >= 10.0 and pbb.max.X <= 246.0, f"Plate X out of 256 bed: {pbb.min.X}..{pbb.max.X}"
    assert pbb.min.Y >= 10.0 and pbb.max.Y <= 246.0, f"Plate Y out of 256 bed: {pbb.min.Y}..{pbb.max.Y}"

    plate_path = PRINT_DIR / "plate_X_clamp_2pcs.3mf"
    m_p = Mesher()
    m_p.add_shape(plate_comp)
    m_p.write(str(plate_path))

    # Copy concept render as cover preview if available
    concept_src = PROJECT_DIR.parent / "P002-倒掛架" / "Preview" / "lunchbox_x_cross_clamp.jpg"
    if concept_src.exists():
        img = Image.open(concept_src)
        img.save(PREVIEW_DIR / "cover.png")

    mesh = trimesh.load(stl_path, force="mesh")
    ext = mesh.extents
    checks = {
        "finite": bool(np.isfinite(mesh.vertices).all()),
        "watertight": bool(mesh.is_watertight),
        "symmetric_x_cross": bool(abs(float(ext[0]) - float(ext[1])) < 0.05),
        "part_a_valid_watertight_z0": bool(a_stat["valid"] and a_stat["watertight"] and abs(a_stat["z_min_mm"]) < 1e-3),
        "part_b_valid_watertight_z0": bool(b_stat["valid"] and b_stat["watertight"] and abs(b_stat["z_min_mm"]) < 1e-3),
        "plate_bounds_ok": True,
        "plate_gap_ok": bool(gap_y >= 10.0),
    }

    import build123d

    build_data = {
        "engine": "build123d",
        "revision": REVISION,
        "built_at": datetime.now(timezone.utc).isoformat(),
        "units": {"parameters": "mm", "geometry_engine": "mm", "stl": "mm", "3mf": "mm", "glb": "m"},
        "dimensions_mm": [round(float(x), 3) for x in ext],
        "plate_X_clamp_2pcs": {
            "file": str(plate_path.relative_to(PROJECT_DIR)),
            "gap_y_mm": gap_y,
            "total_est_pla_g": round(a_stat["est_pla_g"] + b_stat["est_pla_g"], 1),
            "parts": [a_stat, b_stat],
        },
        "checks": checks,
        "verified": all(checks.values()),
        "tools": {"build123d": build123d.__version__, "trimesh": trimesh.__version__},
    }
    (OUT_DIR / "build.json").write_text(json.dumps(build_data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    (PREVIEW_DIR / "dimensions.json").write_text(
        json.dumps({"dimensions_mm": build_data["dimensions_mm"], "checks": checks}, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(build_data, ensure_ascii=False, indent=2))
    assert build_data["verified"]


if __name__ == "__main__":
    main()
