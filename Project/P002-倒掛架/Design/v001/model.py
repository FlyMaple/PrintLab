#!/usr/bin/env python3
"""P002 v001: Modular Open-Frame Under-Shelf Tissue Hanger (A + A + B + C).

Coordinate system (assembled view, mm):
  X: Left (-) to Right (+), centered at 0. Tissue width = 100mm -> inner_width = 112mm.
  Y: Front (0) to Rear (260mm). Tissue depth = 190mm placed front-to-back.
  Z: Shelf underside = 0, hanging downward to Z = -111mm.

Parts:
  - part_A_left / part_A_right: Mirrored U-frame hangers (total Y = 260mm) with
    front hook (deeper drop) & rear hook (shallower drop), bottom inward L-lips
    to support the tissue pack while leaving a 76mm bottom dispensing gap,
    rear interlocking notch for Part B, and mid-lower front J-slot for Part C.
  - part_B_rear_lock: Crossbar locking Left A & Right A spacing via notched
    halving joints while acting as the rear tissue stop.
  - part_C_front_stop: Removable front crossbar that drops into the mid-lower
    J-slots (lift 8mm & pull forward to remove; plenty of clearance below shelf).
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
    Location,
    Locations,
    Mesher,
    Mode,
    Plane,
    Polyline,
    export_step,
    export_stl,
    extrude,
    make_face,
)

PROJECT_DIR = Path(__file__).resolve().parents[2]
REVISION = "v001"
SRC_DIR = PROJECT_DIR / "Design" / REVISION
OUT_DIR = PROJECT_DIR / "Exports" / REVISION
PREVIEW_DIR = PROJECT_DIR / "Preview" / REVISION


def build_part_a(params: dict, side: str) -> object:
    """Build Left or Right hanger frame A.

    side='left':  outer X = -(W/2 + T), inner X = -W/2, bottom L-lip extends to -W/2 + lip_w
    side='right': inner X = +W/2, outer X = +(W/2 + T), bottom L-lip extends to +W/2 - lip_w
    """
    L = float(params["total_depth_mm"])
    W = float(params["inner_width_mm"])
    H = float(params["inner_height_mm"])
    t_x = float(params["a_wall_thickness_mm"])
    t_arm = float(params["a_arm_width_mm"])
    lip_w = float(params["shelf_lip_width_mm"])
    lip_t = float(params["shelf_lip_thickness_mm"])

    f_over = float(params["front_hook_overhang_mm"])
    f_drop = float(params["front_hook_drop_mm"])
    f_tip = float(params["front_hook_tip_thickness_mm"])

    r_over = float(params["rear_hook_overhang_mm"])
    r_drop = float(params["rear_hook_drop_mm"])
    r_tip = float(params["rear_hook_tip_thickness_mm"])

    clr = float(params["joint_clearance_mm"])
    b_h = float(params["part_b_height_mm"])
    b_t = float(params["part_b_thickness_mm"])
    b_zc = float(params["part_b_z_center_mm"])

    c_t = float(params["part_c_thickness_mm"])
    c_zc = float(params["part_c_z_center_mm"])
    j_drop = float(params["j_slot_drop_mm"])

    # Y landmarks (0 = frontmost tip, L = rearmost tip)
    y_f_arm_out = f_over
    y_f_arm_in = f_over + t_arm
    y_r_arm_in = L - r_over - t_arm
    y_r_arm_out = L - r_over

    # Z landmarks (0 = shelf underside)
    z_top = 0.0
    z_under_top = -t_arm
    z_inner_bot = -H
    z_outer_bot = -H - lip_t

    # Side profile on YZ plane (2D coords: x->Y, y->Z)
    profile_pts = [
        (0.0, z_top),
        (y_f_arm_in, z_top),
        (y_f_arm_in, z_inner_bot),
        (y_r_arm_in, z_inner_bot),
        (y_r_arm_in, z_top),
        (L, z_top),
        (L, -r_drop),
        (L - r_tip, -r_drop),
        (L - r_tip, z_under_top),
        (y_r_arm_out, z_under_top),
        (y_r_arm_out, z_outer_bot),
        (y_f_arm_out, z_outer_bot),
        (y_f_arm_out, z_under_top),
        (f_tip, z_under_top),
        (f_tip, -f_drop),
        (0.0, -f_drop),
        (0.0, z_top),
    ]

    x_inner = -W / 2.0 if side == "left" else W / 2.0
    x_outer = x_inner - t_x if side == "left" else x_inner + t_x
    x_min = min(x_inner, x_outer)

    with BuildPart() as part:
        # 1. Main U-frame side profile extruded along +X from x_min by t_x
        with BuildSketch(Plane.YZ.offset(x_min)):
            with BuildLine():
                Polyline(*profile_pts, close=True)
            make_face()
        extrude(amount=t_x)

        # 2. Bottom inward L-lip supporting the tissue pack underside
        lip_len_y = y_r_arm_out - y_f_arm_out
        lip_y_center = (y_f_arm_out + y_r_arm_out) / 2.0
        lip_z_center = z_outer_bot + lip_t / 2.0
        if side == "left":
            lip_x_center = x_inner + lip_w / 2.0
        else:
            lip_x_center = x_inner - lip_w / 2.0

        with Locations((lip_x_center, lip_y_center, lip_z_center)):
            Box(lip_w, lip_len_y, lip_t)

        # 3. Rear interlocking half-notch on the rear vertical arm for Part B
        #    Cut a clean notch on the outer-rear side of the rear arm so Part B locks X spacing
        notch_h = b_h + clr
        notch_y_depth = (t_arm / 2.0) + clr
        notch_y_center = y_r_arm_out - notch_y_depth / 2.0 + 0.5
        with Locations(((x_inner + x_outer) / 2.0, notch_y_center, b_zc)):
            Box(t_x + 2.0, notch_y_depth + 1.0, notch_h, mode=Mode.SUBTRACT)

        # 4. Front J-slot on the front vertical arm (mid-lower section, Z = c_zc)
        #    Add a small front boss extending forward by 10mm so the J-slot has strong walls
        boss_len_y = 11.0
        boss_h = 26.0
        boss_y_center = y_f_arm_out - boss_len_y / 2.0 + 0.5
        with Locations(((x_inner + x_outer) / 2.0, boss_y_center, c_zc)):
            Box(t_x, boss_len_y + 1.0, boss_h)

        #    Cut J-slot opening:
        #    a) Horizontal entry from front (-Y) at upper part of boss
        slot_h = c_t + clr + 0.5
        entry_z = c_zc + 4.5
        entry_y_start = y_f_arm_out - boss_len_y - 1.0
        entry_y_end = y_f_arm_out - 2.0
        with Locations(((x_inner + x_outer) / 2.0, (entry_y_start + entry_y_end) / 2.0, entry_z)):
            Box(t_x + 2.0, entry_y_end - entry_y_start, slot_h, mode=Mode.SUBTRACT)

        #    b) Vertical drop pocket inside the boss so Part C drops down 8mm and locks against forward push
        pocket_y_w = c_t + clr + 0.4
        pocket_y_center = entry_y_end - pocket_y_w / 2.0
        pocket_z_top = entry_z + slot_h / 2.0
        pocket_z_bot = entry_z - j_drop - slot_h / 2.0
        with Locations(((x_inner + x_outer) / 2.0, pocket_y_center, (pocket_z_top + pocket_z_bot) / 2.0)):
            Box(t_x + 2.0, pocket_y_w, pocket_z_top - pocket_z_bot, mode=Mode.SUBTRACT)

    p = part.part
    p.label = f"part_A_{side}"
    return p


def build_part_b(params: dict) -> object:
    """Build Part B: Rear spacing lock + tissue rear stop crossbar."""
    L = float(params["total_depth_mm"])
    W = float(params["inner_width_mm"])
    t_x = float(params["a_wall_thickness_mm"])
    t_arm = float(params["a_arm_width_mm"])
    r_over = float(params["rear_hook_overhang_mm"])
    clr = float(params["joint_clearance_mm"])

    b_h = float(params["part_b_height_mm"])
    b_t = float(params["part_b_thickness_mm"])
    b_zc = float(params["part_b_z_center_mm"])

    y_r_arm_out = L - r_over
    # Outer width spans past Left A and Right A by 6mm shoulders to lock X width
    shoulder = 6.0
    total_x = W + 2.0 * t_x + 2.0 * shoulder
    # Main bar sits just behind the rear arm notch
    bar_y_center = y_r_arm_out - (t_arm / 2.0) + b_t / 2.0

    with BuildPart() as part:
        # Main rear stop plate
        with Locations((0.0, bar_y_center, b_zc)):
            Box(total_x, b_t, b_h)

        # Cut two locking slots that wrap around Left A and Right A walls (locks X spacing!)
        slot_x_w = t_x + clr
        slot_y_d = t_arm / 2.0 + 0.5
        slot_y_center = bar_y_center - b_t / 2.0 + slot_y_d / 2.0 - 0.25
        for sign in (-1.0, 1.0):
            arm_x_center = sign * (W / 2.0 + t_x / 2.0)
            with Locations((arm_x_center, slot_y_center, b_zc)):
                Box(slot_x_w, slot_y_d + 0.5, b_h + 2.0, mode=Mode.SUBTRACT)

    p = part.part
    p.label = "part_B_rear_lock"
    return p


def build_part_c(params: dict) -> object:
    """Build Part C: Front quick-release stop bar resting inside the J-slots."""
    W = float(params["inner_width_mm"])
    t_x = float(params["a_wall_thickness_mm"])
    f_over = float(params["front_hook_overhang_mm"])
    clr = float(params["joint_clearance_mm"])

    c_h = float(params["part_c_height_mm"])
    c_t = float(params["part_c_thickness_mm"])
    c_zc = float(params["part_c_z_center_mm"])
    j_drop = float(params["j_slot_drop_mm"])

    y_f_arm_out = f_over
    entry_z = c_zc + 4.5
    pocket_y_w = c_t + clr + 0.4
    pocket_y_center = (y_f_arm_out - 2.0) - pocket_y_w / 2.0
    bar_z_center = entry_z - j_drop

    # Crossbar pin sits in the J-slot pocket; end caps sit outside Left/Right A to prevent side slide
    end_cap = 5.0
    total_x = W + 2.0 * t_x + 2.0 * end_cap

    with BuildPart() as part:
        # Horizontal engagement bar (fits cleanly in J-slot)
        with Locations((0.0, pocket_y_center, bar_z_center)):
            Box(total_x, c_t, c_t)

        # Central front tissue stop paddle (between Left A and Right A, drops down cleanly to block tissue)
        paddle_x = W - 2.0
        with Locations((0.0, pocket_y_center - 1.5, bar_z_center - (c_h - c_t) / 2.0)):
            Box(paddle_x, c_t, c_h)

        # Small outer end-stop flanges outside Left A / Right A
        for sign in (-1.0, 1.0):
            flange_x = sign * (W / 2.0 + t_x + end_cap / 2.0 + clr)
            with Locations((flange_x, pocket_y_center, bar_z_center)):
                Box(end_cap - 1.0, c_t + 3.0, c_t + 4.0)

    p = part.part
    p.label = "part_C_front_stop"
    return p


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def export_orthographic_svgs(compound: Compound, preview_dir: Path) -> None:
    for name, origin in [
        ("front", (0, -400, -55)),
        ("right", (400, 130, -55)),
        ("top", (0, 130, 400)),
    ]:
        visible, _ = compound.project_to_viewport(origin)
        exporter = ExportSVG(scale=1.0)
        exporter.add_layer("visible", line_weight=0.35)
        exporter.add_shape(visible, layer="visible")
        exporter.write(str(preview_dir / f"{name}.svg"))


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    PREVIEW_DIR.mkdir(parents=True, exist_ok=True)
    params = json.loads((SRC_DIR / "params.json").read_text(encoding="utf-8"))

    part_a_l = build_part_a(params, "left")
    part_a_r = build_part_a(params, "right")
    part_b = build_part_b(params)
    part_c = build_part_c(params)

    assembled = Compound(
        children=[part_a_l, part_a_r, part_b, part_c],
        label="P002_v001_tissue_hanger_assembled",
    )
    if not assembled.is_valid:
        raise RuntimeError("Assembled CAD compound is not valid")

    stl_path = OUT_DIR / "model.stl"
    step_path = OUT_DIR / "model.step"
    threemf_path = OUT_DIR / "model.3mf"
    glb_path = OUT_DIR / "model.glb"

    export_stl(assembled, str(stl_path), tolerance=0.05, angular_tolerance=0.1)
    export_step(assembled, str(step_path))

    # Multi-object 3MF (all 4 parts individually selectable in Bambu Studio)
    mesher = Mesher()
    mesher.add_shape(assembled)
    mesher.write(str(threemf_path))

    # Export GLB in metres, Y-up for PrintLab web 3D viewer
    mesh = trimesh.load(stl_path, force="mesh")
    presentation = mesh.copy()
    presentation.apply_scale(0.001)
    presentation.apply_transform(
        trimesh.transformations.rotation_matrix(-math.pi / 2, [1, 0, 0])
    )
    presentation.export(glb_path)

    export_orthographic_svgs(assembled, PREVIEW_DIR)

    # Check A1 bed diagonal capacity for 260mm length (max diagonal on 256x256 is ~340mm)
    ext = mesh.extents
    checks = {
        "finite": bool(np.isfinite(mesh.vertices).all()),
        "watertight": bool(mesh.is_watertight),
        "consistent_winding": bool(mesh.is_winding_consistent),
        "positive_volume": bool(mesh.volume > 0),
        "nonzero_dimensions": bool((ext > 0).all()),
        "fits_a1_bed_diagonal_flat": bool(max(ext) <= 320.0),
    }

    import build123d

    build_data = {
        "engine": "build123d",
        "revision": REVISION,
        "built_at": datetime.now(timezone.utc).isoformat(),
        "units": {"parameters": "mm", "geometry_engine": "mm", "stl": "mm", "3mf": "mm", "glb": "m"},
        "dimensions_mm": [round(float(x), 3) for x in ext],
        "volume_mm3": round(float(mesh.volume), 3),
        "estimated_pla_grams": round(float(mesh.volume) * 0.00124 * 0.35, 1),
        "parts": ["part_A_left", "part_A_right", "part_B_rear_lock", "part_C_front_stop"],
        "checks": checks,
        "verified": all(checks.values()),
        "verification_limits": [
            "Front/rear hook drops & gaps use initial placeholder dimensions; confirm actual shelf groove fit before final print"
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
