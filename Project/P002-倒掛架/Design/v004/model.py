#!/usr/bin/env python3
"""P002 v004: Modular Open-Frame Tissue Hanger with Adjustable Dovetail Rail.

Key upgrade from v003:
  - Integrated a continuous inner dovetail rail along the horizontal side
    anti-fall beam of Left A & Right A with 13 evenly spaced vertical dovetail
    sockets (16mm pitch, spanning Y = 34mm to 226mm).
  - Part B (rear lock + stop) and Part C (front quick-release stop) can be
    plugged into ANY slot pair along the rail to freely adjust front-to-back
    tissue length (from compact packs up to ~186mm-195mm standard packs),
    while physically locking X (width), Y (no sliding when pulling tissue),
    and Z (closed bottom floor + 47mm overhead clearance for C removal).
  - Zero protruding bosses on front/rear arms; 100% support-free flat printing.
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
    Box,
    BuildLine,
    BuildPart,
    BuildSketch,
    Compound,
    ExportSVG,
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
REVISION = "v004"
SRC_DIR = PROJECT_DIR / "Design" / REVISION
OUT_DIR = PROJECT_DIR / "Exports" / REVISION
PREVIEW_DIR = PROJECT_DIR / "Preview" / REVISION


def get_slot_y_positions(params: dict) -> list[float]:
    start = float(params["slot_start_y_mm"])
    pitch = float(params["slot_pitch_y_mm"])
    count = int(params["slot_count"])
    return [start + i * pitch for i in range(count)]


def build_part_a(params: dict, side: str) -> object:
    """Build Left or Right hanger frame A with integrated 13-slot dovetail side rail."""
    L = float(params["total_depth_mm"])
    W_clear = float(params["clear_tissue_width_mm"])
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

    rail_zb = float(params["rail_z_bottom_mm"])
    rail_floor = float(params["rail_floor_thickness_mm"])
    rail_slot_h = float(params["rail_slot_height_mm"])
    rail_boss_x = float(params["rail_inner_boss_x_mm"])

    dt_depth = float(params["dovetail_depth_mm"])
    dt_neck = float(params["dovetail_neck_y_mm"])
    dt_head = float(params["dovetail_head_y_mm"])
    clr = float(params["bar_clearance_mm"])

    y_f_arm_out = f_over
    y_f_arm_in = f_over + t_arm
    y_r_arm_in = L - r_over - t_arm
    y_r_arm_out = L - r_over

    z_top = 0.0
    z_under_top = -t_arm
    z_inner_bot = -H
    z_outer_bot = -H - lip_t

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

    # X layout: clear_tissue_width is between the INNER faces of the two dovetail rails!
    # So rail inner face = +/- W_clear / 2
    # Main wall inner face = +/- (W_clear / 2 + rail_boss_x)
    # Main wall outer face = +/- (W_clear / 2 + rail_boss_x + t_x)
    inward_sign = 1.0 if side == "left" else -1.0
    x_rail_face = -inward_sign * (W_clear / 2.0)
    x_wall_in = x_rail_face - inward_sign * rail_boss_x
    x_wall_out = x_wall_in - inward_sign * t_x
    x_min = min(x_wall_in, x_wall_out)

    slot_ys = get_slot_y_positions(params)

    with BuildPart() as part:
        # 1. Main U-frame side profile (flush front & rear, zero protrusions)
        with BuildSketch(Plane.YZ.offset(x_min)):
            with BuildLine():
                Polyline(*profile_pts, close=True)
            make_face()
        extrude(amount=t_x)

        # 2. Integrated horizontal dovetail rail beam (spans front arm to rear arm)
        rail_total_x = t_x + rail_boss_x
        rail_x_center = (x_wall_out + x_rail_face) / 2.0
        rail_len_y = y_r_arm_in - y_f_arm_in + 2.0
        rail_y_center = (y_f_arm_in + y_r_arm_in) / 2.0
        rail_z_bot = rail_zb - rail_floor
        rail_z_top = rail_zb + rail_slot_h
        rail_z_h = rail_z_top - rail_z_bot
        rail_z_center = (rail_z_bot + rail_z_top) / 2.0

        with Locations((rail_x_center, rail_y_center, rail_z_center)):
            Box(rail_total_x, rail_len_y, rail_z_h)

        # 3. Cut all evenly-spaced vertical dovetail sockets along the inner rail face
        x_deep = x_rail_face - inward_sign * (dt_depth + clr)
        n_half = (dt_neck + clr) / 2.0
        h_half = (dt_head + clr) / 2.0

        with BuildSketch(Plane.XY.offset(rail_zb)) as sk:
            for yc in slot_ys:
                dt_pts = [
                    (x_rail_face + inward_sign * 1.0, yc - n_half),
                    (x_rail_face, yc - n_half),
                    (x_deep, yc - h_half),
                    (x_deep, yc + h_half),
                    (x_rail_face, yc + n_half),
                    (x_rail_face + inward_sign * 1.0, yc + n_half),
                ]
                with BuildLine():
                    Polyline(*dt_pts, close=True)
                make_face()
        extrude(sk.sketch, amount=rail_slot_h + 4.0, mode=Mode.SUBTRACT)

        # 4. Bottom inward L-lip supporting tissue underside (extends inward past rail face)
        lip_len_y = y_r_arm_out - y_f_arm_out
        lip_y_center = (y_f_arm_out + y_r_arm_out) / 2.0
        lip_z_center = z_outer_bot + lip_t / 2.0
        lip_x_center = x_wall_in + inward_sign * (lip_w / 2.0)
        with Locations((lip_x_center, lip_y_center, lip_z_center)):
            Box(lip_w, lip_len_y, lip_t)

    p = part.part
    p.label = f"part_A_{side}"
    return p


def build_adjustable_bar(
    params: dict,
    y_center: float,
    bar_height: float,
    label: str,
) -> object:
    """Build a universal adjustable dovetail crossbar (works for both Part B and Part C)."""
    W_clear = float(params["clear_tissue_width_mm"])
    dt_depth = float(params["dovetail_depth_mm"])
    dt_neck = float(params["dovetail_neck_y_mm"])
    dt_head = float(params["dovetail_head_y_mm"])
    bar_t = float(params["bar_thickness_mm"])
    z_bottom = float(params["rail_z_bottom_mm"])

    x_face_r = W_clear / 2.0
    x_deep_r = x_face_r + dt_depth

    n_half = dt_neck / 2.0
    h_half = dt_head / 2.0
    plate_half = bar_t / 2.0

    pts = [
        (-x_deep_r, y_center - h_half),
        (-x_face_r, y_center - n_half),
        (-x_face_r + 1.0, y_center - plate_half),
        (x_face_r - 1.0, y_center - plate_half),
        (x_face_r, y_center - n_half),
        (x_deep_r, y_center - h_half),
        (x_deep_r, y_center + h_half),
        (x_face_r, y_center + n_half),
        (x_face_r - 1.0, y_center + plate_half),
        (-x_face_r + 1.0, y_center + plate_half),
        (-x_face_r, y_center + n_half),
        (-x_deep_r, y_center + h_half),
    ]

    with BuildPart() as part:
        with BuildSketch(Plane.XY.offset(z_bottom)) as sk:
            with BuildLine():
                Polyline(*pts, close=True)
            make_face()
        extrude(sk.sketch, amount=bar_height)

    p = part.part
    p.label = label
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

    slot_ys = get_slot_y_positions(params)
    y_b = slot_ys[int(params["part_b_slot_index"])]
    y_c = slot_ys[int(params["part_c_slot_index"])]

    part_a_l = build_part_a(params, "left")
    part_a_r = build_part_a(params, "right")
    part_b = build_adjustable_bar(
        params,
        y_center=y_b,
        bar_height=float(params["part_b_height_mm"]),
        label="part_B_rear_lock",
    )
    part_c = build_adjustable_bar(
        params,
        y_center=y_c,
        bar_height=float(params["part_c_height_mm"]),
        label="part_C_front_stop",
    )

    assembled = Compound(
        children=[part_a_l, part_a_r, part_b, part_c],
        label="P002_v004_adjustable_rail_hanger",
    )
    if not assembled.is_valid:
        raise RuntimeError("Assembled CAD compound is not valid")

    stl_path = OUT_DIR / "model.stl"
    step_path = OUT_DIR / "model.step"
    threemf_path = OUT_DIR / "model.3mf"
    glb_path = OUT_DIR / "model.glb"

    export_stl(assembled, str(stl_path), tolerance=0.05, angular_tolerance=0.1)
    export_step(assembled, str(step_path))

    mesher = Mesher()
    mesher.add_shape(assembled)
    mesher.write(str(threemf_path))

    mesh = trimesh.load(stl_path, force="mesh")
    presentation = mesh.copy()
    presentation.apply_scale(0.001)
    presentation.apply_transform(
        trimesh.transformations.rotation_matrix(-math.pi / 2, [1, 0, 0])
    )
    presentation.export(glb_path)

    export_orthographic_svgs(assembled, PREVIEW_DIR)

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
        "adjustable_slots": {
            "count": len(slot_ys),
            "pitch_mm": float(params["slot_pitch_y_mm"]),
            "y_range_mm": [slot_ys[0], slot_ys[-1]],
            "max_clear_depth_between_B_and_C_mm": round((slot_ys[-1] - slot_ys[0]) - float(params["bar_thickness_mm"]), 1),
        },
        "checks": checks,
        "verified": all(checks.values()),
        "verification_limits": [
            "Front/rear hook drops & gaps use placeholder dimensions; verify shelf fit before final print"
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
