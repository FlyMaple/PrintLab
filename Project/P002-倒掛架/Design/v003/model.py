#!/usr/bin/env python3
"""P002 v003: Modular Open-Frame Under-Shelf Tissue Hanger (Dual Inner Dovetail).

Key upgrades from v002:
  1. Removed the protruding front J-slot boss on Part A -> clean, flush front face!
  2. Both Part B (rear) and Part C (front) use symmetrical internal vertical
     dovetail sockets tucked cleanly inside the U-frame arms:
     - Part B (rear lock + stop): 38mm tall, snug 0.25mm clearance, locks rear X/Y/Z.
     - Part C (front quick-release stop): 22mm tall, smooth 0.40mm clearance,
       lifts straight up 22mm to disengage (peaks at Z = -47mm, leaving 47mm
       clearance below the shelf!) then pulls forward cleanly.
  3. Side anti-fall retention rail aligned cleanly with B & C at Z = -80mm.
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
REVISION = "v003"
SRC_DIR = PROJECT_DIR / "Design" / REVISION
OUT_DIR = PROJECT_DIR / "Exports" / REVISION
PREVIEW_DIR = PROJECT_DIR / "Preview" / REVISION


def add_inner_dovetail_socket(
    x_inner: float,
    inward_sign: float,
    y_arm_in: float,
    y_inward_sign: float,
    z_bottom: float,
    slot_height: float,
    clearance: float,
    params: dict,
) -> None:
    """Add an internal vertical dovetail socket block & subtract its dovetail channel.

    y_inward_sign:
      -1.0 for rear arm (socket extends toward -Y, into U-opening)
      +1.0 for front arm (socket extends toward +Y, into U-opening)
    """
    dt_depth = float(params["dovetail_depth_mm"])
    dt_neck = float(params["dovetail_neck_y_mm"])
    dt_head = float(params["dovetail_head_y_mm"])

    boss_y = dt_head + 6.0  # 13.5mm along Y
    boss_x = dt_depth + 4.0  # 10.0mm inward along X
    floor_t = 4.0

    boss_z_bot = z_bottom - floor_t
    boss_z_top = z_bottom + slot_height
    boss_z_h = boss_z_top - boss_z_bot

    boss_x_center = x_inner + inward_sign * (boss_x / 2.0)
    boss_y_center = y_arm_in + y_inward_sign * (boss_y / 2.0 - 0.5)
    boss_z_center = (boss_z_bot + boss_z_top) / 2.0

    with Locations((boss_x_center, boss_y_center, boss_z_center)):
        Box(boss_x, boss_y + 1.0, boss_z_h)

    x_face = x_inner + inward_sign * boss_x
    x_deep = x_face - inward_sign * (dt_depth + clearance)
    y_dt_center = y_arm_in + y_inward_sign * (boss_y / 2.0)
    n_half = (dt_neck + clearance) / 2.0
    h_half = (dt_head + clearance) / 2.0

    dt_pts = [
        (x_face + inward_sign * 1.0, y_dt_center - n_half),
        (x_face, y_dt_center - n_half),
        (x_deep, y_dt_center - h_half),
        (x_deep, y_dt_center + h_half),
        (x_face, y_dt_center + n_half),
        (x_face + inward_sign * 1.0, y_dt_center + n_half),
    ]
    with BuildSketch(Plane.XY.offset(z_bottom)) as sk:
        with BuildLine():
            Polyline(*dt_pts, close=True)
        make_face()
    extrude(sk.sketch, amount=slot_height + 4.0, mode=Mode.SUBTRACT)


def build_part_a(params: dict, side: str) -> object:
    """Build Left or Right hanger frame A with clean flush front, side rail, and dual inner dovetail sockets."""
    L = float(params["total_depth_mm"])
    W = float(params["inner_width_mm"])
    H = float(params["inner_height_mm"])
    t_x = float(params["a_wall_thickness_mm"])
    t_arm = float(params["a_arm_width_mm"])
    lip_w = float(params["shelf_lip_width_mm"])
    lip_t = float(params["shelf_lip_thickness_mm"])

    rail_h = float(params["side_rail_height_mm"])
    rail_zc = float(params["side_rail_z_center_mm"])

    f_over = float(params["front_hook_overhang_mm"])
    f_drop = float(params["front_hook_drop_mm"])
    f_tip = float(params["front_hook_tip_thickness_mm"])

    r_over = float(params["rear_hook_overhang_mm"])
    r_drop = float(params["rear_hook_drop_mm"])
    r_tip = float(params["rear_hook_tip_thickness_mm"])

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

    x_inner = -W / 2.0 if side == "left" else W / 2.0
    x_outer = x_inner - t_x if side == "left" else x_inner + t_x
    x_min = min(x_inner, x_outer)
    x_mid = (x_inner + x_outer) / 2.0
    inward_sign = 1.0 if side == "left" else -1.0

    with BuildPart() as part:
        # 1. Main U-frame side profile (flush front & rear!)
        with BuildSketch(Plane.YZ.offset(x_min)):
            with BuildLine():
                Polyline(*profile_pts, close=True)
            make_face()
        extrude(amount=t_x)

        # 2. Horizontal side anti-fall retention rail
        rail_len_y = y_r_arm_in - y_f_arm_in + 2.0
        rail_y_center = (y_f_arm_in + y_r_arm_in) / 2.0
        with Locations((x_mid, rail_y_center, rail_zc)):
            Box(t_x, rail_len_y, rail_h)

        # 3. Bottom inward L-lip supporting tissue underside
        lip_len_y = y_r_arm_out - y_f_arm_out
        lip_y_center = (y_f_arm_out + y_r_arm_out) / 2.0
        lip_z_center = z_outer_bot + lip_t / 2.0
        lip_x_center = x_inner + inward_sign * (lip_w / 2.0)
        with Locations((lip_x_center, lip_y_center, lip_z_center)):
            Box(lip_w, lip_len_y, lip_t)

        # 4. Rear inner vertical dovetail socket for Part B (snug lock)
        add_inner_dovetail_socket(
            x_inner=x_inner,
            inward_sign=inward_sign,
            y_arm_in=y_r_arm_in,
            y_inward_sign=-1.0,
            z_bottom=float(params["part_b_z_bottom_mm"]),
            slot_height=float(params["part_b_height_mm"]),
            clearance=float(params["part_b_clearance_mm"]),
            params=params,
        )

        # 5. Front inner vertical dovetail socket for Part C (smooth quick-release)
        add_inner_dovetail_socket(
            x_inner=x_inner,
            inward_sign=inward_sign,
            y_arm_in=y_f_arm_in,
            y_inward_sign=1.0,
            z_bottom=float(params["part_c_z_bottom_mm"]),
            slot_height=float(params["part_c_height_mm"]),
            clearance=float(params["part_c_clearance_mm"]),
            params=params,
        )

    p = part.part
    p.label = f"part_A_{side}"
    return p


def build_dovetail_bar(
    params: dict,
    y_dt_center: float,
    z_bottom: float,
    bar_height: float,
    bar_thickness: float,
    label: str,
) -> object:
    """Build a horizontal stop plate with left & right male dovetail tenons."""
    W = float(params["inner_width_mm"])
    dt_depth = float(params["dovetail_depth_mm"])
    dt_neck = float(params["dovetail_neck_y_mm"])
    dt_head = float(params["dovetail_head_y_mm"])

    boss_x = dt_depth + 4.0
    x_face_r = W / 2.0 - boss_x
    x_deep_r = x_face_r + dt_depth

    n_half = dt_neck / 2.0
    h_half = dt_head / 2.0
    plate_half = bar_thickness / 2.0

    pts = [
        (-x_deep_r, y_dt_center - h_half),
        (-x_face_r, y_dt_center - n_half),
        (-x_face_r + 1.0, y_dt_center - plate_half),
        (x_face_r - 1.0, y_dt_center - plate_half),
        (x_face_r, y_dt_center - n_half),
        (x_deep_r, y_dt_center - h_half),
        (x_deep_r, y_dt_center + h_half),
        (x_face_r, y_dt_center + n_half),
        (x_face_r - 1.0, y_dt_center + plate_half),
        (-x_face_r + 1.0, y_dt_center + plate_half),
        (-x_face_r, y_dt_center + n_half),
        (-x_deep_r, y_dt_center + h_half),
    ]

    with BuildPart() as part:
        with BuildSketch(Plane.XY.offset(z_bottom)):
            with BuildLine():
                Polyline(*pts, close=True)
            make_face()
        extrude(amount=bar_height)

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

    L = float(params["total_depth_mm"])
    t_arm = float(params["a_arm_width_mm"])
    f_over = float(params["front_hook_overhang_mm"])
    r_over = float(params["rear_hook_overhang_mm"])
    boss_y = float(params["dovetail_head_y_mm"]) + 6.0

    y_f_arm_in = f_over + t_arm
    y_r_arm_in = L - r_over - t_arm

    y_b_center = y_r_arm_in - boss_y / 2.0
    y_c_center = y_f_arm_in + boss_y / 2.0

    part_a_l = build_part_a(params, "left")
    part_a_r = build_part_a(params, "right")
    part_b = build_dovetail_bar(
        params,
        y_dt_center=y_b_center,
        z_bottom=float(params["part_b_z_bottom_mm"]),
        bar_height=float(params["part_b_height_mm"]),
        bar_thickness=float(params["part_b_thickness_mm"]),
        label="part_B_rear_lock",
    )
    part_c = build_dovetail_bar(
        params,
        y_dt_center=y_c_center,
        z_bottom=float(params["part_c_z_bottom_mm"]),
        bar_height=float(params["part_c_height_mm"]),
        bar_thickness=float(params["part_c_thickness_mm"]),
        label="part_C_front_stop",
    )

    assembled = Compound(
        children=[part_a_l, part_a_r, part_b, part_c],
        label="P002_v003_tissue_hanger_assembled",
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
        "inner_tissue_depth_between_B_and_C_mm": round(
            (y_b_center - float(params["part_b_thickness_mm"]) / 2.0)
            - (y_c_center + float(params["part_c_thickness_mm"]) / 2.0),
            1,
        ),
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
