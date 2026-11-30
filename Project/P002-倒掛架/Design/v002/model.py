#!/usr/bin/env python3
"""P002 v002: Modular Open-Frame Under-Shelf Tissue Hanger (A + A + B + C).

Key upgrades from v001:
  1. Side anti-fall retention rail on Left A & Right A (creates an open '日'-shaped
     skeleton that prevents the tissue pack from slipping out sideways while
     dramatically stiffening the 260mm frame, still 100% support-free flat print).
  2. Part B upgraded to an internal vertical dovetail lock on the INNER face of
     the rear vertical arms (completely clears the outer rear inverted-J hook!):
     slide straight down from inside the U-opening before mounting on the shelf.
     Locks X (width), Y (rear push backed by solid rear arms), and Z (bottom stop
     + shelf underside top limit).
  3. Part C remains the mid-lower front J-slot quick-release stop (lift 8mm &
     pull forward; 72mm below shelf so zero interference).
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
REVISION = "v002"
SRC_DIR = PROJECT_DIR / "Design" / REVISION
OUT_DIR = PROJECT_DIR / "Exports" / REVISION
PREVIEW_DIR = PROJECT_DIR / "Preview" / REVISION


def build_part_a(params: dict, side: str) -> object:
    """Build Left or Right hanger frame A with side rail, inner rear dovetail socket, and front J-slot."""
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

    clr = float(params["joint_clearance_mm"])
    b_h = float(params["part_b_height_mm"])
    b_zb = float(params["part_b_z_bottom_mm"])
    dt_depth = float(params["dovetail_depth_mm"])
    dt_neck = float(params["dovetail_neck_y_mm"])
    dt_head = float(params["dovetail_head_y_mm"])

    c_t = float(params["part_c_thickness_mm"])
    c_zc = float(params["part_c_z_center_mm"])
    j_drop = float(params["j_slot_drop_mm"])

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
        # 1. Main U-frame side profile extruded along +X from x_min by t_x
        with BuildSketch(Plane.YZ.offset(x_min)):
            with BuildLine():
                Polyline(*profile_pts, close=True)
            make_face()
        extrude(amount=t_x)

        # 2. Horizontal side anti-fall retention rail (prevents tissue slipping out left/right!)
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

        # 4. Inner-side vertical dovetail socket block for Part B (on INNER side of rear arm!)
        #    Sits in Y in [y_r_arm_in - boss_y, y_r_arm_in], completely inside the U-opening
        #    so Part B slides straight down from above with ZERO interference with the outer rear J-hook!
        boss_y = dt_head + 6.0  # 13.5mm deep along Y
        boss_x = dt_depth + 4.0  # 10mm inward from x_inner
        socket_floor_t = 4.0
        boss_z_bot = b_zb - socket_floor_t
        boss_z_top = b_zb + b_h
        boss_z_h = boss_z_top - boss_z_bot

        boss_x_center = x_inner + inward_sign * (boss_x / 2.0)
        boss_y_center = y_r_arm_in - boss_y / 2.0 + 0.5
        boss_z_center = (boss_z_bot + boss_z_top) / 2.0
        with Locations((boss_x_center, boss_y_center, boss_z_center)):
            Box(boss_x, boss_y + 1.0, boss_z_h)

        #    Cut vertical dovetail channel from Z = b_zb up through Z = boss_z_top + 2 (open at top, closed floor at b_zb)
        #    Dovetail cross-section in XY plane:
        #      - Narrow neck at inner face (x_socket_face = x_inner + inward_sign * boss_x)
        #      - Wider head deeper inside the boss (toward x_inner) -> locks X width AND Y push!
        x_face = x_inner + inward_sign * boss_x
        x_deep = x_face - inward_sign * (dt_depth + clr)
        y_dt_center = y_r_arm_in - boss_y / 2.0
        n_half = (dt_neck + clr) / 2.0
        h_half = (dt_head + clr) / 2.0

        dt_pts = [
            (x_face + inward_sign * 1.0, y_dt_center - n_half),
            (x_face, y_dt_center - n_half),
            (x_deep, y_dt_center - h_half),
            (x_deep, y_dt_center + h_half),
            (x_face, y_dt_center + n_half),
            (x_face + inward_sign * 1.0, y_dt_center + n_half),
        ]
        with BuildSketch(Plane.XY.offset(b_zb)):
            with BuildLine():
                Polyline(*dt_pts, close=True)
            make_face()
        extrude(amount=b_h + 4.0, mode=Mode.SUBTRACT)

        # 5. Front J-slot on the front vertical arm (mid-lower section, Z = c_zc)
        boss_len_y = 11.0
        boss_h = 26.0
        boss_y_center_f = y_f_arm_out - boss_len_y / 2.0 + 0.5
        with Locations((x_mid, boss_y_center_f, c_zc)):
            Box(t_x, boss_len_y + 1.0, boss_h)

        slot_h = c_t + clr + 0.5
        entry_z = c_zc + 4.5
        entry_y_start = y_f_arm_out - boss_len_y - 1.0
        entry_y_end = y_f_arm_out - 2.0
        with Locations((x_mid, (entry_y_start + entry_y_end) / 2.0, entry_z)):
            Box(t_x + 2.0, entry_y_end - entry_y_start, slot_h, mode=Mode.SUBTRACT)

        pocket_y_w = c_t + clr + 0.4
        pocket_y_center = entry_y_end - pocket_y_w / 2.0
        pocket_z_top = entry_z + slot_h / 2.0
        pocket_z_bot = entry_z - j_drop - slot_h / 2.0
        with Locations((x_mid, pocket_y_center, (pocket_z_top + pocket_z_bot) / 2.0)):
            Box(t_x + 2.0, pocket_y_w, pocket_z_top - pocket_z_bot, mode=Mode.SUBTRACT)

    p = part.part
    p.label = f"part_A_{side}"
    return p


def build_part_b(params: dict) -> object:
    """Build Part B: Rear stop plate with left/right male dovetail tenons that lock into A's inner sockets."""
    L = float(params["total_depth_mm"])
    W = float(params["inner_width_mm"])
    t_arm = float(params["a_arm_width_mm"])
    r_over = float(params["rear_hook_overhang_mm"])

    b_h = float(params["part_b_height_mm"])
    b_t = float(params["part_b_thickness_mm"])
    b_zb = float(params["part_b_z_bottom_mm"])
    dt_depth = float(params["dovetail_depth_mm"])
    dt_neck = float(params["dovetail_neck_y_mm"])
    dt_head = float(params["dovetail_head_y_mm"])

    y_r_arm_in = L - r_over - t_arm
    boss_y = dt_head + 6.0
    boss_x = dt_depth + 4.0
    y_dt_center = y_r_arm_in - boss_y / 2.0

    # Inner span between the two socket faces
    x_face_r = W / 2.0 - boss_x
    x_deep_r = x_face_r + dt_depth

    n_half = dt_neck / 2.0
    h_half = dt_head / 2.0
    plate_half = b_t / 2.0

    # Single continuous XY cross-section extruded vertically from Z = b_zb by b_h
    # Left dovetail -> center rear-stop plate -> Right dovetail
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
        with BuildSketch(Plane.XY.offset(b_zb)):
            with BuildLine():
                Polyline(*pts, close=True)
            make_face()
        extrude(amount=b_h)

    p = part.part
    p.label = "part_B_rear_lock"
    return p


def build_part_c(params: dict) -> object:
    """Build Part C: Front quick-release stop bar resting inside the mid-lower J-slots."""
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

    end_cap = 5.0
    total_x = W + 2.0 * t_x + 2.0 * end_cap

    with BuildPart() as part:
        with Locations((0.0, pocket_y_center, bar_z_center)):
            Box(total_x, c_t, c_t)

        paddle_x = W - 2.0
        with Locations((0.0, pocket_y_center - 1.5, bar_z_center - (c_h - c_t) / 2.0)):
            Box(paddle_x, c_t, c_h)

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
        label="P002_v002_tissue_hanger_assembled",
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
        "checks": checks,
        "verified": all(checks.values()),
        "verification_limits": [
            "Front/rear hook drops & gaps use placeholder dimensions; verify shelf fit with test print before final print"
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
