#!/usr/bin/env python3
"""P002 v007: Rounded Minimalist Modular Tissue Hanger (A+A+B+C+D).

Key upgrades from v006:
  1. Rounded Part A profile: R8 outer bottom corners (front & rear) and R2 inner/hook
     fillets so Part A blends seamlessly with Part D's R8 rounded silhouette, plus
     a clean R4 outer-bottom edge fillet along Y so A never pokes past D's corners.
  2. Extended bottom L-lip (`shelf_lip_width_mm = 34mm`, extending 27mm past the
     inner rail face on each side, leaving a clean 56mm central dispensing slot)
     with rounded inner edges so tissue packs sit super flat and dispense smoothly.
  3. Subtle R1.2 edge chamfer/fillet on Part D's front perimeter for a refined touch.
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
    Axis,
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
    RectangleRounded,
    export_step,
    export_stl,
    extrude,
    fillet,
    make_face,
)

PROJECT_DIR = Path(__file__).resolve().parents[2]
REVISION = "v007"
SRC_DIR = PROJECT_DIR / "Design" / REVISION
OUT_DIR = PROJECT_DIR / "Exports" / REVISION
PREVIEW_DIR = PROJECT_DIR / "Preview" / REVISION


def build_part_a(params: dict, side: str) -> object:
    """Build Left or Right hanger frame A with rounded profile, extended L-lip, and horizontal dovetail rail."""
    L = float(params["total_depth_mm"])
    W_clear = float(params["clear_tissue_width_mm"])
    H = float(params["inner_height_mm"])
    t_x = float(params["a_wall_thickness_mm"])
    t_arm = float(params["a_arm_width_mm"])
    r_out_bot = float(params["a_outer_bottom_fillet_mm"])
    r_inner = float(params["a_inner_fillet_mm"])

    lip_w = float(params["shelf_lip_width_mm"])
    lip_t = float(params["shelf_lip_thickness_mm"])

    f_over = float(params["front_hook_overhang_mm"])
    f_drop = float(params["front_hook_drop_mm"])
    f_tip = float(params["front_hook_tip_thickness_mm"])

    r_over = float(params["rear_hook_overhang_mm"])
    r_drop = float(params["rear_hook_drop_mm"])
    r_tip = float(params["rear_hook_tip_thickness_mm"])

    rail_zc = float(params["rail_z_center_mm"])
    rail_h = float(params["rail_height_mm"])
    rail_boss_x = float(params["rail_inner_boss_x_mm"])

    dt_depth = float(params["dovetail_depth_x_mm"])
    dt_neck = float(params["dovetail_neck_z_mm"])
    dt_head = float(params["dovetail_head_z_mm"])
    clr = float(params["slide_clearance_mm"])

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

    inward_sign = 1.0 if side == "left" else -1.0
    x_rail_face = -inward_sign * (W_clear / 2.0)
    x_wall_in = x_rail_face - inward_sign * rail_boss_x
    x_wall_out = x_wall_in - inward_sign * t_x
    x_min = min(x_wall_in, x_wall_out)

    with BuildPart() as part:
        # 1. Main U-frame side profile with smooth 2D fillets on YZ plane
        with BuildSketch(Plane.YZ.offset(x_min)) as sk_prof:
            with BuildLine():
                Polyline(*profile_pts, close=True)
            make_face()
            # Fillet the two outer bottom corners (front & rear) with R8 to match Part D
            outer_bot_verts = [
                v for v in sk_prof.vertices()
                if abs(v.Z - z_outer_bot) < 0.1
            ]
            if outer_bot_verts:
                fillet(outer_bot_verts, radius=r_out_bot)
            # Fillet inner bottom corners & top hook outer corners with R2 for strength and clean aesthetics
            other_verts = [
                v for v in sk_prof.vertices()
                if (abs(v.Z - z_inner_bot) < 0.1)
                or (abs(v.Z - z_top) < 0.1 and (abs(v.Y) < 0.1 or abs(v.Y - L) < 0.1 or abs(v.Y - y_f_arm_in) < 0.1 or abs(v.Y - y_r_arm_in) < 0.1))
            ]
            if other_verts:
                fillet(other_verts, radius=r_inner)
        extrude(sk_prof.sketch, amount=t_x)

        # 2. Horizontal side rail beam (flush with front arm to rear arm)
        rail_total_x = t_x + rail_boss_x
        rail_x_center = (x_wall_out + x_rail_face) / 2.0
        rail_y_start = y_f_arm_out
        rail_y_end = y_r_arm_out
        with Locations((rail_x_center, (rail_y_start + rail_y_end) / 2.0, rail_zc)):
            Box(rail_total_x, rail_y_end - rail_y_start, rail_h)

        # 3. Cut continuous HORIZONTAL dovetail channel along +Y (open at front, closed at rear)
        x_deep = x_rail_face - inward_sign * (dt_depth + clr)
        n_half = (dt_neck + clr) / 2.0
        h_half = (dt_head + clr) / 2.0

        y_cut_start = y_f_arm_out - 2.0
        y_cut_len = y_r_arm_in - y_cut_start
        cut_plane = Plane(origin=(0.0, y_cut_start, 0.0), x_dir=(1, 0, 0), z_dir=(0, 1, 0))

        dt_pts_local = [
            (x_rail_face + inward_sign * 1.0, -(rail_zc - n_half)),
            (x_rail_face, -(rail_zc - n_half)),
            (x_deep, -(rail_zc - h_half)),
            (x_deep, -(rail_zc + h_half)),
            (x_rail_face, -(rail_zc + n_half)),
            (x_rail_face + inward_sign * 1.0, -(rail_zc + n_half)),
        ]
        with BuildSketch(cut_plane) as sk_dt:
            with BuildLine():
                Polyline(*dt_pts_local, close=True)
            make_face()
        extrude(sk_dt.sketch, amount=y_cut_len, mode=Mode.SUBTRACT)

        # 4. Extended bottom inward L-lip with rounded front/rear corners (matches R8 bottom profile!)
        lip_y_start = y_f_arm_out + r_out_bot
        lip_y_end = y_r_arm_out - r_out_bot
        lip_len_y = lip_y_end - lip_y_start
        lip_y_center = (lip_y_start + lip_y_end) / 2.0
        lip_x_center = x_wall_in + inward_sign * (lip_w / 2.0)

        with BuildSketch(Plane.XY.offset(z_outer_bot)) as sk_lip:
            with Locations((lip_x_center, lip_y_center)):
                RectangleRounded(lip_w, lip_len_y, radius=4.0)
        extrude(sk_lip.sketch, amount=lip_t)

        # 5. Subtle outer-bottom edge fillet along Y so Part A's outer bottom edge blends smoothly with Part D's R8 corner
        outer_bot_y_edges = [
            e for e in part.edges().filter_by(Axis.Y)
            if abs(e.center().X - x_wall_out) < 0.2 and abs(e.center().Z - z_outer_bot) < 0.2
        ]
        if outer_bot_y_edges:
            fillet(outer_bot_y_edges, radius=4.0)

    p = part.part
    p.label = f"part_A_{side}"
    return p


def build_sliding_bar(
    params: dict,
    y_center: float,
    bar_height: float,
    bar_thickness_y: float,
    label: str,
) -> object:
    """Build a horizontal sliding dovetail stop bar (Part B or Part C)."""
    W_clear = float(params["clear_tissue_width_mm"])
    rail_zc = float(params["rail_z_center_mm"])
    dt_depth = float(params["dovetail_depth_x_mm"])
    dt_neck = float(params["dovetail_neck_z_mm"])
    dt_head = float(params["dovetail_head_z_mm"])

    x_face_r = W_clear / 2.0
    x_deep_r = x_face_r + dt_depth

    n_half = dt_neck / 2.0
    h_half = dt_head / 2.0
    bar_half = bar_height / 2.0

    y_start = y_center - bar_thickness_y / 2.0
    bar_plane = Plane(origin=(0.0, y_start, 0.0), x_dir=(1, 0, 0), z_dir=(0, 1, 0))

    pts_local = [
        (-x_deep_r, -(rail_zc - h_half)),
        (-x_face_r, -(rail_zc - n_half)),
        (-x_face_r + 1.0, -(rail_zc - bar_half)),
        (x_face_r - 1.0, -(rail_zc - bar_half)),
        (x_face_r, -(rail_zc - n_half)),
        (x_deep_r, -(rail_zc - h_half)),
        (x_deep_r, -(rail_zc + h_half)),
        (x_face_r, -(rail_zc + n_half)),
        (x_face_r - 1.0, -(rail_zc + bar_half)),
        (-x_face_r + 1.0, -(rail_zc + bar_half)),
        (-x_face_r, -(rail_zc + n_half)),
        (-x_deep_r, -(rail_zc + h_half)),
    ]

    with BuildPart() as part:
        with BuildSketch(bar_plane) as sk:
            with BuildLine():
                Polyline(*pts_local, close=True)
            make_face()
        extrude(sk.sketch, amount=bar_thickness_y)

    p = part.part
    p.label = label
    return p


def build_part_d(params: dict) -> object:
    """Build Part D: Minimalist rounded front cover plate with twin rear dovetail plugs."""
    W_clear = float(params["clear_tissue_width_mm"])
    H = float(params["inner_height_mm"])
    t_x = float(params["a_wall_thickness_mm"])
    lip_t = float(params["shelf_lip_thickness_mm"])
    f_over = float(params["front_hook_overhang_mm"])
    rail_zc = float(params["rail_z_center_mm"])
    rail_boss_x = float(params["rail_inner_boss_x_mm"])

    dt_depth = float(params["dovetail_depth_x_mm"])
    dt_neck = float(params["dovetail_neck_z_mm"])
    dt_head = float(params["dovetail_head_z_mm"])

    d_thick = float(params["part_d_thickness_y_mm"])
    d_top_z = float(params["part_d_top_z_mm"])
    d_bot_z = -H - lip_t
    d_radius = float(params["part_d_corner_radius_mm"])
    d_edge_r = float(params["part_d_edge_fillet_mm"])
    plug_len = float(params["part_d_plug_length_y_mm"])

    total_w = W_clear + 2.0 * (rail_boss_x + t_x)
    plate_h = d_top_z - d_bot_z
    plate_zc = (d_top_z + d_bot_z) / 2.0

    y_front = f_over - d_thick
    y_back = f_over

    front_plane = Plane(origin=(0.0, y_front, 0.0), x_dir=(1, 0, 0), z_dir=(0, 1, 0))
    back_plane = Plane(origin=(0.0, y_back, 0.0), x_dir=(1, 0, 0), z_dir=(0, 1, 0))

    x_face_r = W_clear / 2.0
    x_deep_r = x_face_r + dt_depth
    n_half = dt_neck / 2.0
    h_half = dt_head / 2.0

    with BuildPart() as part:
        with BuildSketch(front_plane) as sk_plate:
            with Locations((0.0, -plate_zc)):
                RectangleRounded(total_w, plate_h, radius=d_radius)
        extrude(sk_plate.sketch, amount=d_thick)

        # Soft fillet on front perimeter edges
        front_edges = [
            e for e in part.edges()
            if abs(e.center().Y - y_front) < 0.1
        ]
        if front_edges:
            fillet(front_edges, radius=d_edge_r)

        # Twin rear dovetail plugs
        with BuildSketch(back_plane) as sk_plugs:
            for sign in (-1.0, 1.0):
                x0 = sign * (x_face_r - 1.5)
                x1 = sign * x_face_r
                x2 = sign * x_deep_r
                pts = [
                    (x0, -(rail_zc - n_half)),
                    (x1, -(rail_zc - n_half)),
                    (x2, -(rail_zc - h_half)),
                    (x2, -(rail_zc + h_half)),
                    (x1, -(rail_zc + n_half)),
                    (x0, -(rail_zc + n_half)),
                ]
                with BuildLine():
                    Polyline(*pts, close=True)
                make_face()
        extrude(sk_plugs.sketch, amount=plug_len)

    p = part.part
    p.label = "part_D_front_cover"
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
    part_b = build_sliding_bar(
        params,
        y_center=float(params["part_b_y_center_mm"]),
        bar_height=float(params["part_b_height_mm"]),
        bar_thickness_y=float(params["part_b_thickness_y_mm"]),
        label="part_B_rear_lock",
    )
    part_c = build_sliding_bar(
        params,
        y_center=float(params["part_c_y_center_mm"]),
        bar_height=float(params["part_c_height_mm"]),
        bar_thickness_y=float(params["part_c_thickness_y_mm"]),
        label="part_C_front_stop",
    )
    part_d = build_part_d(params)

    assembled = Compound(
        children=[part_a_l, part_a_r, part_b, part_c, part_d],
        label="P002_v007_rounded_hanger_with_cover_D",
    )
    if not assembled.is_valid:
        raise RuntimeError("Assembled CAD compound is not valid")

    stl_path = OUT_DIR / "model.stl"
    step_path = OUT_DIR / "model.step"
    threemf_path = OUT_DIR / "model.3mf"
    glb_path = OUT_DIR / "model.glb"

    export_stl(assembled, str(stl_path), tolerance=0.04, angular_tolerance=0.1)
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

    lip_past_rail = float(params["shelf_lip_width_mm"]) - float(params["rail_inner_boss_x_mm"])
    dispense_gap = float(params["clear_tissue_width_mm"]) - 2.0 * lip_past_rail

    build_data = {
        "engine": "build123d",
        "revision": REVISION,
        "built_at": datetime.now(timezone.utc).isoformat(),
        "units": {"parameters": "mm", "geometry_engine": "mm", "stl": "mm", "3mf": "mm", "glb": "m"},
        "dimensions_mm": [round(float(x), 3) for x in ext],
        "volume_mm3": round(float(mesh.volume), 3),
        "estimated_pla_grams": round(float(mesh.volume) * 0.00124 * 0.35, 1),
        "bottom_dispensing_gap_mm": round(dispense_gap, 1),
        "parts": [
            "part_A_left",
            "part_A_right",
            "part_B_rear_lock",
            "part_C_front_stop",
            "part_D_front_cover",
        ],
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
