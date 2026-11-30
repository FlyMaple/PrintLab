#!/usr/bin/env python3
"""P002 v006: Modular Open-Frame Tissue Hanger + Minimalist Front Cover Plate D.

Key upgrade from v005:
  - Added Part D (`part_D_front_cover`): a clean, rounded-rectangle minimalist
    front face plate that completely hides Part C, the horizontal dovetail rail
    entries, and the tissue pack end so the front view is a sleek flat surface.
  - Part D plugs directly into the front horizontal dovetail openings via two
    integrated rear dovetail plugs (12mm deep). Pull straight forward to remove
    (zero vertical lift -> clears shelf & front hook cleanly) and prints face-down
    on the textured PEI plate with 0 supports!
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
    RectangleRounded,
    export_step,
    export_stl,
    extrude,
    make_face,
)

PROJECT_DIR = Path(__file__).resolve().parents[2]
REVISION = "v006"
SRC_DIR = PROJECT_DIR / "Design" / REVISION
OUT_DIR = PROJECT_DIR / "Exports" / REVISION
PREVIEW_DIR = PROJECT_DIR / "Preview" / REVISION


def build_part_a(params: dict, side: str) -> object:
    """Build Left or Right hanger frame A with continuous front-entry horizontal dovetail rail."""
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
        with BuildSketch(Plane.YZ.offset(x_min)):
            with BuildLine():
                Polyline(*profile_pts, close=True)
            make_face()
        extrude(amount=t_x)

        rail_total_x = t_x + rail_boss_x
        rail_x_center = (x_wall_out + x_rail_face) / 2.0
        rail_y_start = y_f_arm_out
        rail_y_end = y_r_arm_out
        with Locations((rail_x_center, (rail_y_start + rail_y_end) / 2.0, rail_zc)):
            Box(rail_total_x, rail_y_end - rail_y_start, rail_h)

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
        with BuildSketch(cut_plane) as sk:
            with BuildLine():
                Polyline(*dt_pts_local, close=True)
            make_face()
        extrude(sk.sketch, amount=y_cut_len, mode=Mode.SUBTRACT)

        lip_len_y = y_r_arm_out - y_f_arm_out
        lip_y_center = (y_f_arm_out + y_r_arm_out) / 2.0
        lip_z_center = z_outer_bot + lip_t / 2.0
        lip_x_center = x_wall_in + inward_sign * (lip_w / 2.0)
        with Locations((lip_x_center, lip_y_center, lip_z_center)):
            Box(lip_w, lip_len_y, lip_t)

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
    d_top_z = float(params["part_d_top_z_mm"])  # clears front hook drop (-16mm -> starts at -17mm)
    d_bot_z = -H - lip_t
    d_radius = float(params["part_d_corner_radius_mm"])
    plug_len = float(params["part_d_plug_length_y_mm"])

    # Full outer width covers Left A and Right A flush
    total_w = W_clear + 2.0 * (rail_boss_x + t_x)
    plate_h = d_top_z - d_bot_z
    plate_zc = (d_top_z + d_bot_z) / 2.0

    # Front cover sits flush against front arm outer face (Y = f_over), extending forward to Y = f_over - d_thick
    y_front = f_over - d_thick
    y_back = f_over

    # Plane with normal +Y (local X = +X, local Y = -Z)
    front_plane = Plane(origin=(0.0, y_front, 0.0), x_dir=(1, 0, 0), z_dir=(0, 1, 0))
    back_plane = Plane(origin=(0.0, y_back, 0.0), x_dir=(1, 0, 0), z_dir=(0, 1, 0))

    x_face_r = W_clear / 2.0
    x_deep_r = x_face_r + dt_depth
    n_half = dt_neck / 2.0
    h_half = dt_head / 2.0

    with BuildPart() as part:
        # 1. Clean minimalist rounded front plate
        with BuildSketch(front_plane) as sk_plate:
            with Locations((0.0, -plate_zc)):
                RectangleRounded(total_w, plate_h, radius=d_radius)
        extrude(sk_plate.sketch, amount=d_thick)

        # 2. Twin rear dovetail plugs extending +Y into Left A & Right A horizontal rail openings
        with BuildSketch(back_plane) as sk_plugs:
            for sign in (-1.0, 1.0):
                # Plug trapezoid sits inside the rail dovetail channel
                x0 = sign * (x_face_r - 1.5)  # slight inward foot anchored to plate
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
        label="P002_v006_hanger_with_front_cover_D",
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
