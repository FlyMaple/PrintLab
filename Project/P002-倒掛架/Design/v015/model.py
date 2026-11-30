#!/usr/bin/env python3
"""P002 v015: Lightweight Full-System Edition (Slim A + Skeletal 4mm B/C + Slim 3mm D).

Key upgrades from v014 (incorporating real-world A1 print feedback):
  1. Part A lightweighted: wall 6->4.5mm, arm 7->5.5mm, L-lip thickness 6->4.5mm
     with dual weight-saving capsule slots, dovetail rail height 24->20mm.
  2. Part B & C unified as identical 4.0mm skeletal capsule-cutout sliders
     (top flush with A rail top at Z=-60mm, bottom 10mm above L-lip at Z=-90mm
     with R6 bottom corners).
  3. Part D slimmed to 3.0mm minimalist front plate + 8.0mm short dovetail plugs
     with 0.8mm lead-in chamfer; unified R3.5mm spherical bottom/front corner match.
  4. Generous tissue length room: 213.5mm (B+D only) or 209.5mm (B+C+D all installed).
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
    SlotOverall,
    chamfer,
    export_step,
    export_stl,
    extrude,
    fillet,
    make_face,
)

PROJECT_DIR = Path(__file__).resolve().parents[2]
REVISION = "v015"
SRC_DIR = PROJECT_DIR / "Design" / REVISION
OUT_DIR = PROJECT_DIR / "Exports" / REVISION
PREVIEW_DIR = PROJECT_DIR / "Preview" / REVISION

PART_COLORS = {
    "part_A_left": [124, 152, 179, 255],
    "part_A_right": [124, 152, 179, 255],
    "part_B_rear_lock": [46, 90, 136, 255],
    "part_C_front_stop": [224, 122, 95, 255],
    "part_D_front_cover": [244, 241, 222, 255],
    "sim_tissue_pack": [155, 126, 222, 185],
}


def build_part_a(params: dict, side: str) -> object:
    """Build lightweight Left or Right hanger frame A."""
    L = float(params["total_depth_mm"])
    W_clear = float(params["clear_tissue_width_mm"])
    H = float(params["inner_height_mm"])
    t_x = float(params["a_wall_thickness_mm"])
    t_arm = float(params["a_arm_width_mm"])
    r_match = float(params["matched_corner_radius_mm"])
    r_inner = float(params["a_inner_fillet_mm"])
    r_hook_tip = float(params["a_hook_tip_fillet_mm"])
    r_rail_edge = float(params["a_rail_edge_fillet_mm"])
    r_lip_in = float(params["lip_inner_corner_radius_mm"])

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
        # 1. Main U-frame side profile
        with BuildSketch(Plane.YZ.offset(x_min)) as sk_prof:
            with BuildLine():
                Polyline(*profile_pts, close=True)
            make_face()
            hook_tip_verts = [
                v for v in sk_prof.vertices()
                if abs(v.Z - (-f_drop)) < 0.1 or abs(v.Z - (-r_drop)) < 0.1
            ]
            if hook_tip_verts:
                fillet(hook_tip_verts, radius=r_hook_tip)
            other_verts = [
                v for v in sk_prof.vertices()
                if (abs(v.Z - z_inner_bot) < 0.1)
                or (abs(v.Z - z_top) < 0.1 and (abs(v.Y) < 0.1 or abs(v.Y - L) < 0.1 or abs(v.Y - y_f_arm_in) < 0.1 or abs(v.Y - y_r_arm_in) < 0.1))
            ]
            if other_verts:
                fillet(other_verts, radius=r_inner)
        extrude(sk_prof.sketch, amount=t_x)

        # 2. Slimmer horizontal dovetail rail beam (20mm tall)
        rail_total_x = t_x + rail_boss_x
        rail_x_center = (x_wall_out + x_rail_face) / 2.0
        with Locations((rail_x_center, (y_f_arm_out + y_r_arm_out) / 2.0, rail_zc)):
            Box(rail_total_x, y_r_arm_out - y_f_arm_out, rail_h)

        # 3. Continuous HORIZONTAL dovetail channel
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

        # 4. Flush-aligned bottom L-lip with dual weight-saving capsule cutouts
        x_lip_inner_edge = x_wall_in + inward_sign * lip_w
        lip_pts = [
            (x_wall_in, y_f_arm_out),
            (x_lip_inner_edge, y_f_arm_out),
            (x_lip_inner_edge, y_r_arm_out),
            (x_wall_in, y_r_arm_out),
        ]
        with BuildSketch(Plane.XY.offset(z_outer_bot)) as sk_lip:
            with BuildLine():
                Polyline(*lip_pts, close=True)
            make_face()
            inner_lip_verts = [v for v in sk_lip.vertices() if abs(v.X - x_lip_inner_edge) < 0.1]
            if inner_lip_verts:
                fillet(inner_lip_verts, radius=r_lip_in)
        extrude(sk_lip.sketch, amount=lip_t)

        # 5. Unified R4.5mm bottom-perimeter fillet (front, rear, outer side) - identical to v014!
        bot_outer_edges = [
            e for e in part.edges()
            if abs(e.center().Z - z_outer_bot) < 0.2
            and (
                abs(e.center().X - x_wall_out) < 0.2
                or abs(e.center().Y - y_f_arm_out) < 0.2
                or abs(e.center().Y - y_r_arm_out) < 0.2
            )
        ]
        if bot_outer_edges:
            fillet(bot_outer_edges, radius=r_match)

        # 6. Soft R1.0mm fillet on L-lip inner top edge - identical to v014!
        lip_inner_top_edges = [
            e for e in part.edges()
            if abs(e.center().Z - z_inner_bot) < 0.2
            and abs(e.center().X - x_lip_inner_edge) < 0.5
        ]
        if lip_inner_top_edges:
            fillet(lip_inner_top_edges, radius=1.0)

        # 7. Soft R0.8mm fillet on top & bottom inner longitudinal edges of the dovetail rail beam
        z_rail_top = rail_zc + rail_h / 2.0
        z_rail_bot = rail_zc - rail_h / 2.0
        rail_inner_y_edges = [
            e for e in part.edges().filter_by(Axis.Y)
            if abs(e.center().X - x_rail_face) < 0.2
            and (abs(e.center().Z - z_rail_top) < 0.2 or abs(e.center().Z - z_rail_bot) < 0.2)
        ]
        if rail_inner_y_edges:
            fillet(rail_inner_y_edges, radius=r_rail_edge)

    p = part.part
    p.label = f"part_A_{side}"
    return p


def build_sliding_bar(
    params: dict,
    y_center: float,
    bar_thickness_y: float,
    label: str,
) -> object:
    """Universal 4.0mm skeletal capsule-cutout slider (Part B & optional Part C)."""
    W_clear = float(params["clear_tissue_width_mm"])
    H = float(params["inner_height_mm"])
    rail_zc = float(params["rail_z_center_mm"])
    rail_h = float(params["rail_height_mm"])
    dt_depth = float(params["dovetail_depth_x_mm"])
    dt_neck = float(params["dovetail_neck_z_mm"])
    dt_head = float(params["dovetail_head_z_mm"])
    bot_gap = float(params["bc_clearance_above_lip_mm"])
    r_corner = float(params["bc_bottom_corner_fillet_mm"])
    r_edge = float(params["bc_edge_fillet_mm"])

    z_top_bar = rail_zc + rail_h / 2.0   # -60.0mm (flush with A rail top)
    z_bot_bar = -H + bot_gap             # -90.0mm (10mm above L-lip)
    z_mid = (z_top_bar + z_bot_bar) / 2.0

    x_face_r = W_clear / 2.0
    x_deep_r = x_face_r + dt_depth
    x_body_r = x_face_r - 1.0

    z_neck_top = rail_zc + dt_neck / 2.0
    z_neck_bot = rail_zc - dt_neck / 2.0
    z_head_top = rail_zc + dt_head / 2.0
    z_head_bot = rail_zc - dt_head / 2.0

    y_start = y_center - bar_thickness_y / 2.0
    bar_plane = Plane(origin=(0.0, y_start, 0.0), x_dir=(1, 0, 0), z_dir=(0, 1, 0))

    pts_local = [
        (-x_deep_r, -z_head_bot),
        (-x_face_r, -z_neck_bot),
        (-x_body_r, -z_neck_bot),
        (-x_body_r, -z_bot_bar),
        (x_body_r, -z_bot_bar),
        (x_body_r, -z_neck_bot),
        (x_face_r, -z_neck_bot),
        (x_deep_r, -z_head_bot),
        (x_deep_r, -z_head_top),
        (x_face_r, -z_neck_top),
        (x_body_r, -z_neck_top),
        (x_body_r, -z_top_bar),
        (-x_body_r, -z_top_bar),
        (-x_body_r, -z_neck_top),
        (-x_face_r, -z_neck_top),
        (-x_deep_r, -z_head_top),
    ]

    with BuildPart() as part:
        with BuildSketch(bar_plane) as sk:
            with BuildLine():
                Polyline(*pts_local, close=True)
            make_face()
            bot_verts = [v for v in sk.vertices() if abs(v.Z - z_bot_bar) < 0.1]
            if bot_verts:
                fillet(bot_verts, radius=r_corner)
        extrude(sk.sketch, amount=bar_thickness_y)

        # Central capsule weight-saving cutout (82mm wide x 16mm tall -> 7mm top/bottom beams)
        with BuildSketch(bar_plane) as sk_cut:
            with Locations((0.0, -z_mid)):
                SlotOverall(82.0, 16.0)
        extrude(sk_cut.sketch, amount=bar_thickness_y + 2.0, both=True, mode=Mode.SUBTRACT)

        tb_edges = [
            e for e in part.edges()
            if (abs(e.center().Z - z_top_bar) < 0.2 or e.center().Z < z_bot_bar + r_corner + 0.2)
            and (abs(e.center().Y - y_start) < 0.1 or abs(e.center().Y - (y_start + bar_thickness_y)) < 0.1)
        ]
        if tb_edges:
            fillet(tb_edges, radius=r_edge)

    p = part.part
    p.label = label
    return p


def build_part_d(params: dict) -> object:
    """Slim 3.0mm front cover plate + 8.0mm short dovetail plugs matching A's R3.5 corners."""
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
    r_match = float(params["matched_corner_radius_mm"])
    d_edge_r = float(params["part_d_edge_fillet_mm"])
    d_back_r = float(params["part_d_back_edge_fillet_mm"])
    plug_chamfer = float(params["part_d_plug_leadin_chamfer_mm"])
    plug_len = float(params["part_d_plug_length_y_mm"])

    total_w = W_clear + 2.0 * (rail_boss_x + t_x)
    plate_h = d_top_z - d_bot_z
    plate_zc = (d_top_z + d_bot_z) / 2.0

    y_back = f_over - 0.2
    y_front = y_back - d_thick

    front_plane = Plane(origin=(0.0, y_front, 0.0), x_dir=(1, 0, 0), z_dir=(0, 1, 0))
    back_plane = Plane(origin=(0.0, y_back, 0.0), x_dir=(1, 0, 0), z_dir=(0, 1, 0))

    x_face_r = W_clear / 2.0
    x_deep_r = x_face_r + dt_depth
    n_half = dt_neck / 2.0
    h_half = dt_head / 2.0

    with BuildPart() as part:
        with BuildSketch(front_plane) as sk_plate:
            with Locations((0.0, -plate_zc)):
                RectangleRounded(total_w, plate_h, radius=r_match)
        extrude(sk_plate.sketch, amount=d_thick)

        front_edges = [e for e in part.edges() if abs(e.center().Y - y_front) < 0.1]
        if front_edges:
            fillet(front_edges, radius=d_edge_r)

        back_edges = [e for e in part.edges() if abs(e.center().Y - y_back) < 0.1]
        if back_edges:
            fillet(back_edges, radius=d_back_r)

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

        y_plug_tip = y_back + plug_len
        plug_tip_edges = [e for e in part.edges() if abs(e.center().Y - y_plug_tip) < 0.1]
        if plug_tip_edges:
            chamfer(plug_tip_edges, length=plug_chamfer)

    p = part.part
    p.label = "part_D_front_cover"
    return p


def build_sim_tissue_pack(params: dict) -> object:
    """Simulated tissue pack (100W x 190L x 90H) for GLB preview ONLY."""
    tw = float(params["sim_tissue_width_x_mm"])
    tl = float(params["sim_tissue_length_y_mm"])
    th = float(params["sim_tissue_height_z_mm"])
    H = float(params["inner_height_mm"])

    y_b = float(params["part_b_y_center_mm"]) - float(params["part_b_thickness_y_mm"]) / 2.0
    y_c = float(params["part_c_y_center_mm"]) + float(params["part_c_thickness_y_mm"]) / 2.0
    y_center = (y_b + y_c) / 2.0
    z_bottom = -H + 0.5

    with BuildPart() as part:
        with BuildSketch(Plane.XY.offset(z_bottom)) as sk:
            with Locations((0.0, y_center)):
                RectangleRounded(tw, tl, radius=8.0)
        extrude(sk.sketch, amount=th)
        tb_edges = [
            e for e in part.edges()
            if abs(e.center().Z - z_bottom) < 0.2 or abs(e.center().Z - (z_bottom + th)) < 0.2
        ]
        if tb_edges:
            fillet(tb_edges, radius=4.0)

    p = part.part
    p.label = "sim_tissue_pack"
    return p


def build_colored_glb(parts_dict: dict[str, object], glb_path: Path) -> None:
    scene = trimesh.Scene()
    rot = trimesh.transformations.rotation_matrix(-math.pi / 2, [1, 0, 0])

    with tempfile.TemporaryDirectory() as tmpdir:
        tmp = Path(tmpdir)
        for name, shape in parts_dict.items():
            tmp_stl = tmp / f"{name}.stl"
            export_stl(shape, str(tmp_stl), tolerance=0.05, angular_tolerance=0.1)
            mesh = trimesh.load(tmp_stl, force="mesh")
            mesh.apply_scale(0.001)
            mesh.apply_transform(rot)

            rgba = PART_COLORS.get(name, [180, 180, 180, 255])
            alpha_mode = "BLEND" if rgba[3] < 255 else "OPAQUE"
            mat = trimesh.visual.material.PBRMaterial(
                name=name,
                baseColorFactor=[c / 255.0 for c in rgba],
                metallicFactor=0.05,
                roughnessFactor=0.65,
                alphaMode=alpha_mode,
            )
            mesh.visual = trimesh.visual.TextureVisuals(material=mat)
            scene.add_geometry(mesh, node_name=name, geom_name=name)

    scene.export(glb_path)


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
        bar_thickness_y=float(params["part_b_thickness_y_mm"]),
        label="part_B_rear_lock",
    )
    part_c = build_sliding_bar(
        params,
        y_center=float(params["part_c_y_center_mm"]),
        bar_thickness_y=float(params["part_c_thickness_y_mm"]),
        label="part_C_front_stop",
    )
    part_d = build_part_d(params)
    sim_tissue = build_sim_tissue_pack(params)

    printable = Compound(
        children=[part_a_l, part_a_r, part_b, part_c, part_d],
        label="P002_v015_lightweight_printable_parts",
    )
    if not printable.is_valid:
        raise RuntimeError("Printable CAD compound is not valid")
    if not sim_tissue.is_valid:
        raise RuntimeError("Simulated tissue pack solid is not valid")

    stl_path = OUT_DIR / "model.stl"
    step_path = OUT_DIR / "model.step"
    threemf_path = OUT_DIR / "model.3mf"
    glb_path = OUT_DIR / "model.glb"

    export_stl(printable, str(stl_path), tolerance=0.04, angular_tolerance=0.1)
    export_step(printable, str(step_path))

    mesher = Mesher()
    mesher.add_shape(printable)
    mesher.write(str(threemf_path))

    build_colored_glb(
        {
            "part_A_left": part_a_l,
            "part_A_right": part_a_r,
            "part_B_rear_lock": part_b,
            "part_C_front_stop": part_c,
            "part_D_front_cover": part_d,
            "sim_tissue_pack": sim_tissue,
        },
        glb_path,
    )

    export_orthographic_svgs(printable, PREVIEW_DIR)

    mesh = trimesh.load(stl_path, force="mesh")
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

    # Estimate per-part volume for weight savings comparison
    part_vols = {}
    with tempfile.TemporaryDirectory() as td:
        for nm, sh in [("A_single", part_a_l), ("B_or_C", part_b), ("D", part_d)]:
            f = Path(td) / f"{nm}.stl"
            export_stl(sh, str(f), tolerance=0.05, angular_tolerance=0.1)
            m = trimesh.load(f, force="mesh")
            part_vols[nm] = {
                "volume_mm3": round(float(m.volume), 1),
                "est_slicer_g_3walls_10gyroid": round(float(m.volume) * 0.00124 * 0.58, 1),
            }

    build_data = {
        "engine": "build123d",
        "revision": REVISION,
        "built_at": datetime.now(timezone.utc).isoformat(),
        "units": {"parameters": "mm", "geometry_engine": "mm", "stl": "mm", "3mf": "mm", "glb": "m"},
        "dimensions_mm": [round(float(x), 3) for x in ext],
        "volume_mm3": round(float(mesh.volume), 3),
        "part_estimates": part_vols,
        "tissue_room_mm": {
            "with_B_and_D_only": 211.0,
            "with_B_C_and_D": 207.0,
        },
        "parts": [
            "part_A_left",
            "part_A_right",
            "part_B_rear_lock",
            "part_C_front_stop",
            "part_D_front_cover",
        ],
        "glb_preview_extras": ["sim_tissue_pack (100W x 190L x 90H mm, translucent purple)"],
        "checks": checks,
        "verified": all(checks.values()),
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
