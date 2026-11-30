#!/usr/bin/env python3
"""P002 v016: Wiki-Calibrated Normal-Clearance Dovetail + Ready-to-Slice A1 Plates.

Key upgrades from v015 (calibrated against ~/side_project/3d-hub/knowledge/joints/dovetail-sliding-fit.md):
  1. Part A (Left & Right) is 100% IDENTICAL to v014 (compatible with already-printed A1 & A2).
     Mother slot geometry: depth=5.75mm, neck=9.25mm, head=16.25mm, flank angle alpha=58.67 deg.
  2. Male dovetails computed via true normal offset (`lateral_inset = c_f / sin(alpha)`):
     - Part B (rear lock, pushed 223mm to end): c_f = 0.35mm, c_t = 0.35mm (Wiki verified Smooth fit).
     - Part C (mid-rail stop) & Part D (8mm front cover plugs): c_f = 0.25mm, c_t = 0.25mm (Wiki Snug damped fit).
  3. Generates both:
     - `Exports/v016/*`: Full color-coded GLB preview (w/ simulated tissue) + assembled 3MF/STL/STEP.
     - `Print/v016/plate3_B_C_D.3mf`: B + C + D flat zero-support plate (D face-down on PEI, B/C flat on bed).
     - `Print/v016/plate2_A2_with_B_C.3mf`: A2 (45 deg diagonal) + B & C tucked safely inside A2's hollow U-interior
       with verified zero collision (>=10mm clearance) so you can print A2 + B + C in ONE job!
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
    Align,
    Axis,
    Box,
    BuildLine,
    BuildPart,
    BuildSketch,
    Compound,
    ExportSVG,
    FontStyle,
    Location,
    Locations,
    Mesher,
    Mode,
    Plane,
    Polyline,
    RectangleRounded,
    SlotOverall,
    Text,
    chamfer,
    export_step,
    export_stl,
    extrude,
    fillet,
    make_face,
)

PROJECT_DIR = Path(__file__).resolve().parents[2]
REVISION = "v016"
SRC_DIR = PROJECT_DIR / "Design" / REVISION
OUT_DIR = PROJECT_DIR / "Exports" / REVISION
PREVIEW_DIR = PROJECT_DIR / "Preview" / REVISION
PRINT_DIR = PROJECT_DIR / "Print" / REVISION

PART_COLORS = {
    "part_A_left": [124, 152, 179, 255],
    "part_A_right": [124, 152, 179, 255],
    "part_B_rear_lock": [46, 90, 136, 255],
    "part_C_front_stop": [224, 122, 95, 255],
    "part_D_front_cover": [244, 241, 222, 255],
    "sim_tissue_pack": [155, 126, 222, 185],
}


def compute_male_dovetail(params: dict, c_f: float, c_t: float) -> tuple[float, float, float, float]:
    """Compute exact male dovetail (depth_x, neck_z, head_z, alpha_deg) from fixed v014 female slot."""
    slot_d = float(params["a_slot_depth_x_mm"])   # 5.75mm
    slot_n = float(params["a_slot_neck_z_mm"])    # 9.25mm
    slot_h = float(params["a_slot_head_z_mm"])    # 16.25mm

    delta = (slot_h - slot_n) / 2.0               # 3.50mm
    alpha = math.atan2(slot_d, delta)             # ~58.67 deg
    inset_each_side = c_f / math.sin(alpha)

    male_d = slot_d - c_t
    male_n_half = (slot_n / 2.0) - inset_each_side
    # Slot half-width at x = male_d
    slot_half_at_tip = (slot_n / 2.0) + delta * (male_d / slot_d)
    male_h_half = slot_half_at_tip - inset_each_side
    return male_d, male_n_half * 2.0, male_h_half * 2.0, math.degrees(alpha)


def build_part_a(params: dict, side: str) -> object:
    """Build Left or Right hanger frame A (100% identical to v014!)."""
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

    slot_d = float(params["a_slot_depth_x_mm"])
    slot_n = float(params["a_slot_neck_z_mm"])
    slot_h = float(params["a_slot_head_z_mm"])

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

        rail_total_x = t_x + rail_boss_x
        rail_x_center = (x_wall_out + x_rail_face) / 2.0
        with Locations((rail_x_center, (y_f_arm_out + y_r_arm_out) / 2.0, rail_zc)):
            Box(rail_total_x, y_r_arm_out - y_f_arm_out, rail_h)

        x_deep = x_rail_face - inward_sign * slot_d
        n_half = slot_n / 2.0
        h_half = slot_h / 2.0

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

        lip_inner_top_edges = [
            e for e in part.edges()
            if abs(e.center().Z - z_inner_bot) < 0.2
            and abs(e.center().X - x_lip_inner_edge) < 0.5
        ]
        if lip_inner_top_edges:
            fillet(lip_inner_top_edges, radius=1.0)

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
    c_f: float,
    c_t: float,
    label: str,
    engrave_text: str = "",
) -> object:
    """Build Wiki-calibrated 4.0mm skeletal capsule-cutout slider (B: c_f=0.35 Smooth; C: c_f=0.25 Snug)."""
    W_clear = float(params["clear_tissue_width_mm"])
    H = float(params["inner_height_mm"])
    rail_zc = float(params["rail_z_center_mm"])
    rail_h = float(params["rail_height_mm"])
    bot_gap = float(params["bc_clearance_above_lip_mm"])
    r_corner = float(params["bc_bottom_corner_fillet_mm"])
    r_edge = float(params["bc_edge_fillet_mm"])

    male_d, male_n, male_h, _ = compute_male_dovetail(params, c_f, c_t)

    z_top_bar = rail_zc + rail_h / 2.0   # -58.0mm (flush with A rail top)
    z_bot_bar = -H + bot_gap             # -90.0mm (10mm above L-lip)
    z_mid = (z_top_bar + z_bot_bar) / 2.0

    x_face_r = W_clear / 2.0
    x_deep_r = x_face_r + male_d
    x_body_r = x_face_r - 1.0

    z_neck_top = rail_zc + male_n / 2.0
    z_neck_bot = rail_zc - male_n / 2.0
    z_head_top = rail_zc + male_h / 2.0
    z_head_bot = rail_zc - male_h / 2.0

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

        # Central capsule weight-saving cutout (82mm wide x 18mm tall)
        with BuildSketch(bar_plane) as sk_cut:
            with Locations((0.0, -z_mid)):
                SlotOverall(82.0, 18.0)
        extrude(sk_cut.sketch, amount=bar_thickness_y + 2.0, both=True, mode=Mode.SUBTRACT)

        # Soft R0.8mm fillet on top & bottom edges
        tb_edges = [
            e for e in part.edges()
            if (abs(e.center().Z - z_top_bar) < 0.2 or e.center().Z < z_bot_bar + r_corner + 0.2)
            and (abs(e.center().Y - y_start) < 0.1 or abs(e.center().Y - (y_start + bar_thickness_y)) < 0.1)
        ]
        if tb_edges:
            fillet(tb_edges, radius=r_edge)

        # 0.75mm lead-in chamfer on the insertion face (+Y end) of the male dovetail tips
        dt_lead_edges = [
            e for e in part.edges()
            if abs(e.center().Y - (y_start + bar_thickness_y)) < 0.1
            and abs(e.center().X) > x_face_r + 0.2
        ]
        if dt_lead_edges:
            chamfer(dt_lead_edges, length=0.75)

        # Engrave clear label ("B 0.35" / "C 0.25") on the +Y face (which faces UP when laid flat on print bed!)
        if engrave_text:
            z_top_beam_mid = (z_top_bar + (z_mid + 9.0)) / 2.0
            # Plane on +Y face (normal = +Y, local X = +X, local Y = +Z via x_dir=(1,0,0), z_dir=(0,1,0) -> local Y = -Z)
            # Use x_dir=(-1,0,0), z_dir=(0,1,0) => y_dir = z x x = (0,1,0) x (-1,0,0) = (0,0,+1), so text reads upright!
            # Wait: when rotated -90 deg around X onto bed, old +Y becomes +Z (up), old +X stays +X, old +Z becomes -Y!
            # With x_dir=(1,0,0), z_dir=(0,1,0): local X=+X, local Y=-Z -> after -90 deg around X, local X=+X (right), local Y=+Y (up)! Reads upright on print bed!
            top_face_plane = Plane(
                origin=(0.0, y_start + bar_thickness_y, 0.0),
                x_dir=(1, 0, 0),
                z_dir=(0, 1, 0),
            )
            with BuildSketch(top_face_plane) as sk_txt:
                with Locations((0.0, -z_top_beam_mid)):
                    Text(
                        engrave_text,
                        font_size=4.2,
                        font_style=FontStyle.BOLD,
                        align=(Align.CENTER, Align.CENTER),
                    )
            extrude(sk_txt.sketch, amount=-0.6, mode=Mode.SUBTRACT)

    p = part.part
    p.label = label
    return p


def build_part_d(params: dict) -> object:
    """Slim 3.0mm front cover plate + Wiki-calibrated Snug (c_f=0.25) 8.0mm dovetail plugs."""
    W_clear = float(params["clear_tissue_width_mm"])
    H = float(params["inner_height_mm"])
    t_x = float(params["a_wall_thickness_mm"])
    lip_t = float(params["shelf_lip_thickness_mm"])
    f_over = float(params["front_hook_overhang_mm"])
    rail_zc = float(params["rail_z_center_mm"])
    rail_boss_x = float(params["rail_inner_boss_x_mm"])

    c_f = float(params["part_d_flank_normal_clearance_mm"])
    c_t = float(params["part_d_roof_clearance_mm"])
    male_d, male_n, male_h, _ = compute_male_dovetail(params, c_f, c_t)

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
    x_deep_r = x_face_r + male_d
    n_half = male_n / 2.0
    h_half = male_h / 2.0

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


def center_on_bed(shape, cx: float, cy: float):
    bb = shape.bounding_box()
    dx = cx - (bb.min.X + bb.max.X) / 2.0
    dy = cy - (bb.min.Y + bb.max.Y) / 2.0
    dz = -bb.min.Z
    return shape.move(Location((dx, dy, dz)))


def export_plates(part_a_r, part_b, part_c, part_d) -> dict:
    """Export:
    1) Print/v016/plate3_B_C_D.3mf (B + C + D on one A1 plate: D face-down on PEI, B/C flat on bed)
    2) Print/v016/plate2_A2_with_B_C.3mf (A2 45 deg diagonal + B & C tucked cleanly inside A2's hollow U-interior!)
    """
    PRINT_DIR.mkdir(parents=True, exist_ok=True)

    # --- Plate 3: B + C + D ---
    # D: rotate -90 around X -> front aesthetic face (-Y) lies flat on Z=0 PEI bed; 8mm plugs grow upward (+Z)
    # B & C: rotate -90 around X -> flat 4mm thickness along +Z, XY dovetail contour printed at maximum accuracy
    d_p3 = center_on_bed(part_d.rotate(Axis.X, -90), 128.0, 76.0)
    d_p3.label = "part_D_front_cover_cf025"
    b_p3 = center_on_bed(part_b.rotate(Axis.X, -90), 128.0, 152.0)
    b_p3.label = "part_B_rear_smooth_cf035"
    c_p3 = center_on_bed(part_c.rotate(Axis.X, -90), 128.0, 198.0)
    c_p3.label = "part_C_front_snug_cf025"

    comp_p3 = Compound(children=[d_p3, b_p3, c_p3], label="plate3_B_C_D")
    p3_path = PRINT_DIR / "plate3_B_C_D.3mf"
    m3 = Mesher()
    m3.add_shape(comp_p3)
    m3.write(str(p3_path))
    bb3 = comp_p3.bounding_box()

    # --- Plate 2 Combo: A2 + B + C (tuck B & C inside A2's hollow U-opening or open bed corners!) ---
    # A2 outer face (+X) down on Z=0 -> rotate +90 around Y, then +45 around Z
    a2_flat = center_on_bed(part_a_r.rotate(Axis.Y, 90).rotate(Axis.Z, 45), 128.0, 128.0)
    a2_flat.label = "part_A_right"

    # Orient B & C parallel to A2's diagonal (-45 deg) so both tuck cleanly side-by-side in the huge open corner!
    b_rot = part_b.rotate(Axis.X, -90).rotate(Axis.Z, -45)
    c_rot = part_c.rotate(Axis.X, -90).rotate(Axis.Z, -45)

    # First place B in the spacious top-right open corner (195, 195), then C parallel alongside at (160, 160)
    b_combo = center_on_bed(b_rot, 195.0, 195.0)
    b_combo.label = "part_B_rear_smooth_cf035"
    c_combo = center_on_bed(c_rot, 160.0, 160.0)
    c_combo.label = "part_C_front_snug_cf025"
    placed_extra = [b_combo, c_combo]

    comp_p2_combo = Compound(children=[a2_flat, *placed_extra], label="plate2_A2_with_B_C")
    p2_path = PRINT_DIR / "plate2_A2_with_B_C.3mf"
    m2 = Mesher()
    m2.add_shape(comp_p2_combo)
    m2.write(str(p2_path))
    bb2 = comp_p2_combo.bounding_box()

    gap_b_a2 = round(float(placed_extra[0].distance_to(a2_flat)), 2)
    gap_c_a2 = round(float(placed_extra[1].distance_to(a2_flat)), 2)
    gap_b_c = round(float(placed_extra[0].distance_to(placed_extra[1])), 2)
    assert gap_b_a2 >= 10.0 and gap_c_a2 >= 10.0 and gap_b_c >= 10.0, (gap_b_a2, gap_c_a2, gap_b_c)

    return {
        "plate3_B_C_D": {
            "file": str(p3_path.relative_to(PROJECT_DIR)),
            "size_mm": [round(bb3.size.X, 2), round(bb3.size.Y, 2), round(bb3.size.Z, 2)],
            "z_min_mm": round(bb3.min.Z, 3),
            "fits_a1_256": bool(bb3.max.X <= 256.0 and bb3.max.Y <= 256.0 and bb3.min.X >= 0.0 and bb3.min.Y >= 0.0),
            "layout_logic": "D 正面朝下貼 PEI 紋理板（8mm 燕尾插頭朝上零支撐）；B 與 C 寬面平躺貼床（4mm 厚朝上，XY 燕尾精度最高、零支撐）",
        },
        "plate2_A2_with_B_C": {
            "file": str(p2_path.relative_to(PROJECT_DIR)),
            "size_mm": [round(bb2.size.X, 2), round(bb2.size.Y, 2), round(bb2.size.Z, 2)],
            "bounds_xy_mm": [[round(bb2.min.X, 1), round(bb2.max.X, 1)], [round(bb2.min.Y, 1), round(bb2.max.Y, 1)]],
            "z_min_mm": round(bb2.min.Z, 3),
            "min_clearances_mm": {"B_to_A2": gap_b_a2, "C_to_A2": gap_c_a2, "B_to_C": gap_b_c},
            "fits_a1_256": bool(bb2.max.X <= 256.0 and bb2.max.Y <= 256.0 and bb2.min.X >= 0.0 and bb2.min.Y >= 0.0),
        },
    }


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
        c_f=float(params["part_b_flank_normal_clearance_mm"]),
        c_t=float(params["part_b_roof_clearance_mm"]),
        label="part_B_rear_lock",
        engrave_text="B 0.35",
    )
    part_c = build_sliding_bar(
        params,
        y_center=float(params["part_c_y_center_mm"]),
        bar_thickness_y=float(params["part_c_thickness_y_mm"]),
        c_f=float(params["part_c_flank_normal_clearance_mm"]),
        c_t=float(params["part_c_roof_clearance_mm"]),
        label="part_C_front_stop",
        engrave_text="C 0.25",
    )
    part_d = build_part_d(params)
    sim_tissue = build_sim_tissue_pack(params)

    printable = Compound(
        children=[part_a_l, part_a_r, part_b, part_c, part_d],
        label="P002_v016_wiki_calibrated_parts",
    )
    if not printable.is_valid:
        raise RuntimeError("Printable CAD compound is not valid")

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

    # Export ready-to-slice A1 print plates
    plates_report = export_plates(part_a_r, part_b, part_c, part_d)

    mesh = trimesh.load(stl_path, force="mesh")
    ext = mesh.extents
    checks = {
        "finite": bool(np.isfinite(mesh.vertices).all()),
        "watertight": bool(mesh.is_watertight),
        "consistent_winding": bool(mesh.is_winding_consistent),
        "positive_volume": bool(mesh.volume > 0),
        "nonzero_dimensions": bool((ext > 0).all()),
        "fits_a1_bed_diagonal_flat": bool(max(ext) <= 320.0),
        "plate3_fits_a1": plates_report["plate3_B_C_D"]["fits_a1_256"],
        "plate2_combo_fits_a1": plates_report["plate2_A2_with_B_C"]["fits_a1_256"],
    }

    b_spec = compute_male_dovetail(params, params["part_b_flank_normal_clearance_mm"], params["part_b_roof_clearance_mm"])
    cd_spec = compute_male_dovetail(params, params["part_c_flank_normal_clearance_mm"], params["part_c_roof_clearance_mm"])

    import build123d

    build_data = {
        "engine": "build123d",
        "revision": REVISION,
        "built_at": datetime.now(timezone.utc).isoformat(),
        "units": {"parameters": "mm", "geometry_engine": "mm", "stl": "mm", "3mf": "mm", "glb": "m"},
        "dimensions_mm": [round(float(x), 3) for x in ext],
        "volume_mm3": round(float(mesh.volume), 3),
        "wiki_dovetail_calibration": {
            "flank_angle_deg": round(b_spec[3], 2),
            "part_B_smooth_cf035": {"depth_x": round(b_spec[0], 2), "neck_z": round(b_spec[1], 2), "head_z": round(b_spec[2], 2)},
            "part_CD_snug_cf025": {"depth_x": round(cd_spec[0], 2), "neck_z": round(cd_spec[1], 2), "head_z": round(cd_spec[2], 2)},
        },
        "plates": plates_report,
        "checks": checks,
        "verified": all(checks.values()),
        "tools": {"build123d": build123d.__version__, "trimesh": trimesh.__version__},
        "source_sha256": {
            str(f.relative_to(PROJECT_DIR)): sha256(f)
            for f in sorted(SRC_DIR.rglob("*"))
            if f.is_file() and "__pycache__" not in f.parts
        },
        "artifacts": {
            str(f.relative_to(PROJECT_DIR)): sha256(f)
            for d in [OUT_DIR, PREVIEW_DIR, PRINT_DIR]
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
