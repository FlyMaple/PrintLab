#!/usr/bin/env python3
"""Parametric build123d model for P011 modular corner power-strip cover (v002)."""
from __future__ import annotations

import hashlib
import importlib.metadata
import json
import math
import shutil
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
    Cylinder,
    Locations,
    Mode,
    Plane,
    Polyline,
    ThreePointArc,
    chamfer,
    export_stl,
    extrude,
    fillet,
    loft,
    make_face,
)

DESIGN_DIR = Path(__file__).resolve().parent
REVISION = DESIGN_DIR.name
PROJECT_DIR = DESIGN_DIR.parents[1]
PARAMS_PATH = DESIGN_DIR / "params.json"


def _digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _arc_center_and_radius(half_w: float, y_arc_start: float, y_front: float) -> tuple[float, float]:
    """Compute center Y and radius of circular arc through (-half_w, y_arc_start), (0, y_front), (half_w, y_arc_start)."""
    sagitta = y_front - y_arc_start
    if sagitta <= 0:
        raise ValueError("y_front must be greater than y_arc_start")
    radius = (half_w * half_w + sagitta * sagitta) / (2.0 * sagitta)
    y_center = y_front - radius
    return y_center, radius


def _make_u_shell_face(
    half_w: float,
    back_open_half: float,
    y_arc_start: float,
    y_front: float,
    offset_outer: float,
    offset_inner: float,
):
    """Build an exact analytical closed 2D face for the U-shaped corner enclosure wall cross-section."""
    if offset_inner <= offset_outer:
        raise ValueError("offset_inner must be greater than offset_outer")

    y_center, radius = _arc_center_and_radius(half_w, y_arc_start, y_front)
    inv_sqrt2 = 1.0 / math.sqrt(2.0)

    def _side_arc_y(x_val: float, r_val: float) -> float:
        return y_center + math.sqrt(max(1e-6, r_val * r_val - x_val * x_val))

    r_out = radius - offset_outer
    x_side_out = half_w - offset_outer
    y_arc_out = _side_arc_y(x_side_out, r_out)
    y_front_out = y_front - offset_outer
    y_side_start_out = half_w + offset_outer * (math.sqrt(2.0) - 1.0)
    x_back_out = back_open_half - offset_outer * inv_sqrt2
    y_back_out = back_open_half + offset_outer * inv_sqrt2

    r_in = radius - offset_inner
    x_side_in = half_w - offset_inner
    y_arc_in = _side_arc_y(x_side_in, r_in)
    y_front_in = y_front - offset_inner
    y_side_start_in = half_w + offset_inner * (math.sqrt(2.0) - 1.0)
    x_back_in = back_open_half - offset_inner * inv_sqrt2
    y_back_in = back_open_half + offset_inner * inv_sqrt2

    with BuildSketch(Plane.XY) as sk:
        with BuildLine():
            Polyline((x_back_out, y_back_out), (x_back_in, y_back_in))
            Polyline(
                (x_back_in, y_back_in),
                (x_side_in, y_side_start_in),
                (x_side_in, y_arc_in),
            )
            ThreePointArc((x_side_in, y_arc_in), (0.0, y_front_in), (-x_side_in, y_arc_in))
            Polyline(
                (-x_side_in, y_arc_in),
                (-x_side_in, y_side_start_in),
                (-x_back_in, y_back_in),
            )
            Polyline((-x_back_in, y_back_in), (-x_back_out, y_back_out))
            Polyline(
                (-x_back_out, y_back_out),
                (-x_side_out, y_side_start_out),
                (-x_side_out, y_arc_out),
            )
            ThreePointArc((-x_side_out, y_arc_out), (0.0, y_front_out), (x_side_out, y_arc_out))
            Polyline(
                (x_side_out, y_arc_out),
                (x_side_out, y_side_start_out),
                (x_back_out, y_back_out),
            )
        make_face()
    return sk.sketch


def _make_full_cap_face(half_w: float, y_arc_start: float, y_front: float, pole_notch: float):
    """Build the 90-degree corner-to-arc cap 2D face with an open rear corner pole notch."""
    with BuildSketch(Plane.XY) as full_sk:
        with BuildLine():
            Polyline(
                (0.0, 0.0),
                (-half_w, half_w),
                (-half_w, y_arc_start),
            )
            ThreePointArc((-half_w, y_arc_start), (0.0, y_front), (half_w, y_arc_start))
            Polyline(
                (half_w, y_arc_start),
                (half_w, half_w),
                (0.0, 0.0),
            )
        make_face()
    if pole_notch > 0:
        # Rear corner cutout open toward the 90-degree wall apex so fixed corner poles are never trapped
        cut_y = pole_notch * 0.6
        with BuildSketch(Plane.XY) as notch_sk:
            with BuildLine():
                Polyline(
                    (-cut_y - 2.0, -2.0),
                    (cut_y + 2.0, -2.0),
                    (cut_y + 2.0, cut_y),
                    (-cut_y - 2.0, cut_y),
                    (-cut_y - 2.0, -2.0),
                )
            make_face()
        return full_sk.sketch - notch_sk.sketch
    return full_sk.sketch


def _add_rail_guide_bosses(
    part,
    half_w: float,
    wall_t: float,
    boss_y_center: float,
    boss_y_len: float,
    rail_w: float,
    rail_d: float,
    z_start: float,
    z_end: float,
    clearance: float,
):
    """Add open rectangular guide channels on left & right inner flat walls (support-free printing)."""
    boss_height = z_end - z_start
    if boss_height <= 0:
        return part

    inner_x = half_w - wall_t
    slot_w = rail_w + 2.0 * clearance
    # Boss depth holds the open rectangular slot facing X=0
    boss_depth = rail_d + 1.5
    add_overlap = 0.8

    with BuildPart() as bp:
        for sign in (-1.0, 1.0):
            cx_boss = sign * (inner_x + add_overlap - (boss_depth + add_overlap) / 2.0)
            with Locations((cx_boss, boss_y_center, z_start)):
                Box(
                    boss_depth + add_overlap,
                    boss_y_len,
                    boss_height,
                    align=(Align.CENTER, Align.CENTER, Align.MIN),
                )
        for sign in (-1.0, 1.0):
            inward_face_x = sign * (inner_x - boss_depth)
            cx_slot = inward_face_x + sign * (rail_d * 0.5 - 0.5)
            with Locations((cx_slot, boss_y_center, z_start - 0.5)):
                Box(
                    rail_d + 1.2,
                    slot_w,
                    boss_height + 1.0,
                    align=(Align.CENTER, Align.CENTER, Align.MIN),
                    mode=Mode.SUBTRACT,
                )
    return part + bp.part


def _cut_pointed_vents(
    part,
    half_w: float,
    vent_y_center: float,
    vent_z_center: float,
    vent_count: int,
    vent_w: float,
    vent_h: float,
    vent_pitch: float,
):
    """Cut support-free 45-degree pointed-arch vertical vent slots symmetrically through both flat walls."""
    span_x = 2.0 * (half_w + 6.0)
    start_y = vent_y_center - 0.5 * (vent_count - 1) * vent_pitch
    hw = vent_w / 2.0
    hh = vent_h / 2.0
    tip_h = hw  # 45-degree pointed arch top & bottom

    with BuildPart() as cutters:
        with BuildSketch(Plane.YZ.offset(-(half_w + 6.0))):
            for idx in range(vent_count):
                yc = start_y + idx * vent_pitch
                zc = vent_z_center
                with BuildLine():
                    Polyline(
                        (yc, zc + hh),
                        (yc + hw, zc + hh - tip_h),
                        (yc + hw, zc - hh + tip_h),
                        (yc, zc - hh),
                        (yc - hw, zc - hh + tip_h),
                        (yc - hw, zc + hh - tip_h),
                        (yc, zc + hh),
                    )
                make_face()
        extrude(amount=span_x)
    return part - cutters.part


def _build_segment_shell(
    params: dict,
    has_bottom_socket: bool,
    has_top_tenon: bool,
    has_discrete_feet: bool,
    has_cable_cutouts: bool,
    has_top_cap_seat: bool,
):
    """Build one of the three enclosure segments (bottom, middle, or top) with thickened joints."""
    seg_h = float(params["segment_height"])
    half_w = float(params["front_width"]) / 2.0
    y_front = float(params["total_depth"])
    wall_t = float(params["wall_thickness"])
    joint_wall_t = float(params["joint_wall_thickness"])
    skirt_t = float(params["socket_skirt_thickness"])
    tenon_t = float(params["tenon_thickness"])
    back_open_half = float(params["back_open_width"]) / 2.0

    tenon_h = float(params["tenon_height"])
    clearance = float(params["tenon_clearance"])
    detent = float(params["detent_protrusion"])
    socket_depth = tenon_h + 0.4

    foot_h = float(params["foot_height"])
    foot_w = float(params["foot_width"])
    cable_w = float(params["cable_cutout_width"])
    cable_h = float(params["cable_cutout_height"])
    cable_r = float(params["cable_edge_fillet"])

    vent_count = int(params["vent_count"])
    vent_w = float(params["vent_width"])
    vent_h = float(params["vent_height"])
    vent_pitch = float(params["vent_pitch"])

    rail_w = float(params["rail_width"])
    rail_d = float(params["rail_depth"])
    cap_t = float(params["top_cap_thickness"])
    exhaust_gap = float(params["top_exhaust_gap"])

    y_arc_start = y_front - 20.0
    boss_y_center = half_w + 8.0   # y = 80.0
    boss_y_len = 14.5              # y = 72.75 .. 87.25 (cleanly on flat side wall y >= 72)
    vent_y_center = 104.5          # 5 vents at pitch 7.2 span y = 88.1 .. 120.9
    vent_z_center = seg_h * 0.54   # z = 97.2

    taper_h = 3.0  # 45-deg gradual transition between 2.4 mm wall and 3.85 mm joint zone

    with BuildPart() as seg:
        # 1. Main body wall with thickened socket / tenon zones and 45-degree inner tapers
        if has_bottom_socket:
            # Outer skirt (0..1.8 mm) over socket_depth
            socket_face = _make_u_shell_face(
                half_w, back_open_half, y_arc_start, y_front, 0.0, skirt_t
            )
            extrude(to_extrude=socket_face, amount=socket_depth)
            # Thickened socket ceiling zone (socket_depth .. socket_depth + 2.0)
            thick_face = _make_u_shell_face(
                half_w, back_open_half, y_arc_start, y_front, 0.0, joint_wall_t
            )
            extrude(
                to_extrude=thick_face.moved(Plane.XY.offset(socket_depth).location),
                amount=2.0,
            )
            # Gradual 45-deg taper back to main wall_t
            main_face = _make_u_shell_face(
                half_w, back_open_half, y_arc_start, y_front, 0.0, wall_t
            )
            loft(
                sections=[
                    thick_face.moved(Plane.XY.offset(socket_depth + 2.0).location),
                    main_face.moved(Plane.XY.offset(socket_depth + 2.0 + taper_h).location),
                ]
            )
            body_start = socket_depth + 2.0 + taper_h
        else:
            main_face = _make_u_shell_face(
                half_w, back_open_half, y_arc_start, y_front, 0.0, wall_t
            )
            body_start = 0.0

        if has_top_tenon:
            body_end = seg_h - taper_h - 2.0
            extrude(
                to_extrude=main_face.moved(Plane.XY.offset(body_start).location),
                amount=body_end - body_start,
            )
            thick_face = _make_u_shell_face(
                half_w, back_open_half, y_arc_start, y_front, 0.0, joint_wall_t
            )
            loft(
                sections=[
                    main_face.moved(Plane.XY.offset(body_end).location),
                    thick_face.moved(Plane.XY.offset(body_end + taper_h).location),
                ]
            )
            extrude(
                to_extrude=thick_face.moved(Plane.XY.offset(body_end + taper_h).location),
                amount=2.0,
            )
            # Male tenon lip rising above seg_h
            tenon_out = skirt_t + clearance
            tenon_in = tenon_out + tenon_t
            tenon_face = _make_u_shell_face(
                half_w, back_open_half, y_arc_start, y_front, tenon_out, tenon_in
            )
            extrude(
                to_extrude=tenon_face.moved(Plane.XY.offset(seg_h).location),
                amount=tenon_h,
            )
        else:
            top_z = (seg_h - cap_t) if has_top_cap_seat else seg_h
            extrude(
                to_extrude=main_face.moved(Plane.XY.offset(body_start).location),
                amount=top_z - body_start,
            )

        # 2. Discrete load-bearing feet on bottom segment (tucked cleanly inside wall contour)
        if has_discrete_feet:
            with Locations((0.0, y_front - wall_t - 3.0, 0.0)):
                Box(foot_w, 6.0, foot_h, align=(Align.CENTER, Align.CENTER, Align.MIN))
            for sign in (-1.0, 1.0):
                with Locations((sign * (half_w - wall_t - 3.5), y_arc_start - 8.0, 0.0)):
                    Box(6.0, foot_w, foot_h, align=(Align.CENTER, Align.CENTER, Align.MIN))

        # 3. Top-cap support shelf tabs inside open top segment (below the 5 mm cap skirt)
        if has_top_cap_seat:
            skirt_h = float(params["top_cap_skirt_height"])
            seat_z = seg_h - cap_t - skirt_h - 3.1
            # Front center support tab
            with Locations((0.0, y_front - wall_t - 2.0, seat_z)):
                Box(22.0, 6.0, 3.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
            for sign in (-1.0, 1.0):
                with Locations((sign * (half_w - wall_t - 2.0), y_arc_start - 10.0, seat_z)):
                    Box(6.0, 18.0, 3.0, align=(Align.CENTER, Align.CENTER, Align.MIN))

        # 4. Snap detent bumps on male tenon sides
        if has_top_tenon:
            tenon_out_x = half_w - (skirt_t + clearance)
            for sign in (-1.0, 1.0):
                with Locations((sign * tenon_out_x, vent_y_center, seg_h + tenon_h * 0.5)):
                    Box(detent * 2.0, 9.0, 2.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))

    part = seg.part

    # 5. Snap detent pockets inside female socket
    if has_bottom_socket:
        socket_in_x = half_w - skirt_t
        with BuildPart() as pockets:
            for sign in (-1.0, 1.0):
                with Locations((sign * socket_in_x, vent_y_center, tenon_h * 0.5)):
                    Box(
                        (detent + 0.15) * 2.0,
                        10.0,
                        2.5,
                        align=(Align.CENTER, Align.CENTER, Align.CENTER),
                    )
        part = part - pockets.part

    # 6. Inner open-channel rail guide bosses
    z_boss_start = (cable_h + 6.0) if has_cable_cutouts else (socket_depth + taper_h + 4.0)
    z_boss_end = (seg_h - cap_t - float(params["top_cap_skirt_height"]) - 6.0) if has_top_cap_seat else (seg_h - taper_h - 4.0)
    part = _add_rail_guide_bosses(
        part,
        half_w=half_w,
        wall_t=wall_t,
        boss_y_center=boss_y_center,
        boss_y_len=boss_y_len,
        rail_w=rail_w,
        rail_d=rail_d,
        z_start=z_boss_start,
        z_end=z_boss_end,
        clearance=clearance,
    )

    # 7. Symmetric left & right open-bottom / open-back cable cutouts on bottom segment
    if has_cable_cutouts:
        cut_y_start = back_open_half - 1.0
        chamfer_drop = min(8.0, cable_h * 0.35)
        with BuildPart() as cable_cuts:
            for sign in (-1.0, 1.0):
                x_plane = sign * (half_w + 5.0)
                with BuildSketch(Plane.YZ.offset(x_plane)):
                    # Arch profile: flat bottom, vertical sides, 45-deg front corner transition for support-free print
                    y0 = cut_y_start
                    y1 = cut_y_start + cable_w
                    with BuildLine():
                        Polyline(
                            (y0, -1.0),
                            (y1, -1.0),
                            (y1, cable_h - chamfer_drop),
                            (y1 - chamfer_drop, cable_h),
                            (y0, cable_h),
                            (y0, -1.0),
                        )
                    make_face()
                extrude(amount=-sign * 34.0)
        part = part - cable_cuts.part

        # Smooth cable-friendly edge fillets on vertical cutout entry edges
        try:
            edge_y = cut_y_start + cable_w
            cut_edges = part.edges().filter_by(
                lambda e: abs(e.center().Y - edge_y) < 0.8 and e.center().Z < cable_h - 1.0
            )
            if cut_edges:
                part = fillet(cut_edges, radius=min(cable_r, 1.0))
        except Exception:
            pass

    # 8. High-level exhaust slots on top segment right below cap (top_z = seg_h - cap_t)
    if has_top_cap_seat and exhaust_gap > 0:
        top_z = seg_h - cap_t
        with BuildPart() as exhaust_cut:
            with Locations((0.0, vent_y_center, top_z - exhaust_gap * 0.5)):
                Box(2.0 * (half_w + 6.0), 34.0, exhaust_gap + 0.5, align=(Align.CENTER, Align.CENTER, Align.CENTER))
        part = part - exhaust_cut.part

    # 9. Support-free 45-deg pointed-arch cooling vents
    part = _cut_pointed_vents(
        part,
        half_w=half_w,
        vent_y_center=vent_y_center,
        vent_z_center=vent_z_center,
        vent_count=vent_count,
        vent_w=vent_w,
        vent_h=vent_h,
        vent_pitch=vent_pitch,
    )

    return part


def _build_top_cap(params: dict):
    """Build the independent flat-print removable top cap (placed at local Z=0..cap_t, skirt downward)."""
    half_w = float(params["front_width"]) / 2.0
    y_front = float(params["total_depth"])
    wall_t = float(params["wall_thickness"])
    cap_t = float(params["top_cap_thickness"])
    skirt_h = float(params["top_cap_skirt_height"])
    pole_notch = float(params["corner_pole_notch"])
    clearance = float(params["tenon_clearance"])

    y_arc_start = y_front - 20.0
    back_open_half = float(params["back_open_width"]) / 2.0

    with BuildPart() as cap:
        cap_face = _make_full_cap_face(half_w, y_arc_start, y_front, pole_notch)
        extrude(to_extrude=cap_face, amount=cap_t)

        # Shallow downward U-skirt fitting inside part_top's inner wall
        skirt_out = wall_t + clearance
        skirt_in = skirt_out + 1.6
        skirt_face = _make_u_shell_face(
            half_w, back_open_half + 4.0, y_arc_start, y_front, skirt_out, skirt_in
        )
        extrude(
            to_extrude=skirt_face.moved(Plane.XY.offset(-skirt_h).location),
            amount=skirt_h,
        )
        # Side snap retention bumps on skirt outer face (within 0.25 mm clearance for clean fit)
        skirt_x = half_w - skirt_out
        for sign in (-1.0, 1.0):
            with Locations((sign * skirt_x, y_arc_start - 14.0, -skirt_h * 0.5)):
                Box(0.4, 10.0, 2.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))

    part = cap.part
    try:
        top_edges = part.edges().filter_by(lambda e: abs(e.center().Z - cap_t) < 0.05)
        if top_edges:
            part = chamfer(top_edges, length=0.8)
    except Exception:
        pass
    return part


def _build_blanking_cap(params: dict):
    """Build a snap-fit blanking cover for one unused bottom side cable exit (left side pre-rotation)."""
    half_w = float(params["front_width"]) / 2.0
    y_front = float(params["total_depth"])
    wall_t = float(params["wall_thickness"])
    back_open_half = float(params["back_open_width"]) / 2.0
    cable_w = float(params["cable_cutout_width"])
    cable_h = float(params["cable_cutout_height"])
    y_arc_start = y_front - 20.0

    y_start = back_open_half + 0.5
    y_end = back_open_half - 1.0 + cable_w - 0.5
    chamfer_drop = min(8.0, cable_h * 0.35)

    # Build conformal wall strip from shell face, clipped to cable cutout window
    with BuildPart() as blank:
        shell_face = _make_u_shell_face(half_w, back_open_half, y_arc_start, y_front, 0.0, wall_t)
        extrude(to_extrude=shell_face, amount=cable_h - 0.6)
        # Inner snap lip connected cleanly to outer plate (0.8 mm overlap -> 1 solid)
        lip_face = _make_u_shell_face(
            half_w, back_open_half + 2.0, y_arc_start, y_front, wall_t - 0.8, wall_t + 1.8
        )
        extrude(to_extrude=lip_face.moved(Plane.XY.offset(2.0).location), amount=cable_h - 5.0)
        # Intersect with left-side cutout window box (X < 0, y_start .. y_end, clear of 45-deg top arch)
        with Locations((-half_w * 0.6, (y_start + y_end) * 0.5, 0.2)):
            Box(
                half_w * 1.2,
                y_end - y_start,
                cable_h - chamfer_drop - 0.6,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
                mode=Mode.INTERSECT,
            )
    return blank.part


def _build_cable_base(params: dict):
    """Build the independent stay-in-place corner cable-routing base fitting strictly inside the 90-deg wall corner."""
    base_w = min(float(params["cable_base_width"]), 92.0)
    base_h = float(params["cable_base_height"])
    c_d = float(params["c_clip_inner_d"])
    c_open = float(params["c_clip_opening"])

    half_bw = base_w / 2.0  # 46 mm -> strictly inside |x| < y when y >= 52 mm
    y_rear = 52.0
    y_front_post = 74.0
    post_thick = 5.0
    post_w = 14.0

    with BuildPart() as base:
        # Open-center rear U runner frame (stays strictly inside 90-deg walls |x| <= y)
        with Locations((0.0, y_rear, 0.0)):
            Box(base_w, 7.0, 5.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        for sign in (-1.0, 1.0):
            # Side horizontal floor runner bar
            with Locations((sign * (half_bw - 3.5), (y_rear + y_front_post) * 0.5, 0.0)):
                Box(7.0, (y_front_post - y_rear) + 7.0, 5.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
            # Vertical cable routing column
            with Locations((sign * (half_bw - post_thick * 0.5), y_front_post - post_w * 0.5, 0.0)):
                Box(post_thick, post_w, base_h, align=(Align.CENTER, Align.CENTER, Align.MIN))

            # Side-opening C-clips at z = 36 mm and z = 104 mm (open toward X=0 for tool-free cable snap-in)
            clip_outer_r = c_d * 0.5 + 3.0
            clip_inner_r = c_d * 0.5
            for z_clip in (36.0, 104.0):
                clip_cx = sign * (half_bw - post_thick - clip_inner_r + 1.5)
                clip_cy = y_front_post - post_w * 0.5
                with Locations((clip_cx, clip_cy, z_clip)):
                    Cylinder(
                        radius=clip_outer_r,
                        height=14.0,
                        align=(Align.CENTER, Align.CENTER, Align.CENTER),
                    )
                    Cylinder(
                        radius=clip_inner_r,
                        height=16.0,
                        align=(Align.CENTER, Align.CENTER, Align.CENTER),
                        mode=Mode.SUBTRACT,
                    )
                open_cx = clip_cx - sign * (clip_inner_r + 2.0)
                with Locations((open_cx, clip_cy, z_clip)):
                    Box(
                        12.0,
                        c_open,
                        16.0,
                        align=(Align.CENTER, Align.CENTER, Align.CENTER),
                        mode=Mode.SUBTRACT,
                    )
    return base.part


def _build_staggered_rails(params: dict, sign: float) -> dict[str, object]:
    """Build 3 A1-printable staggered support rail segments for one side (sign = -1 or +1)."""
    half_w = float(params["front_width"]) / 2.0
    wall_t = float(params["wall_thickness"])
    rail_w = float(params["rail_width"])
    rail_d = float(params["rail_depth"])
    z_start = float(params["rail_z_start"])
    splits = [float(z) for z in params["rail_z_splits"]]
    z_end = float(params["rail_z_end"])
    pin_len = float(params["rail_pin_len"])
    clearance = float(params["rail_clearance"])

    boss_y_center = half_w + 8.0
    inner_x = half_w - wall_t
    boss_depth = rail_d + 1.5
    inward_face_x = sign * (inner_x - boss_depth)

    spine_t = 4.2
    cx_spine = inward_face_x - sign * (spine_t * 0.5 + 0.25)
    cx_rib = inward_face_x + sign * (rail_d * 0.5 - 0.5)

    # Pin dimensions (fits inside spine+rib cross-section)
    pin_x_center = cx_spine + sign * 1.2
    pin_w_x = 3.8
    pin_w_y = 5.2

    z_bounds = [z_start, splits[0], splits[1], z_end]
    names = ["lower", "mid", "upper"]
    segments = {}

    for idx, seg_name in enumerate(names):
        za = z_bounds[idx]
        zb = z_bounds[idx + 1]
        h = zb - za
        has_btm_socket = idx > 0
        has_top_pin = idx < 2

        with BuildPart() as seg_bp:
            # Structural spine
            with Locations((cx_spine, boss_y_center, za)):
                Box(spine_t, rail_w + 2.4, h, align=(Align.CENTER, Align.CENTER, Align.MIN))
            # Engaging guide rib riding inside shell C-channel
            with Locations((cx_rib, boss_y_center, za)):
                Box(rail_d + 0.6, rail_w, h, align=(Align.CENTER, Align.CENTER, Align.MIN))
            # Top interlocking dowel pin
            if has_top_pin:
                with Locations((pin_x_center, boss_y_center, zb)):
                    Box(pin_w_x, pin_w_y, pin_len, align=(Align.CENTER, Align.CENTER, Align.MIN))
            # Bottom interlocking socket
            if has_btm_socket:
                with Locations((pin_x_center, boss_y_center, za - 0.4)):
                    Box(
                        pin_w_x + 2.0 * clearance,
                        pin_w_y + 2.0 * clearance,
                        pin_len + 1.0,
                        align=(Align.CENTER, Align.CENTER, Align.MIN),
                        mode=Mode.SUBTRACT,
                    )
        segments[seg_name] = seg_bp.part

    return segments


def build_all(params: dict) -> dict:
    """Build all 12 independent A1-printable parts, assembled compound, and exploded compound."""
    seg_h = float(params["segment_height"])
    cap_t = float(params["top_cap_thickness"])
    explode_z = float(params["explode_z_gap"])
    explode_cap_z = float(params["explode_cap_z_gap"])
    explode_x = float(params["explode_x_rail_offset"])
    explode_rail_z = float(params["explode_rail_z_gap"])
    explode_base_y = float(params["explode_base_y_offset"])
    explode_blank_x = float(params["explode_blanking_x_offset"])

    part_bottom = _build_segment_shell(
        params,
        has_bottom_socket=False,
        has_top_tenon=True,
        has_discrete_feet=True,
        has_cable_cutouts=True,
        has_top_cap_seat=False,
    )
    part_middle = _build_segment_shell(
        params,
        has_bottom_socket=True,
        has_top_tenon=True,
        has_discrete_feet=False,
        has_cable_cutouts=False,
        has_top_cap_seat=False,
    )
    part_top = _build_segment_shell(
        params,
        has_bottom_socket=True,
        has_top_tenon=False,
        has_discrete_feet=False,
        has_cable_cutouts=False,
        has_top_cap_seat=True,
    )
    part_top_cap = _build_top_cap(params)
    part_cable_blanking_cap = _build_blanking_cap(params)
    part_cable_base = _build_cable_base(params)

    rails_l_pre = _build_staggered_rails(params, sign=-1.0)
    rails_r_pre = _build_staggered_rails(params, sign=1.0)

    # Rotate 180 deg around Z so front faces -Y (matching Forma & Studio hero ISO view)
    # Note: after 180-deg rotation, pre -X becomes +X (Right) and pre +X becomes -X (Left)
    parts = {
        "part_bottom": part_bottom.rotate(Axis.Z, 180.0),
        "part_middle": part_middle.rotate(Axis.Z, 180.0),
        "part_top": part_top.rotate(Axis.Z, 180.0),
        "part_top_cap": part_top_cap.rotate(Axis.Z, 180.0),
        "part_cable_blanking_cap": part_cable_blanking_cap.rotate(Axis.Z, 180.0),
        "part_cable_base": part_cable_base.rotate(Axis.Z, 180.0),
        "part_rail_left_lower": rails_r_pre["lower"].rotate(Axis.Z, 180.0),
        "part_rail_left_mid": rails_r_pre["mid"].rotate(Axis.Z, 180.0),
        "part_rail_left_upper": rails_r_pre["upper"].rotate(Axis.Z, 180.0),
        "part_rail_right_lower": rails_l_pre["lower"].rotate(Axis.Z, 180.0),
        "part_rail_right_mid": rails_l_pre["mid"].rotate(Axis.Z, 180.0),
        "part_rail_right_upper": rails_l_pre["upper"].rotate(Axis.Z, 180.0),
    }

    # Assembled compound (tiny 0.05 mm visual gap between abutting shells avoids coplanar STL non-manifold)
    assembled_children = [
        parts["part_bottom"].translate((0.0, 0.0, 0.0)),
        parts["part_middle"].translate((0.0, 0.0, seg_h + 0.05)),
        parts["part_top"].translate((0.0, 0.0, 2.0 * seg_h + 0.10)),
        parts["part_top_cap"].translate((0.0, 0.0, 3.0 * seg_h - cap_t + 0.15)),
        parts["part_cable_blanking_cap"].translate((0.0, 0.0, 0.0)),
        parts["part_cable_base"].translate((0.0, 0.0, 0.0)),
        parts["part_rail_left_lower"].translate((0.0, 0.0, 0.0)),
        parts["part_rail_left_mid"].translate((0.0, 0.0, 0.05)),
        parts["part_rail_left_upper"].translate((0.0, 0.0, 0.10)),
        parts["part_rail_right_lower"].translate((0.0, 0.0, 0.0)),
        parts["part_rail_right_mid"].translate((0.0, 0.0, 0.05)),
        parts["part_rail_right_upper"].translate((0.0, 0.0, 0.10)),
    ]
    assembled = Compound(children=assembled_children)

    # Exploded concept compound: showcase all modular features clearly
    exploded_children = [
        parts["part_bottom"].translate((0.0, 0.0, 0.0)),
        parts["part_middle"].translate((0.0, 0.0, seg_h + explode_z)),
        parts["part_top"].translate((0.0, 0.0, 2.0 * seg_h + 2.0 * explode_z)),
        parts["part_top_cap"].translate((0.0, 0.0, 3.0 * seg_h - cap_t + 2.0 * explode_z + explode_cap_z)),
        parts["part_cable_blanking_cap"].translate((explode_blank_x, 0.0, 0.0)),
        parts["part_cable_base"].translate((0.0, explode_base_y, 0.0)),
        parts["part_rail_left_lower"].translate((-explode_x, 0.0, 0.0)),
        parts["part_rail_left_mid"].translate((-explode_x, 0.0, explode_rail_z)),
        parts["part_rail_left_upper"].translate((-explode_x, 0.0, 2.0 * explode_rail_z)),
        parts["part_rail_right_lower"].translate((explode_x, 0.0, 0.0)),
        parts["part_rail_right_mid"].translate((explode_x, 0.0, explode_rail_z)),
        parts["part_rail_right_upper"].translate((explode_x, 0.0, 2.0 * explode_rail_z)),
    ]
    exploded = Compound(children=exploded_children)

    return {"exploded": exploded, "assembled": assembled, "parts": parts}


def _describe_shape(name: str, shape, is_printable_part: bool = False) -> dict:
    bb = shape.bounding_box()
    size = bb.size
    solids = shape.solids()
    vol_mm3 = sum(s.volume for s in solids) if solids else shape.volume
    dims = [round(size.X, 2), round(size.Y, 2), round(size.Z, 2)]
    info = {
        "name": name,
        "solids": len(solids),
        "bbox_min": [round(bb.min.X, 2), round(bb.min.Y, 2), round(bb.min.Z, 2)],
        "bbox_max": [round(bb.max.X, 2), round(bb.max.Y, 2), round(bb.max.Z, 2)],
        "size_mm": dims,
        "volume_cm3": round(vol_mm3 / 1000.0, 2),
    }
    if is_printable_part:
        info["fits_a1_256mm"] = bool(max(dims) <= 256.0)
    return info


def main() -> None:
    params = json.loads(PARAMS_PATH.read_text(encoding="utf-8"))
    exports_dir = PROJECT_DIR / "Exports" / REVISION
    parts_dir = exports_dir / "parts"
    parts_dir.mkdir(parents=True, exist_ok=True)

    result = build_all(params)

    exploded_stl = exports_dir / "P011_v002_exploded.stl"
    assembled_stl = exports_dir / "P011_v002_assembled.stl"
    model_stl = exports_dir / "model.stl"
    model_glb = exports_dir / "model.glb"

    export_stl(result["exploded"], str(exploded_stl), tolerance=0.05, angular_tolerance=0.1)
    export_stl(result["assembled"], str(assembled_stl), tolerance=0.05, angular_tolerance=0.1)
    shutil.copy2(exploded_stl, model_stl)

    summary = []
    for part_name, shape in result["parts"].items():
        part_path = parts_dir / f"{part_name}.stl"
        export_stl(shape, str(part_path), tolerance=0.05, angular_tolerance=0.1)
        summary.append(_describe_shape(part_name, shape, is_printable_part=True))

    summary.append(_describe_shape("P011_v002_assembled", result["assembled"]))
    summary.append(_describe_shape("P011_v002_exploded", result["exploded"]))

    mesh = trimesh.load(model_stl, force="mesh")
    presentation = mesh.copy()
    presentation.apply_scale(0.001)
    presentation.apply_transform(trimesh.transformations.rotation_matrix(-math.pi / 2.0, [1, 0, 0]))
    presentation.export(model_glb)

    checks = {
        "finite": bool(np.isfinite(mesh.vertices).all()),
        "watertight": bool(mesh.is_watertight),
        "consistent_winding": bool(mesh.is_winding_consistent),
        "positive_volume": bool(mesh.volume > 0),
        "nonzero_dimensions": bool((mesh.extents > 0).all()),
        "all_parts_fit_a1_256mm": all(
            p["fits_a1_256mm"] for p in summary if "fits_a1_256mm" in p
        ),
    }
    build_data = {
        "engine": "build123d",
        "revision": REVISION,
        "built_at": datetime.now(timezone.utc).isoformat(),
        "units": {"parameters": "mm", "geometry_engine": "mm", "stl": "mm", "glb": "m"},
        "dimensions_mm": [round(float(x), 3) for x in mesh.extents],
        "volume_mm3": round(float(mesh.volume), 3),
        "checks": checks,
        "verified": all(checks.values()),
        "tools": {"build123d": importlib.metadata.version("build123d")},
        "parts": summary,
        "source_sha256": {
            str(f.relative_to(PROJECT_DIR)): _digest(f)
            for f in sorted(DESIGN_DIR.rglob("*"))
            if f.is_file() and "__pycache__" not in f.parts
        },
        "artifacts": {
            str(f.relative_to(PROJECT_DIR)): _digest(f)
            for f in sorted(exports_dir.rglob("*"))
            if f.is_file()
        },
    }
    (exports_dir / "build.json").write_text(
        json.dumps(build_data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(build_data, indent=2, ensure_ascii=False))
    if not build_data["verified"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
