#!/usr/bin/env python3
"""Parametric build123d model for P011 modular corner power-strip cover (v001 concept)."""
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
    Locations,
    Mode,
    Plane,
    Polyline,
    SlotOverall,
    ThreePointArc,
    chamfer,
    export_stl,
    extrude,
    fillet,
    make_face,
)

DESIGN_DIR = Path(__file__).resolve().parent
REVISION = DESIGN_DIR.name
PROJECT_DIR = DESIGN_DIR.parents[1]
PARAMS_PATH = DESIGN_DIR / "params.json"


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

    # Outer boundary offset inward by offset_outer
    r_out = radius - offset_outer
    x_side_out = half_w - offset_outer
    y_arc_out = _side_arc_y(x_side_out, r_out)
    y_front_out = y_front - offset_outer
    y_side_start_out = half_w + offset_outer * (math.sqrt(2.0) - 1.0)
    x_back_out = back_open_half - offset_outer * inv_sqrt2
    y_back_out = back_open_half + offset_outer * inv_sqrt2

    # Inner boundary offset inward by offset_inner
    r_in = radius - offset_inner
    x_side_in = half_w - offset_inner
    y_arc_in = _side_arc_y(x_side_in, r_in)
    y_front_in = y_front - offset_inner
    y_side_start_in = half_w + offset_inner * (math.sqrt(2.0) - 1.0)
    x_back_in = back_open_half - offset_inner * inv_sqrt2
    y_back_in = back_open_half + offset_inner * inv_sqrt2

    with BuildSketch(Plane.XY) as sk:
        with BuildLine():
            # Right rear end-cap (from outer back edge to inner back edge)
            Polyline((x_back_out, y_back_out), (x_back_in, y_back_in))
            # Inner right 45-deg wing and inner right straight side
            Polyline(
                (x_back_in, y_back_in),
                (x_side_in, y_side_start_in),
                (x_side_in, y_arc_in),
            )
            # Inner front arc (right to left)
            ThreePointArc((x_side_in, y_arc_in), (0.0, y_front_in), (-x_side_in, y_arc_in))
            # Inner left straight side and inner left 45-deg wing
            Polyline(
                (-x_side_in, y_arc_in),
                (-x_side_in, y_side_start_in),
                (-x_back_in, y_back_in),
            )
            # Left rear end-cap
            Polyline((-x_back_in, y_back_in), (-x_back_out, y_back_out))
            # Outer left 45-deg wing and outer left straight side
            Polyline(
                (-x_back_out, y_back_out),
                (-x_side_out, y_side_start_out),
                (-x_side_out, y_arc_out),
            )
            # Outer front arc (left to right)
            ThreePointArc((-x_side_out, y_arc_out), (0.0, y_front_out), (x_side_out, y_arc_out))
            # Outer right straight side and outer right 45-deg wing
            Polyline(
                (x_side_out, y_arc_out),
                (x_side_out, y_side_start_out),
                (x_back_out, y_back_out),
            )
        make_face()
    return sk.sketch


def _make_full_cap_face(half_w: float, y_arc_start: float, y_front: float, pole_notch: float):
    """Build the 90-degree corner-to-arc top cap 2D face with a compact rear corner pole notch."""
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
        # Flat corner cut across the 90-deg apex: at y = cut_y, width across corner is 2 * cut_y
        cut_y = pole_notch * 0.55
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
    """Add left & right inner T-slot guide bosses to a shell segment without piercing outer wall."""
    boss_height = z_end - z_start
    if boss_height <= 0:
        return part

    inner_x = half_w - wall_t
    # Boss protrudes inward from inner_x by rail_d + 2.0 mm (overlap 0.8 mm into inner wall for clean union)
    boss_depth = rail_d + 1.5
    slot_neck_w = rail_w * 0.48 + 2.0 * clearance
    slot_head_w = rail_w * 0.78 + 2.0 * clearance
    slot_neck_d = 3.2
    slot_head_d = 4.6

    with BuildPart() as bp:
        add_overlap = 0.8
        for sign in (-1.0, 1.0):
            cx_boss = sign * (inner_x + add_overlap - (boss_depth + add_overlap) / 2.0)
            with Locations((cx_boss, boss_y_center, z_start)):
                Box(
                    boss_depth + add_overlap,
                    boss_y_len,
                    boss_height,
                    align=(Align.CENTER, Align.CENTER, Align.MIN),
                )
        # Subtract inner T-channel slots (pointing toward X=0)
        for sign in (-1.0, 1.0):
            # Neck opening at the inward face of boss
            inward_face_x = sign * (inner_x - boss_depth)
            cx_neck = inward_face_x + sign * (slot_neck_d / 2.0 - 0.5)
            cx_head = inward_face_x + sign * (slot_neck_d + slot_head_d / 2.0 - 0.3)
            with Locations((cx_neck, boss_y_center, z_start - 0.5)):
                Box(
                    slot_neck_d + 1.0,
                    slot_neck_w,
                    boss_height + 1.0,
                    align=(Align.CENTER, Align.CENTER, Align.MIN),
                    mode=Mode.SUBTRACT,
                )
            with Locations((cx_head, boss_y_center, z_start - 0.5)):
                Box(
                    slot_head_d,
                    slot_head_w,
                    boss_height + 1.0,
                    align=(Align.CENTER, Align.CENTER, Align.MIN),
                    mode=Mode.SUBTRACT,
                )
    return part + bp.part


def _cut_side_vents(
    part,
    half_w: float,
    wall_t: float,
    vent_y_center: float,
    vent_z_center: float,
    vent_count: int,
    vent_w: float,
    vent_h: float,
    vent_pitch: float,
):
    """Cut vertical stadium vent slots symmetrically through both left and right straight side walls."""
    span_x = 2.0 * (half_w + 6.0)
    start_y = vent_y_center - 0.5 * (vent_count - 1) * vent_pitch

    with BuildPart() as cutters:
        with BuildSketch(Plane.YZ.offset(-(half_w + 6.0))):
            for idx in range(vent_count):
                y_pos = start_y + idx * vent_pitch
                with Locations((y_pos, vent_z_center)):
                    SlotOverall(vent_h, vent_w, rotation=90.0)
        extrude(amount=span_x)
    return part - cutters.part


def _build_segment_shell(
    params: dict,
    has_bottom_socket: bool,
    has_top_tenon: bool,
    has_base_flange: bool,
    has_cable_cutout: bool,
    has_top_cap: bool,
):
    """Build one of the three enclosure segments (bottom, middle, or top)."""
    seg_h = float(params["segment_height"])
    half_w = float(params["front_width"]) / 2.0
    y_front = float(params["total_depth"])
    wall_t = float(params["wall_thickness"])
    back_open_half = float(params["back_open_width"]) / 2.0
    top_t = float(params["top_thickness"])
    pole_notch = float(params["corner_pole_notch"])

    tenon_h = float(params["tenon_height"])
    clearance = float(params["tenon_clearance"])
    socket_depth = tenon_h + 0.3

    base_flange_w = float(params["base_flange_width"])
    base_flange_h = float(params["base_flange_height"])
    cable_w = float(params["cable_cutout_width"])
    cable_h = float(params["cable_cutout_height"])

    vent_count = int(params["vent_count"])
    vent_w = float(params["vent_width"])
    vent_h = float(params["vent_height"])
    vent_pitch = float(params["vent_pitch"])

    rail_w = float(params["rail_width"])
    rail_d = float(params["rail_depth"])

    # Geometric layout constants along Y
    # Flat side wall runs from y=72 to y=120 (48 mm); front arc sagitta = 20 mm
    y_arc_start = y_front - 20.0
    boss_y_center = half_w + 6.0  # y = 78.0 (100% on flat wall y >= 72)
    boss_y_len = 12.0             # spans y = 72.0 .. 84.0 (wider than slot_head_w 9.86)
    vent_y_center = 103.0         # 5 slots span y = 86.6 .. 119.4 (clear of boss & front arc)
    vent_pitch = min(vent_pitch, 7.2)
    vent_z_center = seg_h * 0.54  # z = 97.2

    with BuildPart() as seg:
        # 1. Main body wall
        if has_bottom_socket:
            # Lower socket zone: thin outer skirt (0 .. wall_t/2)
            socket_face = _make_u_shell_face(
                half_w, back_open_half, y_arc_start, y_front, 0.0, wall_t * 0.5
            )
            extrude(to_extrude=socket_face, amount=socket_depth)
            # Upper main wall above socket
            body_face = _make_u_shell_face(
                half_w, back_open_half, y_arc_start, y_front, 0.0, wall_t
            )
            extrude(to_extrude=body_face.moved(Plane.XY.offset(socket_depth).location), amount=seg_h - socket_depth)
        else:
            body_face = _make_u_shell_face(
                half_w, back_open_half, y_arc_start, y_front, 0.0, wall_t
            )
            extrude(to_extrude=body_face, amount=seg_h)

        # 2. Top male tenon lip (inset from outer face, extends upward +tenon_h)
        if has_top_tenon:
            tenon_out = wall_t * 0.5 + clearance
            tenon_in = wall_t + 1.0
            tenon_face = _make_u_shell_face(
                half_w, back_open_half, y_arc_start, y_front, tenon_out, tenon_in
            )
            extrude(to_extrude=tenon_face.moved(Plane.XY.offset(seg_h).location), amount=tenon_h)
            # Support-free inner transition collar below tenon
            collar_face = _make_u_shell_face(
                half_w, back_open_half, y_arc_start, y_front, wall_t - 0.5, tenon_in
            )
            extrude(to_extrude=collar_face.moved(Plane.XY.offset(seg_h - 3.0).location), amount=3.0)

        # 3. Bottom stability flange (inward lip at z = 0 .. base_flange_h)
        if has_base_flange:
            flange_face = _make_u_shell_face(
                half_w, back_open_half, y_arc_start, y_front, wall_t - 0.4, wall_t + base_flange_w
            )
            extrude(to_extrude=flange_face, amount=base_flange_h)

        # 4. Top cap (for top segment only)
        if has_top_cap:
            cap_face = _make_full_cap_face(half_w, y_arc_start, y_front, pole_notch)
            extrude(to_extrude=cap_face.moved(Plane.XY.offset(seg_h - top_t).location), amount=top_t)

    part = seg.part

    # 5. Add inner rail guide bosses (avoid bottom flange/cable area and top socket/cap)
    z_boss_start = (base_flange_h + 4.0) if has_base_flange else (socket_depth + 4.0)
    z_boss_end = (seg_h - top_t - 6.0) if has_top_cap else (seg_h - 4.0)
    if has_cable_cutout:
        z_boss_start = max(z_boss_start, cable_h + 6.0)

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

    # 6. Cut cable exit on bottom segment (-X pre-rotation -> +X right side after 180-deg Z rotation)
    # Start right at the rear open edge and clear the full base flange width so no sliver remains
    if has_cable_cutout:
        cut_y_start = back_open_half - 1.0
        with BuildPart() as cable_cut:
            with Locations((-(half_w - 10.0), cut_y_start + cable_w * 0.5, -1.0)):
                Box(
                    50.0,
                    cable_w,
                    cable_h + 1.0,
                    align=(Align.CENTER, Align.CENTER, Align.MIN),
                )
        part = part - cable_cut.part

    # 7. Cut side cooling vents
    part = _cut_side_vents(
        part,
        half_w=half_w,
        wall_t=wall_t,
        vent_y_center=vent_y_center,
        vent_z_center=vent_z_center,
        vent_count=vent_count,
        vent_w=vent_w,
        vent_h=vent_h,
        vent_pitch=vent_pitch,
    )

    # Subtle seam chamfer on mating outer edges for visual definition
    if has_top_tenon:
        try:
            seam_edges = part.edges().filter_by(
                lambda e: abs(e.center().Z - seg_h) < 0.05 and e.center().Y > back_open_half + 1.0
            )
            if seam_edges:
                part = chamfer(seam_edges, length=0.45)
        except Exception:
            pass
    if has_bottom_socket:
        try:
            btm_edges = part.edges().filter_by(
                lambda e: abs(e.center().Z) < 0.05 and e.center().Y > back_open_half + 1.0
            )
            if btm_edges:
                part = chamfer(btm_edges, length=0.45)
        except Exception:
            pass

    # Subtle top bevel on top cap
    if has_top_cap:
        try:
            top_edges = part.edges().filter_by(lambda e: abs(e.center().Z - seg_h) < 0.05)
            if top_edges:
                part = chamfer(top_edges, length=1.0)
        except Exception:
            pass

    return part


def _build_inner_rail(params: dict, sign: float):
    """Build one vertical internal support rail (sign = -1 left, +1 right) positioned at assembled coordinates."""
    seg_h = float(params["segment_height"])
    half_w = float(params["front_width"]) / 2.0
    wall_t = float(params["wall_thickness"])
    rail_w = float(params["rail_width"])
    rail_d = float(params["rail_depth"])
    rail_h = float(params["rail_height"])
    cable_h = float(params["cable_cutout_height"])

    boss_y_center = half_w + 6.0
    inner_x = half_w - wall_t
    boss_depth = rail_d + 1.5
    inward_face_x = sign * (inner_x - boss_depth)

    # Rail Z range: starts above bottom cable cutout / flange, spans across middle into top segment
    z_start = max(cable_h + 8.0, 34.0)
    z_end = min(z_start + rail_h, seg_h * 3.0 - float(params["top_thickness"]) - 10.0)
    actual_h = z_end - z_start

    # T-profile tongue engaging the boss slot + structural spine inside the enclosure
    spine_thick = 5.0
    neck_w = rail_w * 0.48
    head_w = rail_w * 0.78
    neck_d = 3.6
    head_d = 4.2

    with BuildPart() as rail:
        # Structural spine just inside inward_face_x
        cx_spine = inward_face_x - sign * (spine_thick * 0.5 + 0.3)
        with Locations((cx_spine, boss_y_center, z_start)):
            Box(
                spine_thick,
                rail_w,
                actual_h,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
            )
        # T-neck bridging into the boss
        cx_neck = inward_face_x + sign * (neck_d * 0.5 - 0.5)
        with Locations((cx_neck, boss_y_center, z_start)):
            Box(
                neck_d + 0.5,
                neck_w,
                actual_h,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
            )
        # T-head riding inside the boss pocket
        cx_head = inward_face_x + sign * (neck_d + head_d * 0.5 - 0.6)
        with Locations((cx_head, boss_y_center, z_start)):
            Box(
                head_d,
                head_w,
                actual_h,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
            )
        # Segment locator ribs at z = seg_h and z = 2*seg_h on the inner spine face
        for z_rib in (seg_h, 2.0 * seg_h):
            cx_rib = inward_face_x - sign * (spine_thick + 1.2)
            with Locations((cx_rib, boss_y_center, z_rib)):
                Box(
                    2.0,
                    rail_w + 2.0,
                    6.0,
                    align=(Align.CENTER, Align.CENTER, Align.CENTER),
                )

    return rail.part


def build_all(params: dict) -> dict:
    """Build all 5 parts, assembled compound, and exploded concept compound."""
    seg_h = float(params["segment_height"])
    explode_z = float(params["explode_z_gap"])
    explode_x = float(params["explode_x_rail_offset"])

    # Local-origin printable parts
    part_bottom = _build_segment_shell(
        params,
        has_bottom_socket=False,
        has_top_tenon=True,
        has_base_flange=True,
        has_cable_cutout=True,
        has_top_cap=False,
    )
    part_middle = _build_segment_shell(
        params,
        has_bottom_socket=True,
        has_top_tenon=True,
        has_base_flange=False,
        has_cable_cutout=False,
        has_top_cap=False,
    )
    part_top = _build_segment_shell(
        params,
        has_bottom_socket=True,
        has_top_tenon=False,
        has_base_flange=False,
        has_cable_cutout=False,
        has_top_cap=True,
    )
    part_rail_left = _build_inner_rail(params, sign=-1.0)
    part_rail_right = _build_inner_rail(params, sign=1.0)

    # Orient all parts so curved front faces -Y (matching Forma Front/ISO hero angle)
    part_bottom = part_bottom.rotate(Axis.Z, 180.0)
    part_middle = part_middle.rotate(Axis.Z, 180.0)
    part_top = part_top.rotate(Axis.Z, 180.0)
    part_rail_left = part_rail_left.rotate(Axis.Z, 180.0)
    part_rail_right = part_rail_right.rotate(Axis.Z, 180.0)

    # Assembled positions: slight 0.05 mm visual clearance or fused shell?
    # Keep tiny 0.05 mm vertical stack separation in preview compound so STL shells never share coplanar faces
    asm_bottom = part_bottom.translate((0.0, 0.0, 0.0))
    asm_middle = part_middle.translate((0.0, 0.0, seg_h + 0.05))
    asm_top = part_top.translate((0.0, 0.0, 2.0 * seg_h + 0.10))
    asm_rail_left = part_rail_left.translate((0.0, 0.0, 0.0))
    asm_rail_right = part_rail_right.translate((0.0, 0.0, 0.0))

    assembled = Compound(
        children=[asm_bottom, asm_middle, asm_top, asm_rail_left, asm_rail_right]
    )

    # Exploded positions (clear vertical separation + rails shifted outward along X)
    exp_bottom = part_bottom.translate((0.0, 0.0, 0.0))
    exp_middle = part_middle.translate((0.0, 0.0, seg_h + explode_z))
    exp_top = part_top.translate((0.0, 0.0, 2.0 * seg_h + 2.0 * explode_z))
    # Shift rails vertically to center of stack and outward beyond the side walls
    exp_rail_left = part_rail_left.translate((explode_x, 0.0, explode_z))
    exp_rail_right = part_rail_right.translate((-explode_x, 0.0, explode_z))

    exploded = Compound(
        children=[exp_bottom, exp_middle, exp_top, exp_rail_left, exp_rail_right]
    )

    return {
        "exploded": exploded,
        "assembled": assembled,
        "parts": {
            "part_bottom": part_bottom,
            "part_middle": part_middle,
            "part_top": part_top,
            "part_rail_left": part_rail_left,
            "part_rail_right": part_rail_right,
        },
    }


def _digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _describe_shape(name: str, shape) -> dict:
    bb = shape.bounding_box()
    size = bb.size
    solids = shape.solids()
    vol_mm3 = sum(s.volume for s in solids) if solids else shape.volume
    return {
        "name": name,
        "solids": len(solids),
        "bbox_min": [round(bb.min.X, 2), round(bb.min.Y, 2), round(bb.min.Z, 2)],
        "bbox_max": [round(bb.max.X, 2), round(bb.max.Y, 2), round(bb.max.Z, 2)],
        "size_mm": [round(size.X, 2), round(size.Y, 2), round(size.Z, 2)],
        "volume_cm3": round(vol_mm3 / 1000.0, 2),
    }


def main() -> None:
    params = json.loads(PARAMS_PATH.read_text(encoding="utf-8"))
    exports_dir = PROJECT_DIR / "Exports" / REVISION
    parts_dir = exports_dir / "parts"
    parts_dir.mkdir(parents=True, exist_ok=True)

    result = build_all(params)

    exploded_stl = exports_dir / "P011_v001_exploded.stl"
    assembled_stl = exports_dir / "P011_v001_assembled.stl"
    model_stl = exports_dir / "model.stl"
    model_glb = exports_dir / "model.glb"

    export_stl(result["exploded"], str(exploded_stl), tolerance=0.05, angular_tolerance=0.1)
    export_stl(result["assembled"], str(assembled_stl), tolerance=0.05, angular_tolerance=0.1)
    shutil.copy2(exploded_stl, model_stl)

    summary = []
    for part_name, shape in result["parts"].items():
        part_path = parts_dir / f"{part_name}.stl"
        export_stl(shape, str(part_path), tolerance=0.05, angular_tolerance=0.1)
        summary.append(_describe_shape(part_name, shape))

    summary.append(_describe_shape("P011_v001_assembled", result["assembled"]))
    summary.append(_describe_shape("P011_v001_exploded", result["exploded"]))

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
