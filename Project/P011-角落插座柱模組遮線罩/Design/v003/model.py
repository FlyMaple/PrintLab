#!/usr/bin/env python3
"""Parametric build123d model for P011 thin-wall test-and-keep release (v003)."""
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
    ThreePointArc,
    chamfer,
    export_stl,
    extrude,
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
    """Build exact analytical closed 2D face for the U-shaped corner enclosure wall."""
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
    tip_h = hw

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
    seg_h: float,
    has_bottom_socket: bool,
    has_top_tenon: bool,
    has_discrete_feet: bool,
    has_cable_cutouts: bool,
    has_top_exhaust: bool,
    has_vents: bool = True,
):
    """Build a thin-wall, 100% support-free segment shell (or short socket test ring)."""
    half_w = float(params["front_width"]) / 2.0
    y_front = float(params["total_depth"])
    wall_t = float(params["wall_thickness"])
    joint_wall_t = float(params["joint_wall_thickness"])
    skirt_t = float(params["socket_skirt_thickness"])
    tenon_t = float(params["tenon_thickness"])
    back_open_half = float(params["back_open_width"]) / 2.0

    tenon_h = float(params["tenon_height"])
    clearance = float(params["tenon_clearance"])
    socket_depth = tenon_h + 0.4

    foot_h = float(params["foot_height"])
    foot_w = float(params["foot_width"])
    cable_w = float(params["cable_cutout_width"])
    cable_front_h = float(params["cable_cutout_front_height"])

    vent_count = int(params["vent_count"])
    vent_w = float(params["vent_width"])
    vent_h = float(params["vent_height"])
    vent_pitch = float(params["vent_pitch"])

    cap_t = float(params["top_cap_thickness"])
    exhaust_gap = float(params["top_exhaust_gap"])

    y_arc_start = y_front - 20.0
    vent_y_center = 104.5
    vent_z_center = seg_h * 0.54
    taper_h = 2.0

    with BuildPart() as seg:
        main_face = _make_u_shell_face(
            half_w, back_open_half, y_arc_start, y_front, 0.0, wall_t
        )

        # 1. Bottom female socket with zero-ledge 45-degree internal transition
        if has_bottom_socket:
            socket_face = _make_u_shell_face(
                half_w, back_open_half, y_arc_start, y_front, 0.0, skirt_t
            )
            thick_face = _make_u_shell_face(
                half_w, back_open_half, y_arc_start, y_front, 0.0, joint_wall_t
            )
            extrude(to_extrude=socket_face, amount=socket_depth)
            # 45-deg gradual transition from 1.2 mm skirt up to 2.8 mm joint shoulder (zero horizontal step!)
            loft(
                sections=[
                    socket_face.moved(Plane.XY.offset(socket_depth).location),
                    thick_face.moved(Plane.XY.offset(socket_depth + taper_h).location),
                ]
            )
            # Smooth taper back to 1.6 mm main wall
            loft(
                sections=[
                    thick_face.moved(Plane.XY.offset(socket_depth + taper_h).location),
                    main_face.moved(Plane.XY.offset(socket_depth + 2.0 * taper_h).location),
                ]
            )
            body_start = socket_depth + 2.0 * taper_h
        else:
            body_start = 0.0

        # 2. Main wall + top male tenon
        if has_top_tenon:
            body_end = seg_h - taper_h - 1.5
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
                amount=1.5,
            )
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
            top_z = (seg_h - cap_t) if has_top_exhaust else seg_h
            extrude(
                to_extrude=main_face.moved(Plane.XY.offset(body_start).location),
                amount=top_z - body_start,
            )

        # 3. Discrete bottom load-bearing pads (enlarge first-layer bed contact on thin 1.6 mm wall)
        if has_discrete_feet:
            with Locations((0.0, y_front - wall_t - 3.0, 0.0)):
                Box(foot_w, 6.0, foot_h, align=(Align.CENTER, Align.CENTER, Align.MIN))
            for sign in (-1.0, 1.0):
                with Locations((sign * (half_w - wall_t - 3.2), y_arc_start - 8.0, 0.0)):
                    Box(6.0, foot_w, foot_h, align=(Align.CENTER, Align.CENTER, Align.MIN))

    part = seg.part

    # 4. Top tenon lead-in bevel for smooth slip fit
    if has_top_tenon:
        try:
            tenon_edges = part.edges().filter_by(lambda e: abs(e.center().Z - (seg_h + tenon_h)) < 0.05)
            if tenon_edges:
                part = chamfer(tenon_edges, length=0.35)
        except Exception:
            pass

    # 5. Symmetric left & right full-length 45-degree sloped cable cutouts (zero horizontal overhang!)
    if has_cable_cutouts:
        y0 = back_open_half - 1.0
        y1 = y0 + cable_w
        z_front = cable_front_h
        z_rear = cable_front_h + (y1 - y0)  # exact 45-deg continuous ramp from front to rear open edge
        with BuildPart() as cable_cuts:
            for sign in (-1.0, 1.0):
                x_plane = sign * (half_w + 5.0)
                with BuildSketch(Plane.YZ.offset(x_plane)):
                    with BuildLine():
                        Polyline(
                            (y0, -1.0),
                            (y1, -1.0),
                            (y1, z_front),
                            (y0, z_rear),
                            (y0, -1.0),
                        )
                    make_face()
                extrude(amount=-sign * 34.0)
        part = part - cable_cuts.part

    # 6. High-level exhaust notches at top rim under cap
    if has_top_exhaust and exhaust_gap > 0:
        top_z = seg_h - cap_t
        with BuildPart() as exhaust_cut:
            with Locations((0.0, vent_y_center, top_z - exhaust_gap * 0.5)):
                Box(
                    2.0 * (half_w + 6.0),
                    34.0,
                    exhaust_gap + 0.5,
                    align=(Align.CENTER, Align.CENTER, Align.CENTER),
                )
        part = part - exhaust_cut.part

    # 7. Support-free 45-deg pointed-arch cooling vents
    if has_vents:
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
    """Build the thin 1.6 mm flat-print top cap (flipped flat on bed for printing)."""
    half_w = float(params["front_width"]) / 2.0
    y_front = float(params["total_depth"])
    wall_t = float(params["wall_thickness"])
    cap_t = float(params["top_cap_thickness"])
    skirt_t = float(params["top_cap_skirt_thickness"])
    skirt_h = float(params["top_cap_skirt_height"])
    pole_notch = float(params["corner_pole_notch"])
    clearance = float(params["tenon_clearance"])

    y_arc_start = y_front - 20.0
    back_open_half = float(params["back_open_width"]) / 2.0

    with BuildPart() as cap:
        cap_face = _make_full_cap_face(half_w, y_arc_start, y_front, pole_notch)
        extrude(to_extrude=cap_face, amount=cap_t)

        skirt_out = wall_t + clearance
        skirt_in = skirt_out + skirt_t
        skirt_face = _make_u_shell_face(
            half_w, back_open_half + 4.0, y_arc_start, y_front, skirt_out, skirt_in
        )
        extrude(
            to_extrude=skirt_face.moved(Plane.XY.offset(-skirt_h).location),
            amount=skirt_h,
        )

    part = cap.part
    try:
        top_edges = part.edges().filter_by(lambda e: abs(e.center().Z - cap_t) < 0.05)
        if top_edges:
            part = chamfer(top_edges, length=0.35)
    except Exception:
        pass
    return part


def build_all(params: dict) -> dict:
    """Build all 4 main enclosure parts + optional 20 mm socket fit test ring."""
    seg_h = float(params["segment_height"])
    cap_t = float(params["top_cap_thickness"])
    explode_z = float(params["explode_z_gap"])
    explode_cap_z = float(params["explode_cap_z_gap"])

    part_bottom = _build_segment_shell(
        params,
        seg_h=seg_h,
        has_bottom_socket=False,
        has_top_tenon=True,
        has_discrete_feet=True,
        has_cable_cutouts=True,
        has_top_exhaust=False,
        has_vents=True,
    )
    part_middle = _build_segment_shell(
        params,
        seg_h=seg_h,
        has_bottom_socket=True,
        has_top_tenon=True,
        has_discrete_feet=False,
        has_cable_cutouts=False,
        has_top_exhaust=False,
        has_vents=True,
    )
    part_top = _build_segment_shell(
        params,
        seg_h=seg_h,
        has_bottom_socket=True,
        has_top_tenon=False,
        has_discrete_feet=False,
        has_cable_cutouts=False,
        has_top_exhaust=True,
        has_vents=True,
    )
    part_top_cap = _build_top_cap(params)

    # 20 mm short socket fit test ring (matches part_middle's exact bottom socket geometry)
    test_socket_ring = _build_segment_shell(
        params,
        seg_h=20.0,
        has_bottom_socket=True,
        has_top_tenon=False,
        has_discrete_feet=False,
        has_cable_cutouts=False,
        has_top_exhaust=False,
        has_vents=False,
    )

    parts = {
        "part_bottom": part_bottom.rotate(Axis.Z, 180.0),
        "part_middle": part_middle.rotate(Axis.Z, 180.0),
        "part_top": part_top.rotate(Axis.Z, 180.0),
        "part_top_cap": part_top_cap.rotate(Axis.Z, 180.0),
        "test_socket_ring": test_socket_ring.rotate(Axis.Z, 180.0),
    }

    assembled = Compound(
        children=[
            parts["part_bottom"].translate((0.0, 0.0, 0.0)),
            parts["part_middle"].translate((0.0, 0.0, seg_h + 0.05)),
            parts["part_top"].translate((0.0, 0.0, 2.0 * seg_h + 0.10)),
            parts["part_top_cap"].translate((0.0, 0.0, 3.0 * seg_h - cap_t + 0.15)),
        ]
    )

    exploded = Compound(
        children=[
            parts["part_bottom"].translate((0.0, 0.0, 0.0)),
            parts["part_middle"].translate((0.0, 0.0, seg_h + explode_z)),
            parts["part_top"].translate((0.0, 0.0, 2.0 * seg_h + 2.0 * explode_z)),
            parts["part_top_cap"].translate(
                (0.0, 0.0, 3.0 * seg_h - cap_t + 2.0 * explode_z + explode_cap_z)
            ),
        ]
    )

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

    exploded_stl = exports_dir / "P011_v003_exploded.stl"
    assembled_stl = exports_dir / "P011_v003_assembled.stl"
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

    summary.append(_describe_shape("P011_v003_assembled", result["assembled"]))
    summary.append(_describe_shape("P011_v003_exploded", result["exploded"]))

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
