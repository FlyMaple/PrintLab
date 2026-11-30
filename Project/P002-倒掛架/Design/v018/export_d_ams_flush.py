#!/usr/bin/env python3
"""Export AMS 3-color flush-inlay Part D (Black body + White lines/icon + Blue hex/arrow accents).

All 3 parts sit 100% flush on Z = 0 (face-down on textured PEI bed):
  1. part_D_1_body_black  (3.0mm plate with 0.6mm inlay pockets subtracted + twin 8mm dovetail plugs)
  2. part_D_2_lines_white (0.6mm thick flush inlay: 4 corner L-brackets + tissue icon + 6 hollow hexes)
  3. part_D_3_accent_blue (0.6mm thick flush inlay: 4 solid hex blocks + down-pull chevron arrow)

In Bambu Studio: open the 3MF and click "Yes" to load as a single multi-part object,
then assign Black / White / Blue AMS slots to the 3 named parts. Only the first 3 layers (0.6mm) change color!
"""
from __future__ import annotations

import json
import math
import sys
import tempfile
from pathlib import Path

import trimesh
from build123d import (
    Axis,
    BuildLine,
    BuildPart,
    BuildSketch,
    Compound,
    Location,
    Locations,
    Mesher,
    Mode,
    Plane,
    Polyline,
    RectangleRounded,
    RegularPolygon,
    SlotOverall,
    chamfer,
    export_stl,
    extrude,
    fillet,
    make_face,
)

PROJECT_DIR = Path(__file__).resolve().parents[2]
REVISION = "v018"
SRC_DIR = PROJECT_DIR / "Design" / REVISION
PRINT_DIR = PROJECT_DIR / "Print" / REVISION

sys.path.insert(0, str(PROJECT_DIR / "Design" / "v016"))
import model as v016_model  # noqa: E402

INLAY_DEPTH = 0.60  # Exactly 3 layers at 0.20mm layer height!


def add_stroke_slot_pts(p1: tuple[float, float], p2: tuple[float, float], width: float) -> None:
    dx, dy = p2[0] - p1[0], p2[1] - p1[1]
    seg_len = math.hypot(dx, dy)
    if seg_len < 1e-4:
        return
    cx, cy = (p1[0] + p2[0]) / 2.0, (p1[1] + p2[1]) / 2.0
    ang = math.degrees(math.atan2(dy, dx))
    with Locations((cx, cy)):
        SlotOverall(seg_len + width, width, rotation=ang)


def add_polyline_strokes(pts: list[tuple[float, float]], width: float, closed: bool = False) -> None:
    for i in range(len(pts) - 1):
        add_stroke_slot_pts(pts[i], pts[i + 1], width)
    if closed and len(pts) >= 3:
        add_stroke_slot_pts(pts[-1], pts[0], width)


def make_white_lines_solid(art_plane: Plane, total_w: float, plate_h: float) -> object:
    """Build 0.6mm thick flush inlay for White lines: 4 corner L-brackets + tissue icon + 6 hollow hexes."""
    with BuildPart() as bp:
        with BuildSketch(art_plane) as sk:
            # 1. Four corner short L-brackets
            lx, ly, arm = total_w / 2.0 - 8.5, plate_h / 2.0 - 8.5, 11.5
            for sx in (-1.0, 1.0):
                for sy in (-1.0, 1.0):
                    add_polyline_strokes(
                        [(sx * (lx - arm), sy * ly), (sx * lx, sy * ly), (sx * lx, sy * (ly - arm))],
                        width=1.8,
                        closed=False,
                    )

            # 2. Center pull-down tissue dispenser icon (box + slit + sheet; chevron is Blue accent!)
            s = 1.15
            cy_i = -3.0
            bw, bh = 28.0 * s, 14.0 * s
            top_y = cy_i - 12.0 * s
            bot_y = top_y + bh
            add_polyline_strokes(
                [
                    (-bw * 0.26, bot_y),
                    (-bw * 0.5, bot_y),
                    (-bw * 0.5, top_y),
                    (bw * 0.5, top_y),
                    (bw * 0.5, bot_y),
                    (bw * 0.26, bot_y),
                ],
                width=1.9 * s,
                closed=False,
            )
            with Locations((0.0, bot_y - 3.2 * s)):
                SlotOverall(14.0 * s, 1.5 * s)
            add_polyline_strokes(
                [
                    (-6.0 * s, bot_y - 2.5 * s),
                    (-8.5 * s, bot_y + 7.5 * s),
                    (-2.5 * s, bot_y + 11.0 * s),
                    (3.5 * s, bot_y + 7.8 * s),
                    (9.0 * s, bot_y + 11.2 * s),
                    (6.5 * s, bot_y - 2.5 * s),
                ],
                width=1.9 * s,
                closed=False,
            )

            # 3. 6 hollow hex outlines (3 each side)
            r_hex = 5.4
            for sign in (-1.0, 1.0):
                for hx, hy in [(sign * 47.7, -12.5), (sign * 33.3, -12.5), (sign * 33.3, 12.5)]:
                    with Locations((hx, hy)):
                        RegularPolygon(radius=r_hex, side_count=6, rotation=30)
                        RegularPolygon(radius=r_hex - 1.65, side_count=6, rotation=30, mode=Mode.SUBTRACT)
        extrude(sk.sketch, amount=INLAY_DEPTH)

    p = bp.part
    p.label = "part_D_2_lines_white"
    return p


def make_blue_accent_solid(art_plane: Plane) -> object:
    """Build 0.6mm thick flush inlay for Blue accents: 4 solid hex blocks + bottom down-pull chevron."""
    with BuildPart() as bp:
        with BuildSketch(art_plane) as sk:
            # 1. Down-pull chevron arrow
            s = 1.15
            cy_i = -3.0
            bot_y = (cy_i - 12.0 * s) + 14.0 * s
            arr_y = bot_y + 16.5 * s
            add_polyline_strokes(
                [(-4.2 * s, arr_y - 2.2 * s), (0.0, arr_y + 1.4 * s), (4.2 * s, arr_y - 2.2 * s)],
                width=1.8 * s,
                closed=False,
            )

            # 2. 4 solid hex blocks (2 each side)
            r_hex = 5.4
            for sign in (-1.0, 1.0):
                for hx, hy in [(sign * 40.5, 0.0), (sign * 47.7, 12.5)]:
                    with Locations((hx, hy)):
                        RegularPolygon(radius=r_hex - 0.3, side_count=6, rotation=30)
        extrude(sk.sketch, amount=INLAY_DEPTH)

    p = bp.part
    p.label = "part_D_3_accent_blue"
    return p


def build_ams_d_parts(params: dict) -> tuple[object, object, object]:
    W_clear = float(params["clear_tissue_width_mm"])
    H = float(params["inner_height_mm"])
    t_x = float(params["a_wall_thickness_mm"])
    lip_t = float(params["shelf_lip_thickness_mm"])
    f_over = float(params["front_hook_overhang_mm"])
    rail_zc = float(params["rail_z_center_mm"])
    rail_boss_x = float(params["rail_inner_boss_x_mm"])

    c_f = float(params["part_d_flank_normal_clearance_mm"])
    c_t = float(params["part_d_roof_clearance_mm"])
    male_d, male_n, male_h, _ = v016_model.compute_male_dovetail(params, c_f, c_t)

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
    art_plane = Plane(origin=(0.0, y_front, plate_zc), x_dir=(1, 0, 0), z_dir=(0, 1, 0))

    white_inlay = make_white_lines_solid(art_plane, total_w, plate_h)
    blue_inlay = make_blue_accent_solid(art_plane)

    x_face_r = W_clear / 2.0
    x_deep_r = x_face_r + male_d
    n_half = male_n / 2.0
    h_half = male_h / 2.0

    with BuildPart() as bp_body:
        with BuildSketch(front_plane) as sk_plate:
            with Locations((0.0, -plate_zc)):
                RectangleRounded(total_w, plate_h, radius=r_match)
        extrude(sk_plate.sketch, amount=d_thick)

        front_edges = [e for e in bp_body.edges() if abs(e.center().Y - y_front) < 0.1]
        if front_edges:
            fillet(front_edges, radius=d_edge_r)

        back_edges = [e for e in bp_body.edges() if abs(e.center().Y - y_back) < 0.1]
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
        plug_tip_edges = [e for e in bp_body.edges() if abs(e.center().Y - y_plug_tip) < 0.1]
        if plug_tip_edges:
            chamfer(plug_tip_edges, length=plug_chamfer)

    # Subtract exact inlay volumes from black body so there is ZERO boolean overlap in Bambu Studio!
    body_black = bp_body.part - white_inlay - blue_inlay
    body_black.label = "part_D_1_body_black"
    return body_black, white_inlay, blue_inlay


def verify_part(shape, name: str) -> dict:
    with tempfile.TemporaryDirectory() as td:
        p = Path(td) / f"{name}.stl"
        export_stl(shape, str(p), tolerance=0.04, angular_tolerance=0.1)
        m = trimesh.load(p, force="mesh")
        bb = shape.bounding_box()
        return {
            "name": name,
            "valid": bool(shape.is_valid),
            "watertight": bool(m.is_watertight),
            "z_min_mm": round(bb.min.Z, 3),
            "z_max_mm": round(bb.max.Z, 3),
            "volume_mm3": round(float(m.volume), 1),
        }


def main() -> None:
    PRINT_DIR.mkdir(parents=True, exist_ok=True)
    params = json.loads((SRC_DIR / "params.json").read_text(encoding="utf-8"))

    body_b, lines_w, accent_bl = build_ams_d_parts(params)

    # Rotate all 3 parts together by +90 deg around X -> front face (-Y) lies 100% flush on Z=0 PEI bed,
    # while the twin 8mm rear dovetail plugs (+Y) grow cleanly UPWARD (+Z)!
    body_r = body_b.rotate(Axis.X, 90)
    lines_r = lines_w.rotate(Axis.X, 90)
    accent_r = accent_bl.rotate(Axis.X, 90)

    bb = body_r.bounding_box()
    shift = Location((128.0 - (bb.min.X + bb.max.X) / 2.0, 128.0 - (bb.min.Y + bb.max.Y) / 2.0, -bb.min.Z))
    body_f = body_r.move(shift)
    lines_f = lines_r.move(shift)
    accent_f = accent_r.move(shift)
    body_f.label = "part_D_1_body_black"
    lines_f.label = "part_D_2_lines_white"
    accent_f.label = "part_D_3_accent_blue"

    stats = [
        verify_part(body_f, "part_D_1_body_black"),
        verify_part(lines_f, "part_D_2_lines_white"),
        verify_part(accent_f, "part_D_3_accent_blue"),
    ]

    comp = Compound(children=[body_f, lines_f, accent_f], label="plate_D_ams_flush_3color")
    out_3mf = PRINT_DIR / "plate_D_ams_flush_3color.3mf"
    mesher = Mesher()
    mesher.add_shape(comp)
    mesher.write(str(out_3mf))

    report = {
        "file": str(out_3mf.relative_to(PROJECT_DIR)),
        "color_scheme": "Black body + White lines/icon + Tech Blue hex/arrow accents",
        "inlay_depth_mm": INLAY_DEPTH,
        "bambu_studio_tip": "開啟 3MF 時選『是』載入為多零件單一物件，再於左側物件列表分別指派 黑 / 白 / 藍 AMS 槽位（僅前 3 層換色，0 支撐）",
        "parts": stats,
    }
    print(json.dumps(report, ensure_ascii=False, indent=2))
    assert all(s["valid"] and s["watertight"] and abs(s["z_min_mm"]) < 1e-3 for s in stats)


if __name__ == "__main__":
    main()
