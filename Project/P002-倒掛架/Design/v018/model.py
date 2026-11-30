#!/usr/bin/env python3
"""P002 v018: Final Production Release with T3-B Tech-Hex + Corner L-Brackets Part D.

Parts:
  - Part A (Left & Right): 100% identical to v014 (compatible with already-printed A1 & A2).
  - Part B (Smooth c_f=0.35mm, engraved 'B 0.35') & Part C (Snug c_f=0.25mm, engraved 'C 0.25'):
    100% identical to v016.
  - Part D (Final T3-B Design): 138 x 88 x 3.0mm minimalist rounded cover plate featuring:
      * Center pull-down tissue dispenser geometric icon (zero text, zero numbers)
      * Symmetrical left/right 5-hex wings mixing hollow hex outlines & solid recessed hex blocks
      * 4 corner short L-bracket framing lines (camera viewfinder / tactical aesthetic)
      * All grooves 0.65mm deep for crisp shadow & 100% support-free face-down PEI printing
      * Twin 8.0mm rear dovetail plugs (c_f=0.25mm Snug fit + 0.75mm lead-in chamfer)
"""
from __future__ import annotations

import hashlib
import json
import math
import sys
import tempfile
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFont
from build123d import (
    Axis,
    BuildLine,
    BuildPart,
    BuildSketch,
    Compound,
    ExportSVG,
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
    export_step,
    export_stl,
    extrude,
    fillet,
    make_face,
)

PROJECT_DIR = Path(__file__).resolve().parents[2]
REVISION = "v018"
SRC_DIR = PROJECT_DIR / "Design" / REVISION
OUT_DIR = PROJECT_DIR / "Exports" / REVISION
PREVIEW_DIR = PROJECT_DIR / "Preview" / REVISION
PRINT_DIR = PROJECT_DIR / "Print" / REVISION

# Reuse identical A, B, C, sim_tissue, and dovetail math from v016
sys.path.insert(0, str(PROJECT_DIR / "Design" / "v016"))
import model as v016_model  # noqa: E402

PART_COLORS = v016_model.PART_COLORS
GROOVE_DEPTH = 0.65


def add_stroke_slot_pts(p1: tuple[float, float], p2: tuple[float, float], width: float) -> None:
    """Draw a rounded-cap slot segment between p1 and p2 inside an active BuildSketch."""
    dx = p2[0] - p1[0]
    dy = p2[1] - p1[1]
    seg_len = math.hypot(dx, dy)
    if seg_len < 1e-4:
        return
    cx = (p1[0] + p2[0]) / 2.0
    cy = (p1[1] + p2[1]) / 2.0
    ang = math.degrees(math.atan2(dy, dx))
    with Locations((cx, cy)):
        SlotOverall(seg_len + width, width, rotation=ang)


def add_polyline_strokes(pts: list[tuple[float, float]], width: float, closed: bool = False) -> None:
    """Trace a polyline as connected rounded-cap slots in an active BuildSketch."""
    n = len(pts)
    for i in range(n - 1):
        add_stroke_slot_pts(pts[i], pts[i + 1], width)
    if closed and n >= 3:
        add_stroke_slot_pts(pts[-1], pts[0], width)


def build_part_d_final(params: dict) -> object:
    """Build Final Part D with T3-B center tissue icon + hollow/solid hex wings + 4 corner L-brackets."""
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

    total_w = W_clear + 2.0 * (rail_boss_x + t_x)  # 138.0mm
    plate_h = d_top_z - d_bot_z                    # 88.0mm
    plate_zc = (d_top_z + d_bot_z) / 2.0           # -62.0mm

    y_back = f_over - 0.2
    y_front = y_back - d_thick

    # Plane with normal +Y: local X = +X, local Y = -Z (so local Y increases DOWNWARD in front view!)
    front_plane = Plane(origin=(0.0, y_front, 0.0), x_dir=(1, 0, 0), z_dir=(0, 1, 0))
    back_plane = Plane(origin=(0.0, y_back, 0.0), x_dir=(1, 0, 0), z_dir=(0, 1, 0))
    # Centered front sketch plane at plate center (0, y_front, plate_zc) so local (0, 0) = plate center!
    art_plane = Plane(origin=(0.0, y_front, plate_zc), x_dir=(1, 0, 0), z_dir=(0, 1, 0))

    x_face_r = W_clear / 2.0
    x_deep_r = x_face_r + male_d
    n_half = male_n / 2.0
    h_half = male_h / 2.0

    with BuildPart() as part:
        # 1. Base minimalist rounded plate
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

        # 2. Recessed T3-B artwork on front face (extrude +GROOVE_DEPTH into +Y, Mode.SUBTRACT)
        #    Remember on art_plane: local +X = right, local +Y = DOWN!
        with BuildSketch(art_plane) as sk_art:
            # 2a. Four corner short L-brackets (camera viewfinder tech frame)
            lx = total_w / 2.0 - 8.5   # 60.5mm from center
            ly = plate_h / 2.0 - 8.5   # 35.5mm from center
            arm = 11.5
            for sx in (-1.0, 1.0):
                for sy in (-1.0, 1.0):
                    corner = (sx * lx, sy * ly)
                    px_end = (sx * (lx - arm), sy * ly)
                    py_end = (sx * lx, sy * (ly - arm))
                    add_polyline_strokes([px_end, corner, py_end], width=1.8, closed=False)

            # 2b. Center minimalist pull-down tissue dispenser icon (s = 1.15, shifted slightly up y = -3.0)
            s = 1.15
            cy_i = -3.0
            bw, bh = 28.0 * s, 14.0 * s
            top_y = cy_i - 12.0 * s
            bot_y = top_y + bh
            box_pts = [
                (-bw * 0.26, bot_y),
                (-bw * 0.5, bot_y),
                (-bw * 0.5, top_y),
                (bw * 0.5, top_y),
                (bw * 0.5, bot_y),
                (bw * 0.26, bot_y),
            ]
            add_polyline_strokes(box_pts, width=1.9 * s, closed=False)
            with Locations((0.0, bot_y - 3.2 * s)):
                SlotOverall(14.0 * s, 1.5 * s)
            sheet_pts = [
                (-6.0 * s, bot_y - 2.5 * s),
                (-8.5 * s, bot_y + 7.5 * s),
                (-2.5 * s, bot_y + 11.0 * s),
                (3.5 * s, bot_y + 7.8 * s),
                (9.0 * s, bot_y + 11.2 * s),
                (6.5 * s, bot_y - 2.5 * s),
            ]
            add_polyline_strokes(sheet_pts, width=1.9 * s, closed=False)
            arr_y = bot_y + 16.5 * s
            add_polyline_strokes(
                [(-4.2 * s, arr_y - 2.2 * s), (0.0, arr_y + 1.4 * s), (4.2 * s, arr_y - 2.2 * s)],
                width=1.7 * s,
                closed=False,
            )

            # 2c. Symmetrical left/right 5-hex wings mixing SOLID recessed hex blocks & HOLLOW hex outlines!
            #     Per wing:
            #       - Center hex (x=40.5, y=0.0):       SOLID recessed hex block (accent dark block!)
            #       - Outer-top (x=47.7, y=-12.5):      HOLLOW hex outline
            #       - Outer-bottom (x=47.7, y=+12.5):   SOLID recessed hex block (diagonal rhythm!)
            #       - Inner-top (x=33.3, y=-12.5):      HOLLOW hex outline
            #       - Inner-bottom (x=33.3, y=+12.5):   HOLLOW hex outline
            r_hex = 5.4
            for sign in (-1.0, 1.0):
                solid_hexes = [
                    (sign * 40.5, 0.0),
                    (sign * 47.7, 12.5),
                ]
                hollow_hexes = [
                    (sign * 47.7, -12.5),
                    (sign * 33.3, -12.5),
                    (sign * 33.3, 12.5),
                ]
                for hx, hy in solid_hexes:
                    with Locations((hx, hy)):
                        RegularPolygon(radius=r_hex - 0.3, side_count=6, rotation=30)
                for hx, hy in hollow_hexes:
                    with Locations((hx, hy)):
                        RegularPolygon(radius=r_hex, side_count=6, rotation=30)
                        RegularPolygon(radius=r_hex - 1.65, side_count=6, rotation=30, mode=Mode.SUBTRACT)

        extrude(sk_art.sketch, amount=GROOVE_DEPTH, mode=Mode.SUBTRACT)

        # 3. Twin rear dovetail plugs (c_f = 0.25mm Snug fit + 0.75mm lead-in chamfer)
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
    p.label = "part_D_front_cover_T3B"
    return p


def render_d_final_preview(out_png: Path, cover_png: Path) -> None:
    """Render high-contrast 2D preview matching the exact CAD geometry of Final Part D."""
    IMG_W, IMG_H = 1400, 960
    img = Image.new("RGB", (IMG_W, IMG_H), (244, 245, 242))
    draw = ImageDraw.Draw(img)
    try:
        font_title = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 34)
        font_sub = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 22)
    except Exception:
        font_title = font_sub = ImageFont.load_default()

    S = 8.2
    PW, PH = 138.0 * S, 88.0 * S
    R = 4.5 * S
    ox, oy = IMG_W / 2, IMG_H / 2 + 30

    def mm2px(x_mm, y_mm):
        return (ox + x_mm * S, oy + y_mm * S)

    x0, y0 = ox - PW / 2, oy - PH / 2
    x1, y1 = ox + PW / 2, oy + PH / 2
    draw.rounded_rectangle([x0 + 12, y0 + 16, x1 + 12, y1 + 16], radius=R, fill=(210, 214, 212))
    draw.rounded_rectangle([x0, y0, x1, y1], radius=R, fill=(230, 234, 236), outline=(125, 132, 140), width=3)
    draw.rounded_rectangle([x0 + 7, y0 + 7, x1 - 7, y1 - 7], radius=max(4, R - 5), outline=(255, 255, 255), width=2)

    draw.text((x0, y0 - 82), "P002 v018  Final Part D  (T3-B Hex + Corner L-Brackets)", fill=(32, 42, 52), font=font_title)
    draw.text((x0, y0 - 38), "138 x 88 x 3.0 mm  |  0.65 mm recessed artwork  |  0-support face-down PEI print", fill=(100, 110, 120), font=font_sub)

    groove = (52, 60, 70)
    hi = (250, 252, 254)

    def draw_poly(pts_mm, w_mm=1.8, closed=False):
        pts = [mm2px(x, y) for x, y in pts_mm]
        if closed:
            pts.append(pts[0])
        w_px = max(2, int(round(w_mm * S)))
        r_px = w_px / 2.0
        pts_hi = [(x + 2, y + 2) for x, y in pts]
        draw.line(pts_hi, fill=hi, width=w_px, joint="curve")
        for p in pts_hi:
            draw.ellipse([p[0] - r_px, p[1] - r_px, p[0] + r_px, p[1] + r_px], fill=hi)
        draw.line(pts, fill=groove, width=w_px, joint="curve")
        for p in pts:
            draw.ellipse([p[0] - r_px, p[1] - r_px, p[0] + r_px, p[1] + r_px], fill=groove)

    # 4 corner L-brackets
    lx, ly, arm = 60.5, 35.5, 11.5
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            draw_poly([(sx * (lx - arm), sy * ly), (sx * lx, sy * ly), (sx * lx, sy * (ly - arm))], w_mm=1.8)

    # Center tissue icon
    s = 1.15
    cy_i = -3.0
    bw, bh = 28.0 * s, 14.0 * s
    top_y = cy_i - 12.0 * s
    bot_y = top_y + bh
    draw_poly([(-bw*0.26, bot_y), (-bw*0.5, bot_y), (-bw*0.5, top_y), (bw*0.5, top_y), (bw*0.5, bot_y), (bw*0.26, bot_y)], w_mm=1.9*s)
    draw_poly([(-7.0*s, bot_y - 3.2*s), (7.0*s, bot_y - 3.2*s)], w_mm=1.5*s)
    draw_poly([(-6.0*s, bot_y - 2.5*s), (-8.5*s, bot_y + 7.5*s), (-2.5*s, bot_y + 11.0*s), (3.5*s, bot_y + 7.8*s), (9.0*s, bot_y + 11.2*s), (6.5*s, bot_y - 2.5*s)], w_mm=1.9*s)
    arr_y = bot_y + 16.5 * s
    draw_poly([(-4.2*s, arr_y - 2.2*s), (0.0, arr_y + 1.4*s), (4.2*s, arr_y - 2.2*s)], w_mm=1.7*s)

    # Solid & hollow hex wings
    r_hex = 5.4
    for sign in (-1.0, 1.0):
        for hx, hy in [(sign * 40.5, 0.0), (sign * 47.7, 12.5)]:
            pts = [mm2px(hx + (r_hex - 0.3) * math.cos(math.radians(30 + k * 60)),
                         hy + (r_hex - 0.3) * math.sin(math.radians(30 + k * 60))) for k in range(6)]
            draw.polygon([(x + 2, y + 2) for x, y in pts], fill=hi)
            draw.polygon(pts, fill=groove)
        for hx, hy in [(sign * 47.7, -12.5), (sign * 33.3, -12.5), (sign * 33.3, 12.5)]:
            pts_mm = [(hx + r_hex * math.cos(math.radians(30 + k * 60)),
                       hy + r_hex * math.sin(math.radians(30 + k * 60))) for k in range(6)]
            draw_poly(pts_mm, w_mm=1.65, closed=True)

    img.save(out_png)
    img.save(cover_png)


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    PREVIEW_DIR.mkdir(parents=True, exist_ok=True)
    PRINT_DIR.mkdir(parents=True, exist_ok=True)
    params = json.loads((SRC_DIR / "params.json").read_text(encoding="utf-8"))

    part_a_l = v016_model.build_part_a(params, "left")
    part_a_r = v016_model.build_part_a(params, "right")
    part_b = v016_model.build_sliding_bar(
        params,
        y_center=float(params["part_b_y_center_mm"]),
        bar_thickness_y=float(params["part_b_thickness_y_mm"]),
        c_f=float(params["part_b_flank_normal_clearance_mm"]),
        c_t=float(params["part_b_roof_clearance_mm"]),
        label="part_B_rear_lock",
        engrave_text="B 0.35",
    )
    part_c = v016_model.build_sliding_bar(
        params,
        y_center=float(params["part_c_y_center_mm"]),
        bar_thickness_y=float(params["part_c_thickness_y_mm"]),
        c_f=float(params["part_c_flank_normal_clearance_mm"]),
        c_t=float(params["part_c_roof_clearance_mm"]),
        label="part_C_front_stop",
        engrave_text="C 0.25",
    )
    part_d = build_part_d_final(params)
    sim_tissue = v016_model.build_sim_tissue_pack(params)

    printable = Compound(
        children=[part_a_l, part_a_r, part_b, part_c, part_d],
        label="P002_v018_final_system",
    )
    if not printable.is_valid:
        raise RuntimeError("Printable CAD compound is not valid")

    stl_path = OUT_DIR / "model.stl"
    step_path = OUT_DIR / "model.step"
    threemf_path = OUT_DIR / "model.3mf"
    glb_path = OUT_DIR / "model.glb"

    export_stl(printable, str(stl_path), tolerance=0.04, angular_tolerance=0.1)
    export_step(printable, str(step_path))
    m_all = Mesher()
    m_all.add_shape(printable)
    m_all.write(str(threemf_path))

    v016_model.build_colored_glb(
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

    # Export ready-to-slice single Part D 3MF (face-down on textured PEI bed, Z=0, 0 supports!)
    d_flat = v016_model.center_on_bed(part_d.rotate(Axis.X, -90), 128.0, 128.0)
    d_flat.label = "part_D_final_T3B_cf025"
    d_3mf_path = PRINT_DIR / "plate_D_final_t3b.3mf"
    m_d = Mesher()
    m_d.add_shape(d_flat)
    m_d.write(str(d_3mf_path))
    bb_d = d_flat.bounding_box()

    # Render high-contrast 2D preview of Final Part D
    render_d_final_preview(PREVIEW_DIR / "D_final_preview.png", PREVIEW_DIR / "cover.png")

    # Verify single Part D mesh watertightness & weight
    with tempfile.TemporaryDirectory() as td:
        tmp_d = Path(td) / "d.stl"
        export_stl(d_flat, str(tmp_d), tolerance=0.04, angular_tolerance=0.1)
        md = trimesh.load(tmp_d, force="mesh")
        d_watertight = bool(md.is_watertight)
        d_est_g = round(float(md.volume) * 0.00124 * 0.58, 1)

    mesh = trimesh.load(stl_path, force="mesh")
    ext = mesh.extents
    checks = {
        "finite": bool(np.isfinite(mesh.vertices).all()),
        "watertight": bool(mesh.is_watertight),
        "part_d_watertight": d_watertight,
        "consistent_winding": bool(mesh.is_winding_consistent),
        "positive_volume": bool(mesh.volume > 0),
        "plate_d_z_zero": bool(abs(bb_d.min.Z) < 1e-3),
    }

    import build123d

    build_data = {
        "engine": "build123d",
        "revision": REVISION,
        "built_at": datetime.now(timezone.utc).isoformat(),
        "units": {"parameters": "mm", "geometry_engine": "mm", "stl": "mm", "3mf": "mm", "glb": "m"},
        "dimensions_mm": [round(float(x), 3) for x in ext],
        "plate_D_final": {
            "file": str(d_3mf_path.relative_to(PROJECT_DIR)),
            "size_mm": [round(bb_d.size.X, 2), round(bb_d.size.Y, 2), round(bb_d.size.Z, 2)],
            "z_min_mm": round(bb_d.min.Z, 3),
            "est_slicer_g": d_est_g,
            "orientation": "正面朝下貼 PEI 紋理熱床，8mm 燕尾插頭朝上，0 支撐",
        },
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
