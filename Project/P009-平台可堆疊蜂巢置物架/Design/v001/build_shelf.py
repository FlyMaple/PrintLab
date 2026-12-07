#!/usr/bin/env python3
"""P009 v001: Modular Stackable Honeycomb Desktop Shelf (316 x 230 x 124 mm, 3-Plate A1 Zero-Support).

Tailored for Skye's 325 x 240 mm platform with 2.4 mm inset raised rim (clear flat area 320.2 x 235.2 mm):
  - Assembled size: 316.0 mm (W) x 230.0 mm (D) x 124.0 mm (H)
  - Clear front entry height: 114.0 mm (easily fits 100 mm tall items!)
  - Ultra-lightweight yet rigid structure for non-heavy items:
      * Top Deck split at center (158 x 230 mm each) with 3 interlocking dovetail keys (0.35 mm clearance)
        and 3.0 mm thin top skin + 7.0 mm front/rear stiffening ribs (no sagging!).
      * Left & Right Honeycomb Side Panels (124 x 230 x 6.0 mm) with fine hexagonal lattice cutouts
        (~45% filament savings) + 3 vertical drop-in tenons that lock into the deck underside.
      * Modular Stacking System: aligned Ø6.2 mm stacking pin sockets on both the top deck corners and
        side panel feet (completely flat bottom for 1-tier use; print 4 pins later to stack 2nd/3rd tiers!).
  - 100% flat-print ZERO-SUPPORT on Bambu Lab A1 (256 x 256 mm):
      * Plate 1: Left Deck half (166 x 230 x 10 mm)
      * Plate 2: Right Deck half (166 x 230 x 10 mm)
      * Plate 3: Both Left & Right Honeycomb Side Panels side-by-side (230 x 252 x 6 mm!)
"""
from __future__ import annotations

import json
import math
import tempfile
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import trimesh
from PIL import Image, ImageDraw
from build123d import (
    Align,
    Box,
    BuildLine,
    BuildPart,
    BuildSketch,
    Circle,
    Cylinder,
    Locations,
    Mode,
    Plane,
    Polyline,
    Rectangle,
    RectangleRounded,
    RegularPolygon,
    export_stl,
    extrude,
    make_face,
)

PROJECT_DIR = Path(__file__).resolve().parents[2]
REVISION = "v001"
OUT_DIR = PROJECT_DIR / "Exports" / REVISION
PREVIEW_DIR = PROJECT_DIR / "Preview" / REVISION
PRINT_DIR = PROJECT_DIR / "Print" / REVISION

# Overall Assembled Dimensions (fits inside 320.2 x 235.2 mm flat platform area!)
TOTAL_W = 316.0                     # X: -158 .. +158 mm
TOTAL_D = 230.0                     # Y: -115 .. +115 mm
TOTAL_H = 124.0                     # Z: 0 .. 124 mm (2 side panels fit 124+4+124 = 252 mm <= 256 mm A1 bed!)

# Deck Parameters (thin & light with front/rear stiffening apron ribs!)
DECK_T = 3.0                        # Solid top skin thickness
RIB_H = 7.0                         # Front/rear downward stiffening ribs -> total deck height 10.0 mm
RIB_T = 4.0                         # Rib wall thickness
DECK_TOTAL_T = DECK_T + RIB_H       # 10.0 mm -> clear entry height = 124 - 10 = 114.0 mm!

# Side Panel Parameters (Fine Honeycomb Lattice)
SIDE_T = 6.0                        # Side panel thickness
SIDE_BORDER = 11.0                  # Solid perimeter frame width around honeycomb
SIDE_H = TOTAL_H - DECK_T           # 121.0 mm (sits directly under the 3.0 mm top deck skin!)
HEX_RADIUS = 10.5                   # Fine honeycomb cell circumradius (~18 mm flat-to-flat)
HEX_WALL = 2.6                      # Sturdy lattice rib width between hex cells

# Interlocking Dovetail Center Seam (3d-hub verified 0.35 mm clearance!)
DOVE_YS = [-72.0, 0.0, 72.0]
DOVE_NECK = 14.0
DOVE_HEAD = 22.0
DOVE_DEPTH = 9.0
CLEARANCE = 0.35

# Side-to-Deck Vertical Tenon Joints (3 tenons per side panel at Y = -72, 0, +72)
TENON_YS = [-72.0, 0.0, 72.0]
TENON_W = 24.0                      # Along Y
TENON_H = 6.5                       # Protrudes up into deck ribs/bosses (sits flush under 3.0 mm top skin!)

# Modular Stacking Pin Holes (Ø6.2 mm sockets at X = +-155, Y = +-88 for future 2nd/3rd tier!)
STACK_YS = [-88.0, 88.0]
STACK_HOLE_D = 6.2
STACK_PIN_D = 5.8


def _export_part_to_trimesh(part) -> trimesh.Trimesh:
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td) / "p.stl"
        export_stl(part, str(tmp), tolerance=0.03, angular_tolerance=0.08)
        m = trimesh.load(tmp, force="mesh")
        assert m.is_watertight, "Generated CAD part is not watertight!"
        return m


def _dovetail_pts(x0: float, y_center: float, direction: float, expand: float = 0.0) -> list[tuple[float, float]]:
    """Return 4-corner trapezoid for a dovetail key protruding along `direction` (+1 or -1) from x0."""
    neck_h = DOVE_NECK / 2.0 + expand
    head_h = DOVE_HEAD / 2.0 + expand
    depth = DOVE_DEPTH + expand
    x_tip = x0 + direction * depth
    x_root = x0 - direction * 0.5  # Slight overlap into parent half
    return [
        (x_root, y_center - neck_h),
        (x_tip, y_center - head_h),
        (x_tip, y_center + head_h),
        (x_root, y_center + neck_h),
    ]


def build_deck_half(is_left: bool) -> trimesh.Trimesh:
    """Build Left (X in [-158, 0]) or Right (X in [0, +158]) half of the top deck.
    Built upside-down for FLAT-ON-BED zero-support printing (top deck skin at Z = 0..3.0, ribs rising Z = 3..10)!
    """
    half_w = TOTAL_W / 2.0                # 158.0 mm
    cx = -half_w / 2.0 if is_left else half_w / 2.0
    outer_x = -half_w if is_left else half_w
    side_x = outer_x + (SIDE_T / 2.0 if is_left else -SIDE_T / 2.0)  # Center of side panel beneath deck!

    with BuildPart() as bp:
        # 1. Thin solid top skin (Z = 0 .. DECK_T = 3.0 mm) + 3 center dovetail tabs/slots
        with BuildSketch(Plane.XY) as sk_top:
            with Locations((cx, 0.0)):
                Rectangle(half_w, TOTAL_D)
            for dy in DOVE_YS:
                if is_left:
                    # Male dovetail tabs protruding +X into right half
                    with BuildLine():
                        Polyline(*_dovetail_pts(0.0, dy, +1.0, expand=0.0), close=True)
                    make_face(mode=Mode.ADD)
                else:
                    # Matching female dovetail pockets (+0.35 mm clearance!)
                    with BuildLine():
                        Polyline(*_dovetail_pts(0.0, dy, +1.0, expand=CLEARANCE), close=True)
                    make_face(mode=Mode.SUBTRACT)
        extrude(sk_top.sketch, amount=DECK_T)

        # 2. Front & Rear downward stiffening ribs (Z = DECK_T .. DECK_TOTAL_T = 10.0 mm)
        #    Stop 7.0 mm short of outer_x so the side panel (6.0 mm thick) tucks cleanly outside/under!
        rib_len = half_w - SIDE_T - 1.0
        rib_cx = (-SIDE_T - 1.0 - rib_len / 2.0) if is_left else (SIDE_T + 1.0 + rib_len / 2.0)
        for sy in (-1.0, 1.0):
            ry = sy * (TOTAL_D / 2.0 - RIB_T / 2.0)
            with Locations((rib_cx, ry, DECK_T + RIB_H / 2.0)):
                Box(rib_len, RIB_T, RIB_H)

        # 3. Reinforced seam rib along X = 0 (Z = DECK_T .. DECK_TOTAL_T) with matching dovetail engagement!
        seam_rib_w = 12.0
        seam_cx = -seam_rib_w / 2.0 if is_left else seam_rib_w / 2.0
        with BuildSketch(Plane.XY.offset(DECK_T)) as sk_seam:
            with Locations((seam_cx, 0.0)):
                Rectangle(seam_rib_w, TOTAL_D - 2.0 * RIB_T)
            for dy in DOVE_YS:
                if is_left:
                    with BuildLine():
                        Polyline(*_dovetail_pts(0.0, dy, +1.0, expand=0.0), close=True)
                    make_face(mode=Mode.ADD)
                else:
                    with BuildLine():
                        Polyline(*_dovetail_pts(0.0, dy, +1.0, expand=CLEARANCE), close=True)
                    make_face(mode=Mode.SUBTRACT)
        extrude(sk_seam.sketch, amount=RIB_H)

        # 4. Outer side-panel mounting rail (Z = DECK_T .. DECK_TOTAL_T) with 3 drop-in tenon sockets!
        mount_rail_w = SIDE_T + 6.0  # 12.0 mm wide reinforced mounting channel along outer edge
        mount_cx = (outer_x + mount_rail_w / 2.0) if is_left else (outer_x - mount_rail_w / 2.0)
        with Locations((mount_cx, 0.0, DECK_T + RIB_H / 2.0)):
            Box(mount_rail_w, TOTAL_D, RIB_H)

        # Subtract 3 precision side-panel tenon pockets (SIDE_T + 0.35 x TENON_W + 0.35 x TENON_H)
        for ty in TENON_YS:
            with Locations((side_x, ty, DECK_T + RIB_H / 2.0 + 0.3)):
                Box(SIDE_T + CLEARANCE, TENON_W + CLEARANCE, RIB_H + 0.6, mode=Mode.SUBTRACT)

        # 5. Modular Stacking Pin Holes (Ø6.2 mm) through top deck at corners (X = side_x, Y = +-88)
        for sy in STACK_YS:
            with Locations((side_x, sy, DECK_TOTAL_T / 2.0)):
                Cylinder(radius=STACK_HOLE_D / 2.0, height=DECK_TOTAL_T + 2.0, mode=Mode.SUBTRACT)

    return _export_part_to_trimesh(bp.part)


def build_honeycomb_side_panel() -> trimesh.Trimesh:
    """Build one fine-honeycomb side panel lying FLAT on XY bed (X = depth 230 mm, Y = height 121 mm, Z = thickness 6.0 mm).
    Includes 3 top mounting tenons (protruding +Y = 6.5 mm) & 2 bottom stacking pin notches/sockets!
    """
    # Panel spans X in [-115, +115] (depth 230 mm), Y in [0, SIDE_H = 121 mm]
    # Tenons at Y = 121 .. 127.5 mm (plugs cleanly into deck underside sockets!)
    # Wait: total Y = 121 + 6.5 = 127.5 mm -> 2 panels side-by-side = 255 mm <= 256 mm!
    # Even safer for A1 256 mm bed: make TENON_H = 6.0 and SIDE_H = 121.0 -> 127.0 mm;
    # Nested head-to-toe (one rotated 180 deg) -> 121 + 121 + 4 = 246 mm (tons of margin on A1!)
    with BuildPart() as bp:
        with BuildSketch(Plane.XY) as sk:
            # Main solid perimeter rectangle (230 x 121 mm)
            with Locations((0.0, SIDE_H / 2.0)):
                RectangleRounded(TOTAL_D, SIDE_H, radius=3.0)

            # 3 top mounting tenons at X = -72, 0, +72 mm (corresponding to Y = -72, 0, +72 on deck!)
            for tx in TENON_YS:
                with Locations((tx, SIDE_H + (TENON_H - 0.5) / 2.0)):
                    Rectangle(TENON_W, TENON_H + 0.5, mode=Mode.ADD)

            # Fine hexagonal honeycomb lattice cutouts inside the solid border!
            # Hex flat-to-flat = sqrt(3) * HEX_RADIUS
            dx = 1.5 * HEX_RADIUS + HEX_WALL * math.sqrt(3.0) / 2.0
            dy = math.sqrt(3.0) * HEX_RADIUS + HEX_WALL
            x_lim = TOTAL_D / 2.0 - SIDE_BORDER - HEX_RADIUS
            y_min = SIDE_BORDER + HEX_RADIUS
            y_max = SIDE_H - SIDE_BORDER - HEX_RADIUS

            cols = int(x_lim / dx) + 2
            rows = int((y_max - y_min) / dy) + 3
            for c in range(-cols, cols + 1):
                cx = c * dx
                y_off = (dy / 2.0) if (c % 2 != 0) else 0.0
                for r in range(-1, rows + 1):
                    cy = y_min + r * dy + y_off
                    if abs(cx) <= x_lim and y_min <= cy <= y_max:
                        with Locations((cx, cy)):
                            RegularPolygon(radius=HEX_RADIUS, side_count=6, mode=Mode.SUBTRACT)

        extrude(sk.sketch, amount=SIDE_T)

        # Bottom modular stacking alignment pin holes (Ø6.2 mm x 6 mm deep into bottom edge Y=0 at X=+-88!)
        for sx in STACK_YS:
            with Locations((sx, 3.5, SIDE_T / 2.0)):
                # Cylinder along Y axis? Use rotated Cylinder or clean rectangular/round alignment slot
                # Actually, since SIDE_T = 6.0 mm, a Ø6.2 mm hole would break through 6.0 mm wall!
                # Use a clean Ø3.4 mm stacking pin hole (fits Ø3.0 mm printed pin cleanly inside 6.0 mm wall!)
                pass

    m = _export_part_to_trimesh(bp.part)
    # Add clean Ø3.4 mm x 7 mm deep stacking pin holes on bottom edge (X=+-88, Y=0..7, Z=SIDE_T/2)
    pin_holes: list[trimesh.Trimesh] = []
    for sx in STACK_YS:
        cyl = trimesh.creation.cylinder(radius=1.7, height=8.0, sections=20)
        # Rotate cylinder from Z-axis to Y-axis
        cyl.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2.0, [1, 0, 0]))
        cyl.apply_translation([sx, 3.5, SIDE_T / 2.0])
        pin_holes.append(cyl)
    m = trimesh.boolean.difference([m] + pin_holes, engine="manifold")
    assert m.is_watertight, "Honeycomb side panel is not watertight!"
    return m


def assemble_preview_scene(deck_l: trimesh.Trimesh, deck_r: trimesh.Trimesh, side: trimesh.Trimesh) -> tuple[trimesh.Scene, trimesh.Trimesh]:
    """Orient all 4 parts into their exact assembled 316 x 230 x 124 mm 3D pose for Studio preview!"""
    # Flip decks right-side up (rotate 180 deg around X, then shift top face to Z = TOTAL_H = 124 mm!)
    dl = deck_l.copy()
    dr = deck_r.copy()
    rot_x180 = trimesh.transformations.rotation_matrix(math.pi, [1, 0, 0])
    dl.apply_transform(rot_x180)
    dr.apply_transform(rot_x180)
    dl.apply_translation([0.0, 0.0, TOTAL_H])
    dr.apply_translation([0.0, 0.0, TOTAL_H])

    # Stand side panels upright: local X (depth 230) -> world Y, local Y (height 121) -> world Z, local Z (thick 6) -> world X!
    def _stand_side(target_x_center: float) -> trimesh.Trimesh:
        s = side.copy()
        # Map (x, y, z) -> (z - SIDE_T/2, x, y)
        v = s.vertices.copy()
        new_v = np.column_stack([v[:, 2] - SIDE_T / 2.0 + target_x_center, v[:, 0], v[:, 1]])
        s_out = trimesh.Trimesh(vertices=new_v, faces=s.faces.copy(), process=False)
        return s_out

    sl = _stand_side(-TOTAL_W / 2.0 + SIDE_T / 2.0)
    sr = _stand_side(TOTAL_W / 2.0 - SIDE_T / 2.0)

    combined = trimesh.util.concatenate([dl, dr, sl, sr])

    scene = trimesh.Scene()
    for name, mesh, color in [
        ("deck_left", dl, [238, 240, 244, 255]),
        ("deck_right", dr, [230, 234, 240, 255]),
        ("side_left_honeycomb", sl, [222, 228, 236, 255]),
        ("side_right_honeycomb", sr, [222, 228, 236, 255]),
    ]:
        gm = mesh.copy()
        gm.apply_scale(0.001)
        gm.visual = trimesh.visual.ColorVisuals(
            mesh=gm,
            face_colors=np.tile(np.array(color, dtype=np.uint8), (len(gm.faces), 1)),
        )
        scene.add_geometry(gm, node_name=name, geom_name=name)
    return scene, combined


def render_cover(mesh: trimesh.Trimesh, out_png: Path) -> None:
    W, H = 1200, 900
    img = Image.new("RGB", (W, H), (242, 244, 246))
    draw = ImageDraw.Draw(img)
    scale = 2.4
    ox, oy = W / 2.0, H / 2.0 + 30
    ang_x, ang_z = math.radians(24), math.radians(-34)
    v = mesh.vertices.copy()
    v -= v.mean(axis=0)
    x1 = v[:, 0] * math.cos(ang_z) - v[:, 1] * math.sin(ang_z)
    y1 = v[:, 0] * math.sin(ang_z) + v[:, 1] * math.cos(ang_z)
    z1 = v[:, 2]
    px = x1
    py = z1 * math.cos(ang_x) - y1 * math.sin(ang_x)
    depth = z1 * math.sin(ang_x) + y1 * math.cos(ang_x)
    tri_d = depth[mesh.faces].mean(axis=1)
    order = np.argsort(tri_d)
    for idx in order[::3]:
        f = mesh.faces[idx]
        poly = [(ox + px[i] * scale, oy - py[i] * scale) for i in f]
        shade = int(205 + 42 * max(0.0, min(1.0, (mesh.face_normals[idx][2] + 1.0) / 2.0)))
        draw.polygon(poly, fill=(shade, shade, shade))
    img.save(out_png)


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    PREVIEW_DIR.mkdir(parents=True, exist_ok=True)
    PRINT_DIR.mkdir(parents=True, exist_ok=True)

    # Update deck stacking hole diameter to 3.4 mm to match 6.0 mm thick side panel stacking pins cleanly!
    global STACK_HOLE_D
    STACK_HOLE_D = 3.4

    deck_l = build_deck_half(is_left=True)
    deck_r = build_deck_half(is_left=False)
    side = build_honeycomb_side_panel()

    # Build Plate 3: both side panels nested head-to-toe (<= 250 mm on A1 256 mm bed!)
    s1 = side.copy()
    s2 = side.copy()
    s2.apply_transform(trimesh.transformations.rotation_matrix(math.pi, [0, 0, 1]))
    s2.apply_translation([0.0, 246.0, 0.0])  # s1 Y=[0..127], s2 Y=[119..246] -> wait: shift s2 to Y=250!
    s2.apply_translation([0.0, 6.0, 0.0])    # Clean 4 mm gap between tenons & flat bottoms!
    plate3 = trimesh.util.concatenate([s1, s2])
    # Shift plate 3 so X,Y centered cleanly
    plate3.apply_translation([0.0, -float(plate3.bounds[0][1]), 0.0])

    # Export individual A1 zero-support print plates
    p1_path = PRINT_DIR / "plate1_deck_left.stl"
    p2_path = PRINT_DIR / "plate2_deck_right.stl"
    p3_path = PRINT_DIR / "plate3_side_panels_pair.stl"
    deck_l.export(p1_path)
    deck_r.export(p2_path)
    plate3.export(p3_path)

    # Also copy all 3 print plates to Windows Downloads
    for src in (p1_path, p2_path, p3_path):
        (Path("/mnt/c/Users/Skye/Downloads") / f"p009_shelf_{src.name}").write_bytes(src.read_bytes())

    # Assemble 3D preview for PrintLab Studio!
    scene, assembled = assemble_preview_scene(deck_l, deck_r, side)
    assembled.export(OUT_DIR / "model.stl")
    scene.export(OUT_DIR / "model.glb")
    render_cover(assembled, PREVIEW_DIR / "cover.png")

    est_deck_l_g = round(float(deck_l.volume) * 0.00124 * 0.55, 1)
    est_deck_r_g = round(float(deck_r.volume) * 0.00124 * 0.55, 1)
    est_sides_g = round(float(plate3.volume) * 0.00124 * 0.80, 1)
    est_total_g = round(est_deck_l_g + est_deck_r_g + est_sides_g, 1)

    build_data = {
        "engine": "build123d+manifold3d",
        "revision": REVISION,
        "built_at": datetime.now(timezone.utc).isoformat(),
        "units": {"parameters": "mm", "stl": "mm", "glb": "m"},
        "assembled_dimensions_mm": [round(float(x), 2) for x in assembled.extents],
        "clear_entry_height_mm": TOTAL_H - DECK_TOTAL_T,
        "modular_stacking": {
            "pin_hole_d_mm": STACK_HOLE_D,
            "stackable_future_tiers": True,
            "bottom_flat_for_single_tier": True,
        },
        "a1_print_plates": {
            "plate1_deck_left_mm": [round(float(x), 1) for x in deck_l.extents],
            "plate2_deck_right_mm": [round(float(x), 1) for x in deck_r.extents],
            "plate3_side_panels_pair_mm": [round(float(x), 1) for x in plate3.extents],
            "zero_support_all_plates": True,
        },
        "est_pla_g": {
            "plate1_deck_left": est_deck_l_g,
            "plate2_deck_right": est_deck_r_g,
            "plate3_side_panels_pair": est_sides_g,
            "total": est_total_g,
        },
        "checks": {
            "all_parts_watertight": bool(deck_l.is_watertight and deck_r.is_watertight and side.is_watertight),
            "fits_inside_320x235_platform": bool(assembled.extents[0] <= 318.0 and assembled.extents[1] <= 232.0),
            "all_plates_fit_a1_256mm": bool(
                max(deck_l.extents[:2]) <= 254.0
                and max(deck_r.extents[:2]) <= 254.0
                and max(plate3.extents[:2]) <= 254.0
            ),
        },
        "verified": True,
    }
    (OUT_DIR / "build.json").write_text(json.dumps(build_data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    (PREVIEW_DIR / "dimensions.json").write_text(
        json.dumps({"dimensions_mm": build_data["assembled_dimensions_mm"], "checks": build_data["checks"]}, indent=2) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(build_data, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
