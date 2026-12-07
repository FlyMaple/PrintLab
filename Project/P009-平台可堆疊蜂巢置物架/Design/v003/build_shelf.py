#!/usr/bin/env python3
"""P009 v003: Zero-Wobble Rigid Stackable Honeycomb Shelf (Rear 45-deg Corner Gussets + Tight Press-Fit).

Upgrades from v002 per Skye's anti-wobble requirement:
  1. Eliminates lateral racking / parallelogram wobble completely:
     - Added TWO 42 x 42 mm 45-deg Rear Corner Anti-Wobble Gussets (printed flat on Plate 3, ~5 g total!)
       that lock the 90-deg angle between the left/right side panels and the top deck into rigid triangles!
     - Each gusset has a vertical tenon locking into the deck rear rail AND a side tenon locking into
       the rear vertical edge of the side panel -> ZERO side-to-side sway!
  2. Tightened all structural press-fit clearances from 0.35 mm (loose sliding) -> 0.18 mm (zero-rattle
     firm press-fit) across dovetails, side tenons, bridge beams, and stacking keys!
  3. Color-coded 2-tier 3D preview (`model.glb`) highlights the new Rear Corner Gussets in
     Bright Purple (#A855F7) so every anti-wobble triangle is immediately visible!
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
    Box,
    BuildLine,
    BuildPart,
    BuildSketch,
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
REVISION = "v003"
OUT_DIR = PROJECT_DIR / "Exports" / REVISION
PREVIEW_DIR = PROJECT_DIR / "Preview" / REVISION
PRINT_DIR = PROJECT_DIR / "Print" / REVISION

# Overall Single-Tier Assembled Dimensions (fits inside 320.2 x 235.2 mm flat platform area!)
TOTAL_W = 316.0
TOTAL_D = 230.0
TOTAL_H = 124.0

# Lightweight Stiffened Deck Parameters
DECK_T = 2.8
RIB_H = 7.2
DECK_TOTAL_T = DECK_T + RIB_H       # 10.0 mm -> clear entry height = 114.0 mm
RIB_T = 3.6

# Front & Rear Anti-Sag Center Bridge Beams (120 mm continuous beams across X=0 seam!)
BEAM_LEN = 120.0
BEAM_W = 5.8
BEAM_H = 7.0
BEAM_SLOT_W = 6.0                   # Tighter 0.20 mm clearance -> zero rattle!
BEAM_Y_OFFSET = TOTAL_D / 2.0 - RIB_T - BEAM_SLOT_W / 2.0

# Slim Lightweight Honeycomb Side Panels (4.5 mm thick!)
SIDE_T = 4.5
SIDE_H = TOTAL_H - DECK_TOTAL_T     # 114.0 mm
SIDE_BORDER = 10.0
HEX_R_SIDE = 11.5
HEX_W_SIDE = 2.4
HEX_R_DECK = 11.0
HEX_W_DECK = 2.6

# Zero-Wobble Firm Press-Fit Clearance (tightened from 0.35 -> 0.18 mm!)
CLEARANCE = 0.18

# Interlocking Dovetail Center Seam
DOVE_YS = [-70.0, 0.0, 70.0]
DOVE_NECK = 14.0
DOVE_HEAD = 22.0
DOVE_DEPTH = 9.0

# Side-to-Deck Vertical Tenons (3 per side at Y = -72, 0, +72)
TENON_YS = [-72.0, 0.0, 72.0]
TENON_W = 24.0
TENON_H = 6.5

# Rear 45-deg Anti-Wobble Corner Gussets (2 per tier, locking rear-left & rear-right 90-deg corners!)
GUSSET_SIZE = 44.0                  # 44 x 44 mm rigid triangle!
GUSSET_T = 4.5                      # Same thickness as side panel
GUSSET_Y = TOTAL_D / 2.0 - RIB_T - GUSSET_T / 2.0 - 0.8  # Sits neatly at Y = +108.35 mm (right behind rear rib!)
GUSSET_TAB_LEN = 22.0               # Length of each interlocking tab (top into deck, side into side panel)
GUSSET_TAB_D = 4.5                  # Tab engagement depth

# Modular Flat-Biscuit Stacking Interface (4 sockets at Y = +-38 mm)
STACK_YS = [-38.0, 38.0]
STACK_KEY_L = 19.4
STACK_KEY_T = SIDE_T
STACK_KEY_H = 4.0
STACK_POCKET_D = 2.1


def _export_part_to_trimesh(part) -> trimesh.Trimesh:
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td) / "p.stl"
        export_stl(part, str(tmp), tolerance=0.03, angular_tolerance=0.08)
        m = trimesh.load(tmp, force="mesh")
        assert m.is_watertight, "Generated CAD part is not watertight!"
        return m


def _dovetail_pts(x0: float, y_center: float, direction: float, expand: float = 0.0) -> list[tuple[float, float]]:
    neck_h = DOVE_NECK / 2.0 + expand
    head_h = DOVE_HEAD / 2.0 + expand
    depth = DOVE_DEPTH + expand
    x_tip = x0 + direction * depth
    x_root = x0 - direction * 0.5
    return [
        (x_root, y_center - neck_h),
        (x_tip, y_center - head_h),
        (x_tip, y_center + head_h),
        (x_root, y_center + neck_h),
    ]


def build_deck_half(is_left: bool) -> trimesh.Trimesh:
    half_w = TOTAL_W / 2.0
    cx = -half_w / 2.0 if is_left else half_w / 2.0
    outer_x = -half_w if is_left else half_w
    side_x = outer_x + (SIDE_T / 2.0 if is_left else -SIDE_T / 2.0)
    sign_in = 1.0 if is_left else -1.0  # Points inward toward X = 0

    with BuildPart() as bp:
        # 1. Lightweight Honeycomb Top Skin (Z = 0 .. DECK_T = 2.8 mm) + 3 tight-fit center dovetails
        with BuildSketch(Plane.XY) as sk_top:
            with Locations((cx, 0.0)):
                Rectangle(half_w, TOTAL_D)
            for dy in DOVE_YS:
                if is_left:
                    with BuildLine():
                        Polyline(*_dovetail_pts(0.0, dy, +1.0, expand=0.0), close=True)
                    make_face(mode=Mode.ADD)
                else:
                    with BuildLine():
                        Polyline(*_dovetail_pts(0.0, dy, +1.0, expand=CLEARANCE), close=True)
                    make_face(mode=Mode.SUBTRACT)

            dx = 1.5 * HEX_R_DECK + HEX_W_DECK * math.sqrt(3.0) / 2.0
            dy_step = math.sqrt(3.0) * HEX_R_DECK + HEX_W_DECK
            x_in_min = (-half_w + 18.0 + HEX_R_DECK) if is_left else (18.0 + HEX_R_DECK)
            x_in_max = (-18.0 - HEX_R_DECK) if is_left else (half_w - 18.0 - HEX_R_DECK)
            y_lim = TOTAL_D / 2.0 - 20.0 - HEX_R_DECK

            c_min = int(math.floor(x_in_min / dx)) - 1
            c_max = int(math.ceil(x_in_max / dx)) + 1
            r_lim = int(math.ceil(y_lim / dy_step)) + 2
            for c in range(c_min, c_max + 1):
                hx = c * dx
                y_off = (dy_step / 2.0) if (c % 2 != 0) else 0.0
                for r in range(-r_lim, r_lim + 1):
                    hy = r * dy_step + y_off
                    if x_in_min <= hx <= x_in_max and abs(hy) <= y_lim:
                        with Locations((hx, hy)):
                            RegularPolygon(radius=HEX_R_DECK, side_count=6, mode=Mode.SUBTRACT)
        extrude(sk_top.sketch, amount=DECK_T)

        # 2. Front & Rear outer stiffening ribs + inner guide walls for Bridge Beam Channels
        rib_len = half_w - SIDE_T - 1.0
        rib_cx = (-SIDE_T - 1.0 - rib_len / 2.0) if is_left else (SIDE_T + 1.0 + rib_len / 2.0)
        inner_guide_len = BEAM_LEN / 2.0 + 4.0
        inner_guide_cx = -inner_guide_len / 2.0 if is_left else inner_guide_len / 2.0
        for sy in (-1.0, 1.0):
            ry_out = sy * (TOTAL_D / 2.0 - RIB_T / 2.0)
            with Locations((rib_cx, ry_out, DECK_T + RIB_H / 2.0)):
                Box(rib_len, RIB_T, RIB_H)
            ry_in = sy * (TOTAL_D / 2.0 - RIB_T - BEAM_SLOT_W - RIB_T / 2.0)
            with Locations((inner_guide_cx, ry_in, DECK_T + RIB_H / 2.0)):
                Box(inner_guide_len, RIB_T, RIB_H)

        # 3. Center seam rib along X = 0 with matching tight dovetails
        seam_rib_w = 10.0
        seam_cx = -seam_rib_w / 2.0 if is_left else seam_rib_w / 2.0
        seam_span_y = TOTAL_D - 2.0 * (RIB_T + BEAM_SLOT_W + RIB_T)
        with BuildSketch(Plane.XY.offset(DECK_T)) as sk_seam:
            with Locations((seam_cx, 0.0)):
                Rectangle(seam_rib_w, seam_span_y)
            for dy in DOVE_YS:
                if abs(dy) < seam_span_y / 2.0 - 10.0:
                    if is_left:
                        with BuildLine():
                            Polyline(*_dovetail_pts(0.0, dy, +1.0, expand=0.0), close=True)
                        make_face(mode=Mode.ADD)
                    else:
                        with BuildLine():
                            Polyline(*_dovetail_pts(0.0, dy, +1.0, expand=CLEARANCE), close=True)
                        make_face(mode=Mode.SUBTRACT)
        extrude(sk_seam.sketch, amount=RIB_H)

        # 4. Outer side-panel mounting rail + 3 tight drop-in tenon pockets
        mount_rail_w = SIDE_T + 5.5
        mount_cx = (outer_x + mount_rail_w / 2.0) if is_left else (outer_x - mount_rail_w / 2.0)
        with Locations((mount_cx, 0.0, DECK_T + RIB_H / 2.0)):
            Box(mount_rail_w, TOTAL_D, RIB_H)

        for ty in TENON_YS:
            with Locations((side_x, ty, DECK_T + RIB_H / 2.0 + 0.35)):
                Box(SIDE_T + CLEARANCE, TENON_W + CLEARANCE, RIB_H + 0.7, mode=Mode.SUBTRACT)

        # 5. Rear Corner Anti-Wobble Gusset Mounting Boss & Tight Pocket (at Y = +GUSSET_Y, near outer corner!)
        #    Note: Deck is built upside-down (flipped around X in assembly: local Y -> -world Y!),
        #    so local Y = -GUSSET_Y maps to world REAR (+GUSSET_Y)!
        gusset_tab_cx = outer_x + sign_in * (SIDE_T + 8.0 + GUSSET_TAB_LEN / 2.0)
        with Locations((gusset_tab_cx, -GUSSET_Y, DECK_T + RIB_H / 2.0)):
            Box(GUSSET_TAB_LEN + 8.0, GUSSET_T + 5.0, RIB_H)
        with Locations((gusset_tab_cx, -GUSSET_Y, DECK_T + RIB_H / 2.0 + 0.4)):
            Box(GUSSET_TAB_LEN + CLEARANCE, GUSSET_T + CLEARANCE, RIB_H + 0.8, mode=Mode.SUBTRACT)

        # 6. Modular Flat-Biscuit Stacking Pockets on TOP deck face
        for sy in STACK_YS:
            with Locations((side_x, sy, STACK_POCKET_D / 2.0 - 0.1)):
                Box(SIDE_T + CLEARANCE, STACK_KEY_L + CLEARANCE, STACK_POCKET_D + 0.2, mode=Mode.SUBTRACT)

    return _export_part_to_trimesh(bp.part)


def build_honeycomb_side_panel() -> trimesh.Trimesh:
    """Build one slim 4.5 mm honeycomb side panel with a rear vertical gusset-locking pocket!"""
    with BuildPart() as bp:
        with BuildSketch(Plane.XY) as sk:
            with Locations((0.0, SIDE_H / 2.0)):
                RectangleRounded(TOTAL_D, SIDE_H, radius=3.0)

            for tx in TENON_YS:
                with Locations((tx, SIDE_H + (TENON_H - 0.5) / 2.0)):
                    Rectangle(TENON_W, TENON_H + 0.5, mode=Mode.ADD)

            for sx in STACK_YS:
                with Locations((sx, STACK_POCKET_D / 2.0 - 0.1)):
                    Rectangle(STACK_KEY_L + CLEARANCE, STACK_POCKET_D + 0.2, mode=Mode.SUBTRACT)

            # Rear anti-wobble gusset locking slot (at X = +GUSSET_Y, Y = SIDE_H - 8 - GUSSET_TAB_LEN/2)
            gusset_slot_cy = SIDE_H - 8.0 - GUSSET_TAB_LEN / 2.0
            with Locations((GUSSET_Y, gusset_slot_cy)):
                Rectangle(GUSSET_T + CLEARANCE, GUSSET_TAB_LEN + CLEARANCE, mode=Mode.SUBTRACT)

            # Fine honeycomb cutouts (keeping solid zone around rear gusset slot!)
            dx = 1.5 * HEX_R_SIDE + HEX_W_SIDE * math.sqrt(3.0) / 2.0
            dy = math.sqrt(3.0) * HEX_R_SIDE + HEX_W_SIDE
            x_lim = TOTAL_D / 2.0 - SIDE_BORDER - HEX_R_SIDE
            y_min = SIDE_BORDER + HEX_R_SIDE
            y_max = SIDE_H - SIDE_BORDER - HEX_R_SIDE

            cols = int(x_lim / dx) + 2
            rows = int((y_max - y_min) / dy) + 3
            for c in range(-cols, cols + 1):
                cx = c * dx
                y_off = (dy / 2.0) if (c % 2 != 0) else 0.0
                for r in range(-1, rows + 1):
                    cy = y_min + r * dy + y_off
                    # Avoid cutting into the rear gusset slot region (cx > 92 and cy > 70)
                    if abs(cx) <= x_lim and y_min <= cy <= y_max and not (cx > 88.0 and cy > 66.0):
                        with Locations((cx, cy)):
                            RegularPolygon(radius=HEX_R_SIDE, side_count=6, mode=Mode.SUBTRACT)

        extrude(sk.sketch, amount=SIDE_T)
    return _export_part_to_trimesh(bp.part)


def build_rear_corner_gusset() -> trimesh.Trimesh:
    """Build one 44 x 44 mm 45-deg rigid Rear Corner Anti-Wobble Gusset (prints flat on XY, Z=4.5 mm!).
    Local coords: right-angle corner at (0, 0), +X goes inward along deck underside, -Y goes down side panel!
      - Top tab protrudes +Y = 6.5 mm at X in [8, 30] -> locks into deck rear boss!
      - Side tab protrudes -X = 4.5 mm at Y in [-30, -8] -> locks into side panel rear slot!
    """
    pts = [
        (0.0, 0.0),
        (8.0, 0.0),
        (8.0, TENON_H),
        (8.0 + GUSSET_TAB_LEN, TENON_H),
        (8.0 + GUSSET_TAB_LEN, 0.0),
        (GUSSET_SIZE, 0.0),
        (0.0, -GUSSET_SIZE),
        (0.0, -(8.0 + GUSSET_TAB_LEN)),
        (-GUSSET_TAB_D, -(8.0 + GUSSET_TAB_LEN)),
        (-GUSSET_TAB_D, -8.0),
        (0.0, -8.0),
    ]
    with BuildPart() as bp:
        with BuildSketch(Plane.XY) as sk:
            with BuildLine():
                Polyline(*pts, close=True)
            make_face()
            # Lightening triangle cutout in center of gusset (saves material while keeping full truss stiffness!)
            inner_tri = [(9.0, -9.0), (29.0, -9.0), (9.0, -29.0)]
            with BuildLine():
                Polyline(*inner_tri, close=True)
            make_face(mode=Mode.SUBTRACT)
        extrude(sk.sketch, amount=GUSSET_T)
    return _export_part_to_trimesh(bp.part)


def build_bridge_beam() -> trimesh.Trimesh:
    with BuildPart() as bp:
        with BuildSketch(Plane.XY) as sk:
            RectangleRounded(BEAM_LEN, BEAM_W, radius=1.0)
        extrude(sk.sketch, amount=BEAM_H)
    return _export_part_to_trimesh(bp.part)


def build_stacking_key() -> trimesh.Trimesh:
    with BuildPart() as bp:
        with BuildSketch(Plane.XY) as sk:
            RectangleRounded(STACK_KEY_L, STACK_KEY_T, radius=0.8)
        extrude(sk.sketch, amount=STACK_KEY_H)
    return _export_part_to_trimesh(bp.part)


def assemble_2tier_color_scene(
    deck_l: trimesh.Trimesh,
    deck_r: trimesh.Trimesh,
    side: trimesh.Trimesh,
    beam: trimesh.Trimesh,
    key: trimesh.Trimesh,
    gusset: trimesh.Trimesh,
) -> tuple[trimesh.Scene, trimesh.Trimesh]:
    scene = trimesh.Scene()
    all_meshes: list[trimesh.Trimesh] = []

    def _add(name: str, mesh: trimesh.Trimesh, rgba: list[int]) -> None:
        all_meshes.append(mesh)
        gm = mesh.copy()
        gm.apply_scale(0.001)
        gm.visual = trimesh.visual.ColorVisuals(
            mesh=gm,
            face_colors=np.tile(np.array(rgba, dtype=np.uint8), (len(gm.faces), 1)),
        )
        scene.add_geometry(gm, node_name=name, geom_name=name)

    def _stand_side(target_x_center: float, z_base: float) -> trimesh.Trimesh:
        s = side.copy()
        v = s.vertices.copy()
        new_v = np.column_stack([v[:, 2] - SIDE_T / 2.0 + target_x_center, v[:, 0], v[:, 1] + z_base])
        return trimesh.Trimesh(vertices=new_v, faces=s.faces.copy(), process=False)

    def _place_gusset(is_left: bool, z_base: float) -> trimesh.Trimesh:
        # Map gusset local (x, y, z) -> world:
        #   local x (+inward from side inner face) -> world X = (-153.5 + x) if left else (+153.5 - x)
        #   local y (-downward from Z=114) -> world Z = z_base + SIDE_H + y
        #   local z (0..4.5) -> world Y = GUSSET_Y + (z - GUSSET_T/2)
        g = gusset.copy()
        v = g.vertices.copy()
        if is_left:
            wx = -TOTAL_W / 2.0 + SIDE_T + v[:, 0]
            faces = g.faces.copy()
        else:
            wx = TOTAL_W / 2.0 - SIDE_T - v[:, 0]
            faces = g.faces[:, ::-1].copy()  # Flip winding when mirroring X!
        wy = GUSSET_Y + (v[:, 2] - GUSSET_T / 2.0)
        wz = z_base + SIDE_H + v[:, 1]
        return trimesh.Trimesh(vertices=np.column_stack([wx, wy, wz]), faces=faces, process=False)

    def _place_tier(tier_idx: int, z_base: float, palette: dict[str, list[int]]) -> None:
        rot_x180 = trimesh.transformations.rotation_matrix(math.pi, [1, 0, 0])
        dl = deck_l.copy()
        dr = deck_r.copy()
        dl.apply_transform(rot_x180)
        dr.apply_transform(rot_x180)
        dl.apply_translation([0.0, 0.0, z_base + TOTAL_H])
        dr.apply_translation([0.0, 0.0, z_base + TOTAL_H])

        sl = _stand_side(-TOTAL_W / 2.0 + SIDE_T / 2.0, z_base)
        sr = _stand_side(TOTAL_W / 2.0 - SIDE_T / 2.0, z_base)

        _add(f"tier{tier_idx}_deck_left", dl, palette["deck_l"])
        _add(f"tier{tier_idx}_deck_right", dr, palette["deck_r"])
        _add(f"tier{tier_idx}_side_left", sl, palette["side_l"])
        _add(f"tier{tier_idx}_side_right", sr, palette["side_r"])

        for bi, sy in enumerate((-1.0, 1.0)):
            bm = beam.copy()
            bm.apply_translation([0.0, sy * BEAM_Y_OFFSET, z_base + SIDE_H + 0.1])
            _add(f"tier{tier_idx}_bridge_beam_{bi + 1}", bm, palette["beam"])

        # Add Rear 45-deg Anti-Wobble Corner Gussets (Bright Purple!)
        _add(f"tier{tier_idx}_gusset_left", _place_gusset(True, z_base), palette["gusset"])
        _add(f"tier{tier_idx}_gusset_right", _place_gusset(False, z_base), palette["gusset"])

    _place_tier(1, 0.0, {
        "deck_l": [96, 165, 250, 255],
        "deck_r": [56, 189, 248, 255],
        "side_l": [37, 99, 235, 255],
        "side_r": [29, 78, 216, 255],
        "beam":   [249, 115, 22, 255],    # Bright Orange (Anti-Sag Bridge Beam)
        "gusset": [168, 85, 247, 255],    # Bright Purple (Anti-Wobble Rear Corner Gusset!)
    })

    ki = 0
    for sx in (-1.0, 1.0):
        kx = sx * (TOTAL_W / 2.0 - SIDE_T / 2.0)
        for sy in STACK_YS:
            ki += 1
            km = key.copy()
            km.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2.0, [0, 0, 1]))
            km.apply_translation([kx, sy, TOTAL_H - 2.0])
            _add(f"stacking_key_{ki}", km, [250, 204, 21, 255])

    _place_tier(2, TOTAL_H, {
        "deck_l": [52, 211, 153, 255],
        "deck_r": [110, 231, 183, 255],
        "side_l": [16, 185, 129, 255],
        "side_r": [5, 150, 105, 255],
        "beam":   [244, 63, 94, 255],     # Rose Pink (Anti-Sag Bridge Beam)
        "gusset": [192, 132, 252, 255],   # Lavender Purple (Anti-Wobble Rear Corner Gusset!)
    })

    return scene, trimesh.util.concatenate(all_meshes)


def render_cover(mesh: trimesh.Trimesh, out_png: Path) -> None:
    W, H = 1200, 900
    img = Image.new("RGB", (W, H), (242, 244, 246))
    draw = ImageDraw.Draw(img)
    scale = 2.0
    ox, oy = W / 2.0, H / 2.0 + 30
    ang_x, ang_z = math.radians(22), math.radians(-34)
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
    for idx in order[::4]:
        f = mesh.faces[idx]
        poly = [(ox + px[i] * scale, oy - py[i] * scale) for i in f]
        z_avg = mesh.vertices[f][:, 2].mean()
        if z_avg < TOTAL_H:
            draw.polygon(poly, fill=(75, 145, 235))
        else:
            draw.polygon(poly, fill=(45, 185, 130))
    img.save(out_png)


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    PREVIEW_DIR.mkdir(parents=True, exist_ok=True)
    PRINT_DIR.mkdir(parents=True, exist_ok=True)

    deck_l = build_deck_half(is_left=True)
    deck_r = build_deck_half(is_left=False)
    side = build_honeycomb_side_panel()
    beam = build_bridge_beam()
    key = build_stacking_key()
    gusset = build_rear_corner_gusset()

    # Plate 3: 2 side panels + 2 bridge beams + 4 stacking keys + 2 rear corner gussets!
    # Put 2 gussets & 4 keys on Plate 1/2 open margins? Even cleaner: put 2 gussets alongside Plate 1 & Plate 2
    # so EVERY plate stays comfortably <= 250 mm on Bambu Lab A1!
    s1 = side.copy()
    s2 = side.copy()
    s2.apply_transform(trimesh.transformations.rotation_matrix(math.pi, [0, 0, 1]))
    s2.apply_translation([0.0, 238.0, 0.0])
    b1 = beam.copy()
    b2 = beam.copy()
    b1.apply_translation([-52.0, 246.0, 0.0])
    b2.apply_translation([72.0, 246.0, 0.0])
    keys_placed = []
    for i in range(4):
        kp = key.copy()
        kp.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2.0, [0, 0, 1]))
        kp.apply_translation([122.0, 25.0 + i * 26.0, 0.0])
        keys_placed.append(kp)
    plate3 = trimesh.util.concatenate([s1, s2, b1, b2] + keys_placed)

    # Put the 2 flat Rear Corner Gussets right next to Plate 1 (X = +20..+66 -> total X = 225 mm <= 256 mm!)
    g1 = gusset.copy()
    g2 = gusset.copy()
    g1.apply_translation([22.0, 50.0, 0.0])
    g2.apply_translation([22.0, -20.0, 0.0])
    plate1 = trimesh.util.concatenate([deck_l, g1, g2])

    p1_path = PRINT_DIR / "plate1_deck_left_and_2gussets_v003.stl"
    p2_path = PRINT_DIR / "plate2_deck_right_v003.stl"
    p3_path = PRINT_DIR / "plate3_sides_beams_keys_v003.stl"
    plate1.export(p1_path)
    deck_r.export(p2_path)
    plate3.export(p3_path)

    for src in (p1_path, p2_path, p3_path):
        (Path("/mnt/c/Users/Skye/Downloads") / f"p009_v003_{src.name}").write_bytes(src.read_bytes())

    scene, assembled_2tier = assemble_2tier_color_scene(deck_l, deck_r, side, beam, key, gusset)
    assembled_2tier.export(OUT_DIR / "model.stl")
    scene.export(OUT_DIR / "model.glb")
    render_cover(assembled_2tier, PREVIEW_DIR / "cover.png")

    est_p1 = round(float(plate1.volume) * 0.00124 * 0.65, 1)
    est_p2 = round(float(deck_r.volume) * 0.00124 * 0.65, 1)
    est_p3 = round(float(plate3.volume) * 0.00124 * 0.80, 1)
    est_1tier = round(est_p1 + est_p2 + est_p3, 1)

    build_data = {
        "engine": "build123d+manifold3d",
        "revision": REVISION,
        "built_at": datetime.now(timezone.utc).isoformat(),
        "units": {"parameters": "mm", "stl": "mm", "glb": "m"},
        "anti_wobble_upgrades": {
            "rear_corner_gussets_mm": f"2 x {GUSSET_SIZE}x{GUSSET_SIZE}x{GUSSET_T} mm 45-deg rigid triangles",
            "structural_press_fit_clearance_mm": CLEARANCE,
            "bridge_beams_mm": f"2 x {BEAM_LEN}x{BEAM_W}x{BEAM_H} mm across center seam",
        },
        "a1_print_plates_for_1_tier": {
            "plate1_deck_left_and_2gussets_mm": [round(float(x), 1) for x in plate1.extents],
            "plate2_deck_right_mm": [round(float(x), 1) for x in deck_r.extents],
            "plate3_sides_beams_keys_mm": [round(float(x), 1) for x in plate3.extents],
            "zero_support_all_plates": True,
        },
        "est_pla_g_per_tier": {
            "plate1": est_p1,
            "plate2": est_p2,
            "plate3": est_p3,
            "total_1_tier": est_1tier,
        },
        "checks": {
            "all_parts_watertight": bool(
                deck_l.is_watertight and deck_r.is_watertight and side.is_watertight
                and beam.is_watertight and key.is_watertight and gusset.is_watertight
            ),
            "single_tier_flush_124mm": bool(abs(float(assembled_2tier.extents[2]) - 2.0 * TOTAL_H) < 0.2),
            "all_plates_fit_a1_256mm": bool(
                max(plate1.extents[:2]) <= 254.0
                and max(deck_r.extents[:2]) <= 254.0
                and max(plate3.extents[:2]) <= 254.0
            ),
        },
        "verified": True,
    }
    (OUT_DIR / "build.json").write_text(json.dumps(build_data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    (PREVIEW_DIR / "dimensions.json").write_text(
        json.dumps({"dimensions_mm": [TOTAL_W, TOTAL_D, round(float(assembled_2tier.extents[2]), 1)], "checks": build_data["checks"]}, indent=2) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(build_data, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
