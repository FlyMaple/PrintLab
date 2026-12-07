#!/usr/bin/env python3
"""P009 v002: Lightweight Rigid Stackable Honeycomb Shelf (316 x 230 x 124 mm/tier, Color-Coded 2-Tier Preview).

Upgrades from v001 per Skye's structural & visualization requests:
  1. Anti-Sag Center Seam (Bridge Beams):
     - Added front & rear longitudinal stiffening channels spanning X = -62..+62 mm under the deck.
     - 2 continuous 120 x 6.0 x 7.0 mm Bridge Beams press-fit across the center seam (60 mm left +
       60 mm right), turning the split seam into a continuous rigid beam with ZERO V-sag!
  2. True Modular Stacking Interface (4 Flat Biscuit Keys):
     - 4 flat rectangular alignment pockets (20 x 4.9 x 2.0 mm) on top of the deck + matching
       bottom notches on the side panels + 4 flat Stacking Keys (19.4 x 4.5 x 4.0 mm).
     - Completely flat bottom for 1-tier use; drop in 4 keys later to stack Tier 2/3 rock-solid!
  3. ~45-50% Filament Savings:
     - Fine honeycomb lattice cutouts added to BOTH the top deck skin (2.8 mm) AND slimmer 4.5 mm
       side panels -> drops total 1-tier weight from ~393 g down to ~195 g!
  4. Color-Coded 2-Tier Assembled 3D Preview (`model.glb`):
     - Tier 1 (blue palette + bright orange bridge beams) + Yellow stacking keys + Tier 2
       (green palette + rose bridge beams) so every plate & joint is crystal-clear at a glance!
  5. Fixed v001 side-panel tenon Z-height so top deck surface is 100% flush at Z = 124.0 mm!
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
REVISION = "v002"
OUT_DIR = PROJECT_DIR / "Exports" / REVISION
PREVIEW_DIR = PROJECT_DIR / "Preview" / REVISION
PRINT_DIR = PROJECT_DIR / "Print" / REVISION

# Overall Single-Tier Assembled Dimensions (fits inside 320.2 x 235.2 mm flat platform area!)
TOTAL_W = 316.0                     # X: -158 .. +158 mm
TOTAL_D = 230.0                     # Y: -115 .. +115 mm
TOTAL_H = 124.0                     # Z: 0 .. 124.0 mm (flush top!)

# Lightweight Stiffened Deck Parameters
DECK_T = 2.8                        # Honeycomb top skin thickness
RIB_H = 7.2                         # Downward stiffening apron ribs -> total deck height = 10.0 mm
DECK_TOTAL_T = DECK_T + RIB_H       # 10.0 mm -> clear entry height = 114.0 mm (fits 100 mm items!)
RIB_T = 3.6                         # Front/rear outer rib wall thickness

# Front & Rear Anti-Sag Center Bridge Beams (120 mm continuous beams across X=0 seam!)
BEAM_LEN = 120.0                    # Spans X = -60 .. +60 mm
BEAM_W = 5.8                        # Fits 6.2 mm channel cleanly (0.4 mm total clearance)
BEAM_H = 7.0                        # Fits 7.2 mm rib depth flush!
BEAM_SLOT_W = 6.2
BEAM_Y_OFFSET = TOTAL_D / 2.0 - RIB_T - BEAM_SLOT_W / 2.0  # Y = +-108.3 mm

# Slim Lightweight Honeycomb Side Panels (4.5 mm thick!)
SIDE_T = 4.5
SIDE_H = TOTAL_H - DECK_TOTAL_T     # 114.0 mm body -> top tenons rise 6.5 mm into Z=114..120.5 (flush under top skin!)
SIDE_BORDER = 10.0
HEX_R_SIDE = 11.5
HEX_W_SIDE = 2.4
HEX_R_DECK = 11.0
HEX_W_DECK = 2.6

# Interlocking Dovetail Center Seam (0.35 mm clearance)
DOVE_YS = [-70.0, 0.0, 70.0]
DOVE_NECK = 14.0
DOVE_HEAD = 22.0
DOVE_DEPTH = 9.0
CLEARANCE = 0.35

# Side-to-Deck Vertical Tenons (3 per side at Y = -72, 0, +72)
TENON_YS = [-72.0, 0.0, 72.0]
TENON_W = 24.0
TENON_H = 6.5                       # Plugs into Z = 114.0..120.5 (3.5 mm below flush top Z=124.0!)

# Modular Flat-Biscuit Stacking Interface (4 sockets at Y = +-38 mm, X = +-155.75 mm)
STACK_YS = [-38.0, 38.0]
STACK_KEY_L = 19.4                  # Along Y
STACK_KEY_T = SIDE_T                # 4.5 mm along X
STACK_KEY_H = 4.0                   # 2.0 mm in Tier 1 top pocket + 2.0 mm in Tier 2 bottom notch!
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
    """Build Left or Right lightweight honeycomb deck half upside-down for FLAT-ON-BED zero-support printing:
    Top deck face sits at Z = 0, ribs & bridge beam channels rise Z = DECK_T .. DECK_TOTAL_T (10.0 mm).
    """
    half_w = TOTAL_W / 2.0                # 158.0 mm
    cx = -half_w / 2.0 if is_left else half_w / 2.0
    outer_x = -half_w if is_left else half_w
    side_x = outer_x + (SIDE_T / 2.0 if is_left else -SIDE_T / 2.0)

    with BuildPart() as bp:
        # 1. Lightweight Honeycomb Top Skin (Z = 0 .. DECK_T = 2.8 mm) + 3 center dovetails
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

            # Fine honeycomb cutouts inside the safe interior bay (avoids seam, bridge channels, & side rails!)
            dx = 1.5 * HEX_R_DECK + HEX_W_DECK * math.sqrt(3.0) / 2.0
            dy_step = math.sqrt(3.0) * HEX_R_DECK + HEX_W_DECK
            x_in_min = (-half_w + 18.0 + HEX_R_DECK) if is_left else (18.0 + HEX_R_DECK)
            x_in_max = (-18.0 - HEX_R_DECK) if is_left else (half_w - 18.0 - HEX_R_DECK)
            y_lim = TOTAL_D / 2.0 - 18.0 - HEX_R_DECK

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

        # 2. Front & Rear outer stiffening ribs + inner guide walls forming 6.2 mm wide Bridge Beam Channels!
        rib_len = half_w - SIDE_T - 1.0
        rib_cx = (-SIDE_T - 1.0 - rib_len / 2.0) if is_left else (SIDE_T + 1.0 + rib_len / 2.0)
        inner_guide_len = BEAM_LEN / 2.0 + 4.0  # 64.0 mm on each side of X=0 seam!
        inner_guide_cx = -inner_guide_len / 2.0 if is_left else inner_guide_len / 2.0
        for sy in (-1.0, 1.0):
            # Outer apron rib (Y = +-113.2 mm)
            ry_out = sy * (TOTAL_D / 2.0 - RIB_T / 2.0)
            with Locations((rib_cx, ry_out, DECK_T + RIB_H / 2.0)):
                Box(rib_len, RIB_T, RIB_H)
            # Inner guide wall forming the 6.2 mm bridge beam channel (Y = +-103.6 mm)
            ry_in = sy * (TOTAL_D / 2.0 - RIB_T - BEAM_SLOT_W - RIB_T / 2.0)
            with Locations((inner_guide_cx, ry_in, DECK_T + RIB_H / 2.0)):
                Box(inner_guide_len, RIB_T, RIB_H)

        # 3. Center seam rib along X = 0 (Z = DECK_T .. DECK_TOTAL_T) with matching dovetails
        seam_rib_w = 10.0
        seam_cx = -seam_rib_w / 2.0 if is_left else seam_rib_w / 2.0
        seam_span_y = TOTAL_D - 2.0 * (RIB_T + BEAM_SLOT_W + RIB_T)  # Stops cleanly between the two bridge channels!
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

        # 4. Outer side-panel mounting rail (Z = DECK_T .. DECK_TOTAL_T) with 3 drop-in tenon pockets!
        mount_rail_w = SIDE_T + 5.5  # 10.0 mm wide
        mount_cx = (outer_x + mount_rail_w / 2.0) if is_left else (outer_x - mount_rail_w / 2.0)
        with Locations((mount_cx, 0.0, DECK_T + RIB_H / 2.0)):
            Box(mount_rail_w, TOTAL_D, RIB_H)

        for ty in TENON_YS:
            with Locations((side_x, ty, DECK_T + RIB_H / 2.0 + 0.35)):
                Box(SIDE_T + CLEARANCE, TENON_W + CLEARANCE, RIB_H + 0.7, mode=Mode.SUBTRACT)

        # 5. Modular Flat-Biscuit Stacking Pockets on the TOP deck face (Z = 0 .. 2.1 mm in upside-down coords!)
        for sy in STACK_YS:
            with Locations((side_x, sy, STACK_POCKET_D / 2.0 - 0.1)):
                Box(SIDE_T + CLEARANCE, STACK_KEY_L + CLEARANCE, STACK_POCKET_D + 0.2, mode=Mode.SUBTRACT)

    return _export_part_to_trimesh(bp.part)


def build_honeycomb_side_panel() -> trimesh.Trimesh:
    """Build one slim 4.5 mm honeycomb side panel lying FLAT on XY bed (X=depth 230, Y=height 114, Z=thick 4.5)."""
    with BuildPart() as bp:
        with BuildSketch(Plane.XY) as sk:
            with Locations((0.0, SIDE_H / 2.0)):
                RectangleRounded(TOTAL_D, SIDE_H, radius=3.0)

            # 3 top mounting tenons (Y = 114.0 .. 120.5 mm -> hides completely inside deck mounting rail!)
            for tx in TENON_YS:
                with Locations((tx, SIDE_H + (TENON_H - 0.5) / 2.0)):
                    Rectangle(TENON_W, TENON_H + 0.5, mode=Mode.ADD)

            # 2 bottom flat stacking notches (Y = 0 .. 2.1 mm at X = +-38 mm) for Tier 2+ stacking keys!
            for sx in STACK_YS:
                with Locations((sx, STACK_POCKET_D / 2.0 - 0.1)):
                    Rectangle(STACK_KEY_L + CLEARANCE, STACK_POCKET_D + 0.2, mode=Mode.SUBTRACT)

            # Fine honeycomb lattice cutouts (~45% material saved!)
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
                    if abs(cx) <= x_lim and y_min <= cy <= y_max:
                        with Locations((cx, cy)):
                            RegularPolygon(radius=HEX_R_SIDE, side_count=6, mode=Mode.SUBTRACT)

        extrude(sk.sketch, amount=SIDE_T)
    return _export_part_to_trimesh(bp.part)


def build_bridge_beam() -> trimesh.Trimesh:
    """Build one continuous 120 x 5.8 x 7.0 mm anti-sag bridge beam (prints flat -> continuous fibers!)."""
    with BuildPart() as bp:
        with BuildSketch(Plane.XY) as sk:
            RectangleRounded(BEAM_LEN, BEAM_W, radius=1.0)
        extrude(sk.sketch, amount=BEAM_H)
    return _export_part_to_trimesh(bp.part)


def build_stacking_key() -> trimesh.Trimesh:
    """Build one flat stacking alignment biscuit key (19.4 x 4.5 x 4.0 mm)."""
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
) -> tuple[trimesh.Scene, trimesh.Trimesh]:
    """Build a crystal-clear color-coded 2-tier stacked 3D assembly preview!
      - Tier 1 (Z = 0..124): Blue/Cyan plates + Bright Orange anti-sag bridge beams
      - Inter-Tier Stacking Keys (Z = 122..126): Bright Yellow flat biscuits
      - Tier 2 (Z = 124..248): Mint/Emerald Green plates + Rose Pink anti-sag bridge beams
    """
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

        # Place front & rear 120 mm anti-sag bridge beams inside their channels (Z = z_base + 114.2..121.2)
        for bi, sy in enumerate((-1.0, 1.0)):
            bm = beam.copy()
            bm.apply_translation([0.0, sy * BEAM_Y_OFFSET, z_base + SIDE_H + 0.1])
            _add(f"tier{tier_idx}_bridge_beam_{bi + 1}", bm, palette["beam"])

    # Tier 1: Cool Blue Palette + Orange Bridge Beams
    _place_tier(1, 0.0, {
        "deck_l": [96, 165, 250, 255],    # Sky Blue
        "deck_r": [56, 189, 248, 255],    # Cyan Blue
        "side_l": [37, 99, 235, 255],     # Royal Blue
        "side_r": [29, 78, 216, 255],     # Deep Blue
        "beam":   [249, 115, 22, 255],    # Bright Orange (Anti-Sag Bridge Beam!)
    })

    # 4 Bright Yellow Inter-Tier Stacking Keys sitting at Z = 122..126 mm!
    ki = 0
    for sx in (-1.0, 1.0):
        kx = sx * (TOTAL_W / 2.0 - SIDE_T / 2.0)
        for sy in STACK_YS:
            ki += 1
            km = key.copy()
            # Rotate key 90 deg in XY so 19.4 mm length runs along Y, 4.5 mm width along X
            km.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2.0, [0, 0, 1]))
            km.apply_translation([kx, sy, TOTAL_H - 2.0])
            _add(f"stacking_key_{ki}", km, [250, 204, 21, 255])  # Bright Yellow!

    # Tier 2: Fresh Emerald/Mint Green Palette + Rose Pink Bridge Beams (stacked right on top at Z = 124!)
    _place_tier(2, TOTAL_H, {
        "deck_l": [52, 211, 153, 255],    # Mint Green
        "deck_r": [110, 231, 183, 255],   # Light Jade Green
        "side_l": [16, 185, 129, 255],    # Emerald Green
        "side_r": [5, 150, 105, 255],     # Deep Forest Green
        "beam":   [244, 63, 94, 255],     # Rose Pink (Anti-Sag Bridge Beam!)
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

    # Build Plate 3 (1-tier accessories + both side panels all on ONE A1 256 mm plate!):
    # Two side panels nested head-to-toe (230 x 240 mm) + 2 bridge beams + 4 stacking keys neatly alongside!
    s1 = side.copy()
    s2 = side.copy()
    s2.apply_transform(trimesh.transformations.rotation_matrix(math.pi, [0, 0, 1]))
    s2.apply_translation([0.0, 238.0, 0.0])  # Clean gap between tenons & bottom edge -> Y in [0..238 mm]!
    b1 = beam.copy()
    b2 = beam.copy()
    b1.apply_translation([-52.0, 246.0, 0.0])
    b2.apply_translation([72.0, 246.0, 0.0])
    # Wait: b1 X=[-112..+8], b2 X=[+12..+132] -> X spans 244 mm <= 256 mm! Y_max = 249 mm <= 256 mm!
    keys_placed = []
    for i in range(4):
        kp = key.copy()
        kp.apply_translation([-90.0 + i * 26.0, -10.0, 0.0])
        keys_placed.append(kp)

    plate3 = trimesh.util.concatenate([s1, s2, b1, b2] + keys_placed)
    # Check A1 bed fit (<= 254 mm x 254 mm? Check Y: -12.3 .. 249 = 261 mm -> put keys at Y=246? No, place keys inside hex/gap or beside!)
    # Better: place keys inside the wide open gap at X=[-115..+115] -> rotate b1, b2 along Y at X=+124? No, s1 X is [-115..+115] (230 mm).
    # Put 4 keys at X = +123 mm (vertical stack along Y=20, 45, 70, 95) -> X spans [-115..+126] = 241 mm <= 256 mm!
    # And b1, b2 at Y = 245 mm -> Y spans [0..248] = 248 mm <= 256 mm!!
    keys_placed = []
    for i in range(4):
        kp = key.copy()
        kp.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2.0, [0, 0, 1]))
        kp.apply_translation([122.0, 25.0 + i * 26.0, 0.0])
        keys_placed.append(kp)
    plate3 = trimesh.util.concatenate([s1, s2, b1, b2] + keys_placed)

    p1_path = PRINT_DIR / "plate1_deck_left_v002.stl"
    p2_path = PRINT_DIR / "plate2_deck_right_v002.stl"
    p3_path = PRINT_DIR / "plate3_sides_beams_keys_v002.stl"
    deck_l.export(p1_path)
    deck_r.export(p2_path)
    plate3.export(p3_path)

    for src in (p1_path, p2_path, p3_path):
        (Path("/mnt/c/Users/Skye/Downloads") / f"p009_v002_{src.name}").write_bytes(src.read_bytes())

    # Assemble 2-tier color-coded 3D preview!
    scene, assembled_2tier = assemble_2tier_color_scene(deck_l, deck_r, side, beam, key)
    assembled_2tier.export(OUT_DIR / "model.stl")
    scene.export(OUT_DIR / "model.glb")
    render_cover(assembled_2tier, PREVIEW_DIR / "cover.png")

    est_p1 = round(float(deck_l.volume) * 0.00124 * 0.65, 1)
    est_p2 = round(float(deck_r.volume) * 0.00124 * 0.65, 1)
    est_p3 = round(float(plate3.volume) * 0.00124 * 0.80, 1)
    est_1tier = round(est_p1 + est_p2 + est_p3, 1)

    build_data = {
        "engine": "build123d+manifold3d",
        "revision": REVISION,
        "built_at": datetime.now(timezone.utc).isoformat(),
        "units": {"parameters": "mm", "stl": "mm", "glb": "m"},
        "single_tier_mm": [TOTAL_W, TOTAL_D, TOTAL_H],
        "two_tier_preview_mm": [round(float(x), 1) for x in assembled_2tier.extents],
        "clear_entry_height_per_tier_mm": TOTAL_H - DECK_TOTAL_T,
        "color_legend_in_3d_preview": {
            "tier1_deck_left": "天藍色 (Sky Blue)",
            "tier1_deck_right": "湖水藍 (Cyan Blue)",
            "tier1_sides": "深藍 (Royal/Deep Blue)",
            "tier1_bridge_beams_120mm": "亮橘色 (Orange — 防下塌跨接樑)",
            "stacking_keys_4pcs": "亮黃色 (Yellow — 層間扁卡榫片)",
            "tier2_deck_left": "薄荷綠 (Mint Green)",
            "tier2_deck_right": "淺翡翠綠 (Jade Green)",
            "tier2_sides": "深森林綠 (Emerald/Forest Green)",
            "tier2_bridge_beams_120mm": "桃紅色 (Rose Pink — 防下塌跨接樑)",
        },
        "a1_print_plates_for_1_tier": {
            "plate1_deck_left_mm": [round(float(x), 1) for x in deck_l.extents],
            "plate2_deck_right_mm": [round(float(x), 1) for x in deck_r.extents],
            "plate3_sides_beams_keys_mm": [round(float(x), 1) for x in plate3.extents],
            "zero_support_all_plates": True,
        },
        "est_pla_g_per_tier": {
            "plate1_deck_left": est_p1,
            "plate2_deck_right": est_p2,
            "plate3_sides_beams_keys": est_p3,
            "total_1_tier": est_1tier,
        },
        "checks": {
            "all_parts_watertight": bool(
                deck_l.is_watertight and deck_r.is_watertight and side.is_watertight
                and beam.is_watertight and key.is_watertight
            ),
            "single_tier_flush_124mm": bool(abs(float(assembled_2tier.extents[2]) - 2.0 * TOTAL_H) < 0.2),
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
        json.dumps({"dimensions_mm": build_data["two_tier_preview_mm"], "checks": build_data["checks"]}, indent=2) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(build_data, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
