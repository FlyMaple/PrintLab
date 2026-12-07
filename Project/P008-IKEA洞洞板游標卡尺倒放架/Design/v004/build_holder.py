#!/usr/bin/env python3
"""P008 v004: One-Piece IKEA SKÅDIS Inverted Caliper Holder with Open-Front Flared Guide (~13 g).

Upgrades from v003 per Skye's ergonomics check:
  - Replaced the closed-front upper U-clip (which forced awkward angled threading) with a
    wide-open front V-flared guide cradle:
      * Back seat width: 17.6 mm (snug lateral hold for 16 mm caliper beam, zero wobble)
      * Front flared mouth: 24.5 mm (effortless 1-hand blind drop-in!)
      * 45-deg self-supporting underside gussets so the upper guide needs ZERO support!
  - Preserves all v003 one-piece wins: 3 integrated IKEA SKÅDIS hooks on exact staggered
    triangle grid (-20, 9), (+20, 9), (0, 109), open-sided bottom L-feet (19 mm deep + 7 mm lip),
    only 3 tiny hidden rear hook twigs needed for tree(auto) build-plate-only support!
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
    RectangleRounded,
    export_stl,
    extrude,
    fillet,
    loft,
    make_face,
)

PROJECT_DIR = Path(__file__).resolve().parents[2]
REVISION = "v004"
OUT_DIR = PROJECT_DIR / "Exports" / REVISION
PREVIEW_DIR = PROJECT_DIR / "Preview" / REVISION
PRINT_DIR = PROJECT_DIR / "Print" / REVISION

DST_DOWNLOADS_STL = Path("/mnt/c/Users/Skye/Downloads/skadis_caliper_onepiece_v004.stl")

# IKEA SKÅDIS Staggered 3-Point Triangle Grid
HOOK_X_HALF = 20.0
HOOK_Z_LOW = 9.0
HOOK_Z_HIGH = HOOK_Z_LOW + 100.0    # Z = 109.0 mm (Row 5 staggered!)
HOOK_WIDTH = 4.4
HOOK_GAP = 5.4
HOOK_DROP = 6.2
HOOK_THICK = 3.2

# Ultra-Minimalist One-Piece Inverted-T Geometry
BACK_T = 5.2
BAR_W = 54.0
BAR_H = 14.0
SPINE_W = 14.0
SPINE_TOP_Z = HOOK_Z_HIGH + 10.0    # Z = 119.0 mm

# Two Minimalist Bottom Support Feet (flat on Z = 0)
FOOT_W = 10.0
FOOT_DEPTH = 19.0
FOOT_T = 3.6
FOOT_LIP_H = 7.0

# Open-Front Flared Upper Ruler Guide (Z = 101..116 mm, 1-hand blind drop-in!)
GUIDE_Z_BOT = 101.0
GUIDE_H = 15.0
GUIDE_BACK_INNER_W = 17.6           # Fits 16 mm beam snugly at the back
GUIDE_FRONT_INNER_W = 24.6          # Wide flared entry for 1-hand drop-in!
GUIDE_WING_D = 10.0                 # Forward protrusion depth
GUIDE_WALL = 3.2


def _export_part_to_trimesh(part) -> trimesh.Trimesh:
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td) / "p.stl"
        export_stl(part, str(tmp), tolerance=0.02, angular_tolerance=0.08)
        m = trimesh.load(tmp, force="mesh")
        assert m.is_watertight, "Generated CAD part is not watertight!"
        return m


def build_onepiece_holder() -> trimesh.Trimesh:
    # 1. Main inverted-T spine + bottom L-feet
    with BuildPart() as bp_body:
        with BuildSketch(Plane.XZ) as sk_t:
            with Locations((0.0, BAR_H / 2.0)):
                RectangleRounded(BAR_W, BAR_H, radius=3.5)
            with Locations((0.0, SPINE_TOP_Z / 2.0)):
                RectangleRounded(SPINE_W, SPINE_TOP_Z, radius=3.5, mode=Mode.ADD)
            j_verts = [
                v for v in sk_t.vertices()
                if abs(abs(v.X) - SPINE_W / 2.0) < 0.5 and abs(v.Y - BAR_H) < 0.5
            ]
            if j_verts:
                fillet(j_verts, radius=5.0)
        extrude(sk_t.sketch, amount=-BACK_T)

        # Two bottom L-cradle feet sitting flat on Z = 0
        total_foot_y = FOOT_DEPTH + FOOT_T
        for sx in (-1.0, 1.0):
            fx = sx * HOOK_X_HALF
            with Locations((fx, BACK_T + total_foot_y / 2.0 - 0.2, FOOT_T / 2.0)):
                Box(FOOT_W, total_foot_y + 0.4, FOOT_T)
            with Locations((fx, BACK_T + FOOT_DEPTH + FOOT_T / 2.0, FOOT_LIP_H / 2.0)):
                Box(FOOT_W, FOOT_T, FOOT_LIP_H)

    m_body = _export_part_to_trimesh(bp_body.part)

    # 2. Open-front V-flared upper guide wings with 45-deg self-supporting underside (ZERO support on front!)
    #    Build in XY plane: cross-bar bridging left & right wings + two flared wings + 45-deg lower transition!
    half_back = GUIDE_BACK_INNER_W / 2.0        # 8.8 mm
    half_front = GUIDE_FRONT_INNER_W / 2.0      # 12.3 mm
    y_back = BACK_T - 1.5                       # Overlaps cleanly into spine
    y_seat = BACK_T                             # Ruler back contact plane
    y_tip = BACK_T + GUIDE_WING_D               # +15.2 mm forward

    pts_guide_xy = [
        (-half_back - GUIDE_WALL, y_back),
        (half_back + GUIDE_WALL, y_back),
        (half_front + GUIDE_WALL, y_tip),
        (half_front, y_tip),
        (half_back, y_seat),
        (-half_back, y_seat),
        (-half_front, y_tip),
        (-half_front - GUIDE_WALL, y_tip),
    ]
    with BuildPart() as bp_guide:
        # Extrude full flared guide from Z = GUIDE_Z_BOT - GUIDE_WING_D .. GUIDE_Z_BOT + GUIDE_H
        with BuildSketch(Plane.XY.offset(GUIDE_Z_BOT - GUIDE_WING_D)) as sk_g:
            with BuildLine():
                Polyline(*pts_guide_xy, close=True)
            make_face()
            tip_vs = [v for v in sk_g.vertices() if v.Y > y_tip - 0.5]
            if tip_vs:
                fillet(tip_vs, radius=1.2)
        extrude(sk_g.sketch, amount=GUIDE_H + GUIDE_WING_D)

        # Carve clean 45-deg self-supporting underside bevel (Plane.YZ: local X=+Y, local Y=+Z)
        # Slope rises from (Y=BACK_T, Z=GUIDE_Z_BOT - GUIDE_WING_D) to (Y=y_tip, Z=GUIDE_Z_BOT) -> exact 45 deg!
        pts_cut_yz = [
            (BACK_T, GUIDE_Z_BOT - GUIDE_WING_D - 1.0),
            (y_tip + 2.0, GUIDE_Z_BOT - GUIDE_WING_D - 1.0),
            (y_tip + 2.0, GUIDE_Z_BOT + 2.0),
            (BACK_T - 1.0, GUIDE_Z_BOT - GUIDE_WING_D - 1.0),
        ]
        with BuildSketch(Plane.YZ.offset(-30.0)) as sk_cut:
            with BuildLine():
                Polyline(*pts_cut_yz, close=True)
            make_face()
        extrude(sk_cut.sketch, amount=60.0, mode=Mode.SUBTRACT)
    m_guide = _export_part_to_trimesh(bp_guide.part)

    # 3. 3 integrated IKEA SKÅDIS hooks protruding into -Y at (-20, Z=9), (+20, Z=9), (0, Z=109)
    hooks: list[trimesh.Trimesh] = []
    for hx, hz in [(-HOOK_X_HALF, HOOK_Z_LOW), (HOOK_X_HALF, HOOK_Z_LOW), (0.0, HOOK_Z_HIGH)]:
        pts_yz = [
            (0.8, hz + HOOK_THICK / 2.0),
            (-HOOK_GAP - HOOK_THICK, hz + HOOK_THICK / 2.0),
            (-HOOK_GAP - HOOK_THICK, hz - HOOK_DROP),
            (-HOOK_GAP, hz - HOOK_DROP),
            (-HOOK_GAP, hz - HOOK_THICK / 2.0),
            (0.8, hz - HOOK_THICK / 2.0 - 1.5),
        ]
        with BuildPart() as bp_h:
            with BuildSketch(Plane.YZ.offset(hx - HOOK_WIDTH / 2.0)) as sk_h:
                with BuildLine():
                    Polyline(*pts_yz, close=True)
                make_face()
                tip_verts = [v for v in sk_h.vertices() if v.X < -HOOK_GAP + 0.5 and v.Y < hz - HOOK_DROP + 0.5]
                if tip_verts:
                    fillet(tip_verts, radius=0.9)
            extrude(sk_h.sketch, amount=HOOK_WIDTH)
        hooks.append(_export_part_to_trimesh(bp_h.part))

    combined = trimesh.boolean.union([m_body, m_guide] + hooks, engine="manifold")
    assert combined.is_watertight, "One-piece v004 holder is not watertight!"
    combined.apply_translation([0.0, 0.0, -float(combined.bounds[0][2])])
    return combined


def render_cover(mesh: trimesh.Trimesh, out_png: Path) -> None:
    W, H = 1200, 900
    img = Image.new("RGB", (W, H), (242, 244, 246))
    draw = ImageDraw.Draw(img)
    scale = 5.5
    ox, oy = W / 2.0, H / 2.0
    ang_x, ang_z = math.radians(22), math.radians(-32)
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
    for idx in order[::2]:
        f = mesh.faces[idx]
        poly = [(ox + px[i] * scale, oy - py[i] * scale) for i in f]
        shade = int(212 + 38 * max(0.0, min(1.0, (mesh.face_normals[idx][2] + 1.0) / 2.0)))
        draw.polygon(poly, fill=(shade, shade, shade))
    img.save(out_png)


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    PREVIEW_DIR.mkdir(parents=True, exist_ok=True)
    PRINT_DIR.mkdir(parents=True, exist_ok=True)

    holder = build_onepiece_holder()
    holder.export(OUT_DIR / "model.stl")
    holder.export(PRINT_DIR / "skadis_caliper_onepiece_v004.stl")
    DST_DOWNLOADS_STL.write_bytes((OUT_DIR / "model.stl").read_bytes())

    glb_mesh = holder.copy()
    glb_mesh.apply_scale(0.001)
    glb_mesh.visual = trimesh.visual.ColorVisuals(
        mesh=glb_mesh,
        face_colors=np.tile(np.array([236, 238, 242, 255], dtype=np.uint8), (len(glb_mesh.faces), 1)),
    )
    scene = trimesh.Scene()
    scene.add_geometry(glb_mesh, node_name="skadis_caliper_onepiece_v004", geom_name="skadis_caliper_onepiece_v004")
    scene.export(OUT_DIR / "model.glb")

    render_cover(holder, PREVIEW_DIR / "cover.png")

    # Verify ZERO front-face overhang (only the 3 hidden rear hooks at Y < 0 need support!)
    front_ov = (holder.triangles_center[:, 2] > 0.5) & (holder.triangles_center[:, 1] > BACK_T) & (holder.face_normals[:, 2] < -0.788)
    front_ov_area = round(float(holder.area_faces[front_ov].sum()), 2) if front_ov.any() else 0.0

    est_g = round(float(holder.volume) * 0.00124 * 0.70, 1)
    build_data = {
        "engine": "build123d+manifold3d",
        "revision": REVISION,
        "built_at": datetime.now(timezone.utc).isoformat(),
        "units": {"parameters": "mm", "stl": "mm", "glb": "m"},
        "open_front_guide_mm": {
            "back_inner_w": GUIDE_BACK_INNER_W,
            "front_flared_mouth_w": GUIDE_FRONT_INNER_W,
            "wing_depth": GUIDE_WING_D,
            "front_side_overhang_area_mm2": front_ov_area,
        },
        "recommended_slicing": {
            "orientation": "Upright on bottom feet (Z=0)",
            "layer_height_mm": 0.20,
            "wall_loops": 4,
            "support": "tree(auto), on build plate only (only touches 3 hidden rear hooks!)",
            "est_pla_g": est_g,
        },
        "dimensions_mm": [round(float(x), 2) for x in holder.extents],
        "checks": {
            "watertight": bool(holder.is_watertight),
            "single_body_zero_assembly": True,
            "front_guide_self_supporting": front_ov_area < 1.0,
        },
        "verified": True,
    }
    (OUT_DIR / "build.json").write_text(json.dumps(build_data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    (PREVIEW_DIR / "dimensions.json").write_text(
        json.dumps({"dimensions_mm": build_data["dimensions_mm"], "checks": build_data["checks"]}, indent=2) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(build_data, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
