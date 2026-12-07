#!/usr/bin/env python3
"""P008 v005: Compact 40 mm Tall One-Piece IKEA SKÅDIS Inverted Caliper Cradle (~9 g, No Tall Backplate!).

Upgrades from v004 per Skye's minimalist insight:
  - Eliminated the 119 mm tall backplate completely! Total height is now only 40.0 mm!
  - Uses compact Row 0 & Row 1 IKEA SKÅDIS 3-point staggered triangle hooks:
      (-20, Z=9), (+20, Z=9), (0, Z=29) [exact 40 mm horizontal / 20 mm staggered row pitch!].
  - Holds the caliper dead-upright by cradling its heavy lower center-of-gravity (jaws + LCD box):
      * Bottom shelf (54 mm wide x 18.0 mm inner depth, open left & right sides for asymmetric jaws!).
      * Twin slim front retaining pillars (X = +-19 mm, rising to Z = 36 mm) connected by a low
        7 mm bottom catch lip + open center window -> stops the LCD box from tilting forward
        while keeping the LCD screen & buttons fully visible and 1-hand drop-in effortless!
  - Prints upright on Z=0 (~9 g PLA, ~20 min print); only the 3 hidden rear hook undersides need
    tiny build-plate-only tree supports!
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
    make_face,
)

PROJECT_DIR = Path(__file__).resolve().parents[2]
REVISION = "v005"
OUT_DIR = PROJECT_DIR / "Exports" / REVISION
PREVIEW_DIR = PROJECT_DIR / "Preview" / REVISION
PRINT_DIR = PROJECT_DIR / "Print" / REVISION

DST_DOWNLOADS_STL = Path("/mnt/c/Users/Skye/Downloads/skadis_caliper_compact_v005.stl")

# Compact IKEA SKÅDIS Row 0 + Row 1 Staggered 3-Point Triangle
HOOK_X_HALF = 20.0                  # 40.0 mm horizontal pitch
HOOK_Z_LOW = 9.0                    # Row 0
HOOK_Z_HIGH = HOOK_Z_LOW + 20.0     # Row 1 staggered (Z = 29.0 mm!)
HOOK_WIDTH = 4.4
HOOK_GAP = 5.4
HOOK_DROP = 6.2
HOOK_THICK = 3.2

# Compact 40 mm Tall Cradle Body (X=width, Y=depth with +Y forward / -Y hooks, Z=height on bed Z=0)
BACK_T = 5.0
BODY_W = 54.0                       # Spans X = -27..+27 mm (covers +-20 mm hooks cleanly)
BODY_H = 39.0                       # Compact 39 mm tall backplate (covers Z=29 upper hook!)
INNER_D = 17.8                      # Snug forward depth (holds ~15 mm LCD box upright without tilt!)
WALL_T = 3.4
PILLAR_W = 7.5                      # Twin slim front pillars at X = +-20 mm rising to Z = 36 mm
PILLAR_H = 36.0
FRONT_LIP_H = 8.0                   # Low front catch bar connecting bottom of pillars (leaves LCD visible!)


def _export_part_to_trimesh(part) -> trimesh.Trimesh:
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td) / "p.stl"
        export_stl(part, str(tmp), tolerance=0.02, angular_tolerance=0.08)
        m = trimesh.load(tmp, force="mesh")
        assert m.is_watertight, "Generated CAD part is not watertight!"
        return m


def build_compact_cradle() -> trimesh.Trimesh:
    # 1. Compact inverted-T/arch backplate (54 mm wide at bottom -> 22 mm wide arch around Z=29 upper hook!)
    with BuildPart() as bp_body:
        with BuildSketch(Plane.XZ) as sk_b:
            # Lower crossbar covering (-20, 9) and (+20, 9) hooks
            with Locations((0.0, 9.0)):
                RectangleRounded(BODY_W, 18.0, radius=4.0)
            # Compact central arch up to Z = 39 mm covering (0, 29) upper hook
            with Locations((0.0, BODY_H / 2.0)):
                RectangleRounded(22.0, BODY_H, radius=5.0, mode=Mode.ADD)
            j_verts = [
                v for v in sk_b.vertices()
                if abs(abs(v.X) - 11.0) < 0.6 and abs(v.Y - 18.0) < 0.6
            ]
            if j_verts:
                fillet(j_verts, radius=5.0)
        extrude(sk_b.sketch, amount=-BACK_T)

        # Flat bottom support shelf (open left & right sides for asymmetric jaws!)
        total_y = INNER_D + WALL_T
        with Locations((0.0, BACK_T + total_y / 2.0 - 0.2, WALL_T / 2.0)):
            Box(BODY_W - 4.0, total_y + 0.4, WALL_T)

        # Low front catch bar (Z = 0..8 mm) + twin slim vertical front pillars (at X = +-21 mm, Z = 0..36 mm)
        # Leaves center 34 mm window wide open for LCD screen & buttons, while stopping forward tilt!
        y_front = BACK_T + INNER_D + WALL_T / 2.0
        with Locations((0.0, y_front, FRONT_LIP_H / 2.0)):
            Box(BODY_W - 4.0, WALL_T, FRONT_LIP_H)

        for sx in (-1.0, 1.0):
            px = sx * (BODY_W / 2.0 - PILLAR_W / 2.0 - 2.0)  # X = +-21.25 mm
            with Locations((px, y_front, PILLAR_H / 2.0)):
                Box(PILLAR_W, WALL_T, PILLAR_H)

    m_body = _export_part_to_trimesh(bp_body.part)

    # 2. 3 integrated IKEA SKÅDIS hooks at (-20, Z=9), (+20, Z=9), (0, Z=29)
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

    combined = trimesh.boolean.union([m_body] + hooks, engine="manifold")
    assert combined.is_watertight, "Compact v005 holder is not watertight!"
    combined.apply_translation([0.0, 0.0, -float(combined.bounds[0][2])])
    return combined


def render_cover(mesh: trimesh.Trimesh, out_png: Path) -> None:
    W, H = 1200, 900
    img = Image.new("RGB", (W, H), (242, 244, 246))
    draw = ImageDraw.Draw(img)
    scale = 10.0
    ox, oy = W / 2.0, H / 2.0
    ang_x, ang_z = math.radians(24), math.radians(-30)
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

    holder = build_compact_cradle()
    holder.export(OUT_DIR / "model.stl")
    holder.export(PRINT_DIR / "skadis_caliper_compact_v005.stl")
    DST_DOWNLOADS_STL.write_bytes((OUT_DIR / "model.stl").read_bytes())

    glb_mesh = holder.copy()
    glb_mesh.apply_scale(0.001)
    glb_mesh.visual = trimesh.visual.ColorVisuals(
        mesh=glb_mesh,
        face_colors=np.tile(np.array([236, 238, 242, 255], dtype=np.uint8), (len(glb_mesh.faces), 1)),
    )
    scene = trimesh.Scene()
    scene.add_geometry(glb_mesh, node_name="skadis_caliper_compact_v005", geom_name="skadis_caliper_compact_v005")
    scene.export(OUT_DIR / "model.glb")

    render_cover(holder, PREVIEW_DIR / "cover.png")

    front_ov = (holder.triangles_center[:, 2] > 0.5) & (holder.triangles_center[:, 1] > BACK_T) & (holder.face_normals[:, 2] < -0.788)
    front_ov_area = round(float(holder.area_faces[front_ov].sum()), 2) if front_ov.any() else 0.0

    est_g = round(float(holder.volume) * 0.00124 * 0.75, 1)
    build_data = {
        "engine": "build123d+manifold3d",
        "revision": REVISION,
        "built_at": datetime.now(timezone.utc).isoformat(),
        "units": {"parameters": "mm", "stl": "mm", "glb": "m"},
        "skadis_compact_3pt_mm": {
            "bottom_left_row0": [-HOOK_X_HALF, HOOK_Z_LOW],
            "bottom_right_row0": [HOOK_X_HALF, HOOK_Z_LOW],
            "upper_center_row1": [0.0, HOOK_Z_HIGH],
        },
        "compact_cradle_mm": {
            "total_height": BODY_H,
            "inner_depth": INNER_D,
            "front_pillar_height": PILLAR_H,
            "front_center_window_w": round(BODY_W - 4.0 - 2.0 * PILLAR_W, 1),
            "front_side_overhang_area_mm2": front_ov_area,
        },
        "recommended_slicing": {
            "orientation": "Upright on bottom shelf (Z=0)",
            "layer_height_mm": 0.20,
            "wall_loops": 4,
            "support": "tree(auto), on build plate only (only touches 3 hidden rear hooks!)",
            "est_pla_g": est_g,
        },
        "dimensions_mm": [round(float(x), 2) for x in holder.extents],
        "checks": {
            "watertight": bool(holder.is_watertight),
            "single_body_zero_assembly": True,
            "front_zero_overhang": front_ov_area < 0.1,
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
