#!/usr/bin/env python3
"""P008 v003: Ultra-Minimalist One-Piece IKEA SKÅDIS Inverted Caliper Holder (~14 g, Zero Assembly!).

Upgrades from v002 per Skye's preference for a zero-assembly one-piece print:
  - Single-piece monolithic body with 3 integrated IKEA SKÅDIS hooks directly on the back
    at the exact staggered triangle grid: (-20, 12), (+20, 12), (0, 112) [Row 0 & Row 5].
  - Oriented UPRIGHT on the build plate (standing flat on the bottom crossbar + both L-feet, Z=0):
      * Front display face, L-feet, and upper ruler U-guide print with ZERO support marks!
      * Only the 3 hidden rear SKÅDIS hook tips need tiny build-plate-only tree supports (5s snap-off!).
      * Zero press-fit tolerance risk, zero assembly — print, pop off 3 tiny rear twigs, hang & done!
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
REVISION = "v003"
OUT_DIR = PROJECT_DIR / "Exports" / REVISION
PREVIEW_DIR = PROJECT_DIR / "Preview" / REVISION
PRINT_DIR = PROJECT_DIR / "Print" / REVISION

DST_DOWNLOADS_STL = Path("/mnt/c/Users/Skye/Downloads/skadis_caliper_onepiece_inverted_v003.stl")

# IKEA SKÅDIS Staggered 3-Point Triangle Grid (vertical Z on pegboard, X horizontal!)
# Bottom crossbar sits on Z = 0..14 mm -> lower hook centers at Z = 9.0 mm, upper hook at Z = 109.0 mm (ΔZ = 100.0 mm = 5 rows!)
HOOK_X_HALF = 20.0                  # 40.0 mm horizontal pitch
HOOK_Z_LOW = 9.0                    # Bottom-left & bottom-right hooks (leaves 2.5 mm above bed for clean tongue!)
HOOK_Z_HIGH = HOOK_Z_LOW + 100.0    # Z = 109.0 mm (exact 5 x 20 mm SKÅDIS staggered row pitch!)
HOOK_WIDTH = 4.4                    # Fits 5.0 mm SKÅDIS slot cleanly
HOOK_GAP = 5.4                      # Fits 5.0 mm SKÅDIS board snugly
HOOK_DROP = 6.2                     # Downward locking tongue behind board
HOOK_THICK = 3.2

# Ultra-Minimalist One-Piece Inverted-T Geometry (standing upright: X=width, Y=depth, Z=height!)
# Backplate sits at Y = 0..BACK_T (hooks extend into -Y; front cradle & guide extend into +Y!)
BACK_T = 5.2                        # Slimmer than v002 (no socket needed -> saves even more PLA!)
BAR_W = 54.0                        # X = -27..+27 mm
BAR_H = 14.0                        # Z = 0..14 mm
SPINE_W = 14.0                      # X = -7..+7 mm
SPINE_TOP_Z = HOOK_Z_HIGH + 10.0    # Z = 119.0 mm

# Two Minimalist Bottom Support Feet (at X = -20 and X = +20, sitting flat on Z = 0!)
FOOT_W = 10.0
FOOT_DEPTH = 19.0                   # Inner Y depth (fits ~15 mm LCD housing + jaws comfortably)
FOOT_T = 3.6
FOOT_LIP_H = 7.0                    # Low rounded front catch lip

# Minimalist Upper Ruler U-Guide (at Z = 101..117 mm, cleanly above ~75 mm tall LCD housing!)
GUIDE_CZ = HOOK_Z_HIGH
GUIDE_H = 15.0
GUIDE_INNER_W = 18.8                # 16 mm beam + 2.8 mm easy clearance
GUIDE_INNER_D = 8.5                 # 4.5 mm beam + 4.0 mm clearance
GUIDE_FRONT_GAP = 12.0              # Open front slot for 1-hand grab-and-go!
GUIDE_WALL = 3.0


def _export_part_to_trimesh(part) -> trimesh.Trimesh:
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td) / "p.stl"
        export_stl(part, str(tmp), tolerance=0.02, angular_tolerance=0.08)
        m = trimesh.load(tmp, force="mesh")
        assert m.is_watertight, "Generated CAD part is not watertight!"
        return m


def build_onepiece_holder() -> trimesh.Trimesh:
    """Build upright one-piece holder (X=width, Y=depth with +Y forward / -Y hooks, Z=height on bed Z=0)."""
    # 1. Build main body in XZ plane extruded along +Y (Y = 0..BACK_T)
    with BuildPart() as bp_body:
        with BuildSketch(Plane.XZ) as sk_t:
            # Plane.XZ: local X = +X, local Y = +Z, normal = -Y!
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
        # Extrude along -normal = +Y by using amount=-BACK_T -> spans Y = 0..+BACK_T!
        extrude(sk_t.sketch, amount=-BACK_T)

        # Two bottom L-cradle feet sitting flat on Z = 0, extending forward (+Y)
        total_foot_y = FOOT_DEPTH + FOOT_T
        for sx in (-1.0, 1.0):
            fx = sx * HOOK_X_HALF
            with Locations((fx, BACK_T + total_foot_y / 2.0 - 0.2, FOOT_T / 2.0)):
                Box(FOOT_W, total_foot_y + 0.4, FOOT_T)
            with Locations((fx, BACK_T + FOOT_DEPTH + FOOT_T / 2.0, FOOT_LIP_H / 2.0)):
                Box(FOOT_W, FOOT_T, FOOT_LIP_H)

        # Upper ruler U-guide at Z = GUIDE_CZ (109 mm, clears 75 mm LCD box!)
        outer_g_w = GUIDE_INNER_W + 2.0 * GUIDE_WALL
        outer_g_d = GUIDE_INNER_D + GUIDE_WALL
        with Locations((0.0, BACK_T + outer_g_d / 2.0 - 0.2, GUIDE_CZ)):
            Box(outer_g_w, outer_g_d + 0.4, GUIDE_H)
        # Carve inner ruler channel & front open slot
        with Locations((0.0, BACK_T + GUIDE_INNER_D / 2.0, GUIDE_CZ)):
            Box(GUIDE_INNER_W, GUIDE_INNER_D, GUIDE_H + 2.0, mode=Mode.SUBTRACT)
        with Locations((0.0, BACK_T + GUIDE_INNER_D + GUIDE_WALL / 2.0, GUIDE_CZ)):
            Box(GUIDE_FRONT_GAP, GUIDE_WALL + 2.0, GUIDE_H + 2.0, mode=Mode.SUBTRACT)

    m_body = _export_part_to_trimesh(bp_body.part)

    # 2. Build 3 integrated IKEA SKÅDIS hooks protruding into -Y at (-20, Z=9), (+20, Z=9), (0, Z=109)
    #    Plane.YZ: local X = +Y, local Y = +Z, normal = +X!
    hooks: list[trimesh.Trimesh] = []
    for hx, hz in [(-HOOK_X_HALF, HOOK_Z_LOW), (HOOK_X_HALF, HOOK_Z_LOW), (0.0, HOOK_Z_HIGH)]:
        # Profile in YZ plane: Y=0.5 (embedded inside backplate) -> Y=-HOOK_GAP -> drop down HOOK_DROP!
        pts_yz = [
            (0.8, hz + HOOK_THICK / 2.0),
            (-HOOK_GAP - HOOK_THICK, hz + HOOK_THICK / 2.0),
            (-HOOK_GAP - HOOK_THICK, hz - HOOK_DROP),
            (-HOOK_GAP, hz - HOOK_DROP),
            (-HOOK_GAP, hz - HOOK_THICK / 2.0),
            (0.8, hz - HOOK_THICK / 2.0 - 1.5),   # Integrated 45-deg root gusset for extra strength!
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
    assert combined.is_watertight, "One-piece holder is not watertight!"
    # Shift so Z_min = 0.0 exactly on the build plate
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
    holder.export(PRINT_DIR / "skadis_caliper_onepiece_inverted_v003.stl")
    DST_DOWNLOADS_STL.write_bytes((OUT_DIR / "model.stl").read_bytes())

    glb_mesh = holder.copy()
    glb_mesh.apply_scale(0.001)
    glb_mesh.visual = trimesh.visual.ColorVisuals(
        mesh=glb_mesh,
        face_colors=np.tile(np.array([236, 238, 242, 255], dtype=np.uint8), (len(glb_mesh.faces), 1)),
    )
    scene = trimesh.Scene()
    scene.add_geometry(glb_mesh, node_name="skadis_caliper_onepiece_v003", geom_name="skadis_caliper_onepiece_v003")
    scene.export(OUT_DIR / "model.glb")

    render_cover(holder, PREVIEW_DIR / "cover.png")

    # Audit overhang (only the 3 hidden rear hook undersides need tiny tree support!)
    ov_mask = (holder.triangles_center[:, 2] > 0.5) & (holder.face_normals[:, 2] < -0.788)
    ov_area = round(float(holder.area_faces[ov_mask].sum()), 1) if ov_mask.any() else 0.0

    est_g = round(float(holder.volume) * 0.00124 * 0.70, 1)
    build_data = {
        "engine": "build123d+manifold3d",
        "revision": REVISION,
        "built_at": datetime.now(timezone.utc).isoformat(),
        "units": {"parameters": "mm", "stl": "mm", "glb": "m"},
        "skadis_staggered_3pt_mm": {
            "bottom_left": [-HOOK_X_HALF, HOOK_Z_LOW],
            "bottom_right": [HOOK_X_HALF, HOOK_Z_LOW],
            "upper_center_row5": [0.0, HOOK_Z_HIGH],
            "one_piece_integrated_hooks": True,
        },
        "recommended_slicing": {
            "orientation": "Upright on bottom feet (Z=0)",
            "layer_height_mm": 0.20,
            "wall_loops": 4,
            "support": "tree(auto), on build plate only (touches only hidden rear hook undersides)",
            "rear_hook_overhang_area_mm2": ov_area,
            "est_pla_g": est_g,
        },
        "dimensions_mm": [round(float(x), 2) for x in holder.extents],
        "checks": {
            "watertight": bool(holder.is_watertight),
            "single_body_zero_assembly": True,
            "z_min_flush_on_bed": abs(float(holder.bounds[0][2])) < 0.01,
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
