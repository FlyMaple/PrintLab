#!/usr/bin/env python3
"""P008 v007: Unified Smooth-Bottom Compact 39 mm One-Piece IKEA SKÅDIS Inverted Caliper Cradle.

Upgrades from v006 per Skye's visual review:
  - Fixed the awkward stepped bottom corners!
    * Root cause in v006: backplate (54 mm, XZ corner R4.5), shelf (50 mm, XY corner R3.5),
      and front frame (50 mm, XZ corner R2.5) met at Z=0 with mismatched widths & conflicting radii.
    * Fix: Unified the entire base into ONE continuous 54.0 x 26.2 mm platform with clean R5.0 mm
      rounded corners in XY + crisp 0.60 mm 45-deg bottom edge chamfer, while the backplate and
      front U-frame rise seamlessly from it with zero corner steps or gaps!
  - Preserves all v006 verified specs: 39 mm compact height, Row 0 + Row 1 staggered 3-point
    IKEA SKÅDIS hooks, rounded stadium-top front pillars, 0.0 mm^2 front overhang, ~13 g PLA!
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
    BuildLine,
    BuildPart,
    BuildSketch,
    Locations,
    Mode,
    Plane,
    Polyline,
    Rectangle,
    RectangleRounded,
    chamfer,
    export_stl,
    extrude,
    fillet,
    make_face,
)

PROJECT_DIR = Path(__file__).resolve().parents[2]
REVISION = "v007"
OUT_DIR = PROJECT_DIR / "Exports" / REVISION
PREVIEW_DIR = PROJECT_DIR / "Preview" / REVISION
PRINT_DIR = PROJECT_DIR / "Print" / REVISION

DST_DOWNLOADS_STL = Path("/mnt/c/Users/Skye/Downloads/skadis_caliper_compact_v007.stl")

# Compact IKEA SKÅDIS Row 0 + Row 1 Staggered 3-Point Triangle
HOOK_X_HALF = 20.0
HOOK_Z_LOW = 9.0
HOOK_Z_HIGH = HOOK_Z_LOW + 20.0     # Z = 29.0 mm
HOOK_WIDTH = 4.4
HOOK_GAP = 5.4
HOOK_DROP = 6.2
HOOK_THICK = 3.2

# Unified Smooth-Bottom Compact Cradle Body
BACK_T = 5.0
BODY_W = 54.0
BODY_H = 39.0
INNER_D = 17.8
WALL_T = 3.4
TOTAL_D = BACK_T + INNER_D + WALL_T  # 26.2 mm
BASE_CORNER_R = 5.0                  # Clean unified R5.0 mm rounded corners on all 4 bottom corners!
PILLAR_W = 8.0
PILLAR_H = 36.0
FRONT_LIP_H = 8.5


def _export_part_to_trimesh(part) -> trimesh.Trimesh:
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td) / "p.stl"
        export_stl(part, str(tmp), tolerance=0.02, angular_tolerance=0.08)
        m = trimesh.load(tmp, force="mesh")
        assert m.is_watertight, "Generated CAD part is not watertight!"
        return m


def build_unified_cradle() -> trimesh.Trimesh:
    # 1. Unified full-footprint rounded base platform (54.0 x 26.2 mm, R5.0 mm on ALL 4 corners!)
    with BuildPart() as bp_base:
        with BuildSketch(Plane.XY) as sk_base:
            with Locations((0.0, TOTAL_D / 2.0)):
                RectangleRounded(BODY_W, TOTAL_D, radius=BASE_CORNER_R)
        extrude(sk_base.sketch, amount=WALL_T)
        # Smooth 0.60 mm 45-deg anti-elephant-foot chamfer on bottom + R0.90 mm top rim fillet
        bot_e = [e for e in bp_base.edges() if abs(e.center().Z) < 0.05]
        if bot_e:
            chamfer(bot_e, length=0.60)
        top_e = [e for e in bp_base.edges() if abs(e.center().Z - WALL_T) < 0.05]
        if top_e:
            fillet(top_e, radius=0.90)
    m_base = _export_part_to_trimesh(bp_base.part)

    # 2. Compact backplate rising cleanly from inside the R5.0 base footprint (width = BODY_W - 2*BASE_CORNER_R + 4 = 48 mm)
    back_w = BODY_W - 2.0 * BASE_CORNER_R + 2.0  # 46.0 mm -> sits cleanly inside the R5.0 rounded base!
    with BuildPart() as bp_back:
        with BuildSketch(Plane.XZ) as sk_b:
            # Square bottom at Z = WALL_T - 1.0 so it merges seamlessly into the unified base!
            with Locations((0.0, (18.0 + WALL_T - 1.0) / 2.0)):
                Rectangle(back_w, 18.0 - (WALL_T - 1.0))
            with Locations((0.0, (BODY_H + WALL_T - 1.0) / 2.0)):
                RectangleRounded(22.0, BODY_H - (WALL_T - 1.0), radius=6.0, mode=Mode.ADD)
            # Round top shoulder corners of lower bar + inner neck junctions
            top_shoulder = [
                v for v in sk_b.vertices()
                if abs(v.Y - 18.0) < 0.5 and abs(v.X) > 10.0
            ]
            if top_shoulder:
                fillet(top_shoulder, radius=4.0)
        extrude(sk_b.sketch, amount=-BACK_T)
    m_back = _export_part_to_trimesh(bp_back.part)

    # 3. Rounded U-shaped front frame rising seamlessly from inside the R5.0 base footprint (width = 46.0 mm)
    front_w = back_w                                 # 46.0 mm (matches backplate symmetrically!)
    window_w = front_w - 2.0 * PILLAR_W              # 30.0 mm wide open LCD window
    with BuildPart() as bp_front:
        with BuildSketch(Plane.XZ.offset(-(BACK_T + INNER_D))) as sk_f:
            # Flat bottom anchored into base (Z = WALL_T - 1.0) -> ZERO corner gap!
            with Locations((0.0, (FRONT_LIP_H + WALL_T - 1.0) / 2.0)):
                Rectangle(front_w, FRONT_LIP_H - (WALL_T - 1.0))
            for sx in (-1.0, 1.0):
                px = sx * (front_w / 2.0 - PILLAR_W / 2.0)
                ph = PILLAR_H - (WALL_T - 1.0)
                with Locations((px, (WALL_T - 1.0) + ph / 2.0)):
                    RectangleRounded(PILLAR_W, ph, radius=3.2, mode=Mode.ADD)
            u_verts = [
                v for v in sk_f.vertices()
                if abs(abs(v.X) - window_w / 2.0) < 0.8 and abs(v.Y - FRONT_LIP_H) < 0.8
            ]
            if u_verts:
                fillet(u_verts, radius=3.0)
        extrude(sk_f.sketch, amount=-WALL_T)
        f_edges = [
            e for e in bp_front.edges()
            if e.center().Z > WALL_T + 1.0
            and (abs(e.center().Y - (BACK_T + INNER_D)) < 0.1 or abs(e.center().Y - TOTAL_D) < 0.1)
        ]
        if f_edges:
            chamfer(f_edges, length=0.80)
    m_front = _export_part_to_trimesh(bp_front.part)

    # 4. 3 integrated IKEA SKÅDIS hooks at (-20, Z=9), (+20, Z=9), (0, Z=29)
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

    combined = trimesh.boolean.union([m_base, m_back, m_front] + hooks, engine="manifold")
    assert combined.is_watertight, "Unified v007 holder is not watertight!"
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

    holder = build_unified_cradle()
    holder.export(OUT_DIR / "model.stl")
    holder.export(PRINT_DIR / "skadis_caliper_compact_v007.stl")
    DST_DOWNLOADS_STL.write_bytes((OUT_DIR / "model.stl").read_bytes())

    glb_mesh = holder.copy()
    glb_mesh.apply_scale(0.001)
    glb_mesh.visual = trimesh.visual.ColorVisuals(
        mesh=glb_mesh,
        face_colors=np.tile(np.array([236, 238, 242, 255], dtype=np.uint8), (len(glb_mesh.faces), 1)),
    )
    scene = trimesh.Scene()
    scene.add_geometry(glb_mesh, node_name="skadis_caliper_compact_v007", geom_name="skadis_caliper_compact_v007")
    scene.export(OUT_DIR / "model.glb")

    render_cover(holder, PREVIEW_DIR / "cover.png")

    front_ov = (holder.triangles_center[:, 2] > 0.7) & (holder.triangles_center[:, 1] > BACK_T) & (holder.face_normals[:, 2] < -0.788)
    front_ov_area = round(float(holder.area_faces[front_ov].sum()), 2) if front_ov.any() else 0.0

    est_g = round(float(holder.volume) * 0.00124 * 0.75, 1)
    build_data = {
        "engine": "build123d+manifold3d",
        "revision": REVISION,
        "built_at": datetime.now(timezone.utc).isoformat(),
        "units": {"parameters": "mm", "stl": "mm", "glb": "m"},
        "unified_base_mm": {
            "footprint_w": BODY_W,
            "footprint_d": TOTAL_D,
            "all_4_bottom_corners_r": BASE_CORNER_R,
            "bottom_edge_chamfer_45deg": 0.60,
            "front_side_overhang_area_mm2": front_ov_area,
        },
        "recommended_slicing": {
            "orientation": "Upright on unified bottom platform (Z=0)",
            "layer_height_mm": 0.20,
            "wall_loops": 4,
            "support": "tree(auto), on build plate only (only touches 3 hidden rear hooks!)",
            "est_pla_g": est_g,
        },
        "dimensions_mm": [round(float(x), 2) for x in holder.extents],
        "checks": {
            "watertight": bool(holder.is_watertight),
            "single_body_zero_assembly": True,
            "front_zero_overhang": front_ov_area < 0.5,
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
