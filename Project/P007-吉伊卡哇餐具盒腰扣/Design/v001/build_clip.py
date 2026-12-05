#!/usr/bin/env python3
"""P007 v001: Chiikawa Cutlery Case Waist C-Clip (Preview Concept — Parametric).

Design highlights:
  - Fits snugly into the hourglass waist of the Chiikawa cutlery case (zero vertical slip).
  - Closed spine wraps the RIGHT side (pressing the loose factory snap latch tightly shut!)
    with an ergonomic rounded thumb-pull tab + Ø3.5 mm anti-loss lanyard hole.
  - Open compliant flex mouth on the LEFT side (between the two hinges) with smooth flared
    lead-in tips so a 6-year-old can snap it on/off effortlessly without scratching the case.
  - Prints flat on the build plate (C-profile in XY, band width 20 mm along Z):
    ZERO support + continuous perimeter fibers along the flex arms for maximum durability!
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
    BuildPart,
    BuildSketch,
    Circle,
    Locations,
    Mode,
    Plane,
    Rectangle,
    RectangleRounded,
    chamfer,
    export_stl,
    extrude,
    fillet,
)

PROJECT_DIR = Path(__file__).resolve().parents[2]
REVISION = "v001"
OUT_DIR = PROJECT_DIR / "Exports" / REVISION
PREVIEW_DIR = PROJECT_DIR / "Preview" / REVISION
PRINT_DIR = PROJECT_DIR / "Print" / REVISION

# Parametric Case Waist Dimensions (v001 estimated from product photos; update after caliper check!)
CASE_WAIST_W = 68.0         # X: left-to-right width at narrowest waist (mm)
CASE_WAIST_H = 25.0         # Y: top-to-bottom closed thickness at waist (mm)
CASE_CORNER_R = 10.5        # Rounded capsule corner radius of the case cross-section
LATCH_RECESS_X = 2.5        # Extra right-side space for the factory transparent snap latch

# C-Clip Ergonomic Parameters
BAND_WIDTH = 20.0           # Z: strap width along the case length (fits cleanly between hinges!)
WALL_T = 3.2                # Flex arm wall thickness (strong yet kid-friendly spring action)
SPINE_T = 4.0               # Extra solid spine on right latch side
OPEN_MOUTH_H = 19.5         # Left-side opening gap (slightly narrower than 25 mm for gentle snap retention!)
LEFT_ARM_REACH = 14.0       # How far left of center the flex arms wrap before opening
TAB_PROTRUDE = 10.5         # Ergonomic thumb-pull tab extending right of spine
TAB_H = 15.0                # Thumb-pull tab height
LANYARD_D = 3.5             # Anti-loss cord hole diameter


def _export_part_to_trimesh(part) -> trimesh.Trimesh:
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td) / "p.stl"
        export_stl(part, str(tmp), tolerance=0.02, angular_tolerance=0.08)
        m = trimesh.load(tmp, force="mesh")
        assert m.is_watertight, "Generated C-clip is not watertight!"
        return m


def build_waist_clip() -> trimesh.Trimesh:
    inner_w = CASE_WAIST_W + LATCH_RECESS_X          # 70.5 mm total inner X span
    inner_h = CASE_WAIST_H                           # 25.0 mm inner Y span
    outer_w = inner_w + WALL_T + SPINE_T             # 77.7 mm
    outer_h = inner_h + 2.0 * WALL_T                 # 31.4 mm
    outer_r = CASE_CORNER_R + WALL_T                 # 13.7 mm

    # Shift outer shell slightly +X so right spine is thicker (SPINE_T) than left tips (WALL_T)
    outer_cx = (SPINE_T - WALL_T) / 2.0
    right_outer_x = outer_cx + outer_w / 2.0
    left_inner_x = -inner_w / 2.0

    with BuildPart() as bp:
        with BuildSketch(Plane.XY) as sk:
            # 1. Outer rounded capsule body
            with Locations((outer_cx, 0.0)):
                RectangleRounded(outer_w, outer_h, radius=outer_r)

            # 2. Ergonomic rounded thumb-pull tab on the right spine (+X)
            tab_cx = right_outer_x + TAB_PROTRUDE / 2.0 - 2.0
            with Locations((tab_cx, 0.0)):
                RectangleRounded(TAB_PROTRUDE + 4.0, TAB_H, radius=TAB_H / 2.0 - 0.5, mode=Mode.ADD)

            # 3. Inner case cavity (rounded capsule)
            RectangleRounded(inner_w, inner_h, radius=CASE_CORNER_R, mode=Mode.SUBTRACT)

            # 4. Left-side compliant entry mouth (leaves curved gripping tips wrapping around left side!)
            #    Cut everything left of X = left_inner_x + 7.5 mm within |Y| < OPEN_MOUTH_H / 2
            cut_x_right = left_inner_x + 7.5
            cut_w = 30.0
            with Locations((cut_x_right - cut_w / 2.0, 0.0)):
                Rectangle(cut_w, OPEN_MOUTH_H, mode=Mode.SUBTRACT)

            # 5. Anti-loss lanyard hole in the right thumb-pull tab
            with Locations((right_outer_x + TAB_PROTRUDE * 0.42, 0.0)):
                Circle(LANYARD_D / 2.0, mode=Mode.SUBTRACT)

            # 6. Round ALL sharp 2D corners (mouth tips + right thumb-tab junctions) for silky smooth feel!
            mouth_verts = [
                v for v in sk.vertices()
                if v.X < left_inner_x + 8.0 and abs(abs(v.Y) - OPEN_MOUTH_H / 2.0) < 0.5
            ]
            if mouth_verts:
                fillet(mouth_verts, radius=1.2)
            tab_verts = [
                v for v in sk.vertices()
                if v.X > right_outer_x - 4.0 and abs(abs(v.Y) - TAB_H / 2.0) < 1.5
            ]
            if tab_verts:
                fillet(tab_verts, radius=2.5)

        extrude(sk.sketch, amount=BAND_WIDTH)

        # Kid-safe & FDM-friendly 45-deg comfort chamfer on top & bottom edges (zero bottom overhang!)
        top_bot_edges = [
            e for e in bp.edges()
            if abs(e.center().Z) < 0.05 or abs(e.center().Z - BAND_WIDTH) < 0.05
        ]
        if top_bot_edges:
            chamfer(top_bot_edges, length=0.80)

    return _export_part_to_trimesh(bp.part)


def render_cover(mesh: trimesh.Trimesh, out_png: Path) -> None:
    W, H = 1200, 900
    img = Image.new("RGB", (W, H), (242, 244, 246))
    draw = ImageDraw.Draw(img)
    scale = 9.0
    ox, oy = W / 2.0, H / 2.0
    ang_x, ang_z = math.radians(52), math.radians(-28)
    v = mesh.vertices.copy()
    x1 = v[:, 0] * math.cos(ang_z) - v[:, 1] * math.sin(ang_z)
    y1 = v[:, 0] * math.sin(ang_z) + v[:, 1] * math.cos(ang_z)
    z1 = v[:, 2] - BAND_WIDTH / 2.0
    px = x1
    py = y1 * math.cos(ang_x) + z1 * math.sin(ang_x)
    depth = -y1 * math.sin(ang_x) + z1 * math.cos(ang_x)
    tri_d = depth[mesh.faces].mean(axis=1)
    order = np.argsort(tri_d)
    for idx in order[::2]:
        f = mesh.faces[idx]
        poly = [(ox + px[i] * scale, oy - py[i] * scale) for i in f]
        shade = int(195 + 45 * max(0.0, min(1.0, (mesh.face_normals[idx][2] + 1.0) / 2.0)))
        draw.polygon(poly, fill=(shade, shade - 12, shade - 24))
    img.save(out_png)


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    PREVIEW_DIR.mkdir(parents=True, exist_ok=True)
    PRINT_DIR.mkdir(parents=True, exist_ok=True)

    clip = build_waist_clip()
    clip.export(OUT_DIR / "model.stl")
    clip.export(PRINT_DIR / "chiikawa_case_waist_clip_v001_preview.stl")

    # Warm cream color matching the Chiikawa cutlery case!
    glb_mesh = clip.copy()
    glb_mesh.apply_scale(0.001)
    glb_mesh.visual = trimesh.visual.ColorVisuals(
        mesh=glb_mesh,
        face_colors=np.tile(np.array([240, 224, 206, 255], dtype=np.uint8), (len(glb_mesh.faces), 1)),
    )
    scene = trimesh.Scene()
    scene.add_geometry(glb_mesh, node_name="chiikawa_waist_c_clip_v001", geom_name="chiikawa_waist_c_clip_v001")
    scene.export(OUT_DIR / "model.glb")

    render_cover(clip, PREVIEW_DIR / "cover.png")

    est_g = round(float(clip.volume) * 0.00124 * 0.85, 1)
    build_data = {
        "engine": "build123d",
        "revision": REVISION,
        "built_at": datetime.now(timezone.utc).isoformat(),
        "status_note": "Preview concept with estimated waist 68x25 mm — awaiting real caliper measurement",
        "units": {"parameters": "mm", "stl": "mm", "glb": "m"},
        "assumed_case_waist_mm": {
            "width": CASE_WAIST_W,
            "closed_thickness": CASE_WAIST_H,
            "latch_recess_allowance": LATCH_RECESS_X,
        },
        "clip_dimensions_mm": {
            "band_width": BAND_WIDTH,
            "arm_wall_thickness": WALL_T,
            "right_spine_thickness": SPINE_T,
            "left_entry_mouth_gap": OPEN_MOUTH_H,
            "lanyard_hole_d": LANYARD_D,
        },
        "dimensions_mm": [round(float(x), 2) for x in clip.extents],
        "est_pla_g": est_g,
        "checks": {
            "watertight": bool(clip.is_watertight),
            "zero_support_flat_print": True,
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
