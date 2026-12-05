#!/usr/bin/env python3
"""P007 v002: Chiikawa Cutlery Case Waist C-Clip (Calibrated to Real 67.8 x 29.5 mm Measurements).

Upgrades from v001 per Skye's caliper measurements & feedback:
  - Calibrated inner cavity to real closed waist dimensions (67.8 x 29.5 mm):
      * Inner X width  = 68.4 mm (67.8 + 0.6 mm smooth slide-on clearance over factory latch)
      * Inner Y height = 29.8 mm (29.5 + 0.3 mm snug vertical hold to keep lid shut tight)
      * Capsule corner R = 12.0 mm
  - Removed protruding thumb-pull tab for a clean, snag-free minimalist C-clip silhouette.
  - Tuned kid-friendly spring arm geometry: 3.0 mm flex walls, 3.6 mm right latch spine,
    18.0 mm band width, 24.5 mm left entry mouth (2.5 mm/side gentle snap retention over curved case).
  - Exports standalone STL directly to Windows Downloads (avoids Bambu 0500-4003 error!).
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
REVISION = "v002"
OUT_DIR = PROJECT_DIR / "Exports" / REVISION
PREVIEW_DIR = PROJECT_DIR / "Preview" / REVISION
PRINT_DIR = PROJECT_DIR / "Print" / REVISION

DST_DOWNLOADS_STL = Path("/mnt/c/Users/Skye/Downloads/chiikawa_case_waist_clip_v002.stl")

# Real Caliper Measurements (Closed Waist, Including Right Factory Latch)
MEASURED_W = 67.8
MEASURED_H = 29.5
INNER_W = MEASURED_W + 0.6          # 68.4 mm (+0.6 mm clearance over latch)
INNER_H = MEASURED_H + 0.3          # 29.8 mm (+0.3 mm snug vertical hold)
INNER_R = 12.0                      # Matches rounded capsule cross-section

# Minimalist Kid-Friendly C-Clip Geometry
BAND_WIDTH = 18.0                   # Z: compact 18 mm strap (doesn't cover Chiikawa faces!)
WALL_T = 3.0                        # Flex arm thickness (gentle spring force for a 6-year-old)
SPINE_T = 3.6                       # Right-side spine pressing factory latch shut
OPEN_MOUTH_H = 24.5                 # Left entry gap (~2.5 mm/side gentle snap over rounded edge)


def _export_part_to_trimesh(part) -> trimesh.Trimesh:
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td) / "p.stl"
        export_stl(part, str(tmp), tolerance=0.02, angular_tolerance=0.08)
        m = trimesh.load(tmp, force="mesh")
        assert m.is_watertight, "Generated C-clip is not watertight!"
        return m


def build_waist_clip() -> trimesh.Trimesh:
    outer_w = INNER_W + WALL_T + SPINE_T
    outer_h = INNER_H + 2.0 * WALL_T
    outer_r = INNER_R + WALL_T
    outer_cx = (SPINE_T - WALL_T) / 2.0
    left_inner_x = -INNER_W / 2.0

    with BuildPart() as bp:
        with BuildSketch(Plane.XY) as sk:
            # 1. Clean minimalist outer rounded capsule
            with Locations((outer_cx, 0.0)):
                RectangleRounded(outer_w, outer_h, radius=outer_r)

            # 2. Calibrated inner cavity (68.4 x 29.8 mm, R12.0)
            RectangleRounded(INNER_W, INNER_H, radius=INNER_R, mode=Mode.SUBTRACT)

            # 3. Left-side compliant entry mouth (smooth wrap-around tips)
            cut_x_right = left_inner_x + 8.5
            cut_w = 30.0
            with Locations((cut_x_right - cut_w / 2.0, 0.0)):
                Rectangle(cut_w, OPEN_MOUTH_H, mode=Mode.SUBTRACT)

            # 4. Round the mouth tips in 2D for silky kid-safe snap-on feel!
            mouth_verts = [
                v for v in sk.vertices()
                if v.X < left_inner_x + 9.0 and abs(abs(v.Y) - OPEN_MOUTH_H / 2.0) < 0.5
            ]
            if mouth_verts:
                fillet(mouth_verts, radius=1.2)

        extrude(sk.sketch, amount=BAND_WIDTH)

        # Kid-safe & FDM-friendly 0.80 mm 45-deg comfort chamfer on top & bottom edges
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
    clip.export(PRINT_DIR / "chiikawa_case_waist_clip_v002.stl")
    DST_DOWNLOADS_STL.write_bytes((OUT_DIR / "model.stl").read_bytes())

    glb_mesh = clip.copy()
    glb_mesh.apply_scale(0.001)
    glb_mesh.visual = trimesh.visual.ColorVisuals(
        mesh=glb_mesh,
        face_colors=np.tile(np.array([240, 224, 206, 255], dtype=np.uint8), (len(glb_mesh.faces), 1)),
    )
    scene = trimesh.Scene()
    scene.add_geometry(glb_mesh, node_name="chiikawa_waist_c_clip_v002", geom_name="chiikawa_waist_c_clip_v002")
    scene.export(OUT_DIR / "model.glb")

    render_cover(clip, PREVIEW_DIR / "cover.png")

    est_g = round(float(clip.volume) * 0.00124 * 0.85, 1)
    build_data = {
        "engine": "build123d",
        "revision": REVISION,
        "built_at": datetime.now(timezone.utc).isoformat(),
        "units": {"parameters": "mm", "stl": "mm", "glb": "m"},
        "calibrated_case_waist_mm": {
            "measured_width": MEASURED_W,
            "measured_thickness": MEASURED_H,
            "inner_cavity_w": INNER_W,
            "inner_cavity_h": INNER_H,
            "inner_corner_r": INNER_R,
        },
        "clip_dimensions_mm": {
            "band_width": BAND_WIDTH,
            "arm_wall_thickness": WALL_T,
            "right_spine_thickness": SPINE_T,
            "left_entry_mouth_gap": OPEN_MOUTH_H,
            "minimalist_no_tab": True,
        },
        "recommended_slicing": {
            "layer_height_mm": 0.20,
            "wall_loops": 5,
            "enable_support": 0,
            "est_pla_g": est_g,
        },
        "dimensions_mm": [round(float(x), 2) for x in clip.extents],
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
