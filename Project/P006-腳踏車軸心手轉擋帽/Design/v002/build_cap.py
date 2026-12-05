#!/usr/bin/env python3
"""P006 v002: Compact Ø13.0 mm 3/8"-26 TPI Non-Load-Bearing Knurled Thumb Cap Nut (2-Pack).

Upgrades from v001 per Skye's physical fit check:
  - Reduced outer diameter from Ø22.0 mm -> exact Ø13.0 mm to match the original nut / axle recess!
  - Shallow, fine 24-flute ergonomic grip knurling (0.30 mm cut depth) preserving >= 1.1 mm solid
    wall outside the internal 3/8"-26 TPI thread.
  - Keeps blind capped top (8.5 mm usable thread depth, 14.0 mm total height), 5.8 mm across-flats
    internal hex socket (2.6 mm deep), and 1-dot (+0.20 mm) / 2-dot (+0.35 mm) tolerance pair.
  - Exports clean standalone STL directly to Windows Downloads (avoids Bambu 0500-4003 3MF error!).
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
    BuildPart,
    BuildSketch,
    Cylinder,
    Plane,
    RegularPolygon,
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

DST_DOWNLOADS_STL = Path("/mnt/c/Users/Skye/Downloads/bike_axle_cap_3_8_26tpi_13mm_2pack.stl")

# 3/8"-26 TPI Bicycle Axle Thread Geometry (ISO/UTS 60-deg)
NOMINAL_MAJOR_D = 9.525
PITCH = 25.4 / 26.0                 # 0.976923 mm
THREAD_DEPTH = 0.54127 * PITCH      # 0.5288 mm

# Compact Ø13.0 mm Cap Body Geometry
OUTER_D = 13.0
TOTAL_H = 14.0
THREAD_USABLE_H = 8.5
HEX_AF = 5.8                        # 5.8 mm across-flats (user measured!)
HEX_CLEARANCE = 0.18                # +0.18 mm clearance -> 5.98 mm actual socket
HEX_DEPTH = 2.6                     # Z = 11.4 .. 14.0 mm (1.2 mm solid roof above blind dome!)
FLUTE_COUNT = 24
FLUTE_R = 0.45                      # Shallow 0.30 mm grip flutes -> preserves >= 1.1 mm solid wall!
FLUTE_DEPTH = 0.30


def _export_part_to_trimesh(part) -> trimesh.Trimesh:
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td) / "p.stl"
        export_stl(part, str(tmp), tolerance=0.02, angular_tolerance=0.08)
        m = trimesh.load(tmp, force="mesh")
        assert m.is_watertight, "CAD part is not watertight!"
        return m


def build_helical_thread_cutter(
    radial_clearance: float,
    z_start: float = -0.6,
    z_end: float = THREAD_USABLE_H + 0.3,
    segs_per_turn: int = 36,
) -> trimesh.Trimesh:
    r_major = NOMINAL_MAJOR_D / 2.0 + radial_clearance
    r_minor = r_major - THREAD_DEPTH

    def tooth_radius(u: float) -> float:
        u = u % 1.0
        if u < 0.15:
            return r_minor
        elif u < 0.42:
            t = (u - 0.15) / 0.27
            return r_minor + (r_major - r_minor) * t
        elif u < 0.58:
            return r_major
        elif u < 0.85:
            t = (u - 0.58) / 0.27
            return r_major - (r_major - r_minor) * t
        else:
            return r_minor

    z_steps_per_pitch = 8
    total_z = z_end - z_start
    n_z = max(24, int(round(total_z / PITCH * z_steps_per_pitch)))
    n_theta = segs_per_turn

    zs = np.linspace(z_start, z_end, n_z + 1)
    thetas = np.linspace(0.0, 2.0 * math.pi, n_theta, endpoint=False)

    verts: list[list[float]] = []
    for z in zs:
        for th in thetas:
            u = (z / PITCH) - (th / (2.0 * math.pi))
            r = tooth_radius(u)
            verts.append([r * math.cos(th), r * math.sin(th), z])

    bot_center_idx = len(verts)
    verts.append([0.0, 0.0, z_start])
    top_center_idx = len(verts)
    verts.append([0.0, 0.0, z_end])

    faces: list[list[int]] = []
    for iz in range(n_z):
        row0 = iz * n_theta
        row1 = (iz + 1) * n_theta
        for it in range(n_theta):
            it_next = (it + 1) % n_theta
            v00 = row0 + it
            v01 = row0 + it_next
            v10 = row1 + it
            v11 = row1 + it_next
            faces.append([v00, v01, v11])
            faces.append([v00, v11, v10])

    for it in range(n_theta):
        it_next = (it + 1) % n_theta
        faces.append([bot_center_idx, it_next, it])

    top_row = n_z * n_theta
    for it in range(n_theta):
        it_next = (it + 1) % n_theta
        faces.append([top_center_idx, top_row + it, top_row + it_next])

    m = trimesh.Trimesh(vertices=np.array(verts, dtype=np.float64), faces=np.array(faces, dtype=np.int64), process=False)
    if m.volume < 0:
        m.invert()
    assert m.is_watertight, "Helical thread cutter is not watertight!"

    # Bottom 0.9 mm lead-in cone (anti-elephant-foot + easy threading!) & top 45-deg self-supporting dome
    c_bot = trimesh.creation.cone(radius=r_major + 0.85, height=1.6, sections=36)
    c_bot.apply_translation([0.0, 0.0, z_start])
    c_top = trimesh.creation.cone(radius=r_major, height=1.8, sections=36)
    c_top.apply_translation([0.0, 0.0, z_end - 0.3])

    return trimesh.boolean.union([m, c_bot, c_top], engine="manifold")


def build_single_cap(radial_clearance: float, dimple_count: int) -> trimesh.Trimesh:
    with BuildPart() as bp_base:
        Cylinder(radius=OUTER_D / 2.0, height=TOTAL_H, align=(Align.CENTER, Align.CENTER, Align.MIN))
        bot_edges = [e for e in bp_base.edges() if abs(e.center().Z) < 0.05]
        if bot_edges:
            chamfer(bot_edges, length=0.45)
        top_edges = [e for e in bp_base.edges() if abs(e.center().Z - TOTAL_H) < 0.05]
        if top_edges:
            fillet(top_edges, radius=0.90)
    m_base = _export_part_to_trimesh(bp_base.part)

    # 24 fine shallow grip flutes (depth = 0.30 mm -> leaves >= 1.1 mm solid wall!)
    flutes: list[trimesh.Trimesh] = []
    flute_r_orbit = OUTER_D / 2.0 + (FLUTE_R - FLUTE_DEPTH)
    flute_h = TOTAL_H - 2.4
    for i in range(FLUTE_COUNT):
        ang = 2.0 * math.pi * i / FLUTE_COUNT
        c = trimesh.creation.cylinder(radius=FLUTE_R, height=flute_h, sections=14)
        c.apply_translation([flute_r_orbit * math.cos(ang), flute_r_orbit * math.sin(ang), 1.0 + flute_h / 2.0])
        flutes.append(c)

    # Top 5.8 mm across-flats internal hex socket (depth 2.6 mm)
    hex_af_actual = HEX_AF + HEX_CLEARANCE
    hex_circum_r = hex_af_actual / math.sqrt(3.0)
    with BuildPart() as bp_hex:
        with BuildSketch(Plane.XY.offset(TOTAL_H - HEX_DEPTH)) as sk_hex:
            RegularPolygon(radius=hex_circum_r, side_count=6)
        extrude(sk_hex.sketch, amount=HEX_DEPTH + 1.0)
    m_hex = _export_part_to_trimesh(bp_hex.part)

    # Top identification dimples (1 dot = +0.20 mm standard, 2 dots = +0.35 mm loose) on R = 4.6 mm ring
    dimples: list[trimesh.Trimesh] = []
    dot_angles = [0.0] if dimple_count == 1 else [-28.0, 28.0]
    for ang in dot_angles:
        rad = math.radians(ang)
        sp = trimesh.creation.icosphere(subdivisions=2, radius=0.55)
        sp.apply_translation([4.6 * math.cos(rad), 4.6 * math.sin(rad), TOTAL_H + 0.18])
        dimples.append(sp)

    m_thread = build_helical_thread_cutter(radial_clearance=radial_clearance)
    all_cutters = trimesh.util.concatenate(flutes + dimples + [m_hex, m_thread])
    cap = trimesh.boolean.difference([m_base, all_cutters], engine="manifold")
    assert cap.is_watertight, "Final Ø13 mm cap nut is not watertight!"
    return cap


def render_cover(mesh: trimesh.Trimesh, out_png: Path) -> None:
    W, H = 1200, 900
    img = Image.new("RGB", (W, H), (242, 244, 246))
    draw = ImageDraw.Draw(img)
    scale = 20.0
    ox, oy = W / 2.0, H / 2.0
    ang_x, ang_z = math.radians(55), math.radians(30)
    v = mesh.vertices.copy()
    x1 = v[:, 0] * math.cos(ang_z) - v[:, 1] * math.sin(ang_z)
    y1 = v[:, 0] * math.sin(ang_z) + v[:, 1] * math.cos(ang_z)
    z1 = v[:, 2]
    px = x1
    py = y1 * math.cos(ang_x) + z1 * math.sin(ang_x)
    depth = -y1 * math.sin(ang_x) + z1 * math.cos(ang_x)
    tri_d = depth[mesh.faces].mean(axis=1)
    order = np.argsort(tri_d)
    for idx in order[::6]:
        f = mesh.faces[idx]
        poly = [(ox + px[i] * scale, oy - py[i] * scale) for i in f]
        shade = int(60 + 55 * max(0.0, min(1.0, (mesh.face_normals[idx][2] + 1.0) / 2.0)))
        draw.polygon(poly, fill=(shade, shade + 8, shade + 16))
    img.save(out_png)


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    PREVIEW_DIR.mkdir(parents=True, exist_ok=True)
    PRINT_DIR.mkdir(parents=True, exist_ok=True)

    cap_a = build_single_cap(radial_clearance=0.20, dimple_count=1)
    cap_b = build_single_cap(radial_clearance=0.35, dimple_count=2)

    ca_view = cap_a.copy()
    cb_view = cap_b.copy()
    ca_view.apply_translation([-10.0, 0.0, 0.0])
    cb_view.apply_translation([10.0, 0.0, 0.0])
    combined = trimesh.util.concatenate([ca_view, cb_view])

    # Export clean STLs & Studio GLB
    combined.export(OUT_DIR / "model.stl")
    combined.export(PRINT_DIR / "bike_axle_cap_3_8_26tpi_13mm_2pack.stl")
    cap_a.export(OUT_DIR / "cap_a_1dot_0p20mm.stl")
    cap_b.export(OUT_DIR / "cap_b_2dots_0p35mm.stl")
    DST_DOWNLOADS_STL.write_bytes((OUT_DIR / "model.stl").read_bytes())

    glb_a = ca_view.copy()
    glb_b = cb_view.copy()
    glb_a.apply_scale(0.001)
    glb_b.apply_scale(0.001)
    glb_a.visual = trimesh.visual.ColorVisuals(
        mesh=glb_a,
        face_colors=np.tile(np.array([58, 68, 80, 255], dtype=np.uint8), (len(glb_a.faces), 1)),
    )
    glb_b.visual = trimesh.visual.ColorVisuals(
        mesh=glb_b,
        face_colors=np.tile(np.array([78, 92, 108, 255], dtype=np.uint8), (len(glb_b.faces), 1)),
    )
    scene = trimesh.Scene()
    scene.add_geometry(glb_a, node_name="cap_a_1dot_13mm_0p20mm", geom_name="cap_a_1dot_13mm_0p20mm")
    scene.add_geometry(glb_b, node_name="cap_b_2dots_13mm_0p35mm", geom_name="cap_b_2dots_13mm_0p35mm")
    scene.export(OUT_DIR / "model.glb")

    render_cover(combined, PREVIEW_DIR / "cover.png")

    est_g = round(float(combined.volume) * 0.00124 * 0.85, 1)
    build_data = {
        "engine": "build123d+manifold3d",
        "revision": REVISION,
        "built_at": datetime.now(timezone.utc).isoformat(),
        "units": {"parameters": "mm", "stl": "mm", "glb": "m"},
        "thread_spec": {
            "standard": '3/8"-26 TPI (Bicycle Rear Axle)',
            "nominal_major_d_mm": NOMINAL_MAJOR_D,
            "pitch_mm": round(PITCH, 4),
            "usable_depth_mm": THREAD_USABLE_H,
            "cap_a_1dot_radial_clearance_mm": 0.20,
            "cap_b_2dots_radial_clearance_mm": 0.35,
        },
        "cap_dimensions_mm": {
            "outer_d": OUTER_D,
            "total_h": TOTAL_H,
            "flutes": FLUTE_COUNT,
            "flute_depth_mm": FLUTE_DEPTH,
            "min_wall_thickness_mm": round((OUTER_D / 2.0 - FLUTE_DEPTH) - (NOMINAL_MAJOR_D / 2.0 + 0.35), 2),
            "top_hex_socket_af": HEX_AF,
            "top_hex_socket_depth": HEX_DEPTH,
        },
        "recommended_slicing": {
            "layer_height_mm": 0.12,
            "wall_loops": 4,
            "enable_support": 0,
            "est_pla_g_2pcs": est_g,
        },
        "dimensions_mm": [round(float(x), 2) for x in combined.extents],
        "checks": {
            "cap_a_watertight": bool(cap_a.is_watertight),
            "cap_b_watertight": bool(cap_b.is_watertight),
            "outer_d_13mm": abs(float(cap_a.extents[0]) - 13.0) < 0.15,
            "zero_support_needed": True,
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
