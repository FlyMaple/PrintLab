#!/usr/bin/env python3
"""P004 v002: Comfort-Chamfered Backplate Cutout (Zero Sharp / Scratchy Edges!).

Upgrades from v001:
  - Replaces the sharp 90-deg straight prism cutter with a multi-section lofted double-bevel
    cutter across the 1.50 mm backplate (Z = -5.174 .. -3.674 mm):
      1. Outer finger-touch edge (Z = -5.174 mm): 0.75 mm 45-deg comfort bevel (eliminates
         both the 90-deg cut edge AND any first-layer bed elephant's foot!).
      2. Inner phone-glass edge (Z = -3.674 mm): 0.55 mm 45-deg smooth lead-in bevel (protects
         the iPhone 16 Plus glass back during snap-in/out).
      3. 100% support-free 45-deg overhangs, guaranteed watertight via manifold3d!
"""
from __future__ import annotations

import json
import tempfile
import zipfile
import xml.etree.ElementTree as ET
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import trimesh
from PIL import Image, ImageDraw
from build123d import BuildPart, BuildSketch, Plane, RectangleRounded, export_stl, loft

PROJECT_DIR = Path(__file__).resolve().parents[2]
REVISION = "v002"
OUT_DIR = PROJECT_DIR / "Exports" / REVISION
PREVIEW_DIR = PROJECT_DIR / "Preview" / REVISION
PRINT_DIR = PROJECT_DIR / "Print" / REVISION

SRC_3MF = Path("/mnt/c/Users/Skye/Downloads/16plus_zigzag_case.3mf")
DST_DOWNLOADS_3MF = Path("/mnt/c/Users/Skye/Downloads/16plus_zigzag_bumper_only.3mf")

# Backplate sits strictly at Z in [-5.174, -3.674] (1.500 mm thick)
Z_BOT = -5.174
Z_TOP = -3.674
WAIST_W = 74.2    # +-37.10 mm -> 1.85 mm inward lip at waist
WAIST_H = 157.0   # +-78.50 mm
WAIST_R = 11.0
BEVEL_OUT = 0.75  # 0.75 mm 45-deg comfort bevel on finger-facing back edge (Z_BOT)
BEVEL_IN = 0.55   # 0.55 mm 45-deg smooth lead-in bevel on glass-facing inner edge (Z_TOP)


def load_object_mesh(zf: zipfile.ZipFile, member: str) -> trimesh.Trimesh:
    root = ET.fromstring(zf.read(member))
    ns = {"m": "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"}
    verts = np.array(
        [(float(v.attrib["x"]), float(v.attrib["y"]), float(v.attrib["z"])) for v in root.findall(".//m:vertex", ns)],
        dtype=np.float64,
    )
    tris = np.array(
        [(int(t.attrib["v1"]), int(t.attrib["v2"]), int(t.attrib["v3"])) for t in root.findall(".//m:triangle", ns)],
        dtype=np.int64,
    )
    return trimesh.Trimesh(vertices=verts, faces=tris, process=True)


def mesh_to_3mf_object_xml(mesh: trimesh.Trimesh, obj_id: str = "11") -> bytes:
    lines = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06">',
        ' <resources>',
        f'  <object id="{obj_id}" type="model">',
        '   <mesh>',
        '    <vertices>',
    ]
    for x, y, z in mesh.vertices:
        lines.append(f'     <vertex x="{x:.6f}" y="{y:.6f}" z="{z:.6f}"/>')
    lines.append('    </vertices>')
    lines.append('    <triangles>')
    for a, b, c in mesh.faces:
        lines.append(f'     <triangle v1="{int(a)}" v2="{int(b)}" v3="{int(c)}"/>')
    lines.extend([
        '    </triangles>',
        '   </mesh>',
        '  </object>',
        ' </resources>',
        ' <build/>',
        '</model>',
    ])
    return ("\n".join(lines) + "\n").encode("utf-8")


def _make_frustum(z0: float, w0: float, h0: float, r0: float, z1: float, w1: float, h1: float, r1: float) -> trimesh.Trimesh:
    with BuildPart() as bp:
        with BuildSketch(Plane.XY.offset(z0)) as sk0:
            RectangleRounded(w0, h0, radius=r0)
        with BuildSketch(Plane.XY.offset(z1)) as sk1:
            RectangleRounded(w1, h1, radius=r1)
        loft([sk0.sketch, sk1.sketch], ruled=True)
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td) / "f.stl"
        export_stl(bp.part, str(tmp), tolerance=0.02, angular_tolerance=0.08)
        return trimesh.load(tmp, force="mesh")


def build_double_bevel_cutter_mesh() -> trimesh.Trimesh:
    """Build exact 45-deg double-bevel cutter as union of 3 clean 2-section frustums."""
    pad = 0.6
    # 1. Bottom 45-deg finger-comfort bevel (from below Z_BOT up to Z_BOT + BEVEL_OUT)
    f_bot = _make_frustum(
        Z_BOT - pad, WAIST_W + 2 * (BEVEL_OUT + pad), WAIST_H + 2 * (BEVEL_OUT + pad), WAIST_R + BEVEL_OUT + pad,
        Z_BOT + BEVEL_OUT, WAIST_W, WAIST_H, WAIST_R,
    )
    # 2. Middle straight waist (with 0.05mm overlap into both frustums for clean boolean union)
    f_mid = _make_frustum(
        Z_BOT + BEVEL_OUT - 0.05, WAIST_W, WAIST_H, WAIST_R,
        Z_TOP - BEVEL_IN + 0.05, WAIST_W, WAIST_H, WAIST_R,
    )
    # 3. Top 45-deg glass-protection bevel (from Z_TOP - BEVEL_IN up past Z_TOP)
    f_top = _make_frustum(
        Z_TOP - BEVEL_IN, WAIST_W, WAIST_H, WAIST_R,
        Z_TOP + pad, WAIST_W + 2 * (BEVEL_IN + pad), WAIST_H + 2 * (BEVEL_IN + pad), WAIST_R + BEVEL_IN + pad,
    )
    return trimesh.boolean.union([f_bot, f_mid, f_top], engine="manifold")


def render_cover(mesh: trimesh.Trimesh, out_png: Path) -> None:
    W, H = 1200, 900
    img = Image.new("RGB", (W, H), (242, 244, 246))
    draw = ImageDraw.Draw(img)
    scale = 4.4
    ox, oy = W / 2.0, H / 2.0
    tri_z = mesh.vertices[mesh.faces][:, :, 2].mean(axis=1)
    order = np.argsort(tri_z)
    for idx in order[::2]:
        tri = mesh.vertices[mesh.faces[idx]]
        poly = [(ox + p[0] * scale, oy - p[1] * scale) for p in tri]
        shade = int(55 + 45 * ((tri[:, 2].mean() + 5.2) / 10.4))
        draw.polygon(poly, fill=(shade, shade + 6, shade + 14))
    img.save(out_png)


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    PREVIEW_DIR.mkdir(parents=True, exist_ok=True)
    PRINT_DIR.mkdir(parents=True, exist_ok=True)

    with zipfile.ZipFile(SRC_3MF, "r") as zin:
        orig_mesh = load_object_mesh(zin, "3D/Objects/object_7.model")

    cutter = build_double_bevel_cutter_mesh()
    bumper = trimesh.boolean.difference([orig_mesh, cutter], engine="manifold")
    assert bumper.is_watertight, "Resulting beveled bumper mesh is not watertight!"
    assert bumper.volume > 0 and bumper.volume < orig_mesh.volume

    center_check = bumper.vertices[(np.abs(bumper.vertices[:, 0]) < 30.0) & (np.abs(bumper.vertices[:, 1]) < 70.0)]
    assert len(center_check) == 0, f"Unexpected vertices in center: {len(center_check)}"

    # Verify outer finger-touch edge (Z ~ -5.174) is actually beveled outward vs waist!
    # Include Y up to +-70 so we catch the endpoints of the straight side edge (Y = +-67.5).
    bot_band = bumper.vertices[(bumper.vertices[:, 2] < Z_BOT + 0.05) & (np.abs(bumper.vertices[:, 1]) < 68.0) & (bumper.vertices[:, 0] > 35.0)]
    waist_band = bumper.vertices[(np.abs(bumper.vertices[:, 2] - (Z_BOT + BEVEL_OUT)) < 0.08) & (np.abs(bumper.vertices[:, 1]) < 68.0) & (bumper.vertices[:, 0] > 35.0)]
    bot_inner_x = float(bot_band[:, 0].min())
    waist_inner_x = float(waist_band[:, 0].min())
    measured_bevel = round(bot_inner_x - waist_inner_x, 3)
    assert measured_bevel >= 0.65, f"Expected >=0.65mm outer comfort bevel, got {measured_bevel}"

    stl_path = OUT_DIR / "model.stl"
    bumper.export(stl_path)

    glb_mesh = bumper.copy()
    glb_mesh.apply_scale(0.001)
    glb_mesh.visual = trimesh.visual.ColorVisuals(
        mesh=glb_mesh,
        face_colors=np.tile(np.array([58, 66, 76, 255], dtype=np.uint8), (len(glb_mesh.faces), 1)),
    )
    scene = trimesh.Scene()
    scene.add_geometry(glb_mesh, node_name="iphone16plus_bumper_v002", geom_name="iphone16plus_bumper_v002")
    glb_path = OUT_DIR / "model.glb"
    scene.export(glb_path)

    new_obj7_xml = mesh_to_3mf_object_xml(bumper, obj_id="11")
    plate_3mf = PRINT_DIR / "16plus_zigzag_bumper_only.3mf"
    export_3mf = OUT_DIR / "model.3mf"

    with zipfile.ZipFile(SRC_3MF, "r") as zin, zipfile.ZipFile(plate_3mf, "w", compression=zipfile.ZIP_DEFLATED) as zout:
        for item in zin.infolist():
            data = zin.read(item.filename)
            if item.filename == "3D/Objects/object_7.model":
                data = new_obj7_xml
            zout.writestr(item, data)

    export_3mf.write_bytes(plate_3mf.read_bytes())
    DST_DOWNLOADS_3MF.write_bytes(plate_3mf.read_bytes())

    render_cover(bumper, PREVIEW_DIR / "cover.png")

    ext = [round(float(x), 3) for x in bumper.extents]
    build_data = {
        "engine": "trimesh+manifold3d",
        "revision": REVISION,
        "built_at": datetime.now(timezone.utc).isoformat(),
        "units": {"parameters": "mm", "stl": "mm", "3mf": "mm", "glb": "m"},
        "dimensions_mm": ext,
        "bumper_volume_mm3": round(float(bumper.volume), 1),
        "est_pla_g": round(float(bumper.volume) * 0.00124 * 0.70, 1),
        "comfort_bevels_mm": {
            "outer_finger_edge_45deg": BEVEL_OUT,
            "inner_phone_glass_edge_45deg": BEVEL_IN,
            "verified_measured_outer_bevel_mm": measured_bevel,
        },
        "checks": {
            "watertight": bool(bumper.is_watertight),
            "center_100pct_open": len(center_check) == 0,
            "outer_comfort_bevel_verified": measured_bevel >= 0.65,
        },
        "verified": True,
    }
    (OUT_DIR / "build.json").write_text(json.dumps(build_data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    (PREVIEW_DIR / "dimensions.json").write_text(
        json.dumps({"dimensions_mm": ext, "checks": build_data["checks"]}, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(build_data, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
