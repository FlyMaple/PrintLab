#!/usr/bin/env python3
"""P004 v001: Remove backplate from 16plus_zigzag_case.3mf -> Watertight Frameless Bumper Case.

Uses build123d (for exact rounded-rectangle cutter) + manifold3d via trimesh (for guaranteed
watertight boolean subtraction), preserving all outer zigzag bumper texture, side button slots,
front screen lip, and a clean ~1.85mm rear retaining lip so the iPhone 16 Plus stays locked in!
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
from build123d import BuildPart, BuildSketch, Plane, RectangleRounded, export_stl, extrude

PROJECT_DIR = Path(__file__).resolve().parents[2]
REVISION = "v001"
OUT_DIR = PROJECT_DIR / "Exports" / REVISION
PREVIEW_DIR = PROJECT_DIR / "Preview" / REVISION
PRINT_DIR = PROJECT_DIR / "Print" / REVISION

SRC_3MF = Path("/mnt/c/Users/Skye/Downloads/16plus_zigzag_case.3mf")
DST_DOWNLOADS_3MF = Path("/mnt/c/Users/Skye/Downloads/16plus_zigzag_bumper_only.3mf")

# Backplate cutout parameters (case inner cavity X=+-38.95, Y=+-80.3; backplate Z=-5.174..-3.674)
CUT_W = 74.2     # +-37.10 mm -> leaves 1.85 mm inward rear retaining lip on left & right!
CUT_H = 157.0    # +-78.50 mm -> leaves ~1.80 mm inward rear retaining lip on top & bottom!
CUT_R = 11.0     # Smooth rounded corners matching iPhone 16 Plus inner curve
CUT_Z_MIN = -10.0
CUT_Z_MAX = 10.0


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


def build_cutter_mesh() -> trimesh.Trimesh:
    with BuildPart() as bp:
        with BuildSketch(Plane.XY.offset(CUT_Z_MIN)) as sk:
            RectangleRounded(CUT_W, CUT_H, radius=CUT_R)
        extrude(sk.sketch, amount=CUT_Z_MAX - CUT_Z_MIN)
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td) / "cutter.stl"
        export_stl(bp.part, str(tmp), tolerance=0.02, angular_tolerance=0.08)
        return trimesh.load(tmp, force="mesh")


def render_cover(mesh: trimesh.Trimesh, out_png: Path) -> None:
    # Quick clean top-down orthographic silhouette render for PrintLab gallery cover
    W, H = 1200, 900
    img = Image.new("RGB", (W, H), (242, 244, 246))
    draw = ImageDraw.Draw(img)
    pts = mesh.vertices[:, :2]
    scale = 4.4
    ox, oy = W / 2.0, H / 2.0
    # Draw triangles projected onto XY (sorted by Z so top lip renders cleanly)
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

    cutter = build_cutter_mesh()
    bumper = trimesh.boolean.difference([orig_mesh, cutter], engine="manifold")
    assert bumper.is_watertight, "Resulting bumper mesh is not watertight!"
    assert bumper.volume > 0 and bumper.volume < orig_mesh.volume, "Boolean subtraction did not remove backplate!"

    # Verify center is 100% open (ZERO vertices inside |X|<30, |Y|<70, safely inside the R11 corner arcs)
    center_check = bumper.vertices[(np.abs(bumper.vertices[:, 0]) < 30.0) & (np.abs(bumper.vertices[:, 1]) < 70.0)]
    assert len(center_check) == 0, f"Unexpected vertices remaining in center cutout: {len(center_check)}"

    # Export Studio preview assets (GLB in meters, STL in mm, 3MF in mm)
    stl_path = OUT_DIR / "model.stl"
    bumper.export(stl_path)

    glb_mesh = bumper.copy()
    glb_mesh.apply_scale(0.001)  # mm -> m
    glb_mesh.visual = trimesh.visual.ColorVisuals(
        mesh=glb_mesh,
        face_colors=np.tile(np.array([58, 66, 76, 255], dtype=np.uint8), (len(glb_mesh.faces), 1)),
    )
    scene = trimesh.Scene()
    scene.add_geometry(glb_mesh, node_name="iphone16plus_bumper_only", geom_name="iphone16plus_bumper_only")
    glb_path = OUT_DIR / "model.glb"
    scene.export(glb_path)

    # Create modified 3MF preserving original Bambu Studio settings & 4 side buttons (replacing object_7.model)
    new_obj7_xml = mesh_to_3mf_object_xml(bumper, obj_id="11")
    plate_3mf = PRINT_DIR / "16plus_zigzag_bumper_only.3mf"
    export_3mf = OUT_DIR / "model.3mf"

    with zipfile.ZipFile(SRC_3MF, "r") as zin, zipfile.ZipFile(plate_3mf, "w", compression=zipfile.ZIP_DEFLATED) as zout:
        for item in zin.infolist():
            data = zin.read(item.filename)
            if item.filename == "3D/Objects/object_7.model":
                data = new_obj7_xml
            zout.writestr(item, data)

    # Copy to Exports/v001/model.3mf and Windows Downloads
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
        "original_volume_mm3": round(float(orig_mesh.volume), 1),
        "bumper_volume_mm3": round(float(bumper.volume), 1),
        "removed_backplate_mm3": round(float(orig_mesh.volume - bumper.volume), 1),
        "est_pla_g": round(float(bumper.volume) * 0.00124 * 0.70, 1),
        "cutout_mm": {"width": CUT_W, "height": CUT_H, "corner_radius": CUT_R, "rear_retaining_lip_mm": 1.85},
        "outputs": {
            "print_3mf": str(plate_3mf.relative_to(PROJECT_DIR)),
            "windows_downloads": str(DST_DOWNLOADS_3MF),
        },
        "checks": {
            "watertight": bool(bumper.is_watertight),
            "center_100pct_open": len(center_check) == 0,
            "positive_volume": bool(bumper.volume > 0),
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
