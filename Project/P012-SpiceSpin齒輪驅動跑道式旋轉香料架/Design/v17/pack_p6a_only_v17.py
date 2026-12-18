"""Pack 8x P6a Deep Cup (35 mm) for SpiceSpin Flat-8 v17 into a single-plate Bambu Studio 3MF.

Generates Exports/v17/SpiceSpin_v17_P6a_8cups_only.3mf targeting Bambu Lab A1
(0.4 nozzle / Textured PEI Plate / 256x256 mm) so Skye can reprint ONLY the
8 upgraded deep cups without reprinting any of the v16 base/frame/chain parts.
"""
from __future__ import annotations

import io
import json
import sys
import uuid
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from scipy.spatial.distance import cdist
import trimesh

THIS_DIR = Path(__file__).resolve().parent
PROJECT_DIR = THIS_DIR.parents[1]
REPO_ROOT = PROJECT_DIR.parents[1]
P6A_STL = PROJECT_DIR / "Exports" / "v17" / "parts" / "P6a_gravity_cup.stl"
EXPORT_DIR = PROJECT_DIR / "Exports" / "v17"
PREVIEW_DIR = PROJECT_DIR / "Preview" / "v17"
BASE_TEMPLATE_3MF = REPO_ROOT / "Runtime" / "poc" / "111.3mf"
OUT_3MF = EXPORT_DIR / "SpiceSpin_v17_P6a_8cups_only.3mf"
OUT_PLATE_PNG = PREVIEW_DIR / "p6a_8cups_plate.png"

BED_SIZE = 256.0
SAFE_MIN = 10.0
SAFE_MAX = 246.0
MIN_CLEARANCE_MM = 15.0
INVALID_NAME_CHARS = set('<>:/\\|?*"')
PLATE_NAME = "Plate 1 - P6a Deep Cup 35mm x8"
OBJ_NAME = "P6a_gravity_cup_35mm"

NS_CORE = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
NS_PROD = "http://schemas.microsoft.com/3dmanufacturing/production/2015/06"
NS_BAMBU = "http://schemas.bambulab.com/package/2021"

CUP_CENTERS = [
    (53.0, 53.0),
    (128.0, 53.0),
    (203.0, 53.0),
    (53.0, 128.0),
    (203.0, 128.0),
    (53.0, 203.0),
    (128.0, 203.0),
    (203.0, 203.0),
]


def load_p6a_centered() -> tuple[trimesh.Trimesh, np.ndarray, float]:
    """Load, validate, and center P6a_gravity_cup.stl around (0, 0, 0)."""
    tm = trimesh.load(str(P6A_STL), force="mesh")
    assert tm.is_watertight, f"P6a STL 非水密: {P6A_STL}"
    assert int((tm.area_faces < 1e-8).sum()) == 0, "P6a STL 含零面積面"
    bmin, bmax = tm.bounds
    tm.vertices = tm.vertices - 0.5 * (bmin + bmax)
    dims = tm.bounds[1] - tm.bounds[0]
    pts_sample, _ = trimesh.sample.sample_surface_even(tm, 2000)
    xy_pts = np.vstack([tm.vertices[:, :2], pts_sample[:, :2]])
    return tm, xy_pts, float(dims[2]) * 0.5


def verify_layout(dims: np.ndarray, xy_pts: np.ndarray) -> dict:
    """Verify all 8 cups stay strictly inside 10..246 mm with >= 15 mm clearance."""
    hx = float(dims[0]) * 0.5
    hy = float(dims[1]) * 0.5
    min_wall = float("inf")
    placed = []
    for px, py in CUP_CENTERS:
        x0, x1 = px - hx, px + hx
        y0, y1 = py - hy, py + hy
        assert x0 >= SAFE_MIN and x1 <= SAFE_MAX, f"({px},{py}) X 超出 {SAFE_MIN}..{SAFE_MAX}"
        assert y0 >= SAFE_MIN and y1 <= SAFE_MAX, f"({px},{py}) Y 超出 {SAFE_MIN}..{SAFE_MAX}"
        min_wall = min(min_wall, x0 - SAFE_MIN, SAFE_MAX - x1, y0 - SAFE_MIN, SAFE_MAX - y1)
        placed.append(xy_pts + np.array([px, py]))

    min_pair = float("inf")
    for i in range(len(placed)):
        for j in range(i + 1, len(placed)):
            d = float(cdist(placed[i], placed[j]).min())
            min_pair = min(min_pair, d)
            assert d >= MIN_CLEARANCE_MM, f"Cup {i} vs {j} 間距 {d:.2f} mm < {MIN_CLEARANCE_MM}"
    return {"count": len(CUP_CENTERS), "min_guardrail_margin_mm": round(min_wall, 2), "min_pairwise_clearance_mm": round(min_pair, 2)}


def render_thumb(tm: trimesh.Trimesh, size: int) -> bytes:
    """Render top-down RGBA PNG thumbnail for Metadata/plate_1.png."""
    img = Image.new("RGBA", (size, size), (242, 245, 249, 255))
    draw = ImageDraw.Draw(img, "RGBA")
    pad = int(size * 0.06)
    scale = (size - 2 * pad) / BED_SIZE

    def to_px(xmm: float, ymm: float) -> tuple[float, float]:
        return (pad + xmm * scale, size - pad - ymm * scale)

    draw.rectangle([pad, pad, size - pad, size - pad], fill=(255, 255, 255, 255), outline=(140, 152, 168, 255), width=max(1, size // 200))
    gx0, gy1 = to_px(SAFE_MIN, SAFE_MIN)
    gx1, gy0 = to_px(SAFE_MAX, SAFE_MAX)
    draw.rectangle([gx0, gy0, gx1, gy1], outline=(205, 214, 226, 255), width=max(1, size // 256))

    step = max(1, len(tm.faces) // 1600)
    for px, py in CUP_CENTERS:
        verts_xy = tm.vertices[:, :2] + np.array([px, py])
        for tri in tm.faces[::step]:
            draw.polygon([to_px(float(verts_xy[v, 0]), float(verts_xy[v, 1])) for v in tri], fill=(222, 214, 198, 240))
    buf = io.BytesIO()
    img.save(buf, format="PNG")
    return buf.getvalue()


def render_overview_png(tm: trimesh.Trimesh, metrics: dict) -> None:
    """Render high-res single-plate overview to Preview/v17/p6a_8cups_plate.png."""
    sys.path.insert(0, str(PROJECT_DIR / "Design" / "v11"))
    import render_exploded_v11 as r11

    W, H = 960, 1080
    canvas = Image.new("RGB", (W, H), (245, 247, 250))
    draw = ImageDraw.Draw(canvas, "RGBA")
    f_title = r11.load_font(30)
    f_sub = r11.load_font(19)
    f_lbl = r11.load_font(18)

    draw.text((40, 26), "SpiceSpin Flat-8 v17 — P6a 35 mm 深杯單盤重印（8 個）", fill=(24, 33, 47), font=f_title)
    draw.text(
        (40, 70),
        f"免支撐｜無 Brim｜3 牆 / 10% Gyroid｜相容已印好 v16 底座／P6b｜件距 {metrics['min_pairwise_clearance_mm']:.1f} mm",
        fill=(78, 92, 110),
        font=f_sub,
    )

    cx0, cy0, csz = 60, 124, 840
    draw.rounded_rectangle([cx0, cy0, cx0 + csz, cy0 + csz], radius=16, fill=(255, 255, 255), outline=(210, 218, 228), width=2)
    bpad = 50
    scale = (csz - 2 * bpad) / BED_SIZE

    def p2px(xmm: float, ymm: float) -> tuple[float, float]:
        return (cx0 + bpad + xmm * scale, cy0 + csz - bpad - ymm * scale)

    draw.rectangle([cx0 + bpad, cy0 + bpad, cx0 + csz - bpad, cy0 + csz - bpad], fill=(248, 250, 252), outline=(120, 132, 148), width=2)
    gx0, gy1 = p2px(SAFE_MIN, SAFE_MIN)
    gx1, gy0 = p2px(SAFE_MAX, SAFE_MAX)
    draw.rectangle([gx0, gy0, gx1, gy1], outline=(192, 204, 218), width=2)

    for idx, (px, py) in enumerate(CUP_CENTERS):
        verts_xy = tm.vertices[:, :2] + np.array([px, py])
        for tri in tm.faces:
            draw.polygon([p2px(float(verts_xy[v, 0]), float(verts_xy[v, 1])) for v in tri], fill=(222, 214, 198, 245))
        ox0, oy1 = p2px(px - 25.5, py - 25.5)
        ox1, oy0 = p2px(px + 25.5, py + 25.5)
        draw.ellipse([ox0, oy0, ox1, oy1], outline=(80, 90, 102, 220), width=2)
        cpx, cpy = p2px(px, py)
        txt = f"P6a #{idx + 1}"
        tw, th = draw.textbbox((0, 0), txt, font=f_lbl)[2:]
        draw.text((cpx - tw / 2, cpy - th / 2 - 1), txt, fill=(24, 32, 42), font=f_lbl)

    draw.text(
        (60, cy0 + csz + 24),
        f"Plate 1（256×256 mm Bambu A1）｜8 件深杯（Ø51 × 高 35 mm）｜最小邊界餘裕 {metrics['min_guardrail_margin_mm']:.1f} mm｜最小杯距 {metrics['min_pairwise_clearance_mm']:.1f} mm",
        fill=(48, 60, 76),
        font=f_sub,
    )
    canvas.save(str(OUT_PLATE_PNG))


def build_project_settings(base_bytes: bytes) -> bytes:
    """Apply A1 0.4 nozzle / 0.20mm Standard / 0-support / no-brim / T2 PLA bridging."""
    ps = json.loads(base_bytes.decode("utf-8"))
    n_fil = max(1, len(ps.get("filament_settings_id", [])))
    ps["printer_model"] = "Bambu Lab A1"
    ps["printer_settings_id"] = "Bambu Lab A1 0.4 nozzle"
    ps["print_settings_id"] = "0.20mm Standard @BBL A1"
    ps["curr_bed_type"] = "Textured PEI Plate"
    ps["printable_area"] = ["0x0", "256x0", "256x256", "0x256"]
    ps["enable_support"] = "0"
    ps["support_type"] = "tree(auto)"
    ps["brim_type"] = "no_brim"
    ps["brim_width"] = "4"
    ps["brim_object_gap"] = "0.1"
    ps["layer_height"] = "0.2"
    ps["wall_loops"] = "3"
    ps["sparse_infill_density"] = "10%"
    ps["sparse_infill_pattern"] = "gyroid"
    ps["bridge_flow"] = "0.85"
    ps["bridge_speed"] = ["30"]
    ps["thick_bridges"] = "0"
    ps["enable_overhang_bridge_fan"] = ["1"] * n_fil
    ps["overhang_fan_speed"] = ["100"] * n_fil
    return json.dumps(ps, indent=4, ensure_ascii=False).encode("utf-8")


def pack_3mf() -> dict:
    tm, xy_pts, half_z = load_p6a_centered()
    dims = tm.bounds[1] - tm.bounds[0]
    metrics = verify_layout(dims, xy_pts)
    render_overview_png(tm, metrics)

    with zipfile.ZipFile(BASE_TEMPLATE_3MF) as zb:
        base_ps = zb.read("Metadata/project_settings.config")
        base_si = zb.read("Metadata/slice_info.config")

    u_obj = str(uuid.uuid5(uuid.NAMESPACE_DNS, "spicespin-v17-p6a-obj"))
    u_part = str(uuid.uuid5(uuid.NAMESPACE_DNS, "spicespin-v17-p6a-part"))
    u_build = str(uuid.uuid5(uuid.NAMESPACE_DNS, "spicespin-v17-p6a-build"))

    model_lines = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        f'<model unit="millimeter" xml:lang="en-US" xmlns="{NS_CORE}" xmlns:BambuStudio="{NS_BAMBU}" xmlns:p="{NS_PROD}" requiredextensions="p">',
        ' <metadata name="Application">BambuStudio-02.09.02.62</metadata>',
        ' <metadata name="BambuStudio:3mfVersion">1</metadata>',
        ' <metadata name="Title">SpiceSpin v17 P6a Deep Cup x8</metadata>',
        ' <resources>',
        f'  <object id="1" p:UUID="{u_obj}" type="model">',
        '   <mesh>',
        '    <vertices>',
    ]
    for vx, vy, vz in tm.vertices:
        model_lines.append(f'     <vertex x="{vx:.6f}" y="{vy:.6f}" z="{vz:.6f}"/>')
    model_lines.extend(['    </vertices>', '    <triangles>'])
    for f0, f1, f2 in tm.faces:
        model_lines.append(f'     <triangle v1="{int(f0)}" v2="{int(f1)}" v3="{int(f2)}"/>')
    model_lines.extend([
        '    </triangles>',
        '   </mesh>',
        '  </object>',
        ' </resources>',
        f' <build p:UUID="{u_build}">',
    ])

    fcount = len(tm.faces)
    ms_lines = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<config>',
        '  <object id="1">',
        f'    <metadata key="name" value="{OBJ_NAME}"/>',
        '    <metadata key="extruder" value="1"/>',
        '    <metadata key="enable_support" value="0"/>',
        '    <metadata key="brim_type" value="no_brim"/>',
        '    <metadata key="brim_width" value="0"/>',
        '    <metadata key="wall_loops" value="3"/>',
        '    <metadata key="sparse_infill_density" value="10%"/>',
        f'    <metadata face_count="{fcount}"/>',
        f'    <part id="1" subtype="normal_part" uuid="{u_part}">',
        f'      <metadata key="name" value="{OBJ_NAME}"/>',
        '      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>',
        f'      <mesh_stat face_count="{fcount}" edges_fixed="0" degenerate_facets="0" facets_removed="0" facets_reversed="0" backwards_edges="0"/>',
        '    </part>',
        '  </object>',
        '  <plate>',
        '    <metadata key="plater_id" value="1"/>',
        f'    <metadata key="plater_name" value="{PLATE_NAME}"/>',
        '    <metadata key="locked" value="false"/>',
        '    <metadata key="filament_map_mode" value="Auto For Flush"/>',
        '    <metadata key="thumbnail_file" value="Metadata/plate_1.png"/>',
        '    <metadata key="thumbnail_no_light_file" value="Metadata/plate_1.png"/>',
        '    <metadata key="top_file" value="Metadata/plate_1.png"/>',
        '    <metadata key="pick_file" value="Metadata/plate_1_small.png"/>',
    ]
    assemble_lines = ['  <assemble>']
    for iid, (px, py) in enumerate(CUP_CENTERS):
        ident = 100 + iid
        u_it = str(uuid.uuid5(uuid.NAMESPACE_DNS, f"spicespin-v17-p6a-item-{iid}"))
        model_lines.append(
            f'  <item objectid="1" p:UUID="{u_it}" transform="1 0 0 0 1 0 0 0 1 {px:.6f} {py:.6f} {half_z:.6f}" printable="1"/>'
        )
        ms_lines.extend([
            '    <model_instance>',
            '      <metadata key="object_id" value="1"/>',
            f'      <metadata key="instance_id" value="{iid}"/>',
            f'      <metadata key="identify_id" value="{ident}"/>',
            '    </model_instance>',
        ])
        assemble_lines.append(
            f'   <assemble_item object_id="1" instance_id="{iid}" transform="1 0 0 0 1 0 0 0 1 {px - 128.0:.6f} {py - 128.0:.6f} {half_z:.6f}" offset="0 0 0" />'
        )

    assemble_lines.append('  </assemble>')
    ms_lines.extend(['  </plate>', *assemble_lines, '</config>'])
    model_lines.extend([' </build>', '</model>'])

    root_rels = "\n".join([
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">',
        ' <Relationship Target="/3D/3dmodel.model" Id="rel-1" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>',
        ' <Relationship Target="/Metadata/plate_1.png" Id="rel-2" Type="http://schemas.openxmlformats.org/package/2006/relationships/metadata/thumbnail"/>',
        ' <Relationship Target="/Metadata/plate_1.png" Id="rel-4" Type="http://schemas.bambulab.com/package/2021/cover-thumbnail-middle"/>',
        ' <Relationship Target="/Metadata/plate_1_small.png" Id="rel-5" Type="http://schemas.bambulab.com/package/2021/cover-thumbnail-small"/>',
        '</Relationships>',
    ])
    content_types = "\n".join([
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">',
        ' <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>',
        ' <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>',
        ' <Default Extension="png" ContentType="image/png"/>',
        ' <Default Extension="config" ContentType="text/plain"/>',
        ' <Default Extension="json" ContentType="application/json"/>',
        ' <Default Extension="xml" ContentType="application/xml"/>',
        '</Types>',
    ])
    cut_xml = '<?xml version="1.0" encoding="utf-8"?>\n<objects>\n <object id="1">\n  <cut_id id="0" check_sum="1" connectors_cnt="0"/>\n </object>\n</objects>'

    with zipfile.ZipFile(OUT_3MF, "w", compression=zipfile.ZIP_DEFLATED) as zo:
        zo.writestr("[Content_Types].xml", content_types.encode("utf-8"))
        zo.writestr("_rels/.rels", root_rels.encode("utf-8"))
        zo.writestr("3D/3dmodel.model", "\n".join(model_lines).encode("utf-8"))
        zo.writestr("Metadata/project_settings.config", build_project_settings(base_ps))
        zo.writestr("Metadata/model_settings.config", "\n".join(ms_lines).encode("utf-8"))
        zo.writestr("Metadata/slice_info.config", base_si)
        zo.writestr("Metadata/cut_information.xml", cut_xml.encode("utf-8"))
        zo.writestr("Metadata/filament_sequence.json", b'{"plate_1":{"nozzle_sequence":[],"optimal_assignment":[],"sequence":[]}}')
        zo.writestr("Metadata/plate_1.png", render_thumb(tm, 512))
        zo.writestr("Metadata/plate_1_small.png", render_thumb(tm, 128))

    # Round-trip assertions
    with zipfile.ZipFile(OUT_3MF) as z:
        names = set(z.namelist())
        assert not any(n.endswith(".gcode") for n in names)
        ps = json.loads(z.read("Metadata/project_settings.config"))
        assert ps["enable_support"] == "0" and ps["brim_type"] == "no_brim"
        mxml = ET.fromstring(z.read("3D/3dmodel.model"))
        items = mxml.findall(f".//{{{NS_CORE}}}item")
        assert len(items) == 8
        msxml = ET.fromstring(z.read("Metadata/model_settings.config"))
        assert len(msxml.findall("./plate")) == 1
        pname = next(m.get("value") for m in msxml.findall("./plate/metadata") if m.get("key") == "plater_name")
        assert pname and not (INVALID_NAME_CHARS & set(pname))

    return {"archive": str(OUT_3MF), "size_kb": round(OUT_3MF.stat().st_size / 1024.0, 1), **metrics}


def main() -> None:
    report = pack_3mf()
    print("PACK_P6A_V17_OK", json.dumps(report, ensure_ascii=False))


if __name__ == "__main__":
    main()
