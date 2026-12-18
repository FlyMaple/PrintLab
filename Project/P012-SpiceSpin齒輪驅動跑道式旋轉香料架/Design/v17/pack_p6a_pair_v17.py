"""Pack 1x P6a shallow cup (16 mm, v16) + 1x P6a deep cup (35 mm, v17) onto 1 A1 plate.

Generates Exports/v17/SpiceSpin_v17_P6a_16mm_35mm_pair.3mf and
Preview/v17/p6a_16mm_35mm_pair_plate.png for side-by-side comparison printing.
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
import trimesh

THIS_DIR = Path(__file__).resolve().parent
PROJECT_DIR = THIS_DIR.parents[1]
REPO_ROOT = PROJECT_DIR.parents[1]
sys.path.insert(0, str(THIS_DIR))
from pack_p6a_only_v17 import (
    BED_SIZE,
    INVALID_NAME_CHARS,
    NS_BAMBU,
    NS_CORE,
    NS_PROD,
    SAFE_MAX,
    SAFE_MIN,
    build_project_settings,
)

BASE_TEMPLATE_3MF = REPO_ROOT / "Runtime" / "poc" / "111.3mf"
OUT_3MF = PROJECT_DIR / "Exports" / "v17" / "SpiceSpin_v17_P6a_16mm_35mm_pair.3mf"
OUT_PNG = PROJECT_DIR / "Preview" / "v17" / "p6a_16mm_35mm_pair_plate.png"
PLATE_NAME = "Plate 1 - P6a 16mm + 35mm Pair"

ITEMS = [
    {
        "oid": 1,
        "name": "P6a_shallow_16mm",
        "label": "16mm 淺杯",
        "stl": PROJECT_DIR / "Exports" / "v16" / "parts" / "P6a_gravity_cup.stl",
        "px": 90.0,
        "py": 128.0,
        "color": (212, 204, 186),
    },
    {
        "oid": 2,
        "name": "P6a_deep_35mm",
        "label": "35mm 深杯",
        "stl": PROJECT_DIR / "Exports" / "v17" / "parts" / "P6a_gravity_cup.stl",
        "px": 166.0,
        "py": 128.0,
        "color": (162, 189, 174),
    },
]


def load_centered(path: Path) -> tuple[trimesh.Trimesh, np.ndarray, float]:
    tm = trimesh.load(str(path), force="mesh")
    assert tm.is_watertight and int((tm.area_faces < 1e-8).sum()) == 0
    bmin, bmax = tm.bounds
    tm.vertices = tm.vertices - 0.5 * (bmin + bmax)
    dims = tm.bounds[1] - tm.bounds[0]
    return tm, dims, float(dims[2]) * 0.5


def render_thumb(loaded: list[dict], size: int) -> bytes:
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

    for it in loaded:
        tm = it["tm"]
        verts_xy = tm.vertices[:, :2] + np.array([it["px"], it["py"]])
        step = max(1, len(tm.faces) // 1600)
        for tri in tm.faces[::step]:
            draw.polygon([to_px(float(verts_xy[v, 0]), float(verts_xy[v, 1])) for v in tri], fill=(*it["color"], 240))
    buf = io.BytesIO()
    img.save(buf, format="PNG")
    return buf.getvalue()


def render_overview(loaded: list[dict], clearance_mm: float) -> None:
    sys.path.insert(0, str(PROJECT_DIR / "Design" / "v11"))
    import render_exploded_v11 as r11

    W, H = 960, 1080
    canvas = Image.new("RGB", (W, H), (245, 247, 250))
    draw = ImageDraw.Draw(canvas, "RGBA")
    f_title = r11.load_font(30)
    f_sub = r11.load_font(19)
    f_lbl = r11.load_font(20)

    draw.text((40, 26), "SpiceSpin v17 — P6a 淺高對比單盤（16 mm + 35 mm 各一）", fill=(24, 33, 47), font=f_title)
    draw.text((40, 70), f"免支撐｜無 Brim｜3 牆 / 10% Gyroid｜兩杯淨距 {clearance_mm:.1f} mm｜相容 v16 底座與 P6b", fill=(78, 92, 110), font=f_sub)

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

    for it in loaded:
        tm = it["tm"]
        px, py = it["px"], it["py"]
        verts_xy = tm.vertices[:, :2] + np.array([px, py])
        for tri in tm.faces:
            draw.polygon([p2px(float(verts_xy[v, 0]), float(verts_xy[v, 1])) for v in tri], fill=(*it["color"], 245))
        ox0, oy1 = p2px(px - 25.5, py - 25.5)
        ox1, oy0 = p2px(px + 25.5, py + 25.5)
        draw.ellipse([ox0, oy0, ox1, oy1], outline=(70, 82, 98, 220), width=2)
        cpx, cpy = p2px(px, py)
        tw, th = draw.textbbox((0, 0), it["label"], font=f_lbl)[2:]
        draw.text((cpx - tw / 2, cpy - th / 2 - 1), it["label"], fill=(24, 32, 42), font=f_lbl)

    draw.text((60, cy0 + csz + 24), f"Plate 1（256×256 mm Bambu A1）｜左：16 mm 淺杯（v16）｜右：35 mm 深杯（v17）", fill=(48, 60, 76), font=f_sub)
    canvas.save(str(OUT_PNG))


def main() -> None:
    loaded = []
    for spec in ITEMS:
        tm, dims, hz = load_centered(spec["stl"])
        x0, x1 = spec["px"] - dims[0] * 0.5, spec["px"] + dims[0] * 0.5
        y0, y1 = spec["py"] - dims[1] * 0.5, spec["py"] + dims[1] * 0.5
        assert SAFE_MIN <= x0 and x1 <= SAFE_MAX and SAFE_MIN <= y0 and y1 <= SAFE_MAX
        loaded.append({**spec, "tm": tm, "dims": dims, "half_z": hz})

    clearance_mm = (loaded[1]["px"] - loaded[0]["px"]) - 0.5 * (float(loaded[0]["dims"][0]) + float(loaded[1]["dims"][0]))
    assert clearance_mm >= 15.0
    render_overview(loaded, clearance_mm)

    with zipfile.ZipFile(BASE_TEMPLATE_3MF) as zb:
        base_ps = zb.read("Metadata/project_settings.config")
        base_si = zb.read("Metadata/slice_info.config")

    model_lines = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        f'<model unit="millimeter" xml:lang="en-US" xmlns="{NS_CORE}" xmlns:BambuStudio="{NS_BAMBU}" xmlns:p="{NS_PROD}" requiredextensions="p">',
        ' <metadata name="Application">BambuStudio-02.09.02.62</metadata>',
        ' <metadata name="BambuStudio:3mfVersion">1</metadata>',
        ' <metadata name="Title">SpiceSpin v17 P6a 16mm and 35mm Pair</metadata>',
        ' <resources>',
    ]
    ms_lines = ['<?xml version="1.0" encoding="UTF-8"?>', '<config>']
    build_lines = [f' <build p:UUID="{uuid.uuid5(uuid.NAMESPACE_DNS, "spicespin-v17-pair-build")}">']
    plate_lines = [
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
    cut_lines = ['<?xml version="1.0" encoding="utf-8"?>', '<objects>']

    for idx, it in enumerate(loaded):
        oid = it["oid"]
        tm = it["tm"]
        u_obj = str(uuid.uuid5(uuid.NAMESPACE_DNS, f"spicespin-v17-pair-obj-{oid}"))
        u_part = str(uuid.uuid5(uuid.NAMESPACE_DNS, f"spicespin-v17-pair-part-{oid}"))
        u_item = str(uuid.uuid5(uuid.NAMESPACE_DNS, f"spicespin-v17-pair-item-{oid}"))
        model_lines.extend([f'  <object id="{oid}" p:UUID="{u_obj}" type="model">', '   <mesh>', '    <vertices>'])
        for vx, vy, vz in tm.vertices:
            model_lines.append(f'     <vertex x="{vx:.6f}" y="{vy:.6f}" z="{vz:.6f}"/>')
        model_lines.extend(['    </vertices>', '    <triangles>'])
        for f0, f1, f2 in tm.faces:
            model_lines.append(f'     <triangle v1="{int(f0)}" v2="{int(f1)}" v3="{int(f2)}"/>')
        model_lines.extend(['    </triangles>', '   </mesh>', '  </object>'])

        fcount = len(tm.faces)
        ms_lines.extend([
            f'  <object id="{oid}">',
            f'    <metadata key="name" value="{it["name"]}"/>',
            '    <metadata key="extruder" value="1"/>',
            '    <metadata key="enable_support" value="0"/>',
            '    <metadata key="brim_type" value="no_brim"/>',
            '    <metadata key="brim_width" value="0"/>',
            '    <metadata key="wall_loops" value="3"/>',
            '    <metadata key="sparse_infill_density" value="10%"/>',
            f'    <metadata face_count="{fcount}"/>',
            f'    <part id="1" subtype="normal_part" uuid="{u_part}">',
            f'      <metadata key="name" value="{it["name"]}"/>',
            '      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>',
            f'      <mesh_stat face_count="{fcount}" edges_fixed="0" degenerate_facets="0" facets_removed="0" facets_reversed="0" backwards_edges="0"/>',
            '    </part>',
            '  </object>',
        ])
        build_lines.append(
            f'  <item objectid="{oid}" p:UUID="{u_item}" transform="1 0 0 0 1 0 0 0 1 {it["px"]:.6f} {it["py"]:.6f} {it["half_z"]:.6f}" printable="1"/>'
        )
        plate_lines.extend([
            '    <model_instance>',
            f'      <metadata key="object_id" value="{oid}"/>',
            '      <metadata key="instance_id" value="0"/>',
            f'      <metadata key="identify_id" value="{100 + idx}"/>',
            '    </model_instance>',
        ])
        assemble_lines.append(
            f'   <assemble_item object_id="{oid}" instance_id="0" transform="1 0 0 0 1 0 0 0 1 {it["px"] - 128.0:.6f} {it["py"] - 128.0:.6f} {it["half_z"]:.6f}" offset="0 0 0" />'
        )
        cut_lines.extend([f' <object id="{oid}">', '  <cut_id id="0" check_sum="1" connectors_cnt="0"/>', ' </object>'])

    model_lines.extend([' </resources>', *build_lines, ' </build>', '</model>'])
    ms_lines.extend([*plate_lines, '  </plate>', *assemble_lines, '  </assemble>', '</config>'])
    cut_lines.append('</objects>')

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

    with zipfile.ZipFile(OUT_3MF, "w", compression=zipfile.ZIP_DEFLATED) as zo:
        zo.writestr("[Content_Types].xml", content_types.encode("utf-8"))
        zo.writestr("_rels/.rels", root_rels.encode("utf-8"))
        zo.writestr("3D/3dmodel.model", "\n".join(model_lines).encode("utf-8"))
        zo.writestr("Metadata/project_settings.config", build_project_settings(base_ps))
        zo.writestr("Metadata/model_settings.config", "\n".join(ms_lines).encode("utf-8"))
        zo.writestr("Metadata/slice_info.config", base_si)
        zo.writestr("Metadata/cut_information.xml", "\n".join(cut_lines).encode("utf-8"))
        zo.writestr("Metadata/filament_sequence.json", b'{"plate_1":{"nozzle_sequence":[],"optimal_assignment":[],"sequence":[]}}')
        zo.writestr("Metadata/plate_1.png", render_thumb(loaded, 512))
        zo.writestr("Metadata/plate_1_small.png", render_thumb(loaded, 128))

    # Round-trip verify 2 distinct embedded meshes, 0 invalid chars, no gcode
    with zipfile.ZipFile(OUT_3MF) as z:
        assert not any(n.endswith(".gcode") for n in z.namelist())
        mxml = ET.fromstring(z.read("3D/3dmodel.model"))
        objs = mxml.findall(f"./{{{NS_CORE}}}resources/{{{NS_CORE}}}object")
        assert len(objs) == 2
        vcounts = [len(o.findall(f"./{{{NS_CORE}}}mesh/{{{NS_CORE}}}vertices/{{{NS_CORE}}}vertex")) for o in objs]
        assert vcounts == [len(loaded[0]["tm"].vertices), len(loaded[1]["tm"].vertices)]
        z_spans = [
            round(
                max(float(v.get("z")) for v in o.findall(f"./{{{NS_CORE}}}mesh/{{{NS_CORE}}}vertices/{{{NS_CORE}}}vertex"))
                - min(float(v.get("z")) for v in o.findall(f"./{{{NS_CORE}}}mesh/{{{NS_CORE}}}vertices/{{{NS_CORE}}}vertex")),
                2,
            )
            for o in objs
        ]
        assert z_spans == [16.0, 35.0], f"Unexpected Z heights: {z_spans}"
        assert len(mxml.findall(f".//{{{NS_CORE}}}item")) == 2
        msxml = ET.fromstring(z.read("Metadata/model_settings.config"))
        pname = next(m.get("value") for m in msxml.findall("./plate/metadata") if m.get("key") == "plater_name")
        assert pname and not (INVALID_NAME_CHARS & set(pname))

    print("PACK_P6A_PAIR_OK", json.dumps({
        "archive": str(OUT_3MF),
        "size_kb": round(OUT_3MF.stat().st_size / 1024.0, 1),
        "items": 2,
        "clearance_mm": round(clearance_mm, 2),
        "vcounts": vcounts,
    }, ensure_ascii=False))


if __name__ == "__main__":
    main()
