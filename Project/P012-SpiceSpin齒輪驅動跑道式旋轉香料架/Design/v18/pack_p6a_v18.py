"""Pack P6a v18 (25 mm) 3MF plate: 16mm + 25mm 1-each comparison."""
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
sys.path.insert(0, str(PROJECT_DIR / "Design" / "v17"))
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
STL_16MM = PROJECT_DIR / "Exports" / "v16" / "parts" / "P6a_gravity_cup.stl"
STL_25MM = PROJECT_DIR / "Exports" / "v18" / "parts" / "P6a_gravity_cup.stl"

OUT_PAIR_3MF = PROJECT_DIR / "Exports" / "v18" / "SpiceSpin_v18_P6a_16mm_25mm_pair.3mf"
OUT_PAIR_PNG = PROJECT_DIR / "Preview" / "v18" / "p6a_16mm_25mm_pair_plate.png"


def load_centered(path: Path) -> tuple[trimesh.Trimesh, np.ndarray, np.ndarray, float]:
    tm = trimesh.load(str(path), force="mesh")
    assert tm.is_watertight and int((tm.area_faces < 1e-8).sum()) == 0
    bmin, bmax = tm.bounds
    tm.vertices = tm.vertices - 0.5 * (bmin + bmax)
    dims = tm.bounds[1] - tm.bounds[0]
    pts_sample, _ = trimesh.sample.sample_surface_even(tm, 2000)
    xy_pts = np.vstack([tm.vertices[:, :2], pts_sample[:, :2]])
    return tm, xy_pts, dims, float(dims[2]) * 0.5


def pack_single_plate_3mf(
    out_3mf: Path,
    out_png: Path,
    title: str,
    subtitle: str,
    plate_name: str,
    objects: list[dict],
    placements: list[dict],
    expected_z_spans: list[float],
) -> dict:
    """Write and round-trip verify a single-plate Bambu Studio 3MF archive."""
    for pl in placements:
        obj = objects[pl["obj_idx"]]
        hx, hy = float(obj["dims"][0]) * 0.5, float(obj["dims"][1]) * 0.5
        assert SAFE_MIN <= pl["px"] - hx and pl["px"] + hx <= SAFE_MAX
        assert SAFE_MIN <= pl["py"] - hy and pl["py"] + hy <= SAFE_MAX

    min_pair = float("inf")
    for i in range(len(placements)):
        pts1 = objects[placements[i]["obj_idx"]]["xy_pts"] + np.array([placements[i]["px"], placements[i]["py"]])
        for j in range(i + 1, len(placements)):
            pts2 = objects[placements[j]["obj_idx"]]["xy_pts"] + np.array([placements[j]["px"], placements[j]["py"]])
            min_pair = min(min_pair, float(cdist(pts1, pts2).min()))
    assert min_pair >= 15.0

    # Render PNG overview + embedded thumbs
    sys.path.insert(0, str(PROJECT_DIR / "Design" / "v11"))
    import render_exploded_v11 as r11

    W, H = 960, 1080
    canvas = Image.new("RGB", (W, H), (245, 247, 250))
    draw = ImageDraw.Draw(canvas, "RGBA")
    draw.text((40, 26), title, fill=(24, 33, 47), font=r11.load_font(30))
    draw.text((40, 70), f"{subtitle}｜件距 {min_pair:.1f} mm", fill=(78, 92, 110), font=r11.load_font(19))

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

    f_lbl = r11.load_font(18)
    for pl in placements:
        obj = objects[pl["obj_idx"]]
        tm = obj["tm"]
        px, py = pl["px"], pl["py"]
        verts_xy = tm.vertices[:, :2] + np.array([px, py])
        for tri in tm.faces:
            draw.polygon([p2px(float(verts_xy[v, 0]), float(verts_xy[v, 1])) for v in tri], fill=(*obj["color"], 245))
        ox0, oy1 = p2px(px - 25.5, py - 25.5)
        ox1, oy0 = p2px(px + 25.5, py + 25.5)
        draw.ellipse([ox0, oy0, ox1, oy1], outline=(70, 82, 98, 220), width=2)
        cpx, cpy = p2px(px, py)
        tw, th = draw.textbbox((0, 0), pl["label"], font=f_lbl)[2:]
        draw.text((cpx - tw / 2, cpy - th / 2 - 1), pl["label"], fill=(24, 32, 42), font=f_lbl)

    draw.text((60, cy0 + csz + 24), f"{plate_name}（256×256 mm Bambu A1）｜共 {len(placements)} 件｜件距 {min_pair:.1f} mm", fill=(48, 60, 76), font=r11.load_font(19))
    canvas.save(str(out_png))

    def mk_thumb(size: int) -> bytes:
        img = Image.new("RGBA", (size, size), (242, 245, 249, 255))
        dr = ImageDraw.Draw(img, "RGBA")
        pad = int(size * 0.06)
        sc = (size - 2 * pad) / BED_SIZE
        tp = lambda x, y: (pad + x * sc, size - pad - y * sc)
        dr.rectangle([pad, pad, size - pad, size - pad], fill=(255, 255, 255, 255), outline=(140, 152, 168, 255), width=max(1, size // 200))
        for pl in placements:
            obj = objects[pl["obj_idx"]]
            tm = obj["tm"]
            vxy = tm.vertices[:, :2] + np.array([pl["px"], pl["py"]])
            st = max(1, len(tm.faces) // 1600)
            for tri in tm.faces[::st]:
                dr.polygon([tp(float(vxy[v, 0]), float(vxy[v, 1])) for v in tri], fill=(*obj["color"], 240))
        buf = io.BytesIO()
        img.save(buf, format="PNG")
        return buf.getvalue()

    with zipfile.ZipFile(BASE_TEMPLATE_3MF) as zb:
        base_ps = zb.read("Metadata/project_settings.config")
        base_si = zb.read("Metadata/slice_info.config")

    model_lines = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        f'<model unit="millimeter" xml:lang="en-US" xmlns="{NS_CORE}" xmlns:BambuStudio="{NS_BAMBU}" xmlns:p="{NS_PROD}" requiredextensions="p">',
        ' <metadata name="Application">BambuStudio-02.09.02.62</metadata>',
        ' <metadata name="BambuStudio:3mfVersion">1</metadata>',
        f' <metadata name="Title">{plate_name}</metadata>',
        ' <resources>',
    ]
    ms_lines = ['<?xml version="1.0" encoding="UTF-8"?>', '<config>']
    build_lines = [f' <build p:UUID="{uuid.uuid5(uuid.NAMESPACE_DNS, plate_name)}">']
    plate_lines = [
        '  <plate>',
        '    <metadata key="plater_id" value="1"/>',
        f'    <metadata key="plater_name" value="{plate_name}"/>',
        '    <metadata key="locked" value="false"/>',
        '    <metadata key="filament_map_mode" value="Auto For Flush"/>',
        '    <metadata key="thumbnail_file" value="Metadata/plate_1.png"/>',
        '    <metadata key="thumbnail_no_light_file" value="Metadata/plate_1.png"/>',
        '    <metadata key="top_file" value="Metadata/plate_1.png"/>',
        '    <metadata key="pick_file" value="Metadata/plate_1_small.png"/>',
    ]
    assemble_lines = ['  <assemble>']
    cut_lines = ['<?xml version="1.0" encoding="utf-8"?>', '<objects>']

    for oid_0, obj in enumerate(objects):
        oid = oid_0 + 1
        tm = obj["tm"]
        model_lines.extend([f'  <object id="{oid}" p:UUID="{uuid.uuid5(uuid.NAMESPACE_DNS, f"{plate_name}-obj-{oid}")}" type="model">', '   <mesh>', '    <vertices>'])
        for vx, vy, vz in tm.vertices:
            model_lines.append(f'     <vertex x="{vx:.6f}" y="{vy:.6f}" z="{vz:.6f}"/>')
        model_lines.extend(['    </vertices>', '    <triangles>'])
        for f0, f1, f2 in tm.faces:
            model_lines.append(f'     <triangle v1="{int(f0)}" v2="{int(f1)}" v3="{int(f2)}"/>')
        model_lines.extend(['    </triangles>', '   </mesh>', '  </object>'])

        fc = len(tm.faces)
        ms_lines.extend([
            f'  <object id="{oid}">',
            f'    <metadata key="name" value="{obj["name"]}"/>',
            '    <metadata key="extruder" value="1"/>',
            '    <metadata key="enable_support" value="0"/>',
            '    <metadata key="brim_type" value="no_brim"/>',
            '    <metadata key="brim_width" value="0"/>',
            '    <metadata key="wall_loops" value="3"/>',
            '    <metadata key="sparse_infill_density" value="10%"/>',
            f'    <metadata face_count="{fc}"/>',
            f'    <part id="1" subtype="normal_part" uuid="{uuid.uuid5(uuid.NAMESPACE_DNS, f"{plate_name}-part-{oid}")}">',
            f'      <metadata key="name" value="{obj["name"]}"/>',
            '      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>',
            f'      <mesh_stat face_count="{fc}" edges_fixed="0" degenerate_facets="0" facets_removed="0" facets_reversed="0" backwards_edges="0"/>',
            '    </part>',
            '  </object>',
        ])
        cut_lines.extend([f' <object id="{oid}">', '  <cut_id id="0" check_sum="1" connectors_cnt="0"/>', ' </object>'])

    iid_counter = [0] * len(objects)
    for idx, pl in enumerate(placements):
        oidx = pl["obj_idx"]
        oid = oidx + 1
        iid = iid_counter[oidx]
        iid_counter[oidx] += 1
        hz = objects[oidx]["half_z"]
        build_lines.append(
            f'  <item objectid="{oid}" p:UUID="{uuid.uuid5(uuid.NAMESPACE_DNS, f"{plate_name}-item-{idx}")}" transform="1 0 0 0 1 0 0 0 1 {pl["px"]:.6f} {pl["py"]:.6f} {hz:.6f}" printable="1"/>'
        )
        plate_lines.extend([
            '    <model_instance>',
            f'      <metadata key="object_id" value="{oid}"/>',
            f'      <metadata key="instance_id" value="{iid}"/>',
            f'      <metadata key="identify_id" value="{100 + idx}"/>',
            '    </model_instance>',
        ])
        assemble_lines.append(
            f'   <assemble_item object_id="{oid}" instance_id="{iid}" transform="1 0 0 0 1 0 0 0 1 {pl["px"] - 128.0:.6f} {pl["py"] - 128.0:.6f} {hz:.6f}" offset="0 0 0" />'
        )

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

    with zipfile.ZipFile(out_3mf, "w", compression=zipfile.ZIP_DEFLATED) as zo:
        zo.writestr("[Content_Types].xml", content_types.encode("utf-8"))
        zo.writestr("_rels/.rels", root_rels.encode("utf-8"))
        zo.writestr("3D/3dmodel.model", "\n".join(model_lines).encode("utf-8"))
        zo.writestr("Metadata/project_settings.config", build_project_settings(base_ps))
        zo.writestr("Metadata/model_settings.config", "\n".join(ms_lines).encode("utf-8"))
        zo.writestr("Metadata/slice_info.config", base_si)
        zo.writestr("Metadata/cut_information.xml", "\n".join(cut_lines).encode("utf-8"))
        zo.writestr("Metadata/filament_sequence.json", b'{"plate_1":{"nozzle_sequence":[],"optimal_assignment":[],"sequence":[]}}')
        zo.writestr("Metadata/plate_1.png", mk_thumb(512))
        zo.writestr("Metadata/plate_1_small.png", mk_thumb(128))

    with zipfile.ZipFile(out_3mf) as z:
        assert not any(n.endswith(".gcode") for n in z.namelist())
        mxml = ET.fromstring(z.read("3D/3dmodel.model"))
        objs = mxml.findall(f"./{{{NS_CORE}}}resources/{{{NS_CORE}}}object")
        assert len(objs) == len(objects)
        z_spans = [
            round(
                max(float(v.get("z")) for v in o.findall(f"./{{{NS_CORE}}}mesh/{{{NS_CORE}}}vertices/{{{NS_CORE}}}vertex"))
                - min(float(v.get("z")) for v in o.findall(f"./{{{NS_CORE}}}mesh/{{{NS_CORE}}}vertices/{{{NS_CORE}}}vertex")),
                2,
            )
            for o in objs
        ]
        assert z_spans == expected_z_spans, f"{z_spans} != {expected_z_spans}"
        assert len(mxml.findall(f".//{{{NS_CORE}}}item")) == len(placements)
        msxml = ET.fromstring(z.read("Metadata/model_settings.config"))
        pname = next(m.get("value") for m in msxml.findall("./plate/metadata") if m.get("key") == "plater_name")
        assert pname and not (INVALID_NAME_CHARS & set(pname))

    return {"archive": out_3mf.name, "size_kb": round(out_3mf.stat().st_size / 1024.0, 1), "items": len(placements), "z_spans_mm": z_spans, "clearance_mm": round(min_pair, 2)}


def main() -> None:
    tm16, xy16, d16, hz16 = load_centered(STL_16MM)
    tm25, xy25, d25, hz25 = load_centered(STL_25MM)

    r_pair = pack_single_plate_3mf(
        OUT_PAIR_3MF,
        OUT_PAIR_PNG,
        "SpiceSpin v18 — P6a 淺高對比單盤（16 mm + 25 mm 各一）",
        "免支撐｜無 Brim｜3 牆 / 10% Gyroid｜相容已印好 v16 底座與 P6b",
        "Plate 1 - P6a 16mm + 25mm Pair",
        [
            {"name": "P6a_shallow_16mm", "tm": tm16, "xy_pts": xy16, "dims": d16, "half_z": hz16, "color": (212, 204, 186)},
            {"name": "P6a_mid_25mm", "tm": tm25, "xy_pts": xy25, "dims": d25, "half_z": hz25, "color": (162, 189, 174)},
        ],
        [
            {"obj_idx": 0, "px": 90.0, "py": 128.0, "label": "16mm 淺杯"},
            {"obj_idx": 1, "px": 166.0, "py": 128.0, "label": "25mm 中高杯"},
        ],
        [16.0, 25.0],
    )

    print("PACK_P6A_V18_OK", json.dumps({"pair": r_pair}, ensure_ascii=False))


if __name__ == "__main__":
    main()
