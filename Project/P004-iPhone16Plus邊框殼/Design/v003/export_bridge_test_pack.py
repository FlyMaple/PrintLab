#!/usr/bin/env python3
"""Generate a native Bambu Studio Project 3MF (`bridge_test_4pack.3mf`) with per-object
bridge_flow & bridge_speed overrides PRE-CONFIGURED in Metadata/model_settings.config!

Open directly in Bambu Studio -> all 4 test coupons (`bridge_T1`..`bridge_T4`) load with
independent Bridge Flow / Bridge Speed already set. Zero manual tuning needed!
"""
from __future__ import annotations

import json
import tempfile
import uuid
import zipfile
from pathlib import Path

import trimesh
from build123d import (
    Align,
    Box,
    BuildPart,
    BuildSketch,
    FontStyle,
    Location,
    Locations,
    Mode,
    Plane,
    Text,
    export_stl,
    extrude,
)

PROJECT_DIR = Path(__file__).resolve().parents[2]
PRINT_DIR = PROJECT_DIR / "Print" / "v003"
SRC_TEMPLATE_3MF = Path("/mnt/c/Users/Skye/Downloads/16plus_zigzag_case.3mf")
DST_DOWNLOADS = Path("/mnt/c/Users/Skye/Downloads/bridge_test_6pack.3mf")

CONFIGS = [
    {"tag": "T1", "name": "T1_f075_s30_tb0", "bridge_flow": "0.75", "bridge_speed": "30", "thick_bridges": "0", "y": 78.0},
    {"tag": "T2", "name": "T2_f085_s30_tb0", "bridge_flow": "0.85", "bridge_speed": "30", "thick_bridges": "0", "y": 98.0},
    {"tag": "T3", "name": "T3_f085_s20_tb0", "bridge_flow": "0.85", "bridge_speed": "20", "thick_bridges": "0", "y": 118.0},
    {"tag": "T4", "name": "T4_f085_s50_tb0", "bridge_flow": "0.85", "bridge_speed": "50", "thick_bridges": "0", "y": 138.0},
    {"tag": "T5", "name": "T5_f100_s50_tb0", "bridge_flow": "1",    "bridge_speed": "50", "thick_bridges": "0", "y": 158.0},
    {"tag": "T6", "name": "T6_f085_s30_tb1", "bridge_flow": "0.85", "bridge_speed": "30", "thick_bridges": "1", "y": 178.0},
]


def build_bridge_mesh_centered(tag: str) -> trimesh.Trimesh:
    # Layout along X:
    #   Pillar 1 (4.5) | Window 1 (19.0mm: Power/Speaker) | Pillar 2 (5.0) | Window 2 (38.5mm: Camera Control!) | Pillar 3 (4.5)
    #   Total = 4.5 + 19.0 + 5.0 + 38.5 + 4.5 = 71.5 mm
    total_len = 71.5
    wall_t = 2.3
    foot_w = 7.0
    foot_h = 1.4
    total_h = 10.5
    win_z_bot = 3.0
    win_h = 4.8

    w1_len = 19.0
    w2_len = 38.5
    p1 = 4.5
    p2 = 5.0
    w1_cx = -total_len / 2.0 + p1 + w1_len / 2.0
    w2_cx = -total_len / 2.0 + p1 + w1_len + p2 + w2_len / 2.0

    with BuildPart() as bp:
        with Locations((0.0, 0.0, foot_h / 2.0)):
            Box(total_len, foot_w, foot_h)

        wall_y = 1.6
        with Locations((0.0, wall_y, total_h / 2.0)):
            Box(total_len, wall_t, total_h)

        with Locations((w1_cx, wall_y, win_z_bot + win_h / 2.0)):
            Box(w1_len, wall_t + 2.0, win_h, mode=Mode.SUBTRACT)
        with Locations((w2_cx, wall_y, win_z_bot + win_h / 2.0)):
            Box(w2_len, wall_t + 2.0, win_h, mode=Mode.SUBTRACT)

        with BuildSketch(Plane.XY.offset(foot_h)) as sk_txt:
            with Locations((-total_len / 2.0 + 7.5, -1.5)):
                Text(tag, font_size=3.6, font_style=FontStyle.BOLD, align=(Align.CENTER, Align.CENTER))
            with Locations((w2_cx, -1.5)):
                Text("38.5mm", font_size=3.0, font_style=FontStyle.BOLD, align=(Align.CENTER, Align.CENTER))
        extrude(sk_txt.sketch, amount=-0.45, mode=Mode.SUBTRACT)

    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td) / f"{tag}.stl"
        export_stl(bp.part, str(tmp), tolerance=0.04, angular_tolerance=0.1)
        m = trimesh.load(tmp, force="mesh")
        assert bp.part.is_valid and m.is_watertight
        # Center mesh in X, Y, Z around (0,0,0) matching Bambu Studio component convention!
        center = (m.bounds[0] + m.bounds[1]) / 2.0
        m.apply_translation(-center)
        return m


def mesh_to_object_xml(mesh: trimesh.Trimesh, part_id: int) -> bytes:
    lines = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06">',
        ' <resources>',
        f'  <object id="{part_id}" type="model">',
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


def main() -> None:
    PRINT_DIR.mkdir(parents=True, exist_ok=True)

    # Read template Bambu Studio project_settings.config & [Content_Types].xml & _rels/.rels
    with zipfile.ZipFile(SRC_TEMPLATE_3MF, "r") as zt:
        proj_cfg = json.loads(zt.read("Metadata/project_settings.config").decode("utf-8"))
        content_types = zt.read("[Content_Types].xml")
        root_rels = zt.read("_rels/.rels")

    # Enforce clean global defaults for bridging test
    proj_cfg["enable_support"] = "0"
    proj_cfg["thick_bridges"] = "0"
    proj_cfg["wall_loops"] = "6"
    proj_cfg["layer_height"] = "0.2"
    proj_cfg["bridge_flow"] = "0.85"
    proj_cfg["bridge_speed"] = "30"

    meshes = []
    stats = []
    for i, cfg in enumerate(CONFIGS):
        m = build_bridge_mesh_centered(cfg["tag"])
        meshes.append(m)
        stats.append({
            "name": cfg["name"],
            "bridge_flow": cfg["bridge_flow"],
            "bridge_speed": cfg["bridge_speed"],
            "thick_bridges": cfg["thick_bridges"],
            "size_mm": [round(float(x), 2) for x in m.extents],
            "est_pla_g": round(float(m.volume) * 0.00124 * 0.85, 2),
        })

    # Build 3D/_rels/3dmodel.model.rels
    rels_lines = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">',
    ]
    for i in range(len(CONFIGS)):
        rels_lines.append(
            f' <Relationship Target="/3D/Objects/object_{i + 1}.model" Id="rel-{i + 1}" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>'
        )
    rels_lines.append('</Relationships>')
    model_rels_xml = ("\n".join(rels_lines) + "\n").encode("utf-8")

    # Build 3D/3dmodel.model (object IDs: mesh part_id = 2*i+1, assembly object_id = 2*i+2)
    root_lines = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<model xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06" unit="millimeter" xml:lang="en-US" requiredextensions="p" xmlns:BambuStudio="http://schemas.bambulab.com/package/2021">',
        ' <metadata name="Application">BambuStudio-01.10.02.73</metadata>',
        ' <metadata name="BambuStudio:3mfVersion">1</metadata>',
        ' <metadata name="Title">P004 4-Group Bridge Calibration Pack (Pre-Configured Objects)</metadata>',
        ' <resources>',
    ]
    for i, cfg in enumerate(CONFIGS):
        part_id = 2 * i + 1
        obj_id = 2 * i + 2
        root_lines.extend([
            f'  <object id="{obj_id}" p:UUID="{uuid.uuid4()}" type="model">',
            '   <components>',
            f'    <component p:path="/3D/Objects/object_{i + 1}.model" objectid="{part_id}" p:UUID="{uuid.uuid4()}" transform="1 0 0 0 1 0 0 0 1 0 0 0" />',
            '   </components>',
            '  </object>',
        ])
    root_lines.append(' </resources>')
    root_lines.append(f' <build p:UUID="{uuid.uuid4()}">')
    for i, (cfg, m) in enumerate(zip(CONFIGS, meshes)):
        obj_id = 2 * i + 2
        half_z = float(m.extents[2]) / 2.0  # Places Z_min flush at Z = 0.0 on the build plate!
        root_lines.append(
            f'  <item objectid="{obj_id}" p:UUID="{uuid.uuid4()}" transform="1 0 0 0 1 0 0 0 1 128 {cfg["y"]:.2f} {half_z:.4f}" printable="1" />'
        )
    root_lines.extend([' </build>', '</model>'])
    root_model_xml = ("\n".join(root_lines) + "\n").encode("utf-8")

    # Build Metadata/model_settings.config with PER-OBJECT bridge_flow & bridge_speed overrides!
    ms_lines = ['<?xml version="1.0" encoding="UTF-8"?>', '<config>']
    for i, (cfg, m) in enumerate(zip(CONFIGS, meshes)):
        part_id = 2 * i + 1
        obj_id = 2 * i + 2
        ms_lines.extend([
            f'  <object id="{obj_id}">',
            f'    <metadata key="name" value="{cfg["name"]}"/>',
            '    <metadata key="extruder" value="1"/>',
            '    <metadata key="enable_support" value="0"/>',
            f'    <metadata key="thick_bridges" value="{cfg["thick_bridges"]}"/>',
            f'    <metadata key="bridge_flow" value="{cfg["bridge_flow"]}"/>',
            f'    <metadata key="bridge_speed" value="{cfg["bridge_speed"]}"/>',
            f'    <metadata face_count="{len(m.faces)}"/>',
            f'    <part id="{part_id}" subtype="normal_part">',
            f'      <metadata key="name" value="{cfg["name"]}"/>',
            '      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>',
            f'      <mesh_stat face_count="{len(m.faces)}" edges_fixed="0" degenerate_facets="0" facets_removed="0" facets_reversed="0" backwards_edges="0"/>',
            '    </part>',
            '  </object>',
        ])
    ms_lines.extend([
        '  <plate>',
        '    <metadata key="plater_id" value="1"/>',
        '    <metadata key="plater_name" value="Bridge Calibration T1-T4"/>',
        '    <metadata key="locked" value="false"/>',
    ])
    for i in range(len(CONFIGS)):
        obj_id = 2 * i + 2
        ms_lines.extend([
            '    <model_instance>',
            f'      <metadata key="object_id" value="{obj_id}"/>',
            '      <metadata key="instance_id" value="0"/>',
            f'      <metadata key="identify_id" value="{1000 + i}"/>',
            '    </model_instance>',
        ])
    ms_lines.extend(['  </plate>', '</config>'])
    model_settings_xml = ("\n".join(ms_lines) + "\n").encode("utf-8")

    out_3mf = PRINT_DIR / "bridge_test_6pack.3mf"
    with zipfile.ZipFile(out_3mf, "w", compression=zipfile.ZIP_DEFLATED) as zout:
        zout.writestr("[Content_Types].xml", content_types)
        zout.writestr("_rels/.rels", root_rels)
        zout.writestr("3D/3dmodel.model", root_model_xml)
        zout.writestr("3D/_rels/3dmodel.model.rels", model_rels_xml)
        for i, m in enumerate(meshes):
            zout.writestr(f"3D/Objects/object_{i + 1}.model", mesh_to_object_xml(m, part_id=2 * i + 1))
        zout.writestr("Metadata/project_settings.config", json.dumps(proj_cfg, indent=4).encode("utf-8"))
        zout.writestr("Metadata/model_settings.config", model_settings_xml)

    DST_DOWNLOADS.write_bytes(out_3mf.read_bytes())

    report = {
        "file": str(out_3mf.relative_to(PROJECT_DIR)),
        "windows_downloads": str(DST_DOWNLOADS),
        "bambu_studio_project": True,
        "total_est_pla_g": round(sum(s["est_pla_g"] for s in stats), 1),
        "preconfigured_objects": stats,
    }
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
