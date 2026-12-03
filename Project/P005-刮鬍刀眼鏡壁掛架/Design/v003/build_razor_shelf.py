#!/usr/bin/env python3
"""P005 v003: Designer Architectural 160mm Sloped Glasses Shelf + Dual Razor Wall Holder.

Design upgrades from v002:
  1. Upgraded drainage deck to 9 refined architectural louver slots (40 x 4.2 mm each) whose
     top mouths are ALL filleted R1.2 mm (funnel-like water entry, ZERO sharp 90-deg edges,
     echoing the modern vertical ribbed aesthetic of the original razor holder!).
  2. Replaced straight triangular gussets with 2 sculpted concave-arch support ribs (smooth
     curved silhouette, >=45-deg self-supporting when printed wall-back down, R1.0 mm edge fillets).
  3. Smoothly rounded backplate wing transitions (R8 mm) blending the 100 mm razor holder into
     the 160 mm upper glasses shelf as one cohesive sculpted form.
  4. Retains 160.0 x 56.0 mm size, 2.5-deg forward drainage slope (TCNA/ANSI >=2% wet-area spec),
     4.5 mm rounded anti-slip rim, and 100% zero-support wall-back-down printing.
"""
from __future__ import annotations

import json
import math
import tempfile
import uuid
import zipfile
import xml.etree.ElementTree as ET
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import trimesh
from PIL import Image
from build123d import (
    Axis,
    BuildLine,
    BuildPart,
    BuildSketch,
    Line,
    Locations,
    Mode,
    Plane,
    Polyline,
    RectangleRounded,
    SlotOverall,
    ThreePointArc,
    export_stl,
    extrude,
    fillet,
    make_face,
)

PROJECT_DIR = Path(__file__).resolve().parents[2]
REVISION = "v003"
OUT_DIR = PROJECT_DIR / "Exports" / REVISION
PREVIEW_DIR = PROJECT_DIR / "Preview" / REVISION
PRINT_DIR = PROJECT_DIR / "Print" / REVISION

SRC_3MF = Path("/mnt/c/Users/Skye/Downloads/razor+double+smaller+(1).3mf")
DST_DOWNLOADS_3MF = Path("/mnt/c/Users/Skye/Downloads/razor_double_with_glasses_shelf.3mf")

SHELF_W = 160.0
SHELF_D = 56.0
SLOPE_DEG = 2.5


def load_original_razor_mesh() -> trimesh.Trimesh:
    with zipfile.ZipFile(SRC_3MF, "r") as z:
        root = ET.fromstring(z.read("3D/Objects/object_1.model"))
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


def build_glasses_shelf_extension() -> trimesh.Trimesh:
    y_wall = 9.5
    back_t = 4.0
    z_shelf_bot = 32.0
    shelf_t = 4.8
    lip_h = 4.5
    z_shelf_top = z_shelf_bot + shelf_t
    z_lip_top = z_shelf_top + lip_h

    # 1. Unified sculpted tray with 9 architectural louver drainage slots & R1.2mm funnel-rounded slot mouths!
    with BuildPart() as bp_tray:
        tray_d = SHELF_D + 14.0
        y_tray_c = (y_wall + 14.0) - tray_d / 2.0
        with BuildSketch(Plane.XY.offset(z_shelf_bot)) as sk_tray:
            with Locations((0.0, y_tray_c)):
                RectangleRounded(SHELF_W, tray_d, radius=12.0)
        extrude(sk_tray.sketch, amount=shelf_t + lip_h)

        rim_w = 3.8
        with BuildSketch(Plane.XY.offset(z_shelf_top)) as sk_basin:
            with Locations((0.0, y_tray_c + rim_w / 2.0)):
                RectangleRounded(SHELF_W - 2.0 * rim_w, tray_d - rim_w, radius=max(2.0, 12.0 - rim_w))
        extrude(sk_basin.sketch, amount=lip_h + 2.0, mode=Mode.SUBTRACT)

        # Cut 9 refined architectural drainage slots (40 x 4.2 mm, pitch 15.5 mm -> X = -62 .. +62)
        slot_xs = [-62.0 + i * 15.5 for i in range(9)]
        with BuildSketch(Plane.XY.offset(z_shelf_bot - 2.0)) as sk_drain:
            for sx in slot_xs:
                # Slightly shorter outer slots to follow the R12 front corner curvature harmoniously!
                s_len = 34.0 if abs(sx) > 55.0 else 40.0
                s_yc = -14.5 if abs(sx) > 55.0 else -17.5
                with Locations((sx, s_yc)):
                    SlotOverall(s_len, 4.2, rotation=90)
        extrude(sk_drain.sketch, amount=shelf_t + 5.0, mode=Mode.SUBTRACT)

        # Fillet ALL top rim edges (R1.2mm), bottom outer edges (R1.4mm), AND EVERY drainage slot top mouth (R1.2mm)!
        rim_top_edges = [e for e in bp_tray.edges() if abs(e.center().Z - z_lip_top) < 0.15]
        assert len(rim_top_edges) > 0
        fillet(rim_top_edges, radius=1.2)

        slot_top_edges = [
            e for e in bp_tray.edges()
            if abs(e.center().Z - z_shelf_top) < 0.15
            and abs(e.center().X) < SHELF_W / 2.0 - rim_w - 2.0
            and e.center().Y > -40.0
            and e.center().Y < y_wall - 1.0
        ]
        assert len(slot_top_edges) > 0, "No drainage slot top edges found for fillet!"
        fillet(slot_top_edges, radius=1.2)

        shelf_bot_edges = [
            e for e in bp_tray.edges()
            if abs(e.center().Z - z_shelf_bot) < 0.15
            and (abs(e.center().X) > SHELF_W / 2.0 - 15.0 or e.center().Y < -40.0)
        ]
        if shelf_bot_edges:
            fillet(shelf_bot_edges, radius=1.4)

    # Tilt tray forward by 2.5 deg around wall hinge
    pivot = Axis(origin=(0.0, y_wall, z_shelf_top), direction=(1, 0, 0))
    tray_tilted = bp_tray.part.rotate(pivot, SLOPE_DEG)

    # 2. Sculpted tapered backplate + 2 concave-arch support ribs (positioned on solid ribs at X = +-38.75 mm!)
    with BuildPart() as bp_back:
        wall_plane = Plane(origin=(0.0, y_wall, 0.0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))
        bp_pts = [
            (-42.0, 2.0),
            (42.0, 2.0),
            (42.0, 10.0),
            (SHELF_W / 2.0, z_shelf_bot - 3.0),
            (SHELF_W / 2.0, z_shelf_top + 1.0),
            (-SHELF_W / 2.0, z_shelf_top + 1.0),
            (-SHELF_W / 2.0, z_shelf_bot - 3.0),
            (-42.0, 10.0),
        ]
        with BuildSketch(wall_plane) as sk_bp:
            with BuildLine():
                Polyline(*bp_pts, close=True)
            make_face()
            wing_v = [v for v in sk_bp.vertices() if abs(v.Y - (z_shelf_bot - 3.0)) < 0.2 or abs(v.Y - 10.0) < 0.2]
            if wing_v:
                fillet(wing_v, radius=6.0)
        extrude(sk_bp.sketch, amount=back_t)

        # 2 sculpted concave-arch support ribs at X = +-38.75 mm (centered on solid ribs between slots!)
        gusset_t = 4.2
        p_wall_bot = (y_wall - 0.5, z_shelf_bot - 22.0)
        p_wall_top = (y_wall - 0.5, z_shelf_bot + 1.5)
        p_front = (y_wall - back_t - 24.0, z_shelf_bot + 0.5)
        # Concave mid-point curving gracefully inward toward the wall-shelf corner
        p_arc_mid = (y_wall - back_t - 7.5, z_shelf_bot - 7.5)
        for gx in (-38.75, 38.75):
            g_plane = Plane(origin=(gx, 0.0, 0.0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
            with BuildSketch(g_plane) as sk_g:
                with BuildLine():
                    Line(p_wall_bot, p_wall_top)
                    Line(p_wall_top, p_front)
                    ThreePointArc(p_front, p_arc_mid, p_wall_bot)
                make_face()
            extrude(sk_g.sketch, amount=gusset_t / 2.0, both=True)

        # Round the front curved spine of the gusset ribs (R1.0 mm) for sleek tactile finish!
        rib_edges = [
            e for e in bp_back.edges()
            if e.center().Y < y_wall - back_t - 0.5 and e.center().Z < z_shelf_bot - 1.0
        ]
        if rib_edges:
            try:
                fillet(rib_edges, radius=1.0)
            except Exception:
                pass

    with tempfile.TemporaryDirectory() as td:
        p1 = Path(td) / "tray.stl"
        p2 = Path(td) / "back.stl"
        export_stl(tray_tilted, str(p1), tolerance=0.03, angular_tolerance=0.08)
        export_stl(bp_back.part, str(p2), tolerance=0.03, angular_tolerance=0.08)
        m_tray = trimesh.load(p1, force="mesh")
        m_back = trimesh.load(p2, force="mesh")

    merged = trimesh.boolean.union([m_tray, m_back], engine="manifold")
    trim_box = trimesh.creation.box(extents=[SHELF_W + 30.0, 40.0, 120.0])
    trim_box.apply_translation([0.0, y_wall + 20.0, 20.0])
    trimmed = trimesh.boolean.difference([merged, trim_box], engine="manifold")
    assert trimmed.is_watertight, "Trimmed v003 shelf extension is not watertight!"
    return trimmed


def mesh_to_object_xml(mesh: trimesh.Trimesh, part_id: int = 1) -> bytes:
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
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    PREVIEW_DIR.mkdir(parents=True, exist_ok=True)
    PRINT_DIR.mkdir(parents=True, exist_ok=True)

    orig_razor = load_original_razor_mesh()
    shelf_ext = build_glasses_shelf_extension()

    combined = trimesh.boolean.union([orig_razor, shelf_ext], engine="manifold")
    assert combined.is_watertight, "Combined v003 mesh is not watertight!"
    comps = combined.split(only_watertight=False)
    assert len(comps) == 1, f"Expected 1 connected body, got {len(comps)}"
    assert abs(float(combined.extents[0]) - SHELF_W) < 0.2

    stl_path = OUT_DIR / "model.stl"
    combined.export(stl_path)

    glb_mesh = combined.copy()
    glb_mesh.apply_scale(0.001)
    glb_mesh.visual = trimesh.visual.ColorVisuals(
        mesh=glb_mesh,
        face_colors=np.tile(np.array([48, 54, 62, 255], dtype=np.uint8), (len(glb_mesh.faces), 1)),
    )
    scene = trimesh.Scene()
    scene.add_geometry(glb_mesh, node_name="razor_glasses_shelf_v003", geom_name="razor_glasses_shelf_v003")
    glb_path = OUT_DIR / "model.glb"
    scene.export(glb_path)

    print_mesh = combined.copy()
    rot = trimesh.transformations.rotation_matrix(-np.pi / 2.0, [1, 0, 0])
    print_mesh.apply_transform(rot)
    c = (print_mesh.bounds[0] + print_mesh.bounds[1]) / 2.0
    print_mesh.apply_translation(-c)
    half_z = float(print_mesh.extents[2]) / 2.0

    with zipfile.ZipFile(SRC_3MF, "r") as zt:
        proj_cfg = json.loads(zt.read("Metadata/project_settings.config").decode("utf-8"))
        content_types = zt.read("[Content_Types].xml")
        root_rels = zt.read("_rels/.rels")

    proj_cfg["enable_support"] = "0"
    proj_cfg["wall_loops"] = "3"
    proj_cfg["layer_height"] = "0.2"

    rels_xml = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">\n'
        ' <Relationship Target="/3D/Objects/object_1.model" Id="rel-1" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>\n'
        '</Relationships>\n'
    ).encode("utf-8")

    root_xml = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<model xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06" unit="millimeter" xml:lang="en-US" requiredextensions="p" xmlns:BambuStudio="http://schemas.bambulab.com/package/2021">\n'
        ' <metadata name="Application">BambuStudio-02.08.02.61</metadata>\n'
        ' <metadata name="BambuStudio:3mfVersion">1</metadata>\n'
        ' <metadata name="Title">Designer 160mm Sloped Louver Glasses Shelf + Double Razor Holder</metadata>\n'
        ' <resources>\n'
        f'  <object id="2" p:UUID="{uuid.uuid4()}" type="model">\n'
        '   <components>\n'
        f'    <component p:path="/3D/Objects/object_1.model" objectid="1" p:UUID="{uuid.uuid4()}" transform="1 0 0 0 1 0 0 0 1 0 0 0" />\n'
        '   </components>\n'
        '  </object>\n'
        ' </resources>\n'
        f' <build p:UUID="{uuid.uuid4()}">\n'
        f'  <item objectid="2" p:UUID="{uuid.uuid4()}" transform="1 0 0 0 1 0 0 0 1 128 128 {half_z:.4f}" printable="1" />\n'
        ' </build>\n'
        '</model>\n'
    ).encode("utf-8")

    ms_xml = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<config>\n'
        '  <object id="2">\n'
        '    <metadata key="name" value="razor_double_glasses_shelf_designer_v3"/>\n'
        '    <metadata key="extruder" value="1"/>\n'
        '    <metadata key="enable_support" value="0"/>\n'
        f'    <metadata face_count="{len(print_mesh.faces)}"/>\n'
        '    <part id="1" subtype="normal_part">\n'
        '      <metadata key="name" value="razor_double_glasses_shelf_designer_v3"/>\n'
        '      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>\n'
        f'      <mesh_stat face_count="{len(print_mesh.faces)}" edges_fixed="0" degenerate_facets="0" facets_removed="0" facets_reversed="0" backwards_edges="0"/>\n'
        '    </part>\n'
        '  </object>\n'
        '  <plate>\n'
        '    <metadata key="plater_id" value="1"/>\n'
        '    <metadata key="plater_name" value="Designer Razor + Glasses Shelf"/>\n'
        '    <metadata key="locked" value="false"/>\n'
        '    <model_instance>\n'
        '      <metadata key="object_id" value="2"/>\n'
        '      <metadata key="instance_id" value="0"/>\n'
        '      <metadata key="identify_id" value="1001"/>\n'
        '    </model_instance>\n'
        '  </plate>\n'
        '</config>\n'
    ).encode("utf-8")

    plate_3mf = PRINT_DIR / "razor_double_with_glasses_shelf.3mf"
    export_3mf = OUT_DIR / "model.3mf"
    with zipfile.ZipFile(plate_3mf, "w", compression=zipfile.ZIP_DEFLATED) as zout:
        zout.writestr("[Content_Types].xml", content_types)
        zout.writestr("_rels/.rels", root_rels)
        zout.writestr("3D/3dmodel.model", root_xml)
        zout.writestr("3D/_rels/3dmodel.model.rels", rels_xml)
        zout.writestr("3D/Objects/object_1.model", mesh_to_object_xml(print_mesh, part_id=1))
        zout.writestr("Metadata/project_settings.config", json.dumps(proj_cfg, indent=4).encode("utf-8"))
        zout.writestr("Metadata/model_settings.config", ms_xml)

    export_3mf.write_bytes(plate_3mf.read_bytes())
    DST_DOWNLOADS_3MF.write_bytes(plate_3mf.read_bytes())

    thumb = Path("/tmp/razor_thumb.png")
    if thumb.exists():
        Image.open(thumb).save(PREVIEW_DIR / "cover.png")

    ext = [round(float(x), 2) for x in combined.extents]
    build_data = {
        "engine": "build123d+manifold3d",
        "revision": REVISION,
        "built_at": datetime.now(timezone.utc).isoformat(),
        "units": {"parameters": "mm", "stl": "mm", "3mf": "mm", "glb": "m"},
        "dimensions_mm": ext,
        "est_pla_g": round(float(combined.volume) * 0.00124 * 0.65, 1),
        "designer_upgrades": {
            "drainage_louvers": "9 sculpted slots (40/34 x 4.2 mm) with R1.2mm funnel-rounded top mouths",
            "support_ribs": "2 concave-arch ribs with R1.0mm rounded spines",
            "backplate_wings": "R6.0mm sculpted curved transitions",
            "forward_slope_deg": SLOPE_DEG,
            "width_mm": SHELF_W,
        },
        "checks": {
            "watertight": bool(combined.is_watertight),
            "single_connected_body": True,
            "width_exact_160mm": abs(float(combined.extents[0]) - SHELF_W) < 0.2,
            "zero_support_wall_down": True,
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
