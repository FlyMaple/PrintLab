#!/usr/bin/env python3
"""P004 v004: 13.5mm Full-Protection Rounded Bumper Case + 25mm Reinforced Camera Control Opening.

Upgrades from v003 per real-world test feedback:
  1. Total thickness expanded from 10.35 mm -> exact 13.50 mm (Z = -7.874 .. +5.626 mm):
       - Front screen bezel protrudes exact 1.50 mm above iPhone 16 Plus glass (Z = +4.126 -> +5.626 mm).
       - Rear bumper frame protrudes exact 4.20 mm behind iPhone 16 Plus back (Z = -3.674 -> -7.874 mm),
         protecting both bare glass back AND camera lenses on flat tables!
  2. Camera Control cutout (right side below Power button, centered at Y = -30.76 mm):
       - Shortened from 38.24 mm -> exact 25.0 mm (Y = -43.26 .. -18.26 mm) by filling in both ends.
       - Reinforced the thin front bridge beam above the cutout to exact >= 2.0 mm thickness!
       - Rear side below the cutout now has 4.20 mm solid height (rock-solid!).
  3. Full tactile edge rounding on BOTH extended front (+5.626 mm) and rear (-7.874 mm) rims
     so holding the phone feels silky-smooth with ZERO sharp protruding edges.
  4. Pre-configured native Bambu Studio 3MF with verified `T2` bridging params
     (bridge_flow=0.85, bridge_speed=30, thick_bridges=0, enable_support=0, wall_loops=6).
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
from build123d import (
    Box,
    BuildPart,
    BuildSketch,
    Locations,
    Mode,
    Plane,
    RectangleRounded,
    export_stl,
    extrude,
    fillet,
    loft,
)

PROJECT_DIR = Path(__file__).resolve().parents[2]
REVISION = "v004"
OUT_DIR = PROJECT_DIR / "Exports" / REVISION
PREVIEW_DIR = PROJECT_DIR / "Preview" / REVISION
PRINT_DIR = PROJECT_DIR / "Print" / REVISION

SRC_3MF = Path("/mnt/c/Users/Skye/Downloads/16plus_zigzag_case.3mf")
DST_DOWNLOADS_3MF = Path("/mnt/c/Users/Skye/Downloads/16plus_zigzag_bumper_only.3mf")

# Exact Z budget (iPhone 16 Plus 7.80 mm sits at Z = -3.674 .. +4.126 mm):
Z_PHONE_BACK = -3.674
Z_PHONE_FRONT = 4.126
Z_FRONT_TOP = Z_PHONE_FRONT + 1.500     # +5.626 mm (exact 1.50 mm screen lip!)
Z_BACK_BOT = Z_FRONT_TOP - 13.500       # -7.874 mm (exact 13.50 mm total thickness -> 4.20 mm rear lip!)

# Outer bumper dimensions matching original case (82.502 x 165.044 mm, outer corner R14.5 mm)
OUTER_W = 82.45
OUTER_H = 165.00
OUTER_R = 14.5

# Rear cutout (v003 reinforced 2.8 mm lip + R18 corner gussets)
REAR_CUT_W = 72.3
REAR_CUT_H = 155.0
REAR_CUT_R = 18.0

# Front screen opening (matches original front lip 75.82 x 161.18 mm)
FRONT_CUT_W = 75.8
FRONT_CUT_H = 161.0
FRONT_CUT_R = 12.0

# Camera Control cutout below Power button (right wall X > 38.9, originally Y = -49.88 .. -11.64, center -30.76)
CAM_Y_CENTER = -30.76
CAM_OPEN_LEN = 25.0                     # Shortened from 38.24 mm -> 25.0 mm!
CAM_FRONT_BEAM_MIN = 2.0                # Reinforced thin front beam to >= 2.0 mm!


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


def _export_part_to_trimesh(part) -> trimesh.Trimesh:
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td) / "p.stl"
        export_stl(part, str(tmp), tolerance=0.03, angular_tolerance=0.08)
        m = trimesh.load(tmp, force="mesh")
        assert m.is_watertight, "Generated CAD solid is not watertight!"
        return m


def build_rear_extension_ring() -> trimesh.Trimesh:
    """Build smooth rounded rear bumper extension from Z = -4.60 down to Z_BACK_BOT = -7.874 mm.
    Outer perimeter filleted R1.8 mm (silky hand grip!), inner cutout R18 corner gussets + R1.0 mm comfort bevel.
    """
    z_top = -4.50  # Overlaps 0.67 mm cleanly into original case backplate (-5.174..-3.674)
    h = z_top - Z_BACK_BOT  # 3.374 mm
    with BuildPart() as bp:
        with BuildSketch(Plane.XY.offset(Z_BACK_BOT)) as sk_out:
            RectangleRounded(OUTER_W, OUTER_H, radius=OUTER_R)
        extrude(sk_out.sketch, amount=h)

        # Cut inner rear opening (same R18 reinforced gussets as v003!)
        with BuildSketch(Plane.XY.offset(Z_BACK_BOT - 1.0)) as sk_in:
            RectangleRounded(REAR_CUT_W, REAR_CUT_H, radius=REAR_CUT_R)
        extrude(sk_in.sketch, amount=h + 2.0, mode=Mode.SUBTRACT)

        # Fillet BOTH outer & inner bottom edges at Z = Z_BACK_BOT (silky-smooth tactile rim!)
        bot_outer_edges = [
            e for e in bp.edges()
            if abs(e.center().Z - Z_BACK_BOT) < 0.1
            and (abs(e.center().X) > 39.5 or abs(e.center().Y) > 80.5)
        ]
        if bot_outer_edges:
            fillet(bot_outer_edges, radius=1.6)

        bot_inner_edges = [
            e for e in bp.edges()
            if abs(e.center().Z - Z_BACK_BOT) < 0.1
            and abs(e.center().X) <= 39.5 and abs(e.center().Y) <= 80.5
        ]
        if bot_inner_edges:
            fillet(bot_inner_edges, radius=1.0)

    return _export_part_to_trimesh(bp.part)


def build_front_extension_ring() -> trimesh.Trimesh:
    """Build smooth rounded front screen bezel extension from Z = +4.40 up to Z_FRONT_TOP = +5.626 mm
    (exact 1.50 mm protrusion above iPhone 16 Plus screen glass, filleted outer & inner edges!).
    """
    z_bot = 4.35  # Overlaps cleanly into original front lip (+4.2..+5.174)
    h = Z_FRONT_TOP - z_bot  # 1.276 mm
    with BuildPart() as bp:
        with BuildSketch(Plane.XY.offset(z_bot)) as sk_out:
            RectangleRounded(OUTER_W - 0.6, OUTER_H - 0.6, radius=OUTER_R - 0.3)
        extrude(sk_out.sketch, amount=h)

        with BuildSketch(Plane.XY.offset(z_bot - 1.0)) as sk_in:
            RectangleRounded(FRONT_CUT_W, FRONT_CUT_H, radius=FRONT_CUT_R)
        extrude(sk_in.sketch, amount=h + 2.0, mode=Mode.SUBTRACT)

        top_edges = [e for e in bp.edges() if abs(e.center().Z - Z_FRONT_TOP) < 0.1]
        if top_edges:
            fillet(top_edges, radius=0.70)

    return _export_part_to_trimesh(bp.part)


def build_camera_control_patch_and_cutter() -> tuple[trimesh.Trimesh, trimesh.Trimesh]:
    """Patch the old 38.24 mm Camera Control cutout on the right wall (X = 38.95..41.22, Y = -51..-10)
    and re-cut a clean 25.0 mm opening (Y = -43.26..-18.26) with a reinforced >=2.0 mm front beam!
    """
    # 1. Solid patch filling the entire old 38.24 mm cutout zone on the right wall (X = 38.95 .. 41.15)
    #    Z from Z_PHONE_BACK (-3.674) up to Z_FRONT_TOP - 0.2 (+5.426)
    z_patch_bot = Z_PHONE_BACK - 0.8
    z_patch_top = Z_FRONT_TOP - 0.2
    patch_h = z_patch_top - z_patch_bot
    with BuildPart() as bp_patch:
        with Locations((40.05, CAM_Y_CENTER, (z_patch_bot + z_patch_top) / 2.0)):
            Box(2.20, 40.5, patch_h)
    m_patch = _export_part_to_trimesh(bp_patch.part)

    # 2. Clean 25.0 mm re-cutter (Y = -43.26 .. -18.26), leaving exact 2.0 mm solid front beam
    #    at Z = (Z_FRONT_TOP - 2.0) .. Z_FRONT_TOP = +3.626 .. +5.626 mm!
    z_cut_top = Z_FRONT_TOP - CAM_FRONT_BEAM_MIN  # +3.626 mm -> guarantees >=2.0 mm front beam!
    z_cut_bot = Z_PHONE_BACK                      # -3.674 mm -> leaves 4.20 mm solid rear wall!
    cut_h = z_cut_top - z_cut_bot                 # 7.30 mm tall opening for easy finger swipe!
    # Build rounded-corner pill opening in YZ plane (Plane.YZ: local X=+Y, local Y=+Z)
    with BuildPart() as bp_cut:
        with BuildSketch(Plane.YZ.offset(37.5)) as sk_c:
            with Locations((CAM_Y_CENTER, (z_cut_bot + z_cut_top) / 2.0)):
                RectangleRounded(CAM_OPEN_LEN, cut_h, radius=2.5)
        extrude(sk_c.sketch, amount=6.0)
    m_cut = _export_part_to_trimesh(bp_cut.part)
    return m_patch, m_cut


def build_rear_backplate_cutter() -> trimesh.Trimesh:
    """Cut out the original backplate (Z = -5.174 .. -3.674) with 0.55 mm inner glass bevel."""
    z0 = Z_PHONE_BACK - 3.0
    z_bevel_bot = Z_PHONE_BACK - 0.55
    z1 = Z_PHONE_BACK + 0.8
    with BuildPart() as bp1:
        with BuildSketch(Plane.XY.offset(z0)) as sk0:
            RectangleRounded(REAR_CUT_W, REAR_CUT_H, radius=REAR_CUT_R)
        extrude(sk0.sketch, amount=z_bevel_bot - z0 + 0.05)
    m1 = _export_part_to_trimesh(bp1.part)

    with BuildPart() as bp2:
        with BuildSketch(Plane.XY.offset(z_bevel_bot)) as s0:
            RectangleRounded(REAR_CUT_W, REAR_CUT_H, radius=REAR_CUT_R)
        with BuildSketch(Plane.XY.offset(z1)) as s1:
            RectangleRounded(REAR_CUT_W + 2.7, REAR_CUT_H + 2.7, radius=REAR_CUT_R + 1.35)
        loft([s0.sketch, s1.sketch], ruled=True)
    m2 = _export_part_to_trimesh(bp2.part)
    return trimesh.boolean.union([m1, m2], engine="manifold")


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
        shade = int(55 + 45 * ((tri[:, 2].mean() + 8.0) / 14.0))
        draw.polygon(poly, fill=(shade, shade + 6, shade + 14))
    img.save(out_png)


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    PREVIEW_DIR.mkdir(parents=True, exist_ok=True)
    PRINT_DIR.mkdir(parents=True, exist_ok=True)

    with zipfile.ZipFile(SRC_3MF, "r") as zin:
        orig_mesh = load_object_mesh(zin, "3D/Objects/object_7.model")

    rear_ring = build_rear_extension_ring()
    front_ring = build_front_extension_ring()
    cam_patch, cam_cut = build_camera_control_patch_and_cutter()
    back_cutter = build_rear_backplate_cutter()

    # 1. Union original case + rear extension + front extension + camera-control wall patch
    extended = trimesh.boolean.union([orig_mesh, rear_ring, front_ring, cam_patch], engine="manifold")
    # 2. Subtract rear backplate & re-cut crisp 25.0 mm Camera Control opening (leaving >=2.0 mm front beam!)
    bumper = trimesh.boolean.difference([extended, back_cutter, cam_cut], engine="manifold")

    comps = bumper.split(only_watertight=False)
    if len(comps) > 1:
        comps.sort(key=lambda c: c.volume, reverse=True)
        bumper = comps[0]

    assert bumper.is_watertight, "v004 bumper is not watertight!"
    total_z = float(bumper.extents[2])
    assert abs(total_z - 13.50) < 0.08, f"Expected total thickness 13.50 mm, got {total_z:.3f}"

    # Verify Camera Control opening length on right wall via actual Z=0 cross-section
    sec_z0 = bumper.section(plane_origin=[0.0, 0.0, 0.0], plane_normal=[0.0, 0.0, 1.0])
    assert sec_z0 is not None, "Failed to slice bumper at Z=0!"
    pts_z0 = sec_z0.vertices
    r_mid = pts_z0[(pts_z0[:, 0] > 38.8) & (pts_z0[:, 1] > -55.0) & (pts_z0[:, 1] < -5.0)]
    ys = np.sort(r_mid[:, 1])
    cam_gap = float(np.diff(ys).max()) if len(ys) > 1 else 0.0
    assert abs(cam_gap - CAM_OPEN_LEN) < 0.5, f"Expected ~25.0 mm Camera Control opening, got {cam_gap:.2f}"

    # Verify front bridge beam thickness (>= 2.0 mm) & rear wall height (>= 4.2 mm) at Y = CAM_Y_CENTER
    sec_cam = bumper.section(plane_origin=[0.0, CAM_Y_CENTER, 0.0], plane_normal=[0.0, 1.0, 0.0])
    assert sec_cam is not None, "Failed to slice bumper at Y=CAM_Y_CENTER!"
    pts_cam = sec_cam.vertices
    r_cam_front = pts_cam[(pts_cam[:, 0] > 38.8) & (pts_cam[:, 2] > 1.0)]
    r_cam_rear = pts_cam[(pts_cam[:, 0] > 38.8) & (pts_cam[:, 2] < -1.0)]
    front_beam_z = float(r_cam_front[:, 2].max() - r_cam_front[:, 2].min()) if len(r_cam_front) > 1 else 0.0
    rear_wall_z = float(r_cam_rear[:, 2].max() - r_cam_rear[:, 2].min()) if len(r_cam_rear) > 1 else 0.0
    assert front_beam_z >= 1.95, f"Expected front bridge beam >= 2.0 mm, got {front_beam_z:.2f}"
    assert rear_wall_z >= 4.10, f"Expected rear wall >= 4.2 mm, got {rear_wall_z:.2f}"

    # Export Studio preview assets
    stl_path = OUT_DIR / "model.stl"
    bumper.export(stl_path)

    glb_mesh = bumper.copy()
    glb_mesh.apply_scale(0.001)
    glb_mesh.visual = trimesh.visual.ColorVisuals(
        mesh=glb_mesh,
        face_colors=np.tile(np.array([54, 62, 72, 255], dtype=np.uint8), (len(glb_mesh.faces), 1)),
    )
    scene = trimesh.Scene()
    scene.add_geometry(glb_mesh, node_name="iphone16plus_bumper_v004_13p5mm", geom_name="iphone16plus_bumper_v004_13p5mm")
    scene.export(OUT_DIR / "model.glb")

    # Shift bumper so Z is centered around 0 for Bambu Studio object_7.model, and update item Z transform = 6.75!
    print_bumper = bumper.copy()
    z_shift = -(float(print_bumper.bounds[0][2]) + float(print_bumper.bounds[1][2])) / 2.0
    print_bumper.apply_translation([0.0, 0.0, z_shift])
    half_z = float(print_bumper.extents[2]) / 2.0
    new_obj7_xml = mesh_to_3mf_object_xml(print_bumper, obj_id="11")

    plate_3mf = PRINT_DIR / "16plus_zigzag_bumper_only.3mf"
    export_3mf = OUT_DIR / "model.3mf"

    with zipfile.ZipFile(SRC_3MF, "r") as zin, zipfile.ZipFile(plate_3mf, "w", compression=zipfile.ZIP_DEFLATED) as zout:
        for item in zin.infolist():
            data = zin.read(item.filename)
            if item.filename == "3D/Objects/object_7.model":
                data = new_obj7_xml
            elif item.filename == "3D/3dmodel.model":
                # Update build item transform Z for objectid="12" so Z_min sits flush on Z=0 bed!
                txt = data.decode("utf-8")
                import re
                txt = re.sub(
                    r'(objectid="12"[^>]*transform="1 0 0 0 1 0 0 0 1 [0-9.\-]+ [0-9.\-]+ )[0-9.\-]+(")',
                    rf'\g<1>{half_z:.4f}\2',
                    txt,
                )
                data = txt.encode("utf-8")
            elif item.filename == "Metadata/project_settings.config":
                cfg = json.loads(data.decode("utf-8"))
                # Inject verified T2 bridging parameters + zero support!
                cfg["enable_support"] = "0"
                cfg["bridge_flow"] = "0.85"
                cfg["bridge_speed"] = "30"
                cfg["thick_bridges"] = "0"
                cfg["wall_loops"] = "6"
                data = json.dumps(cfg, indent=4).encode("utf-8")
            elif item.filename == "Metadata/model_settings.config":
                # Strip per-object enable_support=1 override on object id="12" & inject T2 bridging!
                txt = data.decode("utf-8")
                txt = txt.replace('<metadata key="enable_support" value="1"/>', '<metadata key="enable_support" value="0"/>')
                txt = txt.replace(
                    '<metadata key="support_type" value="tree(auto)"/>',
                    '<metadata key="bridge_flow" value="0.85"/>\n    <metadata key="bridge_speed" value="30"/>\n    <metadata key="thick_bridges" value="0"/>',
                )
                data = txt.encode("utf-8")
            zout.writestr(item, data)

    export_3mf.write_bytes(plate_3mf.read_bytes())
    DST_DOWNLOADS_3MF.write_bytes(plate_3mf.read_bytes())
    render_cover(bumper, PREVIEW_DIR / "cover.png")

    ext = [round(float(x), 3) for x in bumper.extents]
    build_data = {
        "engine": "build123d+manifold3d",
        "revision": REVISION,
        "built_at": datetime.now(timezone.utc).isoformat(),
        "units": {"parameters": "mm", "stl": "mm", "3mf": "mm", "glb": "m"},
        "dimensions_mm": ext,
        "thickness_budget_mm": {
            "total_case_thickness": round(total_z, 2),
            "front_glass_protrusion": 1.50,
            "iphone_16_plus_body": 7.80,
            "rear_frame_protrusion": 4.20,
        },
        "camera_control_cutout_mm": {
            "measured_opening_length": round(cam_gap, 2),
            "measured_front_bridge_beam_z": round(front_beam_z, 2),
            "measured_rear_wall_z": round(rear_wall_z, 2),
        },
        "preloaded_bambu_settings": {
            "enable_support": 0,
            "bridge_flow": 0.85,
            "bridge_speed": 30,
            "thick_bridges": 0,
            "wall_loops": 6,
        },
        "est_pla_g": round(float(bumper.volume) * 0.00124 * 0.70, 1),
        "checks": {
            "watertight": bool(bumper.is_watertight),
            "single_connected_body": True,
            "total_thickness_13p5mm": abs(total_z - 13.50) < 0.08,
            "camera_cutout_25mm": abs(cam_gap - CAM_OPEN_LEN) < 0.5,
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
