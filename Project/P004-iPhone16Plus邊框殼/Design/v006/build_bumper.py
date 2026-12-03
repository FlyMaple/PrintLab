#!/usr/bin/env python3
"""P004 v006: 13.5mm Rounded Bumper + Flared Camera Control + Camera Plateau Clearance Cutout.

Upgrades from v005 per Skye's physical fit test:
  - Fixed interference at the (+X, +Y) camera island corner!
    * Original iPhone 16 Plus case camera opening sits at X=[12.77, 37.61], Y=[36.89, 79.19], corner R=12.42 mm.
    * v003..v005 used symmetric R18.0 mm rear corner gussets on all 4 corners (X_max=36.15, Y_max=77.50),
      which intruded ~3.3 mm into the raised camera plateau and prevented phone insertion.
    * v006 preserves the strong 2.8 mm lip + R18.0 mm gussets on the 3 non-camera corners, while carving
      an exact camera-plateau clearance pocket at (+X, +Y) (X=[12.0, 38.0], Y=[36.0, 79.6], R=12.0 mm,
      +0.4 mm extra insertion clearance over the original case) cleanly through the entire 4.20 mm rear frame!
  - Preserves ALL v005 verified specs: 13.50 mm total thickness (1.50 mm front lip, 4.20 mm rear lip),
    R1.05 mm outer-to-inner rounded Camera Control funnel (25.0 mm inner / 27.1 mm outer, 2.0 mm front beam),
    full top/bottom tactile edge rounding, and preloaded T2 bridging settings.
"""
from __future__ import annotations

import json
import math
import re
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
REVISION = "v006"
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
OUTER_X_WALL = 41.15

# Rear cutout (3 non-camera corners keep reinforced 2.8 mm lip + R18 corner gussets)
REAR_CUT_W = 72.3
REAR_CUT_H = 155.0
REAR_CUT_R = 18.0

# Camera Plateau clearance pocket at (+X, +Y) corner:
# Original case camera opening: X=[12.77, 37.61], Y=[36.89, 79.19], R=12.42 mm
# We expand outward by +0.4 mm on X_max/Y_max and tighten R to 12.0 mm for effortless phone insertion!
CAM_ISLAND_X_MIN = 12.0
CAM_ISLAND_X_MAX = 38.0
CAM_ISLAND_Y_MIN = 36.0
CAM_ISLAND_Y_MAX = 79.6
CAM_ISLAND_W = CAM_ISLAND_X_MAX - CAM_ISLAND_X_MIN   # 26.0 mm
CAM_ISLAND_H = CAM_ISLAND_Y_MAX - CAM_ISLAND_Y_MIN   # 43.6 mm
CAM_ISLAND_CX = (CAM_ISLAND_X_MIN + CAM_ISLAND_X_MAX) / 2.0  # 25.0 mm
CAM_ISLAND_CY = (CAM_ISLAND_Y_MIN + CAM_ISLAND_Y_MAX) / 2.0  # 57.8 mm
CAM_ISLAND_R = 12.0

# Front screen opening (matches original front lip 75.82 x 161.18 mm)
FRONT_CUT_W = 75.8
FRONT_CUT_H = 161.0
FRONT_CUT_R = 12.0

# Camera Control cutout below Power button (right wall X > 38.9, center Y = -30.76)
CAM_Y_CENTER = -30.76
CAM_OPEN_LEN = 25.0                     # Inner bore opening length (mm)
CAM_FRONT_BEAM_MIN = 2.0                # Inner front bridge beam height (mm)
CAM_FLARE_R = 1.05                      # Quarter-round outer-to-inner lead-in radius (mm)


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


def _add_rear_opening_sketch(extra_expand: float = 0.0) -> None:
    """Draw the unified rear opening: 3 corners with R18 gussets + (+X,+Y) camera plateau clearance."""
    RectangleRounded(
        REAR_CUT_W + 2.0 * extra_expand,
        REAR_CUT_H + 2.0 * extra_expand,
        radius=REAR_CUT_R + extra_expand,
    )
    with Locations((CAM_ISLAND_CX, CAM_ISLAND_CY)):
        RectangleRounded(
            CAM_ISLAND_W + 2.0 * extra_expand,
            CAM_ISLAND_H + 2.0 * extra_expand,
            radius=CAM_ISLAND_R + extra_expand,
            mode=Mode.ADD,
        )


def build_rear_extension_ring() -> trimesh.Trimesh:
    """Build smooth rounded rear bumper extension from Z = -4.50 down to Z_BACK_BOT = -7.874 mm,
    with full clearance for the (+X, +Y) camera plateau!
    """
    z_top = -4.50
    h = z_top - Z_BACK_BOT
    with BuildPart() as bp:
        with BuildSketch(Plane.XY.offset(Z_BACK_BOT)) as sk_out:
            RectangleRounded(OUTER_W, OUTER_H, radius=OUTER_R)
        extrude(sk_out.sketch, amount=h)

        with BuildSketch(Plane.XY.offset(Z_BACK_BOT - 1.0)) as sk_in:
            _add_rear_opening_sketch(extra_expand=0.0)
        extrude(sk_in.sketch, amount=h + 2.0, mode=Mode.SUBTRACT)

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
            try:
                fillet(bot_inner_edges, radius=1.0)
            except Exception:
                fillet(bot_inner_edges, radius=0.6)

    return _export_part_to_trimesh(bp.part)


def build_front_extension_ring() -> trimesh.Trimesh:
    """Build smooth rounded front screen bezel extension up to Z_FRONT_TOP = +5.626 mm."""
    z_bot = 4.35
    h = Z_FRONT_TOP - z_bot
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
    """Patch old 38.24 mm cutout and re-cut a 25.0 mm opening with R1.05 mm quarter-round
    outer-to-inner lead-in funnel (外導圓入內).
    """
    z_patch_bot = Z_PHONE_BACK - 0.8
    z_patch_top = Z_FRONT_TOP - 0.2
    patch_h = z_patch_top - z_patch_bot
    with BuildPart() as bp_patch:
        with Locations((40.05, CAM_Y_CENTER, (z_patch_bot + z_patch_top) / 2.0)):
            Box(2.20, 40.5, patch_h)
    m_patch = _export_part_to_trimesh(bp_patch.part)

    z_cut_top = Z_FRONT_TOP - CAM_FRONT_BEAM_MIN  # +3.626 mm -> 2.00 mm inner front beam
    z_cut_bot = Z_PHONE_BACK                      # -3.674 mm -> 4.20 mm rear wall
    cut_h = z_cut_top - z_cut_bot                 # 7.30 mm tall inner bore
    z_cut_mid = (z_cut_bot + z_cut_top) / 2.0

    x_flare_start = OUTER_X_WALL - CAM_FLARE_R    # 40.10 mm
    with BuildPart() as bp_bore:
        with BuildSketch(Plane.YZ.offset(37.5)) as sk_b:
            with Locations((CAM_Y_CENTER, z_cut_mid)):
                RectangleRounded(CAM_OPEN_LEN, cut_h, radius=2.5)
        extrude(sk_b.sketch, amount=(x_flare_start - 37.5) + 0.05)
    m_bore = _export_part_to_trimesh(bp_bore.part)

    n_steps = 10
    with BuildPart() as bp_flare:
        sketches = []
        for i in range(n_steps + 1):
            theta = (math.pi / 2.0) * (i / n_steps)
            x_pos = x_flare_start + CAM_FLARE_R * math.sin(theta)
            off = CAM_FLARE_R * (1.0 - math.cos(theta))
            with BuildSketch(Plane.YZ.offset(x_pos)) as sk_i:
                with Locations((CAM_Y_CENTER, z_cut_mid)):
                    RectangleRounded(CAM_OPEN_LEN + 2.0 * off, cut_h + 2.0 * off, radius=2.5 + off)
            sketches.append(sk_i.sketch)
        loft(sketches, ruled=True)
    m_flare = _export_part_to_trimesh(bp_flare.part)

    with BuildPart() as bp_exit:
        with BuildSketch(Plane.YZ.offset(OUTER_X_WALL - 0.03)) as sk_e:
            with Locations((CAM_Y_CENTER, z_cut_mid)):
                RectangleRounded(CAM_OPEN_LEN + 2.0 * CAM_FLARE_R, cut_h + 2.0 * CAM_FLARE_R, radius=2.5 + CAM_FLARE_R)
        extrude(sk_e.sketch, amount=1.80)
    m_exit = _export_part_to_trimesh(bp_exit.part)

    m_cut = trimesh.boolean.union([m_bore, m_flare, m_exit], engine="manifold")
    return m_patch, m_cut


def build_rear_backplate_cutter() -> trimesh.Trimesh:
    """Cut out original backplate (with 0.55 mm inner glass bevel) AND carve full-depth
    camera plateau clearance at (+X, +Y) so nothing ever touches the raised camera island!
    """
    z0 = Z_BACK_BOT - 1.0
    z_bevel_bot = Z_PHONE_BACK - 0.55
    z1 = Z_PHONE_BACK + 0.8

    # Main 3-corner rear cutout + inner glass bevel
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

    # Full-depth Camera Plateau clearance column at (+X, +Y) from Z_BACK_BOT - 1.0 up to Z_PHONE_BACK + 0.4
    with BuildPart() as bp_cam:
        with BuildSketch(Plane.XY.offset(z0)) as sk_cam:
            with Locations((CAM_ISLAND_CX, CAM_ISLAND_CY)):
                RectangleRounded(CAM_ISLAND_W, CAM_ISLAND_H, radius=CAM_ISLAND_R)
        extrude(sk_cam.sketch, amount=(Z_PHONE_BACK + 0.4) - z0)
    m_cam = _export_part_to_trimesh(bp_cam.part)

    return trimesh.boolean.union([m1, m2, m_cam], engine="manifold")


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


def _measure_right_wall_gap(mesh: trimesh.Trimesh, x_min: float, x_max: float) -> float:
    sec = mesh.section(plane_origin=[0.0, 0.0, 0.0], plane_normal=[0.0, 0.0, 1.0])
    assert sec is not None, "Failed to slice mesh at Z=0!"
    pts = sec.vertices
    sel = pts[(pts[:, 0] >= x_min) & (pts[:, 0] <= x_max) & (pts[:, 1] > -55.0) & (pts[:, 1] < -5.0)]
    ys = np.sort(sel[:, 1])
    return float(np.diff(ys).max()) if len(ys) > 1 else 0.0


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

    extended = trimesh.boolean.union([orig_mesh, rear_ring, front_ring, cam_patch], engine="manifold")
    bumper = trimesh.boolean.difference([extended, back_cutter, cam_cut], engine="manifold")

    comps = bumper.split(only_watertight=False)
    if len(comps) > 1:
        comps.sort(key=lambda c: c.volume, reverse=True)
        bumper = comps[0]

    assert bumper.is_watertight, "v006 bumper is not watertight!"
    total_z = float(bumper.extents[2])
    assert abs(total_z - 13.50) < 0.08, f"Expected total thickness 13.50 mm, got {total_z:.3f}"

    # Verify BOTH inner bore (25.0 mm) and outer flared mouth (~27.1 mm) at Z = 0
    inner_gap = _measure_right_wall_gap(bumper, 38.8, 39.6)
    outer_gap = _measure_right_wall_gap(bumper, 41.13, 41.17)
    assert abs(inner_gap - CAM_OPEN_LEN) < 0.5, f"Expected ~25.0 mm inner bore, got {inner_gap:.2f}"
    assert outer_gap >= inner_gap + 1.8, f"Expected outer-to-inner flare >= +1.8 mm, got inner={inner_gap:.2f}, outer={outer_gap:.2f}"

    # Verify ZERO volumetric interference with original camera plateau across the entire 4.2 mm rear frame!
    with BuildPart() as bp_probe:
        with BuildSketch(Plane.XY.offset(Z_BACK_BOT)) as sk_p:
            with Locations(((12.77 + 37.61) / 2.0, (36.89 + 79.19) / 2.0)):
                RectangleRounded(37.61 - 12.77, 79.19 - 36.89, radius=12.35)
        extrude(sk_p.sketch, amount=Z_PHONE_BACK - Z_BACK_BOT)
    cam_probe = _export_part_to_trimesh(bp_probe.part)
    overlap = trimesh.boolean.intersection([bumper, cam_probe], engine="manifold")
    overlap_vol = float(overlap.volume) if hasattr(overlap, "volume") and len(overlap.faces) > 0 else 0.0
    assert overlap_vol < 0.01, f"Camera plateau interference detected: {overlap_vol:.3f} mm^3!"

    # Verify inner front bridge beam (>= 2.0 mm) & rear wall (>= 4.2 mm) at Y = CAM_Y_CENTER
    sec_cam = bumper.section(plane_origin=[0.0, CAM_Y_CENTER, 0.0], plane_normal=[0.0, 1.0, 0.0])
    assert sec_cam is not None, "Failed to slice bumper at Y=CAM_Y_CENTER!"
    pts_cam = sec_cam.vertices
    r_cam_front = pts_cam[(pts_cam[:, 0] > 38.8) & (pts_cam[:, 0] < 40.1) & (pts_cam[:, 2] > 1.0)]
    r_cam_rear = pts_cam[(pts_cam[:, 0] > 38.8) & (pts_cam[:, 0] < 40.1) & (pts_cam[:, 2] < -1.0)]
    front_beam_z = float(r_cam_front[:, 2].max() - r_cam_front[:, 2].min()) if len(r_cam_front) > 1 else 0.0
    rear_wall_z = float(r_cam_rear[:, 2].max() - r_cam_rear[:, 2].min()) if len(r_cam_rear) > 1 else 0.0
    assert front_beam_z >= 1.95, f"Expected inner front bridge beam >= 2.0 mm, got {front_beam_z:.2f}"
    assert rear_wall_z >= 4.10, f"Expected inner rear wall >= 4.2 mm, got {rear_wall_z:.2f}"

    # Export Studio preview assets
    bumper.export(OUT_DIR / "model.stl")

    glb_mesh = bumper.copy()
    glb_mesh.apply_scale(0.001)
    glb_mesh.visual = trimesh.visual.ColorVisuals(
        mesh=glb_mesh,
        face_colors=np.tile(np.array([54, 62, 72, 255], dtype=np.uint8), (len(glb_mesh.faces), 1)),
    )
    scene = trimesh.Scene()
    scene.add_geometry(glb_mesh, node_name="iphone16plus_bumper_v006_cam_clear", geom_name="iphone16plus_bumper_v006_cam_clear")
    scene.export(OUT_DIR / "model.glb")

    # Package native Bambu Studio 3MF with Z_min = 0.0 & T2 bridging settings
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
                txt = data.decode("utf-8")
                txt = re.sub(
                    r'(objectid="12"[^>]*transform="1 0 0 0 1 0 0 0 1 [0-9.\-]+ [0-9.\-]+ )[0-9.\-]+(")',
                    rf'\g<1>{half_z:.4f}\2',
                    txt,
                )
                data = txt.encode("utf-8")
            elif item.filename == "Metadata/project_settings.config":
                cfg = json.loads(data.decode("utf-8"))
                cfg["enable_support"] = "0"
                cfg["bridge_flow"] = "0.85"
                cfg["bridge_speed"] = "30"
                cfg["thick_bridges"] = "0"
                cfg["wall_loops"] = "6"
                data = json.dumps(cfg, indent=4).encode("utf-8")
            elif item.filename == "Metadata/model_settings.config":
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
        "camera_plateau_clearance_mm": {
            "quadrant": "+X, +Y",
            "orig_camera_opening_x": [12.77, 37.61],
            "orig_camera_opening_y": [36.89, 79.19],
            "v006_clearance_x": [CAM_ISLAND_X_MIN, CAM_ISLAND_X_MAX],
            "v006_clearance_y": [CAM_ISLAND_Y_MIN, CAM_ISLAND_Y_MAX],
            "v006_corner_r": CAM_ISLAND_R,
            "zero_interference_verified": True,
        },
        "camera_control_cutout_mm": {
            "inner_bore_length": round(inner_gap, 2),
            "outer_flared_mouth_length": round(outer_gap, 2),
            "outer_to_inner_fillet_radius": CAM_FLARE_R,
            "inner_front_bridge_beam_z": round(front_beam_z, 2),
            "inner_rear_wall_z": round(rear_wall_z, 2),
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
            "camera_plateau_zero_interference": True,
            "camera_cutout_inner_25mm": abs(inner_gap - CAM_OPEN_LEN) < 0.5,
            "camera_cutout_outer_flared_round_in": outer_gap >= inner_gap + 1.8,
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
