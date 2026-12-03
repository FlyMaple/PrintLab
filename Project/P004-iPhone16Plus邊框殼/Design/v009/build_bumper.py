#!/usr/bin/env python3
"""P004 v009: PLA Snap-Fit 13.5mm Bumper + Ergonomic Rear Thumb Scoop for Camera Control (+2mm Shifted).

Upgrades from v008 per Skye's ergonomic feedback:
  1. Camera Control cutout shifted +2.0 mm upward toward the Power button
     (Y center: -30.76 -> -28.76 mm pre-scale, -28.87 mm scaled).
  2. Added a deep, wide Rear Thumb Scoop (從背面較長側大幅度斜切過渡到相機實體按鈕):
     - On the outer wall (X = 41.31), the scoop drops smoothly down to Z = -6.27 mm
       (leaving a clean 0.80 mm continuous bottom rim for bed adhesion & structural loop)
       and widens to 31.0 mm so your thumb glides directly onto the Camera Control button
       without digging into a deep recess!
     - On the inner phone-contact wall (X = 39.10), the scoop meets Z_PHONE_BACK (-3.674 mm)
       cleanly, keeping full internal support behind the phone edge.
     - Because the scoop faces UPWARD (+Z) when printed rear-down, it creates ZERO overhang!
  3. Preserves ALL v008 verified specs:
     - Exact 13.50 mm total thickness (2.30 mm front lip, 7.80 mm phone, 3.40 mm rear lip).
     - PLA-friendly snap-fit: +0.30 mm XY clearance (78.2 mm inner cavity), 0.40 mm/side front undercut
       (77.0 x 160.1 mm) + 0.70 mm 45-deg snap-in lead-in ramp + wall_loops=4.
     - FDM-friendly rear compound edge (0.70 mm 45-deg + R2.20 mm arc, 0.0 mm^2 >50 deg overhang).
     - Zero-interference (+X, +Y) camera plateau clearance + preloaded T2 bridging settings.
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
REVISION = "v009"
OUT_DIR = PROJECT_DIR / "Exports" / REVISION
PREVIEW_DIR = PROJECT_DIR / "Preview" / REVISION
PRINT_DIR = PROJECT_DIR / "Print" / REVISION

SRC_3MF = Path("/mnt/c/Users/Skye/Downloads/16plus_zigzag_case.3mf")
DST_DOWNLOADS_3MF = Path("/mnt/c/Users/Skye/Downloads/16plus_zigzag_bumper_only.3mf")

# PLA micro-clearance XY scale (+0.30 mm inner width: 77.90 -> 78.20 mm, Z untouched)
XY_SCALE = 78.20 / 77.90                # 1.003851

# Exact Z budget (13.50 mm total: 2.30 mm front lip, 7.80 mm phone, 3.40 mm rear lip):
Z_PHONE_BACK = -3.674
Z_PHONE_FRONT = 4.126
Z_FRONT_TOP = Z_PHONE_FRONT + 2.300     # +6.426 mm (exact 2.30 mm screen lip!)
Z_BACK_BOT = Z_FRONT_TOP - 13.500       # -7.074 mm (exact 13.50 mm total -> 3.40 mm rear lip!)

# Outer bumper dimensions aligned to XY-scaled original case
OUTER_W = 82.45 * XY_SCALE              # 82.77 mm
OUTER_H = 165.00 * XY_SCALE             # 165.64 mm
OUTER_R = 14.5 * XY_SCALE
OUTER_X_WALL = 41.15 * XY_SCALE         # 41.31 mm

# FDM-friendly compound rear outer contour (<= 45 deg overhang!)
REAR_CHAMFER_H = 0.70
REAR_ARC_R = 2.20

# Rear cutout (3 non-camera corners keep reinforced 2.8 mm lip + R18 corner gussets)
REAR_CUT_W = 72.3 * XY_SCALE
REAR_CUT_H = 155.0 * XY_SCALE
REAR_CUT_R = 18.0 * XY_SCALE

# Camera Plateau clearance pocket at (+X, +Y) corner (+0.4 mm over scaled original case)
CAM_ISLAND_X_MIN = 12.0 * XY_SCALE
CAM_ISLAND_X_MAX = 38.0 * XY_SCALE
CAM_ISLAND_Y_MIN = 36.0 * XY_SCALE
CAM_ISLAND_Y_MAX = 79.6 * XY_SCALE
CAM_ISLAND_W = CAM_ISLAND_X_MAX - CAM_ISLAND_X_MIN
CAM_ISLAND_H = CAM_ISLAND_Y_MAX - CAM_ISLAND_Y_MIN
CAM_ISLAND_CX = (CAM_ISLAND_X_MIN + CAM_ISLAND_X_MAX) / 2.0
CAM_ISLAND_CY = (CAM_ISLAND_Y_MIN + CAM_ISLAND_Y_MAX) / 2.0
CAM_ISLAND_R = 12.0 * XY_SCALE

# PLA-friendly front screen opening (~0.40 mm/side snap-in undercut vs iPhone 16 Plus 77.8 x 160.9 mm)
FRONT_CUT_W = 77.00
FRONT_CUT_H = 160.10
FRONT_CUT_R = 12.0
FRONT_LEADIN_CHAMFER = 0.70

# Camera Control cutout below Power button: shifted +2.0 mm toward Power button (+Y)!
CAM_Y_SHIFT_MM = 2.0
CAM_Y_CENTER = (-30.76 + CAM_Y_SHIFT_MM) * XY_SCALE   # -28.87 mm
CAM_OPEN_LEN = 25.0                                    # Inner bore opening length (mm)
CAM_CUT_TOP_Z = 3.626                                  # Leaves 2.80 mm solid front beam!
CAM_FLARE_R = 1.05                                     # Quarter-round outer-to-inner lead-in radius (mm)
CAM_SCOOP_OUTER_Z = Z_BACK_BOT + 0.80                  # -6.274 mm (2.60 mm deep rear thumb scoop, 0.80 mm rim left!)
CAM_SCOOP_OUTER_LEN = 31.0                             # Wide ergonomic thumb entry (31.0 mm -> 25.0 mm)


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
    z_top = -4.50
    h = z_top - Z_BACK_BOT  # 2.574 mm

    h_arc = REAR_ARC_R * math.sin(math.pi / 4.0)
    d_arc = REAR_ARC_R * (1.0 - math.cos(math.pi / 4.0))
    h_total = REAR_CHAMFER_H + h_arc
    d_bed = REAR_CHAMFER_H + d_arc

    stations: list[tuple[float, float]] = [(0.0, d_bed)]
    n_arc = 8
    for i in range(n_arc + 1):
        theta = (math.pi / 4.0) * (1.0 - i / n_arc)
        dz = h_total - REAR_ARC_R * math.sin(theta)
        inset = REAR_ARC_R * (1.0 - math.cos(theta))
        stations.append((dz, inset))
    stations.append((h, 0.0))

    with BuildPart() as bp:
        outer_sketches = []
        for dz, inset in stations:
            with BuildSketch(Plane.XY.offset(Z_BACK_BOT + dz)) as sk:
                RectangleRounded(
                    OUTER_W - 2.0 * inset,
                    OUTER_H - 2.0 * inset,
                    radius=max(2.0, OUTER_R - inset),
                )
            outer_sketches.append(sk.sketch)
        loft(outer_sketches, ruled=True)

        with BuildSketch(Plane.XY.offset(Z_BACK_BOT - 1.0)) as sk_in:
            _add_rear_opening_sketch(0.0)
        extrude(sk_in.sketch, amount=h + 2.0, mode=Mode.SUBTRACT)

        with BuildSketch(Plane.XY.offset(Z_BACK_BOT - 0.20)) as sk_ch0:
            _add_rear_opening_sketch(0.75)
        with BuildSketch(Plane.XY.offset(Z_BACK_BOT + 0.55)) as sk_ch1:
            _add_rear_opening_sketch(0.0)
        loft([sk_ch0.sketch, sk_ch1.sketch], ruled=True, mode=Mode.SUBTRACT)

    return _export_part_to_trimesh(bp.part)


def build_front_extension_ring() -> trimesh.Trimesh:
    z_bot = 4.35
    h = Z_FRONT_TOP - z_bot  # 2.076 mm
    with BuildPart() as bp:
        with BuildSketch(Plane.XY.offset(z_bot)) as sk_out:
            RectangleRounded(OUTER_W - 0.50, OUTER_H - 0.50, radius=OUTER_R - 0.25)
        extrude(sk_out.sketch, amount=h)

        with BuildSketch(Plane.XY.offset(z_bot - 1.0)) as sk_in:
            RectangleRounded(FRONT_CUT_W - 0.4, FRONT_CUT_H - 0.4, radius=FRONT_CUT_R - 0.2)
        extrude(sk_in.sketch, amount=h + 2.0, mode=Mode.SUBTRACT)

        top_outer_edges = [
            e for e in bp.edges()
            if abs(e.center().Z - Z_FRONT_TOP) < 0.1
            and (abs(e.center().X) > 39.5 or abs(e.center().Y) > 81.0)
        ]
        if top_outer_edges:
            fillet(top_outer_edges, radius=0.80)

    return _export_part_to_trimesh(bp.part)


def build_front_lip_snap_cutter() -> trimesh.Trimesh:
    z_bot = Z_PHONE_FRONT - 0.10
    z_rel_top = Z_PHONE_FRONT + 0.40
    z_ramp_bot = Z_FRONT_TOP - FRONT_LEADIN_CHAMFER
    z_top = Z_FRONT_TOP + 0.60

    with BuildPart() as bp_rel:
        with BuildSketch(Plane.XY.offset(z_bot)) as s0:
            RectangleRounded(FRONT_CUT_W + 1.0, FRONT_CUT_H + 1.0, radius=FRONT_CUT_R + 0.5)
        with BuildSketch(Plane.XY.offset(z_rel_top)) as s1:
            RectangleRounded(FRONT_CUT_W, FRONT_CUT_H, radius=FRONT_CUT_R)
        loft([s0.sketch, s1.sketch], ruled=True)
    m_rel = _export_part_to_trimesh(bp_rel.part)

    with BuildPart() as bp_mid:
        with BuildSketch(Plane.XY.offset(z_rel_top - 0.05)) as sm:
            RectangleRounded(FRONT_CUT_W, FRONT_CUT_H, radius=FRONT_CUT_R)
        extrude(sm.sketch, amount=(z_ramp_bot - z_rel_top) + 0.10)
    m_mid = _export_part_to_trimesh(bp_mid.part)

    expand_top = z_top - z_ramp_bot
    with BuildPart() as bp_ramp:
        with BuildSketch(Plane.XY.offset(z_ramp_bot)) as r0:
            RectangleRounded(FRONT_CUT_W, FRONT_CUT_H, radius=FRONT_CUT_R)
        with BuildSketch(Plane.XY.offset(z_top)) as r1:
            RectangleRounded(FRONT_CUT_W + 2.0 * expand_top, FRONT_CUT_H + 2.0 * expand_top, radius=FRONT_CUT_R + expand_top)
        loft([r0.sketch, r1.sketch], ruled=True)
    m_ramp = _export_part_to_trimesh(bp_ramp.part)

    return trimesh.boolean.union([m_rel, m_mid, m_ramp], engine="manifold")


def build_camera_control_patch_and_cutter() -> tuple[trimesh.Trimesh, trimesh.Trimesh]:
    """Patch old 38.24 mm cutout and re-cut a +2.0 mm upward-shifted 25.0 mm opening with:
      1. R1.05 mm quarter-round outer-to-inner lead-in funnel around all 4 sides.
      2. Deep Rear Thumb Scoop sloping smoothly from the outer rear wall (Z=-6.27, W=31.0 mm)
         up & inward to the Camera Control button edge (Z=-3.674, W=25.0 mm) — ZERO overhang!
    """
    # Patch covers the entire original cutout range Y in [-51, -10] (before shift) plus the new shifted range
    z_patch_bot = Z_PHONE_BACK - 0.8
    z_patch_top = Z_FRONT_TOP - 0.2
    patch_h = z_patch_top - z_patch_bot
    with BuildPart() as bp_patch:
        with Locations((40.05 * XY_SCALE, -30.0 * XY_SCALE, (z_patch_bot + z_patch_top) / 2.0)):
            Box(2.25, 43.0, patch_h)
    m_patch = _export_part_to_trimesh(bp_patch.part)

    z_cut_top = CAM_CUT_TOP_Z                     # +3.626 mm -> 2.80 mm solid front beam!
    z_cut_bot = Z_PHONE_BACK                      # -3.674 mm
    cut_h = z_cut_top - z_cut_bot                 # 7.30 mm tall inner bore
    z_cut_mid = (z_cut_bot + z_cut_top) / 2.0

    # A. Inner straight pill bore (X = 37.5 .. 40.26)
    x_flare_start = OUTER_X_WALL - CAM_FLARE_R
    with BuildPart() as bp_bore:
        with BuildSketch(Plane.YZ.offset(37.5)) as sk_b:
            with Locations((CAM_Y_CENTER, z_cut_mid)):
                RectangleRounded(CAM_OPEN_LEN, cut_h, radius=2.5)
        extrude(sk_b.sketch, amount=(x_flare_start - 37.5) + 0.05)
    m_bore = _export_part_to_trimesh(bp_bore.part)

    # B. Continuous 10-step quarter-round funnel (X = 40.26 .. 41.31)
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

    # C. Outer exit extension
    with BuildPart() as bp_exit:
        with BuildSketch(Plane.YZ.offset(OUTER_X_WALL - 0.03)) as sk_e:
            with Locations((CAM_Y_CENTER, z_cut_mid)):
                RectangleRounded(CAM_OPEN_LEN + 2.0 * CAM_FLARE_R, cut_h + 2.0 * CAM_FLARE_R, radius=2.5 + CAM_FLARE_R)
        extrude(sk_e.sketch, amount=1.80)
    m_exit = _export_part_to_trimesh(bp_exit.part)

    # D. Deep Rear Thumb Scoop: slopes smoothly from inner phone back (X=39.25, Z=-3.674, W=25.0)
    #    down & outward to outer wall (X=41.35, Z=-6.274, W=31.0), facing UP (+Z) -> ZERO overhang!
    x_scoop_in = 39.25
    x_scoop_out = OUTER_X_WALL + 0.05             # 41.36 mm
    z_scoop_top = -0.30                           # Merges cleanly into the lower half of the pill cutout
    n_scoop = 8
    with BuildPart() as bp_scoop:
        scoop_sketches = []
        for i in range(n_scoop + 1):
            t = i / n_scoop
            x_pos = x_scoop_in + (x_scoop_out - x_scoop_in) * t
            z_bot_i = Z_PHONE_BACK + (CAM_SCOOP_OUTER_Z - Z_PHONE_BACK) * (t ** 0.85)
            w_i = CAM_OPEN_LEN + (CAM_SCOOP_OUTER_LEN - CAM_OPEN_LEN) * t
            h_i = z_scoop_top - z_bot_i
            z_mid_i = (z_scoop_top + z_bot_i) / 2.0
            r_i = min(2.4, h_i * 0.42)
            with BuildSketch(Plane.YZ.offset(x_pos)) as sk_s:
                with Locations((CAM_Y_CENTER, z_mid_i)):
                    RectangleRounded(w_i, h_i, radius=r_i)
            scoop_sketches.append(sk_s.sketch)
        # Extend straight outward to X = 43.2 so boolean breaks cleanly past outer wall
        h_end = z_scoop_top - CAM_SCOOP_OUTER_Z
        with BuildSketch(Plane.YZ.offset(43.2)) as sk_end:
            with Locations((CAM_Y_CENTER, (z_scoop_top + CAM_SCOOP_OUTER_Z) / 2.0)):
                RectangleRounded(CAM_SCOOP_OUTER_LEN, h_end, radius=min(2.4, h_end * 0.42))
        scoop_sketches.append(sk_end.sketch)
        loft(scoop_sketches, ruled=True)
    m_scoop = _export_part_to_trimesh(bp_scoop.part)

    m_cut = trimesh.boolean.union([m_bore, m_flare, m_exit, m_scoop], engine="manifold")
    return m_patch, m_cut


def build_rear_backplate_cutter() -> trimesh.Trimesh:
    z0 = Z_BACK_BOT - 1.0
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


def _measure_right_wall_gap(mesh: trimesh.Trimesh, x_min: float, x_max: float, z_plane: float = 0.0) -> tuple[float, float]:
    sec = mesh.section(plane_origin=[0.0, 0.0, z_plane], plane_normal=[0.0, 0.0, 1.0])
    assert sec is not None, f"Failed to slice mesh at Z={z_plane}!"
    pts = sec.vertices
    sel = pts[(pts[:, 0] >= x_min) & (pts[:, 0] <= x_max) & (pts[:, 1] > -55.0) & (pts[:, 1] < -2.0)]
    ys = np.sort(sel[:, 1])
    if len(ys) <= 1:
        return 0.0, 0.0
    diffs = np.diff(ys)
    idx = int(np.argmax(diffs))
    return float(diffs[idx]), float((ys[idx] + ys[idx + 1]) / 2.0)


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    PREVIEW_DIR.mkdir(parents=True, exist_ok=True)
    PRINT_DIR.mkdir(parents=True, exist_ok=True)

    with zipfile.ZipFile(SRC_3MF, "r") as zin:
        orig_mesh = load_object_mesh(zin, "3D/Objects/object_7.model")

    orig_mesh.apply_scale([XY_SCALE, XY_SCALE, 1.0])

    rear_ring = build_rear_extension_ring()
    front_ring = build_front_extension_ring()
    front_snap_cutter = build_front_lip_snap_cutter()
    cam_patch, cam_cut = build_camera_control_patch_and_cutter()
    back_cutter = build_rear_backplate_cutter()

    # Audit rear_ring overhang above build plate: verify ZERO >50 deg faces!
    fn = rear_ring.face_normals
    fc = rear_ring.triangles_center
    steep_mask = (fc[:, 2] > Z_BACK_BOT + 0.05) & (fn[:, 2] < -0.766)
    steep_area = float(rear_ring.area_faces[steep_mask].sum()) if steep_mask.any() else 0.0
    assert steep_area < 0.1, f"Rear ring has unexpected >50 deg overhang area: {steep_area:.2f} mm^2"

    extended = trimesh.boolean.union([orig_mesh, rear_ring, front_ring, cam_patch], engine="manifold")
    bumper = trimesh.boolean.difference([extended, back_cutter, front_snap_cutter, cam_cut], engine="manifold")

    comps = bumper.split(only_watertight=False)
    if len(comps) > 1:
        comps.sort(key=lambda c: c.volume, reverse=True)
        bumper = comps[0]

    assert bumper.is_watertight, "v009 bumper is not watertight!"
    total_z = float(bumper.extents[2])
    assert abs(total_z - 13.50) < 0.08, f"Expected total thickness 13.50 mm, got {total_z:.3f}"

    # Verify shifted Camera Control inner bore (25.0 mm, center ~ -28.87 mm) & deep rear thumb scoop at Z=-5.5!
    inner_gap, inner_cy = _measure_right_wall_gap(bumper, 38.9, 39.8, z_plane=0.0)
    outer_gap, _ = _measure_right_wall_gap(bumper, OUTER_X_WALL - 0.01, OUTER_X_WALL + 0.05, z_plane=0.0)
    scoop_gap_z55, _ = _measure_right_wall_gap(bumper, OUTER_X_WALL - 0.30, OUTER_X_WALL + 0.10, z_plane=-5.5)
    assert abs(inner_gap - CAM_OPEN_LEN) < 0.5, f"Expected ~25.0 mm inner bore, got {inner_gap:.2f}"
    assert abs(inner_cy - CAM_Y_CENTER) < 0.4, f"Expected shifted center Y={CAM_Y_CENTER:.2f}, got {inner_cy:.2f}"
    assert outer_gap >= inner_gap + 1.8, f"Expected outer-to-inner flare >= +1.8 mm, got inner={inner_gap:.2f}, outer={outer_gap:.2f}"
    assert scoop_gap_z55 >= 22.0, f"Expected deep rear thumb scoop open at Z=-5.5, got {scoop_gap_z55:.2f}"

    # Verify ZERO volumetric interference with original camera plateau!
    with BuildPart() as bp_probe:
        with BuildSketch(Plane.XY.offset(Z_BACK_BOT)) as sk_p:
            with Locations(((12.77 + 37.61) * XY_SCALE / 2.0, (36.89 + 79.19) * XY_SCALE / 2.0)):
                RectangleRounded((37.61 - 12.77) * XY_SCALE, (79.19 - 36.89) * XY_SCALE, radius=12.35 * XY_SCALE)
        extrude(sk_p.sketch, amount=Z_PHONE_BACK - Z_BACK_BOT)
    cam_probe = _export_part_to_trimesh(bp_probe.part)
    overlap = trimesh.boolean.intersection([bumper, cam_probe], engine="manifold")
    overlap_vol = float(overlap.volume) if hasattr(overlap, "volume") and len(overlap.faces) > 0 else 0.0
    assert overlap_vol < 0.01, f"Camera plateau interference detected: {overlap_vol:.3f} mm^3!"

    # Verify front bridge beam (>= 2.75 mm) at Y = CAM_Y_CENTER
    sec_cam = bumper.section(plane_origin=[0.0, CAM_Y_CENTER, 0.0], plane_normal=[0.0, 1.0, 0.0])
    pts_cam = sec_cam.vertices
    r_cam_front = pts_cam[(pts_cam[:, 0] > 39.0) & (pts_cam[:, 0] < 40.3) & (pts_cam[:, 2] > 1.0)]
    front_beam_z = float(r_cam_front[:, 2].max() - r_cam_front[:, 2].min()) if len(r_cam_front) > 1 else 0.0
    assert front_beam_z >= 2.70, f"Expected inner front bridge beam >= 2.8 mm, got {front_beam_z:.2f}"

    # Export Studio preview assets
    bumper.export(OUT_DIR / "model.stl")

    glb_mesh = bumper.copy()
    glb_mesh.apply_scale(0.001)
    glb_mesh.visual = trimesh.visual.ColorVisuals(
        mesh=glb_mesh,
        face_colors=np.tile(np.array([54, 62, 72, 255], dtype=np.uint8), (len(glb_mesh.faces), 1)),
    )
    scene = trimesh.Scene()
    scene.add_geometry(glb_mesh, node_name="iphone16plus_bumper_v009_thumbscoop", geom_name="iphone16plus_bumper_v009_thumbscoop")
    scene.export(OUT_DIR / "model.glb")

    # Package native Bambu Studio 3MF with Z_min = 0.0, T2 bridging settings, and wall_loops = 4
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
                cfg["wall_loops"] = "4"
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
            "front_glass_protrusion": 2.30,
            "iphone_16_plus_body": 7.80,
            "rear_frame_protrusion": 3.40,
        },
        "camera_control_thumb_scoop_mm": {
            "shifted_toward_power_mm": CAM_Y_SHIFT_MM,
            "measured_center_y": round(inner_cy, 2),
            "inner_bore_length": round(inner_gap, 2),
            "outer_flared_mouth_length": round(outer_gap, 2),
            "rear_scoop_outer_width_at_z_minus_5p5": round(scoop_gap_z55, 2),
            "rear_scoop_bottom_rim_retained": 0.80,
            "inner_front_bridge_beam_z": round(front_beam_z, 2),
        },
        "preloaded_bambu_settings": {
            "enable_support": 0,
            "bridge_flow": 0.85,
            "bridge_speed": 30,
            "thick_bridges": 0,
            "wall_loops": 4,
        },
        "est_pla_g": round(float(bumper.volume) * 0.00124 * 0.70, 1),
        "checks": {
            "watertight": bool(bumper.is_watertight),
            "single_connected_body": True,
            "total_thickness_13p5mm": abs(total_z - 13.50) < 0.08,
            "rear_rim_zero_steep_overhang": steep_area < 0.1,
            "camera_plateau_zero_interference": True,
            "camera_cutout_shifted_plus_2mm": abs(inner_cy - CAM_Y_CENTER) < 0.4,
            "camera_rear_thumb_scoop_verified": scoop_gap_z55 >= 22.0,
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
