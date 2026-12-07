#!/usr/bin/env python3
"""Generate:
  1. High-clarity annotated Exploded View of the P009 v006 Fit-Test Kit (`fit_test_exploded.png` + `fit_test_exploded.glb`)
  2. Single standard multi-object `.3mf` containing ALL 15 zero-support parts (`p009_all_parts_v006.3mf`),
     each as an independent named <object> pre-oriented flat on Z=0 for Bambu Studio.
"""
from __future__ import annotations

import math
import shutil
import zipfile
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFont
from build123d import (
    Box,
    BuildLine,
    BuildPart,
    BuildSketch,
    Locations,
    Mode,
    Plane,
    Polyline,
    Rectangle,
    extrude,
    loft,
    make_face,
)

import build_shelf as bs

ARTIFACT_DIR = Path("/home/nebula/.gemini/antigravity-cli/brain/3af44f5f-654c-4bf5-8aea-ba80c8c3cdc9")
FONT_PATH = "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc"


def build_fit_test_parts_separate() -> tuple[trimesh.Trimesh, trimesh.Trimesh, trimesh.Trimesh]:
    """Build the 3 exact 1:1 fit-test blocks separately (identical geometry to build_shelf.build_fit_test_coupon)."""
    # 1. Mini Deck Pocket Block (printed upside-down, pocket opens at Z = DECK_TOTAL_T)
    with BuildPart() as bp_pocket:
        with Locations((0.0, 0.0, bs.DECK_TOTAL_T / 2.0)):
            Box(44.0, 20.0, bs.DECK_TOTAL_T)
        pocket = bs._make_tapered_frustum_box(
            cx=0.0,
            cy=0.0,
            z0=bs.DECK_TOTAL_T - bs.TENON_POCKET_D,
            z1=bs.DECK_TOTAL_T + 0.5,
            wx0=bs.TENON_W_TIP + 0.15,
            wy0=bs.SIDE_T - 0.06,
            wx1=bs.TENON_W_ROOT + 0.30,
            wy1=bs.SIDE_T + 0.36,
        )
        bp_pocket.part -= pocket
    m_pocket = bs._export_part_to_trimesh(bp_pocket.part)

    # 2. Mini Side-Panel Tenon + Rear Half-Dovetail Pocket Block
    with BuildPart() as bp_tenon:
        with BuildSketch(Plane.XY):
            with Locations((0.0, 10.0)):
                Rectangle(42.0, 20.0)
            pts = [
                (-bs.TENON_W_ROOT / 2.0, 19.5),
                (bs.TENON_W_ROOT / 2.0, 19.5),
                (bs.TENON_W_TIP / 2.0, 20.0 + bs.TENON_H),
                (-bs.TENON_W_TIP / 2.0, 20.0 + bs.TENON_H),
            ]
            with BuildLine():
                Polyline(*pts, close=True)
            make_face(mode=Mode.ADD)
        extrude(amount=bs.SIDE_T)
        x_r = 21.0 + 0.5
        z_i = bs.SIDE_T + 0.5
        z_d = bs.SIDE_T - bs.REAR_ENGAGE - bs.CLEARANCE_WEDGE * 0.5
        with BuildPart() as rp:
            with BuildSketch(Plane.XZ.offset(0.5)):
                with BuildLine():
                    Polyline(
                        (21.0 - bs.REAR_BEAM_T - 0.35 - bs.CLEARANCE_WEDGE, z_i),
                        (x_r, z_i),
                        (x_r, z_d),
                        (21.0 - bs.REAR_BEAM_T - 0.35 - bs.CLEARANCE_WEDGE - bs.REAR_HOOK_FLARE, z_d),
                        close=True,
                    )
                make_face()
            with BuildSketch(Plane.XZ.offset(-bs.BOT_RAIL_H)):
                with BuildLine():
                    Polyline(
                        (21.0 - bs.REAR_BEAM_T - bs.CLEARANCE_WEDGE, z_i),
                        (x_r, z_i),
                        (x_r, z_d),
                        (21.0 - bs.REAR_BEAM_T - bs.CLEARANCE_WEDGE - bs.REAR_HOOK_FLARE, z_d),
                        close=True,
                    )
                make_face()
            loft()
        bp_tenon.part -= rp.part
    m_tenon = bs._export_part_to_trimesh(bp_tenon.part)

    # 3. Mini Rear Rail End Coupon
    with BuildPart() as bp_rail:
        with Locations((0.0, bs.BOT_RAIL_H / 2.0, bs.REAR_BEAM_T / 2.0)):
            Box(16.0, bs.BOT_RAIL_H, bs.REAR_BEAM_T)
        with BuildPart() as end_t:
            with BuildSketch(Plane.XZ.offset(0.0)):
                with BuildLine():
                    Polyline(
                        (8.0, 0.0),
                        (8.0 + bs.REAR_ENGAGE, 0.0),
                        (8.0 + bs.REAR_ENGAGE, bs.REAR_BEAM_T + bs.REAR_HOOK_FLARE + 0.35),
                        (8.0, bs.REAR_BEAM_T + 0.35),
                        close=True,
                    )
                make_face()
            with BuildSketch(Plane.XZ.offset(-bs.BOT_RAIL_H)):
                with BuildLine():
                    Polyline(
                        (8.0, 0.0),
                        (8.0 + bs.REAR_ENGAGE, 0.0),
                        (8.0 + bs.REAR_ENGAGE, bs.REAR_BEAM_T + bs.REAR_HOOK_FLARE),
                        (8.0, bs.REAR_BEAM_T),
                        close=True,
                    )
                make_face()
            loft()
        bp_rail.part += end_t.part
    m_rail = bs._export_part_to_trimesh(bp_rail.part)
    return m_pocket, m_tenon, m_rail


def render_exploded_view(
    m_pocket: trimesh.Trimesh,
    m_tenon: trimesh.Trimesh,
    m_rail: trimesh.Trimesh,
    out_png: Path,
    out_glb: Path,
) -> None:
    """Position the 3 test blocks in true mating exploded orientation and render a crisp annotated PNG + GLB."""
    # World frame for exploded view:
    # Center piece = Side-Panel Tenon Block standing upright:
    #   X_w = panel width (-21 .. +21), Y_w = panel thickness (-3.25 .. +3.25, inner face with slot at Y_w = -3.25 facing camera!),
    #   Z_w = height (0 .. 30.5, tenon at top Z=20..30.5)
    # Side block local: X in [-21, 21], Y in [0, 30.5], Z in [0(outer), 6.5(inner)]
    # Map: X_w = X, Y_w = 3.25 - Z (so inner face Z=6.5 is at Y_w = -3.25 facing front!), Z_w = Y
    T_tenon = np.array([
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 0.0, -1.0, bs.SIDE_T / 2.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ])
    w_tenon = bs._paint_mesh(m_tenon, [71, 85, 105, 255])  # Slate
    w_tenon.apply_transform(T_tenon)

    # Top piece = Deck Pocket Block flipped right-side-up (pocket opening at bottom!), hovering +24 mm above tenon tip!
    # Deck block local: X in [-22, 22], Y in [-10, 10], Z in [0(top), 14(pocket mouth)]
    # Flip 180 deg around X -> Z goes from 0 down to -14; shift Z up to +58 mm (so bottom is at Z=44, 13.5 mm above tenon tip 30.5)
    w_pocket = bs._paint_mesh(m_pocket, [37, 99, 235, 255])  # Crisp Architectural Blue
    w_pocket.apply_transform(trimesh.transformations.rotation_matrix(math.pi, [1, 0, 0]))
    w_pocket.apply_translation([0.0, 0.0, 58.0])

    # Bottom-Right piece = Rear Rail End Block positioned directly aligned with the inner rear half-dovetail slot,
    # pulled DOWN by -16 mm along Z (since BOT_RAIL slides into the bottom-open slot from below -> side drops onto rail!)
    # Rail local: X in [-8, +12] (hook at X=8..12), Y in [0, 11] (height), Z in [0(rear), 6.5..8.0(front)]
    # In world: rear edge of tenon is X_w = +21, inner face is Y_w = -3.25 (slot goes from Y_w=-3.25 to +0.75)
    # Wait: the rail's end tenon enters along +Y_w (from inner face -3.25 into +0.75) while rear face aligns with X_w = +21!
    # Rail local X=+8..+12 is the 4mm engagement -> map local X -> Y_w = -3.25 + (X - 8) => Y_w = X - 11.25!
    # Rail local Z=0 (rear) -> X_w = +21 - Z (so Z=0 at X_w=+21, Z=6.5 at X_w=+14.5, hook flares to X_w=+13.0!)
    # Rail local Y=0..11 -> Z_w = Y - 20.0 (exploded 20 mm BELOW Z=0 so you clearly see it slides UP into the bottom slot!)
    T_rail = np.array([
        [0.0, 0.0, -1.0, 21.0],
        [1.0, 0.0, 0.0, -11.25],
        [0.0, 1.0, 0.0, -21.0],
        [0.0, 0.0, 0.0, 1.0],
    ])
    w_rail = bs._paint_mesh(m_rail, [217, 119, 6, 255])  # Warm Amber/Bronze
    w_rail.apply_transform(T_rail)

    parts = {
        "1_deck_pocket": w_pocket,
        "2_side_tenon_and_slot": w_tenon,
        "3_rear_rail_end": w_rail,
    }
    bs._export_colored_scene_glb(parts, out_glb)

    # Render crisp orthographic 3/4 exploded diagram with PIL + proper backface culling + edge outlines
    W, H = 1400, 960
    img = Image.new("RGB", (W, H), (248, 250, 252))
    draw = ImageDraw.Draw(img)

    # View from front-right slightly elevated so BOTH the underside pocket, tenon, and inner half-dovetail slot are crystal clear!
    az, el = math.radians(32.0), math.radians(20.0)
    ca, sa, ce, se = math.cos(az), math.sin(az), math.cos(el), math.sin(el)

    all_v = np.vstack([m.vertices for m in parts.values()])
    center = np.array([6.0, -2.0, 18.0])
    scale = 7.4
    ox, oy = 600.0, 490.0

    def project(pts3: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        p = pts3 - center
        # Camera looking from -Y toward +Y, rotated by az around Z and el around X
        x1 = p[:, 0] * ca + p[:, 1] * sa
        y1 = -p[:, 0] * sa + p[:, 1] * ca
        z1 = p[:, 2]
        xp = x1
        yp = z1 * ce + y1 * se
        zp = -y1 * ce + z1 * se  # Larger zp = closer to camera
        return ox + xp * scale, oy - yp * scale, zp

    light = np.array([0.35, -0.75, 0.55])
    light /= np.linalg.norm(light)

    polys = []
    for m in parts.values():
        verts = m.vertices
        faces = m.faces
        px, py, pz = project(verts)
        fc = m.visual.face_colors[:, :3]
        v0, v1, v2 = verts[faces[:, 0]], verts[faces[:, 1]], verts[faces[:, 2]]
        norms = np.cross(v1 - v0, v2 - v0)
        nlen = np.linalg.norm(norms, axis=1, keepdims=True)
        norms = np.divide(norms, np.maximum(nlen, 1e-9))
        shade = np.clip(0.42 + 0.58 * np.abs(norms @ light), 0.30, 1.0)
        depth = pz[faces].mean(axis=1)

        for i in range(len(faces)):
            f = faces[i]
            pts = [(float(px[idx]), float(py[idx])) for idx in f]
            col = tuple(int(c) for c in np.clip(fc[i] * shade[i], 0, 255))
            polys.append((float(depth[i]), pts, col))

    # Draw dashed alignment guide lines BEFORE parts (or after)
    def draw_dashed_3d(p0: list[float], p1: list[float], color: tuple[int, int, int], width: int = 3) -> None:
        xs, ys, _ = project(np.array([p0, p1], dtype=float))
        x0, y0, x1, y1 = float(xs[0]), float(ys[0]), float(xs[1]), float(ys[1])
        steps = 12
        for k in range(0, steps, 2):
            t0, t1 = k / steps, min(1.0, (k + 1) / steps)
            draw.line(
                [(x0 + (x1 - x0) * t0, y0 + (y1 - y0) * t0), (x0 + (x1 - x0) * t1, y0 + (y1 - y0) * t1)],
                fill=color,
                width=width,
            )

    # Sort back-to-front (smaller zp = farther)
    polys.sort(key=lambda t: t[0])
    for _, pts, col in polys:
        draw.polygon(pts, fill=col)

    # Draw crisp feature edges on each part for CAD-manual clarity
    for m in parts.values():
        edges = m.face_adjacency_edges[m.face_adjacency_angles > math.radians(28.0)]
        px, py, _ = project(m.vertices)
        for e in edges:
            draw.line([(float(px[e[0]]), float(py[e[0]])), (float(px[e[1]]), float(py[e[1]]))], fill=(30, 41, 59), width=1)

    # Draw bright assembly arrows & dashed alignment axes
    draw_dashed_3d([-16.0, 0.0, 30.5], [-16.0, 0.0, 44.0], (37, 99, 235), width=3)
    draw_dashed_3d([+16.0, 0.0, 30.5], [+16.0, 0.0, 44.0], (37, 99, 235), width=3)
    draw_dashed_3d([+17.5, -3.25, -10.0], [+17.5, -3.25, 0.0], (217, 119, 6), width=3)

    # Load Traditional Chinese font
    font_title = ImageFont.truetype(FONT_PATH, 30)
    font_sub = ImageFont.truetype(FONT_PATH, 20)
    font_lbl = ImageFont.truetype(FONT_PATH, 21)
    font_desc = ImageFont.truetype(FONT_PATH, 17)

    # Header
    draw.text((36, 26), "P009 v006 測試件爆炸組裝圖（15 分鐘公差驗證）", fill=(15, 23, 42), font=font_title)
    draw.text((36, 66), "印完 3 小塊後照圖示方向壓緊，確認「零晃動斜度迫緊」手感沒問題再印主盤", fill=(71, 85, 105), font=font_sub)

    # Callout helper
    def draw_callout(anchor_3d: list[float], box_xy: tuple[int, int], accent: tuple[int, int, int], title: str, lines: list[str]) -> None:
        ax, ay, _ = project(np.array([anchor_3d], dtype=float))
        bx, by = box_xy
        draw.line([(float(ax[0]), float(ay[0])), (bx, by + 24)], fill=accent, width=3)
        draw.ellipse([float(ax[0]) - 5, float(ay[0]) - 5, float(ax[0]) + 5, float(ay[0]) + 5], fill=accent)
        box_w, box_h = 460, 36 + len(lines) * 26 + 14
        draw.rounded_rectangle([bx, by, bx + box_w, by + box_h], radius=10, fill=(255, 255, 255), outline=accent, width=2)
        draw.text((bx + 14, by + 10), title, fill=accent, font=font_lbl)
        for i, ln in enumerate(lines):
            draw.text((bx + 14, by + 42 + i * 25), ln, fill=(51, 65, 85), font=font_desc)

    draw_callout(
        [22.0, 0.0, 51.0],
        (895, 150),
        (37, 99, 235),
        "① 頂板凹槽塊（向下壓合）",
        [
            "• 模擬頂板底面的 11mm 深斜度凹槽",
            "• 對準下方梯形深榫垂直往下壓到底",
            "• 合格手感：最後 2~3mm 迫緊鎖死不晃",
        ],
    )
    draw_callout(
        [21.0, -3.25, 16.0],
        (895, 390),
        (51, 65, 85),
        "② 側框深榫＋隱藏斜槽塊（基準件）",
        [
            "• 上方：10.5mm 雙向斜度梯形深榫",
            "• 右緣：4mm 深 20.5° 隱藏半燕尾斜槽",
            "• 外側面保留 2.5mm 完整無縫家具面",
        ],
    )
    draw_callout(
        [21.0, -7.0, -16.0],
        (895, 630),
        (217, 119, 6),
        "③ 後橫樑端頭塊（由下往上滑入鎖死）",
        [
            "• 模擬一體成型 311mm 後橫樑的半燕尾端頭",
            "• 沿虛線方向滑入右側隱藏斜槽壓緊",
            "• 合格手感：滑到底迫緊、往側邊拉不開",
        ],
    )

    out_png.parent.mkdir(parents=True, exist_ok=True)
    img.save(out_png)


def export_multi_object_3mf(named_meshes: list[tuple[str, trimesh.Trimesh]], out_path: Path) -> None:
    """Export a 100% spec-compliant standard 3MF Core 1.2.3 archive with separate named <object> entries.

    Pure geometry 3MF (no fake Bambu Metadata/) so Bambu Studio imports all parts cleanly as separate objects
    with zero risk of A1 0500-4003 parse errors!
    """
    ns_core = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
    ET.register_namespace("", ns_core)
    model = ET.Element(f"{{{ns_core}}}model", {"unit": "millimeter", "xml:lang": "en-US"})
    resources = ET.SubElement(model, f"{{{ns_core}}}resources")
    build = ET.SubElement(model, f"{{{ns_core}}}build")

    for idx, (name, mesh) in enumerate(named_meshes, start=1):
        obj = ET.SubElement(resources, f"{{{ns_core}}}object", {"id": str(idx), "name": name, "type": "model"})
        mesh_el = ET.SubElement(obj, f"{{{ns_core}}}mesh")
        verts_el = ET.SubElement(mesh_el, f"{{{ns_core}}}vertices")
        for v in mesh.vertices:
            ET.SubElement(
                verts_el,
                f"{{{ns_core}}}vertex",
                {"x": f"{v[0]:.4f}", "y": f"{v[1]:.4f}", "z": f"{v[2]:.4f}"},
            )
        tris_el = ET.SubElement(mesh_el, f"{{{ns_core}}}triangles")
        for f in mesh.faces:
            ET.SubElement(
                tris_el,
                f"{{{ns_core}}}triangle",
                {"v1": str(int(f[0])), "v2": str(int(f[1])), "v3": str(int(f[2]))},
            )
        ET.SubElement(build, f"{{{ns_core}}}item", {"objectid": str(idx)})

    model_xml = '<?xml version="1.0" encoding="UTF-8"?>\n' + ET.tostring(model, encoding="unicode")

    content_types_xml = """<?xml version="1.0" encoding="UTF-8"?>
<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
  <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>
  <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>
</Types>
"""
    rels_xml = """<?xml version="1.0" encoding="UTF-8"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  <Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>
</Relationships>
"""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(out_path, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        zf.writestr("[Content_Types].xml", content_types_xml)
        zf.writestr("_rels/.rels", rels_xml)
        zf.writestr("3D/3dmodel.model", model_xml)


def main() -> None:
    # 1. Build all parts using build_shelf.py (exact v006 geometry!)
    m_pocket, m_tenon, m_rail = build_fit_test_parts_separate()
    deck_l = bs.build_deck_half(is_left=True)
    deck_r = bs.build_deck_half(is_left=False)
    side_l = bs.build_architectural_side_panel(is_left=True)
    side_r = bs.build_architectural_side_panel(is_left=False)
    top_rail = bs.build_rear_rail(bs.TOP_RAIL_H, taper_wider_at_top=True)
    bot_rail = bs.build_rear_rail(bs.BOT_RAIL_H, taper_wider_at_top=False)
    beam = bs.build_bridge_beam()
    key = bs.build_stacking_key()

    # 2. Render Annotated Exploded View PNG + GLB for the Fit-Test Kit
    exploded_png = bs.PREVIEW_DIR / "fit_test_exploded.png"
    exploded_glb = bs.OUT_DIR / "fit_test_exploded.glb"
    render_exploded_view(m_pocket, m_tenon, m_rail, exploded_png, exploded_glb)
    shutil.copy2(exploded_png, ARTIFACT_DIR / "p009_fit_test_exploded_v006.png")
    if bs.WIN_DOWNLOADS.exists():
        shutil.copy2(exploded_png, bs.WIN_DOWNLOADS / "p009_fit_test_exploded_v006.png")

    # 3. Lay out ALL 15 parts cleanly on Z=0 in 5 plate-sized non-overlapping zones inside ONE .3mf!
    named_parts: list[tuple[str, trimesh.Trimesh]] = []

    # Plate 0 zone (X: 0..120, Y: 0..40) — 3 Fit-Test Blocks
    named_parts.append(("00_fit_test_deck_pocket", bs._place_on_bed_z0(m_pocket, 0.0, 0.0)))
    named_parts.append(("00_fit_test_side_tenon", bs._place_on_bed_z0(m_tenon, 52.0, 0.0)))
    named_parts.append(("00_fit_test_rail_end", bs._place_on_bed_z0(m_rail, 102.0, 0.0)))

    # Plate 1 zone (X: 280..447, Y: 0..230) — Left Deck
    named_parts.append(("01_deck_left", bs._place_on_bed_z0(deck_l, 280.0, 0.0)))

    # Plate 2 zone (X: 560..718, Y: 0..230) — Right Deck
    named_parts.append(("02_deck_right", bs._place_on_bed_z0(deck_r, 560.0, 0.0)))

    # Plate 3 zone (X: 840..1070, Y: 0..248) — Left & Right Architectural Side Panels
    s1 = bs._place_on_bed_z0(side_l, 840.0, 0.0)
    s2 = bs._place_on_bed_z0(side_r, 840.0, s1.extents[1] + 3.0)
    named_parts.append(("03_side_panel_left", s1))
    named_parts.append(("03_side_panel_right", s2))

    # Plate 4 zone (X: 1120..1367, Y: 0..247) — 45-deg Rear Rails + Bridge Beams + 4 Stacking Keys
    rot45 = trimesh.transformations.rotation_matrix(math.radians(45.0), [0, 0, 1])
    inv_s2 = 1.0 / math.sqrt(2.0)

    def _rot45_part(mesh: trimesh.Trimesh, perp_off: float, along_off: float = 0.0) -> trimesh.Trimesh:
        c = mesh.copy()
        ctr = (c.bounds[0] + c.bounds[1]) / 2.0
        c.apply_translation([-ctr[0], -ctr[1], -c.bounds[0][2]])
        c.apply_transform(rot45)
        dx = along_off * inv_s2 - perp_off * inv_s2
        dy = along_off * inv_s2 + perp_off * inv_s2
        c.apply_translation([1244.0 + dx, 124.0 + dy, 0.0])
        return c

    named_parts.append(("04_rear_top_rail_311mm", _rot45_part(top_rail, -9.0)))
    named_parts.append(("04_rear_bot_rail_311mm", _rot45_part(bot_rail, +12.5)))
    named_parts.append(("04_bridge_beam_1", _rot45_part(beam, -29.0)))
    named_parts.append(("04_bridge_beam_2", _rot45_part(beam, +29.0)))
    for i in range(4):
        named_parts.append((f"04_stacking_key_{i+1}", _rot45_part(key, -42.0, -42.0 + i * 28.0)))

    out_3mf = bs.PRINT_DIR / "p009_all_parts_v006.3mf"
    export_multi_object_3mf(named_parts, out_3mf)
    if bs.WIN_DOWNLOADS.exists():
        shutil.copy2(out_3mf, bs.WIN_DOWNLOADS / "p009_all_parts_v006.3mf")

    print(f"OK: Exploded PNG -> {exploded_png}")
    print(f"OK: Exploded GLB -> {exploded_glb}")
    print(f"OK: All-in-one 3MF ({len(named_parts)} objects, {out_3mf.stat().st_size / 1024:.1f} KB) -> {out_3mf}")


if __name__ == "__main__":
    main()
