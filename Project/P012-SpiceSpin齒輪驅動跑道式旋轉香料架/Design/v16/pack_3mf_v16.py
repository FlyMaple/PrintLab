"""Pack SpiceSpin Flat-8 v16 into a 3-plate Bambu Studio (.3mf) project.

Generates Exports/v16/SpiceSpin_v16_A1_3plates.3mf targeting Bambu Lab A1
(0.4 nozzle / Textured PEI Plate / 256x256 mm) with:
- Zero supports globally and per-object (enable_support = "0")
- Object-level outer brim (4 mm) ONLY on P6b_tslot_drive_pin; disabled elsewhere
- P1a/P1b 10% Gyroid + top_shell_layers=4; P6b/P7 4 wall_loops; T2 PLA bridging
- 3 collision-free plates strictly inside the 10..246 mm safe guardrail zone
- Top-down plate thumbnails inside Metadata/ and Preview/v16/plates_layout.png
"""
from __future__ import annotations

import json
import math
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
PARTS_DIR = PROJECT_DIR / "Exports" / "v16" / "parts"
EXPORT_DIR = PROJECT_DIR / "Exports" / "v16"
PREVIEW_DIR = PROJECT_DIR / "Preview" / "v16"
BASE_TEMPLATE_3MF = REPO_ROOT / "Runtime" / "poc" / "111.3mf"
OUT_3MF = EXPORT_DIR / "SpiceSpin_v16_A1_3plates.3mf"
OUT_LAYOUT_PNG = PREVIEW_DIR / "plates_layout.png"

BED_SIZE = 256.0
SAFE_MIN = 10.0
SAFE_MAX = 246.0
PLATE_PITCH_X = BED_SIZE * 1.2  # 307.2 mm: Bambu Studio multi-plate 2x2 grid pitch
MIN_CLEARANCE_MM = 2.0
INVALID_NAME_CHARS = set('<>:/\\|?*"')

NS_CORE = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
NS_PROD = "http://schemas.microsoft.com/3dmanufacturing/production/2015/06"
NS_BAMBU = "http://schemas.bambulab.com/package/2021"

PART_SPECS = {
    "P1a": {
        "file": "P1a_lower_base.stl",
        "label": "P1a_lower_base",
        "short": "P1a 下底座",
        "qty": 1,
        "color": (75, 101, 132),
        "wall_loops": 3,
        "brim_type": "no_brim",
        "brim_width": 0.0,
    },
    "P1b": {
        "file": "P1b_upper_track_deck.stl",
        "label": "P1b_upper_track_deck",
        "short": "P1b 上外框",
        "qty": 1,
        "color": (119, 156, 171),
        "wall_loops": 3,
        "brim_type": "no_brim",
        "brim_width": 0.0,
    },
    "P2": {
        "file": "P2_front_wheel_5star.stl",
        "label": "P2_front_wheel_5star",
        "short": "P2 撥輪",
        "qty": 1,
        "color": (232, 106, 66),
        "wall_loops": 3,
        "brim_type": "no_brim",
        "brim_width": 0.0,
    },
    "P5": {
        "file": "P5_flush_cover_inverted.stl",
        "label": "P5_flush_cover_inverted",
        "short": "P5 內蓋",
        "qty": 1,
        "color": (123, 104, 166),
        "wall_loops": 3,
        "brim_type": "no_brim",
        "brim_width": 0.0,
    },
    "P6a": {
        "file": "P6a_gravity_cup.stl",
        "label": "P6a_gravity_cup",
        "short": "P6a 重力杯",
        "qty": 8,
        "color": (222, 214, 198),
        "wall_loops": 3,
        "brim_type": "no_brim",
        "brim_width": 0.0,
    },
    "P6b": {
        "file": "P6b_tslot_drive_pin.stl",
        "label": "P6b_tslot_drive_pin",
        "short": "P6b 驅動銷(4mm Brim)",
        "qty": 8,
        "color": (233, 196, 106),
        "wall_loops": 4,
        "brim_type": "outer_only",
        "brim_width": 4.0,
    },
    "P7": {
        "file": "P7_flat_cclip_link.stl",
        "label": "P7_flat_cclip_link",
        "short": "P7 C扣連桿",
        "qty": 8,
        "color": (116, 198, 157),
        "wall_loops": 4,
        "brim_type": "no_brim",
        "brim_width": 0.0,
    },
}

PLATES = [
    {
        "id": 1,
        "name": "Plate 1 - P1a 下底座 + P6a x4",
        "items": [
            ("P1a", 95.0, 128.0),
            ("P6a", 212.0, 42.0),
            ("P6a", 212.0, 99.0),
            ("P6a", 212.0, 156.0),
            ("P6a", 212.0, 213.0),
        ],
    },
    {
        "id": 2,
        "name": "Plate 2 - P1b 上外框 + P6a x4",
        "items": [
            ("P1b", 95.0, 128.0),
            ("P6a", 212.0, 42.0),
            ("P6a", 212.0, 99.0),
            ("P6a", 212.0, 156.0),
            ("P6a", 212.0, 213.0),
        ],
    },
    {
        "id": 3,
        "name": "Plate 3 - P2 撥輪 + P5 內蓋 + P7 x8 + P6b x8",
        "items": [
            ("P2", 86.0, 170.0),
            ("P5", 203.0, 161.0),
            ("P7", 48.0, 19.0),
            ("P7", 48.0, 37.0),
            ("P7", 48.0, 55.0),
            ("P7", 48.0, 73.0),
            ("P7", 124.0, 19.0),
            ("P7", 124.0, 37.0),
            ("P7", 124.0, 55.0),
            ("P7", 124.0, 73.0),
            ("P6b", 176.0, 22.0),
            ("P6b", 203.0, 22.0),
            ("P6b", 230.0, 22.0),
            ("P6b", 176.0, 47.0),
            ("P6b", 203.0, 47.0),
            ("P6b", 230.0, 47.0),
            ("P6b", 176.0, 72.0),
            ("P6b", 230.0, 72.0),
        ],
    },
]


def load_centered_parts() -> dict[str, dict]:
    """Load, validate, and center all 7 STL meshes around (0, 0, 0)."""
    loaded = {}
    for code, spec in PART_SPECS.items():
        path = PARTS_DIR / spec["file"]
        tm = trimesh.load(str(path), force="mesh")
        assert tm.is_watertight, f"{code} STL 非水密: {path}"
        assert int((tm.area_faces < 1e-8).sum()) == 0, f"{code} STL 含零面積面"
        bmin, bmax = tm.bounds
        center = 0.5 * (bmin + bmax)
        tm.vertices = tm.vertices - center
        dims = tm.bounds[1] - tm.bounds[0]
        # Sample surface densely for accurate 2D XY silhouette clearance verification
        pts_sample, _ = trimesh.sample.sample_surface_even(tm, 2500)
        xy_pts = np.vstack([tm.vertices[:, :2], pts_sample[:, :2]])
        loaded[code] = {
            **spec,
            "code": code,
            "tm": tm,
            "dims": dims,
            "half_z": float(dims[2]) * 0.5,
            "xy_pts": xy_pts,
        }
    return loaded


def verify_plate_layouts(parts: dict[str, dict]) -> list[dict]:
    """Verify part counts, 10..246 mm guardrails, and pairwise XY clearance."""
    counts = {code: 0 for code in PART_SPECS}
    summaries = []
    for plate in PLATES:
        placed = []
        min_pair_clear = float("inf")
        min_margin_wall = float("inf")
        for code, px, py in plate["items"]:
            counts[code] += 1
            p = parts[code]
            brim = p["brim_width"]
            hx = float(p["dims"][0]) * 0.5 + brim
            hy = float(p["dims"][1]) * 0.5 + brim
            x0, x1 = px - hx, px + hx
            y0, y1 = py - hy, py + hy
            assert x0 >= SAFE_MIN and x1 <= SAFE_MAX, (
                f"Plate {plate['id']} {code}@({px},{py}) X={x0:.2f}..{x1:.2f} 超出 {SAFE_MIN}..{SAFE_MAX}"
            )
            assert y0 >= SAFE_MIN and y1 <= SAFE_MAX, (
                f"Plate {plate['id']} {code}@({px},{py}) Y={y0:.2f}..{y1:.2f} 超出 {SAFE_MIN}..{SAFE_MAX}"
            )
            min_margin_wall = min(min_margin_wall, x0 - SAFE_MIN, SAFE_MAX - x1, y0 - SAFE_MIN, SAFE_MAX - y1)
            placed.append((code, px, py, brim, p["xy_pts"] + np.array([px, py])))

        for i in range(len(placed)):
            c1, x1, y1, b1, pts1 = placed[i]
            for j in range(i + 1, len(placed)):
                c2, x2, y2, b2, pts2 = placed[j]
                raw_d = float(cdist(pts1, pts2).min())
                clear = raw_d - b1 - b2
                min_pair_clear = min(min_pair_clear, clear)
                assert clear >= MIN_CLEARANCE_MM, (
                    f"Plate {plate['id']} {c1}@({x1},{y1}) vs {c2}@({x2},{y2}) "
                    f"含 Brim 淨間距僅 {clear:.2f} mm (< {MIN_CLEARANCE_MM} mm)"
                )
        summaries.append({
            "plate": plate["id"],
            "count": len(plate["items"]),
            "min_guardrail_margin_mm": round(min_margin_wall, 2),
            "min_pairwise_clearance_mm": round(min_pair_clear, 2),
        })

    for code, spec in PART_SPECS.items():
        assert counts[code] == spec["qty"], f"{code} 數量不符: {counts[code]} != {spec['qty']}"
    assert sum(counts.values()) == 28
    return summaries


def append_mesh_object_lines(lines: list[str], oid: int, tm: trimesh.Trimesh, obj_uuid: str) -> None:
    """Append an embedded centered mesh object directly into 3D/3dmodel.model."""
    lines.extend([
        f'  <object id="{oid}" p:UUID="{obj_uuid}" type="model">',
        '   <mesh>',
        '    <vertices>',
    ])
    for vx, vy, vz in tm.vertices:
        lines.append(f'     <vertex x="{vx:.6f}" y="{vy:.6f}" z="{vz:.6f}"/>')
    lines.append('    </vertices>')
    lines.append('    <triangles>')
    for f0, f1, f2 in tm.faces:
        lines.append(f'     <triangle v1="{int(f0)}" v2="{int(f1)}" v3="{int(f2)}"/>')
    lines.extend([
        '    </triangles>',
        '   </mesh>',
        '  </object>',
    ])


def build_project_settings(base_bytes: bytes) -> bytes:
    """Configure A1 0.4 nozzle / 0.20mm Standard / 0-support / T2 PLA bridging."""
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
    ps["sparse_infill_density"] = "15%"
    ps["sparse_infill_pattern"] = "gyroid"
    # 3d-hub SSOT: bambu-a1-pla-bridging.md (Winner T2)
    ps["bridge_flow"] = "0.85"
    ps["bridge_speed"] = ["30"]
    ps["thick_bridges"] = "0"
    ps["enable_overhang_bridge_fan"] = ["1"] * n_fil
    ps["overhang_fan_speed"] = ["100"] * n_fil
    return json.dumps(ps, indent=4, ensure_ascii=False).encode("utf-8")


def render_plate_thumbnail(plate: dict, parts: dict[str, dict], size: int) -> bytes:
    """Render a top-down RGBA PNG thumbnail for Metadata/plate_K.png."""
    import io

    img = Image.new("RGBA", (size, size), (242, 245, 249, 255))
    draw = ImageDraw.Draw(img, "RGBA")
    pad = int(size * 0.06)
    bed_px = size - 2 * pad
    scale = bed_px / BED_SIZE

    def to_px(x_mm: float, y_mm: float) -> tuple[float, float]:
        return (pad + x_mm * scale, size - pad - y_mm * scale)

    draw.rectangle([pad, pad, size - pad, size - pad], fill=(255, 255, 255, 255), outline=(140, 152, 168, 255), width=max(1, size // 200))
    gx0, gy1 = to_px(SAFE_MIN, SAFE_MIN)
    gx1, gy0 = to_px(SAFE_MAX, SAFE_MAX)
    draw.rectangle([gx0, gy0, gx1, gy1], outline=(205, 214, 226, 255), width=max(1, size // 256))

    for code, px, py in plate["items"]:
        p = parts[code]
        tm = p["tm"]
        brim = p["brim_width"]
        col = p["color"]
        if brim > 0:
            bx0, by1 = to_px(px - p["dims"][0] * 0.5 - brim, py - p["dims"][1] * 0.5 - brim)
            bx1, by0 = to_px(px + p["dims"][0] * 0.5 + brim, py + p["dims"][1] * 0.5 + brim)
            draw.ellipse([bx0, by0, bx1, by1], fill=(233, 196, 106, 95), outline=(196, 145, 28, 210), width=max(1, size // 256))
        # Draw top-projected silhouette via XY mesh bounds / triangles sampled cleanly
        pts_xy = p["xy_pts"] + np.array([px, py])
        # Paint XY footprint quickly using scaled dot stamps / triangle faces for clear silhouette
        verts_xy = tm.vertices[:, :2] + np.array([px, py])
        step = max(1, len(tm.faces) // 1600)
        for tri in tm.faces[::step]:
            poly = [to_px(float(verts_xy[v, 0]), float(verts_xy[v, 1])) for v in tri]
            draw.polygon(poly, fill=(*col, 235))
        # Crisp center bbox outline for thin parts
        if len(pts_xy) > 0:
            min_x, min_y = pts_xy.min(axis=0)
            max_x, max_y = pts_xy.max(axis=0)
            ox0, oy1 = to_px(float(min_x), float(min_y))
            ox1, oy0 = to_px(float(max_x), float(max_y))
            if code in ("P6b", "P6a"):
                draw.ellipse([ox0, oy0, ox1, oy1], outline=(40, 48, 60, 180), width=1)
            else:
                draw.rectangle([ox0, oy0, ox1, oy1], outline=(40, 48, 60, 90), width=1)

    buf = io.BytesIO()
    img.save(buf, format="PNG")
    return buf.getvalue()


def render_plates_overview(parts: dict[str, dict], summaries: list[dict]) -> None:
    """Render high-resolution 3-plate top-down overview PNG to Preview/v15/plates_layout.png."""
    import sys

    sys.path.insert(0, str(PROJECT_DIR / "Design" / "v11"))
    import render_exploded_v11 as r11

    card_w, top_h, bot_h = 620, 130, 120
    gap = 36
    W = 3 * card_w + 4 * gap
    H = top_h + card_w + bot_h
    canvas = Image.new("RGB", (W, H), (245, 247, 250))
    draw = ImageDraw.Draw(canvas, "RGBA")

    f_title = r11.load_font(34)
    f_sub = r11.load_font(20)
    f_h2 = r11.load_font(23)
    f_small = r11.load_font(16)

    draw.text((gap, 28), "SpiceSpin Flat-8 v16 — Bambu Lab A1 三盤精準排盤圖（7 種 / 共 28 件）", fill=(24, 33, 47), font=f_title)
    draw.text(
        (gap, 74),
        "全機 0 支撐｜P1a 骨架底座＋P1b 42mm 暗腔 (10% Gyroid / 頂4層)｜僅 P6b 開 4 mm Brim｜PLA T2 橋接",
        fill=(78, 92, 110),
        font=f_sub,
    )

    for idx, plate in enumerate(PLATES):
        x_card = gap + idx * (card_w + gap)
        y_card = top_h
        draw.rounded_rectangle([x_card, y_card, x_card + card_w, y_card + card_w], radius=14, fill=(255, 255, 255), outline=(210, 218, 228), width=2)

        bed_pad = 42
        bed_px = card_w - 2 * bed_pad
        scale = bed_px / BED_SIZE

        def p2px(xmm: float, ymm: float) -> tuple[float, float]:
            return (x_card + bed_pad + xmm * scale, y_card + card_w - bed_pad - ymm * scale)

        # Bed & 10..246 safe region
        draw.rectangle([x_card + bed_pad, y_card + bed_pad, x_card + card_w - bed_pad, y_card + card_w - bed_pad], fill=(248, 250, 252), outline=(120, 132, 148), width=2)
        gx0, gy1 = p2px(SAFE_MIN, SAFE_MIN)
        gx1, gy0 = p2px(SAFE_MAX, SAFE_MAX)
        draw.rectangle([gx0, gy0, gx1, gy1], outline=(192, 204, 218), width=2)

        for code, px, py in plate["items"]:
            p = parts[code]
            tm = p["tm"]
            brim = p["brim_width"]
            col = p["color"]
            if brim > 0:
                bx0, by1 = p2px(px - p["dims"][0] * 0.5 - brim, py - p["dims"][1] * 0.5 - brim)
                bx1, by0 = p2px(px + p["dims"][0] * 0.5 + brim, py + p["dims"][1] * 0.5 + brim)
                draw.ellipse([bx0, by0, bx1, by1], fill=(233, 196, 106, 105), outline=(194, 140, 24, 230), width=2)

            verts_xy = tm.vertices[:, :2] + np.array([px, py])
            for tri in tm.faces:
                poly = [p2px(float(verts_xy[v, 0]), float(verts_xy[v, 1])) for v in tri]
                draw.polygon(poly, fill=(*col, 245))

            cx_px, cy_px = p2px(px, py)
            lbl = code
            tw, th = draw.textbbox((0, 0), lbl, font=f_small)[2:]
            tcol = (24, 32, 42) if sum(col) > 460 else (255, 255, 255)
            if code in ("P6b", "P7"):
                draw.rounded_rectangle([cx_px - tw * 0.65, cy_px - th * 0.65, cx_px + tw * 0.65, cy_px + th * 0.65], radius=4, fill=(255, 255, 255, 205))
                tcol = (24, 32, 42)
            draw.text((cx_px - tw / 2, cy_px - th / 2 - 1), lbl, fill=tcol, font=f_small)

        s = summaries[idx]
        draw.text((x_card + 4, y_card + card_w + 14), plate["name"], fill=(24, 33, 47), font=f_h2)
        draw.text(
            (x_card + 4, y_card + card_w + 48),
            f"件數 {s['count']} 件｜最小邊界餘裕 {s['min_guardrail_margin_mm']:.1f} mm｜最小件距(含Brim) {s['min_pairwise_clearance_mm']:.1f} mm",
            fill=(88, 100, 118),
            font=f_small,
        )

    canvas.save(str(OUT_LAYOUT_PNG))


def build_3mf() -> tuple[list[dict], dict[str, dict]]:
    """Assemble the complete Bambu Studio multi-plate 3MF archive."""
    parts = load_centered_parts()
    summaries = verify_plate_layouts(parts)
    render_plates_overview(parts, summaries)

    with zipfile.ZipFile(BASE_TEMPLATE_3MF) as z_base:
        base_project_settings = z_base.read("Metadata/project_settings.config")
        base_slice_info = z_base.read("Metadata/slice_info.config")

    ordered_codes = ["P1a", "P1b", "P2", "P5", "P6a", "P6b", "P7"]
    code_to_obj_id = {c: i + 1 for i, c in enumerate(ordered_codes)}
    code_to_uuid = {c: str(uuid.uuid5(uuid.NAMESPACE_DNS, f"spicespin-v15-{c}")) for c in ordered_codes}

    # Build single-file 3D/3dmodel.model (unique object id="1..7") and Metadata/model_settings.config
    model_lines = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        f'<model unit="millimeter" xml:lang="en-US" xmlns="{NS_CORE}" '
        f'xmlns:BambuStudio="{NS_BAMBU}" xmlns:p="{NS_PROD}" requiredextensions="p">',
        ' <metadata name="Application">BambuStudio-02.09.02.62</metadata>',
        ' <metadata name="BambuStudio:3mfVersion">1</metadata>',
        ' <metadata name="Title">SpiceSpin Flat-8 v16 (Bambu Lab A1 3 Plates)</metadata>',
        ' <resources>',
    ]
    for code in ordered_codes:
        append_mesh_object_lines(model_lines, code_to_obj_id[code], parts[code]["tm"], code_to_uuid[code])
    model_lines.append(' </resources>')
    model_lines.append(f' <build p:UUID="{uuid.uuid5(uuid.NAMESPACE_DNS, "spicespin-v15-build")}">')

    ms_lines = ['<?xml version="1.0" encoding="UTF-8"?>', '<config>']
    for code in ordered_codes:
        p = parts[code]
        oid = code_to_obj_id[code]
        fcount = len(p["tm"].faces)
        u_part = str(uuid.uuid5(uuid.NAMESPACE_DNS, f"spicespin-v16-part-{code}"))
        obj_infill = "10%" if code in ("P1a", "P1b") else "15%"
        obj_top_layers = "4" if code in ("P1a", "P1b") else "5"
        ms_lines.extend([
            f'  <object id="{oid}">',
            f'    <metadata key="name" value="{p["label"]}"/>',
            '    <metadata key="extruder" value="1"/>',
            '    <metadata key="enable_support" value="0"/>',
            f'    <metadata key="brim_type" value="{p["brim_type"]}"/>',
            f'    <metadata key="brim_width" value="{int(p["brim_width"])}"/>',
            '    <metadata key="brim_object_gap" value="0.1"/>',
            f'    <metadata key="wall_loops" value="{p["wall_loops"]}"/>',
            f'    <metadata key="sparse_infill_density" value="{obj_infill}"/>',
            f'    <metadata key="top_shell_layers" value="{obj_top_layers}"/>',
            f'    <metadata face_count="{fcount}"/>',
            f'    <part id="1" subtype="normal_part" uuid="{u_part}">',
            f'      <metadata key="name" value="{p["label"]}"/>',
            '      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>',
            f'      <mesh_stat face_count="{fcount}" edges_fixed="0" degenerate_facets="0" facets_removed="0" facets_reversed="0" backwards_edges="0"/>',
            '    </part>',
            '  </object>',
        ])

    inst_counter = {c: 0 for c in ordered_codes}
    identify_id = 100
    assemble_lines = ['  <assemble>']
    plate_thumbs: dict[str, bytes] = {}
    filament_seq: dict[str, dict] = {}

    for plate in PLATES:
        pid = plate["id"]
        col = (pid - 1) % 2
        row = (pid - 1) // 2
        origin_x = col * PLATE_PITCH_X
        origin_y = -row * PLATE_PITCH_X
        plate_thumbs[f"Metadata/plate_{pid}.png"] = render_plate_thumbnail(plate, parts, 512)
        plate_thumbs[f"Metadata/plate_{pid}_small.png"] = render_plate_thumbnail(plate, parts, 128)
        filament_seq[f"plate_{pid}"] = {"nozzle_sequence": [], "optimal_assignment": [], "sequence": []}

        ms_lines.extend([
            '  <plate>',
            f'    <metadata key="plater_id" value="{pid}"/>',
            f'    <metadata key="plater_name" value="{plate["name"]}"/>',
            '    <metadata key="locked" value="false"/>',
            '    <metadata key="filament_map_mode" value="Auto For Flush"/>',
            f'    <metadata key="thumbnail_file" value="Metadata/plate_{pid}.png"/>',
            f'    <metadata key="thumbnail_no_light_file" value="Metadata/plate_{pid}.png"/>',
            f'    <metadata key="top_file" value="Metadata/plate_{pid}.png"/>',
            f'    <metadata key="pick_file" value="Metadata/plate_{pid}_small.png"/>',
        ])

        for code, px, py in plate["items"]:
            oid = code_to_obj_id[code]
            iid = inst_counter[code]
            inst_counter[code] += 1
            hz = parts[code]["half_z"]
            wx = origin_x + px
            wy = origin_y + py
            u_item = str(uuid.uuid5(uuid.NAMESPACE_DNS, f"spicespin-v15-item-{identify_id}"))
            model_lines.append(
                f'  <item objectid="{oid}" p:UUID="{u_item}" transform="1 0 0 0 1 0 0 0 1 {wx:.6f} {wy:.6f} {hz:.6f}" printable="1"/>'
            )
            ms_lines.extend([
                '    <model_instance>',
                f'      <metadata key="object_id" value="{oid}"/>',
                f'      <metadata key="instance_id" value="{iid}"/>',
                f'      <metadata key="identify_id" value="{identify_id}"/>',
                '    </model_instance>',
            ])
            ax = px - BED_SIZE * 0.5
            ay = py - BED_SIZE * 0.5
            assemble_lines.append(
                f'   <assemble_item object_id="{oid}" instance_id="{iid}" transform="1 0 0 0 1 0 0 0 1 {ax:.6f} {ay:.6f} {hz:.6f}" offset="0 0 0" />'
            )
            identify_id += 1
        ms_lines.append('  </plate>')

    assemble_lines.append('  </assemble>')
    ms_lines.extend(assemble_lines)
    ms_lines.append('</config>')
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

    cut_xml = ['<?xml version="1.0" encoding="utf-8"?>', '<objects>']
    for oid in range(1, len(ordered_codes) + 1):
        cut_xml.extend([
            f' <object id="{oid}">',
            '  <cut_id id="0" check_sum="1" connectors_cnt="0"/>',
            ' </object>',
        ])
    cut_xml.append('</objects>')

    with zipfile.ZipFile(OUT_3MF, "w", compression=zipfile.ZIP_DEFLATED) as z_out:
        z_out.writestr("[Content_Types].xml", content_types.encode("utf-8"))
        z_out.writestr("_rels/.rels", root_rels.encode("utf-8"))
        z_out.writestr("3D/3dmodel.model", "\n".join(model_lines).encode("utf-8"))
        z_out.writestr("Metadata/project_settings.config", build_project_settings(base_project_settings))
        z_out.writestr("Metadata/model_settings.config", "\n".join(ms_lines).encode("utf-8"))
        z_out.writestr("Metadata/slice_info.config", base_slice_info)
        z_out.writestr("Metadata/cut_information.xml", "\n".join(cut_xml).encode("utf-8"))
        z_out.writestr("Metadata/filament_sequence.json", json.dumps(filament_seq, separators=(",", ":")).encode("utf-8"))
        for path_k, img_bytes in plate_thumbs.items():
            z_out.writestr(path_k, img_bytes)

    return summaries, parts


def verify_3mf_archive(path: Path, parts: dict[str, dict]) -> dict:
    """Round-trip verify XML, JSON, unique embedded meshes, safe names, 2x2 grid coords, and no gcode."""
    ordered_codes = ["P1a", "P1b", "P2", "P5", "P6a", "P6b", "P7"]
    with zipfile.ZipFile(path) as z:
        names = set(z.namelist())
        assert not any(n.endswith(".gcode") for n in names), "Editable 3MF must not contain gcode"
        for req in ("3D/3dmodel.model", "Metadata/project_settings.config", "Metadata/model_settings.config"):
            assert req in names, f"Missing {req}"

        ps = json.loads(z.read("Metadata/project_settings.config").decode("utf-8"))
        assert ps["printer_model"] == "Bambu Lab A1"
        assert ps["enable_support"] == "0"
        assert ps["brim_type"] == "no_brim"
        assert ps["bridge_flow"] == "0.85"
        assert ps["bridge_speed"] == ["30"]
        assert ps["thick_bridges"] == "0"

        model_xml = ET.fromstring(z.read("3D/3dmodel.model"))
        for md in model_xml.findall(f"./{{{NS_CORE}}}metadata"):
            if md.get("name") == "Title":
                title_val = md.text or ""
                assert not (INVALID_NAME_CHARS & set(title_val)), f"Title 含非法字元: {title_val}"

        objs = model_xml.findall(f"./{{{NS_CORE}}}resources/{{{NS_CORE}}}object")
        assert len(objs) == 7, f"Expected 7 embedded objects, got {len(objs)}"
        seen_vcounts = set()
        for idx, obj in enumerate(objs):
            assert obj.get("id") == str(idx + 1), f"Unexpected object id {obj.get('id')}"
            verts = obj.findall(f"./{{{NS_CORE}}}mesh/{{{NS_CORE}}}vertices/{{{NS_CORE}}}vertex")
            expected_v = len(parts[ordered_codes[idx]]["tm"].vertices)
            assert len(verts) == expected_v, f"{ordered_codes[idx]} 頂點數不符: {len(verts)} != {expected_v}"
            seen_vcounts.add(len(verts))
        assert len(seen_vcounts) == 7, "存在重複幾何體!"

        items = model_xml.findall(f".//{{{NS_CORE}}}item")
        assert len(items) == 28, f"Expected 28 build items, got {len(items)}"
        item_coords = []
        for it in items:
            t = [float(v) for v in it.get("transform", "").split()]
            assert len(t) == 12
            item_coords.append((t[9], t[10], t[11]))

        ms_xml = ET.fromstring(z.read("Metadata/model_settings.config"))
        plates = ms_xml.findall("./plate")
        assert len(plates) == 3, f"Expected 3 plates, got {len(plates)}"

        expected_bounds = {
            1: (SAFE_MIN, SAFE_MAX, SAFE_MIN, SAFE_MAX),
            2: (PLATE_PITCH_X + SAFE_MIN, PLATE_PITCH_X + SAFE_MAX, SAFE_MIN, SAFE_MAX),
            3: (SAFE_MIN, SAFE_MAX, -PLATE_PITCH_X + SAFE_MIN, -PLATE_PITCH_X + SAFE_MAX),
        }
        idx_item = 0
        for p_el in plates:
            pmeta = {m.get("key"): m.get("value") for m in p_el.findall("./metadata")}
            pid = int(pmeta["plater_id"])
            pname = pmeta.get("plater_name", "")
            assert pname and not (INVALID_NAME_CHARS & set(pname)), f"plater_name 含非法字元: {pname}"
            x_min, x_max, y_min, y_max = expected_bounds[pid]
            n_inst = len(p_el.findall("./model_instance"))
            for _ in range(n_inst):
                wx, wy, wz = item_coords[idx_item]
                assert x_min <= wx <= x_max and y_min <= wy <= y_max, (
                    f"Plate {pid} item {idx_item} 座標 ({wx:.2f}, {wy:.2f}) 超出預期網格區間"
                )
                assert wz > 0.0
                idx_item += 1

        p6b_oid = None
        for obj in ms_xml.findall("./object"):
            meta = {m.get("key"): m.get("value") for m in obj.findall("./metadata")}
            oname = meta.get("name", "")
            assert oname and not (INVALID_NAME_CHARS & set(oname)), f"object name 含非法字元: {oname}"
            for part_el in obj.findall("./part"):
                pm = {m.get("key"): m.get("value") for m in part_el.findall("./metadata")}
                pname = pm.get("name", "")
                assert pname and not (INVALID_NAME_CHARS & set(pname)), f"part name 含非法字元: {pname}"
            assert meta.get("enable_support") == "0", f"Support enabled on {oname}"
            if oname in ("P1a_lower_base", "P1b_upper_track_deck"):
                assert meta.get("sparse_infill_density") == "10%"
                assert meta.get("top_shell_layers") == "4"
            if oname == "P6b_tslot_drive_pin":
                p6b_oid = obj.get("id")
                assert meta.get("brim_type") == "outer_only"
                assert meta.get("brim_width") == "4"
                assert meta.get("wall_loops") == "4"
            else:
                assert meta.get("brim_type") == "no_brim"

        p6b_instances = [
            mi for mi in ms_xml.findall("./plate/model_instance")
            if any(m.get("key") == "object_id" and m.get("value") == p6b_oid for m in mi.findall("./metadata"))
        ]
        assert len(p6b_instances) == 8, f"Expected 8 P6b instances, got {len(p6b_instances)}"

    return {"archive": str(path), "size_kb": round(path.stat().st_size / 1024.0, 1), "items": 28, "plates": 3, "p6b_brim_instances": 8}


def main() -> None:
    summaries, parts = build_3mf()
    report = verify_3mf_archive(OUT_3MF, parts)
    print("PACK_3MF_V16_OK", json.dumps({"archive": report, "plates": summaries}, ensure_ascii=False))


if __name__ == "__main__":
    main()
