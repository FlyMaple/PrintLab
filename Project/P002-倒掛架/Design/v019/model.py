#!/usr/bin/env python3
"""P002 v019: Calibrated Long-Shoe Anti-Racking B/C + 18mm Plug AMS 3-Color D.

Key upgrades from v018 (based on real-world micro-gauge fit test on Bambu Lab A1):
  1. Part A (Left & Right): 100% IDENTICAL to v014 (compatible with already-printed A1 & A2).
  2. Part B (Rear Lock): c_f = 0.15mm, 4.0mm slim web + 28.0mm long male dovetail shoes
     extending forward inside A's side rails -> 7x longer anti-yaw & anti-pitch lever arm,
     ZERO tissue length lost, 100% flat zero-support print!
  3. Part C (Front Stop): c_f = 0.10mm, 4.0mm slim web + 22.0mm long male dovetail shoes
     -> crisp damped lock, zero wobble, zero rotation, 100% flat zero-support print!
  4. Part D (Front Cover): c_f = 0.10mm, 18.0mm long rear dovetail plugs (up from 8.0mm)
     + AMS 3-color flush inlay (Black body + White lines/icon + Tech Blue hex/arrow accents).
"""
from __future__ import annotations

import hashlib
import json
import math
import sys
import tempfile
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import trimesh
from build123d import (
    Align,
    Axis,
    BuildLine,
    BuildPart,
    BuildSketch,
    Compound,
    FontStyle,
    Location,
    Locations,
    Mesher,
    Mode,
    Plane,
    Polyline,
    SlotOverall,
    Text,
    chamfer,
    export_step,
    export_stl,
    extrude,
    fillet,
    make_face,
)

PROJECT_DIR = Path(__file__).resolve().parents[2]
REVISION = "v019"
SRC_DIR = PROJECT_DIR / "Design" / REVISION
OUT_DIR = PROJECT_DIR / "Exports" / REVISION
PREVIEW_DIR = PROJECT_DIR / "Preview" / REVISION
PRINT_DIR = PROJECT_DIR / "Print" / REVISION

import importlib.util

sys.path.insert(0, str(PROJECT_DIR / "Design" / "v016"))
import model as v016_model  # noqa: E402


def _load_mod(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


v018_model_mod = _load_mod("v018_model_mod", PROJECT_DIR / "Design" / "v018" / "model.py")
v018_d_ams = _load_mod("v018_d_ams_mod", PROJECT_DIR / "Design" / "v018" / "export_d_ams_flush.py")


def build_long_shoe_bar(
    params: dict,
    y_rear: float,
    web_thickness_y: float,
    shoe_length_y: float,
    c_f: float,
    c_t: float,
    label: str,
    engrave_text: str = "",
) -> object:
    """Build zero-support long-shoe anti-racking sliding bar.

    Geometry in assembly coordinates:
      - Rear face (flush bed face when printed flat): Y = y_rear
      - Central slim web: Y in [y_rear - web_thickness_y, y_rear] (4.0mm thick, zero tissue space lost!)
      - Twin male dovetail shoes: Y in [y_rear - shoe_length_y, y_rear] (inside A's side rails!)
        Shoes include a 2.5mm wide inner root flange right against A's rail face so they are rigid
        and print straight upward from Z=0 to Z=shoe_length_y with ZERO overhangs & ZERO supports!
    """
    W_clear = float(params["clear_tissue_width_mm"])
    H = float(params["inner_height_mm"])
    rail_zc = float(params["rail_z_center_mm"])
    rail_h = float(params["rail_height_mm"])
    bot_gap = float(params["bc_clearance_above_lip_mm"])
    r_corner = float(params["bc_bottom_corner_fillet_mm"])

    male_d, male_n, male_h, _ = v016_model.compute_male_dovetail(params, c_f, c_t)

    z_top_bar = rail_zc + rail_h / 2.0   # -58.0mm
    z_bot_bar = -H + bot_gap             # -90.0mm
    z_mid = (z_top_bar + z_bot_bar) / 2.0

    x_face_r = W_clear / 2.0             # 56.0mm
    x_deep_r = x_face_r + male_d
    x_body_r = x_face_r - 1.0            # 55.0mm (1.0mm clearance to A's inner rail face)
    x_shoe_in = x_face_r - 2.0           # 54.0mm (2.0mm root reinforcement on shoe)

    z_neck_top = rail_zc + male_n / 2.0
    z_neck_bot = rail_zc - male_n / 2.0
    z_head_top = rail_zc + male_h / 2.0
    z_head_bot = rail_zc - male_h / 2.0

    # Plane at Y = y_rear with normal pointing -Y (forward), so positive extrude grows toward -Y!
    # local X = +X, local Y = +Z (check: x_dir=(1,0,0), z_dir=(0,-1,0) -> y_dir = z x x = (0,0,1) = +Z!)
    rear_plane = Plane(origin=(0.0, y_rear, 0.0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))

    web_pts = [
        (-x_deep_r, z_head_bot),
        (-x_face_r, z_neck_bot),
        (-x_body_r, z_neck_bot),
        (-x_body_r, z_bot_bar),
        (x_body_r, z_bot_bar),
        (x_body_r, z_neck_bot),
        (x_face_r, z_neck_bot),
        (x_deep_r, z_head_bot),
        (x_deep_r, z_head_top),
        (x_face_r, z_neck_top),
        (x_body_r, z_neck_top),
        (x_body_r, z_top_bar),
        (-x_body_r, z_top_bar),
        (-x_body_r, z_neck_top),
        (-x_face_r, z_neck_top),
        (-x_deep_r, z_head_top),
    ]

    with BuildPart() as part:
        # 1. Central 4.0mm slim web (from y_rear to y_rear - web_thickness_y)
        with BuildSketch(rear_plane) as sk_web:
            with BuildLine():
                Polyline(*web_pts, close=True)
            make_face()
            bot_verts = [v for v in sk_web.vertices() if abs(v.Z - z_bot_bar) < 0.1]
            if bot_verts:
                fillet(bot_verts, radius=r_corner)
        extrude(sk_web.sketch, amount=web_thickness_y)

        # 2. Central capsule weight-saving cutout (78mm wide x 16mm tall)
        with BuildSketch(rear_plane) as sk_cut:
            with Locations((0.0, z_mid)):
                SlotOverall(78.0, 16.0)
        extrude(sk_cut.sketch, amount=web_thickness_y + 1.0, mode=Mode.SUBTRACT)

        # 3. Optional extended male dovetail shoes (only when shoe_length_y > web_thickness_y)
        if shoe_length_y > web_thickness_y + 1e-3:
            with BuildSketch(rear_plane) as sk_shoes:
                for sign in (-1.0, 1.0):
                    shoe_pts = [
                        (sign * x_shoe_in, z_neck_bot),
                        (sign * x_face_r, z_neck_bot),
                        (sign * x_deep_r, z_head_bot),
                        (sign * x_deep_r, z_head_top),
                        (sign * x_face_r, z_neck_top),
                        (sign * x_shoe_in, z_neck_top),
                    ]
                    with BuildLine():
                        Polyline(*shoe_pts, close=True)
                    make_face()
            extrude(sk_shoes.sketch, amount=shoe_length_y)

        # 4. Lead-in chamfers on BOTH ends of the dovetail:
        #    - Front tip (Y = y_rear - shoe_length_y): 0.65mm chamfer
        #    - Rear end (Y = y_rear, bed-side Z=0): 0.45mm chamfer (eliminates elephant's foot & aids insertion!)
        y_shoe_front = y_rear - max(shoe_length_y, web_thickness_y)
        front_shoe_edges = [
            e for e in part.edges()
            if abs(e.center().Y - y_shoe_front) < 0.1 and abs(e.center().X) > x_face_r - 0.1
        ]
        if front_shoe_edges:
            chamfer(front_shoe_edges, length=0.65)

        rear_dovetail_edges = [
            e for e in part.edges()
            if abs(e.center().Y - y_rear) < 0.1 and abs(e.center().X) > x_face_r - 0.1
        ]
        if rear_dovetail_edges:
            chamfer(rear_dovetail_edges, length=0.45)

        # 5. Subtle engraved ID on the front face of the central web (facing tissue / upward when printed)
        if engrave_text:
            web_front_plane = Plane(
                origin=(0.0, y_rear - web_thickness_y, 0.0),
                x_dir=(1, 0, 0),
                z_dir=(0, -1, 0),
            )
            with BuildSketch(web_front_plane) as sk_txt:
                with Locations((0.0, z_top_bar - 4.0)):
                    Text(
                        engrave_text,
                        font_size=4.8,
                        font_style=FontStyle.BOLD,
                        align=(Align.CENTER, Align.CENTER),
                    )
            extrude(sk_txt.sketch, amount=-0.5, mode=Mode.SUBTRACT)

    p = part.part
    p.label = label
    return p


def verify_shape(shape, name: str) -> dict:
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td) / f"{name}.stl"
        export_stl(shape, str(tmp), tolerance=0.04, angular_tolerance=0.1)
        m = trimesh.load(tmp, force="mesh")
        bb = shape.bounding_box()
        return {
            "name": name,
            "valid": bool(shape.is_valid),
            "watertight": bool(m.is_watertight),
            "size_mm": [round(bb.size.X, 2), round(bb.size.Y, 2), round(bb.size.Z, 2)],
            "z_min_mm": round(bb.min.Z, 3),
            "z_max_mm": round(bb.max.Z, 3),
            "volume_mm3": round(float(m.volume), 1),
            "est_pla_g": round(float(m.volume) * 0.00124 * 0.60, 1),
        }


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    PREVIEW_DIR.mkdir(parents=True, exist_ok=True)
    PRINT_DIR.mkdir(parents=True, exist_ok=True)
    params = json.loads((SRC_DIR / "params.json").read_text(encoding="utf-8"))

    # 1. Build all assembly parts
    part_a_l = v016_model.build_part_a(params, "left")
    part_a_r = v016_model.build_part_a(params, "right")
    part_b = build_long_shoe_bar(
        params,
        y_rear=float(params["part_b_y_rear_mm"]),
        web_thickness_y=float(params["part_b_thickness_y_mm"]),
        shoe_length_y=float(params["part_b_shoe_length_y_mm"]),
        c_f=float(params["part_b_flank_normal_clearance_mm"]),
        c_t=float(params["part_b_roof_clearance_mm"]),
        label="part_B_rear_lock_cf015_28mm",
        engrave_text="B 0.15",
    )
    part_c = build_long_shoe_bar(
        params,
        y_rear=float(params["part_c_y_rear_mm"]),
        web_thickness_y=float(params["part_c_thickness_y_mm"]),
        shoe_length_y=float(params["part_c_shoe_length_y_mm"]),
        c_f=float(params["part_c_flank_normal_clearance_mm"]),
        c_t=float(params["part_c_roof_clearance_mm"]),
        label="part_C_front_stop_cf010_22mm",
        engrave_text="C 0.10",
    )
    part_d_single = v018_model_mod.build_part_d_final(params)
    body_black, lines_white, accent_blue = v018_d_ams.build_ams_d_parts(params)
    sim_tissue = v016_model.build_sim_tissue_pack(params)

    # 2. Export assembled CAD & GLB for PrintLab Studio
    printable = Compound(
        children=[part_a_l, part_a_r, part_b, part_c, part_d_single],
        label="P002_v019_longshoe_system",
    )
    if not printable.is_valid:
        raise RuntimeError("Assembled CAD compound is not valid")

    stl_path = OUT_DIR / "model.stl"
    step_path = OUT_DIR / "model.step"
    threemf_path = OUT_DIR / "model.3mf"
    glb_path = OUT_DIR / "model.glb"

    export_stl(printable, str(stl_path), tolerance=0.04, angular_tolerance=0.1)
    export_step(printable, str(step_path))
    m_all = Mesher()
    m_all.add_shape(printable)
    m_all.write(str(threemf_path))

    v016_model.build_colored_glb(
        {
            "part_A_left": part_a_l,
            "part_A_right": part_a_r,
            "part_B_rear_lock": part_b,
            "part_C_front_stop": part_c,
            "part_D_front_cover": part_d_single,
            "sim_tissue_pack": sim_tissue,
        },
        glb_path,
    )

    # 3. Print Plate 1: Part B (0.15, 28mm shoe) + Part C (0.10, 22mm shoe) flat on PEI bed (Z=0, 0 supports)
    #    In assembly, rear face is at +Y (y_rear) and shoes grow toward -Y.
    #    Rotate around X by -90 deg: (x, y, z) -> (x, z, -y), so +Y becomes -Z (bottom on bed)
    #    and shoes grow straight UPWARD along +Z!
    b_rot = part_b.rotate(Axis.X, -90)
    c_rot = part_c.rotate(Axis.X, -90)

    b_bb = b_rot.bounding_box()
    c_bb = c_rot.bounding_box()
    b_flat = b_rot.moved(Location((128.0 - (b_bb.min.X + b_bb.max.X) / 2.0, 96.0 - (b_bb.min.Y + b_bb.max.Y) / 2.0, -b_bb.min.Z)))
    c_flat = c_rot.moved(Location((128.0 - (c_bb.min.X + c_bb.max.X) / 2.0, 160.0 - (c_bb.min.Y + c_bb.max.Y) / 2.0, -c_bb.min.Z)))
    b_flat.label = "part_B_flush_cf015_4mm"
    c_flat.label = "part_C_flush_cf010_4mm"

    b_stat = verify_shape(b_flat, b_flat.label)
    c_stat = verify_shape(c_flat, c_flat.label)

    # Verify non-overlapping Y clearance between B and C on plate
    b_f_bb = b_flat.bounding_box()
    c_f_bb = c_flat.bounding_box()
    bc_plate_gap_y = round(c_f_bb.min.Y - b_f_bb.max.Y, 2)
    assert bc_plate_gap_y >= 15.0, f"B/C plate gap too small: {bc_plate_gap_y}"

    plate_bc = Compound(children=[b_flat, c_flat], label="plate_BC_longshoe")
    plate_bc_path = PRINT_DIR / "plate_BC_longshoe.3mf"
    m_bc = Mesher()
    m_bc.add_shape(plate_bc)
    m_bc.write(str(plate_bc_path))

    # 4. Print Plate 2: AMS 3-Color Flush-Inlay Part D (c_f=0.05mm, 14mm long plugs, face-down Z=0)
    body_r = body_black.rotate(Axis.X, 90)
    lines_r = lines_white.rotate(Axis.X, 90)
    accent_r = accent_blue.rotate(Axis.X, 90)
    bb_d = body_r.bounding_box()
    shift_d = Location((128.0 - (bb_d.min.X + bb_d.max.X) / 2.0, 128.0 - (bb_d.min.Y + bb_d.max.Y) / 2.0, -bb_d.min.Z))
    body_f = body_r.moved(shift_d)
    lines_f = lines_r.moved(shift_d)
    accent_f = accent_r.moved(shift_d)
    body_f.label = "part_D_1_body_black"
    lines_f.label = "part_D_2_lines_white"
    accent_f.label = "part_D_3_accent_blue"

    d_stats = [
        verify_shape(body_f, "part_D_1_body_black"),
        verify_shape(lines_f, "part_D_2_lines_white"),
        verify_shape(accent_f, "part_D_3_accent_blue"),
    ]
    plate_d = Compound(children=[body_f, lines_f, accent_f], label="plate_D_ams_flush_3color_cf007_8mm")
    plate_d_path = PRINT_DIR / "plate_D_ams_flush_3color.3mf"
    m_d = Mesher()
    m_d.add_shape(plate_d)
    m_d.write(str(plate_d_path))

    # 5. Print Plate 3 (RECOMMENDED ALL-IN-ONE): B + C + D on ONE 256x256 AMS plate!
    #    - D (3-color, 138x88mm) centered at Y = 82  (Y in [38, 126])
    #    - B (black,   123x32mm) centered at Y = 164 (Y in [148, 180]) -> 22mm gap to D
    #    - C (black,   123x32mm) centered at Y = 214 (Y in [198, 230]) -> 18mm gap to B
    shift_d_all = Location((128.0 - (bb_d.min.X + bb_d.max.X) / 2.0, 82.0 - (bb_d.min.Y + bb_d.max.Y) / 2.0, -bb_d.min.Z))
    d1_all = body_r.moved(shift_d_all)
    d2_all = lines_r.moved(shift_d_all)
    d3_all = accent_r.moved(shift_d_all)
    b_all = b_rot.moved(Location((128.0 - (b_bb.min.X + b_bb.max.X) / 2.0, 164.0 - (b_bb.min.Y + b_bb.max.Y) / 2.0, -b_bb.min.Z)))
    c_all = c_rot.moved(Location((128.0 - (c_bb.min.X + c_bb.max.X) / 2.0, 214.0 - (c_bb.min.Y + c_bb.max.Y) / 2.0, -c_bb.min.Z)))
    d1_all.label = "part_D_1_body_black"
    d2_all.label = "part_D_2_lines_white"
    d3_all.label = "part_D_3_accent_blue"
    b_all.label = "part_B_black_cf015_4mm"
    c_all.label = "part_C_black_cf010_4mm"

    bb_d_all = d1_all.bounding_box()
    bb_b_all = b_all.bounding_box()
    bb_c_all = c_all.bounding_box()
    gap_db = round(bb_b_all.min.Y - bb_d_all.max.Y, 2)
    gap_bc = round(bb_c_all.min.Y - bb_b_all.max.Y, 2)
    plate_bcd = Compound(children=[d1_all, d2_all, d3_all, b_all, c_all], label="plate_BCD_ams_3color")
    bb_bcd = plate_bcd.bounding_box()
    assert gap_db >= 15.0 and gap_bc >= 15.0, f"BCD plate gap too small: D-B={gap_db}, B-C={gap_bc}"
    assert bb_bcd.min.X >= 10.0 and bb_bcd.max.X <= 246.0, f"BCD X out of 256 bed: {bb_bcd.min.X}..{bb_bcd.max.X}"
    assert bb_bcd.min.Y >= 10.0 and bb_bcd.max.Y <= 246.0, f"BCD Y out of 256 bed: {bb_bcd.min.Y}..{bb_bcd.max.Y}"
    assert abs(bb_bcd.min.Z) < 1e-3, f"BCD Z min != 0: {bb_bcd.min.Z}"
    plate_bcd_path = PRINT_DIR / "plate_BCD_ams_3color.3mf"
    m_bcd = Mesher()
    m_bcd.add_shape(plate_bcd)
    m_bcd.write(str(plate_bcd_path))

    # Reuse v018 preview cover
    v018_model_mod.render_d_final_preview(PREVIEW_DIR / "D_final_preview.png", PREVIEW_DIR / "cover.png")

    mesh = trimesh.load(stl_path, force="mesh")
    ext = mesh.extents
    checks = {
        "finite": bool(np.isfinite(mesh.vertices).all()),
        "watertight": bool(mesh.is_watertight),
        "consistent_winding": bool(mesh.is_winding_consistent),
        "positive_volume": bool(mesh.volume > 0),
        "part_b_valid_watertight_z0": bool(b_stat["valid"] and b_stat["watertight"] and abs(b_stat["z_min_mm"]) < 1e-3),
        "part_c_valid_watertight_z0": bool(c_stat["valid"] and c_stat["watertight"] and abs(c_stat["z_min_mm"]) < 1e-3),
        "plate_bc_gap_ok": bool(bc_plate_gap_y >= 15.0),
        "part_d_ams_all_valid_watertight_z0": all(
            s["valid"] and s["watertight"] and abs(s["z_min_mm"]) < 1e-3 for s in d_stats
        ),
    }

    import build123d

    build_data = {
        "engine": "build123d",
        "revision": REVISION,
        "built_at": datetime.now(timezone.utc).isoformat(),
        "units": {"parameters": "mm", "geometry_engine": "mm", "stl": "mm", "3mf": "mm", "glb": "m"},
        "dimensions_mm": [round(float(x), 3) for x in ext],
        "plate_BCD_ams_3color": {
            "file": str(plate_bcd_path.relative_to(PROJECT_DIR)),
            "gap_D_to_B_mm": gap_db,
            "gap_B_to_C_mm": gap_bc,
            "total_est_pla_g": round(
                b_stat["est_pla_g"] + c_stat["est_pla_g"] + sum(s["est_pla_g"] for s in d_stats), 1
            ),
            "bambu_studio_tip": "開啟 3MF 選『是』載入為多零件單一物件：黑=D本體/B/C、白=D線條、科技藍=D點綴，僅前3層換色、0支撐一盤印完！",
        },
        "plate_BC_longshoe": {
            "file": str(plate_bc_path.relative_to(PROJECT_DIR)),
            "gap_y_mm": bc_plate_gap_y,
            "total_est_pla_g": round(b_stat["est_pla_g"] + c_stat["est_pla_g"], 1),
            "parts": [b_stat, c_stat],
        },
        "plate_D_ams_flush_3color": {
            "file": str(plate_d_path.relative_to(PROJECT_DIR)),
            "c_f_mm": float(params["part_d_flank_normal_clearance_mm"]),
            "plug_length_mm": float(params["part_d_plug_length_y_mm"]),
            "total_est_pla_g": round(sum(s["est_pla_g"] for s in d_stats), 1),
            "parts": d_stats,
        },
        "checks": checks,
        "verified": all(checks.values()),
        "tools": {"build123d": build123d.__version__, "trimesh": trimesh.__version__},
        "source_sha256": {
            str(f.relative_to(PROJECT_DIR)): sha256(f)
            for f in sorted(SRC_DIR.rglob("*"))
            if f.is_file() and "__pycache__" not in f.parts
        },
        "artifacts": {
            str(f.relative_to(PROJECT_DIR)): sha256(f)
            for d in [OUT_DIR, PREVIEW_DIR, PRINT_DIR]
            for f in sorted(d.glob("*"))
            if f.is_file()
        },
    }

    (OUT_DIR / "build.json").write_text(
        json.dumps(build_data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    (PREVIEW_DIR / "dimensions.json").write_text(
        json.dumps({"dimensions_mm": build_data["dimensions_mm"], "checks": checks}, indent=2) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(build_data, ensure_ascii=False, indent=2))
    if not build_data["verified"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
