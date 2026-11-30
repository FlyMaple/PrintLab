#!/usr/bin/env python3
"""Export slim, lightweight Part B/C (universal 4mm skeletal cutout) and Part D (3mm plate + 8mm plugs)
100% compatible with already-printed P002 v014 Part A_left & Part A_right!
"""
from __future__ import annotations

import json
import tempfile
from pathlib import Path

import trimesh
from build123d import (
    Axis,
    BuildLine,
    BuildPart,
    BuildSketch,
    Compound,
    Location,
    Locations,
    Mesher,
    Mode,
    Plane,
    Polyline,
    RectangleRounded,
    SlotOverall,
    chamfer,
    export_stl,
    extrude,
    fillet,
    make_face,
)

PROJECT_DIR = Path(__file__).resolve().parents[2]
REVISION = "v014"
SRC_DIR = PROJECT_DIR / "Design" / REVISION
PRINT_DIR = PROJECT_DIR / "Print" / REVISION


def center_on_bed(shape, cx: float = 128.0, cy: float = 128.0):
    bb = shape.bounding_box()
    dx = cx - (bb.min.X + bb.max.X) / 2.0
    dy = cy - (bb.min.Y + bb.max.Y) / 2.0
    dz = -bb.min.Z
    return shape.move(Location((dx, dy, dz)))


def build_slim_bc(params: dict, label: str = "part_BC_slim_4mm") -> object:
    """Universal 4.0mm thick slim B/C slider with central capsule weight-saving cutout.
    Matches v014 Part A dovetail dimensions 100% exactly!
    """
    W_clear = float(params["clear_tissue_width_mm"])
    H = float(params["inner_height_mm"])
    rail_zc = float(params["rail_z_center_mm"])
    rail_h = float(params["rail_height_mm"])
    dt_depth = float(params["dovetail_depth_x_mm"])
    dt_neck = float(params["dovetail_neck_z_mm"])
    dt_head = float(params["dovetail_head_z_mm"])
    bot_gap = float(params["bc_clearance_above_lip_mm"])
    r_corner = float(params["bc_bottom_corner_fillet_mm"])

    bar_t = 4.0  # Slimmed down from 8.0mm -> 4.0mm!
    z_top_bar = rail_zc + rail_h / 2.0   # -58.0mm (flush with A rail top)
    z_bot_bar = -H + bot_gap             # -90.0mm (10mm above L-lip)
    z_mid = (z_top_bar + z_bot_bar) / 2.0

    x_face_r = W_clear / 2.0
    x_deep_r = x_face_r + dt_depth
    x_body_r = x_face_r - 1.0

    z_neck_top = rail_zc + dt_neck / 2.0
    z_neck_bot = rail_zc - dt_neck / 2.0
    z_head_top = rail_zc + dt_head / 2.0
    z_head_bot = rail_zc - dt_head / 2.0

    bar_plane = Plane(origin=(0.0, 0.0, 0.0), x_dir=(1, 0, 0), z_dir=(0, 1, 0))

    pts_local = [
        (-x_deep_r, -z_head_bot),
        (-x_face_r, -z_neck_bot),
        (-x_body_r, -z_neck_bot),
        (-x_body_r, -z_bot_bar),
        (x_body_r, -z_bot_bar),
        (x_body_r, -z_neck_bot),
        (x_face_r, -z_neck_bot),
        (x_deep_r, -z_head_bot),
        (x_deep_r, -z_head_top),
        (x_face_r, -z_neck_top),
        (x_body_r, -z_neck_top),
        (x_body_r, -z_top_bar),
        (-x_body_r, -z_top_bar),
        (-x_body_r, -z_neck_top),
        (-x_face_r, -z_neck_top),
        (-x_deep_r, -z_head_top),
    ]

    with BuildPart() as part:
        with BuildSketch(bar_plane) as sk:
            with BuildLine():
                Polyline(*pts_local, close=True)
            make_face()
            bot_verts = [v for v in sk.vertices() if abs(v.Z - z_bot_bar) < 0.1]
            if bot_verts:
                fillet(bot_verts, radius=r_corner)
        extrude(sk.sketch, amount=bar_t)

        # Central capsule cutout (82mm wide x 18mm tall) -> leaves 7mm top & bottom beams + solid ends!
        with BuildSketch(bar_plane) as sk_cut:
            with Locations((0.0, -z_mid)):
                SlotOverall(82.0, 18.0)
        extrude(sk_cut.sketch, amount=bar_t + 2.0, both=True, mode=Mode.SUBTRACT)

        # Soft R0.8mm fillet on top & bottom edges (gentle for 4mm thickness)
        tb_edges = [
            e for e in part.edges()
            if (abs(e.center().Z - z_top_bar) < 0.2 or e.center().Z < z_bot_bar + r_corner + 0.2)
            and (abs(e.center().Y) < 0.1 or abs(e.center().Y - bar_t) < 0.1)
        ]
        if tb_edges:
            fillet(tb_edges, radius=0.8)

    p = part.part
    p.label = label
    return p


def build_slim_d(params: dict) -> object:
    """Slimmer Part D: 3.0mm thick front plate + 8.0mm short dovetail plugs (0.8mm lead-in chamfer).
    Matches v014 Part A dovetail & R4.5 corner alignment 100% exactly!
    """
    W_clear = float(params["clear_tissue_width_mm"])
    H = float(params["inner_height_mm"])
    t_x = float(params["a_wall_thickness_mm"])
    lip_t = float(params["shelf_lip_thickness_mm"])
    rail_zc = float(params["rail_z_center_mm"])
    rail_boss_x = float(params["rail_inner_boss_x_mm"])

    dt_depth = float(params["dovetail_depth_x_mm"])
    dt_neck = float(params["dovetail_neck_z_mm"])
    dt_head = float(params["dovetail_head_z_mm"])

    d_thick = 3.0       # Slimmed down from 4.0mm -> 3.0mm!
    plug_len = 8.0      # Shortened from 12.0mm -> 8.0mm (7mm inside front arm + 1mm engagement)
    d_top_z = float(params["part_d_top_z_mm"])
    d_bot_z = -H - lip_t
    r_match = float(params["matched_corner_radius_mm"])

    total_w = W_clear + 2.0 * (rail_boss_x + t_x)
    plate_h = d_top_z - d_bot_z
    plate_zc = (d_top_z + d_bot_z) / 2.0

    front_plane = Plane(origin=(0.0, 0.0, 0.0), x_dir=(1, 0, 0), z_dir=(0, 1, 0))
    back_plane = Plane(origin=(0.0, d_thick, 0.0), x_dir=(1, 0, 0), z_dir=(0, 1, 0))

    x_face_r = W_clear / 2.0
    x_deep_r = x_face_r + dt_depth
    n_half = dt_neck / 2.0
    h_half = dt_head / 2.0

    with BuildPart() as part:
        with BuildSketch(front_plane) as sk_plate:
            with Locations((0.0, -plate_zc)):
                RectangleRounded(total_w, plate_h, radius=r_match)
        extrude(sk_plate.sketch, amount=d_thick)

        front_edges = [e for e in part.edges() if abs(e.center().Y) < 0.1]
        if front_edges:
            fillet(front_edges, radius=1.0)

        back_edges = [e for e in part.edges() if abs(e.center().Y - d_thick) < 0.1]
        if back_edges:
            fillet(back_edges, radius=0.6)

        with BuildSketch(back_plane) as sk_plugs:
            for sign in (-1.0, 1.0):
                x0 = sign * (x_face_r - 1.5)
                x1 = sign * x_face_r
                x2 = sign * x_deep_r
                pts = [
                    (x0, -(rail_zc - n_half)),
                    (x1, -(rail_zc - n_half)),
                    (x2, -(rail_zc - h_half)),
                    (x2, -(rail_zc + h_half)),
                    (x1, -(rail_zc + n_half)),
                    (x0, -(rail_zc + n_half)),
                ]
                with BuildLine():
                    Polyline(*pts, close=True)
                make_face()
        extrude(sk_plugs.sketch, amount=plug_len)

        y_tip = d_thick + plug_len
        tip_edges = [e for e in part.edges() if abs(e.center().Y - y_tip) < 0.1]
        if tip_edges:
            chamfer(tip_edges, length=0.8)

    p = part.part
    p.label = "part_D_slim_3mm"
    return p


def check_mesh(shape, name: str) -> dict:
    with tempfile.TemporaryDirectory() as td:
        p = Path(td) / f"{name}.stl"
        export_stl(shape, str(p), tolerance=0.04, angular_tolerance=0.1)
        m = trimesh.load(p, force="mesh")
        return {
            "name": name,
            "valid": bool(shape.is_valid),
            "watertight": bool(m.is_watertight),
            "volume_mm3": round(float(m.volume), 1),
            "est_pla_g": round(float(m.volume) * 0.00124 * 0.45, 1),
        }


def main() -> None:
    PRINT_DIR.mkdir(parents=True, exist_ok=True)
    params = json.loads((SRC_DIR / "params.json").read_text(encoding="utf-8"))

    b_slim = build_slim_bc(params, "part_B_slim_4mm")
    c_slim = build_slim_bc(params, "part_C_optional_slim_4mm")
    d_slim = build_slim_d(params)

    stats = [
        check_mesh(b_slim, "part_B_slim_4mm"),
        check_mesh(c_slim, "part_C_optional_slim_4mm"),
        check_mesh(d_slim, "part_D_slim_3mm"),
    ]

    # Lay flat on Bambu Lab A1 bed (Z = 0, face-down for D)
    d_flat = center_on_bed(d_slim.rotate(Axis.X, -90), 128.0, 82.0)
    b_flat = center_on_bed(b_slim.rotate(Axis.X, -90), 128.0, 155.0)
    c_flat = center_on_bed(c_slim.rotate(Axis.X, -90), 128.0, 198.0)

    comp = Compound(children=[d_flat, b_flat, c_flat], label="plate3_B_C_D_slim")
    out_3mf = PRINT_DIR / "plate3_B_C_D_slim.3mf"
    mesher = Mesher()
    mesher.add_shape(comp)
    mesher.write(str(out_3mf))

    bb = comp.bounding_box()
    report = {
        "file": str(out_3mf.relative_to(PROJECT_DIR)),
        "compatible_with": "P002 v014 Part A_left & Part A_right",
        "plate_size_mm": [round(bb.size.X, 2), round(bb.size.Y, 2), round(bb.size.Z, 2)],
        "z_min_mm": round(bb.min.Z, 3),
        "space_for_tissue_mm": {
            "with_B_and_D_only": 223.0 - (4.0 + 8.0),
            "with_B_C_and_D": 223.0 - (4.0 + 4.0 + 8.0),
        },
        "parts": stats,
    }
    print(json.dumps(report, ensure_ascii=False, indent=2))
    assert all(s["valid"] and s["watertight"] for s in stats)
    assert abs(report["z_min_mm"]) < 1e-3


if __name__ == "__main__":
    main()
