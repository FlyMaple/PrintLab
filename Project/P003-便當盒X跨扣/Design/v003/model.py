#!/usr/bin/env python3
"""P003 v003: Real-Measured 148.5/143.3 x 76.2/70.0 mm Taiwanese Lunchbox 2-Piece X-Cross Clamp.

Calibrated to exact real-world measurements:
  - Lid rim OD:            148.5 mm (Z = 70.0 .. 76.2 mm)
  - Body cylinder OD:      143.3 mm (Z = 0.0 .. 70.0 mm)
  - Total closed height:    76.2 mm
  - Rim underside to base:  70.0 mm

Mechanical design:
  - Vertical legs sit at R_in = 74.90 mm (clears 148.5 mm lid rim with 0.65 mm radial clearance),
    with 2.8 mm spring-tuned thickness (~0.51% bending strain -> elastic daily snap-on/off!).
  - Bottom hooks reach inward to R = 67.45 mm -> 4.20 mm solid bite under the 143.3 mm base!
  - Top bridge sits at Z_in = 76.50 mm (0.30 mm snug clearance over the 76.2 mm lid).
  - All 7 2D profile corner groups + continuous 3D Y-face edges filleted (zero sharp corners!).
"""
from __future__ import annotations

import json
import tempfile
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import trimesh
from PIL import Image
from build123d import (
    Axis,
    Box,
    BuildLine,
    BuildPart,
    BuildSketch,
    Compound,
    Cylinder,
    Location,
    Locations,
    Mesher,
    Mode,
    Plane,
    Polyline,
    export_step,
    export_stl,
    extrude,
    fillet,
    make_face,
)

PROJECT_DIR = Path(__file__).resolve().parents[2]
REVISION = "v003"
SRC_DIR = PROJECT_DIR / "Design" / REVISION
OUT_DIR = PROJECT_DIR / "Exports" / REVISION
PREVIEW_DIR = PROJECT_DIR / "Preview" / REVISION
PRINT_DIR = PROJECT_DIR / "Print" / REVISION

PART_COLORS = {
    "part_A_upper_arch": [42, 118, 200, 255],   # Tech Blue (上跨件：中央開口朝下)
    "part_B_lower_arch": [232, 112, 62, 255],   # Terracotta Orange (下跨件：中央開口朝上)
    "sim_lunchbox": [188, 196, 204, 155],       # Translucent brushed stainless steel
}


def build_arch_piece(params: dict, role: str) -> object:
    lid_od = float(params["lunchbox_lid_od_mm"])         # 148.5 mm
    body_od = float(params["lunchbox_body_od_mm"])       # 143.3 mm
    H = float(params["lunchbox_height_mm"])              # 76.2 mm
    r_clr = float(params["radial_clearance_mm"])         # 0.65 mm
    v_clr = float(params["vertical_clearance_mm"])       # 0.30 mm
    arm_w = float(params["arm_width_mm"])                # 16.0 mm
    t_leg = float(params["arm_thickness_mm"])            # 2.8 mm (springy!)
    t_top = float(params["top_bridge_thickness_mm"])     # 3.4 mm (rigid top bridge)
    t_hub = float(params["hub_thickness_mm"])            # 5.2 mm (center interlock hub)
    l_hub = float(params["hub_length_mm"])               # 32.0 mm
    slot_clr = float(params["interlock_clearance_mm"])   # 0.20 mm
    hook_under = float(params["hook_under_body_mm"])     # 4.2 mm bite under 143.3mm body
    t_hook = float(params["hook_tip_thickness_mm"])      # 3.2 mm
    flare_out = float(params["thumb_flare_out_mm"])      # 1.5 mm subtle low-profile grip
    r_edge = float(params["edge_fillet_mm"])             # 1.1 mm

    x_in = lid_od / 2.0 + r_clr            # 74.90 mm (clears 148.5 mm lid rim)
    x_out = x_in + t_leg                   # 77.70 mm
    x_hook = body_od / 2.0 - hook_under    # 67.45 mm (bites 4.20 mm under 143.3 mm base!)
    x_flare = x_out + flare_out            # 79.20 mm

    z_top_in = H + v_clr                   # 76.50 mm
    z_top_out = z_top_in + t_top           # 79.90 mm
    z_hub_top = z_top_in + t_hub           # 81.70 mm
    z_bot_in = 0.0
    z_bot_out = -t_hook                    # -3.20 mm

    x_hub = l_hub / 2.0                    # 16.0 mm
    x_ramp = x_hub + 10.0                  # 26.0 mm

    pts = [
        (-x_flare, z_bot_out),
        (-x_flare, z_bot_in + 3.0),
        (-x_out, z_bot_in + 10.0),
        (-x_out, z_top_out),
        (-x_ramp, z_top_out),
        (-x_hub, z_hub_top),
        (x_hub, z_hub_top),
        (x_ramp, z_top_out),
        (x_out, z_top_out),
        (x_out, z_bot_in + 10.0),
        (x_flare, z_bot_in + 3.0),
        (x_flare, z_bot_out),
        (x_hook, z_bot_out),
        (x_hook, z_bot_in),
        (x_in, z_bot_in),
        (x_in, z_top_in),
        (-x_in, z_top_in),
        (-x_in, z_bot_in),
        (-x_hook, z_bot_in),
        (-x_hook, z_bot_out),
    ]

    with BuildPart() as bp:
        with BuildSketch(Plane.XZ) as sk:
            with BuildLine():
                Polyline(*pts, close=True)
            make_face()

            # Inside BuildSketch(Plane.XZ), 2D coordinates are (v.X, v.Y)!
            def verts_near(ax_list, label):
                out = []
                for v in sk.vertices():
                    for ax, ay in ax_list:
                        if abs(abs(v.X) - ax) < 0.25 and abs(v.Y - ay) < 0.25:
                            out.append(v)
                            break
                assert len(out) > 0, f"Fillet group '{label}' matched 0 vertices!"
                return out

            fillet(verts_near([(x_out, z_top_out)], "outer_top"), radius=7.0)
            fillet(verts_near([(x_in, z_top_in)], "inner_top"), radius=4.5)
            fillet(verts_near([(x_hub, z_hub_top), (x_ramp, z_top_out)], "hub_ramps"), radius=3.0)
            fillet(verts_near([(x_out, z_bot_in + 10.0), (x_flare, z_bot_in + 3.0)], "lower_swell"), radius=2.5)
            fillet(verts_near([(x_flare, z_bot_out)], "bot_outer"), radius=2.2)
            fillet(verts_near([(x_in, z_bot_in)], "bot_inner"), radius=2.0)
            fillet(verts_near([(x_hook, z_bot_out), (x_hook, z_bot_in)], "hook_tip"), radius=1.3)

        extrude(sk.sketch, amount=arm_w / 2.0, both=True)

        # Central half-lap interlock slot
        slot_w = arm_w + slot_clr           # 16.20 mm
        slot_depth = t_hub / 2.0 + 0.05     # 2.65 mm
        if role == "upper":
            z_cut_c = z_top_in + slot_depth / 2.0 - 0.5
            h_cut = slot_depth + 1.0
        else:
            z_cut_c = z_hub_top - slot_depth / 2.0 + 0.5
            h_cut = slot_depth + 1.0

        with Locations((0.0, 0.0, z_cut_c)):
            Box(slot_w, arm_w + 4.0, h_cut, mode=Mode.SUBTRACT)

        # Continuous 3D edge fillets on BOTH Y = +-arm_w/2 faces (skip only the notch walls!)
        y_face_edges = [
            e for e in bp.edges()
            if (abs(e.center().Y - arm_w / 2.0) < 0.1 or abs(e.center().Y + arm_w / 2.0) < 0.1)
            and (
                abs(e.center().X) > slot_w / 2.0 + 0.5
                or (role == "upper" and e.center().Z > z_hub_top - 0.5)
                or (role == "lower" and e.center().Z < z_top_in + 0.5)
            )
        ]
        assert len(y_face_edges) > 0, "No Y-face edges found for 3D fillet!"
        fillet(y_face_edges, radius=r_edge)

    p = bp.part
    p.label = f"part_{'A_upper' if role == 'upper' else 'B_lower'}_arch"
    return p


def build_sim_lunchbox(params: dict) -> object:
    """Build exact stepped reference lunchbox: Ø143.3 x 70.0mm body + Ø148.5 x 6.2mm lid rim."""
    lid_od = float(params["lunchbox_lid_od_mm"])
    body_od = float(params["lunchbox_body_od_mm"])
    H = float(params["lunchbox_height_mm"])
    rim_z = float(params["lunchbox_rim_bottom_z_mm"])
    rim_h = H - rim_z
    with BuildPart() as bp:
        with Locations((0.0, 0.0, rim_z / 2.0)):
            Cylinder(radius=body_od / 2.0, height=rim_z)
        with Locations((0.0, 0.0, rim_z + rim_h / 2.0)):
            Cylinder(radius=lid_od / 2.0, height=rim_h)
    p = bp.part
    p.label = "sim_lunchbox"
    return p


def build_colored_glb(named_shapes: dict[str, object], out_path: Path) -> None:
    scene = trimesh.Scene()
    with tempfile.TemporaryDirectory() as td:
        for name, shape in named_shapes.items():
            tmp = Path(td) / f"{name}.stl"
            export_stl(shape, str(tmp), tolerance=0.04, angular_tolerance=0.1)
            m = trimesh.load(tmp, force="mesh")
            m.apply_scale(0.001)
            rgba = PART_COLORS.get(name, [160, 170, 180, 255])
            m.visual = trimesh.visual.ColorVisuals(
                mesh=m, face_colors=np.tile(np.array(rgba, dtype=np.uint8), (len(m.faces), 1))
            )
            scene.add_geometry(m, node_name=name, geom_name=name)
    scene.export(out_path)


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
            "est_pla_g": round(float(m.volume) * 0.00124 * 0.65, 1),
        }


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    PREVIEW_DIR.mkdir(parents=True, exist_ok=True)
    PRINT_DIR.mkdir(parents=True, exist_ok=True)
    params = json.loads((SRC_DIR / "params.json").read_text(encoding="utf-8"))

    arch_a_raw = build_arch_piece(params, "upper")
    arch_b_raw = build_arch_piece(params, "lower")

    arch_a_asm = arch_a_raw.rotate(Axis.Z, 45)
    arch_b_asm = arch_b_raw.rotate(Axis.Z, -45)
    arch_a_asm.label = "part_A_upper_arch"
    arch_b_asm.label = "part_B_lower_arch"
    sim_box = build_sim_lunchbox(params)

    printable = Compound(children=[arch_a_asm, arch_b_asm], label="P003_v003_X_clamp_measured")
    assert printable.is_valid

    stl_path = OUT_DIR / "model.stl"
    step_path = OUT_DIR / "model.step"
    threemf_path = OUT_DIR / "model.3mf"
    glb_path = OUT_DIR / "model.glb"

    export_stl(printable, str(stl_path), tolerance=0.04, angular_tolerance=0.1)
    export_step(printable, str(step_path))
    m_all = Mesher()
    m_all.add_shape(printable)
    m_all.write(str(threemf_path))

    build_colored_glb(
        {
            "part_A_upper_arch": arch_a_asm,
            "part_B_lower_arch": arch_b_asm,
            "sim_lunchbox": sim_box,
        },
        glb_path,
    )

    a_flat_rot = arch_a_raw.rotate(Axis.X, 90)
    b_flat_rot = arch_b_raw.rotate(Axis.X, 90)
    abb = a_flat_rot.bounding_box()
    bbb = b_flat_rot.bounding_box()
    a_plate = a_flat_rot.moved(Location((128.0 - (abb.min.X + abb.max.X) / 2.0, 72.0 - (abb.min.Y + abb.max.Y) / 2.0, -abb.min.Z)))
    b_plate = b_flat_rot.moved(Location((128.0 - (bbb.min.X + bbb.max.X) / 2.0, 184.0 - (bbb.min.Y + bbb.max.Y) / 2.0, -bbb.min.Z)))
    a_plate.label = "part_A_upper_arch"
    b_plate.label = "part_B_lower_arch"

    a_stat = verify_shape(a_plate, "part_A_upper_arch")
    b_stat = verify_shape(b_plate, "part_B_lower_arch")

    abb2 = a_plate.bounding_box()
    bbb2 = b_plate.bounding_box()
    gap_y = round(bbb2.min.Y - abb2.max.Y, 2)
    plate_comp = Compound(children=[a_plate, b_plate], label="plate_X_clamp_2pcs")
    pbb = plate_comp.bounding_box()
    assert gap_y >= 10.0, f"Plate Y gap too small: {gap_y}"
    assert pbb.min.X >= 10.0 and pbb.max.X <= 246.0, f"Plate X out of 256 bed: {pbb.min.X}..{pbb.max.X}"
    assert pbb.min.Y >= 10.0 and pbb.max.Y <= 246.0, f"Plate Y out of 256 bed: {pbb.min.Y}..{pbb.max.Y}"

    plate_path = PRINT_DIR / "plate_X_clamp_2pcs.3mf"
    m_p = Mesher()
    m_p.add_shape(plate_comp)
    m_p.write(str(plate_path))

    concept_src = PROJECT_DIR.parent / "P002-倒掛架" / "Preview" / "lunchbox_x_cross_clamp.jpg"
    if concept_src.exists():
        Image.open(concept_src).save(PREVIEW_DIR / "cover.png")

    mesh = trimesh.load(stl_path, force="mesh")
    ext = mesh.extents
    checks = {
        "finite": bool(np.isfinite(mesh.vertices).all()),
        "watertight": bool(mesh.is_watertight),
        "symmetric_x_cross": bool(abs(float(ext[0]) - float(ext[1])) < 0.05),
        "part_a_valid_watertight_z0": bool(a_stat["valid"] and a_stat["watertight"] and abs(a_stat["z_min_mm"]) < 1e-3),
        "part_b_valid_watertight_z0": bool(b_stat["valid"] and b_stat["watertight"] and abs(b_stat["z_min_mm"]) < 1e-3),
        "plate_bounds_ok": True,
        "plate_gap_ok": bool(gap_y >= 10.0),
    }

    import build123d

    build_data = {
        "engine": "build123d",
        "revision": REVISION,
        "built_at": datetime.now(timezone.utc).isoformat(),
        "units": {"parameters": "mm", "geometry_engine": "mm", "stl": "mm", "3mf": "mm", "glb": "m"},
        "dimensions_mm": [round(float(x), 3) for x in ext],
        "fit_summary_mm": {
            "lid_rim_od": float(params["lunchbox_lid_od_mm"]),
            "clamp_inner_od": round(float(params["lunchbox_lid_od_mm"]) + 2 * float(params["radial_clearance_mm"]), 2),
            "body_od": float(params["lunchbox_body_od_mm"]),
            "hook_bite_under_body_each_side": float(params["hook_under_body_mm"]),
            "lunchbox_total_height": float(params["lunchbox_height_mm"]),
            "clamp_inner_height": round(float(params["lunchbox_height_mm"]) + float(params["vertical_clearance_mm"]), 2),
        },
        "plate_X_clamp_2pcs": {
            "file": str(plate_path.relative_to(PROJECT_DIR)),
            "gap_y_mm": gap_y,
            "total_est_pla_g": round(a_stat["est_pla_g"] + b_stat["est_pla_g"], 1),
            "parts": [a_stat, b_stat],
        },
        "checks": checks,
        "verified": all(checks.values()),
        "tools": {"build123d": build123d.__version__, "trimesh": trimesh.__version__},
    }
    (OUT_DIR / "build.json").write_text(json.dumps(build_data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    (PREVIEW_DIR / "dimensions.json").write_text(
        json.dumps({"dimensions_mm": build_data["dimensions_mm"], "checks": checks}, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(build_data, ensure_ascii=False, indent=2))
    assert build_data["verified"]


if __name__ == "__main__":
    main()
