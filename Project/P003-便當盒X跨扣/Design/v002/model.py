#!/usr/bin/env python3
"""P003 v002: Sleek Low-Profile Bottom + Full-Perimeter Rounded Corners 2-Piece X-Cross Clamp.

Upgrades from v001:
  1. Reduced bottom thumb flare from 5.5mm -> 1.5mm (sleek, bag-friendly, zero snagging).
  2. Rounded EVERY sharp 2D profile vertex (hub ramps R3.0, outer top R7.0, inner top R4.5,
     bottom outer/flare R2.0, hook tip R1.4, inner bottom R2.0) AND added 1.2mm 3D edge fillets
     on all exposed outer/inner edges (keeping only the central half-lap interlock crisp).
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
REVISION = "v002"
SRC_DIR = PROJECT_DIR / "Design" / REVISION
OUT_DIR = PROJECT_DIR / "Exports" / REVISION
PREVIEW_DIR = PROJECT_DIR / "Preview" / REVISION
PRINT_DIR = PROJECT_DIR / "Print" / REVISION

PART_COLORS = {
    "part_A_upper_arch": [48, 102, 160, 255],
    "part_B_lower_arch": [64, 128, 192, 255],
    "sim_lunchbox": [188, 196, 204, 175],
}


def build_arch_piece(params: dict, role: str) -> object:
    od = float(params["lunchbox_od_mm"])
    H = float(params["lunchbox_height_mm"])
    r_clr = float(params["radial_clearance_mm"])
    v_clr = float(params["vertical_clearance_mm"])
    arm_w = float(params["arm_width_mm"])
    t_arm = float(params["arm_thickness_mm"])
    t_hub = float(params["hub_thickness_mm"])
    l_hub = float(params["hub_length_mm"])
    slot_clr = float(params["interlock_clearance_mm"])
    hook_in = float(params["hook_inward_mm"])
    t_hook = float(params["hook_tip_thickness_mm"])
    flare_out = float(params["thumb_flare_out_mm"])
    r_edge = float(params["edge_fillet_mm"])

    x_in = od / 2.0 + r_clr          # 71.6 mm
    x_out = x_in + t_arm             # 75.0 mm
    x_hook = x_in - hook_in          # 66.6 mm
    x_flare = x_out + flare_out      # 76.5 mm (subtle 1.5mm low-profile swell!)

    z_top_in = H + v_clr             # 72.4 mm
    z_top_out = z_top_in + t_arm     # 75.8 mm
    z_hub_top = z_top_in + t_hub     # 77.6 mm
    z_bot_in = 0.0
    z_bot_out = -t_hook              # -3.4 mm

    x_hub = l_hub / 2.0              # 16.0 mm
    x_ramp = x_hub + 10.0            # 26.0 mm (gentle ramp)

    # Clean counter-clockwise 2D profile with zero tiny sliver segments so EVERY vertex fillets cleanly!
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

            # Fillet EVERY single 2D profile vertex by group (note: inside BuildSketch, 2D coords are v.X and v.Y!)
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
            fillet(verts_near([(x_hook, z_bot_out), (x_hook, z_bot_in)], "hook_tip"), radius=1.4)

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

        # 3D perimeter edge fillets on BOTH Y = +-arm_w/2 faces (skip only the notch cutout walls!)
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
    od = float(params["lunchbox_od_mm"])
    H = float(params["lunchbox_height_mm"])
    with BuildPart() as bp:
        with Locations((0.0, 0.0, H / 2.0)):
            Cylinder(radius=od / 2.0, height=H)
        with Locations((0.0, 0.0, H - 5.0)):
            Cylinder(radius=od / 2.0 + 0.4, height=10.0)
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

    printable = Compound(children=[arch_a_asm, arch_b_asm], label="P003_v002_X_clamp_rounded")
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
    a_plate = a_flat_rot.moved(Location((128.0 - (abb.min.X + abb.max.X) / 2.0, 74.0 - (abb.min.Y + abb.max.Y) / 2.0, -abb.min.Z)))
    b_plate = b_flat_rot.moved(Location((128.0 - (bbb.min.X + bbb.max.X) / 2.0, 182.0 - (bbb.min.Y + bbb.max.Y) / 2.0, -bbb.min.Z)))
    a_plate.label = "part_A_upper_arch"
    b_plate.label = "part_B_lower_arch"

    a_stat = verify_shape(a_plate, "part_A_upper_arch")
    b_stat = verify_shape(b_plate, "part_B_lower_arch")

    abb2 = a_plate.bounding_box()
    bbb2 = b_plate.bounding_box()
    gap_y = round(bbb2.min.Y - abb2.max.Y, 2)
    plate_comp = Compound(children=[a_plate, b_plate], label="plate_X_clamp_2pcs")
    pbb = plate_comp.bounding_box()
    assert gap_y >= 10.0
    assert pbb.min.X >= 10.0 and pbb.max.X <= 246.0
    assert pbb.min.Y >= 10.0 and pbb.max.Y <= 246.0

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
