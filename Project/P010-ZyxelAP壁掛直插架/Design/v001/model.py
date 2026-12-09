#!/usr/bin/env python3
"""Parametric build123d model for P010 Zyxel AP wall-mount drop-in cradle (v001)."""
from __future__ import annotations

import hashlib
import importlib.metadata
import json
import math
import shutil
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import trimesh
from build123d import (
    Align,
    Axis,
    Box,
    BuildPart,
    BuildSketch,
    Locations,
    Mode,
    Plane,
    Polygon,
    RectangleRounded,
    chamfer,
    export_step,
    export_stl,
    extrude,
    fillet,
)

DESIGN_DIR = Path(__file__).resolve().parent
REVISION = DESIGN_DIR.name
PROJECT_DIR = DESIGN_DIR.parents[1]


def _digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def build(params: dict):
    """Build the support-free Z-up U-slot wall-mount cradle for Zyxel AP."""
    inner_w = float(params["inner_w"])
    inner_d = float(params["inner_d"])
    inner_h = float(params["inner_h"])
    back_t = float(params["back_t"])
    side_t = float(params["side_t"])
    front_t = float(params["front_t"])
    bottom_t = float(params["bottom_t"])
    front_rail_w = float(params["front_rail_w"])
    front_bottom_h = float(params["front_bottom_h"])
    rib_p = float(params["rib_protrusion"])
    rib_w = float(params["rib_w"])
    rib_x = float(params["rib_offset_x"])
    back_vw = float(params["back_vent_w"])
    back_vh = float(params["back_vent_h"])
    back_vz = float(params["back_vent_center_z"])
    side_vw = float(params["side_vent_w"])
    side_vh = float(params["side_vent_h"])
    side_vz = float(params["side_vent_center_z"])
    bot_sw = float(params["bottom_slot_w"])
    bot_sd = float(params["bottom_slot_d"])
    bot_bridge = float(params["bottom_bridge_w"])
    lead_in = float(params["lead_in_chamfer"])
    front_fillet = float(params["outer_front_fillet"])

    outer_w = inner_w + 2.0 * side_t
    outer_d = back_t + inner_d + front_t
    outer_h = bottom_t + inner_h
    front_open_w = inner_w - 2.0 * front_rail_w
    cavity_y_mid = back_t + inner_d / 2.0

    with BuildPart() as bp:
        # 1. Outer solid block: back flat face at Y=0, bottom face at Z=0
        Box(outer_w, outer_d, outer_h, align=(Align.CENTER, Align.MIN, Align.MIN))

        # Round the two front vertical outer corners (keep Y=0 back completely flat)
        if front_fillet > 0:
            front_v_edges = [
                e for e in bp.edges().filter_by(Axis.Z) if abs(e.center().Y - outer_d) < 0.05
            ]
            if front_v_edges:
                fillet(front_v_edges, radius=front_fillet)

        # 2. Cut main AP insertion cavity (open at top Z=outer_h)
        with Locations((0.0, back_t, bottom_t)):
            Box(
                inner_w,
                inner_d,
                inner_h + 2.0,
                align=(Align.CENTER, Align.MIN, Align.MIN),
                mode=Mode.SUBTRACT,
            )

        # 3. Cut large front central window (leaves left/right front rails + bottom front lip)
        with Locations((0.0, back_t + inner_d - 1.0, bottom_t + front_bottom_h)):
            Box(
                front_open_w,
                front_t + 2.0,
                outer_h - bottom_t - front_bottom_h + 2.0,
                align=(Align.CENTER, Align.MIN, Align.MIN),
                mode=Mode.SUBTRACT,
            )

        # 4. Add backplate inner vertical spacer ribs (keeps center pocket clear for rear clip)
        rib_h = inner_h - 4.0
        rib_top_z = bottom_t + rib_h
        for sign in (-1.0, 1.0):
            with Locations((sign * rib_x, back_t, bottom_t)):
                Box(
                    rib_w,
                    rib_p,
                    rib_h,
                    align=(Align.CENTER, Align.MIN, Align.MIN),
                    mode=Mode.ADD,
                )
            # 45-deg top lead-in bevel on each rib (sloping from Y=back_t at top to Y=back_t+rib_p below)
            with BuildSketch(Plane.YZ.offset(sign * rib_x - (rib_w + 1.0) / 2.0)):
                Polygon(
                    [
                        (back_t, rib_top_z),
                        (back_t, rib_top_z + 0.5),
                        (back_t + rib_p + 0.5, rib_top_z + 0.5),
                        (back_t + rib_p + 0.5, rib_top_z - rib_p),
                        (back_t + rib_p, rib_top_z - rib_p),
                    ],
                    align=None,
                )
            extrude(amount=rib_w + 1.0, mode=Mode.SUBTRACT)

        # 5. Cut central 45-deg diamond/octagonal cooling window in backplate
        half_bw = back_vw / 2.0
        half_bh = back_vh / 2.0
        straight_bh = max(0.5, half_bh - half_bw)
        with BuildSketch(Plane.XZ.offset(-back_t / 2.0)):
            Polygon(
                [
                    (0.0, back_vz - half_bh),
                    (half_bw, back_vz - straight_bh),
                    (half_bw, back_vz + straight_bh),
                    (0.0, back_vz + half_bh),
                    (-half_bw, back_vz + straight_bh),
                    (-half_bw, back_vz - straight_bh),
                ],
                align=None,
            )
        extrude(amount=back_t + 4.0, both=True, mode=Mode.SUBTRACT)

        # 6. Cut left & right 45-deg side wall cooling windows
        half_sy = side_vw / 2.0
        half_sz = side_vh / 2.0
        straight_sz = max(0.5, half_sz - half_sy)
        for sign in (-1.0, 1.0):
            x_center = sign * (inner_w / 2.0 + side_t / 2.0)
            with BuildSketch(Plane.YZ.offset(x_center)):
                Polygon(
                    [
                        (cavity_y_mid, side_vz - half_sz),
                        (cavity_y_mid + half_sy, side_vz - straight_sz),
                        (cavity_y_mid + half_sy, side_vz + straight_sz),
                        (cavity_y_mid, side_vz + half_sz),
                        (cavity_y_mid - half_sy, side_vz + straight_sz),
                        (cavity_y_mid - half_sy, side_vz - straight_sz),
                    ],
                    align=None,
                )
            extrude(amount=side_t + 4.0, both=True, mode=Mode.SUBTRACT)

        # 7. Cut 2 bottom ventilation slots (symmetric across central reinforcing bridge)
        slot_x_center = bot_bridge / 2.0 + bot_sw / 2.0
        with BuildSketch(Plane.XY.offset(-1.0)):
            with Locations((slot_x_center, cavity_y_mid), (-slot_x_center, cavity_y_mid)):
                RectangleRounded(bot_sw, bot_sd, radius=4.0)
        extrude(amount=bottom_t + 2.0, mode=Mode.SUBTRACT)

        # 8. 45-deg top entry lead-in chamfer on inner cavity walls
        if lead_in > 0:
            top_inner_edges = [
                e
                for e in bp.edges()
                if abs(e.center().Z - outer_h) < 0.05
                and (
                    (abs(abs(e.center().X) - inner_w / 2.0) < 0.05 and e.center().Y >= back_t - 0.05)
                    or (abs(e.center().Y - back_t) < 0.05 and abs(e.center().X) <= inner_w / 2.0 + 0.05)
                )
            ]
            if top_inner_edges:
                chamfer(top_inner_edges, length=lead_in)

    return bp.part


def main() -> None:
    params = json.loads((DESIGN_DIR / "params.json").read_text(encoding="utf-8"))
    out_dir = PROJECT_DIR / "Exports" / REVISION
    print_dir = PROJECT_DIR / "Print" / REVISION
    out_dir.mkdir(parents=True, exist_ok=True)
    print_dir.mkdir(parents=True, exist_ok=True)

    part = build(params)
    step_path = out_dir / "model.step"
    stl_path = out_dir / "model.stl"
    glb_path = out_dir / "model.glb"
    print_stl_path = print_dir / "zyxel_ap_wall_mount_v001.stl"

    export_step(part, str(step_path))
    export_stl(part, str(stl_path), tolerance=0.02, angular_tolerance=0.08)
    shutil.copy2(stl_path, print_stl_path)

    mesh = trimesh.load(stl_path, force="mesh")
    presentation = mesh.copy()
    presentation.apply_scale(0.001)
    presentation.apply_transform(trimesh.transformations.rotation_matrix(-math.pi / 2.0, [1, 0, 0]))
    presentation.export(glb_path)

    checks = {
        "finite": bool(np.isfinite(mesh.vertices).all()),
        "watertight": bool(mesh.is_watertight),
        "consistent_winding": bool(mesh.is_winding_consistent),
        "positive_volume": bool(mesh.volume > 0),
        "nonzero_dimensions": bool((mesh.extents > 0).all()),
        "within_conservative_x2d_volume": bool((mesh.extents <= [235.5, 256, 256]).all()),
    }
    expected = params.get("expected_dimensions_mm")
    if expected:
        checks["expected_dimensions"] = bool(np.allclose(mesh.extents, expected, atol=0.15))

    data = {
        "engine": "build123d",
        "revision": REVISION,
        "built_at": datetime.now(timezone.utc).isoformat(),
        "units": {"parameters": "mm", "geometry_engine": "mm", "stl": "mm", "glb": "m"},
        "dimensions_mm": [round(float(x), 3) for x in mesh.extents],
        "volume_mm3": round(float(mesh.volume), 3),
        "checks": checks,
        "verified": all(checks.values()),
        "tools": {"build123d": importlib.metadata.version("build123d")},
        "source_sha256": {
            str(f.relative_to(PROJECT_DIR)): _digest(f)
            for f in sorted(DESIGN_DIR.rglob("*"))
            if f.is_file() and "__pycache__" not in f.parts
        },
        "artifacts": {
            str(f.relative_to(PROJECT_DIR)): _digest(f)
            for d in (out_dir, print_dir)
            for f in sorted(d.glob("*"))
            if f.is_file()
        },
    }
    (out_dir / "build.json").write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(data, ensure_ascii=False, indent=2))
    if not data["verified"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
