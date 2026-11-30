#!/usr/bin/env python3
"""Export Bambu Lab A1 (256x256x256mm) ready-to-slice, zero-support flat 3MF plates for P002 v014."""
from __future__ import annotations

import json
import sys
from pathlib import Path

from build123d import Axis, Compound, Location, Mesher

PROJECT_DIR = Path(__file__).resolve().parents[2]
REVISION = "v014"
SRC_DIR = PROJECT_DIR / "Design" / REVISION
PRINT_DIR = PROJECT_DIR / "Print" / REVISION

sys.path.insert(0, str(SRC_DIR))
import model  # noqa: E402


def center_on_bed(shape, cx: float = 128.0, cy: float = 128.0):
    """Move shape so its XY center is at (cx, cy) and its bottom sits cleanly on Z = 0."""
    bb = shape.bounding_box()
    dx = cx - (bb.min.X + bb.max.X) / 2.0
    dy = cy - (bb.min.Y + bb.max.Y) / 2.0
    dz = -bb.min.Z
    return shape.move(Location((dx, dy, dz)))


def write_3mf(shapes: list, out_path: Path, label: str) -> dict:
    comp = Compound(children=shapes, label=label) if len(shapes) > 1 else shapes[0]
    mesher = Mesher()
    mesher.add_shape(comp)
    mesher.write(str(out_path))
    bb = comp.bounding_box()
    return {
        "file": str(out_path.relative_to(PROJECT_DIR)),
        "size_mm": [round(bb.size.X, 2), round(bb.size.Y, 2), round(bb.size.Z, 2)],
        "z_min_mm": round(bb.min.Z, 3),
        "fits_a1_256": bool(bb.size.X <= 256.0 and bb.size.Y <= 256.0 and bb.size.Z <= 256.0),
    }


def main() -> None:
    PRINT_DIR.mkdir(parents=True, exist_ok=True)
    params = json.loads((SRC_DIR / "params.json").read_text(encoding="utf-8"))

    # Build raw assembled parts
    a_l = model.build_part_a(params, "left")
    a_r = model.build_part_a(params, "right")
    b = model.build_sliding_bar(
        params,
        y_center=float(params["part_b_y_center_mm"]),
        bar_thickness_y=float(params["part_b_thickness_y_mm"]),
        label="part_B_rear_lock",
    )
    c = model.build_sliding_bar(
        params,
        y_center=float(params["part_c_y_center_mm"]),
        bar_thickness_y=float(params["part_c_thickness_y_mm"]),
        label="part_C_front_stop",
    )
    d = model.build_part_d(params)

    # 1. Orient Part A_left: outer face (-X) down on Z=0 -> rotate -90 deg around Y, then 45 deg around Z
    a_l_flat = center_on_bed(a_l.rotate(Axis.Y, -90).rotate(Axis.Z, 45), 128.0, 128.0)
    a_l_flat.label = "part_A_left"

    # 2. Orient Part A_right: outer face (+X) down on Z=0 -> rotate +90 deg around Y, then 45 deg around Z
    a_r_flat = center_on_bed(a_r.rotate(Axis.Y, 90).rotate(Axis.Z, 45), 128.0, 128.0)
    a_r_flat.label = "part_A_right"

    # 3. Orient Part D: front aesthetic face (-Y) down on textured PEI bed (Z=0), plugs pointing +Z -> rotate -90 deg around X
    d_flat = center_on_bed(d.rotate(Axis.X, -90), 128.0, 82.0)
    d_flat.label = "part_D_front_cover"

    # 4. Orient Part B & Part C: flat on bed (Z=0), thickness = 8mm along Z -> rotate -90 deg around X
    b_flat = center_on_bed(b.rotate(Axis.X, -90), 128.0, 155.0)
    b_flat.label = "part_B_rear_lock"

    c_flat = center_on_bed(c.rotate(Axis.X, -90), 128.0, 200.0)
    c_flat.label = "part_C_front_stop"

    report = {
        "revision": REVISION,
        "printer": "Bambu Lab A1 (256x256x256mm)",
        "plates": [
            write_3mf([a_l_flat], PRINT_DIR / "plate1_part_A_left.3mf", "plate1_part_A_left"),
            write_3mf([a_r_flat], PRINT_DIR / "plate2_part_A_right.3mf", "plate2_part_A_right"),
            write_3mf(
                [d_flat, b_flat, c_flat],
                PRINT_DIR / "plate3_parts_B_C_D.3mf",
                "plate3_parts_B_C_D",
            ),
        ],
    }

    # Also export an all-in-one flat oriented 3MF (for users who prefer auto-arrange in Bambu Studio)
    a_l_row = center_on_bed(a_l.rotate(Axis.Y, -90), 60.0, 140.0)
    a_l_row.label = "part_A_left"
    a_r_row = center_on_bed(a_r.rotate(Axis.Y, 90), 185.0, 140.0)
    a_r_row.label = "part_A_right"
    d_row = center_on_bed(d.rotate(Axis.X, -90), 330.0, 75.0)
    d_row.label = "part_D_front_cover"
    b_row = center_on_bed(b.rotate(Axis.X, -90), 330.0, 150.0)
    b_row.label = "part_B_rear_lock"
    c_row = center_on_bed(c.rotate(Axis.X, -90), 330.0, 198.0)
    c_row.label = "part_C_front_stop"

    all_comp = Compound(children=[a_l_row, a_r_row, d_row, b_row, c_row], label="all_parts_flat")
    mesher = Mesher()
    mesher.add_shape(all_comp)
    all_path = PRINT_DIR / "all_parts_flat.3mf"
    mesher.write(str(all_path))
    report["all_parts_flat"] = str(all_path.relative_to(PROJECT_DIR))

    (PRINT_DIR / "plates.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(report, ensure_ascii=False, indent=2))
    assert all(p["fits_a1_256"] and abs(p["z_min_mm"]) < 1e-3 for p in report["plates"])


if __name__ == "__main__":
    main()
