#!/usr/bin/env python3
"""Ultra-lightweight 5-step male dovetail micro-gauge (c_f = 0.20, 0.15, 0.10, 0.05, 0.00 mm)
for fast (<8 min, ~5g total) fit testing on already-printed P002 v014 Part A1/A2!
"""
from __future__ import annotations

import json
import sys
import tempfile
from pathlib import Path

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
    Text,
    chamfer,
    export_stl,
    extrude,
    make_face,
)

PROJECT_DIR = Path(__file__).resolve().parents[2]
REVISION = "v018"
SRC_DIR = PROJECT_DIR / "Design" / REVISION
PRINT_DIR = PROJECT_DIR / "Print" / REVISION

sys.path.insert(0, str(PROJECT_DIR / "Design" / "v016"))
import model as v016_model  # noqa: E402


def build_micro_tab(params: dict, c_f: float, tag: str) -> object:
    """Build one tiny 4mm-thick male dovetail test tab with a 16mm finger grip & engraved label.
    Laid directly flat on XY plane (Z in [0, 4.0mm]) matching the exact print orientation of B/C!
    """
    c_t = max(0.05, c_f)  # Keep at least 0.05mm roof clearance so tip never bottoms out before flanks
    male_d, male_n, male_h, _ = v016_model.compute_male_dovetail(params, c_f, c_t)

    grip_len = 16.0
    grip_w = 18.0
    thick_z = 4.0

    # Profile in XY:
    # Grip body: X in [-grip_len, 0], Y in [-grip_w/2, +grip_w/2]
    # Male dovetail protrudes +X from X = 0 to X = male_d
    pts = [
        (-grip_len, -grip_w / 2.0),
        (0.0, -grip_w / 2.0),
        (0.0, -male_n / 2.0),
        (male_d, -male_h / 2.0),
        (male_d, male_h / 2.0),
        (0.0, male_n / 2.0),
        (0.0, grip_w / 2.0),
        (-grip_len, grip_w / 2.0),
    ]

    with BuildPart() as bp:
        with BuildSketch(Plane.XY) as sk:
            with BuildLine():
                Polyline(*pts, close=True)
            make_face()
        extrude(sk.sketch, amount=thick_z)

        # Engrave clear 2-digit tag ("20", "15", "10", "05", "00") on top face (Z = thick_z)
        with BuildSketch(Plane.XY.offset(thick_z)) as sk_txt:
            with Locations((-grip_len * 0.52, 0.0)):
                Text(tag, font_size=6.8, font_style=FontStyle.BOLD, align=(Align.CENTER, Align.CENTER))
        extrude(sk_txt.sketch, amount=-0.6, mode=Mode.SUBTRACT)

        # 0.6mm lead-in chamfer on top dovetail edges (Z = thick_z, X > 0.2) matching B/C insertion face
        lead_edges = [
            e for e in bp.edges()
            if abs(e.center().Z - thick_z) < 0.1 and e.center().X > 0.2
        ]
        if lead_edges:
            chamfer(lead_edges, length=0.6)

    p = bp.part
    p.label = f"dovetail_cf_{tag}"
    return p


def main() -> None:
    PRINT_DIR.mkdir(parents=True, exist_ok=True)
    params = json.loads((SRC_DIR / "params.json").read_text(encoding="utf-8"))

    steps = [
        (0.20, "20"),
        (0.15, "15"),
        (0.10, "10"),
        (0.05, "05"),
        (0.00, "00"),
    ]

    pieces = []
    stats = []
    for idx, (cf, tag) in enumerate(steps):
        p = build_micro_tab(params, cf, tag)
        # Arrange in a compact horizontal row centered on A1 bed (cx=128, cy=128)
        x_pos = 72.0 + idx * 28.0
        p_placed = p.move(Location((x_pos, 128.0, 0.0)))
        p_placed.label = f"dovetail_cf_{tag}"
        pieces.append(p_placed)

        with tempfile.TemporaryDirectory() as td:
            f = Path(td) / f"{tag}.stl"
            export_stl(p_placed, str(f), tolerance=0.04, angular_tolerance=0.1)
            m = trimesh.load(f, force="mesh")
            stats.append({
                "tag": tag,
                "c_f_mm": cf,
                "valid": bool(p_placed.is_valid),
                "watertight": bool(m.is_watertight),
                "vol_mm3": round(float(m.volume), 1),
            })

    comp = Compound(children=pieces, label="micro_dovetail_gauge_00_to_20")
    out_3mf = PRINT_DIR / "micro_dovetail_gauge_00_to_20.3mf"
    mesher = Mesher()
    mesher.add_shape(comp)
    mesher.write(str(out_3mf))

    bb = comp.bounding_box()
    total_vol = sum(s["vol_mm3"] for s in stats)
    report = {
        "file": str(out_3mf.relative_to(PROJECT_DIR)),
        "plate_size_mm": [round(bb.size.X, 1), round(bb.size.Y, 1), round(bb.size.Z, 1)],
        "z_min_mm": round(bb.min.Z, 3),
        "total_volume_mm3": round(total_vol, 1),
        "est_total_pla_g": round(total_vol * 0.00124 * 0.65, 1),
        "pieces": stats,
    }
    print(json.dumps(report, ensure_ascii=False, indent=2))
    assert all(s["valid"] and s["watertight"] for s in stats)
    assert abs(report["z_min_mm"]) < 1e-3


if __name__ == "__main__":
    main()
