#!/usr/bin/env python3
"""True mid-wall (ZERO elephant's foot) male dovetail micro-gauge:
c_f = 0.00, -0.05, -0.10, -0.15, -0.20, -0.25 mm (tagged 00, -05, -10, -15, -20, -25).

Key fix over v018 gauge:
  - Bottom face (Z = 0) has a 0.50mm 45-deg chamfer on the dovetail contour,
    100% eliminating first-layer elephant's foot so the fit matches the true
    mid-wall of Part B/C AND the elevated Z=3..11mm plugs of Part D!
  - Total thickness = 6.0mm (leaving 4.9mm of pure straight wall after 0.5mm bottom
    + 0.6mm top chamfers) so you feel true flank engagement, not a 0.2mm brim.
"""
from __future__ import annotations

import json
import sys
import tempfile
from pathlib import Path

import trimesh
from build123d import (
    Align,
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
REVISION = "v019"
SRC_DIR = PROJECT_DIR / "Design" / REVISION
PRINT_DIR = PROJECT_DIR / "Print" / REVISION

sys.path.insert(0, str(PROJECT_DIR / "Design" / "v016"))
import model as v016_model  # noqa: E402


def build_clean_tab(params: dict, c_f: float, tag: str) -> object:
    # Keep roof clearance positive (+0.10mm) so tip NEVER bottoms out before flanks!
    c_t = 0.10
    male_d, male_n, male_h, _ = v016_model.compute_male_dovetail(params, c_f, c_t)

    grip_len = 16.0
    grip_w = 18.0
    thick_z = 6.0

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

        with BuildSketch(Plane.XY.offset(thick_z)) as sk_txt:
            with Locations((-grip_len * 0.52, 0.0)):
                Text(tag, font_size=5.6, font_style=FontStyle.BOLD, align=(Align.CENTER, Align.CENTER))
        extrude(sk_txt.sketch, amount=-0.6, mode=Mode.SUBTRACT)

        # Chamfer BOTH top (0.6mm lead-in) AND bottom (0.5mm elephant-foot removal) on dovetail!
        top_dt = [e for e in bp.edges() if abs(e.center().Z - thick_z) < 0.1 and e.center().X > 0.1]
        if top_dt:
            chamfer(top_dt, length=0.6)
        bot_dt = [e for e in bp.edges() if abs(e.center().Z) < 0.1 and e.center().X > 0.1]
        if bot_dt:
            chamfer(bot_dt, length=0.5)

    p = bp.part
    p.label = f"clean_cf_{tag.replace('-', 'm')}"
    return p


def main() -> None:
    PRINT_DIR.mkdir(parents=True, exist_ok=True)
    params = json.loads((SRC_DIR / "params.json").read_text(encoding="utf-8"))

    steps = [
        (0.00, "00"),
        (-0.05, "-05"),
        (-0.10, "-10"),
        (-0.15, "-15"),
        (-0.20, "-20"),
        (-0.25, "-25"),
    ]

    pieces = []
    stats = []
    for idx, (cf, tag) in enumerate(steps):
        p = build_clean_tab(params, cf, tag)
        x_pos = 58.0 + idx * 28.0
        p_placed = p.moved(Location((x_pos, 128.0, 0.0)))
        p_placed.label = p.label
        pieces.append(p_placed)

        with tempfile.TemporaryDirectory() as td:
            f = Path(td) / f"{idx}.stl"
            export_stl(p_placed, str(f), tolerance=0.04, angular_tolerance=0.1)
            m = trimesh.load(f, force="mesh")
            stats.append({
                "tag": tag,
                "c_f_mm": cf,
                "valid": bool(p_placed.is_valid),
                "watertight": bool(m.is_watertight),
                "vol_mm3": round(float(m.volume), 1),
            })

    comp = Compound(children=pieces, label="no_elephant_gauge_00_to_m25")
    out_3mf = PRINT_DIR / "no_elephant_gauge_00_to_m25.3mf"
    mesher = Mesher()
    mesher.add_shape(comp)
    mesher.write(str(out_3mf))

    total_vol = sum(s["vol_mm3"] for s in stats)
    report = {
        "file": str(out_3mf.relative_to(PROJECT_DIR)),
        "est_total_pla_g": round(total_vol * 0.00124 * 0.65, 1),
        "pieces": stats,
    }
    print(json.dumps(report, ensure_ascii=False, indent=2))
    assert all(s["valid"] and s["watertight"] for s in stats)


if __name__ == "__main__":
    main()
