#!/usr/bin/env python3
"""P010 v002: ~8-minute PETG anti-stringing test coupon (46mm open span + 45-deg diamond window)."""
from __future__ import annotations

import json
from pathlib import Path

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
    export_stl,
    extrude,
    fillet,
)

PROJECT_DIR = Path(__file__).resolve().parents[2]
OUT_STL = PROJECT_DIR / "Print/v002/petg_stringing_test_8min.stl"


def build_coupon():
    base_w, base_d, base_h = 64.0, 18.0, 2.4
    pillar_w, pillar_d, pillar_h = 6.0, 14.0, 25.6
    gap_w = 46.0
    pillar_x = gap_w / 2.0 + pillar_w / 2.0  # 26.0 -> outer span 58.0, inner span 46.0
    back_t = 2.4
    back_y = pillar_d / 2.0 - back_t  # Y = 4.6 .. 7.0
    total_h = base_h + pillar_h  # 28.0 mm

    with BuildPart() as bp:
        # 1. Flat bed-adhesion base
        with BuildSketch(Plane.XY):
            RectangleRounded(base_w, base_d, radius=2.0)
        extrude(amount=base_h)

        # 2. Left & right pillars separated by a 46 mm open air span
        for sign in (-1.0, 1.0):
            with Locations((sign * pillar_x, 0.0, base_h)):
                Box(pillar_w, pillar_d, pillar_h, align=(Align.CENTER, Align.CENTER, Align.MIN))

        # 3. Thin rear bridge wall (simulates U-cradle backplate with a 45-deg diamond window)
        with Locations((0.0, back_y, base_h)):
            Box(gap_w + 1.0, back_t, pillar_h, align=(Align.CENTER, Align.MIN, Align.MIN))

        # 4. Cut 45-deg diamond cooling window in rear wall (zero overhang)
        win_w, win_h, win_cz = 12.0, 14.0, base_h + pillar_h * 0.5
        hw, hh = win_w / 2.0, win_h / 2.0
        sh = max(0.5, hh - hw)
        with BuildSketch(Plane.XZ.offset(-(back_y + back_t / 2.0))) as sk_win:
            Polygon(
                [
                    (0.0, win_cz - hh),
                    (hw, win_cz - sh),
                    (hw, win_cz + sh),
                    (0.0, win_cz + hh),
                    (-hw, win_cz + sh),
                    (-hw, win_cz - sh),
                ],
                align=None,
            )
            fillet(sk_win.vertices(), radius=1.8)
        extrude(amount=back_t + 4.0, both=True, mode=Mode.SUBTRACT)

        # Gentle vertical edge fillets on pillars
        v_edges = [
            e
            for e in bp.edges().filter_by(Axis.Z)
            if e.center().Z > base_h + 1.0 and abs(abs(e.center().X) - pillar_x) < pillar_w
        ]
        if v_edges:
            fillet(v_edges, radius=1.0)

    return bp.part


def main() -> None:
    OUT_STL.parent.mkdir(parents=True, exist_ok=True)
    part = build_coupon()
    export_stl(part, str(OUT_STL), tolerance=0.02, angular_tolerance=0.08)
    mesh = trimesh.load(OUT_STL, force="mesh")
    est_g = float(mesh.volume) * 0.00127 * 0.65  # ~1.27 g/cm3 PETG with 3-wall/15% infill factor
    print(
        json.dumps(
            {
                "stl": str(OUT_STL),
                "dimensions_mm": [round(float(v), 3) for v in mesh.extents],
                "volume_mm3": round(float(mesh.volume), 3),
                "watertight": bool(mesh.is_watertight),
                "est_petg_g": round(est_g, 2),
            },
            ensure_ascii=False,
            indent=2,
        )
    )
    if not mesh.is_watertight:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
