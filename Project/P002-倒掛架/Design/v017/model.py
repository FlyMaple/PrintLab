#!/usr/bin/env python3
"""P002 v017: 2x2 Showcase Wall of 4 Tech-Style Front Cover Plate D Candidates.

All 4 plates share the exact v016 dimensions (138 x 88 x 3.0mm, R4.5 corners)
and use 0.6mm deep grooves designed for 100% support-free face-down PEI printing:
  - D1 (Top-Left):     Cyber / Mecha chamfered tech frame + angled vents + center bar
  - D2 (Top-Right):    Minimalist Braun/TE asymmetric horizontal louver grille
  - D3 (Bottom-Left):  Gradient hexagonal tech matrix (corner fade-out)
  - D4 (Bottom-Right): Tactical spec lines + corner crosshairs + "SKYE // 02"
"""
from __future__ import annotations

import hashlib
import json
import math
import tempfile
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import trimesh
from build123d import (
    Align,
    BuildLine,
    BuildPart,
    BuildSketch,
    Circle,
    Compound,
    FontStyle,
    Location,
    Locations,
    Mesher,
    Mode,
    Plane,
    Polyline,
    Rectangle,
    RectangleRounded,
    RegularPolygon,
    SlotOverall,
    Text,
    export_stl,
    extrude,
    fillet,
    make_face,
)

PROJECT_DIR = Path(__file__).resolve().parents[2]
REVISION = "v017"
SRC_DIR = PROJECT_DIR / "Design" / REVISION
OUT_DIR = PROJECT_DIR / "Exports" / REVISION
PREVIEW_DIR = PROJECT_DIR / "Preview" / REVISION

W = 138.0
H = 88.0
T = 3.0
R_CORNER = 4.5
GROOVE_DEPTH = 0.65  # 0.65mm (~3 layers at 0.2mm): sharp shadow & zero-support bridgeable


def make_base_plate() -> BuildPart:
    """Create base plate lying in XZ plane (front face at Y = 0 facing -Y, thickness along +Y)."""
    front_plane = Plane(origin=(0.0, 0.0, 0.0), x_dir=(1, 0, 0), z_dir=(0, 1, 0))
    # Remember: x_dir=(1,0,0), z_dir=(0,1,0) => local Y = -Z!
    bp = BuildPart()
    with bp:
        with BuildSketch(front_plane) as sk:
            RectangleRounded(W, H, radius=R_CORNER)
        extrude(sk.sketch, amount=T)
        front_edges = [e for e in bp.edges() if abs(e.center().Y) < 0.1]
        if front_edges:
            fillet(front_edges, radius=1.0)
    return bp


def front_sketch_plane() -> Plane:
    return Plane(origin=(0.0, 0.0, 0.0), x_dir=(1, 0, 0), z_dir=(0, 1, 0))


def build_d1_mecha() -> object:
    """D1: Cyber / Mecha chamfered outer tech frame + side angled vents + bottom pill accent."""
    bp = make_base_plate()
    fp = front_sketch_plane()
    with bp:
        # 1. Outer octagonal chamfered tech border groove (ring width 1.6mm)
        ow, oh, oc = W - 16.0, H - 16.0, 12.0
        iw, ih, ic = ow - 3.2, oh - 3.2, oc - 1.3

        def oct_pts(w, h, c):
            hw, hh = w / 2.0, h / 2.0
            return [
                (-hw + c, -hh), (hw - c, -hh), (hw, -hh + c), (hw, hh - c),
                (hw - c, hh), (-hw + c, hh), (-hw, hh - c), (-hw, -hh + c),
            ]

        with BuildSketch(fp) as sk_frame:
            with BuildLine():
                Polyline(*oct_pts(ow, oh, oc), close=True)
            make_face()
            with BuildLine():
                Polyline(*oct_pts(iw, ih, ic), close=True)
            make_face(mode=Mode.SUBTRACT)
        extrude(sk_frame.sketch, amount=GROOVE_DEPTH, mode=Mode.SUBTRACT)

        # 2. Left & right symmetrical 45-deg angled mecha vents (3 slots each side)
        with BuildSketch(fp) as sk_vents:
            for side in (-1.0, 1.0):
                for idx in (-1, 0, 1):
                    x_pos = side * 42.0
                    y_pos = idx * 8.0 - 4.0
                    rot = 45.0 if side > 0 else -45.0
                    with Locations((x_pos, y_pos)):
                        SlotOverall(16.0, 2.0, rotation=rot)
        extrude(sk_vents.sketch, amount=GROOVE_DEPTH, mode=Mode.SUBTRACT)

        # 3. Center-bottom minimalist pill status bar (local Y = +20 is lower on screen since local Y = -Z)
        with BuildSketch(fp) as sk_pill:
            with Locations((0.0, 22.0)):
                SlotOverall(44.0, 2.6)
            with Locations((0.0, -22.0)):
                SlotOverall(20.0, 1.8)
        extrude(sk_pill.sketch, amount=GROOVE_DEPTH, mode=Mode.SUBTRACT)

    p = bp.part
    p.label = "D1_mecha_panel"
    return p


def build_d2_minimal_louver() -> object:
    """D2: Braun / Teenage Engineering minimalist asymmetric horizontal louver grille."""
    bp = make_base_plate()
    fp = front_sketch_plane()
    with bp:
        # Right-side 7 evenly spaced rounded horizontal grooves (x = +32, length 44mm)
        with BuildSketch(fp) as sk:
            for i in range(7):
                y_loc = -24.0 + i * 8.0
                with Locations((32.0, y_loc)):
                    SlotOverall(44.0, 2.0)
            # Subtle minimalist indicator dot on top-left (local Y = -24 is top)
            with Locations((-46.0, -24.0)):
                Circle(2.6)
            # Thin crisp accent line below dot
            with Locations((-36.0, 24.0)):
                SlotOverall(24.0, 1.6)
        extrude(sk.sketch, amount=GROOVE_DEPTH, mode=Mode.SUBTRACT)

    p = bp.part
    p.label = "D2_minimal_louver"
    return p


def build_d3_hex_matrix() -> object:
    """D3: Diagonal gradient hexagonal tech grid (fade-out from bottom-right corner)."""
    bp = make_base_plate()
    fp = front_sketch_plane()

    # Hex grid spacing
    pitch_x = 13.5
    pitch_y = 11.7
    with bp:
        with BuildSketch(fp) as sk:
            for row in range(-3, 4):
                for col in range(-4, 5):
                    cx = col * pitch_x + (pitch_x / 2.0 if row % 2 else 0.0)
                    cy = row * pitch_y
                    # Keep safe margin from plate border
                    if abs(cx) > W / 2.0 - 11.0 or abs(cy) > H / 2.0 - 11.0:
                        continue
                    # Gradient mask: dense & larger toward bottom-right (cx > 0, cy > 0), fading toward top-left
                    score = (cx / 60.0) + (cy / 40.0)
                    if score < -0.15:
                        continue
                    # Size tapers smoothly from 5.4mm down to 2.8mm
                    r_outer = min(5.4, max(2.6, 3.3 + score * 1.4))
                    with Locations((cx, cy)):
                        RegularPolygon(radius=r_outer, side_count=6, rotation=30)
                        if r_outer > 3.6:
                            RegularPolygon(radius=r_outer - 1.5, side_count=6, rotation=30, mode=Mode.SUBTRACT)
        extrude(sk.sketch, amount=GROOVE_DEPTH, mode=Mode.SUBTRACT)

    p = bp.part
    p.label = "D3_hex_matrix"
    return p


def build_d4_tactical_spec() -> object:
    """D4: Tactical spec divider lines + corner crosshairs + barcode ticks + 'SKYE // 02'."""
    bp = make_base_plate()
    fp = front_sketch_plane()
    with bp:
        with BuildSketch(fp) as sk:
            # Top & bottom horizontal tech divider lines
            with Locations((0.0, -28.0)):
                SlotOverall(112.0, 1.5)
            with Locations((0.0, 28.0)):
                SlotOverall(112.0, 1.5)

            # 4 corner micro registration crosshairs
            for sx in (-1.0, 1.0):
                for sy in (-1.0, 1.0):
                    with Locations((sx * 54.0, sy * 20.0)):
                        Rectangle(5.0, 1.2)
                        Rectangle(1.2, 5.0)

            # Bottom-left geometric barcode ticks (5 short vertical bars)
            bar_widths = [2.4, 1.4, 3.0, 1.4, 2.0]
            bx = -54.0
            for bw in bar_widths:
                with Locations((bx + bw / 2.0, 15.0)):
                    Rectangle(bw, 9.0)
                bx += bw + 2.2

            # Bottom-right clean spec engraving ("SKYE // 02")
            # Note: local Y = -Z; to read upright when viewing front face from -Y looking +Y,
            # use a dedicated plane with x_dir=(1,0,0), z_dir=(0,-1,0) -> y_dir = (0,0,1) = +Z!
        extrude(sk.sketch, amount=GROOVE_DEPTH, mode=Mode.SUBTRACT)

        txt_plane = Plane(origin=(0.0, 0.0, 0.0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))
        with BuildSketch(txt_plane) as sk_txt:
            with Locations((26.0, -15.0)):
                Text("SKYE // 02", font_size=7.5, font_style=FontStyle.BOLD, align=(Align.CENTER, Align.CENTER))
            with Locations((-34.0, 14.0)):
                Text("UNIT-P002", font_size=5.0, font_style=FontStyle.BOLD, align=(Align.CENTER, Align.CENTER))
        extrude(sk_txt.sketch, amount=-GROOVE_DEPTH, mode=Mode.SUBTRACT)

    p = bp.part
    p.label = "D4_tactical_spec"
    return p


def make_label_badge(text: str) -> object:
    """Floating 3D label badge above each plate in the showcase wall."""
    txt_plane = Plane(origin=(0.0, 0.0, 0.0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))
    with BuildPart() as bp:
        with BuildSketch(txt_plane) as sk:
            Text(text, font_size=14.0, font_style=FontStyle.BOLD, align=(Align.CENTER, Align.CENTER))
        extrude(sk.sketch, amount=-2.5)
    p = bp.part
    p.label = f"label_{text}"
    return p


def build_colored_glb(parts_dict: dict[str, object], glb_path: Path) -> None:
    colors = {
        "D1_mecha_panel": [216, 222, 228, 255],      # Cool anodized silver-grey
        "D2_minimal_louver": [238, 235, 226, 255],   # Warm Braun off-white
        "D3_hex_matrix": [168, 178, 188, 255],       # Titanium slate
        "D4_tactical_spec": [196, 206, 194, 255],    # Tactical sage grey
        "label_D1": [46, 90, 136, 255],
        "label_D2": [46, 90, 136, 255],
        "label_D3": [46, 90, 136, 255],
        "label_D4": [46, 90, 136, 255],
    }
    scene = trimesh.Scene()
    rot = trimesh.transformations.rotation_matrix(-math.pi / 2, [1, 0, 0])

    with tempfile.TemporaryDirectory() as tmpdir:
        tmp = Path(tmpdir)
        for name, shape in parts_dict.items():
            tmp_stl = tmp / f"{name}.stl"
            export_stl(shape, str(tmp_stl), tolerance=0.05, angular_tolerance=0.1)
            mesh = trimesh.load(tmp_stl, force="mesh")
            mesh.apply_scale(0.001)
            mesh.apply_transform(rot)
            rgba = colors.get(name, [210, 210, 210, 255])
            mat = trimesh.visual.material.PBRMaterial(
                name=name,
                baseColorFactor=[c / 255.0 for c in rgba],
                metallicFactor=0.08,
                roughnessFactor=0.58,
            )
            mesh.visual = trimesh.visual.TextureVisuals(material=mat)
            scene.add_geometry(mesh, node_name=name, geom_name=name)

    scene.export(glb_path)


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    PREVIEW_DIR.mkdir(parents=True, exist_ok=True)

    # Build all 4 variants and place them in a crisp 2x2 showcase grid facing -Y
    dx = 84.0
    dz = 60.0
    d1 = build_d1_mecha().move(Location((-dx, 0.0, dz)))
    d2 = build_d2_minimal_louver().move(Location((dx, 0.0, dz)))
    d3 = build_d3_hex_matrix().move(Location((-dx, 0.0, -dz)))
    d4 = build_d4_tactical_spec().move(Location((dx, 0.0, -dz)))

    l1 = make_label_badge("D1").move(Location((-dx, 0.0, dz + H / 2.0 + 12.0)))
    l2 = make_label_badge("D2").move(Location((dx, 0.0, dz + H / 2.0 + 12.0)))
    l3 = make_label_badge("D3").move(Location((-dx, 0.0, -dz + H / 2.0 + 12.0)))
    l4 = make_label_badge("D4").move(Location((dx, 0.0, -dz + H / 2.0 + 12.0)))

    plates_only = Compound(children=[d1, d2, d3, d4], label="P002_v017_D_candidates_2x2")
    if not plates_only.is_valid:
        raise RuntimeError("Showcase plates compound is not valid")

    stl_path = OUT_DIR / "model.stl"
    threemf_path = OUT_DIR / "model.3mf"
    glb_path = OUT_DIR / "model.glb"

    export_stl(plates_only, str(stl_path), tolerance=0.05, angular_tolerance=0.1)
    m = Mesher()
    m.add_shape(plates_only)
    m.write(str(threemf_path))

    build_colored_glb(
        {
            "D1_mecha_panel": d1,
            "D2_minimal_louver": d2,
            "D3_hex_matrix": d3,
            "D4_tactical_spec": d4,
            "label_D1": l1,
            "label_D2": l2,
            "label_D3": l3,
            "label_D4": l4,
        },
        glb_path,
    )

    mesh = trimesh.load(stl_path, force="mesh")
    ext = mesh.extents
    checks = {
        "finite": bool(np.isfinite(mesh.vertices).all()),
        "watertight": bool(mesh.is_watertight),
        "consistent_winding": bool(mesh.is_winding_consistent),
        "positive_volume": bool(mesh.volume > 0),
        "nonzero_dimensions": bool((ext > 0).all()),
    }

    import build123d

    build_data = {
        "engine": "build123d",
        "revision": REVISION,
        "built_at": datetime.now(timezone.utc).isoformat(),
        "purpose": "2x2 interactive 3D showcase of 4 tech-style Part D front panel candidates (D1-D4)",
        "units": {"parameters": "mm", "geometry_engine": "mm", "stl": "mm", "3mf": "mm", "glb": "m"},
        "dimensions_mm": [round(float(x), 3) for x in ext],
        "volume_mm3": round(float(mesh.volume), 3),
        "candidates": [
            "D1 (Top-Left): Cyber / Mecha chamfered frame + angled vents + pill bar",
            "D2 (Top-Right): Minimalist Braun/TE asymmetric horizontal louver grille",
            "D3 (Bottom-Left): Diagonal gradient hexagonal tech matrix",
            "D4 (Bottom-Right): Tactical spec lines + crosshairs + barcode + SKYE // 02",
        ],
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
            for d in [OUT_DIR, PREVIEW_DIR]
            for f in sorted(d.glob("*"))
            if f.is_file()
        },
    }

    (OUT_DIR / "build.json").write_text(
        json.dumps(build_data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    (PREVIEW_DIR / "dimensions.json").write_text(
        json.dumps({"dimensions_mm": build_data["dimensions_mm"], "checks": checks}, indent=2)
        + "\n",
        encoding="utf-8",
    )
    print(json.dumps(build_data, ensure_ascii=False, indent=2))
    if not build_data["verified"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
