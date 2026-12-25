"""Parametric funnel for a 10 mm hole (build123d, Z-up, mm).

Print orientation is inverted by default: the 25 mm funnel mouth sits flush at z = 0
and the 50 mm tapered stem points upward (+Z) so the part prints support-free with a clean bore.
"""
from __future__ import annotations

import build123d as bd


def build(params: dict) -> dict[str, bd.Part]:
    hole_d = float(params.get("hole_diameter_mm", 10.0))
    clearance = float(params.get("clearance_mm", 1.2))
    stem_taper = float(params.get("stem_taper_mm", 1.0))
    stem_len = float(params.get("stem_length_mm", 50.0))
    funnel_d = float(params.get("funnel_diameter_mm", 25.0))
    cone_h = float(params.get("cone_height_mm", 16.0))
    rim_h = float(params.get("rim_height_mm", 4.0))
    wall = float(params.get("wall_mm", 1.2))
    vent_depth_raw = float(params.get("vent_groove_depth_mm", 0.4))

    if wall <= 0.0:
        raise ValueError("wall_mm must be positive")
    if stem_taper < 0.0:
        raise ValueError("stem_taper_mm must be >= 0")

    stem_root_od = hole_d - clearance
    stem_tip_od = stem_root_od - stem_taper

    if stem_tip_od <= 2.0 * wall + 1.0:
        raise ValueError(
            f"stem_tip_od ({stem_tip_od:.2f} mm) must exceed 2 * wall_mm + 1.0 ({2.0 * wall + 1.0:.2f} mm)"
        )
    if funnel_d <= stem_root_od + 1.0:
        raise ValueError(
            f"funnel_diameter_mm ({funnel_d:.2f} mm) must exceed stem_root_od + 1.0 ({stem_root_od + 1.0:.2f} mm)"
        )
    if cone_h <= 0.0:
        raise ValueError("cone_height_mm must be positive")
    if stem_len <= 0.0:
        raise ValueError("stem_length_mm must be positive")
    if rim_h < 0.0:
        raise ValueError("rim_height_mm must be >= 0")

    r_stem_root_out = stem_root_od / 2.0
    r_stem_tip_out = stem_tip_od / 2.0
    r_stem_root_in = r_stem_root_out - wall
    r_stem_tip_in = r_stem_tip_out - wall
    r_funnel_out = funnel_d / 2.0
    r_funnel_in = r_funnel_out - wall

    z0 = 0.0
    z1 = rim_h
    z2 = z1 + cone_h
    z3 = z2 + stem_len
    lead = min(0.6, wall * 0.5, stem_len * 0.25)

    # Closed revolution cross-section on XZ plane (all X > 0 to avoid degenerate axis vertices)
    profile_pts: list[tuple[float, float]] = [(r_funnel_out, z0)]
    if rim_h > 0.0:
        profile_pts.append((r_funnel_out, z1))
    profile_pts.extend(
        [
            (r_stem_root_out, z2),
            (r_stem_tip_out, z3 - lead),
            (r_stem_tip_out - lead, z3),
            (r_stem_tip_in, z3),
            (r_stem_root_in, z2),
        ]
    )
    if rim_h > 0.0:
        profile_pts.append((r_funnel_in, z1))
    profile_pts.append((r_funnel_in, z0))

    with bd.BuildPart() as bp:
        with bd.BuildSketch(bd.Plane.XZ):
            with bd.BuildLine():
                bd.Polyline(*profile_pts, close=True)
            bd.make_face()
        bd.revolve(axis=bd.Axis.Z, revolution_arc=360.0)

    funnel = bp.part

    # Optional shallow external air-vent groove along the tapered +X stem side to prevent airlock
    vent_depth = min(max(0.0, vent_depth_raw), max(0.0, wall - 0.6))
    if vent_depth > 0.01:
        r_g = 0.8
        x_g = r_stem_root_out + r_g - vent_depth

        stem_dir = (-(r_stem_root_out - r_stem_tip_out), 0.0, stem_len)
        stem_plane = bd.Plane(origin=(x_g, 0.0, z2), z_dir=stem_dir)
        with bd.BuildPart() as stem_groove_bp:
            with bd.BuildSketch(stem_plane):
                bd.Circle(r_g)
            bd.extrude(amount=stem_len + 2.0)

        joint_ball = bd.Pos(x_g, 0.0, z2) * bd.Sphere(radius=r_g)
        exit_plane = bd.Plane(origin=(x_g, 0.0, z2), z_dir=(1.0, 0.0, -1.0))
        with bd.BuildPart() as exit_bp:
            with bd.BuildSketch(exit_plane):
                bd.Circle(r_g)
            bd.extrude(amount=3.0)

        cutter = stem_groove_bp.part + joint_ball + exit_bp.part
        funnel = funnel - cutter

    return {"funnel": funnel}
