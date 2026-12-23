"""Parametric adjustable desktop phone stand (build123d, Z-up, mm)."""
from __future__ import annotations

import math
import build123d as bd


def _extrude_yz_profile(points: list[tuple[float, float]], width: float, x_center: float = 0.0) -> bd.Part:
    """Build a solid by extruding a closed YZ polygon symmetrically along X."""
    with bd.BuildPart() as bp:
        with bd.BuildSketch(bd.Plane.YZ.offset(x_center - width / 2.0)):
            with bd.BuildLine():
                bd.Polyline(*points, close=True)
            bd.make_face()
        bd.extrude(amount=width)
    return bp.part


def build(params: dict) -> dict[str, bd.Shape]:
    w = float(params["width_mm"])
    angle_deg = float(params["back_angle_deg"])
    base_d = float(params["base_depth_mm"])
    wall = float(params["wall_mm"])
    slot_w = min(float(params["cable_slot_mm"]), w - 2.0 * max(wall * 2.0, 10.0))

    ledge_d = 14.0
    lip_h = 14.0
    back_len = 102.0

    theta = math.radians(angle_deg)
    sin_t = math.sin(theta)
    cos_t = math.cos(theta)

    y_back0 = wall + ledge_d
    # Ensure base plate always extends cleanly behind the backrest root.
    effective_base_d = max(base_d, y_back0 + wall / sin_t + 10.0)

    # Flat base plate flush at z = 0
    base = _extrude_yz_profile(
        [
            (0.0, 0.0),
            (effective_base_d, 0.0),
            (effective_base_d, wall),
            (0.0, wall),
        ],
        width=w,
    )

    # Front lip stopper
    lip = _extrude_yz_profile(
        [
            (0.0, wall),
            (wall, wall),
            (wall, wall + lip_h),
            (0.0, wall + lip_h),
        ],
        width=w,
    )

    # Inclined backrest whose rear face intersects z = wall at y_back0 + wall / sin(theta)
    t_top = back_len
    front_bot = (y_back0, wall)
    front_top = (y_back0 + t_top * cos_t, wall + t_top * sin_t)
    back_top = (front_top[0] + wall * sin_t, front_top[1] - wall * cos_t)
    back_bot = (y_back0 + wall / sin_t, wall)
    backrest = _extrude_yz_profile([front_bot, front_top, back_top, back_bot], width=w)

    # Rear triangular gusset ribs (one on each side, leaving center clear for cable)
    t_rib = 0.56 * back_len
    rib_top = (back_bot[0] + t_rib * cos_t, wall + t_rib * sin_t)
    rib_end_y = min(effective_base_d, max(back_bot[0] + 18.0, rib_top[0] + 18.0))
    rib_pts = [
        back_bot,
        rib_top,
        (rib_end_y, wall),
    ]
    rib_offset = max(w / 2.0 - wall * 1.4, slot_w / 2.0 + wall)
    rib_l = _extrude_yz_profile(rib_pts, width=wall, x_center=-rib_offset)
    rib_r = _extrude_yz_profile(rib_pts, width=wall, x_center=rib_offset)

    stand = base + lip + backrest + rib_l + rib_r

    # Center charging cable slot cutting cleanly through the front lip and lower backrest
    # while keeping the flat bottom base (z=0..wall) intact for bed adhesion and rigidity.
    slot_h = 46.0
    slot_depth = y_back0 + wall / sin_t + 30.0
    slot_cutter = bd.Pos(0.0, slot_depth / 2.0 - 2.0, wall + slot_h / 2.0) * bd.Box(slot_w, slot_depth, slot_h)
    stand = stand - slot_cutter

    # Subtle edge chamfer on outer top corners of the stand for comfortable handling
    return {"phone_stand": stand}
