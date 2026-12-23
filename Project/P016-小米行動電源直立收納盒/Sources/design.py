"""Parametric vertical caddy for Xiaomi powerbank (70.7 x 147.8 x 16.7 mm).

Designed for top drop-in, top cable access, easy grab every ~2 days, solid flat rear wall (+Y)
with an adjustable snap-fit lug for a 13.6 x 16.7 mm slot (build123d, Z-up, mm, bottom flush at z = 0).
"""
from __future__ import annotations

import build123d as bd

DEVICE_W = 70.7
DEVICE_H = 147.8
DEVICE_T = 16.7

# Target rear mounting slot inner dimensions (mm)
SLOT_W = 13.6
SLOT_H = 16.7


def _rounded_prism(
    width: float,
    depth: float,
    radius: float,
    z_bot: float,
    height: float,
    center_y: float = 0.0,
) -> bd.Part:
    r = min(radius, width * 0.45, depth * 0.45)
    with bd.BuildPart() as bp:
        with bd.BuildSketch(bd.Plane.XY.offset(z_bot)):
            with bd.Locations((0.0, center_y)):
                bd.RectangleRounded(width, depth, radius=r)
        bd.extrude(amount=height)
    return bp.part


def _build_rear_lug(
    outer_w: float,
    outer_r: float,
    outer_d: float,
    holder_h: float,
    wall: float,
    lug_x_raw: float,
    lug_z_raw: float,
    lug_depth: float,
    lug_clr: float,
) -> bd.Part:
    """Build rectangular tight-fit lug on the +Y rear wall with lead-in taper and side crush ribs."""
    lug_w = max(4.0, SLOT_W - 2.0 * lug_clr)
    lug_h = max(4.0, SLOT_H - 2.0 * lug_clr)

    # Clamp X/Z so the lug stays fully within the flat rear face
    max_x = max(0.0, (outer_w - 2.0 * outer_r - lug_w) / 2.0)
    lug_x = max(-max_x, min(max_x, lug_x_raw))

    min_z = lug_h / 2.0 + 0.5
    max_z = max(min_z, holder_h - lug_h / 2.0 - 0.5)
    lug_z = max(min_z, min(max_z, lug_z_raw))

    y_back = outer_d / 2.0
    embed = min(0.8, wall * 0.6)  # embed into rear wall for watertight union without piercing inner cavity
    lead = min(0.8, lug_depth * 0.35)
    stem_len = max(0.2, lug_depth - lead)

    # Main rectangular stem from (y_back - embed) to (y_back + stem_len)
    stem_total_y = embed + stem_len
    stem_center_y = y_back - embed + stem_total_y / 2.0
    lug = bd.Pos(lug_x, stem_center_y, lug_z) * bd.Box(lug_w, stem_total_y, lug_h)

    # Front lead-in chamfer (lofted taper toward +Y for easy blind insertion)
    if lead > 0.05:
        tip_w = max(2.0, lug_w - 2.0 * lead)
        tip_h = max(2.0, lug_h - 2.0 * lead)
        tip_plane_base = bd.Plane(
            origin=(lug_x, y_back + stem_len, lug_z),
            x_dir=(1, 0, 0),
            z_dir=(0, 1, 0),
        )
        tip_plane_end = bd.Plane(
            origin=(lug_x, y_back + lug_depth, lug_z),
            x_dir=(1, 0, 0),
            z_dir=(0, 1, 0),
        )
        with bd.BuildPart() as tip_bp:
            with bd.BuildSketch(tip_plane_base):
                bd.Rectangle(lug_w, lug_h)
            with bd.BuildSketch(tip_plane_end):
                bd.Rectangle(tip_w, tip_h)
            bd.loft()
        lug = lug + tip_bp.part

    # Two vertical side crush ribs (r = 0.20 mm proud) for snug snap-in fit
    if stem_len >= 1.5:
        rib_r = 0.20
        y_rib = y_back + stem_len * 0.55
        left_rib = bd.Pos(lug_x - lug_w / 2.0, y_rib, lug_z) * bd.Cylinder(rib_r, lug_h)
        right_rib = bd.Pos(lug_x + lug_w / 2.0, y_rib, lug_z) * bd.Cylinder(rib_r, lug_h)
        lug = lug + left_rib + right_rib

    return lug


def _build_powerbank(z_bot: float) -> bd.Part:
    """Reference Xiaomi powerbank (70.7 x 16.7 x 147.8 mm) with indicative top ports and button."""
    pb = _rounded_prism(DEVICE_W, DEVICE_T, 4.0, z_bot, DEVICE_H)
    z_top = z_bot + DEVICE_H

    # Indicative USB-A port recess (13.5 x 6.0 x 2.5 mm)
    usb_a = bd.Pos(-16.0, 0.0, z_top - 1.25) * bd.Box(13.5, 6.0, 3.0)
    # Indicative USB-C port recess (9.2 x 3.2 x 2.5 mm)
    with bd.BuildPart() as usb_c_bp:
        with bd.BuildSketch(bd.Plane.XY.offset(z_top - 2.5)):
            with bd.Locations((4.0, 0.0)):
                bd.RectangleRounded(9.2, 3.2, radius=1.4)
        bd.extrude(amount=3.0)
    # Indicative power button recess (Ø8.0 x 0.8 mm)
    pwr_btn = bd.Pos(21.0, 0.0, z_top - 0.4) * bd.Cylinder(4.0, 1.2)

    return pb - usb_a - usb_c_bp.part - pwr_btn


def build(params: dict) -> dict[str, bd.Shape]:
    holder_h = float(params["holder_height_mm"])
    clr = float(params["clearance_mm"])
    wall = float(params["wall_mm"])
    cut_d_raw = float(params["cutout_depth_mm"])
    cut_w_raw = float(params["cutout_width_mm"])

    slot_bottom_mm = float(params["slot_bottom_mm"])
    slot_left_mm = float(params["slot_left_mm"])
    lug_depth = float(params["lug_depth_mm"])
    lug_clr = float(params["lug_clearance_mm"])

    inner_w = DEVICE_W + 2.0 * clr
    inner_d = DEVICE_T + 2.0 * clr
    outer_w = inner_w + 2.0 * wall
    outer_d = inner_d + 2.0 * wall
    floor_t = max(wall, 2.0)

    # Front-facing view (looking from -Y toward +Y): -X is left, +X is right.
    # Convert target slot bottom-left corner edges into lug center coordinates.
    lug_x_raw = -outer_w / 2.0 + slot_left_mm + SLOT_W / 2.0
    lug_z_raw = slot_bottom_mm + SLOT_H / 2.0

    outer_r = min(4.0, outer_d * 0.25)
    inner_r = max(1.0, min(outer_r - wall, inner_d * 0.22))

    # Main vertical shell (straight sides from z = 0 to holder_h, no flared base)
    body = _rounded_prism(outer_w, outer_d, outer_r, 0.0, holder_h)

    # Inner powerbank pocket
    cavity = _rounded_prism(inner_w, inner_d, inner_r, floor_t, holder_h - floor_t + 2.0)
    holder = body - cavity

    # Front-only (-Y) easy-grab U-shaped cutout so the rear wall (+Y) stays solid and flat
    safe_cut_w = min(cut_w_raw, inner_w - 14.0)
    safe_cut_d = min(cut_d_raw, holder_h - floor_t - 18.0)
    if safe_cut_w > 10.0 and safe_cut_d > 6.0:
        u_radius = min(10.0, safe_cut_w * 0.45, safe_cut_d * 0.8)
        z_bottom = holder_h - safe_cut_d
        # Plane.XZ has normal (0, -1, 0); extruding +outer_d cuts y from 0 to -outer_d (front only)
        with bd.BuildPart() as cut_bp:
            with bd.BuildSketch(bd.Plane.XZ):
                with bd.BuildLine():
                    x = safe_cut_w / 2.0
                    z_top = holder_h + 4.0
                    bd.Polyline(
                        (-x, z_top),
                        (-x, z_bottom + u_radius),
                    )
                    bd.TangentArc((-x, z_bottom + u_radius), (-x + u_radius, z_bottom), tangent=(0, -1))
                    bd.Polyline(
                        (-x + u_radius, z_bottom),
                        (x - u_radius, z_bottom),
                    )
                    bd.TangentArc((x - u_radius, z_bottom), (x, z_bottom + u_radius), tangent=(1, 0))
                    bd.Polyline(
                        (x, z_bottom + u_radius),
                        (x, z_top),
                        (-x, z_top),
                    )
                bd.make_face()
            bd.extrude(amount=outer_d)
        holder = holder - cut_bp.part

    # Bottom ventilation / dust-escape hole (Ø14 mm)
    vent_hole = bd.Pos(0.0, 0.0, floor_t / 2.0) * bd.Cylinder(7.0, floor_t + 4.0)
    holder = holder - vent_hole

    # Optional rear snap-fit lug (+Y)
    if lug_depth > 0.05:
        lug = _build_rear_lug(
            outer_w=outer_w,
            outer_r=outer_r,
            outer_d=outer_d,
            holder_h=holder_h,
            wall=wall,
            lug_x_raw=lug_x_raw,
            lug_z_raw=lug_z_raw,
            lug_depth=lug_depth,
            lug_clr=lug_clr,
        )
        holder = holder + lug

    # Reference Xiaomi powerbank seated with 0.15 mm bottom gap (0.0000 mm³ intersection)
    powerbank = _build_powerbank(floor_t + 0.15)

    return {"powerbank_holder": holder, "xiaomi_powerbank": powerbank}
