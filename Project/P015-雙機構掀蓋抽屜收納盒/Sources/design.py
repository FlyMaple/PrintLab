"""Parametric dual-mechanism box demo: hinged lid + front sliding drawer (build123d, Z-up, mm)."""
from __future__ import annotations

import build123d as bd


def build(params: dict) -> dict[str, bd.Shape]:
    w = float(params["width_mm"])
    wall = float(params["wall_mm"])
    lid_t = float(params["lid_thickness_mm"])
    clr = float(params["clearance_mm"])

    # Fixed overall footprint and height keep Sources/physics.json joint anchors exact across slider changes.
    d = 70.0
    h = 50.0
    drawer_h = 22.0
    divider_z = wall + drawer_h + clr + 0.6

    # --- 1. base_box (fixed frame, z=0..50, centered at X=0, Y=0) ---
    outer = bd.Pos(0, 0, h / 2.0) * bd.Box(w, d, h)
    # Upper open compartment above the mid divider
    upper_h = h - (divider_z + wall) + 2.0
    upper_cut = bd.Pos(0, 0, divider_z + wall + upper_h / 2.0) * bd.Box(w - 2.0 * wall, d - 2.0 * wall, upper_h)
    # Lower front drawer bay (open toward -Y)
    bay_h = drawer_h + 2.0 * clr
    bay_w = w - 2.0 * wall
    bay_d = d - wall + 2.0
    lower_cut = bd.Pos(0, -wall / 2.0 - 1.0, wall + bay_h / 2.0) * bd.Box(bay_w, bay_d, bay_h)

    base_box = outer - upper_cut - lower_cut

    # Rear printable pin-through hinge knuckles on base_box (centered at Y=+35, Z=50)
    # Ø2.3 mm coaxial through-hole accepts standard 1.75 mm filament pin or M2 dowel after printing.
    knuckle_r = 4.5
    pin_hole_r = 1.15
    ear_len = max(8.0, (w - 24.0) * 0.25)
    ear_x = w / 2.0 - ear_len / 2.0 - 2.0
    center_ear_len = max(10.0, w - 2.0 * ear_len - 4.0 - 2.0 * clr)
    knuckle_rot = bd.Rotation(0, 90, 0)
    ear_l = bd.Pos(-ear_x, d / 2.0, h) * knuckle_rot * bd.Cylinder(knuckle_r, ear_len)
    ear_r = bd.Pos(ear_x, d / 2.0, h) * knuckle_rot * bd.Cylinder(knuckle_r, ear_len)
    # Cut clearance slot on base_box rear top rim for hinged_lid's center barrel
    center_notch = bd.Pos(0, d / 2.0, h) * knuckle_rot * bd.Cylinder(knuckle_r + clr, center_ear_len + 2.0 * clr)
    # Coaxial Ø2.3 mm through-hole across both base_box hinge ears (no welded captive pin)
    base_pin_hole = bd.Pos(0, d / 2.0, h) * knuckle_rot * bd.Cylinder(pin_hole_r, w + 4.0)
    base_box = ((base_box - center_notch) + ear_l + ear_r) - base_pin_hole

    # --- 2. hinged_lid (revolute child around [-1,0,0] at [0, 35, 50]) ---
    lid_gap = 0.3
    lid_plate = bd.Pos(0, 0, h + lid_gap + lid_t / 2.0) * bd.Box(w, d, lid_t)
    # Inner centering rim tucked cleanly inside upper compartment with clearance
    rim_w = max(10.0, w - 2.0 * wall - 2.0 * clr)
    rim_d = max(10.0, d - 2.0 * wall - 2.0 * clr)
    lid_lip = bd.Pos(0, 0, h - 1.5) * bd.Box(rim_w, rim_d, 3.0)
    # Front finger pull tab on lid (-Y edge)
    lid_tab = bd.Pos(0, -d / 2.0 - 3.5, h + lid_gap + lid_t / 2.0) * bd.Box(min(26.0, w * 0.35), 7.0, lid_t)
    # Center mating hinge barrel on lid (+Y edge) with matching Ø2.3 mm through-hole
    lid_ear = bd.Pos(0, d / 2.0, h) * knuckle_rot * bd.Cylinder(knuckle_r, center_ear_len)
    cut_ear_l = bd.Pos(-ear_x, d / 2.0, h) * knuckle_rot * bd.Cylinder(knuckle_r + clr, ear_len + 2.0 * clr)
    cut_ear_r = bd.Pos(ear_x, d / 2.0, h) * knuckle_rot * bd.Cylinder(knuckle_r + clr, ear_len + 2.0 * clr)
    lid_pin_hole = bd.Pos(0, d / 2.0, h) * knuckle_rot * bd.Cylinder(pin_hole_r, w + 4.0)
    hinged_lid = (lid_plate + lid_lip + lid_tab + lid_ear) - cut_ear_l - cut_ear_r - lid_pin_hole

    # --- 3. front_drawer (prismatic child along [0,-1,0], sits in lower bay) ---
    drw_w = bay_w - 2.0 * clr
    drw_d = d - wall - 1.0
    drw_h = drawer_h
    drw_y_center = -d / 2.0 + drw_d / 2.0 + 0.5
    drw_z_bot = wall + clr

    drw_outer = bd.Pos(0, drw_y_center, drw_z_bot + drw_h / 2.0) * bd.Box(drw_w, drw_d, drw_h)
    drw_wall = min(wall, 3.0)
    drw_inner = bd.Pos(0, drw_y_center, drw_z_bot + drw_wall + (drw_h - drw_wall + 2.0) / 2.0) * bd.Box(
        max(6.0, drw_w - 2.0 * drw_wall),
        max(6.0, drw_d - 2.0 * drw_wall),
        drw_h - drw_wall + 2.0,
    )
    # Front face plate flush with -Y front wall + compact pull handle
    front_face = bd.Pos(0, -d / 2.0 + 1.5, drw_z_bot + drw_h / 2.0) * bd.Box(drw_w, 3.0, drw_h)
    handle = bd.Pos(0, -d / 2.0 - 4.0, drw_z_bot + drw_h / 2.0) * bd.Box(min(28.0, drw_w * 0.4), 8.0, 6.5)
    front_drawer = (drw_outer - drw_inner) + front_face + handle

    return {
        "base_box": base_box,
        "hinged_lid": hinged_lid,
        "front_drawer": front_drawer,
    }
