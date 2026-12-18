import json
import math
from pathlib import Path
import manifold3d as m3d
import numpy as np
import trimesh

PROJECT_DIR = Path(__file__).resolve().parents[2]
EXPORT_DIR = PROJECT_DIR / "Exports" / "v10"
PARTS_DIR = EXPORT_DIR / "parts"
EXPORT_DIR.mkdir(parents=True, exist_ok=True)
PARTS_DIR.mkdir(parents=True, exist_ok=True)

# === 16 節滾子鏈條 + 瘦齒外開式 8 齒星形鏈輪核心幾何 (單位: mm) ===
R_MID = 38.0
L16 = 2.0 * R_MID * math.sin(math.pi / 8.0)   # 29.084 mm
CENTER_DIST = 4.0 * L16                       # 116.336 mm
Y_FRONT = -CENTER_DIST / 2.0                  # -58.168 mm
Y_REAR = CENTER_DIST / 2.0                    # +58.168 mm

# 外殼尺寸 (無高架中島，整機高度降至 47.0 mm；單件 <= 247.34 mm 直上 Bambu A1)
R_TRACK = 65.5
R_OUT = 70.5
FRONT_WALL_Y = Y_FRONT - 60.5                 # -118.668 mm
REAR_MAX_Y = Y_REAR + R_OUT                   # +128.668 mm

BASE_THICK = 3.0
P1A_TOP_Z = 14.4

THRUST_Z0 = 3.1
WHEEL_Z0 = 3.5
SPROCKET_Z0 = 6.7
SPROCKET_Z1 = 9.6

P1B_BOT_Z = 14.4
P1B_DECK_TOP_Z = 17.6                         # 純平軌道與內蓋板齊平面
SLOT_W = 10.2
WALL_H_FRONT = 20.5
WALL_H_REAR = 47.0

TRAY_Z0 = 17.8                                # P5a 載盤平底
TRAY_OD = 51.0
TRAY_UPPER_ID = 46.2
TRAY_LOWER_ID = 43.0

AXLE_D = 10.0
GEAR_BORE_D = 10.6
BASE_BORE_D = 10.3

PIN_ROLLER_D = 9.0
FLANGE_D = 14.6
SLOT_ELONG = 0.8                              # P7 微長槽孔補償 22.5° 0.574 mm 閉合差
A1_BED_LIMIT = 250.0


def stadium_cs(r: float, center_dist: float, segs: int = 64) -> m3d.CrossSection:
    half_c = center_dist / 2.0
    pts = []
    for i in range(segs + 1):
        a = math.pi * i / segs
        pts.append((r * math.cos(a), half_c + r * math.sin(a)))
    for i in range(segs + 1):
        a = math.pi + math.pi * i / segs
        pts.append((r * math.cos(a), -half_c + r * math.sin(a)))
    return m3d.CrossSection([pts])


def racetrack_pt(s: float) -> tuple[float, float]:
    half_c = CENTER_DIST / 2.0
    arc = math.pi * R_MID
    total = 2.0 * CENTER_DIST + 2.0 * arc
    s = s % total
    if s < CENTER_DIST:
        return (R_MID, -half_c + s)
    elif s < CENTER_DIST + arc:
        a = (s - CENTER_DIST) / R_MID
        return (R_MID * math.cos(a), half_c + R_MID * math.sin(a))
    elif s < 2.0 * CENTER_DIST + arc:
        return (-R_MID, half_c - (s - CENTER_DIST - arc))
    else:
        a = math.pi + (s - 2.0 * CENTER_DIST - arc) / R_MID
        return (R_MID * math.cos(a), -half_c + R_MID * math.sin(a))


def solve_16_chain_positions(s0: float) -> tuple[list[tuple[float, float]], float]:
    pts = [racetrack_pt(s0)]
    sc = s0
    for _ in range(15):
        lo, hi = sc + 20.0, sc + 42.0
        x0, y0 = racetrack_pt(sc)
        for _ in range(36):
            mid = 0.5 * (lo + hi)
            x1, y1 = racetrack_pt(mid)
            if math.hypot(x1 - x0, y1 - y0) < L16:
                lo = mid
            else:
                hi = mid
        sc = 0.5 * (lo + hi)
        pts.append(racetrack_pt(sc))
    d_close = math.hypot(pts[0][0] - pts[-1][0], pts[0][1] - pts[-1][1])
    return pts, abs(d_close - L16)


def make_open_star_sprocket_8(extra_h: float = 0.0) -> m3d.Manifold:
    root_cs = m3d.CrossSection.circle(31.5, 64)
    teeth_cs = m3d.CrossSection()
    for k in range(8):
        ang = 22.5 + 45.0 * k
        tooth_pts = [(30.5, -4.3), (38.0, -3.4), (41.0, -2.0), (41.0, 2.0), (38.0, 3.4), (30.5, 4.3)]
        teeth_cs = teeth_cs + m3d.CrossSection([tooth_pts]).rotate(ang)
    sp_2d = (root_cs + teeth_cs) - m3d.CrossSection.circle(GEAR_BORE_D / 2.0, 36)
    return m3d.Manifold.extrude(sp_2d, SPROCKET_Z1 - SPROCKET_Z0 + extra_h)


def build_p8_thrust_washer() -> m3d.Manifold:
    cs = m3d.CrossSection.circle(11.0, 36) - m3d.CrossSection.circle(GEAR_BORE_D / 2.0, 36)
    return m3d.Manifold.extrude(cs, WHEEL_Z0 - THRUST_Z0).translate([0.0, 0.0, THRUST_Z0])


def build_p2_front_wheel() -> m3d.Manifold:
    n_waves = 36
    pts = []
    n_pts = n_waves * 6
    for i in range(n_pts):
        ang = 2.0 * math.pi * i / n_pts
        r = 67.0 - 1.5 * (0.5 - 0.5 * math.cos(n_waves * ang))
        pts.append((r * math.cos(ang), r * math.sin(ang)))
    wheel_cs = m3d.CrossSection([pts]) - m3d.CrossSection.circle(GEAR_BORE_D / 2.0, 36)
    wheel = m3d.Manifold.extrude(wheel_cs, SPROCKET_Z0 - WHEEL_Z0).translate([0.0, 0.0, WHEEL_Z0])
    sprocket = make_open_star_sprocket_8(extra_h=0.1).translate([0.0, 0.0, SPROCKET_Z0 - 0.1])
    return wheel + sprocket


def build_p3_rear_sprocket() -> m3d.Manifold:
    hub_cs = m3d.CrossSection.circle(12.0, 36) - m3d.CrossSection.circle(GEAR_BORE_D / 2.0, 36)
    hub = m3d.Manifold.extrude(hub_cs, SPROCKET_Z0 - WHEEL_Z0 + 0.3).translate([0.0, 0.0, WHEEL_Z0])
    sprocket = make_open_star_sprocket_8().translate([0.0, 0.0, SPROCKET_Z0])
    return hub + sprocket


def build_p1a_lower_base() -> m3d.Manifold:
    """P1a: 開放式下底座 (z=0..14.4)，帶 4 處彈性倒勾卡臂鎖固 P1b"""
    outer_2d = (
        stadium_cs(R_OUT, CENTER_DIST, segs=64)
        + m3d.CrossSection.square([R_OUT * 2.0, R_OUT], center=False).translate([-R_OUT, Y_REAR])
    ) ^ m3d.CrossSection.square([300.0, 400.0], center=False).translate([-150.0, FRONT_WALL_Y])

    base = m3d.Manifold.extrude(outer_2d, P1A_TOP_Z)
    cav_f = m3d.Manifold.cylinder(14.0, 69.0, circular_segments=72).translate([0.0, Y_FRONT, BASE_THICK])
    cav_r = m3d.Manifold.cylinder(14.0, 46.0, circular_segments=64).translate([0.0, Y_REAR, BASE_THICK])
    cav_mid = m3d.Manifold.cube([92.0, CENTER_DIST, 14.0], center=False).translate([-46.0, Y_FRONT, BASE_THICK])
    base = base - (cav_f + cav_r + cav_mid)

    front_win = m3d.Manifold.cube([88.0, 80.0, 13.0], center=False).translate([-44.0, Y_FRONT - 80.0, 3.0])
    base = base - front_win

    for yp in (Y_FRONT, Y_REAR):
        hole = m3d.Manifold.cylinder(BASE_THICK, BASE_BORE_D / 2.0, circular_segments=48).translate(
            [0.0, yp, 0.8]
        )
        base = base - hole

    # 左右側壁 4 處彈性倒勾卡臂 (位於 x=±67.2, z=14.0..20.4，向外凸出 0.8 mm 倒勾扣入 P1b 卡窗)
    for sx in (-1.0, 1.0):
        for sy in (-30.0, 30.0):
            # 臂身 (寬 5.6 mm, 厚 2.0 mm, z=14.0..20.4)
            arm_x0 = sx * 67.2 - 1.0
            arm = m3d.Manifold.cube([2.0, 5.6, 6.4], center=False).translate([arm_x0, sy - 2.8, 14.0])
            # 外側倒勾楔形凸耳 (z=18.2..19.7 向外伸至 |x|=69.2)
            hook_pts = [
                (sx * 68.1, -2.8, 18.2), (sx * 69.2, -2.8, 18.2), (sx * 69.2, 2.8, 18.2), (sx * 68.1, 2.8, 18.2),
                (sx * 68.1, -2.8, 19.7), (sx * 68.1, 2.8, 19.7),
            ]
            # 用簡易梯形稜柱確保 CCW 合法流形
            hx0 = sx * 68.2 if sx > 0 else sx * 69.2
            hook = m3d.Manifold.cube([1.0, 5.6, 1.3], center=False).translate([hx0, sy - 2.8, 18.2])
            base = base + arm + hook
    return base


def build_p1b_upper_track_deck() -> m3d.Manifold:
    """P1b: 分體軌道承重蓋板 + 前低後高斜切外牆 (z=14.4..47.0)，開 4 處側牆貫通卡窗扣住 P1a 倒勾"""
    outer_2d = (
        stadium_cs(R_OUT, CENTER_DIST, segs=64)
        + m3d.CrossSection.square([R_OUT * 2.0, R_OUT], center=False).translate([-R_OUT, Y_REAR])
    ) ^ m3d.CrossSection.square([300.0, 400.0], center=False).translate([-150.0, FRONT_WALL_Y])

    deck = m3d.Manifold.extrude(outer_2d, 52.0 - P1B_BOT_Z).translate([0.0, 0.0, P1B_BOT_Z])
    slope_deg = math.degrees(math.atan2(WALL_H_REAR - WALL_H_FRONT, REAR_MAX_Y - FRONT_WALL_Y))
    slope_cutter = (
        m3d.Manifold.cube([240.0, 340.0, 80.0], center=False)
        .translate([-120.0, -20.0, 0.0])
        .rotate([slope_deg, 0.0, 0.0])
        .translate([0.0, FRONT_WALL_Y, WALL_H_FRONT])
    )
    deck = deck - slope_cutter
    deck = deck - m3d.Manifold.extrude(stadium_cs(R_TRACK, CENTER_DIST, segs=64), 45.0).translate(
        [0.0, 0.0, P1B_DECK_TOP_Z]
    )
    deck = deck - m3d.Manifold.extrude(
        stadium_cs(R_MID + SLOT_W / 2.0, CENTER_DIST, segs=64), 4.0
    ).translate([0.0, 0.0, P1B_BOT_Z - 0.2])

    tri_r = m3d.CrossSection([[(50.0, 125.0), (67.0, 108.0), (67.0, 125.0)]])
    tri_l = m3d.CrossSection([[(-67.0, 108.0), (-50.0, 125.0), (-67.0, 125.0)]])
    deck = deck - m3d.Manifold.extrude(tri_r + tri_l, 40.0).translate([0.0, 0.0, 18.0])

    # 側壁內側退讓槽 (z=14.2..21.0) + 外側貫通卡窗 (z=18.0..19.7, 卡窗上緣壓住倒勾 z=19.5)
    for sx in (-1.0, 1.0):
        for sy in (-30.0, 30.0):
            arm_slot_x = sx * 67.2 - 1.4
            arm_slot = m3d.Manifold.cube([2.8, 6.4, 7.0], center=False).translate([arm_slot_x, sy - 3.2, 14.2])
            win_x = 67.8 if sx > 0 else -72.0
            snap_win = m3d.Manifold.cube([4.2, 6.4, 1.7], center=False).translate([win_x, sy - 3.2, 18.0])
            deck = deck - arm_slot - snap_win
    return deck


def build_p4_flat_inner_cover() -> m3d.Manifold:
    """P4: 無高架中島的純平防塵內蓋板 (z=14.4..17.6)，含前後沉頭鎖室"""
    cover_cs = stadium_cs(R_MID - SLOT_W / 2.0, CENTER_DIST, segs=64)
    cover = m3d.Manifold.extrude(cover_cs, P1B_DECK_TOP_Z - P1B_BOT_Z).translate([0.0, 0.0, P1B_BOT_Z])
    for yp in (Y_FRONT, Y_REAR):
        bore = m3d.Manifold.cylinder(4.0, BASE_BORE_D / 2.0, circular_segments=36).translate(
            [0.0, yp, P1B_BOT_Z - 0.4]
        )
        cbore = m3d.Manifold.cylinder(1.8, 7.0, circular_segments=36).translate(
            [0.0, yp, P1B_DECK_TOP_Z - 1.5]
        )
        cover = cover - bore - cbore
    return cover


def build_p6_step_axle() -> m3d.Manifold:
    """P6: 坐實通軸 (底 z=0.8 坐實孔底，台階肩 z=13.9..14.4 撐住 P4，頂部開 Ø4.4 鎖孔供 P6b 鎖死)"""
    lower = m3d.Manifold.cylinder(13.4, AXLE_D / 2.0, circular_segments=36).translate([0.0, 0.0, 0.8])
    shoulder = m3d.Manifold.cylinder(0.5, 7.0, circular_segments=36).translate([0.0, 0.0, 13.9])
    upper = m3d.Manifold.cylinder(2.0, AXLE_D / 2.0, circular_segments=36).translate([0.0, 0.0, 14.2])
    axle = lower + shoulder + upper
    lock_hole = m3d.Manifold.cylinder(4.0, 2.2, circular_segments=24).translate([0.0, 0.0, 12.5])
    return axle - lock_hole


def build_p6b_axle_lock_cap() -> m3d.Manifold:
    """P6b: 平齊沉頭鎖帽 (z=16.3..17.4 <= 17.6 齊平不突出)，插銷 Ø4.0 插入 P6 鎖孔"""
    cap = m3d.Manifold.cylinder(1.1, 6.6, circular_segments=36).translate([0.0, 0.0, 16.3])
    peg = m3d.Manifold.cylinder(3.6, 2.0, circular_segments=24).translate([0.0, 0.0, 12.9])
    return cap + peg


def build_p5a_gravity_tray() -> m3d.Manifold:
    """
    P5a: 純重力兩階載盤＋方孔防轉＋沉頭防拔鎖室 (局部 z=0..14.8，置於 TRAY_Z0=17.8)
    - z=0..2.8 (全局 17.8..20.6): 5.4x5.4 方孔防轉
    - z=2.8..4.8 (全局 20.6..22.6): Ø11.4 沉頭室容納 P5c 平頭鎖銷
    - z=4.8..6.8: 下階 Ø43.0 mm (接 Ø41/42 mm)
    - z=6.8..14.8: 上階 Ø46.2 mm 帶入口倒角 (接 Ø45 mm)
    """
    body = m3d.Manifold.cylinder(14.8, TRAY_OD / 2.0, circular_segments=56)
    upper_cut = m3d.Manifold.cylinder(8.5, TRAY_UPPER_ID / 2.0, circular_segments=56).translate([0.0, 0.0, 6.8])
    chamfer_cut = m3d.Manifold.cylinder(
        1.2, TRAY_UPPER_ID / 2.0, TRAY_UPPER_ID / 2.0 + 1.0, circular_segments=56
    ).translate([0.0, 0.0, 13.8])
    lower_cut = m3d.Manifold.cylinder(2.5, TRAY_LOWER_ID / 2.0, circular_segments=48).translate([0.0, 0.0, 4.8])

    sq_hole = m3d.Manifold.cube([5.4, 5.4, 3.2], center=False).translate([-2.7, -2.7, -0.2])
    cap_seat = m3d.Manifold.cylinder(2.2, 5.7, circular_segments=36).translate([0.0, 0.0, 2.8])
    return body - upper_cut - chamfer_cut - lower_cut - sq_hole - cap_seat


def build_p5b_tray_pin() -> m3d.Manifold:
    """
    P5b_tray: 載盤防轉下銷 (z=12.3 以上 max_OD=9.0 < P7 眼孔 9.4，P7 可從上方直線套入！)
    """
    roller = m3d.Manifold.cylinder(3.0, 4.5, circular_segments=28).translate([0.0, 0.0, 6.9])
    cone = m3d.Manifold.cylinder(2.2, 4.5, 7.3, circular_segments=36).translate([0.0, 0.0, 9.7])
    flange = m3d.Manifold.cylinder(0.6, FLANGE_D / 2.0, circular_segments=36).translate([0.0, 0.0, 11.7])
    neck = m3d.Manifold.cylinder(5.6, 4.5, circular_segments=28).translate([0.0, 0.0, 12.1])
    sq_post = m3d.Manifold.cube([5.0, 5.0, 2.8], center=False).translate([-2.5, -2.5, 17.6])
    lock_hole = m3d.Manifold.cylinder(3.6, 1.6, circular_segments=20).translate([0.0, 0.0, 17.0])
    return (roller + cone + flange + neck + sq_post) - lock_hole


def build_p5c_tray_lock_cap() -> m3d.Manifold:
    """P5c: 載盤平頭防拔鎖銷 (頂帽 Ø11.0 z=20.8..22.4 < 22.6 下階底面，插銷 Ø2.9 插入 P5b 鎖孔)"""
    cap = m3d.Manifold.cylinder(1.6, 5.5, circular_segments=36).translate([0.0, 0.0, 20.8])
    peg = m3d.Manifold.cylinder(3.6, 1.45, circular_segments=20).translate([0.0, 0.0, 17.3])
    return cap + peg


def build_p5b_roller_pin() -> m3d.Manifold:
    roller = m3d.Manifold.cylinder(7.1, 4.5, circular_segments=28).translate([0.0, 0.0, 6.9])
    top_flange = m3d.Manifold.cylinder(0.45, FLANGE_D / 2.0, circular_segments=36).translate([0.0, 0.0, 13.85])
    return roller + top_flange


def build_p7_slotted_chain_link() -> m3d.Manifold:
    """P7: 16 節微長槽剛性連桿 (一端 Ø9.4 圓孔，另一端為外伸 0.8 mm 微長圓槽，徹底補償 22.5° 閉合差)"""
    c1 = m3d.CrossSection.circle(FLANGE_D / 2.0, 32)
    c2a = m3d.CrossSection.circle(FLANGE_D / 2.0, 32).translate([L16, 0.0])
    c2b = m3d.CrossSection.circle(FLANGE_D / 2.0, 32).translate([L16 + SLOT_ELONG, 0.0])
    bar = m3d.CrossSection.square([L16 + SLOT_ELONG, 10.0], center=False).translate([0.0, -5.0])

    h1 = m3d.CrossSection.circle(4.7, 28)
    h2a = m3d.CrossSection.circle(4.7, 28).translate([L16, 0.0])
    h2b = m3d.CrossSection.circle(4.7, 28).translate([L16 + SLOT_ELONG, 0.0])
    h2_bar = m3d.CrossSection.square([SLOT_ELONG, 9.4], center=False).translate([L16, -4.7])
    return m3d.Manifold.extrude((c1 + c2a + c2b + bar) - (h1 + h2a + h2b + h2_bar), 0.65)


def manifold_to_trimesh(m: m3d.Manifold) -> trimesh.Trimesh:
    mesh = m.to_mesh()
    verts = np.asarray(mesh.vert_properties[:, :3], dtype=np.float64)
    faces = np.asarray(mesh.tri_verts, dtype=np.int64)
    tm = trimesh.Trimesh(vertices=verts, faces=faces, process=False)
    valid = tm.nondegenerate_faces(height=1e-6)
    if not valid.all():
        tm.update_faces(valid)
        tm.remove_unreferenced_vertices()
    return tm


def export_part_stl(name: str, m: m3d.Manifold, filename: str) -> dict:
    comps = m.decompose()
    assert len(comps) == 1, f"{name} 非單一實體: components={len(comps)}"
    tm = manifold_to_trimesh(m)
    assert tm.is_watertight, f"{name} 非水密!"
    out_path = PARTS_DIR / filename
    tm.export(str(out_path))

    reloaded = trimesh.load(str(out_path), force="mesh")
    zero_area_faces = int((reloaded.area_faces < 1e-8).sum())
    assert reloaded.is_watertight, f"{name} STL 回讀非水密!"
    assert zero_area_faces == 0, f"{name} STL 存在 {zero_area_faces} 個零面積面!"

    bounds = reloaded.bounds
    dims = (bounds[1] - bounds[0]).tolist()
    assert max(dims[0], dims[1], dims[2]) <= A1_BED_LIMIT, f"{name} 超出 Bambu A1 床面: {dims}"
    return {
        "file": f"Exports/v10/parts/{filename}",
        "watertight": True,
        "reloaded_watertight": True,
        "zero_area_faces": zero_area_faces,
        "components": 1,
        "dimensions_mm": {"x": round(dims[0], 2), "y": round(dims[1], 2), "z": round(dims[2], 2)},
        "fits_a1_bed_250mm": True,
    }


def main():
    p1a = build_p1a_lower_base()
    p1b = build_p1b_upper_track_deck()
    p2_raw = build_p2_front_wheel()
    p3_raw = build_p3_rear_sprocket()
    p2 = p2_raw.translate([0.0, Y_FRONT, 0.0])
    p3 = p3_raw.translate([0.0, Y_REAR, 0.0])
    p4 = build_p4_flat_inner_cover()
    p5a_unit = build_p5a_gravity_tray()
    p5b_tray_unit = build_p5b_tray_pin()
    p5c_unit = build_p5c_tray_lock_cap()
    p5b_roller_unit = build_p5b_roller_pin()
    p6_f = build_p6_step_axle().translate([0.0, Y_FRONT, 0.0])
    p6_r = build_p6_step_axle().translate([0.0, Y_REAR, 0.0])
    p6b_f = build_p6b_axle_lock_cap().translate([0.0, Y_FRONT, 0.0])
    p6b_r = build_p6b_axle_lock_cap().translate([0.0, Y_REAR, 0.0])
    p7_unit = build_p7_slotted_chain_link()
    p8_f = build_p8_thrust_washer().translate([0.0, Y_FRONT, 0.0])
    p8_r = build_p8_thrust_washer().translate([0.0, Y_REAR, 0.0])

    # === 1. 獨立零件水密、免支撐擺放匯出、STL 回讀驗證 ===
    p3_print = p3_raw.rotate([180.0, 0.0, 0.0])
    p3_print = p3_print.translate([0.0, 0.0, -p3_print.bounding_box()[2]])
    p4_print = p4.translate([0.0, 0.0, -P1B_BOT_Z])
    p5b_roller_print = p5b_roller_unit.rotate([180.0, 0.0, 0.0])
    p5b_roller_print = p5b_roller_print.translate([0.0, 0.0, -p5b_roller_print.bounding_box()[2]])
    p5c_print = p5c_unit.rotate([180.0, 0.0, 0.0])
    p5c_print = p5c_print.translate([0.0, 0.0, -p5c_print.bounding_box()[2]])
    p6b_print = p6b_f.rotate([180.0, 0.0, 0.0])
    p6b_print = p6b_print.translate([0.0, 0.0, -p6b_print.bounding_box()[2]])

    parts_report = {
        "P1a_lower_base_tray": export_part_stl("P1a", p1a, "P1a_lower_base_tray.stl"),
        "P1b_upper_track_deck": export_part_stl("P1b", p1b, "P1b_upper_track_deck.stl"),
        "P2_front_wheel_star_sprocket": export_part_stl("P2", p2, "P2_front_wheel_star_sprocket.stl"),
        "P3_rear_star_sprocket_inverted": export_part_stl("P3", p3_print, "P3_rear_star_sprocket_inverted.stl"),
        "P4_flat_inner_cover": export_part_stl("P4", p4_print, "P4_flat_inner_cover.stl"),
        "P5a_gravity_tray_square": export_part_stl("P5a", p5a_unit, "P5a_gravity_tray_square.stl"),
        "P5b_tray_square_pin": export_part_stl("P5b_tray", p5b_tray_unit, "P5b_tray_square_pin.stl"),
        "P5c_tray_lock_cap_inverted": export_part_stl("P5c", p5c_print, "P5c_tray_lock_cap_inverted.stl"),
        "P5b_roller_top_flange_inverted": export_part_stl("P5b_roller", p5b_roller_print, "P5b_roller_top_flange_inverted.stl"),
        "P6_step_axle": export_part_stl("P6", p6_f, "P6_step_axle.stl"),
        "P6b_axle_lock_cap_inverted": export_part_stl("P6b", p6b_print, "P6b_axle_lock_cap_inverted.stl"),
        "P7_slotted_chain_link": export_part_stl("P7", p7_unit, "P7_slotted_chain_link.stl"),
        "P8_thrust_washer": export_part_stl("P8", p8_f, "P8_thrust_washer.stl"),
    }

    # === 2. 關鍵裝配與防拔脫斷言 ===
    # 2a. P7 從上方套入 P5b_tray 全程 0.0 mm³
    for dz in np.linspace(25.0, 12.4, 15):
        v_ins = float((p7_unit.translate([0.0, 0.0, float(dz)]) ^ p5b_tray_unit).volume())
        assert v_ins < 1e-3, f"P7 無法從上方套入 P5b_tray (dz={dz}): {v_ins}"

    # 2b. P5a + P5c 鎖固後上移必擋
    v_p5a_pull = float((p5a_unit.translate([0.0, 0.0, TRAY_Z0 + 1.5]) ^ p5c_unit).volume())
    assert v_p5a_pull > 15.0, f"P5c 未物理鎖住 P5a 上拔: {v_p5a_pull}"

    # 2c. P1b 上移 1.0 mm 必撞 P1a 倒勾
    v_p1b_pull = float((p1b.translate([0.0, 0.0, 1.0]) ^ p1a).volume())
    assert v_p1b_pull > 2.0, f"P1a 倒勾未鎖住 P1b 上移: {v_p1b_pull}"

    # 2d. P4 上移 1.0 mm 必撞 P6b 沉頭鎖帽
    v_p4_pull = float((p4.translate([0.0, 0.0, 1.0]) ^ (p6b_f + p6b_r)).volume())
    assert v_p4_pull > 10.0, f"P6b 未鎖住 P4 上移: {v_p4_pull}"

    # === 3. 22.5° 與全周 16 節連桿＋兩輪動態實景嚙合驗證 ===
    max_closure_err = 0.0
    min_tray_gap_all_phases = 999.0
    dynamic_phases_checked = []

    for deg in [0.0, 5.0, 10.0, 15.0, 20.0, 22.5, 25.0, 30.0, 35.0, 40.0]:
        s0 = math.radians(deg) * R_MID
        pts16, err = solve_16_chain_positions(s0)
        max_closure_err = max(max_closure_err, err)

        p2_rot = p2_raw.rotate([0.0, 0.0, deg]).translate([0.0, Y_FRONT, 0.0])
        p3_rot = p3_raw.rotate([0.0, 0.0, deg]).translate([0.0, Y_REAR, 0.0])

        pins_ph = []
        max_inter_ph = 0.0
        for k, (px, py) in enumerate(pts16):
            pin_m = (p5b_tray_unit if k % 2 == 0 else p5b_roller_unit).translate([px, py, 0.0])
            pins_ph.append(pin_m)
            vp2 = float((pin_m ^ p2_rot).volume())
            vp3 = float((pin_m ^ p3_rot).volume())
            max_inter_ph = max(max_inter_ph, vp2, vp3)
            assert vp2 < 1e-3 and vp3 < 1e-3, f"deg={deg}° 銷 k={k} 撞輪: P2={vp2}, P3={vp3}"

        # 在該相位實景擺入全部 16 節微長孔連桿 (含 P7_15) 檢查與全部 16 銷交集
        for k in range(16):
            x1, y1 = pts16[k]
            x2, y2 = pts16[(k + 1) % 16]
            ang_deg = math.degrees(math.atan2(y2 - y1, x2 - x1))
            z_link = 12.40 if (k % 2 == 0) else 13.15
            lnk = p7_unit.rotate([0.0, 0.0, ang_deg]).translate([x1, y1, z_link])
            for j in (k, (k + 1) % 16):
                vl = float((lnk ^ pins_ph[j]).volume())
                max_inter_ph = max(max_inter_ph, vl)
                assert vl < 1e-3, f"deg={deg}° 連桿 P7_{k} 與銷 j={j} 干涉: {vl}"

        tray_pts = [pts16[k] for k in range(0, 16, 2)]
        for i in range(8):
            j = (i + 1) % 8
            d = math.hypot(tray_pts[i][0] - tray_pts[j][0], tray_pts[i][1] - tray_pts[j][1])
            min_tray_gap_all_phases = min(min_tray_gap_all_phases, d - TRAY_OD)

        dynamic_phases_checked.append({"deg": deg, "closure_err_mm": round(err, 4), "max_inter_mm3": round(max_inter_ph, 6)})

    # === 4. 初始組裝態全體零干涉驗證 ===
    pts16, _ = solve_16_chain_positions(0.0)
    pins_asm, trays_asm, lock_caps_asm, links_asm, tray_poses = [], [], [], [], []
    for k in range(16):
        x, y = pts16[k]
        if k % 2 == 0:
            pins_asm.append((f"P5b_tray_{k}", p5b_tray_unit.translate([x, y, 0.0])))
            trays_asm.append((f"P5a_{k}", p5a_unit.translate([x, y, TRAY_Z0])))
            lock_caps_asm.append((f"P5c_{k}", p5c_unit.translate([x, y, 0.0])))
            tray_poses.append((x, y))
        else:
            pins_asm.append((f"P5b_roller_{k}", p5b_roller_unit.translate([x, y, 0.0])))

        x2, y2 = pts16[(k + 1) % 16]
        ang_deg = math.degrees(math.atan2(y2 - y, x2 - x))
        z_link = 12.40 if (k % 2 == 0) else 13.15
        links_asm.append((f"P7_{k}", p7_unit.rotate([0.0, 0.0, ang_deg]).translate([x, y, z_link])))

    asm_all = (
        [
            ("P1a", p1a), ("P1b", p1b), ("P2", p2), ("P3", p3), ("P4", p4),
            ("P6_f", p6_f), ("P6_r", p6_r), ("P6b_f", p6b_f), ("P6b_r", p6b_r),
            ("P8_f", p8_f), ("P8_r", p8_r),
        ]
        + trays_asm
        + pins_asm
        + lock_caps_asm
        + links_asm
    )
    max_inter = 0.0
    for i in range(len(asm_all)):
        for j in range(i + 1, len(asm_all)):
            v = float((asm_all[i][1] ^ asm_all[j][1]).volume())
            max_inter = max(max_inter, v)
            assert v < 1e-3, f"組裝干涉 {asm_all[i][0]} vs {asm_all[j][0]}: {v}"

    p1a_b = p1a.bounding_box()
    p2_b = p2.bounding_box()
    dial_protrusion_mm = round(p1a_b[1] - p2_b[1], 3)

    # === 5. 真實 6 瓶 (Ø45 / Ø42 / Ø41 mm 各 2 瓶) 純重力零干涉驗證 ===
    bottle_specs = {
        0: ("d45", m3d.Manifold.cylinder(108.0, 22.5, circular_segments=36), TRAY_Z0 + 6.9, [175, 118, 72, 255]),
        1: ("d42", m3d.Manifold.cylinder(98.0, 21.0, circular_segments=36), TRAY_Z0 + 4.9, [190, 88, 65, 255]),
        2: ("d41", m3d.Manifold.cylinder(94.0, 20.5, circular_segments=36), TRAY_Z0 + 4.9, [115, 148, 92, 255]),
        4: ("d45", m3d.Manifold.cylinder(105.0, 22.5, circular_segments=36), TRAY_Z0 + 6.9, [168, 128, 86, 255]),
        5: ("d42", m3d.Manifold.cylinder(98.0, 21.0, circular_segments=36), TRAY_Z0 + 4.9, [180, 102, 74, 255]),
        6: ("d41", m3d.Manifold.cylinder(92.0, 20.5, circular_segments=36), TRAY_Z0 + 4.9, [120, 175, 145, 255]),
    }
    sim_bottles = []
    for k, (btype, bm, bz0, rgba) in bottle_specs.items():
        bx, by = tray_poses[k]
        b_placed = bm.translate([bx, by, bz0])
        for pname, pm in asm_all:
            v = float((b_placed ^ pm).volume())
            assert v < 1e-3, f"瓶子 k={k} ({btype}) 與 {pname} 干涉: {v}"
        sim_bottles.append((f"bottle_{k}_{btype}", b_placed, rgba))

    # === 6. 匯出 model.stl, model.glb, exploded.stl, usage_sim.stl ===
    full_asm = m3d.Manifold.compose([m for _, m in asm_all])
    stl_mesh = manifold_to_trimesh(full_asm)
    assert stl_mesh.is_watertight
    stl_mesh.export(str(EXPORT_DIR / "model.stl"))

    color_map = (
        [
            ("P1a_lower_base", p1a, [52, 70, 90, 255]),
            ("P1b_upper_deck", p1b, [74, 100, 128, 255]),
            ("P2_front_wheel", p2, [235, 145, 50, 255]),
            ("P3_rear_sprocket", p3, [215, 75, 65, 255]),
            ("P4_flat_cover", p4, [155, 168, 180, 255]),
            ("P6_axle_f", p6_f, [180, 186, 192, 255]),
            ("P6_axle_r", p6_r, [180, 186, 192, 255]),
            ("P6b_cap_f", p6b_f, [215, 185, 95, 255]),
            ("P6b_cap_r", p6b_r, [215, 185, 95, 255]),
            ("P8_washer_f", p8_f, [240, 220, 160, 255]),
            ("P8_washer_r", p8_r, [240, 220, 160, 255]),
        ]
        + [(n, m, [228, 232, 236, 255]) for n, m in trays_asm]
        + [(n, m, [160, 168, 176, 255]) for n, m in pins_asm]
        + [(n, m, [215, 145, 60, 255]) for n, m in lock_caps_asm]
        + [(n, m, [120, 165, 140, 255]) for n, m in links_asm]
    )
    scene = trimesh.Scene()
    rot = trimesh.transformations.rotation_matrix(-math.pi / 2.0, [1, 0, 0])
    for name, m_part, rgba in color_map:
        tm = manifold_to_trimesh(m_part)
        tm.visual.face_colors = np.tile(rgba, (len(tm.faces), 1))
        tm.apply_scale(0.001)
        tm.apply_transform(rot)
        scene.add_geometry(tm, node_name=name, geom_name=name)
    scene.export(str(EXPORT_DIR / "model.glb"))

    exploded_asm = m3d.Manifold.compose(
        [
            p1a,
            p8_f.translate([0.0, 0.0, 14.0]),
            p8_r.translate([0.0, 0.0, 14.0]),
            p2.translate([0.0, 0.0, 24.0]),
            p3.translate([0.0, 0.0, 24.0]),
            p6_f.translate([0.0, 0.0, 24.0]),
            p6_r.translate([0.0, 0.0, 24.0]),
            p1b.translate([0.0, 0.0, 72.0]),
            p4.translate([0.0, 0.0, 96.0]),
            p6b_f.translate([0.0, 0.0, 118.0]),
            p6b_r.translate([0.0, 0.0, 118.0]),
        ]
        + [m.translate([0.0, 0.0, 44.0]) for _, m in pins_asm]
        + [m.translate([0.0, 0.0, 50.0]) for _, m in links_asm]
        + [m.translate([0.0, 0.0, 112.0]) for _, m in trays_asm]
        + [m.translate([0.0, 0.0, 134.0]) for _, m in lock_caps_asm]
    )
    manifold_to_trimesh(exploded_asm).export(str(EXPORT_DIR / "exploded.stl"))

    usage_asm = m3d.Manifold.compose([m for _, m in asm_all] + [b for _, b, _ in sim_bottles])
    manifold_to_trimesh(usage_asm).export(str(EXPORT_DIR / "usage_sim.stl"))

    bounds = stl_mesh.bounds
    dims = (bounds[1] - bounds[0]).tolist()
    build_info = {
        "revision": "v10",
        "title": "SpiceSpin Flat-8 v10 (無中島純平47mm+方柱沉鎖+微長槽閉環+倒勾卡窗)",
        "verified": True,
        "watertight": True,
        "dimensions_mm": {"x": round(dims[0], 2), "y": round(dims[1], 2), "z": round(dims[2], 2)},
        "parts": parts_report,
        "engineering_verification": {
            "dial_protrusion_mm": dial_protrusion_mm,
            "p7_top_insertion_collision_free": True,
            "p5a_pull_lock_overlap_mm3": round(v_p5a_pull, 2),
            "p1b_snap_lock_overlap_mm3": round(v_p1b_pull, 2),
            "p4_axle_cap_lock_overlap_mm3": round(v_p4_pull, 2),
            "dynamic_phases_checked_with_all_16_links": dynamic_phases_checked,
            "full_cycle_max_closure_err_mm": round(max_closure_err, 4),
            "full_cycle_min_tray_gap_mm": round(min_tray_gap_all_phases, 2),
            "all_parts_zero_interference": True,
            "max_part_intersection_mm3": round(max_inter, 6),
            "all_bottles_zero_interference": True,
        },
    }
    (EXPORT_DIR / "build.json").write_text(json.dumps(build_info, indent=2, ensure_ascii=False))
    print("BUILD_V10_OK", json.dumps({
        "watertight": True,
        "dimensions_mm": build_info["dimensions_mm"],
        "p5a_lock_mm3": round(v_p5a_pull, 2),
        "p1b_lock_mm3": round(v_p1b_pull, 2),
        "p4_lock_mm3": round(v_p4_pull, 2),
        "parts_count": len(parts_report),
        "all_fit_a1": all(v["fits_a1_bed_250mm"] for v in parts_report.values()),
    }, ensure_ascii=False))


if __name__ == "__main__":
    main()
