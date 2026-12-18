import json
import math
from pathlib import Path
import manifold3d as m3d
import numpy as np
import trimesh

PROJECT_DIR = Path(__file__).resolve().parents[2]
EXPORT_DIR = PROJECT_DIR / "Exports" / "v8"
PARTS_DIR = EXPORT_DIR / "parts"
EXPORT_DIR.mkdir(parents=True, exist_ok=True)
PARTS_DIR.mkdir(parents=True, exist_ok=True)

# === 16 節滾子鏈條 + 8 齒星形鏈輪核心幾何 (單位: mm) ===
R_MID = 38.0
L16 = 2.0 * R_MID * math.sin(math.pi / 8.0)   # 29.084 mm (16節單距)
CENTER_DIST = 4.0 * L16                       # 116.336 mm
Y_FRONT = -CENTER_DIST / 2.0                  # -58.168 mm
Y_REAR = CENTER_DIST / 2.0                    # +58.168 mm

# 外殼尺寸 (141.0 x 247.34 mm <= 250 mm 一體直印 Bambu A1)
R_TRACK = 65.5                                # 給載盤外緣 38+25.5=63.5 留 2.0 mm 淨空
R_OUT = 70.5                                  # 總寬 141.0 mm
FRONT_WALL_Y = Y_FRONT - 60.5                 # -118.668 mm (使 -125.168 波浪撥輪突出 6.5 mm)
REAR_MAX_Y = Y_REAR + R_OUT                   # +128.668 mm (總長 247.34 mm)

# 分層 Z 軸結構 (上下分體組裝，全零件平放免支撐)
BASE_THICK = 3.0
P1A_TOP_Z = 14.0                              # 下底座頂面 (上方開放供 P2/P3 垂直裝入)

THUMBWHEEL_R = 67.0                           # 前波浪撥輪半徑 (z = 3.5..7.5)
SPROCKET_OUT_R = 42.5                         # 8 齒星形鏈輪外徑 (z = 7.5..11.6)
SPROCKET_POCKET_R = 4.9                       # 齒窩半徑 (咬合 Ø9.0 滾柱銷)

P1B_BOT_Z = 14.2                              # 分體軌道蓋板底面 (擋住 Ø14.6 防脫法蘭/連桿)
P1B_DECK_TOP_Z = 17.4                         # 軌道承重滑面頂面
SLOT_W = 10.2                                 # 軌道中心通槽寬度 (通 Ø9.0 頸，擋 Ø14.6 法蘭)
WALL_H_FRONT = 20.0                           # 前低唇 (高出滑面 2.6 mm 完整露出標籤)
WALL_H_REAR = 46.0                            # 後高牆

TRAY_Z0 = 17.6                                # P5a 載盤平底 (與滑面 17.4 留 0.2 mm 微隙)
TRAY_OD = 51.0                                # 彎道弦距 53.74 > 51.0 留 2.74 mm
TRAY_UPPER_ID = 46.2                          # 上階容納 Ø45 mm 瓶 (含入口 0.8 mm 倒角)
TRAY_LOWER_ID = 43.0                          # 下階淺沉環容納 Ø41 / Ø42 mm 瓶

AXLE_D = 10.0                                 # P6 雙支承通軸 (z = 1.0..24.0)
GEAR_BORE_D = 10.6
BASE_BORE_D = 10.3

R_ISLAND = 11.0                               # P4 中央島寬 22.0 (距載盤內緣 12.5 留 1.5 mm 淨空)
ISLAND_Z0 = 17.8
ISLAND_TOP_Z = 68.0

PIN_ROLLER_D = 9.0                            # P5b 滾柱直徑
FLANGE_D = 14.6                               # T 型防脫法蘭 / P7 連桿眼圈外徑 (> SLOT_W 10.2)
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
    """用真實剛性鏈節長 L16 在跑道中心線上依序求解 16 顆滾柱銷座標，回傳座標與閉環誤差"""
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


def make_star_sprocket_8() -> m3d.Manifold:
    """8 齒星形鏈輪 (z = 0..4.1, R_out=42.5, 8 個 R=4.9 齒窩中心位於 R_MID=38.0)"""
    body = m3d.Manifold.cylinder(4.1, SPROCKET_OUT_R, circular_segments=72)
    bore = m3d.Manifold.cylinder(6.0, GEAR_BORE_D / 2.0, circular_segments=36).translate([0.0, 0.0, -1.0])
    sp = body - bore
    for k in range(8):
        a = math.radians(45.0 * k)
        pocket = m3d.Manifold.cylinder(6.0, SPROCKET_POCKET_R, circular_segments=28).translate(
            [R_MID * math.cos(a), R_MID * math.sin(a), -1.0]
        )
        sp = sp - pocket
    return sp


def build_p2_front_wheel() -> m3d.Manifold:
    """P2: 36 波浪防滑大撥輪 (z=3.5..7.5) + 上層 8 齒星形驅動鏈輪 (z=7.5..11.6) + 止推墊環 (z=3.2..3.5)"""
    thrust = m3d.Manifold.extrude(
        m3d.CrossSection.circle(11.0, 36) - m3d.CrossSection.circle(GEAR_BORE_D / 2.0, 36), 0.5
    ).translate([0.0, 0.0, 3.2])

    n_waves = 36
    pts = []
    n_pts = n_waves * 6
    for i in range(n_pts):
        ang = 2.0 * math.pi * i / n_pts
        r = THUMBWHEEL_R - 1.5 * (0.5 - 0.5 * math.cos(n_waves * ang))
        pts.append((r * math.cos(ang), r * math.sin(ang)))
    wheel_cs = m3d.CrossSection([pts]) - m3d.CrossSection.circle(GEAR_BORE_D / 2.0, 36)
    wheel = m3d.Manifold.extrude(wheel_cs, 4.2).translate([0.0, 0.0, 3.5])

    sprocket = make_star_sprocket_8().translate([0.0, 0.0, 7.5])
    return thrust + wheel + sprocket


def build_p3_rear_sprocket() -> m3d.Manifold:
    """P3: 墊高止推輪轂 (z=3.2..7.5) + 8 齒星形從動鏈輪 (z=7.5..11.6)，上下雙通軸支承不懸空"""
    hub = m3d.Manifold.extrude(
        m3d.CrossSection.circle(12.0, 36) - m3d.CrossSection.circle(GEAR_BORE_D / 2.0, 36), 4.5
    ).translate([0.0, 0.0, 3.2])
    sprocket = make_star_sprocket_8().translate([0.0, 0.0, 7.5])
    return hub + sprocket


def build_p1a_lower_base() -> m3d.Manifold:
    """P1a: 開放式下底座 (z=0..14.0)，無封頂免支撐，可供 P2/P3 垂直裝入"""
    outer_2d = (
        stadium_cs(R_OUT, CENTER_DIST, segs=64)
        + m3d.CrossSection.square([R_OUT * 2.0, R_OUT], center=False).translate([-R_OUT, Y_REAR])
    ) ^ m3d.CrossSection.square([300.0, 400.0], center=False).translate([-150.0, FRONT_WALL_Y])

    base = m3d.Manifold.extrude(outer_2d, P1A_TOP_Z)
    # 內腔上方完全開放 (z = BASE_THICK..16.0)，前撥輪區半徑 69.0、後鏈輪區半徑 46.0 連通
    cav_f = m3d.Manifold.cylinder(14.0, 69.0, circular_segments=72).translate([0.0, Y_FRONT, BASE_THICK])
    cav_r = m3d.Manifold.cylinder(14.0, 46.0, circular_segments=64).translate([0.0, Y_REAR, BASE_THICK])
    cav_mid = m3d.Manifold.cube([92.0, CENTER_DIST, 14.0], center=False).translate([-46.0, Y_FRONT, BASE_THICK])
    base = base - (cav_f + cav_r + cav_mid)

    # 前端撥輪窗口 (寬 88 mm, z = 3.0..15.0)
    front_win = m3d.Manifold.cube([88.0, 80.0, 12.0], center=False).translate([-44.0, Y_FRONT - 80.0, 3.0])
    base = base - front_win

    # 前後通軸底板定位孔 (Ø10.3, z = 0.8..3.5)
    for yp in (Y_FRONT, Y_REAR):
        hole = m3d.Manifold.cylinder(BASE_THICK, BASE_BORE_D / 2.0, circular_segments=48).translate(
            [0.0, yp, 0.8]
        )
        base = base - hole

    # 側壁頂面 4 根對位銷 (Ø5.6 x 2.8 mm, z = 14.0..16.8) 對接 P1b
    for sx in (-68.0, 68.0):
        for sy in (-30.0, 30.0):
            pin = m3d.Manifold.cylinder(3.0, 2.8, circular_segments=20).translate([sx, sy, P1A_TOP_Z - 0.2])
            base = base + pin
    return base


def build_p1b_upper_track_deck() -> m3d.Manifold:
    """P1b: 分體軌道承重蓋板 + 前低後高斜切外牆 (z=14.2..46.0)，捕捉 T 型頭防拔脫"""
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

    # 軌道空間 (z = P1B_DECK_TOP_Z..55)
    deck = deck - m3d.Manifold.extrude(stadium_cs(R_TRACK, CENTER_DIST, segs=64), 45.0).translate(
        [0.0, 0.0, P1B_DECK_TOP_Z]
    )

    # 挖通 R_MID + SLOT_W/2 以內全部空間 (外側留給 P1b 蓋板承重，內側由 P4 中央島裙邊承重防脫，使 P1b 為單一實體)
    deck = deck - m3d.Manifold.extrude(
        stadium_cs(R_MID + SLOT_W / 2.0, CENTER_DIST, segs=64), 4.0
    ).translate([0.0, 0.0, P1B_BOT_Z - 0.2])

    # 後端兩角乾淨三角減重盲槽 (z = 18.0..50.0)
    tri_r = m3d.CrossSection([[(50.0, 125.0), (67.0, 108.0), (67.0, 125.0)]])
    tri_l = m3d.CrossSection([[(-67.0, 108.0), (-50.0, 125.0), (-67.0, 125.0)]])
    deck = deck - m3d.Manifold.extrude(tri_r + tri_l, 40.0).translate([0.0, 0.0, 18.0])

    # 底面 4 處對位孔 (Ø6.0 x 3.2 mm, z = 14.0..17.2)
    for sx in (-68.0, 68.0):
        for sy in (-30.0, 30.0):
            hole = m3d.Manifold.cylinder(3.4, 3.0, circular_segments=20).translate([sx, sy, P1B_BOT_Z - 0.2])
            deck = deck - hole
    return deck


def build_p5a_gravity_tray() -> m3d.Manifold:
    """P5a: 純重力兩階載盤 (無強夾爪，平底 z=0..13.5，上階 Ø46.2 帶入口倒角 + 下階 Ø43.0x2mm)"""
    body = m3d.Manifold.cylinder(13.5, TRAY_OD / 2.0, circular_segments=56)
    # 上階 Ø46.2 (z = 5.5..13.7)
    upper_cut = m3d.Manifold.cylinder(9.0, TRAY_UPPER_ID / 2.0, circular_segments=56).translate([0.0, 0.0, 5.5])
    # 頂口 0.8 mm 入口導角
    chamfer_cut = m3d.Manifold.cylinder(1.2, TRAY_UPPER_ID / 2.0, TRAY_UPPER_ID / 2.0 + 1.0, circular_segments=56).translate(
        [0.0, 0.0, 12.6]
    )
    # 下階 Ø43.0 x 2.0 mm (z = 3.5..5.5)
    lower_cut = m3d.Manifold.cylinder(2.5, TRAY_LOWER_ID / 2.0, circular_segments=48).translate([0.0, 0.0, 3.5])
    # 底部中央 Ø6.4 x 3.1 mm 盲孔對接 P5b 銷 (至局部 2.9 = 全局 20.5，低於下階底面 21.1)
    pin_socket = m3d.Manifold.cylinder(3.1, 3.2, circular_segments=28).translate([0.0, 0.0, -0.2])
    return body - upper_cut - chamfer_cut - lower_cut - pin_socket


def build_p5b_pin(with_tray_post: bool) -> m3d.Manifold:
    """P5b: 滾柱防脫銷 (z=7.8..11.6 滾柱進鏈輪 + z=11.8..12.1 Ø14.6 法蘭 + z=12.1..13.9 套連桿)"""
    roller = m3d.Manifold.cylinder(4.2, PIN_ROLLER_D / 2.0, circular_segments=28).translate([0.0, 0.0, 7.8])
    flange = m3d.Manifold.cylinder(0.4, FLANGE_D / 2.0, circular_segments=36).translate([0.0, 0.0, 11.7])
    link_neck = m3d.Manifold.cylinder(2.2, PIN_ROLLER_D / 2.0, circular_segments=28).translate([0.0, 0.0, 11.9])
    pin = roller + flange + link_neck
    if with_tray_post:
        # 穿過 P1b 10.2 mm 通槽 (z=13.9..17.5 < TRAY_Z0 17.6) 並以 Ø6.0 上銷插入 P5a 盲孔 (z=17.4..20.2)
        slot_neck = m3d.Manifold.cylinder(3.6, PIN_ROLLER_D / 2.0, circular_segments=28).translate([0.0, 0.0, 13.9])
        post = m3d.Manifold.cylinder(2.8, 3.0, circular_segments=24).translate([0.0, 0.0, 17.4])
        pin = pin + slot_neck + post
    return pin


def build_p7_chain_link() -> m3d.Manifold:
    """P7: 16 節剛性閉環連桿 (中心距 L16=29.084, 眼圈外徑 Ø14.6, 孔 Ø9.4, 厚 0.8)"""
    c1 = m3d.CrossSection.circle(FLANGE_D / 2.0, 32)
    c2 = m3d.CrossSection.circle(FLANGE_D / 2.0, 32).translate([L16, 0.0])
    bar = m3d.CrossSection.square([L16, 10.0], center=False).translate([0.0, -5.0])
    h1 = m3d.CrossSection.circle(4.7, 28)
    h2 = m3d.CrossSection.circle(4.7, 28).translate([L16, 0.0])
    link_2d = (c1 + c2 + bar) - (h1 + h2)
    return m3d.Manifold.extrude(link_2d, 0.8)


def build_p4_island() -> m3d.Manifold:
    """P4: 中央高架收納島 + 底部承重防脫裙邊 (R_MID - SLOT_W/2 = 32.9, z=14.2..17.4)，正放平底免支撐"""
    skirt_cs = stadium_cs(R_MID - SLOT_W / 2.0, CENTER_DIST, segs=64)
    skirt = m3d.Manifold.extrude(skirt_cs, P1B_DECK_TOP_Z - P1B_BOT_Z).translate([0.0, 0.0, P1B_BOT_Z])

    outer_cs = stadium_cs(R_ISLAND, CENTER_DIST, segs=48)
    inner_cs = stadium_cs(R_ISLAND - 2.6, CENTER_DIST, segs=48)
    island = m3d.Manifold.extrude(outer_cs, ISLAND_TOP_Z - P1B_DECK_TOP_Z + 0.5).translate(
        [0.0, 0.0, P1B_DECK_TOP_Z - 0.5]
    )
    island = skirt + island
    pocket = m3d.Manifold.extrude(inner_cs, 36.0).translate([0.0, 0.0, ISLAND_TOP_Z - 34.0])
    island = island - pocket

    rib = m3d.Manifold.cube([R_ISLAND * 2.0 - 3.0, 3.0, 33.0], center=False).translate(
        [-(R_ISLAND - 1.5), -1.5, ISLAND_TOP_Z - 33.5]
    )
    island = island + rib

    for yp in (Y_FRONT, Y_REAR):
        hole = m3d.Manifold.cylinder(11.0, BASE_BORE_D / 2.0, circular_segments=36).translate(
            [0.0, yp, P1B_BOT_Z - 0.5]
        )
        island = island - hole
    return island


def build_p6_axle() -> m3d.Manifold:
    """P6: 雙支承通軸 (Ø10.0 x 23.0 mm, z=1.0..24.0)"""
    return m3d.Manifold.cylinder(23.0, AXLE_D / 2.0, circular_segments=36).translate([0.0, 0.0, 1.0])


def manifold_to_trimesh(m: m3d.Manifold) -> trimesh.Trimesh:
    mesh = m.to_mesh()
    verts = np.asarray(mesh.vert_properties[:, :3], dtype=np.float64)
    faces = np.asarray(mesh.tri_verts, dtype=np.int64)
    return trimesh.Trimesh(vertices=verts, faces=faces, process=False)


def export_part_stl(name: str, m: m3d.Manifold, filename: str) -> dict:
    comps = m.decompose()
    assert len(comps) == 1, f"{name} 非單一實體: components={len(comps)}"
    tm = manifold_to_trimesh(m)
    assert tm.is_watertight, f"{name} 非水密!"
    bounds = tm.bounds
    dims = (bounds[1] - bounds[0]).tolist()
    assert max(dims[0], dims[1], dims[2]) <= A1_BED_LIMIT, f"{name} 超出 Bambu A1 床面: {dims}"
    tm.export(str(PARTS_DIR / filename))
    return {
        "file": f"Exports/v8/parts/{filename}",
        "watertight": True,
        "components": 1,
        "dimensions_mm": {"x": round(dims[0], 2), "y": round(dims[1], 2), "z": round(dims[2], 2)},
        "fits_a1_bed_250mm": True,
    }


def main():
    p1a = build_p1a_lower_base()
    p1b = build_p1b_upper_track_deck()
    p2 = build_p2_front_wheel().translate([0.0, Y_FRONT, 0.0])
    p3 = build_p3_rear_sprocket().translate([0.0, Y_REAR, 0.0])
    p4 = build_p4_island()
    p5a_unit = build_p5a_gravity_tray()
    p5b_tray_unit = build_p5b_pin(with_tray_post=True)
    p5b_roller_unit = build_p5b_pin(with_tray_post=False)
    p6_f = build_p6_axle().translate([0.0, Y_FRONT, 0.0])
    p6_r = build_p6_axle().translate([0.0, Y_REAR, 0.0])
    p7_unit = build_p7_chain_link()

    # === 1. 獨立零件水密、單一實體與 Bambu A1 床面檢查 ===
    p4_print = p4.translate([0.0, 0.0, -P1B_BOT_Z])  # 正放平底貼熱床免支撐

    parts_report = {
        "P1a_lower_base_tray": export_part_stl("P1a", p1a, "P1a_lower_base_tray.stl"),
        "P1b_upper_track_deck": export_part_stl("P1b", p1b, "P1b_upper_track_deck.stl"),
        "P2_front_wheel_star_sprocket": export_part_stl("P2", p2, "P2_front_wheel_star_sprocket.stl"),
        "P3_rear_star_sprocket": export_part_stl("P3", p3, "P3_rear_star_sprocket.stl"),
        "P4_center_island_upright": export_part_stl("P4", p4_print, "P4_center_island_upright.stl"),
        "P5a_gravity_step_tray": export_part_stl("P5a", p5a_unit, "P5a_gravity_step_tray.stl"),
        "P5b_t_flange_tray_pin": export_part_stl("P5b_tray", p5b_tray_unit, "P5b_t_flange_tray_pin.stl"),
        "P5b_t_flange_roller_pin": export_part_stl("P5b_roller", p5b_roller_unit, "P5b_t_flange_roller_pin.stl"),
        "P6_dual_support_axle": export_part_stl("P6", p6_f, "P6_dual_support_axle.stl"),
        "P7_chain_link": export_part_stl("P7", p7_unit, "P7_chain_link.stl"),
    }

    # === 2. 全周 16 節相位閉合與最小盤距驗證 ===
    total_len = 2.0 * CENTER_DIST + 2.0 * math.pi * R_MID
    max_closure_err = 0.0
    min_tray_gap_all_phases = 999.0
    for deg in range(0, 45, 5):
        s0 = deg / 360.0 * total_len
        pts16, err = solve_16_chain_positions(s0)
        max_closure_err = max(max_closure_err, err)
        assert err <= 0.65, f"相位 {deg}° 閉環誤差過大: {err}"
        tray_pts = [pts16[k] for k in range(0, 16, 2)]
        for i in range(8):
            j = (i + 1) % 8
            d = math.hypot(tray_pts[i][0] - tray_pts[j][0], tray_pts[i][1] - tray_pts[j][1])
            min_tray_gap_all_phases = min(min_tray_gap_all_phases, d - TRAY_OD)
    assert min_tray_gap_all_phases >= 2.0, f"全周載盤間距過小: {min_tray_gap_all_phases}"

    # 取得初始組裝相位 (s0 = 0 -> 嚴格對稱對準星形鏈輪齒窩)
    pts16, _ = solve_16_chain_positions(0.0)
    pins_asm = []
    trays_asm = []
    links_asm = []
    tray_poses = []

    for k in range(16):
        x, y = pts16[k]
        if k % 2 == 0:
            pins_asm.append((f"P5b_tray_{k}", p5b_tray_unit.translate([x, y, 0.0])))
            trays_asm.append((f"P5a_{k}", p5a_unit.translate([x, y, TRAY_Z0])))
            tray_poses.append((x, y))
        else:
            pins_asm.append((f"P5b_roller_{k}", p5b_roller_unit.translate([x, y, 0.0])))

        # 連桿上下交錯 (偶數 z=12.15..12.95, 奇數 z=13.05..13.85)
        x2, y2 = pts16[(k + 1) % 16]
        ang_deg = math.degrees(math.atan2(y2 - y, x2 - x))
        z_link = 12.15 if (k % 2 == 0) else 13.05
        links_asm.append((f"P7_{k}", p7_unit.rotate([0.0, 0.0, ang_deg]).translate([x, y, z_link])))

    # === 3. 垂直裝配路徑驗證 (P2 & P3 從 z=+40 垂直降入 P1a) ===
    for dz in range(40, -1, -5):
        v_p2 = float((p2.translate([0.0, 0.0, float(dz)]) ^ p1a).volume())
        v_p3 = float((p3.translate([0.0, 0.0, float(dz)]) ^ p1a).volume())
        assert v_p2 < 1e-3 and v_p3 < 1e-3, f"垂直裝配在 dz={dz} 發生干涉: P2={v_p2}, P3={v_p3}"

    # === 4. 組裝態全體零干涉驗證 ===
    asm_all = (
        [("P1a", p1a), ("P1b", p1b), ("P2", p2), ("P3", p3), ("P4", p4), ("P6_f", p6_f), ("P6_r", p6_r)]
        + trays_asm
        + pins_asm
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
    assert dial_protrusion_mm >= 6.0

    # === 5. 真實 6 瓶 (Ø45 / Ø42 / Ø41 mm 各 2 瓶) 純重力零干涉驗證 ===
    bottle_specs = {
        0: ("d45", m3d.Manifold.cylinder(108.0, 22.5, circular_segments=36), TRAY_Z0 + 5.6, [175, 118, 72, 255]),
        1: ("d42", m3d.Manifold.cylinder(98.0, 21.0, circular_segments=36), TRAY_Z0 + 3.6, [190, 88, 65, 255]),
        2: ("d41", m3d.Manifold.cylinder(94.0, 20.5, circular_segments=36), TRAY_Z0 + 3.6, [115, 148, 92, 255]),
        4: ("d45", m3d.Manifold.cylinder(105.0, 22.5, circular_segments=36), TRAY_Z0 + 5.6, [168, 128, 86, 255]),
        5: ("d42", m3d.Manifold.cylinder(98.0, 21.0, circular_segments=36), TRAY_Z0 + 3.6, [180, 102, 74, 255]),
        6: ("d41", m3d.Manifold.cylinder(92.0, 20.5, circular_segments=36), TRAY_Z0 + 3.6, [120, 175, 145, 255]),
    }
    sim_bottles = []
    for k, (btype, bm, bz0, rgba) in bottle_specs.items():
        bx, by = tray_poses[k]
        b_placed = bm.translate([bx, by, bz0])
        for pname, pm in asm_all:
            v = float((b_placed ^ pm).volume())
            assert v < 1e-3, f"瓶子 k={k} ({btype}) 與 {pname} 干涉: {v}"
        sim_bottles.append((f"bottle_{k}_{btype}", b_placed, rgba))

    for i in range(len(sim_bottles)):
        for j in range(i + 1, len(sim_bottles)):
            v = float((sim_bottles[i][1] ^ sim_bottles[j][1]).volume())
            assert v < 1e-3, f"瓶間碰撞 {sim_bottles[i][0]} vs {sim_bottles[j][0]}: {v}"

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
            ("P4_center_island", p4, [210, 178, 115, 255]),
            ("P6_axle_f", p6_f, [180, 186, 192, 255]),
            ("P6_axle_r", p6_r, [180, 186, 192, 255]),
        ]
        + [(n, m, [228, 232, 236, 255]) for n, m in trays_asm]
        + [(n, m, [160, 168, 176, 255]) for n, m in pins_asm]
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
            p2.translate([0.0, 0.0, 24.0]),
            p3.translate([0.0, 0.0, 24.0]),
            p6_f.translate([0.0, 0.0, 24.0]),
            p6_r.translate([0.0, 0.0, 24.0]),
            p1b.translate([0.0, 0.0, 68.0]),
            p4.translate([0.0, 0.0, 130.0]),
        ]
        + [m.translate([0.0, 0.0, 44.0]) for _, m in pins_asm]
        + [m.translate([0.0, 0.0, 48.0]) for _, m in links_asm]
        + [m.translate([0.0, 0.0, 105.0]) for _, m in trays_asm]
    )
    manifold_to_trimesh(exploded_asm).export(str(EXPORT_DIR / "exploded.stl"))

    usage_asm = m3d.Manifold.compose([m for _, m in asm_all] + [b for _, b, _ in sim_bottles])
    manifold_to_trimesh(usage_asm).export(str(EXPORT_DIR / "usage_sim.stl"))

    bounds = stl_mesh.bounds
    dims = (bounds[1] - bounds[0]).tolist()
    build_info = {
        "revision": "v8",
        "title": "SpiceSpin Mechanical-8 (16節滾子鏈條+雙8齒星形鏈輪+T型防拔脫分體蓋板)",
        "verified": True,
        "watertight": True,
        "dimensions_mm": {"x": round(dims[0], 2), "y": round(dims[1], 2), "z": round(dims[2], 2)},
        "parts": parts_report,
        "engineering_verification": {
            "dial_protrusion_mm": dial_protrusion_mm,
            "pull_out_lock_flange_d_mm": FLANGE_D,
            "track_slot_width_mm": SLOT_W,
            "z_retention_locked": FLANGE_D > SLOT_W,
            "vertical_assembly_p2_p3_collision_free": True,
            "full_cycle_max_chain_closure_err_mm": round(max_closure_err, 4),
            "full_cycle_min_tray_gap_mm": round(min_tray_gap_all_phases, 2),
            "all_parts_zero_interference": True,
            "max_part_intersection_mm3": round(max_inter, 6),
            "gravity_step_bottles_tested": {"45mm": 2, "42mm": 2, "41mm": 2, "empty": 2},
            "all_bottles_zero_interference": True,
        },
    }
    (EXPORT_DIR / "build.json").write_text(json.dumps(build_info, indent=2, ensure_ascii=False))
    print("BUILD_V8_OK", json.dumps({
        "watertight": True,
        "dimensions_mm": build_info["dimensions_mm"],
        "dial_protrusion_mm": dial_protrusion_mm,
        "max_closure_err_mm": round(max_closure_err, 4),
        "min_tray_gap_mm": round(min_tray_gap_all_phases, 2),
        "parts_count": len(parts_report),
        "all_fit_a1": all(v["fits_a1_bed_250mm"] for v in parts_report.values()),
    }, ensure_ascii=False))


if __name__ == "__main__":
    main()
