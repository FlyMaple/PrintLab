import json
import math
import sys
import time
from pathlib import Path

import manifold3d as m3d
import numpy as np
from PIL import Image, ImageDraw
import trimesh

THIS_DIR = Path(__file__).resolve().parent
PROJECT_DIR = THIS_DIR.parents[1]
V11_DIR = PROJECT_DIR / "Design" / "v11"
sys.path.insert(0, str(V11_DIR))
import render_exploded_v11 as r11

EXPORT_DIR = PROJECT_DIR / "Exports" / "v14"
PARTS_DIR = EXPORT_DIR / "parts"
PREVIEW_DIR = PROJECT_DIR / "Preview" / "v14"
EXPORT_DIR.mkdir(parents=True, exist_ok=True)
PARTS_DIR.mkdir(parents=True, exist_ok=True)
PREVIEW_DIR.mkdir(parents=True, exist_ok=True)

# === SpiceSpin Flat-8 v14（經 Codex 聯合審查修正之 8 瓶 DFM 定版：6 種 / 20 件）===
R_MID = 46.0
L_PITCH = 2.0 * R_MID * math.sin(math.pi / 5.0)  # 54.076 mm
CENTER_DIST = 1.5 * L_PITCH                      # 81.114 mm
Y_FRONT = -CENTER_DIST / 2.0                     # -40.557 mm
Y_REAR = CENTER_DIST / 2.0                       # +40.557 mm

R_TRACK = 73.0
R_OUT = 77.5
FRONT_WALL_Y = Y_FRONT - 67.5                    # -108.057 mm
REAR_MAX_Y = Y_REAR + R_OUT                      # +118.057 mm

BASE_THICK = 3.0
P1A_TOP_Z = 14.4

WHEEL_Z0 = 3.6
SPROCKET_Z0 = 6.7
SPROCKET_Z1 = 9.7

P1B_BOT_Z = 14.4
P1B_DECK_TOP_Z = 18.0
SLOT_W = 10.2
WALL_H_FRONT = 21.0
WALL_H_REAR = 47.0

TRAY_Z0 = 18.2
TRAY_OD = 51.0
TRAY_UPPER_ID = 46.2
TRAY_LOWER_ID = 42.8

AXLE_D = 10.0
GEAR_BORE_D = 10.6
PIN_DRIVE_D = 8.6
GROOVE_D = 7.2
NECK_D = 9.0
THEAD_D = 15.0

SNAP_Y_LIST = (43.0, 62.0)                       # 修正 1：Y66 改為 Y62，180 相位完全避開 P7 後彎斜橋
SNAP_SIDE_Y = (-24.0, 24.0)
A1_BED_LIMIT = 250.0

STEP_SPECS_V14 = [
    (1, "P1a", "省料鏤空下底座", 1, (75, 101, 132), "正放 0 支撐｜底窗減重＋Y43/62 扣座＋Y28.5 斜坡背擋"),
    (2, "P2", "輻條鏤空 5 齒撥輪", 1, (232, 106, 66), "正放 0 支撐｜5 扇窗＋10 圓孔減重＋星輪 Z9.7 避撞"),
    (3, "P7", "側入 C 扣階梯連桿", 8, (116, 198, 157), "平放需局部支撐｜真喉寬 6.70 mm (深切至 Y-1.2)＋長孔"),
    (4, "P6", "環槽防拔兩階載盤", 8, (237, 231, 220), "倒置杯口貼床｜≥1.3 mm 平環＋R21.7–23.1 平座＋實底"),
    (5, "P1b", "減重斜切上外框", 1, (119, 156, 171), "正放｜扣位局部外擴 2.2 mm＋Z15.4 齊平防拔＋無退化面"),
    (6, "P5", "雙長彈臂裝配門內蓋", 1, (123, 104, 166), "倒置純平貼床 0 支撐｜雙 42 mm 長彈臂門＋正交修窄扣腳"),
]

PRINT_GUIDE = [
    {"part": "P1a_lower_base.stl", "qty": 1, "orientation": "正放（底板貼床 Z=0）", "supports": "免支撐（背擋 >58° 斜坡，側扣與底窗皆可無支撐直印）"},
    {"part": "P1b_upper_track_deck.stl", "qty": 1, "orientation": "正放（底面 Z=0）", "supports": "內壓唇具 3 mm 懸伸與側扣槽，建議僅開「僅接觸列印板」局部輕支撐"},
    {"part": "P2_front_wheel_5star.stl", "qty": 1, "orientation": "正放（撥輪底面貼床 Z=0）", "supports": "免支撐"},
    {"part": "P5_flush_cover_inverted.stl", "qty": 1, "orientation": "倒置（純平頂面朝下貼床 Z=0）", "supports": "免支撐（扣腳朝上無大懸伸）"},
    {"part": "P6_integral_tray_inverted.stl", "qty": 8, "orientation": "倒置（1.3 mm 平杯口朝下貼床 Z=0）", "supports": "杯內天花用僅接觸床面支撐；T 頭 3 mm 肩用可側拆局部支撐（禁碰環槽）"},
    {"part": "P7_cclip_link.stl", "qty": 8, "orientation": "平放（低端底面貼床 Z=0）", "supports": "斜橋與高端 1.4 mm 落差需局部支撐（避開孔壁與 C 扣口）"},
    {"part": "test_plate_v14.stl", "qty": 1, "orientation": "依各自正式方向貼床 Z=0 排盤", "supports": "依各試片對應之正式件支撐策略切片列印，實測放行後再印整機"},
]


def round_2d(cs: m3d.CrossSection, r: float) -> m3d.CrossSection:
    return cs.offset(-r, m3d.JoinType.Round).offset(r, m3d.JoinType.Round)


def revolve_profile(pts_rz: list[tuple[float, float]], segs: int = 56) -> m3d.Manifold:
    return m3d.Manifold.revolve(m3d.CrossSection([pts_rz]), segs)


def stadium_cs(r: float, center_dist: float, segs: int = 56) -> m3d.CrossSection:
    half_c = center_dist / 2.0
    pts = []
    for i in range(segs + 1):
        a = math.pi * i / segs
        pts.append((r * math.cos(a), half_c + r * math.sin(a)))
    for i in range(segs + 1):
        a = math.pi + math.pi * i / segs
        pts.append((r * math.cos(a), -half_c + r * math.sin(a)))
    return m3d.CrossSection([pts])


def outer_shell_cs(r_out: float = R_OUT, corner_r: float = 4.0) -> m3d.CrossSection:
    """純凸外殼 2D 輪廓 (側扣局部外擴於建立本體後另行貼合，避免凹角被凸包填平)"""
    raw = (
        stadium_cs(r_out, CENTER_DIST, segs=64)
        + m3d.CrossSection.square([r_out * 2.0, r_out], center=False).translate([-r_out, Y_REAR])
    ) ^ m3d.CrossSection.square([300.0, 400.0], center=False).translate([-150.0, FRONT_WALL_Y])
    return round_2d(raw, corner_r)


def add_snap_ears(solid: m3d.Manifold, z0: float, z1: float, bot_c: float, top_c: float) -> m3d.Manifold:
    """於四處側扣區 (sy=±24) 局部外擴 2.2 mm 凸耳，確保卡扣內外均保有 >=1.6 mm 壁厚"""
    out = solid
    for sx in (-1.0, 1.0):
        for sy in SNAP_SIDE_Y:
            ear_cs = round_2d(
                m3d.CrossSection.square([5.6, 13.0], center=True).translate([sx * (R_OUT - 0.1), sy]),
                1.8,
            )
            out = out + chamfered_extrude_2d(ear_cs, z0, z1, bot_c=bot_c, top_c=top_c)
    return out


def chamfered_extrude_2d(cs: m3d.CrossSection, z0: float, z1: float, bot_c: float = 0.0, top_c: float = 0.0) -> m3d.Manifold:
    """以精確單圈輪廓點 hull_points 建立無零面積面的 45° 倒角凸實體"""
    poly_mid = cs.to_polygons()[0]
    pts = []
    if bot_c > 0.0:
        poly_b = cs.offset(-bot_c, m3d.JoinType.Round).to_polygons()[0]
        pts.extend([[p[0], p[1], z0] for p in poly_b])
        pts.extend([[p[0], p[1], z0 + bot_c] for p in poly_mid])
    else:
        pts.extend([[p[0], p[1], z0] for p in poly_mid])

    if top_c > 0.0:
        poly_t = cs.offset(-top_c, m3d.JoinType.Round).to_polygons()[0]
        pts.extend([[p[0], p[1], z1 - top_c] for p in poly_mid])
        pts.extend([[p[0], p[1], z1] for p in poly_t])
    else:
        pts.extend([[p[0], p[1], z1] for p in poly_mid])
    return m3d.Manifold.hull_points(pts)


def chamfered_bore_cone(z_edge: float, r_bore: float, c: float, top_side: bool = True) -> m3d.Manifold:
    r_in = max(0.2, r_bore - 0.15)
    c_in = r_bore - r_in
    if top_side:
        return m3d.Manifold.cylinder(c + c_in + 0.3, r_in, r_bore + c + 0.3, circular_segments=41).translate(
            [0.0, 0.0, z_edge - c - c_in]
        )
    return m3d.Manifold.cylinder(c + c_in + 0.3, r_bore + c + 0.3, r_in, circular_segments=41).translate(
        [0.0, 0.0, z_edge - 0.3]
    )


def sector_window_cs(r_in: float, r_out: float, a0_deg: float, a1_deg: float, fil_r: float = 3.0) -> m3d.CrossSection:
    pts = []
    n = 12
    for i in range(n + 1):
        a = math.radians(a0_deg + (a1_deg - a0_deg) * i / n)
        pts.append((r_out * math.cos(a), r_out * math.sin(a)))
    for i in range(n + 1):
        a = math.radians(a1_deg - (a1_deg - a0_deg) * i / n)
        pts.append((r_in * math.cos(a), r_in * math.sin(a)))
    return round_2d(m3d.CrossSection([pts]), fil_r)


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


def solve_8_chain_positions(s0: float) -> tuple[list[tuple[float, float]], float]:
    pts = [racetrack_pt(s0)]
    sc = s0
    for _ in range(7):
        lo, hi = sc + 40.0, sc + 65.0
        x0, y0 = racetrack_pt(sc)
        for _ in range(36):
            mid = 0.5 * (lo + hi)
            x1, y1 = racetrack_pt(mid)
            if math.hypot(x1 - x0, y1 - y0) < L_PITCH:
                lo = mid
            else:
                hi = mid
        sc = 0.5 * (lo + hi)
        pts.append(racetrack_pt(sc))
    d_close = math.hypot(pts[0][0] - pts[-1][0], pts[0][1] - pts[-1][1])
    return pts, d_close - L_PITCH


def build_p1a_lower_base(lightweight: bool = True) -> m3d.Manifold:
    """P1a: 底窓減重＋Y43/62 扣座＋Y28.5 斜坡背擋＋外移 1.7 mm 帶 45° 導入扣臂"""
    outer_2d = outer_shell_cs(R_OUT, 4.0)
    base = chamfered_extrude_2d(outer_2d, 0.0, P1A_TOP_Z, bot_c=0.8, top_c=0.35)
    base = add_snap_ears(base, 0.0, P1A_TOP_Z, bot_c=0.8, top_c=0.35)

    cav_f = m3d.Manifold.cylinder(14.0, 75.5, circular_segments=72).translate([0.0, Y_FRONT, BASE_THICK])
    cav_r = m3d.Manifold.cylinder(14.0, 55.5, circular_segments=64).translate([0.0, Y_REAR, BASE_THICK])
    cav_mid = m3d.Manifold.cube([111.0, CENTER_DIST, 14.0], center=False).translate([-55.5, Y_FRONT, BASE_THICK])
    base = base - (cav_f + cav_r + cav_mid)

    front_win_2d = round_2d(m3d.CrossSection.square([88.0, 80.0], center=False).translate([-44.0, Y_FRONT - 80.0]), 2.0)
    base = base - m3d.Manifold.extrude(front_win_2d, 13.0).translate([0.0, 0.0, 3.0])

    if lightweight:
        cut_cs = m3d.CrossSection()
        for a0, a1 in [(20.0, 74.0), (106.0, 160.0), (198.0, 248.0), (292.0, 342.0)]:
            cut_cs = cut_cs + sector_window_cs(20.0, 54.0, a0, a1, 3.0).translate([0.0, Y_FRONT])
        cut_cs = (
            cut_cs
            + round_2d(m3d.CrossSection.square([30.0, 26.0], center=False).translate([-46.0, 0.0]), 3.0)
            + round_2d(m3d.CrossSection.square([22.0, 26.0], center=False).translate([20.0, -8.0]), 3.0)
            + round_2d(m3d.CrossSection.square([26.0, 24.0], center=False).translate([-42.0, 44.0]), 3.0)
            + round_2d(m3d.CrossSection.square([24.0, 24.0], center=False).translate([18.0, 46.0]), 3.0)
        )
        base = base - m3d.Manifold.extrude(cut_cs, BASE_THICK + 1.0).translate([0.0, 0.0, -0.5])

    front_axle = revolve_profile([
        (0.0, BASE_THICK - 0.5),
        (11.0, BASE_THICK - 0.5),
        (11.0, WHEEL_Z0 - 0.15),
        (10.8, WHEEL_Z0),
        (AXLE_D / 2.0, WHEEL_Z0),
        (AXLE_D / 2.0, 15.8),
        (AXLE_D / 2.0 - 0.4, 16.2),
        (0.0, 16.2),
    ], 48).translate([0.0, Y_FRONT, 0.0])
    base = base + front_axle

    for sy in SNAP_Y_LIST:
        boss = revolve_profile([
            (4.2, BASE_THICK - 0.2),
            (7.5, BASE_THICK - 0.2),
            (7.5, 14.95),
            (7.1, 15.35),
            (4.2, 15.35),
        ], 36).translate([0.0, sy, 0.0])
        base = base + boss
        through = m3d.Manifold.cylinder(6.0, 4.2, circular_segments=36).translate([0.0, sy, 1.5])
        rel_cbore = m3d.Manifold.cylinder(3.2, 6.6, circular_segments=36).translate([0.0, sy, -0.2])
        base = base - through - rel_cbore

    # 修正 2：背擋鎖座前緣由 Y22.4 退回 Y28.5 (斜坡 >58° 免支撐且不撞 P2 降入)
    gate_post = m3d.Manifold.cube([5.2, 5.3, 14.9], center=False).translate([28.5, 33.5, BASE_THICK - 0.2])
    gate_rib = m3d.Manifold.hull(
        m3d.Manifold.cube([5.2, 5.3, 10.5], center=False).translate([28.5, 33.5, 7.2])
        + m3d.Manifold.cube([5.2, 10.3, 2.3], center=False).translate([28.5, 28.5, 15.4])
    )
    base = base + gate_post + gate_rib

    # 修正 5 + 複審：側扣臂外移 1.7 mm、內側修薄 0.5 mm (臂厚 1.3 mm: 75.5..76.8) 並下開減壓縫延長可彎段至 Z12.0
    for sx in (-1.0, 1.0):
        for sy in SNAP_SIDE_Y:
            cx_arm = sx * (R_OUT - 3.3 + 1.7)  # ±75.9
            x_outer_arm = cx_arm + sx * 0.9    # ±76.8
            x_inner_arm = cx_arm - sx * 0.4    # ±75.5 (內側修薄 0.5 mm, 總臂厚 1.3 mm)
            x0_a, x1_a = min(x_inner_arm, x_outer_arm), max(x_inner_arm, x_outer_arm)
            arm = m3d.Manifold.cube([x1_a - x0_a, 5.6, 8.4], center=False).translate([x0_a, sy - 2.8, 12.0])
            slot_inner = m3d.Manifold.cube([1.0, 7.2, 2.8], center=False).translate(
                [x_inner_arm - (1.0 if sx > 0 else 0.0), sy - 3.6, 12.0]
            )
            slot_fb = (
                m3d.Manifold.cube([2.4, 0.8, 2.8], center=False).translate([x0_a - (0.9 if sx > 0 else 0.1), sy - 3.6, 12.0])
                + m3d.Manifold.cube([2.4, 0.8, 2.8], center=False).translate([x0_a - (0.9 if sx > 0 else 0.1), sy + 2.8, 12.0])
            )
            base = base - slot_inner - slot_fb
            x_in_hook = cx_arm + (0.6 if sx > 0 else -0.6)
            x_out_hook = cx_arm + (1.8 if sx > 0 else -1.8)  # 鉤尖 ±77.7，含臂總寬 2.2 < 2.4 mm 槽寬
            pts_hook = [
                (x_in_hook, 18.2),
                (x_out_hook, 18.2),
                (x_out_hook, 18.7),
                (x_in_hook, 19.6),
            ]
            if sx < 0:
                pts_hook = [(x_out_hook, 18.2), (x_in_hook, 18.2), (x_in_hook, 19.6), (x_out_hook, 18.7)]
            hook = m3d.Manifold.extrude(m3d.CrossSection([pts_hook]), 5.6).rotate([90.0, 0.0, 0.0]).translate([0.0, sy + 2.8, 0.0])
            base = base + arm + hook
    return base


def build_p2_front_wheel_5star(lightweight: bool = True) -> m3d.Manifold:
    """P2: 5 扇形省料窗＋10 圓孔減重撥輪 ＋ 5 齒開放星輪 (Z=9.7)"""
    n_waves = 36
    n_pts = n_waves * 6
    pts = []
    for i in range(n_pts):
        ang = 2.0 * math.pi * i / n_pts
        r = 73.0 - 1.5 * (0.5 - 0.5 * math.cos(n_waves * ang))
        pts.append((r * math.cos(ang), r * math.sin(ang)))
    wheel_cs = m3d.CrossSection([pts]) - m3d.CrossSection.circle(GEAR_BORE_D / 2.0, 36)
    h_w = SPROCKET_Z0 - WHEEL_Z0
    wheel = m3d.Manifold.extrude(wheel_cs, h_w + 0.1).translate([0.0, 0.0, WHEEL_Z0 - 0.05])
    chamfer_hull = revolve_profile([
        (GEAR_BORE_D / 2.0 - 0.5, WHEEL_Z0),
        (72.2, WHEEL_Z0),
        (73.2, WHEEL_Z0 + 0.8),
        (73.2, SPROCKET_Z0 - 0.8),
        (72.2, SPROCKET_Z0),
        (GEAR_BORE_D / 2.0 - 0.5, SPROCKET_Z0),
    ], 73)
    wheel = (wheel ^ chamfer_hull) - chamfered_bore_cone(WHEEL_Z0, GEAR_BORE_D / 2.0, 0.4, top_side=False)

    root_cs = m3d.CrossSection.circle(36.0, 64)
    teeth_cs = m3d.CrossSection()
    for k in range(5):
        ang = 36.0 + 72.0 * k
        t_pts = [(34.5, -5.0), (43.0, -3.8), (49.2, -2.0), (49.2, 2.0), (43.0, 3.8), (34.5, 5.0)]
        teeth_cs = teeth_cs + round_2d(m3d.CrossSection([t_pts]), 1.0).rotate(ang)
    sp_2d = (root_cs + teeth_cs) - m3d.CrossSection.circle(GEAR_BORE_D / 2.0, 36)
    h_s = SPROCKET_Z1 - SPROCKET_Z0 + 0.1
    sp = m3d.Manifold.extrude(sp_2d, h_s + 0.1).translate([0.0, 0.0, -0.05])
    bev = revolve_profile([
        (GEAR_BORE_D / 2.0 - 0.5, 0.0),
        (50.5, 0.0),
        (50.5, h_s - 0.4),
        (48.8, h_s),
        (GEAR_BORE_D / 2.0 - 0.5, h_s),
    ], 73)
    sp = (sp ^ bev) - chamfered_bore_cone(h_s, GEAR_BORE_D / 2.0, 0.4, top_side=True)
    full = wheel + sp.translate([0.0, 0.0, SPROCKET_Z0 - 0.1])

    if lightweight:
        win_cs = m3d.CrossSection()
        for k in range(5):
            ang_mid = 72.0 * k
            win_cs = win_cs + sector_window_cs(15.5, 31.5, ang_mid - 20.0, ang_mid + 20.0, 2.5)
        for k in range(10):
            ang_r = math.radians(18.0 + 36.0 * k)
            win_cs = win_cs + m3d.CrossSection.circle(5.5, 24).translate([59.5 * math.cos(ang_r), 59.5 * math.sin(ang_r)])
        full = full - m3d.Manifold.extrude(win_cs, 12.0).translate([0.0, 0.0, 1.0])
    return full


def build_p7_cclip_slotted_link(throat_w: float = 6.70) -> m3d.Manifold:
    """P7: 修正 3 側入 C 扣有效喉寬（內端深切至 Y=-1.2，最窄截面精確為 6.70 / 6.85 mm）＋ 閉合短長孔"""
    z_lo0, z_lo1 = 10.50, 11.70
    z_hi0, z_hi1 = 11.90, 13.10

    r_col_lo = 7.4
    r_hole_lo = 3.8
    throat_half = throat_w / 2.0
    r_hole_hi = 4.55
    x_slot0 = L_PITCH - 0.5
    x_slot1 = L_PITCH + 3.1

    left_outer = (
        m3d.CrossSection.circle(r_col_lo, 36)
        + m3d.CrossSection.square([23.0, 10.0], center=False).translate([0.0, -5.0])
    )
    # 內端延伸至 Y=-1.2 越過圓孔最寬腰部，並對入口轉角加 R0.4 圓角過渡
    c_cut_raw = m3d.CrossSection([[
        (-throat_half, -1.2),
        (-throat_half, -5.2),
        (-4.8, -8.4),
        (4.8, -8.4),
        (throat_half, -5.2),
        (throat_half, -1.2),
    ]])
    c_cut = round_2d(c_cut_raw, 0.4)
    relief_l = round_2d(m3d.CrossSection.square([1.2, 4.0], center=False).translate([-6.4, -2.5]), 0.4)
    relief_r = round_2d(m3d.CrossSection.square([1.2, 4.0], center=False).translate([5.2, -2.5]), 0.4)
    left_cut = m3d.CrossSection.circle(r_hole_lo, 32) + c_cut + relief_l + relief_r
    left_part = m3d.Manifold.extrude(left_outer - left_cut, z_lo1 - z_lo0).translate([0.0, 0.0, z_lo0])

    bridge_a = m3d.Manifold.extrude(m3d.CrossSection.square([3.0, 10.0], center=False).translate([21.0, -5.0]), z_lo1 - z_lo0).translate([0.0, 0.0, z_lo0])
    bridge_b = m3d.Manifold.extrude(m3d.CrossSection.square([3.0, 10.0], center=False).translate([29.0, -5.0]), z_hi1 - z_hi0).translate([0.0, 0.0, z_hi0])
    bridge = m3d.Manifold.hull(bridge_a + bridge_b)

    right_outer = (
        m3d.CrossSection.circle(r_col_lo, 32).translate([x_slot0, 0.0])
        + m3d.CrossSection.circle(r_col_lo, 32).translate([x_slot1, 0.0])
        + m3d.CrossSection.square([x_slot1 - 30.0, 10.0], center=False).translate([30.0, -5.0])
        + m3d.CrossSection.square([x_slot1 - x_slot0, 2.0 * r_col_lo], center=False).translate([x_slot0, -r_col_lo])
    )
    right_hole = (
        m3d.CrossSection.circle(r_hole_hi, 28).translate([x_slot0, 0.0])
        + m3d.CrossSection.circle(r_hole_hi, 28).translate([x_slot1, 0.0])
        + m3d.CrossSection.square([x_slot1 - x_slot0, 2.0 * r_hole_hi], center=False).translate([x_slot0, -r_hole_hi])
    )
    right_part = m3d.Manifold.extrude(right_outer - right_hole, z_hi1 - z_hi0).translate([0.0, 0.0, z_hi0])
    return left_part + bridge + right_part


def build_p6_integral_tray() -> m3d.Manifold:
    """P6: 修正 6 倒印 >=1.3 mm 平口環＋Ø45 平座 (R21.7..23.1)＋2.8 mm 實底＋Ø7.2 環槽"""
    r_pin = PIN_DRIVE_D / 2.0       # 4.3
    r_grv = GROOVE_D / 2.0          # 3.6
    r_th = THEAD_D / 2.0            # 7.5
    r_neck = NECK_D / 2.0           # 4.5
    r_out = TRAY_OD / 2.0           # 25.5
    r_up = TRAY_UPPER_ID / 2.0      # 23.1
    r_lo = TRAY_LOWER_ID / 2.0      # 21.4
    z_top = TRAY_Z0 + 14.8          # 33.0
    z_floor = TRAY_Z0 + 2.8         # 21.0 (完整 2.8 mm 實底)

    pts_cw = [
        (0.0, z_floor),
        (r_lo - 0.4, z_floor),
        (r_lo, z_floor + 0.4),
        (r_lo, TRAY_Z0 + 6.4),      # Z=24.6
        (21.7, TRAY_Z0 + 6.9),      # Z=25.1，R21.7..23.1 全平面供 Ø45 (R22.5) 穩坐
        (r_up, TRAY_Z0 + 6.9),
        (r_up, z_top - 0.6),        # 32.4
        (r_up + 0.6, z_top),        # 23.7, 33.0
        (r_out - 0.5, z_top),       # 25.0, 33.0 (1.3 mm 寬平環供倒印穩固貼床)
        (r_out, z_top - 0.5),       # 25.5, 32.5
        (r_out, TRAY_Z0 + 0.6),
        (r_out - 0.6, TRAY_Z0),
        (r_neck, TRAY_Z0),
        (r_neck, 15.0),
        (r_th, 15.0),
        (r_th, 13.8),
        (r_th - 0.4, 13.4),
        (r_pin, 13.4),
        (r_pin, 11.85),
        (r_grv, 11.85),
        (r_grv, 10.40),
        (r_pin, 10.40),
        (r_pin, 7.7),
        (r_pin - 0.4, 7.3),
        (0.0, 7.3),
    ]
    return revolve_profile(pts_cw[::-1], 56)


def build_p1b_upper_track_deck(lightweight: bool = True) -> m3d.Manifold:
    """P1b: 修正 5 單圈 Z14.9 hull_points 消除退化面＋側扣局部外擴壁厚 >=1.6 mm＋Z15.4 齊平外唇"""
    outer_2d = outer_shell_cs(R_OUT, 4.0)
    slope_deg = math.degrees(math.atan2(WALL_H_REAR - WALL_H_FRONT, REAR_MAX_Y - FRONT_WALL_Y))
    cos_s = math.cos(math.radians(slope_deg))

    def to_slope_frame(cs_2d: m3d.CrossSection, z_front: float, h: float = 0.1) -> m3d.Manifold:
        cs_local = cs_2d.translate([0.0, -FRONT_WALL_Y]).scale([1.0, 1.0 / cos_s])
        return m3d.Manifold.extrude(cs_local, h).rotate([slope_deg, 0.0, 0.0]).translate([0.0, FRONT_WALL_Y, z_front])

    # 以外輪廓單圈點集構建完整斜切外凸包，徹底消除 0.05 薄片生成的 3 個共線退化面
    poly0 = outer_2d.offset(-0.5, m3d.JoinType.Round).to_polygons()[0]
    poly1 = outer_2d.to_polygons()[0]
    pts_bot = np.array([[p[0], p[1], P1B_BOT_Z] for p in poly0] + [[p[0], p[1], P1B_BOT_Z + 0.5] for p in poly1], dtype=np.float64)
    v_mid = np.asarray(to_slope_frame(outer_2d, WALL_H_FRONT - 1.0, 0.1).to_mesh().vert_properties[:, :3], dtype=np.float64)
    v_top = np.asarray(to_slope_frame(outer_2d.offset(-1.0, m3d.JoinType.Round), WALL_H_FRONT, 0.1).to_mesh().vert_properties[:, :3], dtype=np.float64)
    all_hull_pts = np.vstack([pts_bot, v_mid, v_top])
    clip_bot = m3d.Manifold.cube([260.0, 360.0, 80.0], center=False).translate([-130.0, -160.0, P1B_BOT_Z])
    deck = m3d.Manifold.hull_points(all_hull_pts.tolist()) ^ clip_bot

    track_cs = stadium_cs(R_TRACK, CENTER_DIST, segs=64)
    deck = deck - m3d.Manifold.extrude(track_cs, 45.0).translate([0.0, 0.0, P1B_DECK_TOP_Z])
    in_chamfer = m3d.Manifold.batch_hull([
        to_slope_frame(track_cs, WALL_H_FRONT - 1.0, 0.1),
        to_slope_frame(stadium_cs(R_TRACK + 1.0, CENTER_DIST, segs=64), WALL_H_FRONT, 3.0),
    ])
    deck = deck - in_chamfer

    slot_outer = stadium_cs(R_MID + SLOT_W / 2.0, CENTER_DIST, segs=64)
    thead_clear = stadium_cs(R_MID + THEAD_D / 2.0 + 0.6, CENTER_DIST, segs=64)
    deck = deck - m3d.Manifold.extrude(slot_outer, 4.5).translate([0.0, 0.0, P1B_BOT_Z - 0.2])
    deck = deck - m3d.Manifold.extrude(thead_clear, 1.2).translate([0.0, 0.0, P1B_BOT_Z - 0.2])

    tri_r = round_2d(m3d.CrossSection([[(52.0, 113.0), (72.5, 92.5), (72.5, 113.0)]]), 2.0)
    tri_l = round_2d(m3d.CrossSection([[(-72.5, 92.5), (-52.0, 113.0), (-72.5, 113.0)]]), 2.0)
    z_tri0 = (P1B_BOT_Z + 3.5) if lightweight else (P1B_DECK_TOP_Z + 12.0)
    deck = deck - m3d.Manifold.extrude(tri_r + tri_l, 45.0).translate([0.0, 0.0, z_tri0])

    # 側扣局部外擴凸耳與槽外移 1.7 mm (center ±75.9)，內壁厚 >=1.7 mm、外壁厚 >=1.7 mm
    deck = add_snap_ears(deck, P1B_BOT_Z, P1B_BOT_Z + 11.5, bot_c=0.5, top_c=0.8)
    for sx in (-1.0, 1.0):
        for sy in SNAP_SIDE_Y:
            cx_slot = sx * (R_OUT - 3.3 + 1.7)
            pock = m3d.Manifold.cube([2.4, 6.2, 6.6], center=False).translate([cx_slot - 1.2, sy - 3.1, 14.2])
            catch_x0 = cx_slot + (0.8 if sx > 0 else -1.9)
            catch = m3d.Manifold.cube([1.1, 6.2, 2.2], center=False).translate([catch_x0, sy - 3.1, 18.0])
            deck = deck - pock - catch
    return deck


def build_p5_flush_snap_cover(lightweight: bool = True) -> m3d.Manifold:
    """P5: 修正 4 雙 42 mm 長平行彈臂裝配門＋取消右淺槽＋正交修窄 (<=7.8 mm) 分叉穿扣腳"""
    r_in_lip = R_MID - SLOT_W / 2.0  # 40.9 mm
    cover_cs = stadium_cs(r_in_lip, CENTER_DIST, segs=64)
    cover = chamfered_extrude_2d(cover_cs, 15.4, P1B_DECK_TOP_Z, bot_c=0.35, top_c=0.5)

    # 只保留左側背面淺槽，取消右側淺槽以保雙長彈臂剛性與門後強度
    if lightweight:
        pock_l = round_2d(m3d.CrossSection.square([17.0, 52.0], center=False).translate([-31.0, -24.0]), 3.0)
        cover = cover - m3d.Manifold.extrude(pock_l, 1.2).translate([0.0, 0.0, 15.0])

    # 雙長平行彈臂裝配門：門頭 (x=34.4..40.9, y=20..39.5) 由兩根長 ~42 mm (y=-22..+20)、厚 1.35 mm 平行彈臂懸吊
    # 內側退讓槽 (x=28.0..34.4, y=-20..+39.5) 提供 >=5.8 mm 均勻退讓；兩臂間切開 2.2 mm 釋放槽 (x=36.0..39.4, y=-22..+20)
    gate_cut = (
        round_2d(m3d.CrossSection.square([6.4, 59.5], center=False).translate([28.0, -20.0]), 0.8)
        + m3d.CrossSection.square([13.5, 1.2], center=False).translate([28.0, 38.5])
        + round_2d(m3d.CrossSection.square([3.6, 42.0], center=False).translate([35.8, -22.0]), 0.9)
    )
    cover = cover - m3d.Manifold.extrude(gate_cut, 3.4).translate([0.0, 0.0, 15.0])

    front_pocket = m3d.Manifold.cylinder(1.4, AXLE_D / 2.0 + 0.25, circular_segments=36).translate([0.0, Y_FRONT, 15.2])
    cover = cover - front_pocket

    # 分叉穿扣腳：在不可壓縮的 Y 正交方向修窄至 7.6 mm (<= 8.0 < Ø8.4)，只在 X 可壓方向留倒鉤
    for sy in SNAP_Y_LIST:
        pin_rev = revolve_profile([
            (0.0, 1.9),
            (3.4, 1.9),
            (4.9, 2.5),
            (4.9, 2.9),
            (4.0, 2.9),
            (4.0, 15.6),
            (0.0, 15.6),
        ], 36).translate([0.0, sy, 0.0])
        ortho_trim = m3d.Manifold.cube([12.0, 7.6, 16.0], center=True).translate([0.0, sy, 8.5])
        split_slot = m3d.Manifold.cube([2.2, 12.0, 9.5], center=False).translate([-1.1, sy - 6.0, 1.7])
        cover = cover + ((pin_rev ^ ortho_trim) - split_slot)
    return cover


def build_test_plate_coupons(p1a: m3d.Manifold, p1b: m3d.Manifold, p5: m3d.Manifold, p2_raw: m3d.Manifold, p6_print: m3d.Manifold) -> m3d.Manifold:
    """Codex 審查建議完整試印盤：2×P6 + 2×P7 + 真門雙唇開放座 + P5分叉扣/沉孔 + P1a/P1b側扣 + P2兩齒扇段"""
    def crop(m: m3d.Manifold, x0: float, x1: float, y0: float, y1: float, z0: float = -1.0, z1: float = 60.0) -> m3d.Manifold:
        return m ^ m3d.Manifold.cube([x1 - x0, y1 - y0, z1 - z0], center=False).translate([x0, y0, z0])

    def flat(m: m3d.Manifold, flip_x: bool = False) -> m3d.Manifold:
        m2 = m.rotate([180.0, 0.0, 0.0]) if flip_x else m
        bb = m2.bounding_box()
        return m2.translate([-0.5 * (bb[0] + bb[3]), -0.5 * (bb[1] + bb[4]), -bb[2]])

    # Row 1 (Top): 兩顆倒置 P6 + 可裝入配對底座之真彈臂門截段 + 1:1 雙唇定位測試座 + 背擋鎖銷試片
    p6_a = p6_print.translate([-66.0, 56.0, 0.0])
    p6_b = p6_print.translate([-6.0, 56.0, 0.0])
    p5_gate_coupon = flat(crop(p5, 22.0, 41.2, -24.0, 44.0, 15.0, 19.0), flip_x=True).translate([36.0, 54.0, 0.0])

    # 1:1 配對外唇定位底座：左擋止口 (-24.5..-22.0) + P5 定位台階 + 背擋插槽 + 下腔 x0=-8.6 (寬 22.2 至 13.6) + Z15.4 外唇
    outer_lip_blk = chamfered_extrude_2d(round_2d(m3d.CrossSection.square([47.0, 72.0], center=True), 2.0).translate([0.5, 0.0]), 0.0, 18.0, bot_c=0.4, top_c=0.4)
    # P5 截段置放槽 (-22.0..+7.4, Z15.4..18.5)，留左側 -23.0..-22.0 止口擋邊定位
    outer_lip_blk = outer_lip_blk - m3d.Manifold.cube([29.4, 74.0, 4.0], center=False).translate([-22.0, -37.0, 15.4])
    # 下腔 Z2.4..15.4 改從 X-8.6 起至 +13.6 (寬 22.2 mm)，確保 Ø15 頭在開門 (-0.5) 與閉合落座 (+2.3) 均無干涉
    outer_lip_blk = outer_lip_blk - m3d.Manifold.cube([22.2, 74.0, 13.0], center=False).translate([-8.6, -37.0, 2.4])
    # 左台階背擋插銷定位槽 (x=-16.0..-9.8, y=11.8..30.0, Z=4.0..15.6)，供 P1a 背擋鎖銷試片直插鎖定
    outer_lip_blk = outer_lip_blk - m3d.Manifold.cube([6.2, 18.2, 11.8], center=False).translate([-16.0, 11.8, 4.0])

    # 治具真實穿入/落座/鎖死/防拔驗證斷言
    p6_open = build_p6_integral_tray().translate([-0.5, 20.0, 0.0])
    p6_seated = build_p6_integral_tray().translate([2.3, 20.0, 0.0])
    assert float((p6_open ^ outer_lip_blk).volume()) < 1e-3, "治具開門穿入干涉 P6"
    assert float((p6_seated ^ outer_lip_blk).volume()) < 1e-3, "治具落座干涉 P6"
    assert float((p6_seated.translate([0.0, 0.0, 1.8]) ^ outer_lip_blk).volume()) > 10.0, "治具外唇防拔重疊不足"
    plug_raw = crop(p1a, 28.5, 33.7, 22.4, 38.8, 4.5, 17.7).translate([-44.0, -10.0, 0.0])
    assert float((plug_raw ^ outer_lip_blk).volume()) < 1e-3, "治具背擋插槽干涉鎖銷"

    slot_jig = flat(outer_lip_blk).translate([76.0, 54.0, 0.0])
    gate_lock_plug = flat(crop(p1a, 28.5, 33.7, 22.4, 38.8, 4.5, 17.7)).translate([109.0, 54.0, 0.0])

    # Row 2 (Mid): 兩款 C 扣 P7 + P5 分叉扣 + P1a 沉孔 + P1a/P1b 側扣配對
    p7_a = flat(build_p7_cclip_slotted_link(6.70)).translate([-54.0, 4.0, 0.0])
    p7_b = flat(build_p7_cclip_slotted_link(6.85)).translate([-54.0, -20.0, 0.0])
    p5_snap_pin = flat(crop(p5, -8.5, 8.5, 53.0, 71.0, 0.0, 19.0), flip_x=True).translate([8.0, -8.0, 0.0])
    p1a_snap_hole = flat(crop(p1a, -10.0, 10.0, 52.0, 72.0, 0.0, 16.0)).translate([38.0, -8.0, 0.0])
    p1a_side_clip = flat(crop(p1a, 68.0, 82.0, 15.0, 33.0, 0.0, 21.0)).translate([66.0, -8.0, 0.0])
    p1b_side_pock = flat(crop(p1b, 71.0, 82.0, 15.0, 33.0, 14.0, 27.0)).translate([92.0, -8.0, 0.0])

    # Row 3 (Bottom): P2 兩相鄰星齒＋波浪輪緣扇段 (從 0°..144° 避開圓孔邊緣切過實心區)
    p2_sector_cs = sector_window_cs(12.0, 75.0, 0.0, 144.0, 0.5)
    p2_sector = flat(p2_raw ^ m3d.Manifold.extrude(p2_sector_cs, 12.0)).translate([20.0, -64.0, 0.0])

    return m3d.Manifold.compose([
        p6_a, p6_b, p7_a, p7_b, p5_gate_coupon, slot_jig, gate_lock_plug,
        p5_snap_pin, p1a_snap_hole, p1a_side_clip, p1b_side_pock, p2_sector,
    ])


def measure_cclip_throat(p7: m3d.Manifold) -> float:
    """實測 P7 低端 C 扣在 Z=11.1 截面下入口最窄有效喉寬 (mm)"""
    sec = p7.slice(11.1)
    # 沿 x 掃描 y in [-5.5, -1.8]，找左右兩側邊界最短 X 跨距
    polys = sec.to_polygons()
    pts = np.vstack(polys)
    left_pts = pts[(pts[:, 0] < -0.5) & (pts[:, 0] > -4.5) & (pts[:, 1] >= -5.3) & (pts[:, 1] <= -1.2)]
    right_pts = pts[(pts[:, 0] > 0.5) & (pts[:, 0] < 4.5) & (pts[:, 1] >= -5.3) & (pts[:, 1] <= -1.2)]
    return float(right_pts[:, 0].min() - left_pts[:, 0].max())


def export_part_stl(name: str, m: m3d.Manifold, filename: str) -> dict:
    comps = m.decompose()
    assert len(comps) == 1, f"{name} 非單一實體: components={len(comps)}"
    tm = r11.b.manifold_to_trimesh(m)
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
        "file": f"Exports/v14/parts/{filename}",
        "watertight": True,
        "zero_area_faces": zero_area_faces,
        "volume_cm3": round(float(m.volume()) / 1000.0, 2),
        "dimensions_mm": {"x": round(dims[0], 2), "y": round(dims[1], 2), "z": round(dims[2], 2)},
        "fits_a1_bed_250mm": True,
    }


def place_flat_z0(m: m3d.Manifold, flip_x: bool = False) -> m3d.Manifold:
    m2 = m.rotate([180.0, 0.0, 0.0]) if flip_x else m
    bb = m2.bounding_box()
    return m2.translate([-0.5 * (bb[0] + bb[3]), -0.5 * (bb[1] + bb[4]), -bb[2]])


def main() -> None:
    t0 = time.time()
    p1a = build_p1a_lower_base(lightweight=True)
    p2_raw = build_p2_front_wheel_5star(lightweight=True)
    p2 = p2_raw.translate([0.0, Y_FRONT, 0.0])
    p7_unit = build_p7_cclip_slotted_link(throat_w=6.70)
    p7_loose = build_p7_cclip_slotted_link(throat_w=6.85)
    p6_unit = build_p6_integral_tray()
    p1b = build_p1b_upper_track_deck(lightweight=True)
    p5 = build_p5_flush_snap_cover(lightweight=True)

    # 1. 實測兩款 C 扣最窄有效喉寬 (必須 >= 6.65 且誤差 < 0.05 mm)
    w_std = measure_cclip_throat(p7_unit)
    w_loose = measure_cclip_throat(p7_loose)
    assert abs(w_std - 6.70) < 0.05, f"標準 C 扣有效喉寬偏差: {w_std}"
    assert abs(w_loose - 6.85) < 0.05, f"略鬆 C 扣有效喉寬偏差: {w_loose}"

    # 2. P2 從正上方降入 P1a (dz = 0..30 mm, 每 0.5 mm) 全程零干涉
    for dz in np.arange(0.0, 30.5, 0.5):
        vp2 = float((p2.translate([0.0, 0.0, float(dz)]) ^ p1a).volume())
        assert vp2 < 1e-3, f"P2 降入撞 P1a (dz={dz}): {vp2}"

    # 2b. P1b 側扣入扣測試：P1b 距終點 +2.0 mm，單側扣臂內縮 0.7 mm 必須零干涉
    for sx in (-1.0, 1.0):
        for sy in SNAP_SIDE_Y:
            arm_roi = p1a ^ m3d.Manifold.cube([6.0, 8.0, 10.0], center=True).translate([sx * 76.2, sy, 16.5])
            v_clip = float((arm_roi.translate([-sx * 0.7, 0.0, 0.0]) ^ p1b.translate([0.0, 0.0, 2.0])).volume())
            assert v_clip < 1e-3, f"側扣入扣過盈 sx={sx} sy={sy}: {v_clip}"

    # 3. 全週期 180 個起點（P7 對固定件）＋ 72 個 1° 齒相位（P2 兩齒交接對 P6 柱與 P7 連桿）
    total_len = 2.0 * CENTER_DIST + 2.0 * math.pi * R_MID
    signed_gaps = []
    p7_settled_unit = p7_unit.translate([0.0, 0.0, -0.2])
    p6_settled_unit = p6_unit.translate([0.0, 0.0, -0.2])
    fixed_asm = p1a + p1b + p5
    for idx in range(180):
        s0 = total_len * idx / 180.0
        pts_d, gap_d = solve_8_chain_positions(s0)
        signed_gaps.append(gap_d)
        assert gap_d > 0.0, f"s0={s0:.2f} 負閉合餘隙 {gap_d:.4f}"
        for k in range(8):
            x1, y1 = pts_d[k]
            x2, y2 = pts_d[(k + 1) % 8]
            ang_d = math.degrees(math.atan2(y2 - y1, x2 - x1))
            lnk_d = p7_settled_unit.rotate([0.0, 0.0, ang_d]).translate([x1, y1, 0.0])
            v_fix = float((lnk_d ^ fixed_asm).volume())
            assert v_fix < 1e-3, f"180 相位 sweep s0={s0:.2f} k={k} 連桿撞固定件: {v_fix}"

    for deg in range(72):
        pts_d, _ = solve_8_chain_positions(math.radians(float(deg)) * R_MID)
        p2_d = p2_raw.rotate([0.0, 0.0, float(deg)]).translate([0.0, Y_FRONT, 0.0])
        for k in range(8):
            x1, y1 = pts_d[k]
            x2, y2 = pts_d[(k + 1) % 8]
            ang_d = math.degrees(math.atan2(y2 - y1, x2 - x1))
            v_p = float((p2_d ^ p6_settled_unit.translate([x1, y1, 0.0])).volume())
            v_l = float((p2_d ^ p7_settled_unit.rotate([0.0, 0.0, ang_d]).translate([x1, y1, 0.0])).volume())
            assert v_p < 1e-3 and v_l < 1e-3, f"deg={deg} P2 齒交接干涉 k={k}: pin={v_p}, link={v_l}"

    pts8, _ = solve_8_chain_positions(0.0)
    links_asm, trays_asm = [], []
    for k in range(8):
        x, y = pts8[k]
        x2, y2 = pts8[(k + 1) % 8]
        ang = math.degrees(math.atan2(y2 - y, x2 - x))
        trays_asm.append((f"P6_tray_{k}", p6_unit.translate([x, y, 0.0])))
        links_asm.append((f"P7_link_{k}", p7_unit.rotate([0.0, 0.0, ang]).translate([x, y, 0.0])))

    for label, dz_drop in [("nominal", 0.0), ("gravity_settled", -0.2)]:
        asm_chk = (
            [("P1a", p1a), ("P2", p2), ("P1b", p1b), ("P5", p5)]
            + [(n, m.translate([0.0, 0.0, dz_drop])) for n, m in links_asm]
            + [(n, m.translate([0.0, 0.0, dz_drop])) for n, m in trays_asm]
        )
        for i in range(len(asm_chk)):
            for j in range(i + 1, len(asm_chk)):
                v = float((asm_chk[i][1] ^ asm_chk[j][1]).volume())
                assert v < 1e-3, f"{label} 組裝干涉 {asm_chk[i][0]} vs {asm_chk[j][0]}: {v}"

    tray_up = p6_unit.translate([pts8[0][0], pts8[0][1], 1.8])
    v_tray_outer = float((tray_up ^ p1b).volume())
    v_tray_inner = float((tray_up ^ p5).volume())
    assert v_tray_outer > 10.0 and v_tray_inner > 10.0
    v_p5_pull = float((p5.translate([0.0, 0.0, 1.0]) ^ p1a).volume())
    assert v_p5_pull > 10.0

    # 計算真實省料率
    vol_solid = (
        build_p1a_lower_base(lightweight=False).volume()
        + build_p2_front_wheel_5star(lightweight=False).volume()
        + build_p1b_upper_track_deck(lightweight=False).volume()
        + build_p5_flush_snap_cover(lightweight=False).volume()
        + 8.0 * p6_unit.volume()
        + 8.0 * p7_unit.volume()
    )
    vol_light = p1a.volume() + p2.volume() + p1b.volume() + p5.volume() + 8.0 * p6_unit.volume() + 8.0 * p7_unit.volume()
    saving_pct = round(100.0 * (vol_solid - vol_light) / vol_solid, 2)

    # 匯出 6 個正式零件 STL + 完整試印盤 STL
    p2_print = place_flat_z0(p2_raw, flip_x=False)
    p5_print = place_flat_z0(p5, flip_x=True)
    p6_print = place_flat_z0(p6_unit, flip_x=True)
    p7_print = place_flat_z0(p7_unit, flip_x=False)
    p1b_print = p1b.translate([0.0, 0.0, -P1B_BOT_Z])

    parts_report = {
        "P1a_lower_base": export_part_stl("P1a", p1a, "P1a_lower_base.stl"),
        "P1b_upper_track_deck": export_part_stl("P1b", p1b_print, "P1b_upper_track_deck.stl"),
        "P2_front_wheel_5star": export_part_stl("P2", p2_print, "P2_front_wheel_5star.stl"),
        "P5_flush_cover_inverted": export_part_stl("P5", p5_print, "P5_flush_cover_inverted.stl"),
        "P6_integral_tray_inverted": export_part_stl("P6", p6_print, "P6_integral_tray_inverted.stl"),
        "P7_cclip_link": export_part_stl("P7", p7_print, "P7_cclip_link.stl"),
    }

    test_plate_m = build_test_plate_coupons(p1a, p1b, p5, p2_raw, p6_print)
    test_tm = r11.b.manifold_to_trimesh(test_plate_m)
    assert test_tm.is_watertight
    test_plate_path = PARTS_DIR / "test_plate_v14.stl"
    test_tm.export(str(test_plate_path))
    test_rl = trimesh.load(str(test_plate_path), force="mesh")
    assert test_rl.is_watertight and int((test_rl.area_faces < 1e-8).sum()) == 0
    test_dims = (test_rl.bounds[1] - test_rl.bounds[0]).tolist()
    assert max(test_dims) <= A1_BED_LIMIT, f"試印盤超出 A1 床面: {test_dims}"

    asm_all_list = [p1a, p2, p1b, p5] + [m for _, m in trays_asm] + [m for _, m in links_asm]
    asm_stl_tm = r11.b.manifold_to_trimesh(m3d.Manifold.compose(asm_all_list))
    asm_stl_tm.export(str(EXPORT_DIR / "model.stl"))

    cache = {}
    for key, m_raw in [("P1a", p1a), ("P2", p2), ("P7", p7_unit), ("P6", p6_unit), ("P1b", p1b), ("P5", p5)]:
        tm = r11.b.manifold_to_trimesh(m_raw)
        cache[key] = (tm, r11.extract_crease_edges(tm, 24.0))
    col_map = {s[1]: s[4] for s in STEP_SPECS_V14}

    def mk_inst(name: str, key: str, dx: float = 0.0, dy: float = 0.0, dz: float = 0.0, rot_z: float = 0.0) -> dict:
        tm0, ed0 = cache[key]
        tm, ed = tm0.copy(), ed0.copy()
        if abs(rot_z) > 1e-6:
            c, s = math.cos(math.radians(rot_z)), math.sin(math.radians(rot_z))
            R = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
            tm.vertices = tm.vertices @ R.T
            if len(ed) > 0:
                ed = ed @ R.T
        shift = np.array([dx, dy, dz], dtype=np.float64)
        tm.vertices = tm.vertices + shift
        if len(ed) > 0:
            ed = ed + shift
        return {"name": name, "key": key, "color": col_map[key], "tm": tm, "edges": ed}

    asm_instances = [mk_inst("P1a", "P1a"), mk_inst("P2", "P2"), mk_inst("P1b", "P1b"), mk_inst("P5", "P5")]
    for k in range(8):
        x, y = pts8[k]
        x2, y2 = pts8[(k + 1) % 8]
        ang = math.degrees(math.atan2(y2 - y, x2 - x))
        asm_instances.append(mk_inst(f"P7_{k}", "P7", dx=x, dy=y, rot_z=ang))
        asm_instances.append(mk_inst(f"P6_{k}", "P6", dx=x, dy=y))
    r11.export_exploded_glb(asm_instances, EXPORT_DIR / "model.glb")

    DZ = {"P1a": 0.0, "P2": 32.0, "P7": 62.0, "P6": 96.0, "P1b": 152.0, "P5": 198.0}
    exp_instances = [
        mk_inst("P1a", "P1a", dz=DZ["P1a"]),
        mk_inst("P2", "P2", dz=DZ["P2"]),
        mk_inst("P1b", "P1b", dz=DZ["P1b"]),
        mk_inst("P5", "P5", dz=DZ["P5"]),
    ]
    for k in range(8):
        x, y = pts8[k]
        x2, y2 = pts8[(k + 1) % 8]
        ang = math.degrees(math.atan2(y2 - y, x2 - x))
        exp_instances.append(mk_inst(f"P7_{k}", "P7", dx=x, dy=y, dz=DZ["P7"], rot_z=ang))
        exp_instances.append(mk_inst(f"P6_{k}", "P6", dx=x, dy=y, dz=DZ["P6"]))
    r11.export_exploded_glb(exp_instances, EXPORT_DIR / "exploded.glb")

    cov_img, _ = r11.render_scene_ortho(asm_instances, np.array([0.62, -0.68, 0.39]), 1200, 900, margin_frac=0.08)
    cov_img.save(str(PREVIEW_DIR / "cover.png"))

    W, H, VIEW_W = 2000, 1400, 1260
    view_img, cam = r11.render_scene_ortho(exp_instances, np.array([0.62, -0.68, 0.39]), VIEW_W, H, margin_frac=0.10)
    canvas = Image.new("RGB", (W, H), (246, 248, 251))
    canvas.paste(view_img, (0, 0))
    draw = ImageDraw.Draw(canvas)
    draw.text((42, 28), f"SpiceSpin Flat-8 v14 — 聯合定版（6 種 / 20 件，省料 {saving_pct:.1f}%）", fill=(24, 33, 47), font=r11.load_font(34))
    draw.text((42, 74), "通過 180 相位全掃掠＋P2 降入＋C 扣真喉寬實測｜含完整雙盤雙扣公差試印盤", fill=(86, 98, 114), font=r11.load_font(20))

    w2p = cam["world_to_px"]
    for y_ax in (Y_FRONT, Y_REAR):
        pts_l = np.array([[0.0, y_ax, 0.0], [0.0, y_ax, 218.0]])
        lx, ly, _ = w2p(pts_l)
        r11.draw_dashed_line(draw, (float(lx[0]), float(ly[0])), (float(lx[1]), float(ly[1])), (130, 146, 168), width=2)

    mx01 = 0.5 * (pts8[0][0] + pts8[1][0])
    my01 = 0.5 * (pts8[0][1] + pts8[1][1])
    anchors = [
        {"step": 1, "pt": (R_OUT, 35.0, 8.0), "side": "right"},
        {"step": 2, "pt": (-73.0, Y_FRONT, 37.2), "side": "left"},
        {"step": 3, "pt": (mx01, my01, 74.0), "side": "right"},
        {"step": 4, "pt": (pts8[2][0] + 20.0, pts8[2][1], 122.0), "side": "right"},
        {"step": 5, "pt": (R_OUT, 35.0, 178.0), "side": "right"},
        {"step": 6, "pt": (28.0, 12.0, 215.0), "side": "right"},
    ]
    left_items, right_items = [], []
    for anc in anchors:
        px, py, _ = w2p(np.array([anc["pt"]]))
        item = {"step": anc["step"], "ax": float(px[0]), "ay": float(py[0])}
        (left_items if anc["side"] == "left" else right_items).append(item)
    for items in (left_items, right_items):
        items.sort(key=lambda d: d["ay"])
        for i in range(1, len(items)):
            if items[i]["ay"] - items[i - 1]["ay"] < 54:
                items[i]["ay"] = items[i - 1]["ay"] + 54

    f_badge = r11.load_font(20)
    col_step = {s[0]: s[4] for s in STEP_SPECS_V14}
    for items, bx, dx_end in ((left_items, 92.0, 22.0), (right_items, 1170.0, -22.0)):
        for it in items:
            by = it["ay"]
            col = col_step[it["step"]]
            draw.line([(it["ax"], it["ay"]), (bx + dx_end, by)], fill=(70, 82, 98), width=2)
            draw.ellipse([it["ax"] - 4, it["ay"] - 4, it["ax"] + 4, it["ay"] + 4], fill=(40, 48, 60))
            draw.ellipse([bx - 20, by - 20, bx + 20, by + 20], fill=col, outline=(255, 255, 255), width=3)
            txt = str(it["step"])
            tw, th = draw.textbbox((0, 0), txt, font=f_badge)[2:]
            tcol = (25, 32, 42) if sum(col) > 480 else (255, 255, 255)
            draw.text((bx - tw / 2, by - th / 2 - 2), txt, fill=tcol, font=f_badge)

    px0, py0, px1, py1 = 1275, 36, 1966, 1364
    draw.rounded_rectangle([px0, py0, px1, py1], radius=16, fill=(255, 255, 255), outline=(218, 224, 232), width=2)
    draw.text((px0 + 28, py0 + 26), "v14 省料定版與最佳列印方向（6 種 / 20 件）", fill=(24, 33, 47), font=r11.load_font(25))
    draw.text((px0 + 28, py0 + 66), f"整機較實心減重 {saving_pct:.1f}%（總體積 {vol_light/1000.0:.1f} cm³）", fill=(86, 98, 114), font=r11.load_font(18))
    draw.line([(px0 + 24, py0 + 104), (px1 - 24, py0 + 104)], fill=(230, 235, 242), width=2)

    y_cur, row_h = py0 + 132, 196
    f_num, f_name, f_desc = r11.load_font(22), r11.load_font(25), r11.load_font(19)
    for step, code, title, qty, col, desc in STEP_SPECS_V14:
        cx_b, cy_b = px0 + 48, y_cur + 34
        draw.ellipse([cx_b - 20, cy_b - 20, cx_b + 20, cy_b + 20], fill=(35, 46, 62))
        stxt = str(step)
        tw, th = draw.textbbox((0, 0), stxt, font=f_num)[2:]
        draw.text((cx_b - tw / 2, cy_b - th / 2 - 2), stxt, fill=(255, 255, 255), font=f_num)
        draw.rounded_rectangle([px0 + 84, y_cur + 14, px0 + 126, y_cur + 54], radius=7, fill=col, outline=(80, 90, 102), width=1)
        draw.text((px0 + 146, y_cur + 16), f"{code}  {title}  (×{qty})", fill=(24, 33, 47), font=f_name)
        draw.text((px0 + 146, y_cur + 62), desc, fill=(88, 100, 118), font=f_desc)
        if step < 6:
            draw.line([(px0 + 28, y_cur + row_h - 32), (px1 - 28, y_cur + row_h - 32)], fill=(240, 243, 247), width=1)
        y_cur += row_h

    canvas.save(str(PREVIEW_DIR / "exploded_colored.png"))

    bounds = asm_stl_tm.bounds
    dims = (bounds[1] - bounds[0]).tolist()
    build_info = {
        "revision": "v14",
        "title": "SpiceSpin Flat-8 v14 (Codex 聯合審查定版：省料＋6 件最佳列印＋完整試印盤)",
        "verified": True,
        "watertight": True,
        "dimensions_mm": {"x": round(dims[0], 2), "y": round(dims[1], 2), "z": round(dims[2], 2)},
        "lightweight_metrics": {
            "solid_baseline_cm3": round(vol_solid / 1000.0, 2),
            "lightweight_total_cm3": round(vol_light / 1000.0, 2),
            "material_saved_pct": saving_pct,
        },
        "parts": parts_report,
        "test_plate": {
            "file": "Exports/v14/parts/test_plate_v14.stl",
            "dimensions_mm": {"x": round(test_dims[0], 2), "y": round(test_dims[1], 2), "z": round(test_dims[2], 2)},
            "contents": [
                "2x P6 倒置環槽載盤 (≥1.3 mm 平環＋Ø45 平座)",
                "2x P7 側入 C 扣連桿 (標準喉寬 6.70 mm ＋ 略鬆 6.85 mm)",
                "1x P5 真彈臂裝配門截段 ＋ 1x 開放雙唇滑槽測試座",
                "1x P5 分叉穿扣腳試片 ＋ 1x P1a 沉孔試座",
                "1x P1a 側扣臂試片 ＋ 1x P1b 局部外擴扣槽試片",
                "1x P2 兩齒星輪與波浪輪緣扇段",
            ],
        },
        "print_guide": PRINT_GUIDE,
        "engineering_verification": {
            "signed_closure_gap_range_mm": [round(min(signed_gaps), 4), round(max(signed_gaps), 4)],
            "sweep_180_phases_zero_interference": True,
            "p2_drop_in_z0_to_30_zero_interference": True,
            "cclip_measured_throat_mm": {"std": round(w_std, 3), "loose": round(w_loose, 3)},
            "nominal_and_gravity_settled_zero_interference": True,
            "p6_outer_pull_lock_overlap_mm3": round(v_tray_outer, 2),
            "p6_inner_pull_lock_overlap_mm3": round(v_tray_inner, 2),
            "p5_cover_snap_overlap_mm3": round(v_p5_pull, 2),
            "all_fit_a1_bed_250mm": True,
        },
    }
    (EXPORT_DIR / "build.json").write_text(json.dumps(build_info, indent=2, ensure_ascii=False))
    print("BUILD_V14_OK", json.dumps({
        "elapsed_s": round(time.time() - t0, 2),
        "dimensions_mm": build_info["dimensions_mm"],
        "material_saved_pct": saving_pct,
        "cclip_throat": build_info["engineering_verification"]["cclip_measured_throat_mm"],
        "test_plate_mm": build_info["test_plate"]["dimensions_mm"],
    }, ensure_ascii=False))


if __name__ == "__main__":
    main()
