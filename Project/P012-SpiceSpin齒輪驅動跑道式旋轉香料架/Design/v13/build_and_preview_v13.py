import json
import math
import sys
import time
from pathlib import Path

import manifold3d as m3d
import numpy as np
from PIL import Image, ImageDraw

THIS_DIR = Path(__file__).resolve().parent
PROJECT_DIR = THIS_DIR.parents[1]
V11_DIR = PROJECT_DIR / "Design" / "v11"
sys.path.insert(0, str(V11_DIR))
import render_exploded_v11 as r11

EXPORT_DIR = PROJECT_DIR / "Exports" / "v13"
PREVIEW_DIR = PROJECT_DIR / "Preview" / "v13"
EXPORT_DIR.mkdir(parents=True, exist_ok=True)
PREVIEW_DIR.mkdir(parents=True, exist_ok=True)

# === SpiceSpin Flat-8 v13（極簡 6 種 / 20 件：P6 環槽 + P7 C 扣 + P5 裝配門）===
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
SPROCKET_Z1 = 9.7                                # 降至 9.7 mm，重力落座後與連桿留 0.5 mm 餘隙

P1B_BOT_Z = 14.4
P1B_DECK_TOP_Z = 18.0
SLOT_W = 10.2
WALL_H_FRONT = 21.0
WALL_H_REAR = 47.0

TRAY_Z0 = 18.2
TRAY_OD = 51.0
TRAY_UPPER_ID = 46.2
TRAY_LOWER_ID = 43.0

AXLE_D = 10.0
GEAR_BORE_D = 10.6
PIN_DRIVE_D = 8.6
GROOVE_D = 7.2                                   # P6 環槽縮頸 (Z=10.40..11.85)
NECK_D = 9.0
THEAD_D = 15.0

SNAP_Y_LIST = (43.0, 66.0)
A1_BED_LIMIT = 250.0

STEP_SPECS_V13 = [
    (1, "P1a", "整合式下底座", 1, (75, 101, 132), "含前軸、止推環、後定高柱與裝配門背擋鎖座"),
    (2, "P2", "前撥輪＋5 齒星輪", 1, (232, 106, 66), "星輪頂降為 Z9.7，重力落座後與連桿留 0.5 mm 餘隙"),
    (3, "P7", "側入 C 扣階梯連桿", 8, (116, 198, 157), "低端改側入式 C 扣（Ø7.6 喉寬 6.7），高端閉合長孔"),
    (4, "P6", "環槽防拔載盤", 8, (237, 231, 220), "下柱 Z10.4–11.85 設 Ø7.2 環槽托住 C 扣不滑落"),
    (5, "P1b", "上軌道斜切外框", 1, (119, 156, 171), "外壓緣統一至 Z15.4，雙側齊平留 2.4 mm 防拔搭接"),
    (6, "P5", "齊平內蓋＋裝配門", 1, (123, 104, 166), "右側設一體可內縮裝入口供 8 盤穿入，合蓋即鎖死"),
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
    raw = (
        stadium_cs(r_out, CENTER_DIST, segs=64)
        + m3d.CrossSection.square([r_out * 2.0, r_out], center=False).translate([-r_out, Y_REAR])
    ) ^ m3d.CrossSection.square([300.0, 400.0], center=False).translate([-150.0, FRONT_WALL_Y])
    return round_2d(raw, corner_r)


def chamfered_extrude_2d(cs: m3d.CrossSection, z0: float, z1: float, bot_c: float = 0.0, top_c: float = 0.0) -> m3d.Manifold:
    z_mid0 = z0 + bot_c
    z_mid1 = z1 - top_c
    parts = [
        m3d.Manifold.extrude(cs, (z_mid1 - z_mid0) + (0.04 if bot_c > 0 else 0.0) + (0.04 if top_c > 0 else 0.0)).translate(
            [0.0, 0.0, z_mid0 - (0.04 if bot_c > 0 else 0.0)]
        )
    ]
    if bot_c > 0.0:
        parts.append(
            m3d.Manifold.hull(
                m3d.Manifold.extrude(cs.offset(-bot_c, m3d.JoinType.Round), 0.05).translate([0.0, 0.0, z0])
                + m3d.Manifold.extrude(cs, 0.05).translate([0.0, 0.0, z0 + bot_c - 0.03])
            )
        )
    if top_c > 0.0:
        parts.append(
            m3d.Manifold.hull(
                m3d.Manifold.extrude(cs, 0.05).translate([0.0, 0.0, z1 - top_c - 0.02])
                + m3d.Manifold.extrude(cs.offset(-top_c, m3d.JoinType.Round), 0.05).translate([0.0, 0.0, z1 - 0.05])
            )
        )
    out = parts[0]
    for p in parts[1:]:
        out = out + p
    return out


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
    """回傳 8 個節點與保留正負號的末節閉合餘隙 (d_close - L_PITCH)"""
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


def build_p1a_lower_base() -> m3d.Manifold:
    """P1a: 下底座（含前軸止推環、後扣定高柱、以及鎖死 P5 裝配門的一體背擋柱）"""
    outer_2d = outer_shell_cs(R_OUT, 4.0)
    base = chamfered_extrude_2d(outer_2d, 0.0, P1A_TOP_Z, bot_c=0.8, top_c=0.35)

    cav_f = m3d.Manifold.cylinder(14.0, 75.5, circular_segments=72).translate([0.0, Y_FRONT, BASE_THICK])
    cav_r = m3d.Manifold.cylinder(14.0, 55.5, circular_segments=64).translate([0.0, Y_REAR, BASE_THICK])
    cav_mid = m3d.Manifold.cube([111.0, CENTER_DIST, 14.0], center=False).translate([-55.5, Y_FRONT, BASE_THICK])
    base = base - (cav_f + cav_r + cav_mid)

    front_win_2d = round_2d(m3d.CrossSection.square([88.0, 80.0], center=False).translate([-44.0, Y_FRONT - 80.0]), 2.0)
    base = base - m3d.Manifold.extrude(front_win_2d, 13.0).translate([0.0, 0.0, 3.0])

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

    # P5 裝配門一體背擋鎖座 (位於 y=+33.5..+38.8 避開 P2 輪盤，前懸舌至 y=22.4 深入 P5 退讓槽並鎖死閉合後的裝配門)
    gate_post = m3d.Manifold.cube([5.2, 5.3, 14.9], center=False).translate([28.5, 33.5, BASE_THICK - 0.2])
    gate_rib = m3d.Manifold.hull(
        m3d.Manifold.cube([5.2, 5.3, 5.7], center=False).translate([28.5, 33.5, 12.0])
        + m3d.Manifold.cube([5.2, 16.4, 3.7], center=False).translate([28.5, 22.4, 14.0])
    )
    base = base + gate_post + gate_rib

    for sx in (-1.0, 1.0):
        for sy in (-24.0, 24.0):
            arm_x0 = sx * (R_OUT - 3.3) - 1.0
            arm = m3d.Manifold.cube([2.0, 5.6, 6.4], center=False).translate([arm_x0, sy - 2.8, 14.0])
            hx0 = sx * (R_OUT - 2.3) if sx > 0 else sx * (R_OUT - 1.3)
            hook = m3d.Manifold.cube([1.0, 5.6, 1.3], center=False).translate([hx0, sy - 2.8, 18.2])
            base = base + arm + hook
    return base


def build_p2_front_wheel_5star() -> m3d.Manifold:
    """P2: 36 波浪大撥輪 (R73.0) ＋ 5 齒開放星輪 (頂面 Z=9.7 mm)"""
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
    return wheel + sp.translate([0.0, 0.0, SPROCKET_Z0 - 0.1])


def build_p7_cclip_slotted_link() -> m3d.Manifold:
    """P7: 側入式 C 扣階梯短長孔連桿（低端 Z=10.50..11.70 側入 C 扣，高端 Z=11.90..13.10 閉合長孔）"""
    z_lo0, z_lo1 = 10.50, 11.70
    z_hi0, z_hi1 = 11.90, 13.10

    r_col_lo = 7.4                               # 外徑 Ø14.8 mm
    r_hole_lo = 3.8                              # 內徑 Ø7.6 mm (配 Ø7.2 環槽，單邊餘隙 0.20 mm)
    throat_half = 3.35                           # 喉寬 6.7 mm，朝 -Y 側面開口
    r_hole_hi = 4.55                             # 寬 9.1 mm 短長孔 (配 Ø8.6 上段柱)
    x_slot0 = L_PITCH - 0.5
    x_slot1 = L_PITCH + 3.1                      # 中心行程 3.6 mm

    # 左端 C 扣環＋手臂
    left_outer = (
        m3d.CrossSection.circle(r_col_lo, 36)
        + m3d.CrossSection.square([23.0, 10.0], center=False).translate([0.0, -5.0])
    )
    # 中心 Ø7.6 孔 + 朝 -Y 側入喉口 (寬 6.7 mm) + 45° 入口倒角喇叭 + 兩側彈臂卸力槽
    c_cut_pts = [
        (-throat_half, -3.5),
        (-throat_half, -5.2),
        (-4.6, -8.0),
        (4.6, -8.0),
        (throat_half, -5.2),
        (throat_half, -3.5),
    ]
    relief_l = round_2d(m3d.CrossSection.square([1.2, 4.0], center=False).translate([-6.4, -2.5]), 0.4)
    relief_r = round_2d(m3d.CrossSection.square([1.2, 4.0], center=False).translate([5.2, -2.5]), 0.4)
    left_cut = m3d.CrossSection.circle(r_hole_lo, 32) + m3d.CrossSection([c_cut_pts]) + relief_l + relief_r
    left_part = m3d.Manifold.extrude(left_outer - left_cut, z_lo1 - z_lo0).translate([0.0, 0.0, z_lo0])

    # 中段斜爬坡橋
    bridge_a = m3d.Manifold.extrude(m3d.CrossSection.square([3.0, 10.0], center=False).translate([21.0, -5.0]), z_lo1 - z_lo0).translate([0.0, 0.0, z_lo0])
    bridge_b = m3d.Manifold.extrude(m3d.CrossSection.square([3.0, 10.0], center=False).translate([29.0, -5.0]), z_hi1 - z_hi0).translate([0.0, 0.0, z_hi0])
    bridge = m3d.Manifold.hull(bridge_a + bridge_b)

    # 右端閉合短長孔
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
    """P6: 環槽防拔兩階載盤（柱底 Z=7.3，Z10.40–11.85 縮頸 Ø7.2 環槽，T 頭 Z13.4–15.0，兩階杯）"""
    r_pin = PIN_DRIVE_D / 2.0       # 4.3 (Ø8.6)
    r_grv = GROOVE_D / 2.0          # 3.6 (Ø7.2 環槽，形成 0.7 mm 軸向承托肩)
    r_th = THEAD_D / 2.0            # 7.5
    r_neck = NECK_D / 2.0           # 4.5
    r_out = TRAY_OD / 2.0           # 25.5
    r_up = TRAY_UPPER_ID / 2.0      # 23.1
    r_lo = TRAY_LOWER_ID / 2.0      # 21.5
    z_top = TRAY_Z0 + 14.8          # 33.0

    r_fil = 1.4
    fillet_pts = []
    for i in range(6):
        a = math.radians(90.0 * i / 6.0)
        fillet_pts.append((r_out - r_fil + r_fil * math.cos(a), z_top - r_fil + r_fil * math.sin(a)))

    pts_cw = (
        [
            (0.0, TRAY_Z0 + 2.8),
            (r_lo - 0.5, TRAY_Z0 + 2.8),
            (r_lo, TRAY_Z0 + 3.3),
            (r_lo, TRAY_Z0 + 6.4),
            (r_up - 0.5, TRAY_Z0 + 6.9),
            (r_up, TRAY_Z0 + 6.9),
            (r_up, z_top - 1.0),
            (r_up + 1.0, z_top),
        ]
        + fillet_pts[::-1]
        + [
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
    )
    return revolve_profile(pts_cw[::-1], 56)


def build_p1b_upper_track_deck() -> m3d.Manifold:
    """P1b: 斜切外框（統一外壓緣底面至 Z=15.4 mm，雙側均留 2.4 mm 名義防拔搭接）"""
    outer_2d = outer_shell_cs(R_OUT, 4.0)
    slope_deg = math.degrees(math.atan2(WALL_H_REAR - WALL_H_FRONT, REAR_MAX_Y - FRONT_WALL_Y))
    cos_s = math.cos(math.radians(slope_deg))

    def to_slope_frame(cs_2d: m3d.CrossSection, z_front: float, h: float = 0.1) -> m3d.Manifold:
        cs_local = cs_2d.translate([0.0, -FRONT_WALL_Y]).scale([1.0, 1.0 / cos_s])
        return m3d.Manifold.extrude(cs_local, h).rotate([slope_deg, 0.0, 0.0]).translate([0.0, FRONT_WALL_Y, z_front])

    hull_bot0 = m3d.Manifold.extrude(outer_2d.offset(-0.5, m3d.JoinType.Round), 0.05).translate([0.0, 0.0, P1B_BOT_Z])
    hull_bot1 = m3d.Manifold.extrude(outer_2d, 0.05).translate([0.0, 0.0, P1B_BOT_Z + 0.5])
    hull_mid = to_slope_frame(outer_2d, WALL_H_FRONT - 1.0, 0.1)
    hull_top = to_slope_frame(outer_2d.offset(-1.0, m3d.JoinType.Round), WALL_H_FRONT, 0.1)
    clip_bot = m3d.Manifold.cube([260.0, 360.0, 80.0], center=False).translate([-130.0, -160.0, P1B_BOT_Z])
    deck = m3d.Manifold.batch_hull([hull_bot0, hull_bot1, hull_mid, hull_top]) ^ clip_bot

    track_cs = stadium_cs(R_TRACK, CENTER_DIST, segs=64)
    deck = deck - m3d.Manifold.extrude(track_cs, 45.0).translate([0.0, 0.0, P1B_DECK_TOP_Z])
    in_chamfer = m3d.Manifold.batch_hull([
        to_slope_frame(track_cs, WALL_H_FRONT - 1.0, 0.1),
        to_slope_frame(stadium_cs(R_TRACK + 1.0, CENTER_DIST, segs=64), WALL_H_FRONT, 3.0),
    ])
    deck = deck - in_chamfer

    # 外壓緣底面統一為 Z=15.4 (14.2 + 1.2 = 15.4)
    slot_outer = stadium_cs(R_MID + SLOT_W / 2.0, CENTER_DIST, segs=64)
    thead_clear = stadium_cs(R_MID + THEAD_D / 2.0 + 0.6, CENTER_DIST, segs=64)
    deck = deck - m3d.Manifold.extrude(slot_outer, 4.5).translate([0.0, 0.0, P1B_BOT_Z - 0.2])
    deck = deck - m3d.Manifold.extrude(thead_clear, 1.2).translate([0.0, 0.0, P1B_BOT_Z - 0.2])

    tri_r = round_2d(m3d.CrossSection([[(54.0, 114.0), (74.0, 94.0), (74.0, 114.0)]]), 2.0)
    tri_l = round_2d(m3d.CrossSection([[(-74.0, 94.0), (-54.0, 114.0), (-74.0, 114.0)]]), 2.0)
    deck = deck - m3d.Manifold.extrude(tri_r + tri_l, 22.0).translate([0.0, 0.0, P1B_DECK_TOP_Z + 12.0])

    for sx in (-1.0, 1.0):
        for sy in (-24.0, 24.0):
            slot_x0 = sx * (R_OUT - 3.3) - 1.3
            pock = m3d.Manifold.cube([2.6, 6.2, 6.6], center=False).translate([slot_x0, sy - 3.1, 14.2])
            catch_x0 = sx * (R_OUT - 2.4) if sx > 0 else sx * (R_OUT - 1.2)
            catch = m3d.Manifold.cube([1.2, 6.2, 2.2], center=False).translate([catch_x0, sy - 3.1, 18.0])
            deck = deck - pock - catch
    return deck


def build_p5_flush_snap_cover() -> m3d.Manifold:
    """P5: 齊平防塵內蓋（Z=15.4..18.0，右側直段含一體可內縮裝配門供 8 盤由上穿入，合上 P1a 背擋即鎖死）"""
    r_in_lip = R_MID - SLOT_W / 2.0  # 40.9 mm
    cover_cs = stadium_cs(r_in_lip, CENTER_DIST, segs=64)
    cover = chamfered_extrude_2d(cover_cs, 15.4, P1B_DECK_TOP_Z, bot_c=0.35, top_c=0.5)

    # 一體可內縮裝配門輪廓：右直段 y=+20.0..+39.0 設懸臂彈門 (寬 6.6 mm)，內側預留 6.3 mm 退讓槽 (x=28.0..34.3) 供穿入 T 頭；合蓋後由 P1a 背擋插銷鎖死
    gate_kerf = (
        m3d.CrossSection.square([6.3, 17.5], center=False).translate([28.0, 21.8])
        + m3d.CrossSection.square([13.8, 1.0], center=False).translate([28.0, 38.5])
    )
    cover = cover - m3d.Manifold.extrude(gate_kerf, 3.4).translate([0.0, 0.0, 15.0])

    front_pocket = m3d.Manifold.cylinder(1.4, AXLE_D / 2.0 + 0.25, circular_segments=36).translate([0.0, Y_FRONT, 15.2])
    cover = cover - front_pocket

    for sy in SNAP_Y_LIST:
        pin_rev = revolve_profile([
            (0.0, 1.9),
            (3.4, 1.9),
            (4.7, 2.5),
            (4.7, 2.9),
            (4.0, 2.9),
            (4.0, 15.6),
            (0.0, 15.6),
        ], 36).translate([0.0, sy, 0.0])
        split_slot = m3d.Manifold.cube([2.2, 12.0, 9.5], center=False).translate([-1.1, sy - 6.0, 1.7])
        cover = cover + (pin_rev - split_slot)
    return cover


def main() -> None:
    t0 = time.time()
    p1a = build_p1a_lower_base()
    p2 = build_p2_front_wheel_5star().translate([0.0, Y_FRONT, 0.0])
    p7_unit = build_p7_cclip_slotted_link()
    p6_unit = build_p6_integral_tray()
    p1b = build_p1b_upper_track_deck()
    p5 = build_p5_flush_snap_cover()

    # 單件尺寸 <= 250 mm
    for name, m in [("P1a", p1a), ("P2", p2), ("P7", p7_unit), ("P6", p6_unit), ("P1b", p1b), ("P5", p5)]:
        bb = m.bounding_box()
        dims = [bb[3] - bb[0], bb[4] - bb[1], bb[5] - bb[2]]
        assert max(dims) <= A1_BED_LIMIT, f"{name} 超出 A1 床面: {dims}"

    # 1. 全 36 相位（保留正負號）閉合餘隙恆正驗證
    signed_gaps = []
    for deg in range(0, 72, 2):
        _, g = solve_8_chain_positions(math.radians(deg) * R_MID)
        signed_gaps.append(g)
        assert g > 0.0, f"deg={deg}° 出現負閉合餘隙 {g:.4f} mm"

    pts8, closure_gap = solve_8_chain_positions(0.0)
    links_asm, trays_asm = [], []
    for k in range(8):
        x, y = pts8[k]
        x2, y2 = pts8[(k + 1) % 8]
        ang = math.degrees(math.atan2(y2 - y, x2 - x))
        trays_asm.append((f"P6_tray_{k}", p6_unit.translate([x, y, 0.0])))
        links_asm.append((f"P7_link_{k}", p7_unit.rotate([0.0, 0.0, ang]).translate([x, y, 0.0])))

    # 2. 名義態與重力落座態 (-0.2 mm) 全體零干涉驗證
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

    # 3. 雙側防拔脫 (Z=15.4 對齊) + 內蓋防浮驗證
    tray_up = p6_unit.translate([pts8[0][0], pts8[0][1], 1.8])
    v_tray_outer = float((tray_up ^ p1b).volume())
    v_tray_inner = float((tray_up ^ p5).volume())
    assert v_tray_outer > 10.0 and v_tray_inner > 10.0, f"雙側防拔重疊不足: out={v_tray_outer}, in={v_tray_inner}"
    v_p5_pull = float((p5.translate([0.0, 0.0, 1.0]) ^ p1a).volume())
    assert v_p5_pull > 10.0, f"P5 內蓋防浮重疊不足: {v_p5_pull}"

    # 4. 5 相位重力落座後動態嚙合與連桿零干涉驗證
    max_dyn_inter = 0.0
    p6_settled = p6_unit.translate([0.0, 0.0, -0.2])
    p7_settled = p7_unit.translate([0.0, 0.0, -0.2])
    for deg in [0.0, 15.0, 30.0, 45.0, 60.0]:
        pts_d, _ = solve_8_chain_positions(math.radians(deg) * R_MID)
        p2_d = build_p2_front_wheel_5star().rotate([0.0, 0.0, deg]).translate([0.0, Y_FRONT, 0.0])
        for k, (px, py) in enumerate(pts_d):
            v_d = float((p2_d ^ p6_settled.translate([px, py, 0.0])).volume())
            px2, py2 = pts_d[(k + 1) % 8]
            ang_d = math.degrees(math.atan2(py2 - py, px2 - px))
            lnk_d = p7_settled.rotate([0.0, 0.0, ang_d]).translate([px, py, 0.0])
            v_l = float((p2_d ^ lnk_d).volume())
            max_dyn_inter = max(max_dyn_inter, v_d, v_l)
            assert v_d < 1e-3 and v_l < 1e-3, f"動態干涉 deg={deg}, k={k}: pin={v_d}, link={v_l}"

    # 5. 分色 GLB 與預覽圖生成
    cache = {}
    for key, m_raw in [("P1a", p1a), ("P2", p2), ("P7", p7_unit), ("P6", p6_unit), ("P1b", p1b), ("P5", p5)]:
        tm = r11.b.manifold_to_trimesh(m_raw)
        cache[key] = (tm, r11.extract_crease_edges(tm, 24.0))

    col_map = {s[1]: s[4] for s in STEP_SPECS_V13}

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

    draw.text((42, 28), "SpiceSpin Flat-8 v13 — 環槽 C 扣＋裝配門（6 種 / 20 件）", fill=(24, 33, 47), font=r11.load_font(34))
    draw.text((42, 74), "P6 柱設 Ø7.2 環槽托住 P7 側入 C 扣（免後輪防滑落）｜P5 設側入裝配門＋Z15.4 雙側防拔齊平", fill=(86, 98, 114), font=r11.load_font(20))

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
    col_step = {s[0]: s[4] for s in STEP_SPECS_V13}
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
    draw.text((px0 + 28, py0 + 26), "v13 組裝與無後輪防脫設計（6 種 / 20 件）", fill=(24, 33, 47), font=r11.load_font(25))
    draw.text((px0 + 28, py0 + 66), "先裝蓋＋門穿入 8 盤 → 扣 C 扣長孔 → 蓋上 P1a/P2", fill=(86, 98, 114), font=r11.load_font(18))
    draw.line([(px0 + 24, py0 + 104), (px1 - 24, py0 + 104)], fill=(230, 235, 242), width=2)

    y_cur, row_h = py0 + 132, 196
    f_num, f_name, f_desc = r11.load_font(22), r11.load_font(25), r11.load_font(19)
    for step, code, title, qty, col, desc in STEP_SPECS_V13:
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

    all_verts = np.vstack([inst["tm"].vertices for inst in asm_instances])
    dims = (all_verts.max(axis=0) - all_verts.min(axis=0)).tolist()
    build_info = {
        "revision": "v13",
        "title": "SpiceSpin Flat-8 v13 (6 種 / 20 件：P6 環槽 + P7 側入 C 扣 + P5 裝配門)",
        "verified": True,
        "watertight": True,
        "dimensions_mm": {"x": round(dims[0], 2), "y": round(dims[1], 2), "z": round(dims[2], 2)},
        "bom_summary": {
            "part_types": 6,
            "total_pieces": 20,
            "parts": [{"step": s[0], "code": s[1], "name": s[2], "qty": s[3]} for s in STEP_SPECS_V13],
        },
        "engineering_verification": {
            "signed_closure_gap_range_mm": [round(min(signed_gaps), 4), round(max(signed_gaps), 4)],
            "nominal_and_gravity_settled_zero_interference": True,
            "dynamic_5_phases_max_interference_mm3": round(max_dyn_inter, 6),
            "p6_outer_pull_lock_overlap_mm3": round(v_tray_outer, 2),
            "p6_inner_pull_lock_overlap_mm3": round(v_tray_inner, 2),
            "p5_cover_snap_overlap_mm3": round(v_p5_pull, 2),
            "all_fit_a1_bed_250mm": True,
        },
    }
    (EXPORT_DIR / "build.json").write_text(json.dumps(build_info, indent=2, ensure_ascii=False))
    print("BUILD_V13_PREVIEW_OK", json.dumps({
        "elapsed_s": round(time.time() - t0, 2),
        "dimensions_mm": build_info["dimensions_mm"],
        "signed_closure_gap_mm": build_info["engineering_verification"]["signed_closure_gap_range_mm"],
        "max_dyn_inter_mm3": round(max_dyn_inter, 6),
    }, ensure_ascii=False))


if __name__ == "__main__":
    main()
