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

EXPORT_DIR = PROJECT_DIR / "Exports" / "v17"
PARTS_DIR = EXPORT_DIR / "parts"
PREVIEW_DIR = PROJECT_DIR / "Preview" / "v17"
EXPORT_DIR.mkdir(parents=True, exist_ok=True)
PARTS_DIR.mkdir(parents=True, exist_ok=True)
PREVIEW_DIR.mkdir(parents=True, exist_ok=True)

# === SpiceSpin Flat-8 v17（7 種 / 28 件｜P6a 35 mm 深杯防倒定版，100% 相容 v16）===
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
P1A_TOP_Z = 17.2                                 # 分模線移至 Z17.2，使 P1b 外壓緣直接貼床 0 支撐

WHEEL_Z0 = 3.6
SPROCKET_Z0 = 6.7
SPROCKET_Z1 = 9.0                                # 降頂至 Z9.0，最壞 -0.45 mm 落座仍留 0.75 mm 餘隙給 Z10.2 低層連桿

Z_LINK_EVEN = 10.2
Z_LINK_ODD = 11.6

P1B_BOT_Z = 17.2
P1B_DECK_TOP_Z = 19.8
SLOT_W = 10.2
WALL_H_FRONT = 22.8
WALL_H_REAR = 42.0

TRAY_Z0 = 20.0                                   # 杯底 Z20.0 正放貼床 0 支撐
TRAY_OD = 51.0
TRAY_UPPER_ID = 46.2
TRAY_LOWER_ID = 42.6                             # 由 42.8 微收至 42.6 mm 減少 Ø41/42 小瓶晃動

AXLE_D = 10.0
GEAR_BORE_D = 10.6
PIN_DRIVE_D = 8.6
GROOVE_D = 7.2
NECK_D = 9.0
THEAD_D = 14.2                                   # 45° 錐形擴張至 Ø14.2，雙側搭接各 2.0 mm 防拔

SNAP_Y_LIST = (43.0, 62.0)
SNAP_SIDE_Y = (-24.0, 24.0)
A1_BED_LIMIT = 250.0

STEP_SPECS_V17 = [
    (1, "P1a", "骨架式減料下底座", 1, (75, 101, 132), "正放 0 支撐｜同 v16，完全沿用免重印"),
    (2, "P2", "輻條鏤空 5 齒撥輪", 1, (232, 106, 66), "正放 0 支撐｜同 v16，完全沿用免重印"),
    (3, "P6b", "45° 錐面 T 型驅動銷", 8, (233, 196, 106), "正放 0 支撐｜同 v16，直接扣入新深杯"),
    (4, "P7", "純平雙端側入 C 扣連桿", 8, (116, 198, 157), "平放 0 支撐｜同 v16，完全沿用免重印"),
    (5, "P1b", "42mm 暗腔封頂上外框", 1, (119, 156, 171), "正放 0 支撐｜同 v16，完全沿用免重印"),
    (6, "P5", "純平防塵實心內蓋", 1, (123, 104, 166), "倒置 0 支撐｜同 v16，完全沿用免重印"),
    (7, "P6a", "35mm 兩階防倒深杯", 8, (237, 231, 220), "正放 0 支撐｜總高 35 mm（Ø41/42 深 12/30.5 mm、Ø45 深 18.5 mm）"),
]

PRINT_GUIDE_V17 = [
    {"part": "P1a_lower_base.stl", "qty": 1, "orientation": "正放（底板骨架貼床 Z=0）", "supports": "免支撐（同 v16，已印好免重印）"},
    {"part": "P1b_upper_track_deck.stl", "qty": 1, "orientation": "正放（外防拔壓緣直接貼床 Z=0）", "supports": "免支撐（同 v16，已印好免重印）"},
    {"part": "P2_front_wheel_5star.stl", "qty": 1, "orientation": "正放（撥輪底面貼床 Z=0）", "supports": "免支撐（同 v16，已印好免重印）"},
    {"part": "P5_flush_cover_inverted.stl", "qty": 1, "orientation": "倒置（純平頂面朝下貼床 Z=0）", "supports": "免支撐（同 v16，已印好免重印）"},
    {"part": "P6a_gravity_cup.stl", "qty": 8, "orientation": "正放（杯底平面貼床 Z=0）", "supports": "免支撐（總高 35 mm 深杯，單盤 8 杯一次重印即可）"},
    {"part": "P6b_tslot_drive_pin.stl", "qty": 8, "orientation": "正放（Ø8.6 底端貼床 Z=0）", "supports": "免支撐（同 v16，已印好免重印）"},
    {"part": "P7_flat_cclip_link.stl", "qty": 8, "orientation": "平放（1.2 mm 純平直片貼床 Z=0）", "supports": "免支撐（同 v16，已印好免重印）"},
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


def add_snap_ears(solid: m3d.Manifold, z0: float, z1: float, bot_c: float, top_c: float) -> m3d.Manifold:
    out = solid
    for sx in (-1.0, 1.0):
        for sy in SNAP_SIDE_Y:
            ear_cs = round_2d(
                m3d.CrossSection.square([5.6, 13.0], center=True).translate([sx * (R_OUT - 0.1), sy]),
                1.8,
            )
            out = out + chamfered_extrude_2d(ear_cs, z0, z1, bot_c=bot_c, top_c=top_c)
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
    """P1a: 正放 0 支撐｜內腔外擴 R73.5＋後角挖空斜肋＋底板 6 筋骨架大鏤空 (朝外零開洞)"""
    outer_2d = outer_shell_cs(R_OUT, 4.0)
    base = chamfered_extrude_2d(outer_2d, 0.0, P1A_TOP_Z, bot_c=0.8, top_c=0.35)
    base = add_snap_ears(base, 0.0, P1A_TOP_Z, bot_c=0.8, top_c=0.35)

    cav_f = m3d.Manifold.cylinder(17.0, 75.5, circular_segments=72).translate([0.0, Y_FRONT, BASE_THICK])
    if lightweight:
        cav_r = m3d.Manifold.cylinder(17.0, 73.5, circular_segments=72).translate([0.0, Y_REAR, BASE_THICK])
        cav_mid = m3d.Manifold.cube([143.0, CENTER_DIST, 17.0], center=False).translate([-71.5, Y_FRONT, BASE_THICK])
        rear_box = m3d.CrossSection.square([160.0, 60.0], center=False).translate([-80.0, Y_REAR + 24.0])
        corner_2d = round_2d((outer_2d.offset(-4.0) - stadium_cs(R_TRACK + 3.0, CENTER_DIST, segs=64)) ^ rear_box, 2.0)
        corner_cav = m3d.Manifold.extrude(corner_2d, 17.0).translate([0.0, 0.0, BASE_THICK])
        rib_r = m3d.CrossSection.square([40.0, 2.4], center=True).rotate(45.0).translate([63.5, 103.5])
        rib_l = m3d.CrossSection.square([40.0, 2.4], center=True).rotate(-45.0).translate([-63.5, 103.5])
        rib_mask = (outer_2d.offset(-2.5) - stadium_cs(72.5, CENTER_DIST, segs=64)) ^ rear_box
        corner_ribs = m3d.Manifold.extrude(rib_mask ^ (rib_r + rib_l), 13.4).translate([0.0, 0.0, BASE_THICK - 0.2])
        base = base - (cav_f + cav_r + cav_mid + corner_cav) + corner_ribs

        # 底板骨架式大鏤空 (9 mm 外環＋R18 前軸座＋前橫樑＋22 mm 中縱樑＋後雙柱座＋左右共 6 條 7 mm 肋)
        def bar_between(x0: float, y0: float, x1: float, y1: float, w: float) -> m3d.CrossSection:
            ang = math.degrees(math.atan2(y1 - y0, x1 - x0))
            length = math.hypot(x1 - x0, y1 - y0)
            return m3d.CrossSection.square([length, w], center=True).rotate(ang).translate([0.5 * (x0 + x1), 0.5 * (y0 + y1)])

        keep_2d = (
            m3d.CrossSection.circle(18.0, 48).translate([0.0, Y_FRONT])
            + m3d.CrossSection.square([160.0, 12.0], center=True).translate([0.0, Y_FRONT])
            + m3d.CrossSection.square([22.0, 212.0], center=True).translate([0.0, 6.0])
            + round_2d(m3d.CrossSection.square([28.0, 44.0], center=True).translate([0.0, 52.5]), 4.0)
            + bar_between(0.0, Y_FRONT, -66.0, -78.0, 7.0)
            + bar_between(0.0, Y_FRONT, 66.0, -78.0, 7.0)
            + m3d.CrossSection.square([160.0, 7.0], center=True).translate([0.0, 0.0])
            + bar_between(0.0, 52.5, -70.0, 86.0, 7.0)
            + bar_between(0.0, 52.5, 70.0, 86.0, 7.0)
        )
        cav_floor_scope = stadium_cs(71.0, CENTER_DIST, segs=64) + corner_2d.offset(-0.5, m3d.JoinType.Round)
        floor_cut_2d = round_2d((outer_2d.offset(-9.0) - keep_2d) ^ cav_floor_scope, 3.0)
        base = base - m3d.Manifold.extrude(floor_cut_2d, BASE_THICK + 1.0).translate([0.0, 0.0, -0.5])
    else:
        cav_r = m3d.Manifold.cylinder(17.0, 55.5, circular_segments=64).translate([0.0, Y_REAR, BASE_THICK])
        cav_mid = m3d.Manifold.cube([111.0, CENTER_DIST, 17.0], center=False).translate([-55.5, Y_FRONT, BASE_THICK])
        base = base - (cav_f + cav_r + cav_mid)

    front_win_2d = round_2d(m3d.CrossSection.square([88.0, 80.0], center=False).translate([-44.0, Y_FRONT - 80.0]), 2.0)
    base = base - m3d.Manifold.extrude(front_win_2d, 15.0).translate([0.0, 0.0, 3.0])

    front_axle = revolve_profile([
        (0.0, BASE_THICK - 0.5),
        (11.0, BASE_THICK - 0.5),
        (11.0, WHEEL_Z0 - 0.15),
        (10.8, WHEEL_Z0),
        (AXLE_D / 2.0, WHEEL_Z0),
        (AXLE_D / 2.0, 17.6),
        (AXLE_D / 2.0 - 0.4, 18.0),
        (0.0, 18.0),
    ], 48).translate([0.0, Y_FRONT, 0.0])
    base = base + front_axle

    # 兩處內蓋定高柱＋平肩防滑脫沉孔 (Z=4.3 保留 r4.2->4.6 單線微肩鎖固 P5，下方 Z=2.3..4.3 45° 錐面展開至 r6.6 免支撐)
    for sy in SNAP_Y_LIST:
        boss = revolve_profile([
            (4.2, BASE_THICK - 0.2),
            (7.5, BASE_THICK - 0.2),
            (7.5, 16.75),
            (7.1, 17.15),
            (4.2, 17.15),
        ], 36).translate([0.0, sy, 0.0])
        base = base + boss
        through = m3d.Manifold.cylinder(15.0, 4.2, circular_segments=36).translate([0.0, sy, 3.0])
        cone_flare = m3d.Manifold.cylinder(2.0, 6.6, 4.6, circular_segments=36).translate([0.0, sy, 2.3])
        bot_cbore = m3d.Manifold.cylinder(2.55, 6.6, circular_segments=36).translate([0.0, sy, -0.2])
        base = base - through - cone_flare - bot_cbore

    # 四處修薄側扣臂 (臂厚 1.3 mm: ±75.5..76.8, 下切減壓縫至 Z14.3, 鉤底採 45° 斜面消除水平懸伸)
    for sx in (-1.0, 1.0):
        for sy in SNAP_SIDE_Y:
            cx_arm = sx * (R_OUT - 3.3 + 1.7)
            x_outer_arm = cx_arm + sx * 0.9
            x_inner_arm = cx_arm - sx * 0.4
            x0_a, x1_a = min(x_inner_arm, x_outer_arm), max(x_inner_arm, x_outer_arm)
            arm = m3d.Manifold.cube([x1_a - x0_a, 5.6, 9.0], center=False).translate([x0_a, sy - 2.8, 14.3])
            slot_inner = m3d.Manifold.cube([1.0, 7.2, 3.2], center=False).translate(
                [x_inner_arm - (1.0 if sx > 0 else 0.0), sy - 3.6, 14.3]
            )
            slot_fb = (
                m3d.Manifold.cube([2.4, 0.8, 3.2], center=False).translate([x0_a - (0.9 if sx > 0 else 0.1), sy - 3.6, 14.3])
                + m3d.Manifold.cube([2.4, 0.8, 3.2], center=False).translate([x0_a - (0.9 if sx > 0 else 0.1), sy + 2.8, 14.3])
            )
            base = base - slot_inner - slot_fb
            x_in_hook = cx_arm + (0.6 if sx > 0 else -0.6)
            x_out_hook = cx_arm + (1.8 if sx > 0 else -1.8)
            pts_hook = [
                (x_in_hook, 20.4),
                (x_out_hook, 21.6),
                (x_out_hook, 22.0),
                (x_in_hook, 23.15),
            ]
            if sx < 0:
                pts_hook = [
                    (x_out_hook, 21.6),
                    (x_in_hook, 20.4),
                    (x_in_hook, 23.15),
                    (x_out_hook, 22.0),
                ]
            hook = m3d.Manifold.extrude(m3d.CrossSection([pts_hook]), 5.6).rotate([90.0, 0.0, 0.0]).translate([0.0, sy + 2.8, 0.0])
            base = base + arm + hook
    return base


def build_p2_front_wheel_5star(lightweight: bool = True) -> m3d.Manifold:
    """P2: 正放 0 支撐｜5 扇形窗＋10 圓孔減重撥輪 ＋ 5 齒星輪 (Z=9.6)"""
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


def build_p7_flat_cclip_link(throat_w: float = 6.75) -> m3d.Manifold:
    """P7: 100% 純平直片 0 支撐 (厚 1.2 mm)｜左端與右短長孔端皆採 6.75 mm 側入 C 扣，可直接側扣入 Ø7.2 腰段"""
    h = 1.2
    r_col = 7.4
    r_hole_lo = 3.8
    throat_half = throat_w / 2.0
    r_hole_hi = 3.85                             # Ø7.7 mm 短長孔套住 Ø7.2 mm 雙層腰段
    x_slot0 = L_PITCH - 0.5
    x_slot1 = L_PITCH + 3.1
    x_mid = 0.5 * (x_slot0 + x_slot1)

    bar = m3d.CrossSection.square([x_slot0, 10.0], center=False).translate([0.0, -5.0])
    left_outer = m3d.CrossSection.circle(r_col, 36)
    right_outer = (
        m3d.CrossSection.circle(r_col, 32).translate([x_slot0, 0.0])
        + m3d.CrossSection.circle(r_col, 32).translate([x_slot1, 0.0])
        + m3d.CrossSection.square([x_slot1 - x_slot0, 2.0 * r_col], center=False).translate([x_slot0, -r_col])
    )
    c_cut = round_2d(
        m3d.CrossSection([[
            (-throat_half, -1.2),
            (-throat_half, -5.2),
            (-4.8, -8.4),
            (4.8, -8.4),
            (throat_half, -5.2),
            (throat_half, -1.2),
        ]]),
        0.4,
    )
    relief_l = round_2d(m3d.CrossSection.square([1.2, 4.0], center=False).translate([-6.4, -2.5]), 0.4)
    relief_r = round_2d(m3d.CrossSection.square([1.2, 4.0], center=False).translate([5.2, -2.5]), 0.4)
    left_cut = m3d.CrossSection.circle(r_hole_lo, 32) + c_cut + relief_l + relief_r

    right_hole = (
        m3d.CrossSection.circle(r_hole_hi, 28).translate([x_slot0, 0.0])
        + m3d.CrossSection.circle(r_hole_hi, 28).translate([x_slot1, 0.0])
        + m3d.CrossSection.square([x_slot1 - x_slot0, 2.0 * r_hole_hi], center=False).translate([x_slot0, -r_hole_hi])
    )
    c_cut_right = c_cut.translate([x_mid, 0.0])
    relief_rl = round_2d(m3d.CrossSection.square([1.0, 3.4], center=False).translate([x_slot0 - 6.1, -3.0]), 0.35)
    relief_rr = round_2d(m3d.CrossSection.square([1.0, 3.4], center=False).translate([x_slot1 + 5.1, -3.0]), 0.35)
    right_cut = right_hole + c_cut_right + relief_rl + relief_rr
    return m3d.Manifold.extrude((left_outer + bar + right_outer) - left_cut - right_cut, h)


def build_p6b_tslot_drive_pin() -> m3d.Manifold:
    """P6b: 正放 Ø8.6 底貼床 0 支撐｜Z10.1–12.9 雙層腰段＋45° T 頭＋Ø9 頸＋深分叉平肩方扣頭"""
    r_pin = PIN_DRIVE_D / 2.0       # 4.3 (Z=7.3..10.1)
    r_grv = GROOVE_D / 2.0          # 3.6 (Z=10.1..12.9 雙層腰段，可容納 2 片 1.2 mm 連桿)
    r_th = THEAD_D / 2.0            # 7.1 (Ø14.2 mm，Z=12.9->16.4 45° 平滑擴張 0 支撐)
    r_neck = NECK_D / 2.0           # 4.5 (Z=16.8..20.0)

    pts_cw = [
        (0.0, 20.0),
        (r_neck, 20.0),
        (r_neck, 16.8),
        (r_th, 16.8),
        (r_th, 16.4),
        (r_grv, 12.9),
        (r_grv, 10.1),
        (r_pin, 10.1),
        (r_pin, 7.7),
        (r_pin - 0.4, 7.3),
        (0.0, 7.3),
    ]
    body = revolve_profile(pts_cw[::-1], 48)

    # 頂端分叉方扣頭：5.4×5.4 R0.3 圓角方柱＋0° 平肩倒鉤 (±3.28 對 5.8 孔，過盈 0.38 mm/側)＋深 U 型圓根分叉槽
    shank_2d = round_2d(m3d.CrossSection.square([5.4, 5.4], center=True), 0.3)
    shank = m3d.Manifold.extrude(shank_2d, 3.8).translate([0.0, 0.0, 19.7])
    barb_xz = m3d.CrossSection([[
        (-2.2, 22.6),
        (2.2, 22.6),
        (3.28, 22.6),
        (3.28, 23.0),
        (2.18, 24.1),
        (-2.18, 24.1),
        (-3.28, 23.0),
        (-3.28, 22.6),
    ]])
    barbs = m3d.Manifold.extrude(barb_xz, 4.8).rotate([90.0, 0.0, 0.0]).translate([0.0, 2.4, 0.0])
    split_rect = m3d.Manifold.cube([1.8, 9.6, 7.5], center=False).translate([-0.9, -4.8, 17.0])
    split_root = m3d.Manifold.cylinder(9.6, 0.9, circular_segments=24).rotate([90.0, 0.0, 0.0]).translate([0.0, 4.8, 17.0])
    return (body + shank + barbs) - (split_rect + split_root)


def build_p6a_gravity_cup() -> m3d.Manifold:
    """P6a: 正放杯底貼床 0 支撐｜總高 35 mm 深杯（下階 Z24.5–36.5 深 12 mm / Ø42.6，上階 Z36.5–55.0 深 18.5 mm / Ø46.2）"""
    r_out = TRAY_OD / 2.0           # 25.5
    r_up = TRAY_UPPER_ID / 2.0      # 23.1
    r_lo = TRAY_LOWER_ID / 2.0      # 21.3 (Ø42.6)
    z_floor = TRAY_Z0 + 2.5         # 22.5 (中央沉孔區)
    z_ring = TRAY_Z0 + 4.5          # 24.5 (R10..21.3 抬高承托環，高於 P6b 扣頭頂 Z24.1)
    z_up_seat = TRAY_Z0 + 16.5      # 36.5 (R21.6..23.1 Ø45 平座，下階深 12.0 mm)
    z_top = TRAY_Z0 + 35.0          # 55.0 (總杯高 35.0 mm，上階深 18.5 mm / 總包覆 30.5 mm)

    pts_cw = [
        (0.0, z_floor),
        (8.0, z_floor),
        (10.0, z_ring),
        (r_lo, z_ring),
        (r_lo, z_up_seat - 0.5),    # 36.0
        (21.6, z_up_seat),          # 36.5
        (r_up, z_up_seat),
        (r_up, z_top - 0.6),        # 54.4
        (r_up + 0.6, z_top),        # 23.7, 55.0
        (r_out - 0.5, z_top),       # 25.0, 55.0 (1.3 mm 平唇)
        (r_out, z_top - 0.5),
        (r_out, TRAY_Z0 + 0.5),
        (r_out - 0.5, TRAY_Z0),
        (0.0, TRAY_Z0),
    ]
    cup = revolve_profile(pts_cw[::-1], 56)
    sq_cs = round_2d(m3d.CrossSection.square([5.8, 5.8], center=True), 0.3)
    sq_hole = m3d.Manifold.extrude(sq_cs, 3.0).translate([0.0, 0.0, TRAY_Z0 - 0.2])
    cbore = m3d.Manifold.cylinder(3.8, 6.2, circular_segments=32).translate([0.0, 0.0, z_floor - 0.05])
    sq_ch = m3d.Manifold.batch_hull([
        m3d.Manifold.extrude(sq_cs.offset(0.5, m3d.JoinType.Round), 0.05).translate([0.0, 0.0, TRAY_Z0 - 0.1]),
        m3d.Manifold.extrude(sq_cs, 0.05).translate([0.0, 0.0, TRAY_Z0 + 0.4]),
    ])
    return cup - sq_hole - cbore - sq_ch


def build_p1b_rear_blind_cavities(outer_2d: m3d.CrossSection, to_slope_frame) -> m3d.Manifold:
    """Build sealed bottom-entry 45-degree stepped rear corner cavities (>= 2.2 mm roof)."""
    rear_box = m3d.CrossSection.square([160.0, 60.0], center=False).translate([-80.0, Y_REAR + 25.0])
    cav_all = round_2d((outer_2d.offset(-4.0) - stadium_cs(R_TRACK + 3.5, CENTER_DIST, segs=64)) ^ rear_box, 1.5)
    # 平行於斜頂下方 2.2 mm 的實體包絡上限 (用厚 30 mm 斜切板取代 hull_points)
    roof_limit = to_slope_frame(outer_2d.offset(2.0), WALL_H_FRONT - 2.2 - 30.0, 30.0)

    cav_total = m3d.Manifold()
    for mask in (
        m3d.CrossSection.square([80.0, 120.0], center=False).translate([0.0, Y_REAR]),
        m3d.CrossSection.square([80.0, 120.0], center=False).translate([-80.0, Y_REAR]),
    ):
        cs_side = cav_all ^ mask
        if not cs_side.to_polygons():
            continue
        layers = [m3d.Manifold.extrude(cs_side, 27.1 - (P1B_BOT_Z - 0.2)).translate([0.0, 0.0, P1B_BOT_Z - 0.2])]
        dz = 0.25
        for k in range(1, 50):
            nxt_cs = cs_side.offset(-k * dz, m3d.JoinType.Round)
            if not nxt_cs.to_polygons():
                break
            layers.append(m3d.Manifold.extrude(nxt_cs, dz + 0.05).translate([0.0, 0.0, 27.0 + (k - 1) * dz]))
        cav_total = cav_total + (m3d.Manifold.batch_boolean(layers, m3d.OpType.Add) ^ roof_limit)
    return cav_total


def build_p1b_upper_track_deck(lightweight: bool = True) -> m3d.Manifold:
    """P1b: 正放貼床 Z17.2 0 支撐｜後牆 42 mm＋底部 45° 封頂隱藏暗腔＋外觀零開孔"""
    outer_2d = outer_shell_cs(R_OUT, 4.0)
    slope_deg = math.degrees(math.atan2(WALL_H_REAR - WALL_H_FRONT, REAR_MAX_Y - FRONT_WALL_Y))
    cos_s = math.cos(math.radians(slope_deg))

    def to_slope_frame(cs_2d: m3d.CrossSection, z_front: float, h: float = 0.1) -> m3d.Manifold:
        cs_local = cs_2d.translate([0.0, -FRONT_WALL_Y]).scale([1.0, 1.0 / cos_s])
        return m3d.Manifold.extrude(cs_local, h).rotate([slope_deg, 0.0, 0.0]).translate([0.0, FRONT_WALL_Y, z_front])

    poly0 = outer_2d.offset(-0.5, m3d.JoinType.Round).to_polygons()[0]
    poly1 = outer_2d.to_polygons()[0]
    pts_bot = np.array([[p[0], p[1], P1B_BOT_Z] for p in poly0] + [[p[0], p[1], P1B_BOT_Z + 0.5] for p in poly1], dtype=np.float64)
    v_mid = np.asarray(to_slope_frame(outer_2d, WALL_H_FRONT - 1.0, 0.1).to_mesh().vert_properties[:, :3], dtype=np.float64)
    v_top = np.asarray(to_slope_frame(outer_2d.offset(-1.0, m3d.JoinType.Round), WALL_H_FRONT, 0.1).to_mesh().vert_properties[:, :3], dtype=np.float64)
    clip_bot = m3d.Manifold.cube([260.0, 360.0, 80.0], center=False).translate([-130.0, -160.0, P1B_BOT_Z])
    deck = m3d.Manifold.hull_points(np.vstack([pts_bot, v_mid, v_top]).tolist()) ^ clip_bot

    track_cs = stadium_cs(R_TRACK, CENTER_DIST, segs=64)
    deck = deck - m3d.Manifold.extrude(track_cs, 45.0).translate([0.0, 0.0, P1B_DECK_TOP_Z])
    in_chamfer = m3d.Manifold.batch_hull([
        to_slope_frame(track_cs, WALL_H_FRONT - 1.0, 0.1),
        to_slope_frame(stadium_cs(R_TRACK + 1.0, CENTER_DIST, segs=64), WALL_H_FRONT, 3.0),
    ])
    deck = deck - in_chamfer

    # 滑槽直接貫穿 P1B_BOT_Z..P1B_DECK_TOP_Z，使外壓緣底面 Z17.2 直接貼床 0 支撐
    slot_outer = stadium_cs(R_MID + SLOT_W / 2.0, CENTER_DIST, segs=64)
    deck = deck - m3d.Manifold.extrude(slot_outer, 4.5).translate([0.0, 0.0, P1B_BOT_Z - 0.5])

    if lightweight:
        deck = deck - build_p1b_rear_blind_cavities(outer_2d, to_slope_frame)

    # 側扣凸耳＋45° 尖拱頂扣槽＋45° 斜頂副扣槽 (全數 0 支撐)
    deck = add_snap_ears(deck, P1B_BOT_Z, P1B_BOT_Z + 11.5, bot_c=0.5, top_c=0.8)
    for sx in (-1.0, 1.0):
        for sy in SNAP_SIDE_Y:
            cx_slot = sx * (R_OUT - 3.3 + 1.7)
            pock_2d = m3d.CrossSection([[
                (cx_slot - 1.2, 17.0),
                (cx_slot + 1.2, 17.0),
                (cx_slot + 1.2, 23.5),
                (cx_slot, 24.7),
                (cx_slot - 1.2, 23.5),
            ]])
            pock = m3d.Manifold.extrude(pock_2d, 6.2).rotate([90.0, 0.0, 0.0]).translate([0.0, sy + 3.1, 0.0])
            if sx > 0:
                catch_2d = m3d.CrossSection([[
                    (cx_slot + 0.8, 20.8),
                    (cx_slot + 1.9, 20.8),
                    (cx_slot + 1.9, 22.8),
                    (cx_slot + 1.2, 23.5),
                    (cx_slot + 0.8, 23.5),
                ]])
            else:
                catch_2d = m3d.CrossSection([[
                    (cx_slot - 1.9, 20.8),
                    (cx_slot - 0.8, 20.8),
                    (cx_slot - 0.8, 23.5),
                    (cx_slot - 1.2, 23.5),
                    (cx_slot - 1.9, 22.8),
                ]])
            catch = m3d.Manifold.extrude(catch_2d, 6.2).rotate([90.0, 0.0, 0.0]).translate([0.0, sy + 3.1, 0.0])
            deck = deck - pock - catch
    return deck


def build_p5_flush_snap_cover(lightweight: bool = True) -> m3d.Manifold:
    """P5: 倒置純平面貼床 0 支撐｜實心蓋＋背面淺槽＋深分叉平肩正交彈扣腳 (過盈 0.35 mm/側)"""
    r_in_lip = R_MID - SLOT_W / 2.0  # 40.9 mm
    cover_cs = stadium_cs(r_in_lip, CENTER_DIST, segs=64)
    cover = chamfered_extrude_2d(cover_cs, P1B_BOT_Z, P1B_DECK_TOP_Z, bot_c=0.35, top_c=0.5)

    if lightweight:
        pock_l = round_2d(m3d.CrossSection.square([17.0, 52.0], center=False).translate([-31.0, -24.0]), 3.0)
        pock_r = round_2d(m3d.CrossSection.square([17.0, 52.0], center=False).translate([14.0, -24.0]), 3.0)
        cover = cover - m3d.Manifold.extrude(pock_l + pock_r, 1.2).translate([0.0, 0.0, P1B_BOT_Z - 0.3])

    front_pocket = m3d.Manifold.cylinder(1.4, AXLE_D / 2.0 + 0.25, circular_segments=36).translate([0.0, Y_FRONT, P1B_BOT_Z - 0.2])
    cover = cover - front_pocket

    for sy in SNAP_Y_LIST:
        pin_rev = revolve_profile([
            (0.0, 2.5),
            (3.6, 2.5),
            (4.55, 3.45),
            (4.55, 4.2),
            (4.05, 4.2),
            (4.05, P1B_BOT_Z + 0.2),
            (0.0, P1B_BOT_Z + 0.2),
        ], 36).translate([0.0, sy, 0.0])
        ortho_trim = m3d.Manifold.cube([12.0, 7.6, 17.5], center=True).translate([0.0, sy, 10.2])
        split_rect = m3d.Manifold.cube([2.0, 12.0, 11.2], center=False).translate([-1.0, sy - 6.0, 2.2])
        split_root = m3d.Manifold.cylinder(12.0, 1.0, circular_segments=24).rotate([90.0, 0.0, 0.0]).translate([0.0, sy + 6.0, 13.0])
        cover = cover + ((pin_rev ^ ortho_trim) - (split_rect + split_root))
    return cover


def measure_cclip_throat(p7: m3d.Manifold, x_center: float = 0.0) -> float:
    sec = p7.slice(0.6)
    polys = sec.to_polygons()
    pts = np.vstack(polys)
    left_pts = pts[(pts[:, 0] < x_center - 0.5) & (pts[:, 0] > x_center - 4.5) & (pts[:, 1] >= -5.3) & (pts[:, 1] <= -1.2)]
    right_pts = pts[(pts[:, 0] > x_center + 0.5) & (pts[:, 0] < x_center + 4.5) & (pts[:, 1] >= -5.3) & (pts[:, 1] <= -1.2)]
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
        "file": f"Exports/v17/parts/{filename}",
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
    p7_unit = build_p7_flat_cclip_link(throat_w=6.75)
    p6b_unit = build_p6b_tslot_drive_pin()
    p6a_unit = build_p6a_gravity_cup()
    p1b = build_p1b_upper_track_deck(lightweight=True)
    p5 = build_p5_flush_snap_cover(lightweight=True)

    # 1. 雙端 C 扣真喉寬實測
    x_right_mid = L_PITCH + 1.3
    w_std = measure_cclip_throat(p7_unit, 0.0)
    w_right = measure_cclip_throat(p7_unit, x_right_mid)
    assert abs(w_std - 6.75) < 0.05, f"左端 C 扣有效喉寬偏差: {w_std}"
    assert abs(w_right - 6.75) < 0.05, f"右端 C 扣有效喉寬偏差: {w_right}"

    # 2. P2 垂直降入 (dz=0..30) & P1b 側扣入扣 (+2.0 mm, 單臂內縮 0.7 mm) 與上拉防脫
    for dz in np.arange(0.0, 30.5, 0.5):
        assert float((p2.translate([0.0, 0.0, float(dz)]) ^ p1a).volume()) < 1e-3, f"P2 降入干涉 dz={dz}"
    for sx in (-1.0, 1.0):
        for sy in SNAP_SIDE_Y:
            arm_roi = p1a ^ m3d.Manifold.cube([6.0, 8.0, 11.0], center=True).translate([sx * 76.2, sy, 19.3])
            v_clip = float((arm_roi.translate([-sx * 0.7, 0.0, 0.0]) ^ p1b.translate([0.0, 0.0, 2.0])).volume())
            assert v_clip < 1e-3, f"側扣入扣過盈 sx={sx} sy={sy}: {v_clip}"
    v_p1b_pull = float((p1b.translate([0.0, 0.0, 1.5]) ^ p1a).volume())
    assert v_p1b_pull > 5.0, f"P1b 側扣防脫不足: {v_p1b_pull}"

    # 3. 180 全周起點 (雙層 P7 均對固定件零干涉) ＋ 72 組 1° 齒相位＋最壞 -0.45 mm 落座檢查
    total_len = 2.0 * CENTER_DIST + 2.0 * math.pi * R_MID
    signed_gaps = []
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
            z_lnk = Z_LINK_EVEN if (k % 2 == 0) else Z_LINK_ODD
            lnk_d = p7_unit.rotate([0.0, 0.0, ang_d]).translate([x1, y1, z_lnk - 0.2])
            assert float((lnk_d ^ fixed_asm).volume()) < 1e-3, f"180 sweep s0={s0:.2f} k={k} 撞固定件"

    assert (Z_LINK_EVEN - 0.45) - SPROCKET_Z1 >= 0.3, "最壞 -0.45 mm 落座對 P2 星輪餘隙不足 0.3 mm"
    p6b_settled = p6b_unit.translate([0.0, 0.0, -0.2])
    for deg in range(72):
        pts_d, _ = solve_8_chain_positions(math.radians(float(deg)) * R_MID)
        p2_d = p2_raw.rotate([0.0, 0.0, float(deg)]).translate([0.0, Y_FRONT, 0.0])
        for k in range(8):
            x1, y1 = pts_d[k]
            x2, y2 = pts_d[(k + 1) % 8]
            ang_d = math.degrees(math.atan2(y2 - y1, x2 - x1))
            z_lnk = Z_LINK_EVEN if (k % 2 == 0) else Z_LINK_ODD
            v_p = float((p2_d ^ p6b_settled.translate([x1, y1, 0.0])).volume())
            v_l = float((p2_d ^ p7_unit.rotate([0.0, 0.0, ang_d]).translate([x1, y1, z_lnk - 0.45])).volume())
            assert v_p < 1e-3 and v_l < 1e-3, f"deg={deg} P2 齒交接干涉 k={k}: pin={v_p}, link={v_l}"

    # 4. 名義態 & 重力落座態 (-0.2 mm) 全體 28 件零干涉 ＋ 三瓶徑落座零干涉 ＋ 雙重防拔驗證
    pts8, _ = solve_8_chain_positions(0.0)
    links_asm, pins_asm, cups_asm = [], [], []
    for k in range(8):
        x, y = pts8[k]
        x2, y2 = pts8[(k + 1) % 8]
        ang = math.degrees(math.atan2(y2 - y, x2 - x))
        z_lnk = Z_LINK_EVEN if (k % 2 == 0) else Z_LINK_ODD
        pins_asm.append((f"P6b_pin_{k}", p6b_unit.translate([x, y, 0.0])))
        cups_asm.append((f"P6a_cup_{k}", p6a_unit.translate([x, y, 0.0])))
        links_asm.append((f"P7_link_{k}", p7_unit.rotate([0.0, 0.0, ang]).translate([x, y, z_lnk])))

    cup_pin_unit = p6a_unit + p6b_unit
    for d_bot, z_bot in [(45.0, TRAY_Z0 + 16.52), (42.0, TRAY_Z0 + 4.52), (41.0, TRAY_Z0 + 4.52)]:
        bot_cyl = m3d.Manifold.cylinder(60.0, d_bot / 2.0, circular_segments=48).translate([0.0, 0.0, z_bot])
        v_nom_b = float((bot_cyl ^ cup_pin_unit).volume())
        v_rel_b = float((bot_cyl.translate([0.0, 0.0, -0.2]) ^ (p6a_unit.translate([0.0, 0.0, -0.2]) + p6b_unit)).volume())
        assert v_nom_b < 1e-3 and v_rel_b < 1e-3, f"Ø{d_bot} 瓶身落座干涉: nom={v_nom_b}, rel={v_rel_b}"

    # 35 mm 深杯於 180 全周起點對固定件與相鄰深杯零干涉
    for idx in range(0, 180, 5):
        pts_c, _ = solve_8_chain_positions(total_len * idx / 180.0)
        for k in range(8):
            ck = p6a_unit.translate([pts_c[k][0], pts_c[k][1], -0.2])
            assert float((ck ^ fixed_asm).volume()) < 1e-3, f"深杯 s_idx={idx} k={k} 撞固定件"
            cn = p6a_unit.translate([pts_c[(k + 1) % 8][0], pts_c[(k + 1) % 8][1], -0.2])
            assert float((ck ^ cn).volume()) < 1e-3, f"深杯 s_idx={idx} k={k} 鄰杯互撞"

    for label, dz_drop in [("nominal", 0.0), ("gravity_settled", -0.2)]:
        asm_chk = (
            [("P1a", p1a), ("P2", p2), ("P1b", p1b), ("P5", p5)]
            + [(n, m.translate([0.0, 0.0, dz_drop])) for n, m in pins_asm]
            + [(n, m.translate([0.0, 0.0, dz_drop])) for n, m in cups_asm]
            + [(n, m.translate([0.0, 0.0, dz_drop])) for n, m in links_asm]
        )
        for i in range(len(asm_chk)):
            for j in range(i + 1, len(asm_chk)):
                v = float((asm_chk[i][1] ^ asm_chk[j][1]).volume())
                assert v < 1e-3, f"{label} 組裝干涉 {asm_chk[i][0]} vs {asm_chk[j][0]}: {v}"

    # P6b T 頭對雙側軌道壓緣防拔 ＋ P6a 杯對 P6b 頂方扣防拔 ＋ P5 內蓋對 P1a 防浮
    pin_up = p6b_unit.translate([pts8[0][0], pts8[0][1], 1.8])
    v_pin_outer = float((pin_up ^ p1b).volume())
    v_pin_inner = float((pin_up ^ p5).volume())
    assert v_pin_outer > 10.0 and v_pin_inner > 10.0, f"T 頭雙側防拔不足: out={v_pin_outer}, in={v_pin_inner}"
    v_cup_pull = float((p6a_unit.translate([0.0, 0.0, 1.5]) ^ p6b_unit).volume())
    assert v_cup_pull > 1.5, f"P6a 與 P6b 卡扣防拔不足: {v_cup_pull}"
    v_p5_pull = float((p5.translate([0.0, 0.0, 1.0]) ^ p1a).volume())
    assert v_p5_pull > 10.0, f"P5 防浮不足: {v_p5_pull}"

    # 5. P1b 隱藏暗腔頂面封閉與 >= 2.0 mm 實心封頂檢查 + 實體數檢查
    assert len(p1a.decompose()) == 1 and len(p1b.decompose()) == 1, "P1a / P1b 出現孤島!"
    p1b_solid_top = build_p1b_upper_track_deck(lightweight=False)
    slope_r = (WALL_H_REAR - WALL_H_FRONT) / (REAR_MAX_Y - FRONT_WALL_Y)
    p1b_cav_only = p1b_solid_top - p1b
    cav_verts = np.asarray(p1b_cav_only.to_mesh().vert_properties[:, :3], dtype=np.float64)
    cav_max_z = float(cav_verts[:, 2].max())
    cav_roof_margins = (WALL_H_FRONT + (cav_verts[:, 1] - FRONT_WALL_Y) * slope_r) - cav_verts[:, 2]
    min_roof_margin = float(cav_roof_margins.min())
    assert min_roof_margin >= 2.0, f"P1b 暗腔頂蓋過薄: min_roof_margin={min_roof_margin:.2f} mm"

    # 省料計算 (與 v15 實測對照)
    v15_p1a_cm3, v15_p1b_cm3, v15_total_cm3 = 222.02, 146.21, 570.63
    v16_p1a_cm3 = round(float(p1a.volume()) / 1000.0, 2)
    v16_p1b_cm3 = round(float(p1b.volume()) / 1000.0, 2)
    vol_solid = (
        build_p1a_lower_base(lightweight=False).volume()
        + build_p2_front_wheel_5star(lightweight=False).volume()
        + p1b_solid_top.volume()
        + build_p5_flush_snap_cover(lightweight=False).volume()
        + 8.0 * (p6a_unit.volume() + p6b_unit.volume() + p7_unit.volume())
    )
    vol_light = p1a.volume() + p2.volume() + p1b.volume() + p5.volume() + 8.0 * (p6a_unit.volume() + p6b_unit.volume() + p7_unit.volume())
    saving_pct = round(100.0 * (vol_solid - vol_light) / vol_solid, 2)
    saving_vs_v15_pct = round(100.0 * (v15_total_cm3 - vol_light / 1000.0) / v15_total_cm3, 2)

    # 匯出 7 個 0 支撐貼床 STL
    parts_report = {
        "P1a_lower_base": export_part_stl("P1a", p1a, "P1a_lower_base.stl"),
        "P1b_upper_track_deck": export_part_stl("P1b", p1b.translate([0.0, 0.0, -P1B_BOT_Z]), "P1b_upper_track_deck.stl"),
        "P2_front_wheel_5star": export_part_stl("P2", place_flat_z0(p2_raw, False), "P2_front_wheel_5star.stl"),
        "P5_flush_cover_inverted": export_part_stl("P5", place_flat_z0(p5, True), "P5_flush_cover_inverted.stl"),
        "P6a_gravity_cup": export_part_stl("P6a", place_flat_z0(p6a_unit, False), "P6a_gravity_cup.stl"),
        "P6b_tslot_drive_pin": export_part_stl("P6b", place_flat_z0(p6b_unit, False), "P6b_tslot_drive_pin.stl"),
        "P7_flat_cclip_link": export_part_stl("P7", place_flat_z0(p7_unit, False), "P7_flat_cclip_link.stl"),
    }

    asm_all_list = [p1a, p2, p1b, p5] + [m for _, m in pins_asm] + [m for _, m in cups_asm] + [m for _, m in links_asm]
    asm_stl_tm = r11.b.manifold_to_trimesh(m3d.Manifold.compose(asm_all_list))
    asm_stl_tm.export(str(EXPORT_DIR / "model.stl"))

    cache = {}
    for key, m_raw in [("P1a", p1a), ("P2", p2), ("P6b", p6b_unit), ("P7", p7_unit), ("P1b", p1b), ("P5", p5), ("P6a", p6a_unit)]:
        tm = r11.b.manifold_to_trimesh(m_raw)
        cache[key] = (tm, r11.extract_crease_edges(tm, 24.0))
    col_map = {s[1]: s[4] for s in STEP_SPECS_V17}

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
        z_lnk = Z_LINK_EVEN if (k % 2 == 0) else Z_LINK_ODD
        asm_instances.append(mk_inst(f"P6b_{k}", "P6b", dx=x, dy=y))
        asm_instances.append(mk_inst(f"P7_{k}", "P7", dx=x, dy=y, dz=z_lnk, rot_z=ang))
        asm_instances.append(mk_inst(f"P6a_{k}", "P6a", dx=x, dy=y))
    r11.export_exploded_glb(asm_instances, EXPORT_DIR / "model.glb")

    # 7 步爆炸分層
    DZ = {"P1a": 0.0, "P2": 32.0, "P6b": 62.0, "P7_even": 92.0, "P7_odd": 100.0, "P1b": 132.0, "P5": 176.0, "P6a": 208.0}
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
        z_lnk = (Z_LINK_EVEN + DZ["P7_even"]) if (k % 2 == 0) else (Z_LINK_ODD + DZ["P7_odd"])
        exp_instances.append(mk_inst(f"P6b_{k}", "P6b", dx=x, dy=y, dz=DZ["P6b"]))
        exp_instances.append(mk_inst(f"P7_{k}", "P7", dx=x, dy=y, dz=z_lnk, rot_z=ang))
        exp_instances.append(mk_inst(f"P6a_{k}", "P6a", dx=x, dy=y, dz=DZ["P6a"]))
    r11.export_exploded_glb(exp_instances, EXPORT_DIR / "exploded.glb")

    cov_img, _ = r11.render_scene_ortho(asm_instances, np.array([0.62, -0.68, 0.39]), 1200, 900, margin_frac=0.08)
    cov_img.save(str(PREVIEW_DIR / "cover.png"))

    W, H, VIEW_W = 2000, 1400, 1260
    view_img, cam = r11.render_scene_ortho(exp_instances, np.array([0.62, -0.68, 0.39]), VIEW_W, H, margin_frac=0.10)
    canvas = Image.new("RGB", (W, H), (246, 248, 251))
    canvas.paste(view_img, (0, 0))
    draw = ImageDraw.Draw(canvas)
    draw.text((42, 28), f"SpiceSpin Flat-8 v17 — P6a 35 mm 深杯防倒定版（相容 v16）", fill=(24, 33, 47), font=r11.load_font(34))
    draw.text((42, 74), f"僅 P6a 升級總高 35 mm（Ø41/42 下階深 12 mm / Ø45 上階深 18.5 mm）｜其餘 6 件沿用 v16 免重印", fill=(86, 98, 114), font=r11.load_font(20))

    w2p = cam["world_to_px"]
    for y_ax in (Y_FRONT, Y_REAR):
        pts_l = np.array([[0.0, y_ax, 0.0], [0.0, y_ax, 200.0]])
        lx, ly, _ = w2p(pts_l)
        r11.draw_dashed_line(draw, (float(lx[0]), float(ly[0])), (float(lx[1]), float(ly[1])), (130, 146, 168), width=2)

    mx01 = 0.5 * (pts8[0][0] + pts8[1][0])
    my01 = 0.5 * (pts8[0][1] + pts8[1][1])
    anchors = [
        {"step": 1, "pt": (R_OUT, 35.0, 9.0), "side": "right"},
        {"step": 2, "pt": (-73.0, Y_FRONT, 37.2), "side": "left"},
        {"step": 3, "pt": (pts8[2][0], pts8[2][1], 77.0), "side": "right"},
        {"step": 4, "pt": (mx01, my01, 108.0), "side": "right"},
        {"step": 5, "pt": (R_OUT, 35.0, 162.0), "side": "right"},
        {"step": 6, "pt": (26.0, 12.0, 194.0), "side": "right"},
        {"step": 7, "pt": (pts8[2][0] + 22.0, pts8[2][1], 235.0), "side": "right"},
    ]
    left_items, right_items = [], []
    for anc in anchors:
        px, py, _ = w2p(np.array([anc["pt"]]))
        item = {"step": anc["step"], "ax": float(px[0]), "ay": float(py[0])}
        (left_items if anc["side"] == "left" else right_items).append(item)
    for items in (left_items, right_items):
        items.sort(key=lambda d: d["ay"])
        for i in range(1, len(items)):
            if items[i]["ay"] - items[i - 1]["ay"] < 52:
                items[i]["ay"] = items[i - 1]["ay"] + 52

    f_badge = r11.load_font(20)
    col_step = {s[0]: s[4] for s in STEP_SPECS_V17}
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
    draw.text((px0 + 28, py0 + 24), "v17 全機 0 支撐組裝順序（7 種 / 28 件）", fill=(24, 33, 47), font=r11.load_font(25))
    draw.text((px0 + 28, py0 + 64), f"P6a 升級 35 mm 深杯（單杯 {p6a_unit.volume()/1000.0:.2f} cm³）｜全機 {vol_light/1000.0:.1f} cm³", fill=(86, 98, 114), font=r11.load_font(18))
    draw.line([(px0 + 24, py0 + 100), (px1 - 24, py0 + 100)], fill=(230, 235, 242), width=2)

    y_cur, row_h = py0 + 120, 174
    f_num, f_name, f_desc = r11.load_font(22), r11.load_font(24), r11.load_font(18)
    for step, code, title, qty, col, desc in STEP_SPECS_V17:
        cx_b, cy_b = px0 + 48, y_cur + 30
        draw.ellipse([cx_b - 19, cy_b - 19, cx_b + 19, cy_b + 19], fill=(35, 46, 62))
        stxt = str(step)
        tw, th = draw.textbbox((0, 0), stxt, font=f_num)[2:]
        draw.text((cx_b - tw / 2, cy_b - th / 2 - 2), stxt, fill=(255, 255, 255), font=f_num)
        draw.rounded_rectangle([px0 + 82, y_cur + 11, px0 + 122, y_cur + 49], radius=7, fill=col, outline=(80, 90, 102), width=1)
        draw.text((px0 + 140, y_cur + 13), f"{code}  {title}  (×{qty})", fill=(24, 33, 47), font=f_name)
        draw.text((px0 + 140, y_cur + 56), desc, fill=(88, 100, 118), font=f_desc)
        if step < 7:
            draw.line([(px0 + 28, y_cur + row_h - 28), (px1 - 28, y_cur + row_h - 28)], fill=(240, 243, 247), width=1)
        y_cur += row_h

    canvas.save(str(PREVIEW_DIR / "exploded_colored.png"))

    bounds = asm_stl_tm.bounds
    dims = (bounds[1] - bounds[0]).tolist()
    build_info = {
        "revision": "v17",
        "title": "SpiceSpin Flat-8 v17 (7 種 / 28 件｜P6a 35 mm 深杯防倒定版，100% 相容 v16)",
        "verified": True,
        "watertight": True,
        "zero_support_all_parts": True,
        "dimensions_mm": {"x": round(dims[0], 2), "y": round(dims[1], 2), "z": round(dims[2], 2)},
        "cup_upgrade_v17": {
            "total_cup_height_mm": 35.0,
            "lower_id_mm": TRAY_LOWER_ID,
            "lower_step_depth_mm": 12.0,
            "small_bottle_total_enclosure_mm": 30.5,
            "upper_id_mm": TRAY_UPPER_ID,
            "upper_step_depth_mm": 18.5,
            "compatible_with_v16_frame_and_pin": True,
        },
        "lightweight_metrics": {
            "solid_baseline_cm3": round(vol_solid / 1000.0, 2),
            "lightweight_total_cm3": round(vol_light / 1000.0, 2),
            "material_saved_vs_solid_pct": saving_pct,
            "p6a_single_cm3": round(float(p6a_unit.volume()) / 1000.0, 2),
            "p1a_v16_cm3": v16_p1a_cm3,
            "p1b_v16_cm3": v16_p1b_cm3,
            "p1b_cavity_max_z_mm": round(float(cav_max_z), 2),
            "p1b_cavity_min_roof_margin_mm": round(min_roof_margin, 2),
        },
        "parts": parts_report,
        "print_guide": PRINT_GUIDE_V17,
        "engineering_verification": {
            "signed_closure_gap_range_mm": [round(min(signed_gaps), 4), round(max(signed_gaps), 4)],
            "sweep_180_phases_zero_interference": True,
            "deep_cup_35mm_sweep_zero_interference": True,
            "p2_72_tooth_phases_zero_interference": True,
            "p2_drop_in_z0_to_30_zero_interference": True,
            "cclip_measured_throat_left_mm": round(w_std, 3),
            "cclip_measured_throat_right_mm": round(w_right, 3),
            "worst_case_p7_clearance_above_p2_mm": round((Z_LINK_EVEN - 0.45) - SPROCKET_Z1, 3),
            "three_bottle_seating_45_42_41_zero_interference": True,
            "nominal_and_gravity_settled_zero_interference": True,
            "p1b_rear_blind_cavity_sealed_no_puncture": True,
            "p6b_outer_pull_lock_overlap_mm3": round(v_pin_outer, 2),
            "p6b_inner_pull_lock_overlap_mm3": round(v_pin_inner, 2),
            "p6a_cup_snap_lock_overlap_mm3": round(v_cup_pull, 2),
            "p5_cover_snap_overlap_mm3": round(v_p5_pull, 2),
            "p1b_side_clip_pull_overlap_mm3": round(v_p1b_pull, 2),
            "all_fit_a1_bed_250mm": True,
        },
    }
    (EXPORT_DIR / "build.json").write_text(json.dumps(build_info, indent=2, ensure_ascii=False))
    print("BUILD_V17_OK", json.dumps({
        "elapsed_s": round(time.time() - t0, 2),
        "dimensions_mm": build_info["dimensions_mm"],
        "p6a_single_cm3": build_info["lightweight_metrics"]["p6a_single_cm3"],
        "total_cm3": build_info["lightweight_metrics"]["lightweight_total_cm3"],
        "parts_count": len(parts_report),
    }, ensure_ascii=False))


if __name__ == "__main__":
    main()
