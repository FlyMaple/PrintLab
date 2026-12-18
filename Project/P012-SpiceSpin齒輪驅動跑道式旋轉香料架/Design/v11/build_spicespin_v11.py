import json
import math
from pathlib import Path
import manifold3d as m3d
import numpy as np
import trimesh

PROJECT_DIR = Path(__file__).resolve().parents[2]
EXPORT_DIR = PROJECT_DIR / "Exports" / "v11"
PARTS_DIR = EXPORT_DIR / "parts"
EXPORT_DIR.mkdir(parents=True, exist_ok=True)
PARTS_DIR.mkdir(parents=True, exist_ok=True)

# === 16 節滾子鏈條 + 瘦齒外開式 8 齒星形鏈輪核心幾何 (單位: mm) ===
R_MID = 38.0
L16 = 2.0 * R_MID * math.sin(math.pi / 8.0)   # 29.084 mm
CENTER_DIST = 4.0 * L16                       # 116.336 mm
Y_FRONT = -CENTER_DIST / 2.0                  # -58.168 mm
Y_REAR = CENTER_DIST / 2.0                    # +58.168 mm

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
P1B_DECK_TOP_Z = 17.6
SLOT_W = 10.2
WALL_H_FRONT = 20.5
WALL_H_REAR = 47.0

TRAY_Z0 = 17.8
TRAY_OD = 51.0
TRAY_UPPER_ID = 46.2
TRAY_LOWER_ID = 43.0

AXLE_D = 10.0
GEAR_BORE_D = 10.6
BASE_BORE_D = 10.3

PIN_ROLLER_D = 9.0
FLANGE_D = 14.6
SLOT_ELONG = 0.8
A1_BED_LIMIT = 250.0


def round_2d(cs: m3d.CrossSection, r: float) -> m3d.CrossSection:
    """對 2D 外輪廓尖角做圓角過渡"""
    return cs.offset(-r, m3d.JoinType.Round).offset(r, m3d.JoinType.Round)


def revolve_profile(pts_rz: list[tuple[float, float]], segs: int = 56) -> m3d.Manifold:
    """以 (R, Z) 截面輪廓繞 Z 軸旋轉 360° 產生高精度倒圓/倒角實體"""
    return m3d.Manifold.revolve(m3d.CrossSection([pts_rz]), segs)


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


def outer_shell_cs(r_out: float = R_OUT, corner_r: float = 4.0) -> m3d.CrossSection:
    """外殼 2D 輪廓：前端切齊，後端兩垂直角帶 R4.0 mm 大圓角"""
    raw = (
        stadium_cs(r_out, CENTER_DIST, segs=64)
        + m3d.CrossSection.square([r_out * 2.0, r_out], center=False).translate([-r_out, Y_REAR])
    ) ^ m3d.CrossSection.square([300.0, 400.0], center=False).translate([-150.0, FRONT_WALL_Y])
    return round_2d(raw, corner_r)


def chamfered_extrude_2d(cs: m3d.CrossSection, z0: float, z1: float, bot_c: float = 0.0, top_c: float = 0.0) -> m3d.Manifold:
    """對凸 2D 輪廓產生帶 45° 頂/底倒角的水密實體"""
    z_mid0 = z0 + bot_c
    z_mid1 = z1 - top_c
    parts = [m3d.Manifold.extrude(cs, (z_mid1 - z_mid0) + (0.04 if bot_c > 0 else 0.0) + (0.04 if top_c > 0 else 0.0)).translate(
        [0.0, 0.0, z_mid0 - (0.04 if bot_c > 0 else 0.0)]
    )]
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
    """產生孔口 45° 導引倒角圓錐切割體（內縮 0.15 mm 避免徑向共面碎面）"""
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


def make_open_star_sprocket_8(extra_h: float = 0.0, with_bore: bool = True) -> m3d.Manifold:
    """外開瘦齒 8 齒星形鏈輪（齒瓣外角圓角過渡＋上下軸孔 0.4 mm 倒角）"""
    root_cs = m3d.CrossSection.circle(31.5, 64)
    teeth_cs = m3d.CrossSection()
    for k in range(8):
        ang = 22.5 + 45.0 * k
        tooth_pts = [(30.5, -4.3), (38.0, -3.4), (41.0, -1.8), (41.0, 1.8), (38.0, 3.4), (30.5, 4.3)]
        teeth_cs = teeth_cs + round_2d(m3d.CrossSection([tooth_pts]), 0.8).rotate(ang)
    sp_2d = (root_cs + teeth_cs) - m3d.CrossSection.circle(GEAR_BORE_D / 2.0, 36) if with_bore else (root_cs + teeth_cs)
    h = SPROCKET_Z1 - SPROCKET_Z0 + extra_h
    sp = m3d.Manifold.extrude(sp_2d, h + 0.1).translate([0.0, 0.0, -0.05])
    # 齒輪上緣 0.35 mm 輕倒角＋軸孔上口 0.4 mm 倒角
    r_in = GEAR_BORE_D / 2.0 - 0.5 if with_bore else 1.0
    bev = revolve_profile([
        (r_in, 0.0),
        (42.0, 0.0),
        (42.0, h - 0.35),
        (40.65, h),
        (r_in, h),
    ], 73)
    sp = sp ^ bev
    if with_bore:
        sp = sp - chamfered_bore_cone(h, GEAR_BORE_D / 2.0, 0.4, top_side=True)
    return sp


def build_p8_thrust_washer() -> m3d.Manifold:
    """P8: 獨立止推墊片（外緣與內孔帶 0.12 mm 倒角）"""
    r_in = GEAR_BORE_D / 2.0
    r_out = 11.0
    c = 0.12
    pts = [
        (r_in + c, THRUST_Z0),
        (r_out - c, THRUST_Z0),
        (r_out, THRUST_Z0 + c),
        (r_out, WHEEL_Z0 - c),
        (r_out - c, WHEEL_Z0),
        (r_in + c, WHEEL_Z0),
        (r_in, WHEEL_Z0 - c),
        (r_in, THRUST_Z0 + c),
    ]
    return revolve_profile(pts, 48)


def build_p2_front_wheel() -> m3d.Manifold:
    """P2: 36 波浪大撥輪（上下外緣 0.8 mm 45° 圓潤倒角）＋ 8 齒星形鏈輪"""
    n_waves = 36
    pts = []
    n_pts = n_waves * 6
    for i in range(n_pts):
        ang = 2.0 * math.pi * i / n_pts
        r = 67.0 - 1.5 * (0.5 - 0.5 * math.cos(n_waves * ang))
        pts.append((r * math.cos(ang), r * math.sin(ang)))
    wheel_cs = m3d.CrossSection([pts]) - m3d.CrossSection.circle(GEAR_BORE_D / 2.0, 36)
    h_w = SPROCKET_Z0 - WHEEL_Z0
    wheel = m3d.Manifold.extrude(wheel_cs, h_w + 0.1).translate([0.0, 0.0, WHEEL_Z0 - 0.05])

    # 以旋轉雙錐對波浪外緣上下各做 0.8 mm 45° 倒角
    chamfer_hull = revolve_profile([
        (GEAR_BORE_D / 2.0 - 0.5, WHEEL_Z0),
        (66.2, WHEEL_Z0),
        (67.2, WHEEL_Z0 + 0.8),
        (67.2, SPROCKET_Z0 - 0.8),
        (66.2, SPROCKET_Z0),
        (GEAR_BORE_D / 2.0 - 0.5, SPROCKET_Z0),
    ], 73)
    wheel = (wheel ^ chamfer_hull) - chamfered_bore_cone(WHEEL_Z0, GEAR_BORE_D / 2.0, 0.4, top_side=False)

    sprocket = make_open_star_sprocket_8(extra_h=0.1).translate([0.0, 0.0, SPROCKET_Z0 - 0.1])
    return wheel + sprocket


def build_p3_rear_sprocket() -> m3d.Manifold:
    """P3: 墊高輪轂（底緣 0.4 mm 倒角）＋ 8 齒星形鏈輪"""
    hub = revolve_profile([
        (1.0, WHEEL_Z0),
        (11.6, WHEEL_Z0),
        (12.0, WHEEL_Z0 + 0.4),
        (12.0, SPROCKET_Z0 + 0.3),
        (1.0, SPROCKET_Z0 + 0.3),
    ], 48)
    sprocket = make_open_star_sprocket_8(with_bore=False).translate([0.0, 0.0, SPROCKET_Z0])
    bore = m3d.Manifold.cylinder(20.0, GEAR_BORE_D / 2.0, circular_segments=36).translate([0.0, 0.0, WHEEL_Z0 - 2.0])
    bot_ch = chamfered_bore_cone(WHEEL_Z0, GEAR_BORE_D / 2.0, 0.4, top_side=False)
    top_ch = chamfered_bore_cone(SPROCKET_Z1, GEAR_BORE_D / 2.0, 0.4, top_side=True)
    return (hub + sprocket) - bore - bot_ch - top_ch


def build_p1a_lower_base() -> m3d.Manifold:
    """P1a: 後角 R4.0 圓角 ＋ 貼床底緣 0.8 mm 防象腳倒角 ＋ 軸孔導角"""
    outer_2d = outer_shell_cs(R_OUT, 4.0)
    base = chamfered_extrude_2d(outer_2d, 0.0, P1A_TOP_Z, bot_c=0.8, top_c=0.35)

    cav_f = m3d.Manifold.cylinder(14.0, 69.0, circular_segments=72).translate([0.0, Y_FRONT, BASE_THICK])
    cav_r = m3d.Manifold.cylinder(14.0, 46.0, circular_segments=64).translate([0.0, Y_REAR, BASE_THICK])
    cav_mid = m3d.Manifold.cube([92.0, CENTER_DIST, 14.0], center=False).translate([-46.0, Y_FRONT, BASE_THICK])
    base = base - (cav_f + cav_r + cav_mid)

    # 前端撥輪窗口 (88 mm 寬) + 左右立柱 2.0 mm 圓角
    front_win_2d = round_2d(m3d.CrossSection.square([88.0, 80.0], center=False).translate([-44.0, Y_FRONT - 80.0]), 2.0)
    base = base - m3d.Manifold.extrude(front_win_2d, 13.0).translate([0.0, 0.0, 3.0])

    for yp in (Y_FRONT, Y_REAR):
        hole = m3d.Manifold.cylinder(BASE_THICK, BASE_BORE_D / 2.0, circular_segments=48).translate(
            [0.0, yp, 0.8]
        )
        ch = chamfered_bore_cone(BASE_THICK, BASE_BORE_D / 2.0, 0.4, top_side=True).translate([0.0, yp, 0.0])
        base = base - hole - ch

    for sx in (-1.0, 1.0):
        for sy in (-30.0, 30.0):
            arm_x0 = sx * 67.2 - 1.0
            arm = m3d.Manifold.cube([2.0, 5.6, 6.4], center=False).translate([arm_x0, sy - 2.8, 14.0])
            hx0 = sx * 68.2 if sx > 0 else sx * 69.2
            hook = m3d.Manifold.cube([1.0, 5.6, 1.3], center=False).translate([hx0, sy - 2.8, 18.2])
            base = base + arm + hook
    return base


def build_p1b_upper_track_deck() -> m3d.Manifold:
    """P1b: 後角 R4.0 圓角 ＋ 斜切外牆雙向 1.0 mm 45° 倒角 ＋ 滑槽上下緣 0.5 mm 倒角 ＋ 減重槽 R2.0 圓角"""
    outer_2d = outer_shell_cs(R_OUT, 4.0)
    slope_deg = math.degrees(math.atan2(WALL_H_REAR - WALL_H_FRONT, REAR_MAX_Y - FRONT_WALL_Y))
    cos_s = math.cos(math.radians(slope_deg))

    def to_slope_frame(cs_2d: m3d.CrossSection, z_front: float, h: float = 0.1) -> m3d.Manifold:
        # 先移至 FRONT_WALL_Y=0 並補償 cos(slope_deg) 投影縮放，再繞 X 軸旋轉貼合斜坡
        cs_local = cs_2d.translate([0.0, -FRONT_WALL_Y]).scale([1.0, 1.0 / cos_s])
        return (
            m3d.Manifold.extrude(cs_local, h)
            .rotate([slope_deg, 0.0, 0.0])
            .translate([0.0, FRONT_WALL_Y, z_front])
        )

    # 斜切外凸包 (底緣 0.5 mm 防象腳倒角 ＋ 頂緣內縮 1.0 mm 形成整圈 45° 外頂緣倒角)
    hull_bot0 = m3d.Manifold.extrude(outer_2d.offset(-0.5, m3d.JoinType.Round), 0.05).translate([0.0, 0.0, P1B_BOT_Z])
    hull_bot1 = m3d.Manifold.extrude(outer_2d, 0.05).translate([0.0, 0.0, P1B_BOT_Z + 0.5])
    hull_mid = to_slope_frame(outer_2d, WALL_H_FRONT - 1.0, 0.1)
    hull_top = to_slope_frame(outer_2d.offset(-1.0, m3d.JoinType.Round), WALL_H_FRONT, 0.1)
    clip_bot = m3d.Manifold.cube([260.0, 360.0, 80.0], center=False).translate([-130.0, -160.0, P1B_BOT_Z])
    deck = m3d.Manifold.batch_hull([hull_bot0, hull_bot1, hull_mid, hull_top]) ^ clip_bot

    # 軌道空間 + 軌道內壁上緣 1.0 mm 斜坡 45° 倒角
    track_cs = stadium_cs(R_TRACK, CENTER_DIST, segs=64)
    deck = deck - m3d.Manifold.extrude(track_cs, 45.0).translate([0.0, 0.0, P1B_DECK_TOP_Z])

    in_chamfer = m3d.Manifold.batch_hull([
        to_slope_frame(track_cs, WALL_H_FRONT - 1.0, 0.1),
        to_slope_frame(stadium_cs(R_TRACK + 1.0, CENTER_DIST, segs=64), WALL_H_FRONT, 3.0),
    ])
    deck = deck - in_chamfer

    # 滑面通槽 (10.2 mm) + 上下緣 0.5 mm 45° 倒角
    slot_outer = stadium_cs(R_MID + SLOT_W / 2.0, CENTER_DIST, segs=64)
    deck = deck - m3d.Manifold.extrude(slot_outer, 4.0).translate([0.0, 0.0, P1B_BOT_Z - 0.2])
    # 滑槽上緣倒角 (z=17.1..17.6, 半徑 R_MID+5.1 -> R_MID+5.6)
    slot_top_ch = m3d.Manifold.batch_hull([
        m3d.Manifold.extrude(slot_outer, 0.05).translate([0.0, 0.0, P1B_DECK_TOP_Z - 0.5]),
        m3d.Manifold.extrude(stadium_cs(R_MID + SLOT_W / 2.0 + 0.5, CENTER_DIST, segs=64), 0.2).translate(
            [0.0, 0.0, P1B_DECK_TOP_Z - 0.02]
        ),
    ])
    # 滑槽下緣倒角 (z=14.4..14.9, 半徑 R_MID+5.6 -> R_MID+5.1)
    slot_bot_ch = m3d.Manifold.batch_hull([
        m3d.Manifold.extrude(stadium_cs(R_MID + SLOT_W / 2.0 + 0.5, CENTER_DIST, segs=64), 0.2).translate(
            [0.0, 0.0, P1B_BOT_Z - 0.18]
        ),
        m3d.Manifold.extrude(slot_outer, 0.05).translate([0.0, 0.0, P1B_BOT_Z + 0.5]),
    ])
    deck = deck - slot_top_ch - slot_bot_ch

    # 後端減重盲槽 (R2.0 圓角三角柱)
    tri_r = round_2d(m3d.CrossSection([[(50.0, 125.0), (67.0, 108.0), (67.0, 125.0)]]), 2.0)
    tri_l = round_2d(m3d.CrossSection([[(-67.0, 108.0), (-50.0, 125.0), (-67.0, 125.0)]]), 2.0)
    deck = deck - m3d.Manifold.extrude(tri_r + tri_l, 40.0).translate([0.0, 0.0, 18.0])

    for sx in (-1.0, 1.0):
        for sy in (-30.0, 30.0):
            arm_slot_x = sx * 67.2 - 1.4
            arm_slot = m3d.Manifold.cube([2.8, 6.4, 7.0], center=False).translate([arm_slot_x, sy - 3.2, 14.2])
            win_x = 67.8 if sx > 0 else -72.0
            snap_win = m3d.Manifold.cube([4.2, 6.4, 1.7], center=False).translate([win_x, sy - 3.2, 18.0])
            deck = deck - arm_slot - snap_win
    return deck


def build_p4_flat_inner_cover() -> m3d.Manifold:
    """P4: 純平防塵內蓋板（上下外緣 0.5 mm 45° 平滑倒角 ＋ 前後孔口 0.4 mm 倒角）"""
    cover_cs = stadium_cs(R_MID - SLOT_W / 2.0, CENTER_DIST, segs=64)
    cover = chamfered_extrude_2d(cover_cs, P1B_BOT_Z, P1B_DECK_TOP_Z, bot_c=0.5, top_c=0.5)
    for yp in (Y_FRONT, Y_REAR):
        bore = m3d.Manifold.cylinder(4.0, BASE_BORE_D / 2.0, circular_segments=36).translate(
            [0.0, yp, P1B_BOT_Z - 0.4]
        )
        cbore = m3d.Manifold.cylinder(1.8, 7.0, circular_segments=36).translate(
            [0.0, yp, P1B_DECK_TOP_Z - 1.5]
        )
        ch_top = chamfered_bore_cone(P1B_DECK_TOP_Z, 7.0, 0.4, top_side=True).translate([0.0, yp, 0.0])
        ch_bot = chamfered_bore_cone(P1B_BOT_Z, BASE_BORE_D / 2.0, 0.4, top_side=False).translate([0.0, yp, 0.0])
        cover = cover - bore - cbore - ch_top - ch_bot
    return cover


def build_p6_step_axle() -> m3d.Manifold:
    """P6: 坐實通軸（上下端、中台階、鎖孔口全帶 0.4 mm 45° 倒角）"""
    pts = [
        (0.0, 0.8),
        (AXLE_D / 2.0 - 0.4, 0.8),
        (AXLE_D / 2.0, 1.2),
        (AXLE_D / 2.0, 13.9),
        (6.6, 13.9),
        (7.0, 14.1),
        (7.0, 14.25),
        (6.8, 14.35),
        (AXLE_D / 2.0, 14.35),
        (AXLE_D / 2.0, 15.8),
        (AXLE_D / 2.0 - 0.4, 16.2),
        (2.6, 16.2),
        (2.2, 15.8),
        (2.2, 12.5),
        (0.0, 12.5),
    ]
    return revolve_profile(pts, 48)


def build_p6b_axle_lock_cap() -> m3d.Manifold:
    """P6b: 平齊沉頭鎖帽（頂底與插銷末端全帶 0.4 mm 倒角）"""
    pts = [
        (0.0, 12.9),
        (1.6, 12.9),
        (2.0, 13.3),
        (2.0, 16.3),
        (6.2, 16.3),
        (6.6, 16.7),
        (6.6, 17.0),
        (6.2, 17.4),
        (0.0, 17.4),
    ]
    return revolve_profile(pts, 48)


def build_p5a_gravity_tray() -> m3d.Manifold:
    """
    P5a: 純重力兩階載盤（以 revolve_profile 精雕：
    底緣 0.6 mm 防象腳倒角 + 外上緣 R1.5 mm 多段真圓角 + 內上口 1.0 mm 倒角 + 階梯轉折 0.6 mm 倒角）
    """
    r_out = TRAY_OD / 2.0          # 25.5
    r_up = TRAY_UPPER_ID / 2.0     # 23.1
    r_lo = TRAY_LOWER_ID / 2.0     # 21.5
    r_cap = 5.7
    h_tot = 14.8

    # 計算外上緣 R1.4 mm 真圓角圓弧 (中心在 r_out - 1.4 = 24.1, z = h_tot - 1.4 = 13.4)
    fillet_pts = []
    r_fil = 1.4
    for i in range(6):
        a = math.radians(90.0 * i / 6.0)
        fillet_pts.append((r_out - r_fil + r_fil * math.cos(a), h_tot - r_fil + r_fil * math.sin(a)))

    # 確保旋轉截面為逆時針 (CCW) 方向
    pts = (
        [
            (0.0, 2.8),
            (r_cap, 2.8),
            (r_cap, 4.8),
            (r_lo - 0.5, 4.8),
            (r_lo, 5.3),
            (r_lo, 6.4),
            (r_up - 0.5, 6.9),
            (r_up, 6.9),
            (r_up, 13.8),
            (r_up + 1.0, h_tot),
        ]
        + fillet_pts[::-1]
        + [
            (r_out, 0.6),
            (r_out - 0.6, 0.0),
            (0.0, 0.0),
        ]
    )[::-1]
    tray = revolve_profile(pts, 64)
    sq_hole = m3d.Manifold.cube([5.4, 5.4, 3.2], center=False).translate([-2.7, -2.7, -0.2])
    # 方孔入口微倒角 (6.0 x 6.0 x 0.3 mm 45° 入口倒角)
    sq_ch = m3d.Manifold.hull_points([
        (-3.1, -3.1, -0.1), (3.1, -3.1, -0.1), (3.1, 3.1, -0.1), (-3.1, 3.1, -0.1),
        (-2.55, -2.55, 0.45), (2.55, -2.55, 0.45), (2.55, 2.55, 0.45), (-2.55, 2.55, 0.45),
    ])
    return tray - sq_hole - sq_ch


def build_p5b_tray_pin() -> m3d.Manifold:
    """P5b_tray: 載盤防轉下銷（底端/法蘭/方柱頂端全帶 0.4 mm 導引倒角）"""
    pts = [
        (0.0, 6.9),
        (4.1, 6.9),
        (4.5, 7.3),
        (4.5, 9.7),
        (6.9, 11.7),
        (7.3, 11.9),
        (7.3, 12.1),
        (7.0, 12.3),
        (4.5, 12.3),
        (4.5, 17.7),
        (0.0, 17.7),
    ]
    base_rev = revolve_profile(pts, 48)
    sq_post = m3d.Manifold.hull_points([
        (-2.5, -2.5, 17.5), (2.5, -2.5, 17.5), (2.5, 2.5, 17.5), (-2.5, 2.5, 17.5),
        (-2.5, -2.5, 20.0), (2.5, -2.5, 20.0), (2.5, 2.5, 20.0), (-2.5, 2.5, 20.0),
        (-2.1, -2.1, 20.4), (2.1, -2.1, 20.4), (2.1, 2.1, 20.4), (-2.1, 2.1, 20.4),
    ])
    lock_hole = m3d.Manifold.cylinder(3.6, 1.6, circular_segments=20).translate([0.0, 0.0, 17.0])
    lock_ch = chamfered_bore_cone(20.4, 1.6, 0.3, top_side=True)
    return (base_rev + sq_post) - lock_hole - lock_ch


def build_p5c_tray_lock_cap() -> m3d.Manifold:
    """P5c: 載盤平頭防拔鎖銷（上下緣與末端帶 0.35 mm 倒角）"""
    pts = [
        (0.0, 17.3),
        (1.1, 17.3),
        (1.45, 17.65),
        (1.45, 20.8),
        (5.15, 20.8),
        (5.5, 21.15),
        (5.5, 22.05),
        (5.15, 22.4),
        (0.0, 22.4),
    ]
    return revolve_profile(pts, 48)


def build_p5b_roller_pin() -> m3d.Manifold:
    """P5b_roller: 短滾柱銷（底端與頂法蘭上下緣均帶 0.4 mm 倒角）"""
    pts = [
        (0.0, 6.9),
        (4.1, 6.9),
        (4.5, 7.3),
        (4.5, 13.85),
        (7.1, 13.85),
        (7.3, 14.0),
        (7.3, 14.15),
        (7.0, 14.3),
        (0.0, 14.3),
    ]
    return revolve_profile(pts, 48)


def build_p7_slotted_chain_link() -> m3d.Manifold:
    """P7: 16 節微長槽剛性連桿（上下外緣與孔口帶 0.12 mm 倒角防象腳）"""
    c1 = m3d.CrossSection.circle(FLANGE_D / 2.0, 32)
    c2a = m3d.CrossSection.circle(FLANGE_D / 2.0, 32).translate([L16, 0.0])
    c2b = m3d.CrossSection.circle(FLANGE_D / 2.0, 32).translate([L16 + SLOT_ELONG, 0.0])
    bar = m3d.CrossSection.square([L16 + SLOT_ELONG, 10.0], center=False).translate([0.0, -5.0])
    outer = c1 + c2a + c2b + bar

    h1 = m3d.CrossSection.circle(4.7, 28)
    h2a = m3d.CrossSection.circle(4.7, 28).translate([L16, 0.0])
    h2b = m3d.CrossSection.circle(4.7, 28).translate([L16 + SLOT_ELONG, 0.0])
    h2_bar = m3d.CrossSection.square([SLOT_ELONG, 9.4], center=False).translate([L16, -4.7])
    inner = h1 + h2a + h2b + h2_bar

    link = m3d.Manifold.extrude(outer - inner, 0.65)
    # 孔口上下 0.12 mm 輕倒角
    ch_bot = m3d.Manifold.extrude(inner.offset(0.12, m3d.JoinType.Round), 0.15).translate([0.0, 0.0, -0.02])
    ch_top = m3d.Manifold.extrude(inner.offset(0.12, m3d.JoinType.Round), 0.15).translate([0.0, 0.0, 0.52])
    return link - ch_bot - ch_top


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
        "file": f"Exports/v11/parts/{filename}",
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

    # === 關鍵裝配與防拔脫斷言 ===
    for dz in np.linspace(25.0, 12.4, 15):
        v_ins = float((p7_unit.translate([0.0, 0.0, float(dz)]) ^ p5b_tray_unit).volume())
        assert v_ins < 1e-3, f"P7 套入干涉 (dz={dz}): {v_ins}"

    v_p5a_pull = float((p5a_unit.translate([0.0, 0.0, TRAY_Z0 + 1.5]) ^ p5c_unit).volume())
    assert v_p5a_pull > 15.0
    v_p1b_pull = float((p1b.translate([0.0, 0.0, 1.0]) ^ p1a).volume())
    assert v_p1b_pull > 2.0
    v_p4_pull = float((p4.translate([0.0, 0.0, 1.0]) ^ (p6b_f + p6b_r)).volume())
    assert v_p4_pull > 10.0

    # === 10 組動態相位 (含 22.5°) 16 節連桿 + 兩輪 + 16 銷實景嚙合驗證 ===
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

        for k in range(16):
            x1, y1 = pts16[k]
            x2, y2 = pts16[(k + 1) % 16]
            ang_deg = math.degrees(math.atan2(y2 - y1, x2 - x1))
            z_link = 12.40 if (k % 2 == 0) else 13.15
            lnk = p7_unit.rotate([0.0, 0.0, ang_deg]).translate([x1, y1, z_link])
            for j in (k, (k + 1) % 16):
                vl = float((lnk ^ pins_ph[j]).volume())
                max_inter_ph = max(max_inter_ph, vl)
                assert vl < 1e-3, f"deg={deg}° P7_{k} 與銷 {j} 干涉: {vl}"

        tray_pts = [pts16[k] for k in range(0, 16, 2)]
        for i in range(8):
            j = (i + 1) % 8
            d = math.hypot(tray_pts[i][0] - tray_pts[j][0], tray_pts[i][1] - tray_pts[j][1])
            min_tray_gap_all_phases = min(min_tray_gap_all_phases, d - TRAY_OD)

        dynamic_phases_checked.append({"deg": deg, "closure_err_mm": round(err, 4), "max_inter_mm3": round(max_inter_ph, 6)})

    # === 初始組裝態零干涉 ===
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
        ang_deg = math.degrees(math.atan2(y2 - y, x2 - x1 if False else x2 - x))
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

    # === 真實 6 瓶 (Ø45 / Ø42 / Ø41 mm 各 2 瓶) 純重力零干涉 ===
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
        "revision": "v11",
        "title": "SpiceSpin Flat-8 v11 (全面倒圓 R1.5/R4.0 + 45°防象腳與導引倒角強化版)",
        "verified": True,
        "watertight": True,
        "dimensions_mm": {"x": round(dims[0], 2), "y": round(dims[1], 2), "z": round(dims[2], 2)},
        "chamfers_and_fillets": {
            "housing_rear_corners_fillet_mm": 4.0,
            "housing_bottom_elephant_foot_chamfer_mm": 0.8,
            "housing_sloped_wall_top_chamfer_mm": 1.0,
            "track_slot_chamfer_mm": 0.5,
            "thumbwheel_rim_chamfer_mm": 0.8,
            "tray_outer_top_fillet_mm": 1.4,
            "tray_inner_lead_in_chamfer_mm": 1.0,
            "tray_bottom_elephant_foot_chamfer_mm": 0.6,
            "pins_axles_lead_in_chamfer_mm": 0.4,
        },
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
    print("BUILD_V11_OK", json.dumps({
        "watertight": True,
        "dimensions_mm": build_info["dimensions_mm"],
        "parts_count": len(parts_report),
        "all_fit_a1": all(v["fits_a1_bed_250mm"] for v in parts_report.values()),
    }, ensure_ascii=False))


if __name__ == "__main__":
    main()
