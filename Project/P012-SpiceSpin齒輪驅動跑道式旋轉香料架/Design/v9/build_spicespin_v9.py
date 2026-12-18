import json
import math
from pathlib import Path
import manifold3d as m3d
import numpy as np
import trimesh

PROJECT_DIR = Path(__file__).resolve().parents[2]
EXPORT_DIR = PROJECT_DIR / "Exports" / "v9"
PARTS_DIR = EXPORT_DIR / "parts"
EXPORT_DIR.mkdir(parents=True, exist_ok=True)
PARTS_DIR.mkdir(parents=True, exist_ok=True)

# === 16 節滾子鏈條 + 瘦齒外開式 8 齒星形鏈輪核心幾何 (單位: mm) ===
R_MID = 38.0
L16 = 2.0 * R_MID * math.sin(math.pi / 8.0)   # 29.084 mm
CENTER_DIST = 4.0 * L16                       # 116.336 mm
Y_FRONT = -CENTER_DIST / 2.0                  # -58.168 mm
Y_REAR = CENTER_DIST / 2.0                    # +58.168 mm

# 外殼尺寸 (141.0 x 247.34 mm <= 250 mm 一體直印 Bambu A1)
R_TRACK = 65.5
R_OUT = 70.5
FRONT_WALL_Y = Y_FRONT - 60.5                 # -118.668 mm
REAR_MAX_Y = Y_REAR + R_OUT                   # +128.668 mm

# 分層 Z 軸結構 (全件平放免支撐)
BASE_THICK = 3.0
P1A_TOP_Z = 14.4                              # P1a 頂面定高肩，直接支撐 P1b 底面 (z=14.4)

THRUST_Z0 = 3.1                               # P8 獨立止推墊片 (z=3.1..3.5)
WHEEL_Z0 = 3.5                                # P2 波浪大撥輪 (z=3.5..6.7)
SPROCKET_Z0 = 6.7                             # P2/P3 8 齒瘦齒星形鏈輪 (z=6.7..9.6)
SPROCKET_Z1 = 9.6

P1B_BOT_Z = 14.4                              # 分體軌道蓋板底面 (與 P1a 定高肩貼合)
P1B_DECK_TOP_Z = 17.6                         # 軌道承重滑面頂面
SLOT_W = 10.2                                 # 軌道中心通槽寬度
WALL_H_FRONT = 20.5
WALL_H_REAR = 47.0

TRAY_Z0 = 17.8                                # P5a 載盤平底 (與滑面 17.6 留 0.2 mm 微隙)
TRAY_OD = 51.0
TRAY_UPPER_ID = 46.2                          # 上階容納 Ø45 mm (帶入口倒角)
TRAY_LOWER_ID = 43.0                          # 下階淺沉環容納 Ø41 / Ø42 mm

AXLE_D = 10.0                                 # P6 定高台階通軸
GEAR_BORE_D = 10.6
BASE_BORE_D = 10.3

R_ISLAND = 11.0
ISLAND_TOP_Z = 68.0

PIN_ROLLER_D = 9.0
FLANGE_D = 14.6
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
    """
    外開式瘦齒 8 齒星形鏈輪 (z = 0..2.9+extra_h)：
    齒根圓 R=31.5 mm，8 條瘦長推力齒瓣位於 22.5°+45°k (R=31.5..41.0)，
    齒厚從 8.6 mm 漸縮至齒頂 4.2 mm，留出寬闊外開齒槽徹底避免 22.5° 卡銷。
    """
    root_cs = m3d.CrossSection.circle(31.5, 64)
    teeth_cs = m3d.CrossSection()
    for k in range(8):
        ang = 22.5 + 45.0 * k
        tooth_pts = [
            (30.5, -4.3),
            (38.0, -3.4),
            (41.0, -2.0),
            (41.0, 2.0),
            (38.0, 3.4),
            (30.5, 4.3),
        ]
        teeth_cs = teeth_cs + m3d.CrossSection([tooth_pts]).rotate(ang)
    sp_2d = (root_cs + teeth_cs) - m3d.CrossSection.circle(GEAR_BORE_D / 2.0, 36)
    return m3d.Manifold.extrude(sp_2d, SPROCKET_Z1 - SPROCKET_Z0 + extra_h)


def build_p8_thrust_washer() -> m3d.Manifold:
    """P8: 獨立止推減摩墊片 (Ø22 / Ø10.6 x 0.4 mm, z=3.1..3.5)"""
    cs = m3d.CrossSection.circle(11.0, 36) - m3d.CrossSection.circle(GEAR_BORE_D / 2.0, 36)
    return m3d.Manifold.extrude(cs, WHEEL_Z0 - THRUST_Z0).translate([0.0, 0.0, THRUST_Z0])


def build_p2_front_wheel() -> m3d.Manifold:
    """P2: 36 波浪大撥輪 (z=3.5..6.7, 底面平貼熱床) + 上層外開 8 齒星形鏈輪 (z=6.6..9.6)"""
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
    """P3: 墊高輪轂 (z=3.5..6.7) + 外開 8 齒星形從動鏈輪 (z=6.7..9.6)，匯出時齒盤朝下平貼熱床"""
    hub_cs = m3d.CrossSection.circle(12.0, 36) - m3d.CrossSection.circle(GEAR_BORE_D / 2.0, 36)
    hub = m3d.Manifold.extrude(hub_cs, SPROCKET_Z0 - WHEEL_Z0 + 0.3).translate([0.0, 0.0, WHEEL_Z0])
    sprocket = make_open_star_sprocket_8().translate([0.0, 0.0, SPROCKET_Z0])
    return hub + sprocket


def build_p1a_lower_base() -> m3d.Manifold:
    """P1a: 開放式下底座 (z=0..14.4)，帶四角定高肩與彈性卡扣柱鎖固 P1b"""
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

    # 側壁頂面 4 根對位卡扣銷 (Ø5.6 x 3.0 mm + 頂端倒扣凸緣 Ø6.2)
    for sx in (-68.0, 68.0):
        for sy in (-30.0, 30.0):
            pin = m3d.Manifold.cylinder(3.2, 2.8, circular_segments=20).translate([sx, sy, P1A_TOP_Z - 0.2])
            snap = m3d.Manifold.cylinder(0.8, 3.0, 2.7, circular_segments=20).translate([sx, sy, P1A_TOP_Z + 2.4])
            base = base + pin + snap
    return base


def build_p1b_upper_track_deck() -> m3d.Manifold:
    """P1b: 分體軌道承重蓋板 + 前低後高斜切外牆 (z=14.4..47.0)"""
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

    # 底面 4 處對位卡孔 (容納 Ø6.2 卡扣)
    for sx in (-68.0, 68.0):
        for sy in (-30.0, 30.0):
            hole = m3d.Manifold.cylinder(3.8, 3.2, circular_segments=20).translate([sx, sy, P1B_BOT_Z - 0.2])
            deck = deck - hole
    return deck


def build_p5a_gravity_tray() -> m3d.Manifold:
    """
    P5a: 純重力兩階載盤＋90° 卡口旋鎖底槽 (無螺絲防拔起，局部 z=0..15.2)
    - z=0..4.8: 實心底座含 Y 軸入口槽 (5.2x11.4, z=-0.2..2.0) 與內部圓形鎖室 (Ø11.6, z=1.6..4.0)
    - z=4.8..6.8: 下階 Ø43.0 mm (接 Ø41/42 mm)
    - z=6.8..15.2: 上階 Ø46.2 mm 帶入口 0.8 mm 倒角 (接 Ø45 mm)
    """
    body = m3d.Manifold.cylinder(15.2, TRAY_OD / 2.0, circular_segments=56)
    upper_cut = m3d.Manifold.cylinder(9.0, TRAY_UPPER_ID / 2.0, circular_segments=56).translate([0.0, 0.0, 6.8])
    chamfer_cut = m3d.Manifold.cylinder(
        1.2, TRAY_UPPER_ID / 2.0, TRAY_UPPER_ID / 2.0 + 1.0, circular_segments=56
    ).translate([0.0, 0.0, 14.2])
    lower_cut = m3d.Manifold.cylinder(2.5, TRAY_LOWER_ID / 2.0, circular_segments=48).translate([0.0, 0.0, 4.8])

    # 90° 卡口旋鎖入口槽 (沿 Y 軸進) + 圓形鎖室 (鎖定時鎖翼沿 X 軸被實心底板卡住)
    entry_slot = m3d.Manifold.cube([5.2, 11.4, 2.2], center=False).translate([-2.6, -5.7, -0.2])
    round_neck = m3d.Manifold.cylinder(2.2, 3.3, circular_segments=28).translate([0.0, 0.0, -0.2])
    lock_chamber = m3d.Manifold.cylinder(2.8, 6.2, circular_segments=36).translate([0.0, 0.0, 1.6])

    return body - upper_cut - chamfer_cut - lower_cut - entry_slot - round_neck - lock_chamber


def build_p5b_tray_pin() -> m3d.Manifold:
    """
    P5b_tray: 載盤防拔鎖銷 (45° 自支撐無懸空，正放平印)：
    - z=6.8..9.7: Ø9.0 滾柱進鏈輪
    - z=9.7..12.0: 45° 錐形擴徑 (R=4.5 -> 6.8 mm，完全在鏈輪 z=9.6 之上)
    - z=12.0..12.4: Ø14.6 防脫法蘭
    - z=12.4..17.7: Ø9.0 連桿與蓋板通槽頸
    - z=17.7..19.6: Ø6.0 頸 + 45° 漸張至 4.6x10.6x1.4 扁頭鎖翼 (沿 X 軸延伸，z=19.5..21.6)
    """
    roller = m3d.Manifold.cylinder(3.0, 4.5, circular_segments=28).translate([0.0, 0.0, 6.9])
    cone = m3d.Manifold.cylinder(2.2, 4.5, 7.3, circular_segments=36).translate([0.0, 0.0, 9.7])
    flange = m3d.Manifold.cylinder(0.6, FLANGE_D / 2.0, circular_segments=36).translate([0.0, 0.0, 11.7])
    neck = m3d.Manifold.cylinder(5.6, 4.5, circular_segments=28).translate([0.0, 0.0, 12.1])
    bayonet_neck = m3d.Manifold.cylinder(2.6, 3.0, circular_segments=24).translate([0.0, 0.0, 17.7])
    # 45° 斜坡過渡到鎖翼 (z=19.5..20.2 位於 lock_chamber z=19.4..21.8 內) + 扁頭鎖翼 (z=20.2..21.6)
    wing_taper = m3d.Manifold.hull_points([
        (-3.0, -2.3, 19.5), (3.0, -2.3, 19.5), (3.0, 2.3, 19.5), (-3.0, 2.3, 19.5),
        (-5.3, -2.3, 20.2), (5.3, -2.3, 20.2), (5.3, 2.3, 20.2), (-5.3, 2.3, 20.2),
    ])
    wing = m3d.Manifold.cube([10.6, 4.6, 1.4], center=False).translate([-5.3, -2.3, 20.2])
    return roller + cone + flange + neck + bayonet_neck + wing_taper + wing


def build_p5b_roller_pin() -> m3d.Manifold:
    """P5b_roller: 短滾柱銷，頂法蘭 Ø14.6 (z=13.85..14.30) 掛在 P7 上方防掉落，倒置平貼熱床免支撐"""
    roller = m3d.Manifold.cylinder(7.1, 4.5, circular_segments=28).translate([0.0, 0.0, 6.9])
    top_flange = m3d.Manifold.cylinder(0.45, FLANGE_D / 2.0, circular_segments=36).translate([0.0, 0.0, 13.85])
    return roller + top_flange


def build_p7_chain_link() -> m3d.Manifold:
    """P7: 16 節剛性閉環連桿 (L16=29.084, 眼圈外徑 Ø14.6, 孔 Ø9.4, 厚 0.65)"""
    c1 = m3d.CrossSection.circle(FLANGE_D / 2.0, 32)
    c2 = m3d.CrossSection.circle(FLANGE_D / 2.0, 32).translate([L16, 0.0])
    bar = m3d.CrossSection.square([L16, 10.0], center=False).translate([0.0, -5.0])
    h1 = m3d.CrossSection.circle(4.7, 28)
    h2 = m3d.CrossSection.circle(4.7, 28).translate([L16, 0.0])
    return m3d.Manifold.extrude((c1 + c2 + bar) - (h1 + h2), 0.65)


def build_p4_island() -> m3d.Manifold:
    """P4: 中央高架收納島 + 底部承重防脫裙邊 (z=14.4..17.6)，正放平底免支撐"""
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


def build_p6_step_axle() -> m3d.Manifold:
    """P6: 雙支承定高台階通軸 (下 Ø10 z=1..14.1, 中定高肩 Ø14 z=13.9..14.4 撐住 P4, 上 Ø10 z=14.4..24.0)"""
    lower = m3d.Manifold.cylinder(13.2, AXLE_D / 2.0, circular_segments=36).translate([0.0, 0.0, 1.0])
    shoulder = m3d.Manifold.cylinder(0.5, 7.0, circular_segments=36).translate([0.0, 0.0, 13.9])
    upper = m3d.Manifold.cylinder(9.8, AXLE_D / 2.0, circular_segments=36).translate([0.0, 0.0, 14.2])
    return lower + shoulder + upper


def manifold_to_trimesh(m: m3d.Manifold) -> trimesh.Trimesh:
    mesh = m.to_mesh()
    verts = np.asarray(mesh.vert_properties[:, :3], dtype=np.float64)
    faces = np.asarray(mesh.tri_verts, dtype=np.int64)
    tm = trimesh.Trimesh(vertices=verts, faces=faces, process=False)
    # 清理極小/零面積退化面 (解決 Minor STL 回讀問題)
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

    # STL 回讀清理檢查 (Minor)
    reloaded = trimesh.load(str(out_path), force="mesh")
    zero_area_faces = int((reloaded.area_faces < 1e-8).sum())
    assert reloaded.is_watertight, f"{name} STL 回讀非水密!"
    assert zero_area_faces == 0, f"{name} STL 存在 {zero_area_faces} 個零面積面!"

    bounds = reloaded.bounds
    dims = (bounds[1] - bounds[0]).tolist()
    assert max(dims[0], dims[1], dims[2]) <= A1_BED_LIMIT, f"{name} 超出 Bambu A1 床面: {dims}"
    return {
        "file": f"Exports/v9/parts/{filename}",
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
    p4 = build_p4_island()
    p5a_unit = build_p5a_gravity_tray()
    p5b_tray_unit = build_p5b_tray_pin()
    p5b_roller_unit = build_p5b_roller_pin()
    p6_f = build_p6_step_axle().translate([0.0, Y_FRONT, 0.0])
    p6_r = build_p6_step_axle().translate([0.0, Y_REAR, 0.0])
    p7_unit = build_p7_chain_link()
    p8_f = build_p8_thrust_washer().translate([0.0, Y_FRONT, 0.0])
    p8_r = build_p8_thrust_washer().translate([0.0, Y_REAR, 0.0])

    # === 1. 獨立零件水密、免支撐擺放匯出、STL 回讀驗證 ===
    p3_print = p3_raw.rotate([180.0, 0.0, 0.0])
    p3_print = p3_print.translate([0.0, 0.0, -p3_print.bounding_box()[2]])
    p4_print = p4.translate([0.0, 0.0, -P1B_BOT_Z])
    p5b_roller_print = p5b_roller_unit.rotate([180.0, 0.0, 0.0])
    p5b_roller_print = p5b_roller_print.translate([0.0, 0.0, -p5b_roller_print.bounding_box()[2]])

    parts_report = {
        "P1a_lower_base_tray": export_part_stl("P1a", p1a, "P1a_lower_base_tray.stl"),
        "P1b_upper_track_deck": export_part_stl("P1b", p1b, "P1b_upper_track_deck.stl"),
        "P2_front_wheel_star_sprocket": export_part_stl("P2", p2, "P2_front_wheel_star_sprocket.stl"),
        "P3_rear_star_sprocket_inverted": export_part_stl("P3", p3_print, "P3_rear_star_sprocket_inverted.stl"),
        "P4_center_island_upright": export_part_stl("P4", p4_print, "P4_center_island_upright.stl"),
        "P5a_gravity_bayonet_tray": export_part_stl("P5a", p5a_unit, "P5a_gravity_bayonet_tray.stl"),
        "P5b_tray_bayonet_pin": export_part_stl("P5b_tray", p5b_tray_unit, "P5b_tray_bayonet_pin.stl"),
        "P5b_roller_top_flange_inverted": export_part_stl("P5b_roller", p5b_roller_print, "P5b_roller_top_flange_inverted.stl"),
        "P6_step_axle": export_part_stl("P6", p6_f, "P6_step_axle.stl"),
        "P7_chain_link": export_part_stl("P7", p7_unit, "P7_chain_link.stl"),
        "P8_thrust_washer": export_part_stl("P8", p8_f, "P8_thrust_washer.stl"),
    }

    # === 2. 90° 卡口防拔起驗證 (Blocker 1) ===
    v_lock_rest = float((p5a_unit.translate([0.0, 0.0, TRAY_Z0]) ^ p5b_tray_unit).volume())
    v_lock_pull = float((p5a_unit.translate([0.0, 0.0, TRAY_Z0 + 1.5]) ^ p5b_tray_unit).volume())
    assert v_lock_rest < 1e-3, f"卡口靜止態有干涉: {v_lock_rest}"
    assert v_lock_pull > 20.0, f"卡口上拉未物理鎖死! vol={v_lock_pull}"

    # === 3. 全周聯立動態嚙合驗證 (Blocker 2 & Major 1) ===
    total_len = 2.0 * CENTER_DIST + 2.0 * math.pi * R_MID
    max_closure_err = 0.0
    min_tray_gap_all_phases = 999.0
    dynamic_phases_checked = []

    for deg in [0.0, 5.0, 10.0, 15.0, 20.0, 22.5, 25.0, 30.0, 35.0, 40.0]:
        # 弧長 s0 = 輪轉角 (弧度) * R_MID，同步推進鏈條與兩顆星形鏈輪！
        s0 = math.radians(deg) * R_MID
        pts16, err = solve_16_chain_positions(s0)
        max_closure_err = max(max_closure_err, err)
        assert err <= 0.65, f"相位 {deg}° 閉環誤差過大: {err}"

        p2_rot = p2_raw.rotate([0.0, 0.0, deg]).translate([0.0, Y_FRONT, 0.0])
        p3_rot = p3_raw.rotate([0.0, 0.0, deg]).translate([0.0, Y_REAR, 0.0])

        max_pin_sprocket_inter = 0.0
        for k, (px, py) in enumerate(pts16):
            pin_m = (p5b_tray_unit if k % 2 == 0 else p5b_roller_unit).translate([px, py, 0.0])
            vp2 = float((pin_m ^ p2_rot).volume())
            vp3 = float((pin_m ^ p3_rot).volume())
            max_pin_sprocket_inter = max(max_pin_sprocket_inter, vp2, vp3)
            assert vp2 < 1e-3 and vp3 < 1e-3, f"動態嚙合在 deg={deg}° 銷 k={k} 干涉: P2={vp2}, P3={vp3}"

        tray_pts = [pts16[k] for k in range(0, 16, 2)]
        for i in range(8):
            j = (i + 1) % 8
            d = math.hypot(tray_pts[i][0] - tray_pts[j][0], tray_pts[i][1] - tray_pts[j][1])
            min_tray_gap_all_phases = min(min_tray_gap_all_phases, d - TRAY_OD)

        dynamic_phases_checked.append({"deg": deg, "closure_err_mm": round(err, 4), "max_sprocket_pin_inter_mm3": round(max_pin_sprocket_inter, 6)})

    assert min_tray_gap_all_phases >= 2.0

    # === 4. 垂直裝配路徑驗證 (P2 & P3 從 z=+40 垂直降入 P1a) ===
    for dz in range(40, -1, -5):
        v_p2 = float((p2.translate([0.0, 0.0, float(dz)]) ^ p1a).volume())
        v_p3 = float((p3.translate([0.0, 0.0, float(dz)]) ^ p1a).volume())
        assert v_p2 < 1e-3 and v_p3 < 1e-3

    # === 5. 初始相位組裝態全體零干涉驗證 ===
    pts16, _ = solve_16_chain_positions(0.0)
    pins_asm, trays_asm, links_asm, tray_poses = [], [], [], []
    for k in range(16):
        x, y = pts16[k]
        if k % 2 == 0:
            pins_asm.append((f"P5b_tray_{k}", p5b_tray_unit.translate([x, y, 0.0])))
            trays_asm.append((f"P5a_{k}", p5a_unit.translate([x, y, TRAY_Z0])))
            tray_poses.append((x, y))
        else:
            pins_asm.append((f"P5b_roller_{k}", p5b_roller_unit.translate([x, y, 0.0])))

        x2, y2 = pts16[(k + 1) % 16]
        ang_deg = math.degrees(math.atan2(y2 - y, x2 - x))
        z_link = 12.40 if (k % 2 == 0) else 13.15  # 與下法蘭(12.3)留0.1mm、與短銷頂法蘭(13.85)留0.05mm
        links_asm.append((f"P7_{k}", p7_unit.rotate([0.0, 0.0, ang_deg]).translate([x, y, z_link])))

    asm_all = (
        [
            ("P1a", p1a), ("P1b", p1b), ("P2", p2), ("P3", p3), ("P4", p4),
            ("P6_f", p6_f), ("P6_r", p6_r), ("P8_f", p8_f), ("P8_r", p8_r),
        ]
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

    # === 6. 真實 6 瓶 (Ø45 / Ø42 / Ø41 mm 各 2 瓶) 零干涉驗證 ===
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

    # === 7. 匯出 model.stl, model.glb, exploded.stl, usage_sim.stl ===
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
            ("P8_washer_f", p8_f, [240, 220, 160, 255]),
            ("P8_washer_r", p8_r, [240, 220, 160, 255]),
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
            p8_f.translate([0.0, 0.0, 14.0]),
            p8_r.translate([0.0, 0.0, 14.0]),
            p2.translate([0.0, 0.0, 24.0]),
            p3.translate([0.0, 0.0, 24.0]),
            p6_f.translate([0.0, 0.0, 24.0]),
            p6_r.translate([0.0, 0.0, 24.0]),
            p1b.translate([0.0, 0.0, 72.0]),
            p4.translate([0.0, 0.0, 134.0]),
        ]
        + [m.translate([0.0, 0.0, 44.0]) for _, m in pins_asm]
        + [m.translate([0.0, 0.0, 48.0]) for _, m in links_asm]
        + [m.translate([0.0, 0.0, 108.0]) for _, m in trays_asm]
    )
    manifold_to_trimesh(exploded_asm).export(str(EXPORT_DIR / "exploded.stl"))

    usage_asm = m3d.Manifold.compose([m for _, m in asm_all] + [b for _, b, _ in sim_bottles])
    manifold_to_trimesh(usage_asm).export(str(EXPORT_DIR / "usage_sim.stl"))

    bounds = stl_mesh.bounds
    dims = (bounds[1] - bounds[0]).tolist()
    build_info = {
        "revision": "v9",
        "title": "SpiceSpin Mechanical-8 v9 (90°卡口防拔+外開星輪動態嚙合+定高軸肩+STL回讀零退化)",
        "verified": True,
        "watertight": True,
        "dimensions_mm": {"x": round(dims[0], 2), "y": round(dims[1], 2), "z": round(dims[2], 2)},
        "parts": parts_report,
        "engineering_verification": {
            "dial_protrusion_mm": dial_protrusion_mm,
            "bayonet_pull_lock_test_dz1_5mm_overlap_mm3": round(v_lock_pull, 2),
            "bayonet_locked_against_pull_out": v_lock_pull > 20.0,
            "dynamic_phases_checked": dynamic_phases_checked,
            "full_cycle_max_closure_err_mm": round(max_closure_err, 4),
            "full_cycle_min_tray_gap_mm": round(min_tray_gap_all_phases, 2),
            "vertical_assembly_collision_free": True,
            "all_parts_zero_interference": True,
            "max_part_intersection_mm3": round(max_inter, 6),
            "all_bottles_zero_interference": True,
        },
    }
    (EXPORT_DIR / "build.json").write_text(json.dumps(build_info, indent=2, ensure_ascii=False))
    print("BUILD_V9_OK", json.dumps({
        "watertight": True,
        "dimensions_mm": build_info["dimensions_mm"],
        "bayonet_pull_overlap_mm3": round(v_lock_pull, 2),
        "dynamic_phases_zero_inter": len(dynamic_phases_checked),
        "parts_count": len(parts_report),
        "all_fit_a1": all(v["fits_a1_bed_250mm"] for v in parts_report.values()),
    }, ensure_ascii=False))


if __name__ == "__main__":
    main()
