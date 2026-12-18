import json
import math
from pathlib import Path
import manifold3d as m3d
import numpy as np
import trimesh

PROJECT_DIR = Path(__file__).resolve().parents[2]
EXPORT_DIR = PROJECT_DIR / "Exports" / "v5"
PARTS_DIR = EXPORT_DIR / "parts"
EXPORT_DIR.mkdir(parents=True, exist_ok=True)
PARTS_DIR.mkdir(parents=True, exist_ok=True)

# === 核心工程參數 (單位: mm) ===
CENTER_DIST = 180.0
Y_FRONT = -CENTER_DIST / 2.0      # -90.0 mm
Y_REAR = CENTER_DIST / 2.0        # +90.0 mm
R_MID = 48.0                      # 跑道中心線半徑

# 外殼輪廓 (前低 16 mm -> 後高 48 mm 流線斜切)
R_OUT = 86.0                      # 總寬 172.0 mm
R_TRACK = 75.0                    # 內軌道壁半徑
FRONT_WALL_Y = Y_FRONT - 74.5     # -164.5 mm (讓 -171.0 前撥輪突出 6.5 mm)
REAR_MAX_Y = Y_REAR + R_OUT       # +176.0 mm (總長 347.0 mm)

BASE_THICK = 3.0
TRACK_FLOOR_Z = 13.8              # 軌道底面高度
GROOVE_Z0 = 9.5                   # 導軌滑槽底面 (在 P4 波浪撥輪 z=8.0 之上，保留 1.2 mm 連續連接層)
GROOVE_W = 13.0                   # 導軌滑槽寬度 (承接 Ø10 導向柱)

FRONT_POCKET_R = 82.5             # 前撥輪容納槽半徑 (z=3.0..8.4)
REAR_POCKET_R = 44.0              # 前後鏈輪容納槽半徑 (z=3.0..13.8)

WALL_H_FRONT = 16.0               # 前緣低唇高度 (露出瓶身標籤)
WALL_H_REAR = 48.0                # 後緣高牆高度

# 傳動件參數
THUMBWHEEL_R = 81.0               # 前撥輪外徑 162.0 mm
SPROCKET_M = 4.5
SPROCKET_Z = 16                   # 16 齒鏈輪 D = 72.0 mm
THRUST_Z0 = 3.1
GEAR_Z0 = 3.5                     # 0.4 mm 止推墊環

AXLE_D = 10.0
GEAR_BORE_D = 10.6                # 單邊 0.3 mm 滑配
BASE_BORE_D = 10.3                # 單邊 0.15 mm 定位

# 中央高架階梯島 (P6)
R_ISLAND = 22.0                   # 寬 44.0 mm (總長 224.0 <= 250 mm)
ISLAND_Z0 = 14.2
ISLAND_TOP_Z = 68.0               # 第二層劇場展示台

# 迴轉載盤 (P7 x 12)
TRAY_COUNT = 12
TRAY_OD = 50.0
TRAY_ID = 45.5
TRAY_Z0 = 14.5

# 分件公差
SPLIT_Y = 24.0
FIT_CLEARANCE = 0.2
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


def make_spur_gear_body(teeth: int, module: float, thickness: float, bore_d: float) -> m3d.Manifold:
    pitch_r = (module * teeth) / 2.0
    tip_r = pitch_r + module
    root_r = pitch_r - 1.25 * module
    step = 2.0 * math.pi / teeth
    half_root = step * 0.23
    half_tip = step * 0.11
    pts = []
    for i in range(teeth):
        ac = i * step
        pts.append((root_r * math.cos(ac - step * 0.5), root_r * math.sin(ac - step * 0.5)))
        pts.append((root_r * math.cos(ac - half_root), root_r * math.sin(ac - half_root)))
        pts.append((tip_r * math.cos(ac - half_tip), tip_r * math.sin(ac - half_tip)))
        pts.append((tip_r * math.cos(ac + half_tip), tip_r * math.sin(ac + half_tip)))
        pts.append((root_r * math.cos(ac + half_root), root_r * math.sin(ac + half_root)))
    outer_cs = m3d.CrossSection([pts])
    bore_cs = m3d.CrossSection.circle(bore_d / 2.0, 36)
    return m3d.Manifold.extrude(outer_cs - bore_cs, thickness)


def make_p4_thumbwheel_sprocket() -> m3d.Manifold:
    """P4: 前端波浪防滑大撥輪 (z=3.5..8.0, Ø162) + 同軸 16 齒鏈輪 (z=4.0..13.0) + 止推墊環"""
    n_waves = 36
    pts = []
    n_pts = n_waves * 6
    for i in range(n_pts):
        ang = 2.0 * math.pi * i / n_pts
        r = THUMBWHEEL_R - 1.6 * (0.5 - 0.5 * math.cos(n_waves * ang))
        pts.append((r * math.cos(ang), r * math.sin(ang)))
    wheel_cs = m3d.CrossSection([pts]) - m3d.CrossSection.circle(GEAR_BORE_D / 2.0, 36)
    wheel = m3d.Manifold.extrude(wheel_cs, 4.5).translate([0.0, 0.0, 0.4])  # 配合 z=3.1 -> 3.5..8.0

    # 同軸上層 16 齒鏈輪 (R_tip=40.5 < 43.0 導向柱內緣，延伸至 z=13.0)
    sprocket = make_spur_gear_body(SPROCKET_Z, SPROCKET_M, 9.0, GEAR_BORE_D).translate([0.0, 0.0, 0.9])

    thrust_cs = m3d.CrossSection.circle(14.0, 36) - m3d.CrossSection.circle(GEAR_BORE_D / 2.0, 36)
    thrust = m3d.Manifold.extrude(thrust_cs, 0.9)
    return wheel + sprocket + thrust


def make_p5_rear_sprocket() -> m3d.Manifold:
    """P5: 後端 16 齒從動鏈輪 + 止推減摩墊環"""
    sprocket = make_spur_gear_body(SPROCKET_Z, SPROCKET_M, 9.5, GEAR_BORE_D).translate([0.0, 0.0, 0.4])
    thrust_cs = m3d.CrossSection.circle(10.5, 32) - m3d.CrossSection.circle(GEAR_BORE_D / 2.0, 32)
    thrust = m3d.Manifold.extrude(thrust_cs, 0.9)
    return sprocket + thrust


def make_p7_tray_link() -> m3d.Manifold:
    """P7: 迴轉壽司載盤單元 (Ø50 淺碟 + 底部 Ø10 導向柱 + 切線鉸鏈耳片)"""
    # 載盤底盤 z=0..3.5 + 防滑圍邊 z=3.5..10.5
    disk = m3d.Manifold.cylinder(3.5, TRAY_OD / 2.0, circular_segments=48)
    rim = (
        m3d.Manifold.cylinder(7.2, TRAY_OD / 2.0, circular_segments=48)
        - m3d.Manifold.cylinder(8.0, TRAY_ID / 2.0, circular_segments=48).translate([0.0, 0.0, -0.4])
    ).translate([0.0, 0.0, 3.3])
    # 底部導向滑柱 (往下伸出 4.5 mm，深入 z=9.5..13.8 導軌滑槽)
    pin = m3d.Manifold.cylinder(4.7, 5.0, circular_segments=24).translate([0.0, 0.0, -4.5])
    # 前後切線鉸鏈連桿耳片 (總長 54.4 mm < 節距 55.13 mm 保持間隙零碰撞)
    ear_front = m3d.Manifold.cube([7.0, 27.2, 3.0], center=True).translate([0.0, 0.0, 1.8])
    return disk + rim + pin + ear_front


def build_full_housing() -> m3d.Manifold:
    # 1. 外殼毛胚 + 前低(16)後高(48)流線斜切
    outer_stadium = stadium_cs(R_OUT, CENTER_DIST, segs=64)
    rear_sq = m3d.CrossSection.square([R_OUT * 2.0, R_OUT], center=False).translate([-R_OUT, Y_REAR])
    front_clip = m3d.CrossSection.square([300.0, 500.0], center=False).translate([-150.0, FRONT_WALL_Y])
    outer_2d = (outer_stadium + rear_sq) ^ front_clip

    housing = m3d.Manifold.extrude(outer_2d, 54.0)
    slope_deg = math.degrees(math.atan2(WALL_H_REAR - WALL_H_FRONT, REAR_MAX_Y - FRONT_WALL_Y))
    slope_cutter = (
        m3d.Manifold.cube([260.0, 440.0, 80.0], center=False)
        .translate([-130.0, -20.0, 0.0])
        .rotate([slope_deg, 0.0, 0.0])
        .translate([0.0, FRONT_WALL_Y, WALL_H_FRONT])
    )
    housing = housing - slope_cutter

    # 2. 挖除軌道上層空間 (z = TRACK_FLOOR_Z..60)
    track_cut = m3d.Manifold.extrude(stadium_cs(R_TRACK, CENTER_DIST, segs=64), 60.0).translate(
        [0.0, 0.0, TRACK_FLOOR_Z]
    )
    housing = housing - track_cut

    # 3. 挖除跑道導向滑槽 (中心 R_MID = 48.0, 寬 GROOVE_W = 13.0, z = GROOVE_Z0..TRACK_FLOOR_Z+1)
    groove_cs = stadium_cs(R_MID + GROOVE_W / 2.0, CENTER_DIST, segs=64) - stadium_cs(
        R_MID - GROOVE_W / 2.0, CENTER_DIST, segs=64
    )
    housing = housing - m3d.Manifold.extrude(groove_cs, TRACK_FLOOR_Z - GROOVE_Z0 + 1.0).translate(
        [0.0, 0.0, GROOVE_Z0]
    )

    # 4. 挖除前撥輪薄層槽 (R=82.5, z=3.0..8.3) 與前後鏈輪中心槽 (R=44.0, z=3.0..13.8)
    p_front_wheel = m3d.Manifold.cylinder(5.3, FRONT_POCKET_R, circular_segments=96).translate(
        [0.0, Y_FRONT, BASE_THICK]
    )
    pocket_h = TRACK_FLOOR_Z - BASE_THICK + 0.5
    p_front_sprocket = m3d.Manifold.cylinder(pocket_h, REAR_POCKET_R, circular_segments=64).translate(
        [0.0, Y_FRONT, BASE_THICK]
    )
    p_rear = m3d.Manifold.cylinder(pocket_h, REAR_POCKET_R, circular_segments=64).translate(
        [0.0, Y_REAR, BASE_THICK]
    )
    housing = housing - (p_front_wheel + p_front_sprocket + p_rear)

    # 5. 前後定位軸孔 (z = 0.8..BASE_THICK+0.5)
    for yp in (Y_FRONT, Y_REAR):
        hole = m3d.Manifold.cylinder(BASE_THICK, BASE_BORE_D / 2.0, circular_segments=48).translate(
            [0.0, yp, 0.8]
        )
        housing = housing - hole

    # 6. P1 正前方水平撥輪開槽 (寬 100, z = 2.5..9.0)
    slot = m3d.Manifold.cube([100.0, 100.0, 6.5], center=False).translate([-50.0, Y_FRONT - 100.0, 2.5])
    housing = housing - slot

    # 7. P2 後直角角落減重盲槽 (z = 16.5..54, 保留 >= 3.5 mm 壁厚)
    safe_rear_2d = (outer_2d - stadium_cs(R_TRACK + 4.0, CENTER_DIST, segs=64)).offset(-3.5)
    rear_zone = m3d.CrossSection.square([200.0, 80.0], center=False).translate([-100.0, 105.0])
    housing = housing - m3d.Manifold.extrude(safe_rear_2d ^ rear_zone, 50.0).translate([0.0, 0.0, 16.5])

    return housing


def split_housing_p1_p2_p3(full_housing: m3d.Manifold) -> tuple[m3d.Manifold, m3d.Manifold, m3d.Manifold]:
    def dovetail_2d(x_center: float, y_base: float, direction: int) -> m3d.CrossSection:
        y0 = y_base
        y1 = y_base + direction * 12.0
        pts = [
            (x_center - 3.25, y0),
            (x_center + 3.25, y0),
            (x_center + 5.25, y1),
            (x_center - 5.25, y1),
        ]
        if direction < 0:
            pts = pts[::-1]
        return m3d.CrossSection([pts])

    p3_core_2d = m3d.CrossSection.square([300.0, SPLIT_Y * 2.0], center=True)
    p3_core = m3d.Manifold.extrude(p3_core_2d, 56.0).translate([0.0, 0.0, -1.0])

    # 底部燕尾榫頭在 x = ±68.5 (完全避開 R=82.5 前撥輪槽與 R=75 內牆)
    dt_2d = (
        dovetail_2d(-68.5, -SPLIT_Y + 0.5, -1)
        + dovetail_2d(68.5, -SPLIT_Y + 0.5, -1)
        + dovetail_2d(-68.5, SPLIT_Y - 0.5, +1)
        + dovetail_2d(68.5, SPLIT_Y - 0.5, +1)
    )
    p3_dovetails = m3d.Manifold.extrude(dt_2d, TRACK_FLOOR_Z + 1.0).translate([0.0, 0.0, -0.5])

    # 側牆階梯卡扣 (z >= 21.0 低於斜切牆高 ~29 mm)
    wall_step_2d = (
        m3d.CrossSection.square([300.0, 11.0], center=False).translate([-150.0, -SPLIT_Y - 10.0])
        + m3d.CrossSection.square([300.0, 11.0], center=False).translate([-150.0, SPLIT_Y - 1.0])
    )
    p3_wall_steps = m3d.Manifold.extrude(wall_step_2d, 40.0).translate([0.0, 0.0, 21.0])

    p3_mask = p3_core + p3_dovetails + p3_wall_steps
    p3_cut_mask = (
        m3d.Manifold.extrude(p3_core_2d.offset(FIT_CLEARANCE), 58.0).translate([0.0, 0.0, -2.0])
        + m3d.Manifold.extrude(dt_2d.offset(FIT_CLEARANCE), TRACK_FLOOR_Z + 2.0).translate([0.0, 0.0, -1.0])
        + m3d.Manifold.extrude(wall_step_2d.offset(FIT_CLEARANCE), 42.0).translate(
            [0.0, 0.0, 21.0 - FIT_CLEARANCE]
        )
    )

    p3 = full_housing ^ p3_mask
    front_half = m3d.Manifold.cube([300.0, 300.0, 60.0], center=False).translate([-150.0, -300.0, -2.0])
    rear_half = m3d.Manifold.cube([300.0, 300.0, 60.0], center=False).translate([-150.0, 0.0, -2.0])
    p1 = (full_housing - p3_cut_mask) ^ front_half
    p2 = (full_housing - p3_cut_mask) ^ rear_half
    return p1, p2, p3


def build_p6_tiered_island() -> m3d.Manifold:
    """P6: 高架階梯中央島 (z = 14.2..68.0)，頂面 3 個 Ø39 矮罐座，底部前後 2 根定位軸柱帶導角"""
    island = m3d.Manifold.extrude(stadium_cs(R_ISLAND, CENTER_DIST, segs=64), ISLAND_TOP_Z - ISLAND_Z0).translate(
        [0.0, 0.0, ISLAND_Z0]
    )
    for y_seat in (-62.0, 0.0, 62.0):
        seat = m3d.Manifold.cylinder(5.2, 19.5, circular_segments=48).translate([0.0, y_seat, ISLAND_TOP_Z - 5.0])
        island = island - seat

    # 前後兩根 Ø10 定位軸柱 + 0.8 mm 導角
    for yp in (Y_FRONT, Y_REAR):
        tip = m3d.Manifold.cylinder(1.0, AXLE_D / 2.0 - 0.8, AXLE_D / 2.0, circular_segments=40).translate(
            [0.0, yp, 1.0]
        )
        shaft = m3d.Manifold.cylinder(ISLAND_Z0 + 1.0 - 1.8, AXLE_D / 2.0, circular_segments=40).translate(
            [0.0, yp, 1.8]
        )
        island = island + tip + shaft
    return island


def sample_racetrack_pose(s: float, r_mid: float, center_dist: float) -> tuple[float, float, float]:
    half_c = center_dist / 2.0
    arc_len = math.pi * r_mid
    seg1 = center_dist
    seg2 = seg1 + arc_len
    seg3 = seg2 + center_dist
    total = seg3 + arc_len
    s = s % total
    if s < seg1:
        return (r_mid, -half_c + s, 90.0)
    elif s < seg2:
        a = (s - seg1) / r_mid
        return (r_mid * math.cos(a), half_c + r_mid * math.sin(a), math.degrees(a + math.pi / 2.0))
    elif s < seg3:
        return (-r_mid, half_c - (s - seg2), 270.0)
    else:
        a = math.pi + (s - seg3) / r_mid
        return (r_mid * math.cos(a), -half_c + r_mid * math.sin(a), math.degrees(a + math.pi / 2.0))


def manifold_to_trimesh(m: m3d.Manifold) -> trimesh.Trimesh:
    mesh = m.to_mesh()
    verts = np.asarray(mesh.vert_properties[:, :3], dtype=np.float64)
    faces = np.asarray(mesh.tri_verts, dtype=np.int64)
    return trimesh.Trimesh(vertices=verts, faces=faces, process=False)


def export_part_stl(name: str, m: m3d.Manifold, filename: str) -> dict:
    comps = m.decompose()
    assert len(comps) == 1, f"{name} 出現孤立碎片: components={len(comps)}"
    tm = manifold_to_trimesh(m)
    assert tm.is_watertight, f"{name} 非水密!"
    bounds = tm.bounds
    dims = (bounds[1] - bounds[0]).tolist()
    assert max(dims[0], dims[1], dims[2]) <= A1_BED_LIMIT, f"{name} 超出 Bambu A1 床面: {dims}"
    tm.export(str(PARTS_DIR / filename))
    return {
        "file": f"Exports/v5/parts/{filename}",
        "watertight": True,
        "components": 1,
        "dimensions_mm": {"x": round(dims[0], 2), "y": round(dims[1], 2), "z": round(dims[2], 2)},
        "fits_a1_bed_250mm": True,
    }


def main():
    full_housing = build_full_housing()
    p1, p2, p3 = split_housing_p1_p2_p3(full_housing)
    p4 = make_p4_thumbwheel_sprocket().translate([0.0, Y_FRONT, THRUST_Z0])
    p5 = make_p5_rear_sprocket().translate([0.0, Y_REAR, THRUST_Z0])
    p6 = build_p6_tiered_island()
    p7_unit = make_p7_tray_link()

    # 12 節載盤沿跑道排列
    total_len = 2.0 * CENTER_DIST + 2.0 * math.pi * R_MID
    trays = []
    tray_poses = []
    for k in range(TRAY_COUNT):
        s = k * (total_len / TRAY_COUNT)
        x, y, ang = sample_racetrack_pose(s, R_MID, CENTER_DIST)
        t = p7_unit.rotate([0.0, 0.0, ang - 90.0]).translate([x, y, TRAY_Z0])
        trays.append(t)
        tray_poses.append((x, y))

    # === 1. 7 種獨立零件水密、單一實體與 Bambu A1 床面檢查 ===
    p6_inv = p6.rotate([180.0, 0.0, 0.0])
    p6_inv_b = p6_inv.bounding_box()
    p6_inv = p6_inv.translate([0.0, 0.0, -p6_inv_b[2]])

    parts_report = {
        "P1_front_sloped_housing": export_part_stl("P1", p1, "P1_front_sloped_housing.stl"),
        "P2_rear_sloped_housing": export_part_stl("P2", p2, "P2_rear_sloped_housing.stl"),
        "P3_center_dovetail_bridge": export_part_stl("P3", p3, "P3_center_dovetail_bridge.stl"),
        "P4_front_thumbwheel_sprocket": export_part_stl("P4", p4, "P4_front_thumbwheel_sprocket.stl"),
        "P5_rear_sprocket": export_part_stl("P5", p5, "P5_rear_sprocket.stl"),
        "P6_tiered_center_island_inverted": export_part_stl("P6", p6_inv, "P6_tiered_center_island_inverted.stl"),
        "P7_conveyor_tray_link": export_part_stl("P7", p7_unit, "P7_conveyor_tray_link.stl"),
    }

    # === 2. 組裝態零干涉驗證 ===
    asm_list = [("P1", p1), ("P2", p2), ("P3", p3), ("P4", p4), ("P5", p5), ("P6", p6)] + [
        (f"P7_{k}", trays[k]) for k in range(TRAY_COUNT)
    ]
    max_inter = 0.0
    for i in range(len(asm_list)):
        for j in range(i + 1, len(asm_list)):
            v = float((asm_list[i][1] ^ asm_list[j][1]).volume())
            max_inter = max(max_inter, v)
            assert v < 1e-3, f"組裝干涉 {asm_list[i][0]} vs {asm_list[j][0]}: {v}"

    p1_b = p1.bounding_box()
    p4_b = p4.bounding_box()
    dial_protrusion_mm = round(p1_b[1] - p4_b[1], 3)
    assert dial_protrusion_mm >= 6.0, f"撥輪突出量不足: {dial_protrusion_mm}"

    # === 3. 半滿異型瓶 + 高架雙層真實使用情境驗證 ===
    # 下層 12 載盤只放 6 瓶（展現少瓶半滿也能轉 + 方圓矮罐混放），上層高架放 3 矮罐
    sim_bottles = []
    # k=0(圓), k=1(方), k=3(矮), k=5(圓), k=8(方), k=10(圓)
    bottle_specs = {
        0: ("round", m3d.Manifold.cylinder(100.0, 21.0, circular_segments=32), [175, 118, 72, 255]),
        1: ("square", m3d.Manifold.cube([32.0, 32.0, 88.0], center=False).translate([-16.0, -16.0, 0.0]), [190, 88, 65, 255]),
        3: ("short", m3d.Manifold.cylinder(56.0, 21.0, circular_segments=32), [115, 142, 88, 255]),
        5: ("round", m3d.Manifold.cylinder(96.0, 21.0, circular_segments=32), [168, 128, 86, 255]),
        8: ("square", m3d.Manifold.cube([32.0, 32.0, 85.0], center=False).translate([-16.0, -16.0, 0.0]), [190, 88, 65, 255]),
        10: ("round", m3d.Manifold.cylinder(98.0, 21.0, circular_segments=32), [175, 118, 72, 255]),
    }
    for k, (btype, bm, rgba) in bottle_specs.items():
        bx, by = tray_poses[k]
        b_placed = bm.translate([bx, by, TRAY_Z0 + 3.6])
        for pname, pm in asm_list:
            v = float((b_placed ^ pm).volume())
            assert v < 1e-3, f"下層瓶 k={k} 與 {pname} 干涉: {v}"
        sim_bottles.append((f"lower_bottle_{k}", b_placed, rgba))

    for idx_top, y_seat in enumerate((-62.0, 0.0, 62.0)):
        jar = m3d.Manifold.cylinder(46.0, 18.0, circular_segments=32).translate([0.0, y_seat, ISLAND_TOP_Z - 4.8])
        for pname, pm in asm_list:
            v = float((jar ^ pm).volume())
            assert v < 1e-3, f"上層矮罐 #{idx_top} 與 {pname} 干涉: {v}"
        sim_bottles.append((f"upper_jar_{idx_top}", jar, [120, 185, 155, 255]))

    # === 4. 匯出 model.stl, model.glb, exploded.stl, usage_sim.stl ===
    full_asm = m3d.Manifold.compose([m for _, m in asm_list])
    stl_mesh = manifold_to_trimesh(full_asm)
    assert stl_mesh.is_watertight
    stl_mesh.export(str(EXPORT_DIR / "model.stl"))

    color_map = [
        ("P1_front", p1, [72, 102, 134, 255]),
        ("P2_rear", p2, [58, 74, 92, 255]),
        ("P3_bridge", p3, [155, 168, 182, 255]),
        ("P4_front_wheel", p4, [235, 145, 50, 255]),
        ("P5_rear_sprocket", p5, [215, 75, 65, 255]),
        ("P6_tiered_island", p6, [210, 178, 115, 255]),
    ] + [(f"P7_tray_{k}", trays[k], [228, 232, 236, 255]) for k in range(TRAY_COUNT)]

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
            p1.translate([0.0, -45.0, 0.0]),
            p2.translate([0.0, 45.0, 0.0]),
            p3,
            p4.translate([0.0, 0.0, 25.0]),
            p5.translate([0.0, 0.0, 25.0]),
            p6.translate([0.0, 0.0, 95.0]),
        ]
        + [t.translate([0.0, 0.0, 55.0]) for t in trays]
    )
    manifold_to_trimesh(exploded_asm).export(str(EXPORT_DIR / "exploded.stl"))

    usage_asm = m3d.Manifold.compose([m for _, m in asm_list] + [b for _, b, _ in sim_bottles])
    manifold_to_trimesh(usage_asm).export(str(EXPORT_DIR / "usage_sim.stl"))

    bounds = stl_mesh.bounds
    dims = (bounds[1] - bounds[0]).tolist()
    build_info = {
        "revision": "v5",
        "title": "SpiceSpin Pro (C1 迴轉履帶載盤 + C3 前低後高高架階梯)",
        "verified": True,
        "watertight": True,
        "dimensions_mm": {"x": round(dims[0], 2), "y": round(dims[1], 2), "z": round(dims[2], 2)},
        "parts": parts_report,
        "usage_verification": {
            "dial_protrusion_mm": dial_protrusion_mm,
            "all_parts_zero_interference": True,
            "max_part_intersection_mm3": round(max_inter, 6),
            "tray_count": TRAY_COUNT,
            "lower_mixed_bottles": 6,
            "upper_tiered_jars": 3,
            "all_bottles_collision_free": True,
        },
    }
    (EXPORT_DIR / "build.json").write_text(json.dumps(build_info, indent=2, ensure_ascii=False))
    print("BUILD_V5_OK", json.dumps({
        "watertight": True,
        "dimensions_mm": build_info["dimensions_mm"],
        "dial_protrusion_mm": dial_protrusion_mm,
        "parts_count": len(parts_report),
        "all_fit_a1": all(v["fits_a1_bed_250mm"] for v in parts_report.values()),
    }, ensure_ascii=False))


if __name__ == "__main__":
    main()
