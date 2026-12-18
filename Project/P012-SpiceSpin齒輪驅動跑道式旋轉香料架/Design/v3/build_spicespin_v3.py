import json
import math
from pathlib import Path
import manifold3d as m3d
import numpy as np
import trimesh

PROJECT_DIR = Path(__file__).resolve().parents[2]
EXPORT_DIR = PROJECT_DIR / "Exports" / "v3"
PARTS_DIR = EXPORT_DIR / "parts"
EXPORT_DIR.mkdir(parents=True, exist_ok=True)
PARTS_DIR.mkdir(parents=True, exist_ok=True)

# === 核心工程參數 (單位: mm) ===
MODULE = 3.0
Z_LARGE = 54
Z_IDLER = 12
D_LARGE = MODULE * Z_LARGE        # 162.0 mm (節圓半徑 81.0 mm)
D_IDLER = MODULE * Z_IDLER        # 36.0 mm (節圓半徑 18.0 mm)
CENTER_DIST = D_LARGE + D_IDLER   # 198.0 mm
Y_FRONT = -CENTER_DIST / 2.0      # -99.0 mm
Y_REAR = CENTER_DIST / 2.0        # +99.0 mm

R1_PITCH = D_LARGE / 2.0
R1_TIP = R1_PITCH + MODULE        # 84.0 mm
R1_ROOT = R1_PITCH - 1.25 * MODULE  # 77.25 mm

R2_PITCH = D_IDLER / 2.0
R2_TIP = R2_PITCH + MODULE        # 21.0 mm
R2_ROOT = R2_PITCH - 1.25 * MODULE  # 14.25 mm

# 軌道與全包覆外殼
R_ISLAND = 23.0                   # 寬 46.0 mm > 42.0 mm P5 外徑
W_TRACK = 52.0                    # 適配 Ø45-48 mm 香料瓶
R_TRACK_OUT = R_ISLAND + W_TRACK  # 75.0 mm
R_BASE_OUT = 87.5                 # 外殼統一外輪廓 (消除 v2 側面肩部齒尖外露)
R_POCKET = 85.0                   # 大齒輪容納槽半徑 (留 2.5 mm 實心側壁)
R_IDLER_POCKET = 22.0             # 小惰輪容納槽半徑

FRONT_WALL_Y = Y_FRONT - 78.5     # -177.5 mm (讓前大齒輪 -183 mm 突出 5.4 mm)

BASE_THICK = 3.0
DECK_Z = 11.2                     # 過渡區滑行平台頂面
LOWER_H = 13.5                    # 撥輪開槽頂面高度
WALL_HEIGHT = 45.0                # 總高度

GEAR_Z0 = 3.5                     # 齒輪本體底面 (下方有 0.4 mm 止推墊環 z=3.1..3.5)
GEAR_THICK = 8.0                  # P4 頂面 z = 11.5 mm
IDLER_THICK = 7.0                 # P5 頂面 z = 10.5 mm
THRUST_Z0 = 3.1                   # 與底座 z=3.0 保留 0.1 mm 旋轉間隙
THRUST_H = GEAR_Z0 - THRUST_Z0    # 0.4 mm

AXLE_D = 10.0                     # P6 三軸直徑
GEAR_BORE_D = 10.6                # 齒輪內孔 (單邊 0.3 mm 滑配)
BASE_BORE_D = 10.3                # 底座軸孔 (單邊 0.15 mm 定位配合)

ISLAND_Z0 = 12.2                  # P6 島底 z = 12.2 (與 P4 頂面留 0.7 mm 浮空隙)
AXLE_Z0 = 1.0                     # 軸柱底部

SPLIT_Y = 24.0                    # P1/P3 與 P3/P2 主切分面
FIT_CLEARANCE = 0.2               # P1/P2/P3 燕尾與階梯卡扣單邊裝配公差

BOTTLE_D = 48.0
BOTTLE_H = 110.0
BOTTLE_Z0 = 11.6
BOTTLE_COUNT = 12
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


def make_spur_gear_with_thrust(
    teeth: int,
    module: float,
    thickness: float,
    bore_d: float,
    thrust_od: float,
    backlash_angle: float = 0.04,
) -> m3d.Manifold:
    """建立正齒輪並於底面中心加上止推減摩墊環 (z = 0..thickness+THRUST_H)"""
    pitch_r = (module * teeth) / 2.0
    tip_r = pitch_r + module
    root_r = pitch_r - 1.25 * module
    step = 2.0 * math.pi / teeth

    half_root = step * (0.27 - backlash_angle)
    half_tip = step * (0.14 - backlash_angle * 0.6)

    pts = []
    for i in range(teeth):
        ac = i * step
        pts.append((root_r * math.cos(ac - step * 0.5), root_r * math.sin(ac - step * 0.5)))
        pts.append((root_r * math.cos(ac - half_root), root_r * math.sin(ac - half_root)))
        pts.append((tip_r * math.cos(ac - half_tip), tip_r * math.sin(ac - half_tip)))
        pts.append((tip_r * math.cos(ac + half_tip), tip_r * math.sin(ac + half_tip)))
        pts.append((root_r * math.cos(ac + half_root), root_r * math.sin(ac + half_root)))

    outer_cs = m3d.CrossSection([pts])
    bore_cs = m3d.CrossSection.circle(bore_d / 2.0, 48)
    gear_body = m3d.Manifold.extrude(outer_cs - bore_cs, thickness).translate([0.0, 0.0, THRUST_H])

    thrust_cs = m3d.CrossSection.circle(thrust_od / 2.0, 48) - bore_cs
    thrust_ring = m3d.Manifold.extrude(thrust_cs, THRUST_H + 0.5)  # +0.5 融入齒輪底面確保單一實體
    return gear_body + thrust_ring


def manifold_to_trimesh(m: m3d.Manifold) -> trimesh.Trimesh:
    mesh = m.to_mesh()
    verts = np.asarray(mesh.vert_properties[:, :3], dtype=np.float64)
    faces = np.asarray(mesh.tri_verts, dtype=np.int64)
    return trimesh.Trimesh(vertices=verts, faces=faces, process=False)


def build_full_housing() -> m3d.Manifold:
    # 1. 全包覆外輪廓 (z = 0..WALL_HEIGHT)：前端切齊 FRONT_WALL_Y，後端直角方正
    outer_stadium = stadium_cs(R_BASE_OUT, CENTER_DIST, segs=64)
    rear_sq = m3d.CrossSection.square([R_BASE_OUT * 2.0, R_BASE_OUT], center=False).translate(
        [-R_BASE_OUT, Y_REAR]
    )
    front_clip = m3d.CrossSection.square([300.0, 500.0], center=False).translate(
        [-150.0, FRONT_WALL_Y]
    )
    outer_2d = (outer_stadium + rear_sq) ^ front_clip
    housing = m3d.Manifold.extrude(outer_2d, WALL_HEIGHT)

    # 2. 挖除軌道空間至過渡區滑行平台高度 DECK_Z (z = DECK_Z..WALL_HEIGHT+1)
    track_cs = stadium_cs(R_TRACK_OUT, CENTER_DIST, segs=64)
    track_cut = m3d.Manifold.extrude(track_cs, WALL_HEIGHT).translate([0.0, 0.0, DECK_Z])
    housing = housing - track_cut

    # 3. 挖除前後 P4 大齒輪容納槽與中央 P5 惰輪槽 (z = BASE_THICK..LOWER_H)
    pocket_h = LOWER_H - BASE_THICK
    p_front = m3d.Manifold.cylinder(pocket_h, R_POCKET, circular_segments=96).translate(
        [0.0, Y_FRONT, BASE_THICK]
    )
    p_rear = m3d.Manifold.cylinder(pocket_h, R_POCKET, circular_segments=96).translate(
        [0.0, Y_REAR, BASE_THICK]
    )
    p_idler = m3d.Manifold.cylinder(pocket_h, R_IDLER_POCKET, circular_segments=64).translate(
        [0.0, 0.0, BASE_THICK]
    )
    housing = housing - (p_front + p_rear + p_idler)

    # 4. 挖除三個底座定位軸孔 (z = 0.8..BASE_THICK + 0.5)
    for y_pos in (Y_FRONT, 0.0, Y_REAR):
        hole = m3d.Manifold.cylinder(BASE_THICK, BASE_BORE_D / 2.0, circular_segments=48).translate(
            [0.0, y_pos, 0.8]
        )
        housing = housing - hole

    # 5. P1 前端水平撥輪開槽 (z = 2.5..LOWER_H, x = -48..+48, y <= Y_FRONT)
    slot = m3d.Manifold.cube([96.0, 100.0, LOWER_H - 2.5], center=False).translate(
        [-48.0, Y_FRONT - 100.0, 2.5]
    )
    housing = housing - slot

    # 6. 減重盲槽 (z = 16.5..WALL_HEIGHT+1，嚴格內縮 3.5 mm 壁厚且避開 y = ±SPLIT_Y 切縫區)
    safe_ring_2d = (outer_2d - stadium_cs(R_TRACK_OUT + 4.0, CENTER_DIST, segs=64)).offset(-3.5)
    # 僅在 P2 後角/後側 (y >= 115) 與 左右側牆中段 (|y| in 42..90) 減重
    rear_zone = m3d.CrossSection.square([200.0, 90.0], center=False).translate([-100.0, 115.0])
    side_f_zone = m3d.CrossSection.square([200.0, 48.0], center=False).translate([-100.0, -90.0])
    side_r_zone = m3d.CrossSection.square([200.0, 48.0], center=False).translate([-100.0, 42.0])
    weight_2d = safe_ring_2d ^ (rear_zone + side_f_zone + side_r_zone)
    weight_cut = m3d.Manifold.extrude(weight_2d, WALL_HEIGHT).translate([0.0, 0.0, 16.5])
    housing = housing - weight_cut

    return housing


def split_housing_p1_p2_p3(full_housing: m3d.Manifold) -> tuple[m3d.Manifold, m3d.Manifold, m3d.Manifold]:
    """將全包覆外殼精確拆分為 P1 前底座、P2 後底座、P3 中央燕尾橋樑，含 0.2 mm 裝配公差"""

    def dovetail_2d(x_center: float, y_base: float, direction: int) -> m3d.CrossSection:
        """建立梯形燕尾榫 2D 輪廓 (頸寬 8.0, 頭寬 13.0, 長 14.0)"""
        y0 = y_base
        y1 = y_base + direction * 14.0
        pts = [
            (x_center - 4.0, y0),
            (x_center + 4.0, y0),
            (x_center + 6.5, y1),
            (x_center - 6.5, y1),
        ]
        if direction < 0:
            pts = pts[::-1]
        return m3d.CrossSection([pts])

    # P3 核心區域 (y in [-SPLIT_Y, +SPLIT_Y])
    p3_core_2d = m3d.CrossSection.square([300.0, SPLIT_Y * 2.0], center=True)
    p3_core = m3d.Manifold.extrude(p3_core_2d, WALL_HEIGHT + 2.0).translate([0.0, 0.0, -1.0])

    # P3 底部燕尾榫頭 (左右 x = ±68.0, z = 0..DECK_Z，位於 R_POCKET 之外，具備完整 11.2 mm 實心高度)
    dt_2d = (
        dovetail_2d(-68.0, -SPLIT_Y + 0.5, -1)
        + dovetail_2d(68.0, -SPLIT_Y + 0.5, -1)
        + dovetail_2d(-68.0, SPLIT_Y - 0.5, +1)
        + dovetail_2d(68.0, SPLIT_Y - 0.5, +1)
    )
    p3_dovetails = m3d.Manifold.extrude(dt_2d, DECK_Z + 1.0).translate([0.0, 0.0, -0.5])

    # P3 側牆階梯卡扣 (左右牆上半部 z = 26.0..WALL_HEIGHT+1 向前後各延伸 12.0 mm 搭接)
    wall_step_2d = (
        m3d.CrossSection.square([300.0, 13.0], center=False).translate([-150.0, -SPLIT_Y - 12.0])
        + m3d.CrossSection.square([300.0, 13.0], center=False).translate([-150.0, SPLIT_Y - 1.0])
    )
    p3_wall_steps = m3d.Manifold.extrude(wall_step_2d, WALL_HEIGHT).translate([0.0, 0.0, 26.0])

    p3_mask = p3_core + p3_dovetails + p3_wall_steps

    # P3 切割遮罩外擴 FIT_CLEARANCE (0.2 mm) 用於從 P1/P2 挖除對應缺口
    p3_core_tol = m3d.Manifold.extrude(p3_core_2d.offset(FIT_CLEARANCE), WALL_HEIGHT + 4.0).translate(
        [0.0, 0.0, -2.0]
    )
    p3_dt_tol = m3d.Manifold.extrude(dt_2d.offset(FIT_CLEARANCE), DECK_Z + 2.0).translate(
        [0.0, 0.0, -1.0]
    )
    p3_step_tol = m3d.Manifold.extrude(wall_step_2d.offset(FIT_CLEARANCE), WALL_HEIGHT).translate(
        [0.0, 0.0, 26.0 - FIT_CLEARANCE]
    )
    p3_cut_mask = p3_core_tol + p3_dt_tol + p3_step_tol

    p3 = full_housing ^ p3_mask

    front_half = m3d.Manifold.cube([300.0, 300.0, WALL_HEIGHT + 4.0], center=False).translate(
        [-150.0, -300.0, -2.0]
    )
    rear_half = m3d.Manifold.cube([300.0, 300.0, WALL_HEIGHT + 4.0], center=False).translate(
        [-150.0, 0.0, -2.0]
    )

    p1 = (full_housing - p3_cut_mask) ^ front_half
    p2 = (full_housing - p3_cut_mask) ^ rear_half
    return p1, p2, p3


def build_island() -> m3d.Manifold:
    island_h = WALL_HEIGHT - ISLAND_Z0
    outer_cs = stadium_cs(R_ISLAND, CENTER_DIST, segs=64)
    inner_cs = stadium_cs(R_ISLAND - 3.5, CENTER_DIST, segs=64)

    island_base = m3d.Manifold.extrude(outer_cs, 4.0).translate([0.0, 0.0, ISLAND_Z0])
    island_wall = m3d.Manifold.extrude(outer_cs - inner_cs, island_h - 4.0).translate(
        [0.0, 0.0, ISLAND_Z0 + 4.0]
    )
    island = island_base + island_wall

    # 兩道橫向加強肋 / 儲物分隔板 (y = -45, +45)
    for y_rib in (-45.0, 45.0):
        rib = m3d.Manifold.cube([R_ISLAND * 2.0 - 4.0, 3.0, island_h - 4.0], center=False).translate(
            [-(R_ISLAND - 2.0), y_rib - 1.5, ISLAND_Z0 + 3.5]
        )
        island = island + rib

    # 底部三根定位軸柱 + 0.8 mm 導引倒角
    chamfer_h = 0.8
    shaft_z0 = AXLE_Z0 + chamfer_h
    shaft_h = ISLAND_Z0 + 1.0 - shaft_z0
    for y_pos in (Y_FRONT, 0.0, Y_REAR):
        tip = m3d.Manifold.cylinder(
            chamfer_h + 0.2, AXLE_D / 2.0 - 0.8, AXLE_D / 2.0, circular_segments=48
        ).translate([0.0, y_pos, AXLE_Z0])
        shaft = m3d.Manifold.cylinder(shaft_h, AXLE_D / 2.0, circular_segments=48).translate(
            [0.0, y_pos, shaft_z0]
        )
        island = island + tip + shaft

    return island


def sample_racetrack_point(s: float, r_mid: float, center_dist: float) -> tuple[float, float]:
    half_c = center_dist / 2.0
    arc_len = math.pi * r_mid
    seg1 = center_dist
    seg2 = seg1 + arc_len
    seg3 = seg2 + center_dist
    total = seg3 + arc_len
    s = s % total
    if s < seg1:
        return (r_mid, -half_c + s)
    elif s < seg2:
        a = (s - seg1) / r_mid
        return (r_mid * math.cos(a), half_c + r_mid * math.sin(a))
    elif s < seg3:
        return (-r_mid, half_c - (s - seg2))
    else:
        a = math.pi + (s - seg3) / r_mid
        return (r_mid * math.cos(a), -half_c + r_mid * math.sin(a))


def build_bottles() -> list[tuple[tuple[float, float], m3d.Manifold]]:
    r_mid = R_ISLAND + W_TRACK / 2.0
    total_len = 2.0 * CENTER_DIST + 2.0 * math.pi * r_mid
    s_front_center = 2.0 * CENTER_DIST + 1.5 * math.pi * r_mid
    bottles = []
    for k in range(BOTTLE_COUNT):
        s = s_front_center + k * (total_len / BOTTLE_COUNT)
        x, y = sample_racetrack_point(s, r_mid, CENTER_DIST)
        b = m3d.Manifold.cylinder(BOTTLE_H, BOTTLE_D / 2.0, circular_segments=36).translate(
            [x, y, BOTTLE_Z0]
        )
        bottles.append(((round(x, 2), round(y, 2)), b))
    return bottles


def export_part_stl(name: str, m: m3d.Manifold, filename: str) -> dict:
    comps = m.decompose()
    assert len(comps) == 1, f"{name} 存在非預期孤立殘片: components={len(comps)}"
    tm = manifold_to_trimesh(m)
    assert tm.is_watertight, f"{name} 非水密!"
    bounds = tm.bounds
    dims = (bounds[1] - bounds[0]).tolist()
    assert max(dims[0], dims[1], dims[2]) <= A1_BED_LIMIT, f"{name} 超出 Bambu A1 床面: {dims}"
    tm.export(str(PARTS_DIR / filename))
    return {
        "file": f"Exports/v3/parts/{filename}",
        "watertight": True,
        "components": 1,
        "dimensions_mm": {
            "x": round(dims[0], 2),
            "y": round(dims[1], 2),
            "z": round(dims[2], 2),
        },
        "fits_a1_bed_250mm": True,
    }


def main():
    full_housing = build_full_housing()
    p1, p2, p3 = split_housing_p1_p2_p3(full_housing)

    p4_front = make_spur_gear_with_thrust(Z_LARGE, MODULE, GEAR_THICK, GEAR_BORE_D, 28.0).translate(
        [0.0, Y_FRONT, THRUST_Z0]
    )
    p4_rear = make_spur_gear_with_thrust(Z_LARGE, MODULE, GEAR_THICK, GEAR_BORE_D, 28.0).translate(
        [0.0, Y_REAR, THRUST_Z0]
    )
    p5_idler = make_spur_gear_with_thrust(Z_IDLER, MODULE, IDLER_THICK, GEAR_BORE_D, 20.0).translate(
        [0.0, 0.0, THRUST_Z0]
    )
    p6_island = build_island()

    # === 1. 獨立零件水密、單一實體與 Bambu A1 床面檢查 ===
    # P6 輸出時翻轉 180° 使頂面朝下、三軸朝上免支撐列印
    p6_inverted = p6_island.rotate([180.0, 0.0, 0.0])
    p6_inv_bbox = p6_inverted.bounding_box()
    p6_inverted = p6_inverted.translate([0.0, 0.0, -p6_inv_bbox[2]])

    parts_report = {
        "P1_front_housing": export_part_stl("P1", p1, "P1_front_housing.stl"),
        "P2_rear_housing": export_part_stl("P2", p2, "P2_rear_housing.stl"),
        "P3_center_connector": export_part_stl("P3", p3, "P3_center_connector.stl"),
        "P4_large_gear": export_part_stl("P4", p4_front, "P4_large_gear.stl"),
        "P5_idler_gear": export_part_stl("P5", p5_idler, "P5_idler_gear.stl"),
        "P6_center_island_print_inverted": export_part_stl(
            "P6", p6_inverted, "P6_center_island_print_inverted.stl"
        ),
    }

    # === 2. 組裝態兩兩零干涉驗證 ===
    asm_named = [
        ("P1", p1),
        ("P2", p2),
        ("P3", p3),
        ("P4_front", p4_front),
        ("P4_rear", p4_rear),
        ("P5", p5_idler),
        ("P6", p6_island),
    ]
    max_inter_vol = 0.0
    inter_pairs = {}
    for i in range(len(asm_named)):
        for j in range(i + 1, len(asm_named)):
            n1, m1 = asm_named[i]
            n2, m2 = asm_named[j]
            v = float((m1 ^ m2).volume())
            max_inter_vol = max(max_inter_vol, v)
            assert v < 1e-3, f"組裝干涉失敗 {n1} vs {n2}: vol={v}"
            if v > 0.0:
                inter_pairs[f"{n1}_vs_{n2}"] = round(v, 6)

    # 前端撥輪突出量
    p1_bbox = p1.bounding_box()
    p4f_bbox = p4_front.bounding_box()
    dial_protrusion_mm = round(p1_bbox[1] - p4f_bbox[1], 3)
    assert dial_protrusion_mm >= 5.0, f"前端撥輪突出量不足: {dial_protrusion_mm}"

    # === 3. 12 瓶真實使用情境驗證 ===
    bottles_with_pos = build_bottles()
    for idx, (pos, b) in enumerate(bottles_with_pos):
        for pname, pm in asm_named:
            v = float((b ^ pm).volume())
            assert v < 1e-3, f"瓶子 #{idx} {pos} 與 {pname} 干涉: vol={v}"

    min_bottle_spacing = min(
        math.hypot(
            bottles_with_pos[i][0][0] - bottles_with_pos[(i + 1) % BOTTLE_COUNT][0][0],
            bottles_with_pos[i][0][1] - bottles_with_pos[(i + 1) % BOTTLE_COUNT][0][1],
        )
        for i in range(BOTTLE_COUNT)
    )
    assert min_bottle_spacing > BOTTLE_D

    # === 4. 輸出 model.stl、彩色 model.glb、exploded.stl、usage_sim.stl ===
    full_asm = m3d.Manifold.compose([m for _, m in asm_named])
    stl_mesh = manifold_to_trimesh(full_asm)
    stl_mesh.export(str(EXPORT_DIR / "model.stl"))

    part_colors = [
        ("P1_front_housing", p1, [65, 82, 102, 255]),
        ("P2_rear_housing", p2, [82, 104, 128, 255]),
        ("P3_center_connector", p3, [155, 168, 182, 255]),
        ("P4_front_gear", p4_front, [235, 145, 50, 255]),
        ("P4_rear_gear", p4_rear, [235, 145, 50, 255]),
        ("P5_idler_gear", p5_idler, [215, 75, 65, 255]),
        ("P6_center_island", p6_island, [95, 165, 130, 255]),
    ]
    scene = trimesh.Scene()
    rot = trimesh.transformations.rotation_matrix(-math.pi / 2.0, [1, 0, 0])
    for name, m_part, rgba in part_colors:
        tm = manifold_to_trimesh(m_part)
        tm.visual.face_colors = np.tile(rgba, (len(tm.faces), 1))
        tm.apply_scale(0.001)
        tm.apply_transform(rot)
        scene.add_geometry(tm, node_name=name, geom_name=name)
    scene.export(str(EXPORT_DIR / "model.glb"))

    exploded_asm = m3d.Manifold.compose([
        p1.translate([0.0, -45.0, 0.0]),
        p2.translate([0.0, 45.0, 0.0]),
        p3,
        p4_front.translate([0.0, 0.0, 25.0]),
        p4_rear.translate([0.0, 0.0, 25.0]),
        p5_idler.translate([0.0, 0.0, 25.0]),
        p6_island.translate([0.0, 0.0, 70.0]),
    ])
    manifold_to_trimesh(exploded_asm).export(str(EXPORT_DIR / "exploded.stl"))

    usage_asm = m3d.Manifold.compose(
        [m for _, m in asm_named] + [b for _, b in bottles_with_pos]
    )
    manifold_to_trimesh(usage_asm).export(str(EXPORT_DIR / "usage_sim.stl"))

    bounds = stl_mesh.bounds
    dims = (bounds[1] - bounds[0]).tolist()

    build_info = {
        "revision": "v3",
        "verified": True,
        "watertight": bool(stl_mesh.is_watertight),
        "dimensions_mm": {
            "x": round(dims[0], 2),
            "y": round(dims[1], 2),
            "z": round(dims[2], 2),
        },
        "optimizations": [
            "全包覆外殼消除側面齒尖外露，僅留前端 96x11mm 撥輪槽",
            "6 件 5 種獨立可列印分件（P1/P2/P3 燕尾卡榫 + 側牆階梯卡扣，0.2mm 裝配公差）",
            "P4/P5 底部增設 0.4mm 止推減摩墊環",
            "P2 後角與側牆盲槽鏤空減重",
            "P6 三格儲物加強肋 + 軸端 0.8mm 導角 + 倒置免支撐 STL",
        ],
        "parts": parts_report,
        "usage_verification": {
            "dial_protrusion_mm": dial_protrusion_mm,
            "all_parts_zero_interference": True,
            "max_part_intersection_mm3": round(max_inter_vol, 6),
            "bottle_count": BOTTLE_COUNT,
            "bottle_diameter_mm": BOTTLE_D,
            "bottle_height_mm": BOTTLE_H,
            "min_bottle_spacing_mm": round(min_bottle_spacing, 2),
            "all_bottles_collision_free": True,
        },
    }
    (EXPORT_DIR / "build.json").write_text(json.dumps(build_info, indent=2, ensure_ascii=False))
    print("BUILD_V3_OK", json.dumps({
        "watertight": build_info["watertight"],
        "dimensions_mm": build_info["dimensions_mm"],
        "dial_protrusion_mm": dial_protrusion_mm,
        "parts_count": len(parts_report),
        "all_fit_a1": all(v["fits_a1_bed_250mm"] for v in parts_report.values()),
    }, ensure_ascii=False))


if __name__ == "__main__":
    main()
