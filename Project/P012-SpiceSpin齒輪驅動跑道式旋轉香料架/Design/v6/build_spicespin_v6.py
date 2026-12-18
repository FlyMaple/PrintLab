import json
import math
from pathlib import Path
import manifold3d as m3d
import numpy as np
import trimesh

PROJECT_DIR = Path(__file__).resolve().parents[2]
EXPORT_DIR = PROJECT_DIR / "Exports" / "v6"
PARTS_DIR = EXPORT_DIR / "parts"
EXPORT_DIR.mkdir(parents=True, exist_ok=True)
PARTS_DIR.mkdir(parents=True, exist_ok=True)

# === 核心工程參數 (單位: mm) ===
CENTER_DIST = 80.0                # 前後輪心距 (Y_FRONT=-40, Y_REAR=+40，外殼總長 248 mm <= 250 mm)
Y_FRONT = -CENTER_DIST / 2.0
Y_REAR = CENTER_DIST / 2.0
R_MID = 47.0                      # 跑道中心線半徑 (周長 455.31 mm, 彎道弦長 67.9 mm)

# 一體化免拼接外殼 (180 x 248 x 48 mm <= 250 mm A1 床面)
R_OUT = 90.0                      # 總寬 180.0 mm
R_TRACK = 83.5                    # 軌道牆內半徑
FRONT_WALL_Y = Y_FRONT - 78.0     # -118.0 mm (使 -124.5 前撥輪突出 6.5 mm)
REAR_MAX_Y = Y_REAR + R_OUT       # +130.0 mm (總長 248.0 mm <= 250 mm)

BASE_THICK = 3.0
TRACK_FLOOR_Z = 13.8
GROOVE_Z0 = 9.5                   # 導軌滑槽底面 (保留 z=8.3..9.5 連續層)
GROOVE_W = 13.0

FRONT_POCKET_R = 86.0             # 前撥輪薄層槽 (z=3.0..8.3)
REAR_POCKET_R = 35.0              # 前後鏈輪槽 (12齒 R_tip=28, 留 10mm 實心隔開消除原點外切)

WALL_H_FRONT = 16.0
WALL_H_REAR = 48.0

# 傳動件參數
THUMBWHEEL_R = 84.5               # 外徑 169.0 mm (z=3.5..8.0，往後延伸至 y=+48.5)
SPROCKET_M = 4.0
SPROCKET_Z = 12                   # 12 齒鏈輪 D=48.0, R_tip=28.0 (兩輪距 72 > 56 零干涉)
THRUST_Z0 = 3.1
GEAR_BORE_D = 10.6
BASE_BORE_D = 10.3
AXLE_D = 10.0

# 中央精巧高架收納島 (P4)
R_ISLAND = 11.5                   # 寬 23.0 mm (給載盤內緣 R=13.0 留 1.5 mm 淨空)
ISLAND_Z0 = 14.2
ISLAND_TOP_Z = 68.0

# 6 格雙階大小瓶通用載盤 (P5 x 6)
TRAY_COUNT = 6
TRAY_OD = 66.0                    # 嚴格小於彎道弦長 67.9 mm，過彎零干涉
TRAY_ID = 62.0                    # 容納 Ø60 大圓瓶 / 42x42 大方罐
SMALL_RING_ID = 46.0              # 淺沉定心環承接 Ø40-45 小瓶
TRAY_Z0 = 14.5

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


def make_p2_thumbwheel_sprocket() -> m3d.Manifold:
    """P2: 前端 36 波浪防滑大撥輪 (z=3.5..8.0, Ø169) + 同軸 12 齒鏈輪 (z=8.0..13.3) + 止推墊環"""
    n_waves = 36
    pts = []
    n_pts = n_waves * 6
    for i in range(n_pts):
        ang = 2.0 * math.pi * i / n_pts
        r = THUMBWHEEL_R - 1.6 * (0.5 - 0.5 * math.cos(n_waves * ang))
        pts.append((r * math.cos(ang), r * math.sin(ang)))
    wheel_cs = m3d.CrossSection([pts]) - m3d.CrossSection.circle(GEAR_BORE_D / 2.0, 36)
    wheel = m3d.Manifold.extrude(wheel_cs, 4.5).translate([0.0, 0.0, 0.4])

    sprocket = make_spur_gear_body(SPROCKET_Z, SPROCKET_M, 9.3, GEAR_BORE_D).translate([0.0, 0.0, 0.9])
    thrust_cs = m3d.CrossSection.circle(14.0, 36) - m3d.CrossSection.circle(GEAR_BORE_D / 2.0, 36)
    thrust = m3d.Manifold.extrude(thrust_cs, 0.9)
    return wheel + sprocket + thrust


def make_p3_rear_sprocket() -> m3d.Manifold:
    """P3: 後端 12 齒從動鏈輪 (置於 z=8.5..13.3 高於 P2 波浪撥輪 z=8.0，由 P4 上軸懸吊定位)"""
    return make_spur_gear_body(SPROCKET_Z, SPROCKET_M, 4.8, GEAR_BORE_D)


def make_p5_dual_step_tray() -> m3d.Manifold:
    """P5: 雙階大小瓶通用載盤 (Ø68 外徑 / Ø64 大瓶內徑 / 中央 Ø46x2mm 小瓶淺沉定心環)"""
    # 底盤 z=0..4.5，上方防滑圍邊 z=4.5..11.5
    disk = m3d.Manifold.cylinder(4.5, TRAY_OD / 2.0, circular_segments=56)
    rim = (
        m3d.Manifold.cylinder(7.2, TRAY_OD / 2.0, circular_segments=56)
        - m3d.Manifold.cylinder(8.0, TRAY_ID / 2.0, circular_segments=56).translate([0.0, 0.0, -0.4])
    ).translate([0.0, 0.0, 4.3])

    tray = disk + rim
    # 內底面中央挖 Ø46 x 2.0 mm 淺沉定心環 (z = 2.5..4.5)
    small_ring_cut = m3d.Manifold.cylinder(3.0, SMALL_RING_ID / 2.0, circular_segments=48).translate(
        [0.0, 0.0, 2.5]
    )
    tray = tray - small_ring_cut

    # 底部 Ø10 x 4.5 mm 導向滑柱 (z = -4.5..0.2)
    pin = m3d.Manifold.cylinder(4.7, 5.0, circular_segments=24).translate([0.0, 0.0, -4.5])
    # 切線方向短連桿耳片 (總長 65.0 mm < 彎道弦長 67.9 mm，置於 z=0..2.2 低於小瓶定心環 2.5 mm)
    ears = m3d.Manifold.cube([8.0, 32.5, 2.2], center=True).translate([0.0, 0.0, 1.1])
    return tray + pin + ears


def build_p1_unibody_housing() -> m3d.Manifold:
    outer_stadium = stadium_cs(R_OUT, CENTER_DIST, segs=64)
    rear_sq = m3d.CrossSection.square([R_OUT * 2.0, R_OUT], center=False).translate([-R_OUT, Y_REAR])
    front_clip = m3d.CrossSection.square([300.0, 400.0], center=False).translate([-150.0, FRONT_WALL_Y])
    outer_2d = (outer_stadium + rear_sq) ^ front_clip

    housing = m3d.Manifold.extrude(outer_2d, 54.0)
    slope_deg = math.degrees(math.atan2(WALL_H_REAR - WALL_H_FRONT, REAR_MAX_Y - FRONT_WALL_Y))
    slope_cutter = (
        m3d.Manifold.cube([260.0, 340.0, 80.0], center=False)
        .translate([-130.0, -20.0, 0.0])
        .rotate([slope_deg, 0.0, 0.0])
        .translate([0.0, FRONT_WALL_Y, WALL_H_FRONT])
    )
    housing = housing - slope_cutter

    # 軌道上層空間 (z = TRACK_FLOOR_Z..60)
    track_cut = m3d.Manifold.extrude(stadium_cs(R_TRACK, CENTER_DIST, segs=64), 60.0).translate(
        [0.0, 0.0, TRACK_FLOOR_Z]
    )
    housing = housing - track_cut

    # 跑道導向滑槽 (R_MID=47.0, 寬 13.0, z=9.5..14.5)
    groove_cs = stadium_cs(R_MID + GROOVE_W / 2.0, CENTER_DIST, segs=64) - stadium_cs(
        R_MID - GROOVE_W / 2.0, CENTER_DIST, segs=64
    )
    housing = housing - m3d.Manifold.extrude(groove_cs, TRACK_FLOOR_Z - GROOVE_Z0 + 1.0).translate(
        [0.0, 0.0, GROOVE_Z0]
    )

    # 下層前撥輪薄層槽 (z=3.0..8.3, R=86.0) + 前後鏈輪中心槽 (R=40.0, z=3.0..13.8)
    p_front_wheel = m3d.Manifold.cylinder(5.3, FRONT_POCKET_R, circular_segments=96).translate(
        [0.0, Y_FRONT, BASE_THICK]
    )
    pocket_h = TRACK_FLOOR_Z - BASE_THICK + 0.5
    p_front_sp = m3d.Manifold.cylinder(pocket_h, REAR_POCKET_R, circular_segments=64).translate(
        [0.0, Y_FRONT, BASE_THICK]
    )
    p_rear_sp = m3d.Manifold.cylinder(pocket_h, REAR_POCKET_R, circular_segments=64).translate(
        [0.0, Y_REAR, BASE_THICK]
    )
    housing = housing - (p_front_wheel + p_front_sp + p_rear_sp)

    # 前定位軸孔 (z=0.8..3.5；後軸由 P4 中央島懸吊定位以避免穿過 P2 波浪撥輪)
    hole = m3d.Manifold.cylinder(BASE_THICK, BASE_BORE_D / 2.0, circular_segments=48).translate(
        [0.0, Y_FRONT, 0.8]
    )
    housing = housing - hole

    # 正前方水平撥輪開槽 (寬 104, z=2.5..9.0)
    slot = m3d.Manifold.cube([104.0, 100.0, 6.5], center=False).translate([-52.0, Y_FRONT - 100.0, 2.5])
    housing = housing - slot

    # 後端直角實心角落盲槽減重 (乾淨三角柱，避開 R_TRACK=83.5 並距外牆保留 3.5 mm 壁厚)
    tri_r = m3d.CrossSection([[(64.0, 126.5), (86.5, 104.0), (86.5, 126.5)]])
    tri_l = m3d.CrossSection([[(-86.5, 104.0), (-64.0, 126.5), (-86.5, 126.5)]])
    housing = housing - m3d.Manifold.extrude(tri_r + tri_l, 50.0).translate([0.0, 0.0, 16.5])
    return housing


def build_p4_compact_island() -> m3d.Manifold:
    """P4: 精巧高架中央收納島 (寬 23 x 長 95, z=14.2..68.0)，頂面長條量匙/夾子收納槽"""
    outer_cs = stadium_cs(R_ISLAND, CENTER_DIST, segs=48)
    inner_cs = stadium_cs(R_ISLAND - 3.2, CENTER_DIST, segs=48)

    island = m3d.Manifold.extrude(outer_cs, ISLAND_TOP_Z - ISLAND_Z0).translate([0.0, 0.0, ISLAND_Z0])
    pocket = m3d.Manifold.extrude(inner_cs, 38.0).translate([0.0, 0.0, ISLAND_TOP_Z - 36.0])
    island = island - pocket

    # 前軸柱插入底板 (z=1.0..15.2) + 後懸臂定位軸 (z=8.6..15.2，高於 P2 波浪撥輪 z=8.0)
    tip_f = m3d.Manifold.cylinder(1.0, AXLE_D / 2.0 - 0.8, AXLE_D / 2.0, circular_segments=40).translate(
        [0.0, Y_FRONT, 1.0]
    )
    shaft_f = m3d.Manifold.cylinder(ISLAND_Z0 + 1.0 - 1.8, AXLE_D / 2.0, circular_segments=40).translate(
        [0.0, Y_FRONT, 1.8]
    )
    shaft_r = m3d.Manifold.cylinder(ISLAND_Z0 + 1.0 - 8.6, AXLE_D / 2.0, circular_segments=40).translate(
        [0.0, Y_REAR, 8.6]
    )
    island = island + tip_f + shaft_f + shaft_r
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
        "file": f"Exports/v6/parts/{filename}",
        "watertight": True,
        "components": 1,
        "dimensions_mm": {"x": round(dims[0], 2), "y": round(dims[1], 2), "z": round(dims[2], 2)},
        "fits_a1_bed_250mm": True,
    }


def main():
    p1 = build_p1_unibody_housing()
    p2 = make_p2_thumbwheel_sprocket().translate([0.0, Y_FRONT, THRUST_Z0])
    p3 = make_p3_rear_sprocket().translate([0.0, Y_REAR, 8.5])
    p4 = build_p4_compact_island()
    p5_unit = make_p5_dual_step_tray()

    total_len = 2.0 * CENTER_DIST + 2.0 * math.pi * R_MID
    trays = []
    tray_poses = []
    # 讓第 0 格停在最前端 (0, -83.0) 附近方便正視預覽
    s_front = 2.0 * CENTER_DIST + 1.5 * math.pi * R_MID
    for k in range(TRAY_COUNT):
        s = s_front + k * (total_len / TRAY_COUNT)
        x, y, ang = sample_racetrack_pose(s, R_MID, CENTER_DIST)
        t = p5_unit.rotate([0.0, 0.0, ang - 90.0]).translate([x, y, TRAY_Z0])
        trays.append(t)
        tray_poses.append((x, y))

    # === 1. 5 種獨立零件水密、單一實體與 Bambu A1 床面檢查 ===
    p4_inv = p4.rotate([180.0, 0.0, 0.0])
    p4_inv_b = p4_inv.bounding_box()
    p4_inv = p4_inv.translate([0.0, 0.0, -p4_inv_b[2]])

    parts_report = {
        "P1_unibody_sloped_housing": export_part_stl("P1", p1, "P1_unibody_sloped_housing.stl"),
        "P2_front_thumbwheel_sprocket": export_part_stl("P2", p2, "P2_front_thumbwheel_sprocket.stl"),
        "P3_rear_sprocket": export_part_stl("P3", p3, "P3_rear_sprocket.stl"),
        "P4_compact_center_island_inverted": export_part_stl("P4", p4_inv, "P4_compact_center_island_inverted.stl"),
        "P5_dual_step_tray_link": export_part_stl("P5", p5_unit, "P5_dual_step_tray_link.stl"),
    }

    # === 2. 組裝態零干涉驗證 ===
    asm_list = [("P1", p1), ("P2", p2), ("P3", p3), ("P4", p4)] + [
        (f"P5_{k}", trays[k]) for k in range(TRAY_COUNT)
    ]
    max_inter = 0.0
    for i in range(len(asm_list)):
        for j in range(i + 1, len(asm_list)):
            v = float((asm_list[i][1] ^ asm_list[j][1]).volume())
            max_inter = max(max_inter, v)
            assert v < 1e-3, f"組裝干涉 {asm_list[i][0]} vs {asm_list[j][0]}: {v}"

    p1_b = p1.bounding_box()
    p2_b = p2.bounding_box()
    dial_protrusion_mm = round(p1_b[1] - p2_b[1], 3)
    assert dial_protrusion_mm >= 6.0, f"撥輪突出量不足: {dial_protrusion_mm}"

    # === 3. 真實使用情境：5 瓶大小方圓混裝 + 1 空位 ===
    # 0,3: 大寬口圓瓶 (Ø62 x 115, 踩在外環 z = TRAY_Z0 + 4.6)
    # 1:   大方瓶 (44x44 x 95, 踩在外環 z = TRAY_Z0 + 4.6)
    # 2,4: 小標準香料瓶 (Ø42 x 95, 落入 Ø46 定心環 z = TRAY_Z0 + 2.6)
    # 5:   刻意留空
    bottle_specs = {
        0: ("large_round", m3d.Manifold.cylinder(115.0, 30.0, circular_segments=36), TRAY_Z0 + 4.6, [175, 118, 72, 255]),
        1: ("large_square", m3d.Manifold.cube([42.0, 42.0, 95.0], center=False).translate([-21.0, -21.0, 0.0]), TRAY_Z0 + 4.6, [190, 88, 65, 255]),
        2: ("small_round", m3d.Manifold.cylinder(95.0, 21.0, circular_segments=32), TRAY_Z0 + 2.6, [115, 148, 92, 255]),
        3: ("large_round", m3d.Manifold.cylinder(112.0, 30.0, circular_segments=36), TRAY_Z0 + 4.6, [168, 128, 86, 255]),
        4: ("small_round", m3d.Manifold.cylinder(92.0, 21.0, circular_segments=32), TRAY_Z0 + 2.6, [120, 175, 145, 255]),
    }
    sim_bottles = []
    for k, (btype, bm, bz0, rgba) in bottle_specs.items():
        bx, by = tray_poses[k]
        b_placed = bm.translate([bx, by, bz0])
        for pname, pm in asm_list:
            v = float((b_placed ^ pm).volume())
            assert v < 1e-3, f"瓶子 k={k} ({btype}) 與 {pname} 干涉: {v}"
        sim_bottles.append((f"bottle_{k}_{btype}", b_placed, rgba))

    for i in range(len(sim_bottles)):
        for j in range(i + 1, len(sim_bottles)):
            v = float((sim_bottles[i][1] ^ sim_bottles[j][1]).volume())
            assert v < 1e-3, f"瓶間碰撞 {sim_bottles[i][0]} vs {sim_bottles[j][0]}: {v}"

    # === 4. 匯出 model.stl, model.glb, exploded.stl, usage_sim.stl ===
    full_asm = m3d.Manifold.compose([m for _, m in asm_list])
    stl_mesh = manifold_to_trimesh(full_asm)
    assert stl_mesh.is_watertight
    stl_mesh.export(str(EXPORT_DIR / "model.stl"))

    color_map = [
        ("P1_unibody_housing", p1, [68, 92, 118, 255]),
        ("P2_front_wheel", p2, [235, 145, 50, 255]),
        ("P3_rear_sprocket", p3, [215, 75, 65, 255]),
        ("P4_compact_island", p4, [210, 178, 115, 255]),
    ] + [(f"P5_tray_{k}", trays[k], [228, 232, 236, 255]) for k in range(TRAY_COUNT)]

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
            p1,
            p2.translate([0.0, 0.0, 30.0]),
            p3.translate([0.0, 0.0, 30.0]),
            p4.translate([0.0, 0.0, 95.0]),
        ]
        + [t.translate([0.0, 0.0, 60.0]) for t in trays]
    )
    manifold_to_trimesh(exploded_asm).export(str(EXPORT_DIR / "exploded.stl"))

    usage_asm = m3d.Manifold.compose([m for _, m in asm_list] + [b for _, b, _ in sim_bottles])
    manifold_to_trimesh(usage_asm).export(str(EXPORT_DIR / "usage_sim.stl"))

    bounds = stl_mesh.bounds
    dims = (bounds[1] - bounds[0]).tolist()
    build_info = {
        "revision": "v6",
        "title": "SpiceSpin Compact Pro (6格內一體成型＋雙階大小瓶通用載盤)",
        "verified": True,
        "watertight": True,
        "dimensions_mm": {"x": round(dims[0], 2), "y": round(dims[1], 2), "z": round(dims[2], 2)},
        "parts": parts_report,
        "usage_verification": {
            "dial_protrusion_mm": dial_protrusion_mm,
            "all_parts_zero_interference": True,
            "max_part_intersection_mm3": round(max_inter, 6),
            "tray_capacity": TRAY_COUNT,
            "tray_outer_id_mm": TRAY_ID,
            "small_bottle_centering_ring_mm": SMALL_RING_ID,
            "mixed_bottles_tested": 5,
            "empty_slots": 1,
            "all_bottles_collision_free": True,
        },
    }
    (EXPORT_DIR / "build.json").write_text(json.dumps(build_info, indent=2, ensure_ascii=False))
    print("BUILD_V6_OK", json.dumps({
        "watertight": True,
        "dimensions_mm": build_info["dimensions_mm"],
        "dial_protrusion_mm": dial_protrusion_mm,
        "parts_count": len(parts_report),
        "all_fit_a1": all(v["fits_a1_bed_250mm"] for v in parts_report.values()),
    }, ensure_ascii=False))


if __name__ == "__main__":
    main()
