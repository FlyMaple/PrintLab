import json
import math
from pathlib import Path
import manifold3d as m3d
import numpy as np
import trimesh

PROJECT_DIR = Path(__file__).resolve().parents[2]
EXPORT_DIR = PROJECT_DIR / "Exports" / "v2"
EXPORT_DIR.mkdir(parents=True, exist_ok=True)

# === 核心工程參數 (單位: mm) ===
MODULE = 3.0
Z_LARGE = 54
Z_IDLER = 12
D_LARGE = MODULE * Z_LARGE        # 162.0 mm (節圓半徑 81.0 mm)
D_IDLER = MODULE * Z_IDLER        # 36.0 mm (節圓半徑 18.0 mm)
CENTER_DIST = D_LARGE + D_IDLER   # 198.0 mm
Y_FRONT = -CENTER_DIST / 2.0      # -99.0 mm
Y_REAR = CENTER_DIST / 2.0        # +99.0 mm

R1_PITCH = D_LARGE / 2.0          # 81.0 mm
R1_TIP = R1_PITCH + MODULE        # 84.0 mm
R1_ROOT = R1_PITCH - 1.25 * MODULE  # 77.25 mm

R2_PITCH = D_IDLER / 2.0          # 18.0 mm
R2_TIP = R2_PITCH + MODULE        # 21.0 mm
R2_ROOT = R2_PITCH - 1.25 * MODULE  # 14.25 mm

# 軌道與中央島
R_ISLAND = 23.0                   # 寬 46.0 mm > 42.0 mm P5 外徑
W_TRACK = 52.0                    # 適配 Ø45-48 mm 香料瓶
R_TRACK_OUT = R_ISLAND + W_TRACK  # 75.0 mm (< R1_ROOT 77.25)
WALL_THICK = 3.5
R_WALL_OUT = R_TRACK_OUT + WALL_THICK  # 78.5 mm

R_BASE_OUT = 87.5                 # 下層包覆底座外半徑
R_POCKET = 85.0                   # 大齒輪容納槽半徑
R_IDLER_POCKET = 22.0             # 小惰輪容納槽半徑

BASE_THICK = 3.0
DECK_Z = 11.2                     # 過渡區滑行平台頂面 (略低於 P4 頂面 11.5 mm)
LOWER_H = 13.5                    # 下層包覆高度
WALL_HEIGHT = 45.0                # 總高度

GEAR_Z0 = 3.5
GEAR_THICK = 8.0                  # P4 頂面 z = 11.5 mm
IDLER_THICK = 7.0                 # P5 頂面 z = 10.5 mm

AXLE_D = 10.0                     # P6 三軸直徑
GEAR_BORE_D = 10.6                # 齒輪內孔 (單邊 0.3 mm 滑配)
BASE_BORE_D = 10.3                # 底座軸孔 (單邊 0.15 mm 定位配合)

ISLAND_Z0 = 12.2                  # P6 島底 z = 12.2 (與 P4 頂面留 0.7 mm 浮空隙)
AXLE_Z0 = 1.0                     # 軸柱底部

BOTTLE_D = 48.0
BOTTLE_H = 110.0
BOTTLE_Z0 = 11.6
BOTTLE_COUNT = 12


def stadium_cs(r: float, center_dist: float, segs: int = 64) -> m3d.CrossSection:
    """建立跑道型 (Stadium) 2D CrossSection"""
    half_c = center_dist / 2.0
    pts = []
    for i in range(segs + 1):
        a = math.pi * i / segs
        pts.append((r * math.cos(a), half_c + r * math.sin(a)))
    for i in range(segs + 1):
        a = math.pi + math.pi * i / segs
        pts.append((r * math.cos(a), -half_c + r * math.sin(a)))
    return m3d.CrossSection([pts])


def make_spur_gear_manifold(
    teeth: int,
    module: float,
    thickness: float,
    bore_d: float,
    backlash_angle: float = 0.03,
) -> m3d.Manifold:
    """
    建立正齒輪 Manifold：
    角度 0 處為第 0 齒的齒峰中心。
    透過齒厚微調（backlash_angle）保留列印與嚙合餘裕，確保零干涉。
    """
    pitch_r = (module * teeth) / 2.0
    tip_r = pitch_r + module
    root_r = pitch_r - 1.25 * module
    step = 2.0 * math.pi / teeth

    # 半齒角度（在節圓處約 step/4，扣掉 backlash 確保齒合不緊咬）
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
    gear_cs = outer_cs - bore_cs
    return m3d.Manifold.extrude(gear_cs, thickness)


def manifold_to_trimesh(m: m3d.Manifold) -> trimesh.Trimesh:
    mesh = m.to_mesh()
    verts = np.asarray(mesh.vert_properties[:, :3], dtype=np.float64)
    faces = np.asarray(mesh.tri_verts, dtype=np.int64)
    return trimesh.Trimesh(vertices=verts, faces=faces, process=False)


def build_housing() -> m3d.Manifold:
    # 1. 下層底座外廓 (z = 0..LOWER_H)：跑道型 R_BASE_OUT + 後端直角方正，切齊前端 y >= Y_FRONT - R_WALL_OUT
    base_stadium = stadium_cs(R_BASE_OUT, CENTER_DIST, segs=64)
    rear_sq = m3d.CrossSection.square([R_BASE_OUT * 2.0, R_BASE_OUT], center=False).translate(
        [-R_BASE_OUT, Y_REAR]
    )
    front_clip = m3d.CrossSection.square([300.0, 500.0], center=False).translate(
        [-150.0, Y_FRONT - R_WALL_OUT]
    )
    lower_2d = (base_stadium + rear_sq) ^ front_clip
    lower_body = m3d.Manifold.extrude(lower_2d, LOWER_H)

    # 2. 上層擋瓶外牆 (z = LOWER_H..WALL_HEIGHT)
    upper_outer_2d = stadium_cs(R_WALL_OUT, CENTER_DIST, segs=64)
    upper_rear_sq = m3d.CrossSection.square([R_WALL_OUT * 2.0, R_WALL_OUT], center=False).translate(
        [-R_WALL_OUT, Y_REAR]
    )
    upper_2d = (upper_outer_2d + upper_rear_sq) - stadium_cs(R_TRACK_OUT, CENTER_DIST, segs=64)
    upper_wall = m3d.Manifold.extrude(upper_2d, WALL_HEIGHT - LOWER_H).translate([0.0, 0.0, LOWER_H])

    housing = lower_body + upper_wall

    # 3. 挖除下層軌道面至過渡區滑行平台高度 DECK_Z (z = DECK_Z..LOWER_H + 1)
    track_cut = m3d.Manifold.extrude(
        stadium_cs(R_TRACK_OUT, CENTER_DIST, segs=64), WALL_HEIGHT
    ).translate([0.0, 0.0, DECK_Z])
    housing = housing - track_cut

    # 4. 挖除前後 P4 大齒輪容納槽 & 中央 P5 惰輪容納槽 (z = BASE_THICK..LOWER_H + 0.5)
    pocket_h = LOWER_H - BASE_THICK + 0.5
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

    # 5. 挖除三個底座定位軸孔 (z = 0.8..BASE_THICK + 0.5)
    for y_pos in (Y_FRONT, 0.0, Y_REAR):
        hole = m3d.Manifold.cylinder(BASE_THICK, BASE_BORE_D / 2.0, circular_segments=48).translate(
            [0.0, y_pos, 0.8]
        )
        housing = housing - hole

    # 6. P1 前端水平撥輪開槽 (z = 2.5..LOWER_H, x = -48..+48, y <= Y_FRONT)
    slot = m3d.Manifold.cube([96.0, 100.0, LOWER_H - 2.5], center=False).translate(
        [-48.0, Y_FRONT - 100.0, 2.5]
    )
    housing = housing - slot

    return housing


def build_island() -> m3d.Manifold:
    island_h = WALL_HEIGHT - ISLAND_Z0
    outer_cs = stadium_cs(R_ISLAND, CENTER_DIST, segs=64)
    inner_cs = stadium_cs(R_ISLAND - 3.5, CENTER_DIST, segs=64)

    island_base = m3d.Manifold.extrude(outer_cs, 4.0).translate([0.0, 0.0, ISLAND_Z0])
    island_wall = m3d.Manifold.extrude(outer_cs - inner_cs, island_h - 4.0).translate(
        [0.0, 0.0, ISLAND_Z0 + 4.0]
    )
    island = island_base + island_wall

    # 底部三根定位軸柱 (向上融入島底 1.0 mm 確保單一實體)
    axle_h = ISLAND_Z0 + 1.0 - AXLE_Z0
    for y_pos in (Y_FRONT, 0.0, Y_REAR):
        axle = m3d.Manifold.cylinder(axle_h, AXLE_D / 2.0, circular_segments=48).translate(
            [0.0, y_pos, AXLE_Z0]
        )
        island = island + axle

    return island


def sample_racetrack_point(s: float, r_mid: float, center_dist: float) -> tuple[float, float]:
    """沿跑道中心線依弧長 s 取樣 (x, y)"""
    half_c = center_dist / 2.0
    arc_len = math.pi * r_mid
    seg1 = center_dist           # 右側直線: x=+r_mid, y: -half_c -> +half_c
    seg2 = seg1 + arc_len        # 後端半圓: y=+half_c, a: 0 -> pi
    seg3 = seg2 + center_dist    # 左側直線: x=-r_mid, y: +half_c -> -half_c
    total = seg3 + arc_len       # 前端半圓: y=-half_c, a: pi -> 2pi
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
    r_mid = R_ISLAND + W_TRACK / 2.0   # 49.0 mm
    total_len = 2.0 * CENTER_DIST + 2.0 * math.pi * r_mid
    # 偏移使其中一瓶落在前端中心 (0, -148.0) 與過渡區附近，真實考驗極限位置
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


def main():
    housing = build_housing()
    p4_front = make_spur_gear_manifold(Z_LARGE, MODULE, GEAR_THICK, GEAR_BORE_D, backlash_angle=0.04).translate(
        [0.0, Y_FRONT, GEAR_Z0]
    )
    p4_rear = make_spur_gear_manifold(Z_LARGE, MODULE, GEAR_THICK, GEAR_BORE_D, backlash_angle=0.04).translate(
        [0.0, Y_REAR, GEAR_Z0]
    )
    p5_idler = make_spur_gear_manifold(Z_IDLER, MODULE, IDLER_THICK, GEAR_BORE_D, backlash_angle=0.04).translate(
        [0.0, 0.0, GEAR_Z0]
    )
    island = build_island()

    # === 幾何與真實使用情境驗證 ===
    h_bbox = housing.bounding_box()
    p4f_bbox = p4_front.bounding_box()
    dial_protrusion_mm = round(h_bbox[1] - p4f_bbox[1], 3)  # outer_min_y - gear_min_y

    intersections = {
        "p4_front_vs_p5_idler": float((p4_front ^ p5_idler).volume()),
        "p4_rear_vs_p5_idler": float((p4_rear ^ p5_idler).volume()),
        "p4_front_vs_p4_rear": float((p4_front ^ p4_rear).volume()),
        "housing_vs_p4_front": float((housing ^ p4_front).volume()),
        "housing_vs_p4_rear": float((housing ^ p4_rear).volume()),
        "housing_vs_p5_idler": float((housing ^ p5_idler).volume()),
        "island_vs_p4_front": float((island ^ p4_front).volume()),
        "island_vs_p4_rear": float((island ^ p4_rear).volume()),
        "island_vs_p5_idler": float((island ^ p5_idler).volume()),
        "island_vs_housing": float((island ^ housing).volume()),
    }

    assert dial_protrusion_mm >= 5.0, f"前端撥輪突出量不足: {dial_protrusion_mm} mm"
    for name, vol in intersections.items():
        assert vol < 1e-3, f"幾何干涉失敗 {name}: vol={vol}"

    bottles_with_pos = build_bottles()
    bottle_intersections = []
    for idx, (pos, b) in enumerate(bottles_with_pos):
        v_h = float((b ^ housing).volume())
        v_i = float((b ^ island).volume())
        v_g = float((b ^ p4_front).volume()) + float((b ^ p4_rear).volume())
        assert v_h < 1e-3 and v_i < 1e-3 and v_g < 1e-3, (
            f"瓶子 #{idx} {pos} 發生干涉: housing={v_h}, island={v_i}, gear={v_g}"
        )
        bottle_intersections.append({"index": idx, "xy": pos, "collision_vol": round(v_h + v_i + v_g, 6)})

    # 檢查相鄰瓶身中心距 > BOTTLE_D
    min_bottle_spacing = min(
        math.hypot(
            bottles_with_pos[i][0][0] - bottles_with_pos[(i + 1) % BOTTLE_COUNT][0][0],
            bottles_with_pos[i][0][1] - bottles_with_pos[(i + 1) % BOTTLE_COUNT][0][1],
        )
        for i in range(BOTTLE_COUNT)
    )
    assert min_bottle_spacing > BOTTLE_D, f"相鄰瓶身碰撞: min_spacing={min_bottle_spacing}"

    # === 輸出 model.stl ===
    full_asm = m3d.Manifold.compose([housing, p4_front, p4_rear, p5_idler, island])
    stl_mesh = manifold_to_trimesh(full_asm)
    stl_path = EXPORT_DIR / "model.stl"
    stl_mesh.export(str(stl_path))

    # === 輸出彩色 model.glb (Y-up 公尺單位) ===
    part_specs = [
        ("housing", housing, [70, 82, 96, 255]),
        ("p4_front", p4_front, [235, 145, 50, 255]),
        ("p4_rear", p4_rear, [235, 145, 50, 255]),
        ("p5_idler", p5_idler, [215, 75, 65, 255]),
        ("p6_island", island, [95, 165, 130, 255]),
    ]
    scene = trimesh.Scene()
    rot = trimesh.transformations.rotation_matrix(-math.pi / 2.0, [1, 0, 0])
    for name, m_part, rgba in part_specs:
        tm = manifold_to_trimesh(m_part)
        tm.visual.face_colors = np.tile(rgba, (len(tm.faces), 1))
        tm.apply_scale(0.001)
        tm.apply_transform(rot)
        scene.add_geometry(tm, node_name=name, geom_name=name)
    glb_path = EXPORT_DIR / "model.glb"
    scene.export(str(glb_path))

    # === 輸出真實使用情境 usage_sim.stl ===
    usage_asm = m3d.Manifold.compose(
        [housing, p4_front, p4_rear, p5_idler, island] + [b for _, b in bottles_with_pos]
    )
    usage_mesh = manifold_to_trimesh(usage_asm)
    usage_path = EXPORT_DIR / "usage_sim.stl"
    usage_mesh.export(str(usage_path))

    bounds = stl_mesh.bounds
    dims = (bounds[1] - bounds[0]).tolist()

    build_info = {
        "revision": "v2",
        "verified": True,
        "watertight": bool(stl_mesh.is_watertight),
        "dimensions_mm": {
            "x": round(dims[0], 2),
            "y": round(dims[1], 2),
            "z": round(dims[2], 2),
        },
        "parameters": {
            "module_mm": MODULE,
            "z_large": Z_LARGE,
            "z_idler": Z_IDLER,
            "center_distance_mm": CENTER_DIST,
            "track_width_mm": W_TRACK,
            "island_radius_mm": R_ISLAND,
            "housing_height_mm": WALL_HEIGHT,
            "transition_deck_z_mm": DECK_Z,
            "gear_top_z_mm": GEAR_Z0 + GEAR_THICK,
            "front_slot_width_mm": 96.0,
            "front_slot_height_mm": LOWER_H - 2.5,
        },
        "usage_verification": {
            "dial_protrusion_mm": dial_protrusion_mm,
            "part_intersections_mm3": {k: round(v, 6) for k, v in intersections.items()},
            "bottle_count": BOTTLE_COUNT,
            "bottle_diameter_mm": BOTTLE_D,
            "bottle_height_mm": BOTTLE_H,
            "min_bottle_spacing_mm": round(min_bottle_spacing, 2),
            "all_bottles_collision_free": True,
            "bottle_positions_xy": bottle_intersections,
        },
    }
    (EXPORT_DIR / "build.json").write_text(json.dumps(build_info, indent=2, ensure_ascii=False))
    print("BUILD_V2_OK", json.dumps({
        "watertight": build_info["watertight"],
        "dimensions_mm": build_info["dimensions_mm"],
        "dial_protrusion_mm": dial_protrusion_mm,
        "min_bottle_spacing_mm": round(min_bottle_spacing, 2),
    }, ensure_ascii=False))


if __name__ == "__main__":
    main()
