import json
import math
from pathlib import Path
import manifold3d as m3d
import numpy as np
import trimesh

PROJECT_DIR = Path(__file__).resolve().parents[2]
EXPORT_DIR = PROJECT_DIR / "Exports" / "v4"
CONCEPTS_DIR = EXPORT_DIR / "concepts"
EXPORT_DIR.mkdir(parents=True, exist_ok=True)
CONCEPTS_DIR.mkdir(parents=True, exist_ok=True)


def stadium_cs(r: float, center_dist: float, segs: int = 48) -> m3d.CrossSection:
    half_c = center_dist / 2.0
    pts = []
    for i in range(segs + 1):
        a = math.pi * i / segs
        pts.append((r * math.cos(a), half_c + r * math.sin(a)))
    for i in range(segs + 1):
        a = math.pi + math.pi * i / segs
        pts.append((r * math.cos(a), -half_c + r * math.sin(a)))
    return m3d.CrossSection([pts])


def make_spur_gear(
    teeth: int, module: float, thickness: float, bore_d: float, backlash: float = 0.04
) -> m3d.Manifold:
    pitch_r = (module * teeth) / 2.0
    tip_r = pitch_r + module
    root_r = pitch_r - 1.25 * module
    step = 2.0 * math.pi / teeth
    half_root = step * (0.27 - backlash)
    half_tip = step * (0.14 - backlash * 0.6)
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


def make_bevel_gear_approx(
    teeth: int, r_outer: float, height: float, bore_d: float
) -> m3d.Manifold:
    """建立 45° 錐形齒輪近似體 (底部較寬、頂部收窄並帶直向輻射齒槽)"""
    base = m3d.Manifold.cylinder(height, r_outer, r_outer * 0.65, circular_segments=teeth * 2)
    bore = m3d.Manifold.cylinder(height + 2.0, bore_d / 2.0, circular_segments=32).translate(
        [0.0, 0.0, -1.0]
    )
    gear = base - bore
    # 沿圓周均勻切出齒槽形成傘齒輪外觀
    tooth_w = (2.0 * math.pi * r_outer) / (teeth * 2.2)
    for i in range(teeth):
        ang_deg = (360.0 / teeth) * i
        slot = (
            m3d.Manifold.cube([tooth_w, r_outer * 0.6, height + 2.0], center=True)
            .translate([0.0, r_outer * 0.78, height * 0.55])
            .rotate([0.0, 0.0, ang_deg])
        )
        gear = gear - slot
    return gear


def manifold_to_trimesh(m: m3d.Manifold) -> trimesh.Trimesh:
    mesh = m.to_mesh()
    verts = np.asarray(mesh.vert_properties[:, :3], dtype=np.float64)
    faces = np.asarray(mesh.tri_verts, dtype=np.int64)
    return trimesh.Trimesh(vertices=verts, faces=faces, process=False)


def sample_racetrack_pose(s: float, r_mid: float, center_dist: float) -> tuple[float, float, float]:
    """回傳沿跑道中心線的 (x, y, tangent_angle_deg)"""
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


def export_concept(name: str, colored_parts: list[tuple[str, m3d.Manifold, list[int]]]) -> tuple[dict, list[tuple[str, m3d.Manifold, list[int]]]]:
    asm = m3d.Manifold.compose([m for _, m, _ in colored_parts])
    stl_mesh = manifold_to_trimesh(asm)
    assert stl_mesh.is_watertight, f"{name} 非水密!"
    stl_path = CONCEPTS_DIR / f"{name}.stl"
    stl_mesh.export(str(stl_path))

    scene = trimesh.Scene()
    rot = trimesh.transformations.rotation_matrix(-math.pi / 2.0, [1, 0, 0])
    for pname, m_part, rgba in colored_parts:
        tm = manifold_to_trimesh(m_part)
        tm.visual.face_colors = np.tile(rgba, (len(tm.faces), 1))
        tm.apply_scale(0.001)
        tm.apply_transform(rot)
        scene.add_geometry(tm, node_name=pname, geom_name=pname)
    glb_path = CONCEPTS_DIR / f"{name}.glb"
    scene.export(str(glb_path))

    bounds = stl_mesh.bounds
    dims = (bounds[1] - bounds[0]).tolist()
    info = {
        "name": name,
        "watertight": True,
        "dimensions_mm": {"x": round(dims[0], 2), "y": round(dims[1], 2), "z": round(dims[2], 2)},
        "stl": f"Exports/v4/concepts/{name}.stl",
        "glb": f"Exports/v4/concepts/{name}.glb",
    }
    return info, colored_parts


# =====================================================================
# C1: 迴轉壽司履帶載盤 (168 x 356 x 38 mm 基準，外加展示異型瓶)
# =====================================================================
def build_c1() -> list[tuple[str, m3d.Manifold, list[int]]]:
    cd = 180.0
    r_mid = 48.0
    base_out = stadium_cs(78.0, cd)
    base_in = stadium_cs(20.0, cd)
    # 開放式導軌底座 (z = 0..13) + 導軌槽 (z = 6..14)
    base = m3d.Manifold.extrude(base_out - base_in, 13.0)
    track_groove = m3d.Manifold.extrude(
        stadium_cs(r_mid + 8.0, cd) - stadium_cs(r_mid - 8.0, cd), 8.0
    ).translate([0.0, 0.0, 6.0])
    base = base - track_groove

    # 前後鏈輪軸座 (z = 0..13)
    for y_pos in (-cd / 2.0, cd / 2.0):
        hub = m3d.Manifold.cylinder(13.0, 6.0, circular_segments=32).translate([0.0, y_pos, 0.0])
        base = base + hub

    # 雙大鏈輪 (16 齒, m=4.5, D=72)
    sp_front = make_spur_gear(16, 4.5, 6.0, 12.6).translate([0.0, -cd / 2.0, 4.0])
    sp_rear = make_spur_gear(16, 4.5, 6.0, 12.6).translate([0.0, cd / 2.0, 4.0])

    # 12 節迴轉壽司載盤 + 鉸鏈連桿
    n_trays = 12
    total_len = 2.0 * cd + 2.0 * math.pi * r_mid
    tray_list = []
    bottle_parts = []

    tray_disk = m3d.Manifold.cylinder(3.5, 25.0, circular_segments=36)
    tray_rim = (
        m3d.Manifold.cylinder(6.0, 25.0, circular_segments=36)
        - m3d.Manifold.cylinder(7.0, 22.5, circular_segments=36).translate([0.0, 0.0, -0.5])
    ).translate([0.0, 0.0, 3.3])
    tray_pin = m3d.Manifold.cylinder(7.0, 4.5, circular_segments=20).translate([0.0, 0.0, -6.5])
    link_ear = m3d.Manifold.cube([6.0, 27.0, 3.0], center=True).translate([0.0, 0.0, 1.8])
    single_tray = tray_disk + tray_rim + tray_pin + link_ear

    for k in range(n_trays):
        s = k * (total_len / n_trays)
        x, y, ang = sample_racetrack_pose(s, r_mid, cd)
        t = single_tray.rotate([0.0, 0.0, ang - 90.0]).translate([x, y, 14.5])
        tray_list.append(t)

        # 放 3 種異型瓶展現「少瓶可轉＋方圓混放」
        if k == 0:  # 最前端：圓瓶 Ø42 x 92
            b = m3d.Manifold.cylinder(92.0, 21.0, circular_segments=32).translate([x, y, 18.2])
            bottle_parts.append(("c1_bottle_round", b, [165, 115, 70, 255]))
        elif k == 2:  # 右側：方瓶 36 x 36 x 82
            b = m3d.Manifold.cube([36.0, 36.0, 82.0], center=False).translate([x - 18.0, y - 18.0, 18.2])
            bottle_parts.append(("c1_bottle_square", b, [185, 88, 62, 255]))
        elif k == 9:  # 左前：矮罐 Ø42 x 52
            b = m3d.Manifold.cylinder(52.0, 21.0, circular_segments=32).translate([x, y, 18.2])
            bottle_parts.append(("c1_bottle_short", b, [112, 138, 86, 255]))

    trays_all = m3d.Manifold.compose(tray_list)
    parts = [
        ("c1_base", base, [68, 82, 98, 255]),
        ("c1_sprocket_f", sp_front, [235, 145, 50, 255]),
        ("c1_sprocket_r", sp_rear, [235, 145, 50, 255]),
        ("c1_trays", trays_all, [225, 232, 235, 255]),
    ] + bottle_parts
    return parts


# =====================================================================
# C2: 前置音響大旋鈕 + 90° 傘齒輪省力驅動
# =====================================================================
def build_c2() -> list[tuple[str, m3d.Manifold, list[int]]]:
    cd = 198.0
    yf, yr = -99.0, 99.0
    # 跑道外殼 (全包覆高 40 mm，前面保留驅動開口)
    outer_2d = (
        stadium_cs(87.5, cd)
        + m3d.CrossSection.square([175.0, 87.5], center=False).translate([-87.5, yr])
    ) ^ m3d.CrossSection.square([300.0, 500.0], center=False).translate([-150.0, yf - 78.5])
    housing = m3d.Manifold.extrude(outer_2d, 40.0)
    housing = housing - m3d.Manifold.extrude(stadium_cs(75.0, cd), 40.0).translate([0.0, 0.0, 11.2])
    for yp in (yf, yr):
        housing = housing - m3d.Manifold.cylinder(11.0, 85.0, circular_segments=72).translate([0.0, yp, 3.0])
    housing = housing - m3d.Manifold.cylinder(11.0, 22.0, circular_segments=48).translate([0.0, 0.0, 3.0])
    # 前開口讓驅動小齒輪嚙合前大齒輪
    housing = housing - m3d.Manifold.cube([54.0, 60.0, 11.5], center=False).translate([-27.0, yf - 90.0, 2.5])

    # 前伸開放式傘齒輪箱支架 (y = -238..-177.5, x = -34..+34)
    bracket = m3d.Manifold.cube([68.0, 64.0, 5.0], center=False).translate([-34.0, -238.0, 0.0])
    # 左/右/前低矮導承座
    for sx in (-29.0, 29.0):
        wall = m3d.Manifold.cube([6.0, 62.0, 26.0], center=False).translate([sx - 3.0, -238.0, 4.5])
        bracket = bracket + wall
    front_bearing = (
        m3d.Manifold.cube([68.0, 8.0, 34.0], center=False).translate([-34.0, -238.0, 4.5])
        - m3d.Manifold.cylinder(16.0, 5.6, circular_segments=32)
        .rotate([-90.0, 0.0, 0.0])
        .translate([0.0, -242.0, 24.0])
    )
    bracket = bracket + front_bearing
    # 垂直大傘齒輪軸柱 (位於 y = -198.0, 距離前輪心 -99.0 正好 99.0 = 81+18)
    vert_post = m3d.Manifold.cylinder(14.0, 4.5, circular_segments=24).translate([0.0, -198.0, 3.0])
    housing = housing + bracket + vert_post

    # 內部雙大齒輪 & 小惰輪
    p4_f = make_spur_gear(54, 3.0, 8.0, 10.6).translate([0.0, yf, 3.5])
    p4_r = make_spur_gear(54, 3.0, 8.0, 10.6).translate([0.0, yr, 3.5])
    p5 = make_spur_gear(12, 3.0, 7.0, 10.6).translate([0.0, 0.0, 3.5])

    # 驅動組：同軸小正齒輪 (12 齒, y=-198, z=3.5..11.5) + 水平大傘齒輪 (z=12..20)
    pinion = make_spur_gear(12, 3.0, 8.0, 9.6).translate([0.0, -198.0, 3.5])
    bevel_h = make_bevel_gear_approx(20, 24.0, 8.0, 9.6).translate([0.0, -198.0, 12.2])
    driven_gear = pinion + bevel_h

    # 垂直小傘齒輪 (y = -220, z = 24, 繞 X 軸旋轉 +90° 使錐尖朝 +Y)
    bevel_v = (
        make_bevel_gear_approx(12, 13.0, 7.5, 9.6)
        .rotate([-90.0, 0.0, 0.0])
        .translate([0.0, -221.0, 24.0])
    )
    # 水平傳動軸 + 最前端 Ø46 x 22 mm 滾花大旋鈕 (y = -264..-242)
    shaft = (
        m3d.Manifold.cylinder(42.0, 4.6, circular_segments=28)
        .rotate([-90.0, 0.0, 0.0])
        .translate([0.0, -252.0, 24.0])
    )
    knob_base = m3d.Manifold.cylinder(22.0, 23.0, circular_segments=48)
    for k in range(24):
        ang = (360.0 / 24) * k
        rib = (
            m3d.Manifold.cylinder(20.0, 1.4, circular_segments=10)
            .translate([23.0, 0.0, 1.0])
            .rotate([0.0, 0.0, ang])
        )
        knob_base = knob_base + rib
    knob = knob_base.rotate([-90.0, 0.0, 0.0]).translate([0.0, -264.0, 24.0]) + shaft

    # 中央島
    island = m3d.Manifold.extrude(stadium_cs(23.0, cd), 4.0).translate([0.0, 0.0, 12.2])
    island = island + m3d.Manifold.extrude(
        stadium_cs(23.0, cd) - stadium_cs(19.5, cd), 23.8
    ).translate([0.0, 0.0, 16.2])

    return [
        ("c2_housing", housing, [68, 76, 86, 255]),
        ("c2_p4_front", p4_f, [235, 145, 50, 255]),
        ("c2_p4_rear", p4_r, [235, 145, 50, 255]),
        ("c2_p5_idler", p5, [215, 75, 65, 255]),
        ("c2_bevel_driven", driven_gear, [215, 75, 65, 255]),
        ("c2_bevel_driver", bevel_v, [215, 75, 65, 255]),
        ("c2_knob", knob, [212, 168, 78, 255]),
        ("c2_island", island, [95, 165, 130, 255]),
    ]


# =====================================================================
# C3: 前低後高標籤視窗 + 高架階梯中央島
# =====================================================================
def build_c3() -> list[tuple[str, m3d.Manifold, list[int]]]:
    cd = 198.0
    yf, yr = -99.0, 99.0
    outer_2d = (
        stadium_cs(87.5, cd)
        + m3d.CrossSection.square([175.0, 87.5], center=False).translate([-87.5, yr])
    ) ^ m3d.CrossSection.square([300.0, 500.0], center=False).translate([-150.0, yf - 78.5])
    # 先建立 52 mm 高牆，再用斜平面切割出「前 16 mm -> 後 48 mm」斜坡
    housing = m3d.Manifold.extrude(outer_2d, 52.0)
    slope_deg = math.degrees(math.atan2(48.0 - 16.0, 364.0))
    slope_cutter = (
        m3d.Manifold.cube([260.0, 460.0, 80.0], center=False)
        .translate([-130.0, -20.0, 0.0])
        .rotate([slope_deg, 0.0, 0.0])
        .translate([0.0, -177.5, 16.0])
    )
    housing = housing - slope_cutter
    housing = housing - m3d.Manifold.extrude(stadium_cs(75.0, cd), 60.0).translate([0.0, 0.0, 11.2])
    for yp in (yf, yr):
        housing = housing - m3d.Manifold.cylinder(10.5, 85.0, circular_segments=72).translate([0.0, yp, 3.0])
    housing = housing - m3d.Manifold.cylinder(10.5, 22.0, circular_segments=48).translate([0.0, 0.0, 3.0])
    # 前端撥輪開槽
    housing = housing - m3d.Manifold.cube([96.0, 100.0, 11.0], center=False).translate([-48.0, yf - 100.0, 2.5])

    p4_f = make_spur_gear(54, 3.0, 8.0, 10.6).translate([0.0, yf, 3.5])
    p4_r = make_spur_gear(54, 3.0, 8.0, 10.6).translate([0.0, yr, 3.5])
    p5 = make_spur_gear(12, 3.0, 7.0, 10.6).translate([0.0, 0.0, 3.5])

    # 高架階梯中央島 (高至 z = 68 mm，頂面 3 個 Ø40 淺沉孔座)
    island = m3d.Manifold.extrude(stadium_cs(23.0, cd), 55.8).translate([0.0, 0.0, 12.2])
    for y_seat in (-65.0, 0.0, 65.0):
        seat = m3d.Manifold.cylinder(5.0, 19.5, circular_segments=36).translate([0.0, y_seat, 64.0])
        island = island - seat
    for yp in (yf, 0.0, yr):
        island = island + m3d.Manifold.cylinder(12.2, 5.0, circular_segments=24).translate([0.0, yp, 1.0])

    # 頂部擺放 2 個示範矮香料罐 (Ø36 x 42 mm)
    jar1 = m3d.Manifold.cylinder(42.0, 18.0, circular_segments=32).translate([0.0, -65.0, 64.3])
    jar2 = m3d.Manifold.cylinder(42.0, 18.0, circular_segments=32).translate([0.0, 65.0, 64.3])

    return [
        ("c3_housing", housing, [72, 105, 138, 255]),
        ("c3_p4_front", p4_f, [235, 145, 50, 255]),
        ("c3_p4_rear", p4_r, [235, 145, 50, 255]),
        ("c3_p5_idler", p5, [215, 75, 65, 255]),
        ("c3_tiered_island", island, [210, 178, 115, 255]),
        ("c3_top_jar1", jar1, [120, 185, 155, 255]),
        ("c3_top_jar2", jar2, [120, 185, 155, 255]),
    ]


# =====================================================================
# C4: 立式摩天輪香料機 (窄縫高櫃專用，寬僅 98 mm)
# =====================================================================
def build_c4() -> list[tuple[str, m3d.Manifold, list[int]]]:
    cz = 142.0  # 主輪軸高度
    r_wheel_out = 108.0
    r_wheel_in = 84.0
    r_pivot = 86.0

    # 1. 窄版底座 (98 x 240 x 12) + 左右 A 字型支撐立板
    base = m3d.Manifold.cube([98.0, 240.0, 12.0], center=False).translate([-49.0, -120.0, 0.0])
    # A 字立板 2D 輪廓 (YZ 平面後繞 Y/X 擠出)
    a_pts = [(-80.0, 11.0), (-55.0, 11.0), (-12.0, cz + 14.0), (12.0, cz + 14.0), (55.0, 11.0), (80.0, 11.0), (50.0, 11.0), (0.0, cz - 14.0), (-50.0, 11.0)]
    # 用兩根斜柱 + 頂軸座建構乾淨 A 字立板
    for sx in (-45.0, 45.0):
        leg_f = (
            m3d.Manifold.cube([8.0, 18.0, 142.0], center=True)
            .rotate([-26.0, 0.0, 0.0])
            .translate([sx, -35.0, 76.0])
        )
        leg_r = (
            m3d.Manifold.cube([8.0, 18.0, 142.0], center=True)
            .rotate([26.0, 0.0, 0.0])
            .translate([sx, 35.0, 76.0])
        )
        hub = (
            m3d.Manifold.cylinder(10.0, 16.0, circular_segments=32)
            .rotate([0.0, 90.0, 0.0])
            .translate([sx - 5.0, 0.0, cz])
        )
        base = base + leg_f + leg_r + hub

    # 中心固定橫軸 (繞 X 軸)
    center_axle = (
        m3d.Manifold.cylinder(94.0, 6.0, circular_segments=28)
        .rotate([0.0, 90.0, 0.0])
        .translate([-47.0, 0.0, cz])
    )
    base = base + center_axle

    # 2. 垂直雙主轉盤 (含 6 條輻條與外圈齒環)
    rim_ring = m3d.CrossSection.circle(r_wheel_out, 64) - m3d.CrossSection.circle(r_wheel_in, 64)
    hub_ring = m3d.CrossSection.circle(20.0, 36) - m3d.CrossSection.circle(6.8, 28)
    spokes_2d = m3d.CrossSection()
    for k in range(6):
        ang = 60.0 * k
        sp = m3d.CrossSection.square([r_wheel_in * 2.0 + 4.0, 8.0], center=True).rotate(ang)
        spokes_2d = spokes_2d + sp
    wheel_plate_2d = rim_ring + hub_ring + (spokes_2d ^ m3d.CrossSection.circle(r_wheel_in + 2.0, 64))
    wheel_plate_2d = wheel_plate_2d - m3d.CrossSection.circle(6.8, 28)

    w_left = m3d.Manifold.extrude(wheel_plate_2d, 5.0).rotate([0.0, 90.0, 0.0]).translate([-37.0, 0.0, cz])
    w_right = m3d.Manifold.extrude(wheel_plate_2d, 5.0).rotate([0.0, 90.0, 0.0]).translate([32.0, 0.0, cz])
    # 右側外圈加上齒環 (72 齒, m=3.1) 供前置小齒輪驅動
    outer_gear = (
        make_spur_gear(72, 3.1, 6.0, r_wheel_in * 2.0)
        .rotate([0.0, 90.0, 0.0])
        .translate([31.5, 0.0, cz])
    )
    main_wheel = w_left + w_right + outer_gear

    # 3. 6 個重力水平吊籃 + 模擬香料瓶 (放在 30°, 90°, 150°, 210°, 270°, 330° 避開輻條)
    # 單個吊籃構造 (局部座標：樞軸在 z=0，籃底在 z=-34)
    b_disk = m3d.Manifold.cylinder(4.0, 26.0, circular_segments=32).translate([0.0, 0.0, -34.0])
    b_wall = (
        m3d.Manifold.cylinder(22.0, 26.0, circular_segments=32)
        - m3d.Manifold.cylinder(24.0, 23.5, circular_segments=32).translate([0.0, 0.0, -0.5])
    ).translate([0.0, 0.0, -30.5])
    hang_l = m3d.Manifold.cube([3.5, 8.0, 34.0], center=False).translate([-29.0, -4.0, -31.0])
    hang_r = m3d.Manifold.cube([3.5, 8.0, 34.0], center=False).translate([25.5, -4.0, -31.0])
    pin_l = (
        m3d.Manifold.cylinder(6.0, 3.0, circular_segments=16)
        .rotate([0.0, 90.0, 0.0])
        .translate([-31.0, 0.0, 0.0])
    )
    pin_r = (
        m3d.Manifold.cylinder(6.0, 3.0, circular_segments=16)
        .rotate([0.0, 90.0, 0.0])
        .translate([25.0, 0.0, 0.0])
    )
    single_basket = b_disk + b_wall + hang_l + hang_r + pin_l + pin_r
    single_bottle = m3d.Manifold.cylinder(68.0, 21.5, circular_segments=28).translate([0.0, 0.0, -29.8])

    baskets = []
    bottles = []
    for k in range(6):
        a = math.radians(30.0 + 60.0 * k)
        py = r_pivot * math.cos(a)
        pz = cz + r_pivot * math.sin(a)
        baskets.append(single_basket.translate([0.0, py, pz]))
        bottles.append(single_bottle.translate([0.0, py, pz]))

    # 4. 前置省力驅動小齒輪 (14 齒, m=3.1 -> R=21.7, 中心距 111.6+21.7=133.3) + 側置手轉旋鈕
    # 置於前方斜下 (y = -115, z = 75) 與外圈齒環嚙合
    dy_p = -114.0
    dz_p = 74.0  # dist = hypot(114, 142-74) = hypot(114, 68) = 132.7 mm
    drive_pinion = (
        make_spur_gear(14, 3.1, 7.0, 8.0)
        .rotate([0.0, 90.0, 0.0])
        .translate([31.0, dy_p, dz_p])
    )
    drive_shaft = (
        m3d.Manifold.cylinder(30.0, 3.8, circular_segments=20)
        .rotate([0.0, 90.0, 0.0])
        .translate([30.0, dy_p, dz_p])
    )
    drive_knob = (
        m3d.Manifold.cylinder(14.0, 18.0, circular_segments=32)
        .rotate([0.0, 90.0, 0.0])
        .translate([54.0, dy_p, dz_p])
    )
    # 底座前伸小立耳支撐驅動軸
    drive_stand = m3d.Manifold.cube([8.0, 20.0, dz_p + 6.0], center=False).translate([41.0, dy_p - 10.0, 10.0])
    base = base + drive_stand

    return [
        ("c4_frame", base, [58, 62, 70, 255]),
        ("c4_wheel", main_wheel, [235, 145, 50, 255]),
        ("c4_baskets", m3d.Manifold.compose(baskets), [105, 155, 205, 255]),
        ("c4_bottles", m3d.Manifold.compose(bottles), [232, 224, 205, 255]),
        ("c4_drive_knob", drive_pinion + drive_shaft + drive_knob, [215, 75, 65, 255]),
    ]


def main():
    builders = [
        ("C1_sushi_conveyor", build_c1, -360.0),
        ("C2_front_knob_bevel", build_c2, -120.0),
        ("C3_amphitheater_tiered", build_c3, 120.0),
        ("C4_vertical_ferris_wheel", build_c4, 350.0),
    ]

    concepts_report = []
    all_parts_stl = []
    scene_all = trimesh.Scene()
    rot = trimesh.transformations.rotation_matrix(-math.pi / 2.0, [1, 0, 0])

    for cname, fn, x_off in builders:
        parts = fn()
        info, _ = export_concept(cname, parts)
        concepts_report.append(info)
        for pname, m_part, rgba in parts:
            shifted = m_part.translate([x_off, 0.0, 0.0])
            all_parts_stl.append(shifted)
            tm = manifold_to_trimesh(shifted)
            tm.visual.face_colors = np.tile(rgba, (len(tm.faces), 1))
            tm.apply_scale(0.001)
            tm.apply_transform(rot)
            scene_all.add_geometry(tm, node_name=f"{cname}_{pname}", geom_name=f"{cname}_{pname}")

    asm_all = m3d.Manifold.compose(all_parts_stl)
    mesh_all = manifold_to_trimesh(asm_all)
    assert mesh_all.is_watertight, "v4 總覽模型非水密!"
    mesh_all.export(str(EXPORT_DIR / "model.stl"))
    scene_all.export(str(EXPORT_DIR / "model.glb"))

    bounds = mesh_all.bounds
    dims = (bounds[1] - bounds[0]).tolist()
    build_info = {
        "revision": "v4",
        "verified": True,
        "watertight": True,
        "dimensions_mm": {"x": round(dims[0], 2), "y": round(dims[1], 2), "z": round(dims[2], 2)},
        "concepts": concepts_report,
    }
    (EXPORT_DIR / "build.json").write_text(json.dumps(build_info, indent=2, ensure_ascii=False))
    print("BUILD_V4_OK", json.dumps(build_info, ensure_ascii=False))


if __name__ == "__main__":
    main()
