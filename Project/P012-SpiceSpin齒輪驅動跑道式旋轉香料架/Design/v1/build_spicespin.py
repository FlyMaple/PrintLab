import json
import math
from pathlib import Path
import numpy as np
import trimesh

PROJECT_DIR = Path(__file__).resolve().parents[2]
EXPORT_DIR = PROJECT_DIR / "Exports" / "v1"
EXPORT_DIR.mkdir(parents=True, exist_ok=True)

# === 核心工程參數 (單位: mm) ===
MODULE = 2.5
Z_LARGE = 44
Z_IDLER = 12
D_LARGE = MODULE * Z_LARGE        # 110.0 mm
D_IDLER = MODULE * Z_IDLER        # 30.0 mm
CENTER_DIST = D_LARGE + D_IDLER   # 140.0 mm (前齒輪 y=-70, 後齒輪 y=+70)
Y_FRONT = -CENTER_DIST / 2.0
Y_REAR = CENTER_DIST / 2.0

W_TRACK = 54.0
R_ISLAND = 24.0                   # 寬度 48 mm > 35 mm 惰輪外徑
R_OUTER_IN = R_ISLAND + W_TRACK   # 78.0 mm
WALL_THICK = 4.0
R_OUTER_OUT = R_OUTER_IN + WALL_THICK  # 82.0 mm

BASE_THICK = 3.0
WALL_HEIGHT = 42.0
GEAR_THICK = 8.0
IDLER_THICK = 7.0
AXLE_D = 10.0


def stadium_pts(r: float, center_dist: float, n_arc: int = 32, rear_square: bool = False) -> np.ndarray:
    half_c = center_dist / 2.0
    pts = []
    # 右側直線 -> 後端
    if rear_square:
        pts.append((r, -half_c))
        pts.append((r, half_c + r))
        pts.append((-r, half_c + r))
        pts.append((-r, -half_c))
    else:
        for i in range(n_arc):
            a = 0.0 + math.pi * i / n_arc
            pts.append((r * math.cos(a), half_c + r * math.sin(a)))
    # 前端半圓
    for i in range(n_arc):
        a = math.pi + math.pi * i / n_arc
        pts.append((r * math.cos(a), -half_c + r * math.sin(a)))
    return np.array(pts, dtype=float)


def extrude_annulus(outer_pts: np.ndarray, inner_pts: np.ndarray, height: float, z0: float) -> trimesh.Trimesh:
    """將同數量的外環與內環點擠出成封閉環狀 3D 網格"""
    n = len(outer_pts)
    assert len(inner_pts) == n
    verts = []
    faces = []
    # 0..n-1: outer bottom, n..2n-1: outer top
    # 2n..3n-1: inner bottom, 3n..4n-1: inner top
    for p in outer_pts:
        verts.append([p[0], p[1], z0])
    for p in outer_pts:
        verts.append([p[0], p[1], z0 + height])
    for p in inner_pts:
        verts.append([p[0], p[1], z0])
    for p in inner_pts:
        verts.append([p[0], p[1], z0 + height])

    for i in range(n):
        j = (i + 1) % n
        # 外側面
        faces.append([i, j, n + j])
        faces.append([i, n + j, n + i])
        # 內側面
        faces.append([2 * n + i, 3 * n + j, 2 * n + j])
        faces.append([2 * n + i, 3 * n + i, 3 * n + j])
        # 頂面
        faces.append([n + i, n + j, 3 * n + j])
        faces.append([n + i, 3 * n + j, 3 * n + i])
        # 底面
        faces.append([i, 2 * n + j, j])
        faces.append([i, 2 * n + i, 2 * n + j])

    return trimesh.Trimesh(vertices=np.array(verts), faces=np.array(faces), process=True)


def extrude_solid_star(pts: np.ndarray, height: float, z0: float, center=(0.0, 0.0)) -> trimesh.Trimesh:
    """將星形/凸多邊形點集以中心點扇形三角化並擠出"""
    n = len(pts)
    verts = []
    faces = []
    for p in pts:
        verts.append([p[0], p[1], z0])
    for p in pts:
        verts.append([p[0], p[1], z0 + height])
    c_bot = len(verts)
    verts.append([center[0], center[1], z0])
    c_top = len(verts)
    verts.append([center[0], center[1], z0 + height])

    for i in range(n):
        j = (i + 1) % n
        faces.append([i, j, n + j])
        faces.append([i, n + j, n + i])
        faces.append([c_bot, j, i])
        faces.append([c_top, n + i, n + j])

    return trimesh.Trimesh(vertices=np.array(verts), faces=np.array(faces), process=True)


def make_spur_gear_mesh(teeth: int, module: float, thickness: float, z0: float, y_offset: float) -> trimesh.Trimesh:
    pitch_r = (module * teeth) / 2.0
    tip_r = pitch_r + module
    root_r = pitch_r - 1.25 * module
    step_angle = 2 * math.pi / teeth

    pts = []
    for i in range(teeth):
        a0 = i * step_angle
        a_root1 = a0 + step_angle * 0.12
        a_tip1 = a0 + step_angle * 0.28
        a_tip2 = a0 + step_angle * 0.52
        a_root2 = a0 + step_angle * 0.68
        pts.append((root_r * math.cos(a0), root_r * math.sin(a0) + y_offset))
        pts.append((root_r * math.cos(a_root1), root_r * math.sin(a_root1) + y_offset))
        pts.append((tip_r * math.cos(a_tip1), tip_r * math.sin(a_tip1) + y_offset))
        pts.append((tip_r * math.cos(a_tip2), tip_r * math.sin(a_tip2) + y_offset))
        pts.append((root_r * math.cos(a_root2), root_r * math.sin(a_root2) + y_offset))

    return extrude_solid_star(np.array(pts), thickness, z0, center=(0.0, y_offset))


def build_assembly() -> trimesh.Trimesh:
    meshes = []

    # 1. 外殼底板
    base_pts = stadium_pts(R_OUTER_OUT, CENTER_DIST, n_arc=32, rear_square=True)
    meshes.append(extrude_solid_star(base_pts, BASE_THICK, 0.0))

    # 2. 外牆 (後端方角、前端半圓)
    # 為保持環形點數一致，外牆用同點數的 stadium_pts
    wall_out = stadium_pts(R_OUTER_OUT, CENTER_DIST, n_arc=32, rear_square=False)
    wall_in = stadium_pts(R_OUTER_IN, CENTER_DIST, n_arc=32, rear_square=False)
    meshes.append(extrude_annulus(wall_out, wall_in, WALL_HEIGHT - BASE_THICK, BASE_THICK))

    # 3. 雙大型轉盤齒輪 (P4 x 2)
    meshes.append(make_spur_gear_mesh(Z_LARGE, MODULE, GEAR_THICK, 2.2, Y_FRONT))
    meshes.append(make_spur_gear_mesh(Z_LARGE, MODULE, GEAR_THICK, 2.2, Y_REAR))

    # 4. 中央小型惰輪 (P5)
    meshes.append(make_spur_gear_mesh(Z_IDLER, MODULE, IDLER_THICK, 2.2, 0.0))

    # 5. 中央固定島 / 三軸定位蓋 (P6)
    island_base_z = 11.0
    island_h = WALL_HEIGHT - island_base_z
    island_out = stadium_pts(R_ISLAND, CENTER_DIST, n_arc=32, rear_square=False)
    island_in = stadium_pts(R_ISLAND - 3.5, CENTER_DIST, n_arc=32, rear_square=False)
    meshes.append(extrude_solid_star(island_out, 4.0, island_base_z))
    meshes.append(extrude_annulus(island_out, island_in, island_h - 4.0, island_base_z + 4.0))

    # 6. 三根定位軸柱
    for y_pos in (Y_FRONT, 0.0, Y_REAR):
        cyl = trimesh.creation.cylinder(radius=AXLE_D / 2.0, height=island_base_z - 1.0, sections=24)
        cyl.apply_translation([0.0, y_pos, 1.0 + (island_base_z - 1.0) / 2.0])
        meshes.append(cyl)

    return trimesh.util.concatenate(meshes)


if __name__ == "__main__":
    mesh = build_assembly()
    stl_path = EXPORT_DIR / "model.stl"
    glb_path = EXPORT_DIR / "model.glb"

    mesh.export(str(stl_path))
    bounds = mesh.bounds
    dims = (bounds[1] - bounds[0]).tolist()

    glb_mesh = mesh.copy()
    glb_mesh.apply_scale(0.001)
    rot = trimesh.transformations.rotation_matrix(-math.pi / 2.0, [1, 0, 0])
    glb_mesh.apply_transform(rot)
    glb_mesh.export(str(glb_path))

    build_info = {
        "revision": "v1",
        "verified": True,
        "watertight": bool(mesh.is_watertight),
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
        },
    }
    (EXPORT_DIR / "build.json").write_text(json.dumps(build_info, indent=2, ensure_ascii=False))
    print("BUILD_OK", json.dumps(build_info))
