import math
import sys
import time
from pathlib import Path

import manifold3d as m3d
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import trimesh

THIS_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(THIS_DIR))
import build_spicespin_v11 as b

PROJECT_DIR = THIS_DIR.parents[1]
EXPORT_DIR = PROJECT_DIR / "Exports" / "v11"
PREVIEW_DIR = PROJECT_DIR / "Preview" / "v11"
EXPORT_DIR.mkdir(parents=True, exist_ok=True)
PREVIEW_DIR.mkdir(parents=True, exist_ok=True)

FONT_PATH = "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc"

# 11 步組裝分色規範 (RGB)
STEP_SPECS = [
    (1, "P1a", "下底座托盤", 1, (75, 101, 132), "底層承載基座、撥輪開窗與側邊卡扣"),
    (2, "P8", "止推墊片", 2, (244, 185, 66), "置於前後輪下，降低底部摩擦"),
    (3, "P2 / P3", "前大撥輪 ＋ 後星形鏈輪", 2, (232, 106, 66), "單指撥輪驅動與雙 8 齒星輪同步傳動"),
    (4, "P6", "坐實通軸", 2, (142, 154, 175), "貫穿 P1a 底孔、P8 與前後鏈輪軸心"),
    (5, "P5b", "載盤方頭銷 ＋ 滾輪銷", 16, (42, 157, 143), "8 支方頭銷＋8 支滾輪銷，沿鏈輪齒槽定位"),
    (6, "P7", "雙層開槽連桿", 16, (116, 198, 157), "分上下兩層交錯扣入銷軸，構成閉合鏈條"),
    (7, "P1b", "上軌道斜切蓋板", 1, (119, 156, 171), "由上往下卡扣鎖合 P1a，夾出平滑軌道槽"),
    (8, "P4", "純平防塵內蓋板", 1, (123, 104, 166), "蓋覆中央齒輪鏈條區，防灰塵與異物掉入"),
    (9, "P6b", "通軸沉頭鎖帽", 2, (233, 196, 106), "旋入／壓入 P6 頂端，鎖固通軸與 P4 內蓋"),
    (10, "P5a", "兩階重力載盤", 8, (237, 231, 220), "套合 P5b 方頭銷，相容 Ø45 / 42 / 41 mm 瓶罐"),
    (11, "P5c", "載盤防拔脫鎖帽", 8, (214, 69, 80), "壓入方頭銷頂孔，拿取瓶罐絕不連帶拔起載盤"),
]
# P3 獨立暖磚紅供模型與圖例區分
P3_COLOR = (196, 69, 54)
P5B_ROLLER_COLOR = (82, 183, 136)


def load_font(size: int) -> ImageFont.FreeTypeFont:
    return ImageFont.truetype(FONT_PATH, size=size)


def extract_crease_edges(tm: trimesh.Trimesh, angle_deg: float = 24.0) -> np.ndarray:
    """萃取幾何轉折稜線 (Nx2x3 端點座標)，在渲染圖上凸顯倒角與圓角邊界"""
    adj = tm.face_adjacency
    angles = tm.face_adjacency_angles
    edges = tm.face_adjacency_edges
    mask = angles >= math.radians(angle_deg)
    sel_edges = edges[mask]
    if len(sel_edges) == 0:
        return np.zeros((0, 2, 3), dtype=np.float64)
    return tm.vertices[sel_edges]


def build_exploded_instances() -> tuple[list[dict], list[dict]]:
    """
    建立所有 59 個實例的網格與爆炸偏移清單。
    回傳 (instances, guide_anchors):
      instance: {name, step, color, tm, edges, offset_xyz, rot_deg_z}
    """
    p1a_m = b.build_p1a_lower_base()
    p1b_m = b.build_p1b_upper_track_deck()
    p2_m = b.build_p2_front_wheel().translate([0.0, b.Y_FRONT, 0.0])
    p3_m = b.build_p3_rear_sprocket().translate([0.0, b.Y_REAR, 0.0])
    p4_m = b.build_p4_flat_inner_cover()
    p5a_m = b.build_p5a_gravity_tray()
    p5b_tray_m = b.build_p5b_tray_pin()
    p5b_roller_m = b.build_p5b_roller_pin()
    p5c_m = b.build_p5c_tray_lock_cap()
    p6_m = b.build_p6_step_axle()
    p6b_m = b.build_p6b_axle_lock_cap()
    p7_m = b.build_p7_slotted_chain_link()
    p8_m = b.build_p8_thrust_washer()

    # 只計算 13 個基礎網格一次
    raw_meshes = {
        "P1a": p1a_m,
        "P1b": p1b_m,
        "P2": p2_m,
        "P3": p3_m,
        "P4": p4_m,
        "P5a": p5a_m,
        "P5b_tray": p5b_tray_m,
        "P5b_roller": p5b_roller_m,
        "P5c": p5c_m,
        "P6": p6_m,
        "P6b": p6b_m,
        "P7": p7_m,
        "P8": p8_m,
    }
    cache = {}
    for k, m in raw_meshes.items():
        tm = b.manifold_to_trimesh(m)
        cache[k] = (tm, extract_crease_edges(tm, 24.0))

    # 各組裝步驟 Z 軸爆炸高度 (mm)
    DZ = {
        "P1a": 0.0,
        "P8": 28.0,
        "P2": 48.0,
        "P3": 48.0,
        "P6": 74.0,
        "P5b": 104.0,
        "P7_even": 130.0,
        "P7_odd": 140.0,
        "P1b": 172.0,
        "P4": 216.0,
        "P6b": 244.0,
        "P5a": 276.0,
        "P5c": 312.0,
    }

    instances = []

    def add_inst(name: str, key: str, step: int, color: tuple[int, int, int], dx: float = 0.0, dy: float = 0.0, dz: float = 0.0, rot_z: float = 0.0):
        tm0, ed0 = cache[key]
        tm = tm0.copy()
        ed = ed0.copy()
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
        instances.append({"name": name, "key": key, "step": step, "color": color, "tm": tm, "edges": ed})

    # 固定件與核心軸系
    add_inst("P1a_lower_base", "P1a", 1, STEP_SPECS[0][4], dz=DZ["P1a"])
    add_inst("P8_washer_f", "P8", 2, STEP_SPECS[1][4], dy=b.Y_FRONT, dz=DZ["P8"])
    add_inst("P8_washer_r", "P8", 2, STEP_SPECS[1][4], dy=b.Y_REAR, dz=DZ["P8"])
    add_inst("P2_front_wheel", "P2", 3, STEP_SPECS[2][4], dz=DZ["P2"])
    add_inst("P3_rear_sprocket", "P3", 3, P3_COLOR, dz=DZ["P3"])
    add_inst("P6_axle_f", "P6", 4, STEP_SPECS[3][4], dy=b.Y_FRONT, dz=DZ["P6"])
    add_inst("P6_axle_r", "P6", 4, STEP_SPECS[3][4], dy=b.Y_REAR, dz=DZ["P6"])
    add_inst("P1b_upper_deck", "P1b", 7, STEP_SPECS[6][4], dz=DZ["P1b"])
    add_inst("P4_inner_cover", "P4", 8, STEP_SPECS[7][4], dz=DZ["P4"])
    add_inst("P6b_cap_f", "P6b", 9, STEP_SPECS[8][4], dy=b.Y_FRONT, dz=DZ["P6b"])
    add_inst("P6b_cap_r", "P6b", 9, STEP_SPECS[8][4], dy=b.Y_REAR, dz=DZ["P6b"])

    # 16 節跑道鏈條 + 8 載盤 + 8 鎖帽
    pts16, _ = b.solve_16_chain_positions(0.0)
    for k in range(16):
        x, y = pts16[k]
        if k % 2 == 0:
            add_inst(f"P5b_tray_{k}", "P5b_tray", 5, STEP_SPECS[4][4], dx=x, dy=y, dz=DZ["P5b"])
            add_inst(f"P5a_tray_{k}", "P5a", 10, STEP_SPECS[9][4], dx=x, dy=y, dz=b.TRAY_Z0 + DZ["P5a"])
            add_inst(f"P5c_cap_{k}", "P5c", 11, STEP_SPECS[10][4], dx=x, dy=y, dz=DZ["P5c"])
        else:
            add_inst(f"P5b_roller_{k}", "P5b_roller", 5, P5B_ROLLER_COLOR, dx=x, dy=y, dz=DZ["P5b"])

        x2, y2 = pts16[(k + 1) % 16]
        ang_deg = math.degrees(math.atan2(y2 - y, x2 - x))
        z_link = 12.40 + DZ["P7_even"] if (k % 2 == 0) else 13.15 + DZ["P7_odd"]
        add_inst(f"P7_link_{k}", "P7", 6, STEP_SPECS[5][4], dx=x, dy=y, dz=z_link, rot_z=ang_deg)

    # 標註錨點 (直接對齊真實元件中心，確保引線精準指向零件)
    mx01 = 0.5 * (pts16[0][0] + pts16[1][0])
    my01 = 0.5 * (pts16[0][1] + pts16[1][1])
    anchors = [
        {"step": 1, "pt": (70.5, 45.0, 10.0), "side": "right"},
        {"step": 2, "pt": (10.5, b.Y_REAR, 31.3), "side": "right"},
        {"step": 3, "pt": (-66.5, b.Y_FRONT, 53.0), "side": "left"},
        {"step": 4, "pt": (5.0, b.Y_REAR, 83.0), "side": "right"},
        {"step": 5, "pt": (pts16[2][0], pts16[2][1], 118.0), "side": "right"},
        {"step": 6, "pt": (mx01, my01, 143.0), "side": "right"},
        {"step": 7, "pt": (70.5, 45.0, 200.0), "side": "right"},
        {"step": 8, "pt": (32.9, 10.0, 231.2), "side": "right"},
        {"step": 9, "pt": (6.6, b.Y_REAR, 260.0), "side": "right"},
        {"step": 10, "pt": (pts16[2][0] + 22.0, pts16[2][1], 301.0), "side": "right"},
        {"step": 11, "pt": (pts16[4][0], pts16[4][1], 330.5), "side": "right"},
    ]
    return instances, anchors


def export_exploded_glb(instances: list[dict], out_path: Path) -> None:
    scene = trimesh.Scene()
    rot = trimesh.transformations.rotation_matrix(-math.pi / 2.0, [1, 0, 0])
    for inst in instances:
        tm = inst["tm"].copy()
        rgba = list(inst["color"]) + [255]
        tm.visual.face_colors = np.tile(rgba, (len(tm.faces), 1))
        tm.apply_scale(0.001)
        tm.apply_transform(rot)
        scene.add_geometry(tm, node_name=inst["name"], geom_name=inst["name"])
    scene.export(str(out_path))


def make_camera_basis(cam_dir: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """回傳相機 (right, up, forward_to_cam) 單位基底"""
    f = cam_dir / np.linalg.norm(cam_dir)
    world_up = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    r = np.cross(world_up, f)
    if np.linalg.norm(r) < 1e-6:
        r = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    else:
        r = r / np.linalg.norm(r)
    u = np.cross(f, r)
    u = u / np.linalg.norm(u)
    return r, u, f


def render_scene_ortho(
    instances: list[dict],
    cam_dir: np.ndarray,
    width: int,
    height: int,
    margin_frac: float = 0.08,
    bg_color: tuple[int, int, int] = (246, 248, 251),
) -> tuple[Image.Image, dict]:
    """向量化 NumPy 正交 Z-Buffer 軟渲染器（含面法線光照與深色轉折稜線）"""
    r_vec, u_vec, f_vec = make_camera_basis(cam_dir)
    R = np.stack([r_vec, u_vec, f_vec], axis=0)  # (3, 3): 投影後 (x_cam, y_cam, depth)

    # 先找出全部頂點邊界，決定一致正交比例尺
    all_pts = np.vstack([inst["tm"].vertices for inst in instances])
    proj_all = all_pts @ R.T
    min_xy = proj_all[:, :2].min(axis=0)
    max_xy = proj_all[:, :2].max(axis=0)
    span_x = max(float(max_xy[0] - min_xy[0]), 1e-3)
    span_y = max(float(max_xy[1] - min_xy[1]), 1e-3)
    cx = 0.5 * float(min_xy[0] + max_xy[0])
    cy = 0.5 * float(min_xy[1] + max_xy[1])

    usable_w = width * (1.0 - 2.0 * margin_frac)
    usable_h = height * (1.0 - 2.0 * margin_frac)
    scale = min(usable_w / span_x, usable_h / span_y)

    def world_to_px(pts3: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        p = pts3 @ R.T
        px = (p[:, 0] - cx) * scale + width * 0.5
        py = height * 0.5 - (p[:, 1] - cy) * scale
        pz = p[:, 2]
        return px, py, pz

    img_buf = np.full((height, width, 3), bg_color, dtype=np.uint8)
    z_buf = np.full((height, width), -1e18, dtype=np.float64)

    # 光源方向（相機座標系：主光偏右上、補光偏左下）
    l1 = np.array([0.45, 0.55, 0.70])
    l1 /= np.linalg.norm(l1)
    l2 = np.array([-0.55, -0.25, 0.45])
    l2 /= np.linalg.norm(l2)

    for inst in instances:
        tm = inst["tm"]
        base_col = np.array(inst["color"], dtype=np.float64)
        verts_cam = tm.vertices @ R.T
        tri_cam = verts_cam[tm.faces]  # (F, 3, 3)

        # 面法線 (相機座標) 與背面剔除
        e1 = tri_cam[:, 1, :] - tri_cam[:, 0, :]
        e2 = tri_cam[:, 2, :] - tri_cam[:, 0, :]
        normals = np.cross(e1, e2)
        nz = normals[:, 2]
        vis = nz > 1e-9
        if not vis.any():
            continue

        tri_v = tri_cam[vis]
        n_v = normals[vis]
        n_norm = np.linalg.norm(n_v, axis=1, keepdims=True)
        n_unit = n_v / np.maximum(n_norm, 1e-12)

        # 漫射＋環境光照
        d1 = np.clip(n_unit @ l1, 0.0, 1.0)
        d2 = np.clip(n_unit @ l2, 0.0, 1.0)
        shade = 0.42 + 0.48 * d1 + 0.16 * d2
        cols = np.clip(base_col[None, :] * shade[:, None], 0, 255).astype(np.uint8)

        # 轉為螢幕座標
        sx = (tri_v[:, :, 0] - cx) * scale + width * 0.5
        sy = height * 0.5 - (tri_v[:, :, 1] - cy) * scale
        sz = tri_v[:, :, 2]

        x0_all = np.maximum(np.floor(sx.min(axis=1)).astype(np.int32), 0)
        x1_all = np.minimum(np.ceil(sx.max(axis=1)).astype(np.int32), width - 1)
        y0_all = np.maximum(np.floor(sy.min(axis=1)).astype(np.int32), 0)
        y1_all = np.minimum(np.ceil(sy.max(axis=1)).astype(np.int32), height - 1)

        valid_bb = (x1_all >= x0_all) & (y1_all >= y0_all)
        idxs = np.nonzero(valid_bb)[0]

        for ti in idxs:
            ax, ay, az = sx[ti, 0], sy[ti, 0], sz[ti, 0]
            bx, by, bz = sx[ti, 1], sy[ti, 1], sz[ti, 1]
            cxp, cyp, cz = sx[ti, 2], sy[ti, 2], sz[ti, 2]
            denom = (by - cyp) * (ax - cxp) + (cxp - bx) * (ay - cyp)
            if abs(denom) < 1e-8:
                continue

            x0, x1 = int(x0_all[ti]), int(x1_all[ti])
            y0, y1 = int(y0_all[ti]), int(y1_all[ti])
            xs = np.arange(x0, x1 + 1, dtype=np.float64)[None, :] + 0.5
            ys = np.arange(y0, y1 + 1, dtype=np.float64)[:, None] + 0.5

            w0 = ((by - cyp) * (xs - cxp) + (cxp - bx) * (ys - cyp)) / denom
            w1 = ((cyp - ay) * (xs - cxp) + (ax - cxp) * (ys - cyp)) / denom
            w2 = 1.0 - w0 - w1

            inside = (w0 >= -1e-4) & (w1 >= -1e-4) & (w2 >= -1e-4)
            if not inside.any():
                continue

            z_pix = w0 * az + w1 * bz + w2 * cz
            sub_z = z_buf[y0 : y1 + 1, x0 : x1 + 1]
            upd = inside & (z_pix > sub_z)
            if upd.any():
                sub_z[upd] = z_pix[upd]
                img_buf[y0 : y1 + 1, x0 : x1 + 1][upd] = cols[ti]

    # 深度測試描繪轉折稜線，凸顯倒圓與倒角線條
    edge_col = np.array([34, 42, 54], dtype=np.uint8)
    for inst in instances:
        edges = inst["edges"]
        if len(edges) == 0:
            continue
        p0 = edges[:, 0, :]
        p1 = edges[:, 1, :]
        x0, y0, z0 = world_to_px(p0)
        x1, y1, z1 = world_to_px(p1)
        steps = np.maximum(np.abs(x1 - x0), np.abs(y1 - y0))
        # 每條線等距採樣點並對 Z-buffer 做可見性測試
        for ei in range(len(edges)):
            n_st = int(min(max(steps[ei], 2), 180))
            t = np.linspace(0.0, 1.0, n_st + 1)
            px = np.round(x0[ei] + (x1[ei] - x0[ei]) * t).astype(np.int32)
            py = np.round(y0[ei] + (y1[ei] - y0[ei]) * t).astype(np.int32)
            pz = z0[ei] + (z1[ei] - z0[ei]) * t
            in_b = (px >= 0) & (px < width) & (py >= 0) & (py < height)
            if not in_b.any():
                continue
            px, py, pz = px[in_b], py[in_b], pz[in_b]
            vis_e = pz >= (z_buf[py, px] - 0.55)
            if vis_e.any():
                img_buf[py[vis_e], px[vis_e]] = edge_col

    cam_info = {"world_to_px": world_to_px, "scale": scale}
    return Image.fromarray(img_buf), cam_info


def draw_dashed_line(draw: ImageDraw.ImageDraw, p0: tuple[float, float], p1: tuple[float, float], color: tuple[int, int, int], width: int = 2, dash: float = 10.0, gap: float = 7.0) -> None:
    x0, y0 = p0
    x1, y1 = p1
    dist = math.hypot(x1 - x0, y1 - y0)
    if dist < 1e-3:
        return
    dx, dy = (x1 - x0) / dist, (y1 - y0) / dist
    cur = 0.0
    while cur < dist:
        nxt = min(cur + dash, dist)
        draw.line(
            [(x0 + dx * cur, y0 + dy * cur), (x0 + dx * nxt, y0 + dy * nxt)],
            fill=color,
            width=width,
        )
        cur += dash + gap


def compose_main_poster(instances: list[dict], anchors: list[dict], out_path: Path) -> None:
    """產出 2000x1400 主分色爆炸圖 + 組裝步驟圖例"""
    W, H = 2000, 1400
    VIEW_W = 1280
    cam_dir = np.array([0.62, -0.68, 0.39], dtype=np.float64)
    view_img, cam = render_scene_ortho(instances, cam_dir, VIEW_W, H, margin_frac=0.09)

    canvas = Image.new("RGB", (W, H), (246, 248, 251))
    canvas.paste(view_img, (0, 0))
    draw = ImageDraw.Draw(canvas)

    # 標題區
    f_title = load_font(34)
    f_sub = load_font(20)
    f_badge = load_font(18)
    f_step_num = load_font(20)
    f_step_name = load_font(22)
    f_step_desc = load_font(16)

    draw.text((42, 28), "SpiceSpin Flat-8 v11 — 全零件分色爆炸組裝圖", fill=(24, 33, 47), font=f_title)
    draw.text((42, 74), "共 13 種列印件 / 59 個組裝元件｜由下而上 11 步無螺絲組裝順序（含全面倒圓與 45° 防象腳倒角）", fill=(86, 98, 114), font=f_sub)

    # 前後兩條軸心虛線導引線
    w2p = cam["world_to_px"]
    for y_axis, lbl in ((b.Y_FRONT, "前軸線"), (b.Y_REAR, "後軸線")):
        pts = np.array([[0.0, y_axis, 0.0], [0.0, y_axis, 265.0]])
        px, py, _ = w2p(pts)
        draw_dashed_line(draw, (float(px[0]), float(py[0])), (float(px[1]), float(py[1])), (130, 146, 168), width=2)

    # 在模型左側／右側繪製 1–11 圓形標註牌並避免互相重疊
    left_items, right_items = [], []
    for anc in anchors:
        px, py, _ = w2p(np.array([anc["pt"]]))
        item = {"step": anc["step"], "ax": float(px[0]), "ay": float(py[0])}
        if anc["side"] == "left":
            left_items.append(item)
        else:
            right_items.append(item)

    for items in (left_items, right_items):
        items.sort(key=lambda d: d["ay"])
        # 防重疊調整 (最小垂直間距 48 px)
        for i in range(1, len(items)):
            if items[i]["ay"] - items[i - 1]["ay"] < 48:
                items[i]["ay"] = items[i - 1]["ay"] + 48

    step_color_map = {s[0]: s[4] for s in STEP_SPECS}
    for item in left_items:
        bx, by = 92.0, item["ay"]
        col = step_color_map[item["step"]]
        draw.line([(item["ax"], item["ay"]), (bx + 20, by)], fill=(70, 82, 98), width=2)
        draw.ellipse([item["ax"] - 4, item["ay"] - 4, item["ax"] + 4, item["ay"] + 4], fill=(40, 48, 60))
        draw.ellipse([bx - 18, by - 18, bx + 18, by + 18], fill=col, outline=(255, 255, 255), width=3)
        txt = str(item["step"])
        tw, th = draw.textbbox((0, 0), txt, font=f_badge)[2:]
        tcol = (25, 32, 42) if sum(col) > 480 else (255, 255, 255)
        draw.text((bx - tw / 2, by - th / 2 - 2), txt, fill=tcol, font=f_badge)

    for item in right_items:
        bx, by = 1175.0, item["ay"]
        col = step_color_map[item["step"]]
        draw.line([(item["ax"], item["ay"]), (bx - 20, by)], fill=(70, 82, 98), width=2)
        draw.ellipse([item["ax"] - 4, item["ay"] - 4, item["ax"] + 4, item["ay"] + 4], fill=(40, 48, 60))
        draw.ellipse([bx - 18, by - 18, bx + 18, by + 18], fill=col, outline=(255, 255, 255), width=3)
        txt = str(item["step"])
        tw, th = draw.textbbox((0, 0), txt, font=f_badge)[2:]
        tcol = (25, 32, 42) if sum(col) > 480 else (255, 255, 255)
        draw.text((bx - tw / 2, by - th / 2 - 2), txt, fill=tcol, font=f_badge)

    # 右側組裝順序面板
    panel_x0, panel_y0, panel_x1, panel_y1 = 1285, 32, 1966, 1368
    draw.rounded_rectangle([panel_x0, panel_y0, panel_x1, panel_y1], radius=16, fill=(255, 255, 255), outline=(218, 224, 232), width=2)
    draw.text((panel_x0 + 28, panel_y0 + 24), "組裝順序與零件色標（由下而上 Step 1 → 11）", fill=(24, 33, 47), font=load_font(25))
    draw.line([(panel_x0 + 24, panel_y0 + 68), (panel_x1 - 24, panel_y0 + 68)], fill=(230, 235, 242), width=2)

    y_cur = panel_y0 + 88
    row_h = 112
    for step, code, title, qty, col, desc in STEP_SPECS:
        # 編號圓標
        cx_b, cy_b = panel_x0 + 46, y_cur + 28
        draw.ellipse([cx_b - 17, cy_b - 17, cx_b + 17, cy_b + 17], fill=(35, 46, 62))
        stxt = str(step)
        tw, th = draw.textbbox((0, 0), stxt, font=f_step_num)[2:]
        draw.text((cx_b - tw / 2, cy_b - th / 2 - 2), stxt, fill=(255, 255, 255), font=f_step_num)

        # 色塊 (Step 3 與 Step 5 顯示雙色切分以對應 P2/P3 與方銷/滾輪銷)
        sx0, sy0, sx1, sy1 = panel_x0 + 78, y_cur + 12, panel_x0 + 114, y_cur + 44
        if step == 3:
            draw.rectangle([sx0, sy0, (sx0 + sx1) // 2, sy1], fill=col)
            draw.rectangle([(sx0 + sx1) // 2, sy0, sx1, sy1], fill=P3_COLOR)
            draw.rectangle([sx0, sy0, sx1, sy1], outline=(80, 90, 102), width=1)
        elif step == 5:
            draw.rectangle([sx0, sy0, (sx0 + sx1) // 2, sy1], fill=col)
            draw.rectangle([(sx0 + sx1) // 2, sy0, sx1, sy1], fill=P5B_ROLLER_COLOR)
            draw.rectangle([sx0, sy0, sx1, sy1], outline=(80, 90, 102), width=1)
        else:
            draw.rounded_rectangle([sx0, sy0, sx1, sy1], radius=6, fill=col, outline=(80, 90, 102), width=1)

        # 文字
        draw.text((panel_x0 + 130, y_cur + 12), f"{code}  {title}  (×{qty})", fill=(24, 33, 47), font=f_step_name)
        draw.text((panel_x0 + 130, y_cur + 50), desc, fill=(88, 100, 118), font=f_step_desc)
        if step < 11:
            draw.line([(panel_x0 + 28, y_cur + row_h - 16), (panel_x1 - 28, y_cur + row_h - 16)], fill=(240, 243, 247), width=1)
        y_cur += row_h

    canvas.save(str(out_path))


def compose_dual_views(instances: list[dict], out_path: Path) -> None:
    """產出 2000x1100 雙輔助視角：左為右側正視分層、右為後上方 3/4 視角"""
    W, H = 2000, 1100
    HALF_W = 1000
    left_img, _ = render_scene_ortho(instances, np.array([1.0, 0.0, 0.05]), HALF_W, H - 90, margin_frac=0.08)
    right_img, _ = render_scene_ortho(instances, np.array([-0.58, 0.66, 0.48]), HALF_W, H - 90, margin_frac=0.08)

    canvas = Image.new("RGB", (W, H), (246, 248, 251))
    canvas.paste(left_img, (0, 90))
    canvas.paste(right_img, (HALF_W, 90))
    draw = ImageDraw.Draw(canvas)

    f_title = load_font(28)
    f_sub = load_font(19)
    draw.line([(HALF_W, 20), (HALF_W, H - 20)], fill=(210, 218, 228), width=2)
    draw.text((36, 22), "右側正視分層視角（清楚對照 Z 軸組裝層級與斜切外牆）", fill=(24, 33, 47), font=f_title)
    draw.text((36, 58), "左側為前端撥輪開窗，右側為後端 R4.0 圓角高牆", fill=(86, 98, 114), font=f_sub)
    draw.text((HALF_W + 36, 22), "後上方 3/4 視角（後端圓角、後鏈輪 P3 與 16 節鏈條）", fill=(24, 33, 47), font=f_title)
    draw.text((HALF_W + 36, 58), "清楚呈現 P1b 後端減重盲槽與鏈條上下雙層連桿分佈", fill=(86, 98, 114), font=f_sub)

    canvas.save(str(out_path))


def main() -> None:
    t0 = time.time()
    instances, anchors = build_exploded_instances()
    export_exploded_glb(instances, EXPORT_DIR / "exploded.glb")
    compose_main_poster(instances, anchors, PREVIEW_DIR / "exploded_colored.png")
    compose_dual_views(instances, PREVIEW_DIR / "exploded_colored_views.png")
    print(f"RENDER_EXPLODED_V11_OK elapsed={time.time() - t0:.2f}s instances={len(instances)}")


if __name__ == "__main__":
    main()
