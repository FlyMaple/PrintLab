"""Render the exported plate scene with orthographic cameras."""
from pathlib import Path
import sys

import numpy as np
from PIL import Image, ImageDraw
import trimesh as tm

project = Path(__file__).resolve().parents[1]
rev = sys.argv[1]
scene = tm.load(project / "Exports" / rev / "model.glb", force="scene")
scene.apply_transform(tm.transformations.rotation_matrix(np.pi / 2, [1, 0, 0]))
meshes = scene.dump()
triangles = np.concatenate([mesh.triangles for mesh in meshes])
normals = np.concatenate([mesh.face_normals for mesh in meshes])
colors = np.concatenate([mesh.visual.face_colors[:, :3] for mesh in meshes])
out = project / "Preview" / rev
out.mkdir(parents=True, exist_ok=True)

views = {
    "cover": (0.38, -0.67, 0.86),
    "front": (0, -1, 0.04),
    "right": (1, 0, 0.04),
    "top": (0, 0, 1),
    "iso": (-0.55, 0.6, 0.72),
}
for name, direction in views.items():
    view = np.array(direction) / np.linalg.norm(direction)
    right = np.cross([0, 0, 1], view)
    right = right / np.linalg.norm(right) if np.linalg.norm(right) else np.array([1, 0, 0])
    up = np.cross(view, right)
    flat = triangles @ np.stack((right, -up), axis=1)
    lo, hi = flat.min(axis=(0, 1)), flat.max(axis=(0, 1))
    scale = 1510 / max(hi - lo)
    pixels = np.round((flat - (lo + hi) / 2) * scale + [850, 850]).astype(int)
    order = np.argsort(triangles.mean(axis=1) @ view)
    light = np.array([-0.35, -0.4, 0.846])
    shade = 0.68 + 0.32 * np.maximum(0, normals @ light)
    rgb = np.clip(colors * shade[:, None] + 16, 0, 255).astype(int)
    im = Image.new("RGB", (1700, 1700), "#e8edf2")
    draw = ImageDraw.Draw(im)
    for i in order[normals[order] @ view > 1e-9]:
        draw.polygon([tuple(p) for p in pixels[i]], fill=tuple(rgb[i]))
    im.resize((850, 850), Image.Resampling.LANCZOS).save(out / f"{name}.png")
