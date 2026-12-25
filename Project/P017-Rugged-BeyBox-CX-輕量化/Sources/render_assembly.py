"""Render the hinge sweep from the same transforms used in the animated GLB."""
import numpy as np
import trimesh as tm
from PIL import Image, ImageDraw, ImageFont

from build_assembly import COLORS, HINGE, LATCH_OPEN_ANGLE, LATCH_PIVOTS, MAX_ANGLE, PROJECT, REV, make_parts, rotation

OUT = PROJECT / "Preview" / REV
OUT.mkdir(parents=True, exist_ok=True)
parts = make_parts()
front = parts["lid"].vertices
front = front[front[:, 0] > 30]
marker = front[np.argmin(front[:, 1])]


def rotate(points, angle):
    m = rotation(angle, point=HINGE)
    return points @ m[:3, :3].T + m[:3, 3]


def renderer(direction, meshes=parts):
    view = np.array(direction) / np.linalg.norm(direction)
    right = np.cross([0, 0, 1], view)
    right = right / np.linalg.norm(right) if np.linalg.norm(right) else np.array([1, 0, 0])
    up = np.cross(view, right)
    camera = np.stack((right, -up), axis=1)
    corners = np.concatenate([p.vertices for p in meshes.values()])
    sweeps = np.concatenate([rotate(parts["lid"].vertices, a) for a in range(0, MAX_ANGLE+1, 10)])
    uv = np.concatenate([corners, sweeps]) @ camera
    lo, hi = uv.min(0), uv.max(0)
    zoom = 885 / max(hi - lo)
    origin = np.array([500, 500]) - (lo + hi) / 2 * zoom

    def project(p):
        return np.round(p @ camera * zoom + origin).astype(int)

    def render(angle, trace=False, latch_angle=None):
        if latch_angle is None:
            latch_angle = LATCH_OPEN_ANGLE if angle else 0
        im = Image.new("RGB", (1000, 1000), "#e8edf2")
        draw = ImageDraw.Draw(im)
        facets, normals, color = [], [], []
        for n, m in meshes.items():
            t, norm = m.triangles, m.face_normals
            if n == "lid":
                t = rotate(t, angle)
                norm = norm @ rotation(angle)[:3, :3].T
            elif n in LATCH_PIVOTS:
                mtx = rotation(latch_angle, [1, 0, 0], LATCH_PIVOTS[n])
                t = t @ mtx[:3, :3].T + mtx[:3, 3]
                norm = norm @ mtx[:3, :3].T
            facets.append(t)
            normals.append(norm)
            color.append(np.repeat([COLORS[n][:3]], len(t), axis=0))
        facets = np.concatenate(facets)
        normals = np.concatenate(normals)
        rgb = np.concatenate(color)
        indices = np.flatnonzero(normals @ view > 1e-9)
        order = indices[np.argsort(facets[indices].mean(axis=1) @ view)]
        pixels = project(facets[order])
        light = np.array([-0.35, -0.4, 0.846])
        shade = 0.68 + 0.32 * np.maximum(0, normals[order] @ light)
        colors = np.clip(rgb[order] * shade[:, None] + 16, 0, 255).astype(np.uint8)
        for coordinates, c in zip(pixels, colors, strict=True):
            draw.polygon([tuple(p) for p in coordinates], fill=tuple(c))
        if trace:
            route = project(np.array([rotate(marker, a) for a in range(MAX_ANGLE+1)]))
            draw.line([tuple(p) for p in route], fill="#b55225", width=5)
            for p in (project(rotate(marker, angle)), project(HINGE)):
                x, y = p
                draw.ellipse((x-8, y-8, x+8, y+8), fill="#b55225", outline="white", width=2)
            font = ImageFont.truetype("DejaVuSans.ttf", 34)
            draw.text((40, 36), f"{angle}° / {MAX_ANGLE}°", font=font, fill="#24364a")
        return im
    return render


iso = renderer((0.65, -0.95, 0.72))
side = renderer((1, 0, 0))
iso(65).save(OUT / "cover.png")
iso(0).save(OUT / "iso.png")
renderer((0, -1, 0))(0).save(OUT / "front.png")
side(0).save(OUT / "right.png")
renderer((0, 0, 1))(65).save(OUT / "top.png")
side(65, trace=True).save(OUT / "hinge-path.png")
frames = [side(0, trace=True, latch_angle=a) for a in range(0, LATCH_OPEN_ANGLE-1, -5)]
frames.extend(side(a, trace=True) for a in range(5, MAX_ANGLE+1, 5))
frames = [frame.resize((640, 640), Image.Resampling.LANCZOS) for frame in frames]
frames[0].save(OUT / "opening.webp", save_all=True, append_images=frames[1:]+frames[-2:0:-1],
               duration=[500]+[75]*(len(frames)-2)+[550]+[75]*(len(frames)-2), loop=0, quality=84)


# Illustrate the nominal 40 mm gauge seated inside the closed-shell branch.
gauge = tm.creation.cylinder(radius=20, height=20, sections=96)
gauge.apply_translation([0, 0, 14.36])
COLORS["gauge"] = [208, 94, 51, 255]
retention = renderer((0.55, -0.85, 0.95), {**parts, "gauge": gauge})(75)
retention.save(OUT / "seated-gauge.png")
