"""Build the closed-shell assembly and its measured-axis kinematic preview."""
from zipfile import ZipFile
import json
import struct
import xml.etree.ElementTree as ET

import numpy as np
import trimesh as tm
from build_variants import PROJECT, read_mesh

REV = "v011"
SOURCE_REV = "v011"
OUT = PROJECT / "Exports" / REV
BED_DATUM = 18.249
HINGE = np.array([0., 33.625, BED_DATUM + 13.749])
MAX_ANGLE = 110
# Circle fits of the original curved receiver and latch cutouts. The nominal
# receiver is at Y=-33.126, Z=41.998; give the display pose 0.15 mm clearance.
LATCH_LOCAL_CENTER = np.array([0., 0.0, 13.456])
LATCH_PIVOTS = {name: np.array([x, -33.276, 41.998]) for name, x in (
    ("latch_left", -44.75), ("latch_right", 44.75))}
LATCH_CLOSED_ANGLE = 0
LATCH_OPEN_ANGLE = -25
AXIS = [-1, 0, 0]


def read_part(archive, path, part):
    root = ET.fromstring(archive.read(f"3D/Objects/object_{path}.model"))
    return read_mesh(root.find(f'.//{{*}}object[@id="{part}"]'))


def translation(position):
    return tm.transformations.translation_matrix(position)


def rotation(angle, direction=AXIS, point=None):
    return tm.transformations.rotation_matrix(np.deg2rad(angle), direction, point)


def make_parts():
    with ZipFile(PROJECT / "Exports" / SOURCE_REV / "model.3mf") as archive:
        base = read_part(archive, 34, 8).apply_translation([0, 0, BED_DATUM])
        tray = read_part(archive, 34, 7).apply_translation([0, 0, BED_DATUM - 0.835])
        lid = read_part(archive, 31, 1).apply_transform(rotation(180))
        lid.apply_translation([0, 0, BED_DATUM + 13.749 + 7.249])
        latches = []
        for oid, name in ((14, "latch_left"), (15, "latch_right")):
            latch = read_part(archive, 36, oid)
            latch.apply_translation(LATCH_PIVOTS[name] - LATCH_LOCAL_CENTER)
            latches.append(latch)
    return {"base": base, "insert": tray, "lid": lid, "latch_left": latches[0], "latch_right": latches[1]}


def append_assembly_animation(blob):
    """Add separate lid and synchronized latch motion clips to the GLB."""
    fmt = "<II"
    json_len, _ = struct.unpack_from(fmt, blob, 12)
    doc = json.loads(blob[20:20+json_len])
    bin_chunk = bytearray(blob[28+json_len:])
    axes = {"lid": HINGE, **LATCH_PIVOTS}
    nodes = {}
    for index, node in enumerate(doc["nodes"]):
        name = node.get("name")
        if name not in axes:
            continue
        anchor = axes[name]
        node["translation"] = [float(anchor[0])/1000, float(anchor[2])/1000, -float(anchor[1])/1000]
        nodes[name] = index
    assert nodes.keys() == axes.keys()
    doc["extras"] = {"motions": [
        {"max": MAX_ANGLE, "unit": "°"},
        {"max": 100, "unit": "%"},
    ]}

    def accessor(values, kind):
        values = np.array(values, dtype="<f4")
        raw = values.tobytes()
        view = len(doc["bufferViews"])
        doc["bufferViews"].append({"buffer": 0, "byteOffset": len(bin_chunk), "byteLength": len(raw)})
        bin_chunk.extend(raw)
        n = len(doc["accessors"])
        doc["accessors"].append({"bufferView": view, "componentType": 5126, "count": len(values),
                                 "type": kind,
                                 "min": np.atleast_1d(values.min(axis=0)).tolist(),
                                 "max": np.atleast_1d(values.max(axis=0)).tolist()})
        return n

    def clip(name, times, tracks):
        input_accessor = accessor(times, "SCALAR")
        samplers, channels = [], []
        for part, angles in tracks.items():
            theta = np.deg2rad(angles) / 2
            quats = np.stack([np.sin(theta), np.zeros_like(theta), np.zeros_like(theta), np.cos(theta)], axis=1)
            samplers.append({"input": input_accessor, "output": accessor(quats, "VEC4"), "interpolation": "LINEAR"})
            channels.append({"sampler": len(samplers)-1, "target": {"node": nodes[part], "path": "rotation"}})
        return {"name": name, "samplers": samplers, "channels": channels}

    doc["animations"] = [
        clip("盒蓋開合", [0, 2.2], {"lid": [0, -MAX_ANGLE]}),
        clip("扣具鬆開後掀蓋（示意）", [0, 1.0, 3.2], {
            "lid": [0, 0, -MAX_ANGLE],
            **{name: [LATCH_CLOSED_ANGLE, LATCH_OPEN_ANGLE, LATCH_OPEN_ANGLE] for name in LATCH_PIVOTS},
        }),
    ]
    doc["buffers"][0]["byteLength"] = len(bin_chunk)
    data = json.dumps(doc, ensure_ascii=False, separators=(",", ":")).encode()
    data += b" " * (-len(data) % 4)
    total = 12 + 8 + len(data) + 8 + len(bin_chunk)
    return struct.pack("<4sII", b"glTF", 2, total) + struct.pack(fmt, len(data), 0x4E4F534A) + data + struct.pack(fmt, len(bin_chunk), 0x004E4942) + bin_chunk


COLORS = {
    "base": [80, 118, 150, 255], "lid": [97, 141, 178, 255], "insert": [189, 146, 78, 255],
    "latch_left": [67, 71, 78, 255], "latch_right": [67, 71, 78, 255],
}


def save(parts):
    OUT.mkdir(parents=True, exist_ok=True)
    scene = tm.Scene()
    for name, part in parts.items():
        model = part.copy()
        model.visual.face_colors = COLORS[name]
        if name == "lid":
            model.apply_translation(-HINGE)
        elif name in LATCH_PIVOTS:
            model.apply_translation(-LATCH_PIVOTS[name])
        model.apply_transform(rotation(-90, [1, 0, 0])).apply_scale(0.001)
        scene.add_geometry(model, geom_name=name, node_name=name)
    (OUT / "model.glb").write_bytes(append_assembly_animation(scene.export(file_type="glb")))
    closed = tm.util.concatenate(list(parts.values()))
    closed.export(OUT / "model.stl")
    dimensions = closed.extents.round(2).tolist()
    assert closed.is_watertight
    print("Dimensions (mm):", dimensions)

    # Sweep intersected solids at discrete angles. Joined pin contact is
    # separate from any collision of the moving surface with the tray.
    collisions = []
    for angle in [0, 0.25, 0.5, 1, 2, 3, 4, *range(5, MAX_ANGLE + 1, 5)]:
        lid = parts["lid"].copy().apply_transform(rotation(angle, point=HINGE))
        sample = {"angle_deg": angle}
        for name in ("base", "insert"):
            overlap = tm.boolean.intersection([lid, parts[name]], engine="manifold")
            sample[name + "_overlap_mm3"] = round(abs(overlap.volume), 4) if len(overlap.faces) else 0.0
        collisions.append(sample)
    latch_interference = {}
    for name, pivot in LATCH_PIVOTS.items():
        samples = []
        for angle in range(0, -26, -5):
            moved = parts[name].copy().apply_transform(rotation(angle, [1, 0, 0], pivot))
            sample = {"angle_deg": angle}
            for other in ("base", "lid"):
                overlap = tm.boolean.intersection([moved, parts[other]], engine="manifold")
                sample[other + "_overlap_mm3"] = round(abs(overlap.volume), 4) if len(overlap.faces) else 0.0
            samples.append(sample)
        latch_interference[name] = samples
    (OUT / "motion.json").write_text(json.dumps({
        "source_revision": SOURCE_REV, "anchor_mm": HINGE.tolist(), "axis": AXIS,
        "range_deg": [0, MAX_ANGLE], "latch_pose": "aligned to mating arcs; motion remains a rigid approximation",
        "latch_pivots_mm": {name: point.tolist() for name, point in LATCH_PIVOTS.items()},
        "latch_demo_deg_from_rest": [LATCH_CLOSED_ANGLE, LATCH_OPEN_ANGLE],
        "interference_samples": collisions,
        "latch_interference_samples": latch_interference,
    }, indent=2) + chr(10))
    (OUT / "build.json").write_text(json.dumps({
        "verified": True, "dimensions_mm": dimensions,
        "checks": {"view": "kinematic assembly", "source_revision": SOURCE_REV, "fit_tested": False},
    }, indent=2) + chr(10))


if __name__ == "__main__":
    save(make_parts())
