"""Derive single-color trial plates from the original three-pocket BeyBox."""
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED
import json
import xml.etree.ElementTree as ET

import numpy as np
import trimesh as tm
from build_variants import PROJECT, difference, read_mesh, replace_mesh

SEAT_CENTERS = (-48.91, 0, 48.91)


def box(size, center):
    return tm.creation.box(size, transform=tm.transformations.translation_matrix(center))


def window(x, y, width, depth, bottom, top, radius=2):
    cylinders = []
    for dx in (-width / 2 + radius, width / 2 - radius):
        for dy in (-depth / 2 + radius, depth / 2 - radius):
            cylinders.append(tm.creation.cylinder(
                radius, top - bottom, sections=24,
                transform=tm.transformations.translation_matrix([x + dx, y + dy, (bottom + top) / 2])))
    return tm.util.concatenate(cylinders).convex_hull


def inner_holder():
    """Retain the source's three 41 mm nominal seats and support each from underneath."""
    floor = -14.584
    rim = 14.584
    members = [
        box([149.6, 2.0, 1.4], [0, 0, floor + 0.7]),
    ]
    for x in SEAT_CENTERS:
        # Shallow lower seat and a tapered upper locator preserve the insertion height.
        ring = tm.creation.annulus(20.5, 21.65, height=5.6, sections=96)
        ring.apply_translation([x, 0, floor + 2.8])
        members.extend((ring, box([2.2, 43, 1.4], [x, 0, floor + 0.7])))
        for y in (-1, 1):
            rail = box([4.5, 1.6, rim - floor], [x, y * 21, 0])
            members.append(rail)
            brace = tm.convex.convex_hull(np.array(
                [[x + dx, y * py, z] for dx in (-2.25, 2.25)
                 for py, z in ((20.5, rim - 7), (26.8, rim - 1), (26.8, rim), (20.5, rim))]))
            members.append(brace)
    result = tm.boolean.union(members, engine="manifold")
    assert result.is_volume and len(result.split()) == 1
    return result


def exterior(original, lid, open_shell):
    floor = -11.749 if lid else -18.249
    closed_skin = 0.90
    # Material stays near the corners, lengthwise rim and between the three seats.
    depth = 40.8 if not lid else 40.0
    start = floor - 1.0 if open_shell else floor + closed_skin
    width, rise = (46.4, 5.5) if open_shell else (44, 2.8)
    if open_shell:
        depth = 44.4
    cuts = [window(x, 0, width, depth, start, floor + rise) for x in SEAT_CENTERS]
    if open_shell:
        # Side windows occupy the spans between latch/hinge supports. Use arches
        # in the printed Z direction to avoid printing a long unsupported lintel.
        center_z = -2 if lid else 0.3
        extent = 8 if lid else 13
        for y in (-33, 33):
            for x, width in ((0, 47), (-64, 12), (64, 12)):
                p = np.array([[-width/2, -extent/2], [width/2, -extent/2],
                              [width/2, 0], [0, extent/2], [-width/2, 0]])
                verts = np.array([[x+px, y+dy, center_z+pz] for dy in (-13, 13) for px,pz in p])
                cuts.append(tm.convex.convex_hull(verts))
        # End windows leave the corner posts and top rim intact.
        half_width = 19
        extent = 9 if lid else 15
        center_z = -2.5 if lid else -2
        end_profile = [(-half_width, -extent / 2), (half_width, -extent / 2),
                       (half_width, -1), (0, extent / 2), (-half_width, -1)]
        for end_x in (-75, 75):
            cuts.append(tm.convex.convex_hull(np.array(
                [[end_x + dx, y, center_z + z] for dx in (-12, 12) for y, z in end_profile])))
    model = difference(original, cuts)
    if open_shell:
        # Integral narrow edge ties bring the bowed tips down to the first layer.
        ties = [box([2.6, 46, 1.6], [x, 0, floor + 0.8]) for x in (-72.3, 72.3)]
        model = tm.boolean.union([model, *ties], engine="manifold")
    assert model.is_volume and len(model.split()) == 1
    return model


def build(source, target, open_shell):
    cfg_path = "Metadata/model_settings.config"
    cfg = ET.fromstring(source.read(cfg_path))
    profile = json.loads(source.read("Metadata/project_settings.config"))
    profile["sparse_infill_density"] = "8%"
    for oid, name in (("12", "Base and insert"), ("18", "Lid"), ("16", "Latches")):
        cfg.find(f'object[@id="{oid}"]/metadata[@key="name"]').set("value", name)
    for e in cfg.findall('.//metadata[@key="extruder"]'):
        e.set("value", "1")
    root_path = "3D/3dmodel.model"
    root = ET.fromstring(source.read(root_path))
    lid_path = "3D/Objects/object_31.model"
    body_path = "3D/Objects/object_34.model"
    assets = {n: ET.fromstring(source.read(n)) for n in (lid_path, body_path)}
    for oid, cid, asset in [("18", "1", lid_path), ("12", "7", body_path), ("12", "8", body_path)]:
        part = assets[asset].find(f'.//{{*}}object[@id="{cid}"]')
        before = read_mesh(part)
        after = inner_holder() if cid == "7" else exterior(before, cid == "1", open_shell)
        print(target.parent.name, oid, cid, round(before.volume), round(after.volume), flush=True)
        replace_mesh(part, after)
        cfg.find(f'object[@id="{oid}"]/part[@id="{cid}"]/mesh_stat').set("face_count", str(len(after.faces)))
    # Remove decal and numbers from the new shell to keep the cutouts clear
    # and the first layer flat. Remove the original tray's negative modifiers.
    for oid, keep in (("12", {"7","8"}), ("18", {"1"})):
        group = root.find(f'.//{{*}}object[@id="{oid}"]/{{*}}components')
        for component in list(group):
            if component.get("objectid") not in keep:
                group.remove(component)
        obj = cfg.find(f'object[@id="{oid}"]')
        for part in obj.findall("part"):
            if part.get("id") not in keep:
                obj.remove(part)
        obj.find("metadata[@face_count]").set("face_count", str(sum(
            int(part.find("mesh_stat").get("face_count")) for part in obj.findall("part"))))
    overrides = {key: ET.tostring(value, encoding="utf-8", xml_declaration=True)
                 for key, value in {**assets, cfg_path: cfg, root_path: root}.items()}
    overrides["Metadata/project_settings.config"] = json.dumps(profile).encode()
    with ZipFile(target, "w", ZIP_DEFLATED) as out:
        for n in source.namelist():
            if n not in ("Metadata/slice_info.config", "Metadata/cut_information.xml"):
                out.writestr(n, overrides[n] if n in overrides else source.read(n))


if __name__ == "__main__":
    import sys
    with ZipFile(PROJECT / "Sources" / "original.3mf") as source:
        build(source, Path(sys.argv[1]), sys.argv[2] == "open")
