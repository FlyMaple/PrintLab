"""Reuse the source BeyBox pocket surfaces in the closed-shell lightweight version."""
from zipfile import ZIP_DEFLATED, ZipFile
import xml.etree.ElementTree as ET

import numpy as np
import trimesh as tm
from build_variants import PROJECT, difference, read_mesh, replace_mesh, transform

BODY_ASSET = "3D/Objects/object_34.model"
SETTINGS = "Metadata/model_settings.config"
CENTERS = (-48.91, 0, 48.91)
FLOOR = -14.584


def object_element(root, cid):
    return root.find(f'.//{{*}}object[@id="{cid}"]')


def original_pockets():
    with ZipFile(PROJECT / "Sources/original.3mf") as archive:
        body = ET.fromstring(archive.read(BODY_ASSET))
        root = ET.fromstring(archive.read("3D/3dmodel.model"))
        refs = {e.get("objectid"): transform(e) for e in
                object_element(root, "12").findall(".//{*}component")}
        tray = read_mesh(object_element(body, "7"))
        negatives = [
            read_mesh(object_element(body, cid)).apply_transform(np.linalg.inv(refs["7"]) @ refs[cid])
            for cid in ("9", "10", "11")
        ]
    return difference(tray, negatives)


def box(size, center):
    return tm.creation.box(size, transform=tm.transformations.translation_matrix(center))


def seats(source):
    # Intersect the original solid with a narrow envelope around each pocket.
    # The wall and floor faced by the Beyblade come entirely from the source.
    retainers = [tm.creation.cylinder(21.95, 40, sections=144).apply_translation([x, 0, 0])
                 for x in CENTERS]
    retained = tm.boolean.intersection([source, tm.util.concatenate(retainers)], engine="manifold")
    # Join the three cups below their inner floor; short locator tabs keep the
    # assembly from freely shifting within the larger outer shell.
    cross = box([108, 3.2, 1.42], [0, 0, FLOOR + 0.71])
    stops = [box([4.0, 6.5, 1.42], [x, side * 22.8, FLOOR + 0.71])
             for x in (-48.91, 48.91) for side in (-1, 1)]
    joined = tm.boolean.union([retained, cross, *stops], engine="manifold")
    fit = box([140, 44.55, 100], [0, -0.575, 0])
    return tm.boolean.intersection([joined, fit], engine="manifold")


def build():
    original = original_pockets()
    trimmed = seats(original)
    assert original.is_volume and trimmed.is_volume and len(trimmed.split()) == 1
    assert trimmed.volume < original.volume
    print(f"Tray material envelope: {original.volume:.2f} -> {trimmed.volume:.2f} mm³")
    with ZipFile(PROJECT / "Exports/v010/model.3mf") as source:
        root = ET.fromstring(source.read(BODY_ASSET))
        replace_mesh(object_element(root, "7"), trimmed)
        settings = ET.fromstring(source.read(SETTINGS))
        for oid in ("12", "13"):
            group = settings.find(f'object[@id="{oid}"]')
            info = group.find('part[@id="7"]/mesh_stat')
            old_faces = int(info.get("face_count"))
            new_faces = len(trimmed.faces)
            info.set("face_count", str(new_faces))
            count = group.find("metadata[@face_count]")
            count.set("face_count", str(int(count.get("face_count")) - old_faces + new_faces))
        overrides = {BODY_ASSET: root, SETTINGS: settings}
        with ZipFile(PROJECT / "Exports/v011/model.3mf", "w", ZIP_DEFLATED) as out:
            for name in source.namelist():
                data = ET.tostring(overrides[name], encoding="utf-8", xml_declaration=True) if name in overrides else source.read(name)
                out.writestr(name, data)


if __name__ == "__main__":
    build()
