"""Build the plate 4 review meshes and editable Bambu Studio projects."""
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED
import json
import xml.etree.ElementTree as ET

import numpy as np
import trimesh as tm

PROJECT = Path(__file__).resolve().parents[1]
CORE = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
PROD = "http://schemas.microsoft.com/3dmanufacturing/production/2015/06"
ET.register_namespace("", CORE)
ET.register_namespace("p", PROD)
ET.register_namespace("BambuStudio", "http://schemas.bambulab.com/package/2021")


def transform(element):
    values = np.fromstring(element.get("transform", "1 0 0 0 1 0 0 0 1 0 0 0"), sep=" ")
    return np.vstack([values.reshape(4, 3).T, [0, 0, 0, 1]])


def read_mesh(element):
    vertices = [[float(e.get(axis)) for axis in "xyz"] for e in element.findall(".//{*}vertex")]
    faces = [[int(e.get(axis)) for axis in ("v1", "v2", "v3")] for e in element.findall(".//{*}triangle")]
    return tm.Trimesh(vertices, faces)


def slot(x, y):
    # Total length 38 mm and width 8 mm. Cut only through the flat lid skin.
    ends = [tm.creation.cylinder(radius=4, height=4.4, sections=48,
                                transform=tm.transformations.translation_matrix([x + dx, y, -10.7]))
            for dx in (-15, 15)]
    return tm.util.concatenate(ends).convex_hull


def difference(mesh, cutters):
    return tm.boolean.difference([mesh, *cutters], engine="manifold")


def replace_mesh(element, model):
    mesh = element.find("{*}mesh")
    vertices = mesh.find("{*}vertices")
    triangles = mesh.find("{*}triangles")
    vertices.clear()
    triangles.clear()
    for v in model.vertices:
        ET.SubElement(vertices, f"{{{CORE}}}vertex", dict(zip("xyz", (format(x, ".10g") for x in v))))
    for f in model.faces:
        ET.SubElement(triangles, f"{{{CORE}}}triangle", dict(zip(("v1", "v2", "v3"), map(str, f))))


def export(source, revision, open_lid):
    out = PROJECT / "Exports" / revision
    out.mkdir(parents=True, exist_ok=True)
    root = ET.fromstring(source.read("3D/3dmodel.model"))
    settings = ET.fromstring(source.read("Metadata/model_settings.config"))
    lid_path = "3D/Objects/object_31.model"
    lid_xml = ET.fromstring(source.read(lid_path))
    lid_element = lid_xml.find('.//{*}object[@id="1"]')
    lid = read_mesh(lid_element)
    lid_removed = 0.0
    profile = json.loads(source.read("Metadata/project_settings.config"))
    profile["sparse_infill_density"] = "8%"
    replacements = {"Metadata/project_settings.config": json.dumps(profile).encode()}
    if open_lid:
        original = lid
        holes = [slot(x, y) for y in (-16, 16) for x in (-45, 0, 45)]
        lid = difference(original, holes)
        assert lid.is_volume and len(lid.split()) == 1 and np.allclose(original.bounds, lid.bounds, atol=0.001)
        lid_removed = original.volume - lid.volume
        assert 4200 < lid_removed < 4500, lid_removed
        replace_mesh(lid_element, lid)
        obj = settings.find('object[@id="18"]')
        obj.find("metadata[@face_count]").set("face_count", str(sum(
            len(e.findall(".//{*}triangle")) for e in lid_xml.findall(".//{*}object"))))
        obj.find('part[@id="1"]/mesh_stat').set("face_count", str(len(lid.faces)))
        replacements[lid_path] = ET.tostring(lid_xml, encoding="utf-8", xml_declaration=True)
        replacements["Metadata/model_settings.config"] = ET.tostring(settings, encoding="utf-8", xml_declaration=True)

    # Keep the editable project, including Bambu modifiers and multicolor parts.
    with ZipFile(out / "model.3mf", "w", ZIP_DEFLATED) as dest:
        for name in source.namelist():
            # The saved slice receipt refers to pre-edit toolpaths.
            if name != "Metadata/slice_info.config":
                dest.writestr(name, replacements[name] if name in replacements else source.read(name))

    scene = tm.Scene()
    shells = []
    for oid in ("12", "16", "18"):
        item = root.find(f'.//{{*}}item[@objectid="{oid}"]')
        component_root = root.find(f'.//{{*}}object[@id="{oid}"]')
        cfg = settings.find(f'object[@id="{oid}"]')
        solids = []
        negatives = []
        for component in component_root.findall(".//{*}component"):
            cid = component.get("objectid")
            path = component.get(f"{{{PROD}}}path").lstrip("/")
            component_xml = ET.fromstring(source.read(path))
            obj = component_xml.find(f'.//{{*}}object[@id="{cid}"]')
            part = cfg.find(f'part[@id="{cid}"]')
            mesh = lid.copy() if (oid, cid) == ("18", "1") else read_mesh(obj)
            mesh.apply_transform(transform(component))
            name = part.find('metadata[@key="name"]').get("value")
            if part.get("subtype") == "negative_part":
                negatives.append(mesh)
            else:
                solids.append((cid, name, mesh))
        for cid, name, mesh in solids:
            if name == "Componente4":
                mesh = difference(mesh, negatives)
            assert mesh.is_volume, name
            mesh.apply_transform(transform(item))
            shells.append(mesh)
            mesh.visual.face_colors = [224, 228, 236, 255] if name.startswith(("Logo", "text")) else [66, 100, 139, 255]
            scene.add_geometry(mesh, geom_name=f"{oid}-{cid}-{name}")
    all_shells = tm.boolean.union(shells, engine="manifold")
    assert all_shells.is_volume
    all_shells.export(out / "model.stl")
    scene.apply_scale(0.001)
    scene.apply_transform(tm.transformations.rotation_matrix(-np.pi / 2, [1, 0, 0]))
    scene.export(out / "model.glb")
    assert np.allclose(tm.load(out / "model.glb", force="scene").extents, all_shells.extents[[0, 2, 1]] / 1000)
    (out / "build.json").write_text(json.dumps({
        "verified": True,
        "dimensions_mm": all_shells.extents.round(2).tolist(),
        "checks": {"all_parts_watertight": True, "layout": "Bambu plate 4", "lid_removed_mm3": round(lid_removed, 2)},
    }, indent=2) + "\n")


if __name__ == "__main__":
    with ZipFile(PROJECT / "Sources" / "original.3mf") as source:
        export(source, "v001", False)
        export(source, "v002", True)
