"""Trim the v003 insert where it intersects the closed shell."""
from zipfile import ZIP_DEFLATED, ZipFile
import xml.etree.ElementTree as ET

import trimesh as tm
from build_variants import PROJECT, read_mesh, replace_mesh

parts = "3D/Objects/object_34.model"
settings = "Metadata/model_settings.config"
with ZipFile(PROJECT / "Exports/v003/model.3mf") as source:
    root = ET.fromstring(source.read(parts))
    element = root.find('.//{*}object[@id="7"]')
    mesh = read_mesh(element)
    fit_envelope = tm.creation.box([140, 52.2, 100])
    trim = tm.boolean.intersection([mesh, fit_envelope], engine="manifold")
    assert trim.is_volume and len(trim.split()) == 1
    assert 80 < mesh.volume - trim.volume < 100
    replace_mesh(element, trim)
    cfg = ET.fromstring(source.read(settings))
    for oid in ("12", "13"):
        group = cfg.find(f'object[@id="{oid}"]')
        info = group.find('part[@id="7"]/mesh_stat')
        previous = int(info.get("face_count"))
        info.set("face_count", str(len(trim.faces)))
        count = group.find("metadata[@face_count]")
        count.set("face_count", str(int(count.get("face_count")) - previous + len(trim.faces)))
    with ZipFile(PROJECT / "Exports/v010/model.3mf", "w", ZIP_DEFLATED) as out:
        for name in source.namelist():
            values = {parts: root, settings: cfg}
            data = ET.tostring(values[name], encoding="utf-8", xml_declaration=True) if name in values else source.read(name)
            out.writestr(name, data)
