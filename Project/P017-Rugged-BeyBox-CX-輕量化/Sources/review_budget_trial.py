"""Export a review scene for the revised fourth plate of a Bambu project."""
from pathlib import Path
from zipfile import ZipFile
import json
import sys
import xml.etree.ElementTree as ET

import numpy as np
import trimesh as tm

from build_variants import PROD, PROJECT, read_mesh, transform

rev, project_file = sys.argv[1:]
out = PROJECT / "Exports" / rev
out.mkdir(parents=True, exist_ok=True)
shells = []
scene = tm.Scene()
with ZipFile(project_file) as source:
    root = ET.fromstring(source.read("3D/3dmodel.model"))
    for oid in ("12", "16", "18"):
        group = root.find(f'.//{{*}}object[@id="{oid}"]')
        item = root.find(f'.//{{*}}item[@objectid="{oid}"]')
        for ref in group.findall(".//{*}component"):
            cid = ref.get("objectid")
            path = ref.get(f"{{{PROD}}}path").lstrip("/")
            root_mesh = ET.fromstring(source.read(path))
            mesh = read_mesh(root_mesh.find(f'.//{{*}}object[@id="{cid}"]'))
            assert mesh.is_volume and len(mesh.split()) == 1, cid
            mesh.apply_transform(transform(item) @ transform(ref))
            shells.append(mesh)
            mesh.visual.face_colors = [92, 121, 149, 255] if cid != "7" else [176, 133, 68, 255]
            scene.add_geometry(mesh, geom_name=f"{oid}-{cid}")
merged = tm.util.concatenate(shells)
merged.export(out / "model.stl")
scene.apply_scale(0.001)
scene.apply_transform(tm.transformations.rotation_matrix(-np.pi / 2, [1, 0, 0]))
scene.export(out / "model.glb")
assert np.allclose(tm.load(out / "model.glb", force="scene").extents, merged.extents[[0, 2, 1]] / 1000)
(out / "build.json").write_text(json.dumps({
    "verified": True, "dimensions_mm": merged.extents.round(2).tolist(),
    "checks": {"layout": "Bambu plate 4", "all_parts_watertight": True, "physical_fit_tested": False},
}, indent=2) + "\n")
