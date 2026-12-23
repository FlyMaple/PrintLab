import pytest

pytest.importorskip("trimesh")
pytest.importorskip("fastapi")
import trimesh
from fastapi.testclient import TestClient

from printlab import core, printability
from printlab.api import app


def test_solid_box_passes_printability(tmp_path):
    box = trimesh.creation.box(extents=[40.0, 30.0, 20.0])
    box.apply_translation([0.0, 0.0, 10.0])  # Bottom sits at z=0
    stl = tmp_path / "box.stl"
    box.export(stl)

    report = printability.analyze_stl(stl)
    assert report["status"] == "pass"
    assert report["watertight"] is True
    assert report["within_build_volume"] is True
    assert report["bed_contact_area_mm2"] == pytest.approx(1200.0, abs=1.0)
    assert report["overhang_45_area_mm2"] == pytest.approx(0.0, abs=0.1)
    assert report["overhang_60_area_mm2"] == pytest.approx(0.0, abs=0.1)
    assert report["issues"] == []


def test_overhang_geometry_warns(tmp_path):
    # Base pillar + wide flat top shelf -> significant 90 deg overhang downward face
    base = trimesh.creation.box(extents=[12.0, 12.0, 20.0])
    base.apply_translation([0.0, 0.0, 10.0])
    top = trimesh.creation.box(extents=[40.0, 40.0, 4.0])
    top.apply_translation([0.0, 0.0, 22.0])
    combined = trimesh.util.concatenate([base, top])
    stl = tmp_path / "overhang.stl"
    combined.export(stl)

    report = printability.analyze_stl(stl)
    assert report["status"] == "warn"
    assert report["overhang_60_area_mm2"] > 1000.0
    assert any(i["code"] == "steep_overhang" for i in report["issues"])


def test_oversized_mesh_fails(tmp_path):
    big = trimesh.creation.box(extents=[300.0, 40.0, 20.0])
    big.apply_translation([0.0, 0.0, 10.0])
    stl = tmp_path / "big.stl"
    big.export(stl)

    report = printability.analyze_stl(stl)
    assert report["status"] == "fail"
    assert report["within_build_volume"] is False
    assert any(i["code"] == "exceeds_build_volume" for i in report["issues"])


def test_printability_api_endpoints(tmp_path, monkeypatch):
    monkeypatch.setattr(core, "ROOT", tmp_path)
    meta = core.new_project("Printability API fixture")
    pid = meta["id"]
    pdir = core.project_path(pid)
    client = TestClient(app)

    # No exports yet -> available false
    r_empty = client.get(f"/api/projects/{pid}/printability")
    assert r_empty.status_code == 200
    assert r_empty.json()["available"] is False

    # Add v001 STL and update current_revision
    exp_dir = pdir / "Exports" / "v001"
    exp_dir.mkdir(parents=True)
    box = trimesh.creation.box(extents=[25.0, 25.0, 15.0])
    box.apply_translation([0.0, 0.0, 7.5])
    box.export(exp_dir / "model.stl")
    meta["current_revision"] = "v001"
    core.write_json(pdir / "project.json", meta)

    r_ok = client.get(f"/api/projects/{pid}/printability?rev=v001")
    assert r_ok.status_code == 200
    body = r_ok.json()
    assert body["available"] is True
    assert body["status"] == "pass"
    assert body["cached"] is False
    assert body["bed_contact_area_mm2"] == pytest.approx(625.0, abs=1.0)
