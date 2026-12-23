import json
import math
import pytest

pytest.importorskip("fastapi")
from fastapi.testclient import TestClient

from printlab import core, parametric
from printlab.api import app


MULTI_PART_DESIGN = """
import build123d as bd

def build(params):
    w = float(params["width"])
    d = float(params["depth"])
    h = float(params["height"])
    hole_d = float(params["hole_d"])
    base = bd.Box(w, d, h) - bd.Cylinder(hole_d / 2.0, h + 2.0)
    cap = bd.Pos(0, 0, h / 2.0 + 2.0) * bd.Box(w * 0.5, d * 0.5, 4.0)
    return {"base_plate": base, "top_cap": cap}
"""

LOOP_DESIGN = """
def build(params):
    while True:
        pass
"""

SYNTAX_ERR_DESIGN = """
def build(params)
    return None
"""


def _seed_project(tmp_path, monkeypatch, design_code=MULTI_PART_DESIGN, design_file="Sources/design.py"):
    monkeypatch.setattr(core, "ROOT", tmp_path)
    meta = core.new_project("Param fixture")
    pdir = core.project_path(meta["id"])
    (pdir / "Sources" / "design.py").write_text(design_code, encoding="utf-8")
    schema = {
        "schema_version": 1,
        "design_file": design_file,
        "params": [
            {"key": "width", "label": "寬度", "type": "number", "unit": "mm", "min": 10, "max": 120, "step": 1, "default": 40, "value": 40},
            {"key": "depth", "label": "深度", "type": "number", "unit": "mm", "min": 10, "max": 120, "step": 1, "default": 30, "value": 30},
            {"key": "height", "label": "高度", "type": "number", "unit": "mm", "min": 2, "max": 40, "step": 1, "default": 8, "value": 8},
            {"key": "hole_d", "label": "孔徑", "type": "number", "unit": "mm", "min": 2, "max": 20, "step": 0.5, "default": 6, "value": 6},
        ],
    }
    core.write_json(pdir / "Sources" / "params.json", schema)
    return meta["id"], pdir


def test_params_validation_and_traversal(tmp_path, monkeypatch):
    pid, pdir = _seed_project(tmp_path, monkeypatch)
    client = TestClient(app)

    res = client.get(f"/api/projects/{pid}/params")
    assert res.status_code == 200
    body = res.json()
    assert body["available"] is True
    assert len(body["params"]) == 4

    # Out of range
    r_range = client.post(f"/api/projects/{pid}/rebuild", json={"values": {"width": 999}})
    assert r_range.status_code == 422

    # Unknown key
    r_unknown = client.post(f"/api/projects/{pid}/rebuild", json={"values": {"evil": 1}})
    assert r_unknown.status_code == 422

    # Non-finite value (test directly since JSON rejects bare NaN)
    with pytest.raises(parametric.ParamValidationError):
        parametric.rebuild(pid, {"width": math.nan})

    # Path traversal in design_file
    schema = core.read_json(pdir / "Sources" / "params.json")
    schema["design_file"] = "../../../etc/passwd"
    core.write_json(pdir / "Sources" / "params.json", schema)
    r_trav = client.post(f"/api/projects/{pid}/rebuild", json={"values": {"width": 40}})
    assert r_trav.status_code == 422


def test_params_unavailable_project(tmp_path, monkeypatch):
    monkeypatch.setattr(core, "ROOT", tmp_path)
    meta = core.new_project("No params fixture")
    r = TestClient(app).get(f"/api/projects/{meta['id']}/params")
    assert r.status_code == 200
    assert r.json()["available"] is False


def test_syntax_error_and_timeout_guards(tmp_path, monkeypatch):
    pid, pdir = _seed_project(tmp_path, monkeypatch, design_code=SYNTAX_ERR_DESIGN)
    res_syn = parametric.rebuild(pid, {"width": 40}, timeout_sec=15)
    assert res_syn["ok"] is False
    assert res_syn["error"]["code"] == "syntax_error"
    assert res_syn["error"]["line"] is not None

    (pdir / "Sources" / "design.py").write_text(LOOP_DESIGN, encoding="utf-8")
    res_to = parametric.rebuild(pid, {"width": 40}, timeout_sec=2)
    assert res_to["ok"] is False
    assert res_to["error"]["code"] == "timeout"


def test_real_build123d_multipart_rebuild(tmp_path, monkeypatch):
    pytest.importorskip("build123d")
    pytest.importorskip("trimesh")
    # Reuse host venv python for subprocess since monkeypatched ROOT is tmp_path
    import sys
    monkeypatch.setattr(parametric, "_python_executable", lambda: sys.executable)

    pid, pdir = _seed_project(tmp_path, monkeypatch)
    r1 = parametric.rebuild(pid, {"width": 40, "depth": 30, "height": 8, "hole_d": 6}, timeout_sec=60)
    assert r1["ok"] is True, r1
    assert r1["rev"] == "v001"
    assert r1["telemetry"]["part_count"] == 2
    assert r1["telemetry"]["part_names"] == ["base_plate", "top_cap"]
    assert r1["telemetry"]["watertight"] is True
    assert r1["telemetry"]["dimensions_mm"]["x"] == pytest.approx(40.0, abs=0.2)
    assert r1["telemetry"]["dimensions_mm"]["y"] == pytest.approx(30.0, abs=0.2)
    assert r1["telemetry"]["dimensions_mm"]["z"] == pytest.approx(12.0, abs=0.2)

    exp1 = pdir / "Exports" / "v001"
    assert (exp1 / "model.step").is_file() and (exp1 / "model.step").stat().st_size > 0
    assert (exp1 / "model.stl").is_file() and (exp1 / "model.stl").stat().st_size > 0
    assert (exp1 / "model.glb").is_file() and (exp1 / "model.glb").stat().st_size > 0
    assert (exp1 / "build.json").is_file()

    import trimesh
    scene = trimesh.load(exp1 / "model.glb", force="scene")
    assert set(scene.geometry.keys()) >= {"base_plate", "top_cap"}

    # Check Y-up metres scaling (height 12 mm along CAD Z -> 0.012 m along glTF Y)
    ext = scene.extents
    assert ext[0] == pytest.approx(0.04, abs=0.001)
    assert ext[1] == pytest.approx(0.012, abs=0.001)
    assert ext[2] == pytest.approx(0.03, abs=0.001)

    # Second rebuild increments revision and updates params.json + project.json
    client = TestClient(app)
    r2 = client.post(f"/api/projects/{pid}/rebuild", json={"values": {"width": 60, "depth": 30, "height": 8, "hole_d": 8}})
    assert r2.status_code == 200
    d2 = r2.json()
    assert d2["ok"] is True
    assert d2["rev"] == "v002"
    assert d2["telemetry"]["dimensions_mm"]["x"] == pytest.approx(60.0, abs=0.2)

    meta = json.loads((pdir / "project.json").read_text(encoding="utf-8"))
    assert meta["current_revision"] == "v002"
    assert meta["status"] == "awaiting_review"
    assert (pdir / "Exports" / "v001" / "model.glb").is_file()
    assert (exp1 / "model.3mf").is_file() and (exp1 / "model.3mf").stat().st_size > 0

    # Draft mode updates _draft without bumping vNNN or touching project.json
    r_draft = client.post(
        f"/api/projects/{pid}/rebuild",
        json={"values": {"width": 80, "depth": 30, "height": 8, "hole_d": 8}, "mode": "draft"},
    )
    assert r_draft.status_code == 200
    d_draft = r_draft.json()
    assert d_draft["ok"] is True
    assert d_draft["is_draft"] is True
    assert d_draft["rev"] == "_draft"
    assert d_draft["exports"]["threemf"] is not None
    assert (pdir / "Exports" / "_draft" / "model.3mf").is_file()
    meta_after_draft = json.loads((pdir / "project.json").read_text(encoding="utf-8"))
    assert meta_after_draft["current_revision"] == "v002"
    assert not (pdir / "Exports" / "v003").exists()

    # Commit promotes to v003 and removes _draft
    r_commit = client.post(
        f"/api/projects/{pid}/rebuild",
        json={"values": {"width": 80, "depth": 30, "height": 8, "hole_d": 8}, "mode": "commit"},
    )
    assert r_commit.status_code == 200
    assert r_commit.json()["rev"] == "v003"
    assert not (pdir / "Exports" / "_draft").exists()
    meta_after_commit = json.loads((pdir / "project.json").read_text(encoding="utf-8"))
    assert meta_after_commit["current_revision"] == "v003"
