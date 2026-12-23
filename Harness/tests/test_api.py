import pytest

pytest.importorskip("fastapi")
from fastapi.testclient import TestClient
from printlab import core, bambuddy
from printlab.api import app


def test_read_only_api_file_boundaries(tmp_path, monkeypatch):
    monkeypatch.setattr(core, "ROOT", tmp_path)
    core.new_project("API fixture")
    core.write_json(tmp_path / "Runtime/private/bambuddy.json", {"write_api_key": "hidden-sentinel"})
    (tmp_path / "Library").mkdir()
    (tmp_path / "Library/untrusted.html").write_text("<script>alert('untrusted')</script>")
    (tmp_path / "Library/key.txt").symlink_to(tmp_path / "Runtime/private/bambuddy.json")
    client = TestClient(app)
    assert client.get("/api/health").json()["read_only"] is False
    assert client.get("/api/projects").json()["projects"][0]["id"] == "P001"
    assert client.get("/api/projects/P001").status_code == 200
    for path in ["/api/documents/Runtime/private/bambuddy.json", "/api/documents/Library/key.txt", "/api/files/P001/Preview/%2e%2e/%2e%2e/%2e%2e/Runtime/private/bambuddy.json"]:
        r = client.get(path)
        assert r.status_code == 404
        assert "hidden-sentinel" not in r.text
    r = client.get("/api/documents/Library/untrusted.html")
    assert r.headers["content-type"].startswith("text/plain")
    assert "sandbox" in r.headers["content-security-policy"]
    assert client.post("/api/projects").status_code == 405


def test_unconfigured_is_not_live(tmp_path, monkeypatch):
    monkeypatch.setattr(core, "ROOT", tmp_path)
    result = TestClient(app).get("/api/device").json()
    assert result["state"] == "unconfigured"
    assert result["printer"] is None
    assert result["updated_at"] is None


def test_physics_spec_endpoint(tmp_path, monkeypatch):
    monkeypatch.setattr(core, "ROOT", tmp_path)
    meta = core.new_project("Physics fixture")
    pid = meta["id"]
    pdir = core.project_path(pid)
    client = TestClient(app)

    r_empty = client.get(f"/api/projects/{pid}/physics")
    assert r_empty.status_code == 200
    assert r_empty.json()["available"] is False

    (pdir / "Sources" / "physics.json").write_text("{invalid", encoding="utf-8")
    assert client.get(f"/api/projects/{pid}/physics").status_code == 422

    core.write_json(
        pdir / "Sources" / "physics.json",
        {
            "schema_version": 1,
            "fixed_parts": ["base"],
            "joints": [
                {
                    "id": "hinge_1",
                    "label": "Lid Hinge",
                    "type": "revolute",
                    "parent": "base",
                    "child": "lid",
                    "anchor_mm": [0, 10, 20],
                    "axis": [1, 0, 0],
                    "limits": [0, 90],
                }
            ],
        },
    )
    r_ok = client.get(f"/api/projects/{pid}/physics")
    assert r_ok.status_code == 200
    body = r_ok.json()
    assert body["available"] is True
    assert body["fixed_parts"] == ["base"]
    assert body["joints"][0]["id"] == "hinge_1"
