"""Studio server with same-origin, explicitly confirmed prepared-print controls."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from contextlib import asynccontextmanager, suppress
import asyncio
import logging

import json
from typing import Any, Literal
from urllib.parse import urlsplit

from fastapi import FastAPI, HTTPException, Request
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, ConfigDict

from . import __version__, bambuddy, core, shop, history, parametric, printability
from .prepared_api import router as prepared_router

@asynccontextmanager
async def lifespan(app):
    from . import workbench
    workbench.recover_operations()
    async def observe():
        while True:
            try:
                await asyncio.to_thread(bambuddy.reconcile_active_jobs)
            except Exception:
                logging.getLogger("printlab").exception("Read-only reconciliation failed")
            await asyncio.sleep(30)
    task = asyncio.create_task(observe())
    async def sync_history():
        while True:
            try:
                await asyncio.to_thread(history.view)
            except Exception:
                logging.getLogger('printlab').exception('Read-only history sync failed')
            await asyncio.sleep(60)
    history_task = asyncio.create_task(sync_history())
    try:
        yield
    finally:
        task.cancel()
        history_task.cancel()
        with suppress(asyncio.CancelledError):
            await task
        with suppress(asyncio.CancelledError):
            await history_task


app = FastAPI(title="PrintLab Studio", version=__version__, docs_url=None, redoc_url=None, lifespan=lifespan)


@app.exception_handler(core.WorkflowError)
async def workflow_error(request, exc):
    return JSONResponse({"detail": str(exc)}, status_code=404)


@app.middleware("http")
async def security_headers(request, call_next):
    response = await call_next(request)
    response.headers["X-Content-Type-Options"] = "nosniff"
    response.headers["Referrer-Policy"] = "same-origin"
    # Embedding in the local Bambuddy panel is intentional. Never allow scripts in user documents.
    response.headers["Cache-Control"] = "no-store" if request.url.path.startswith("/api/prepared") else "no-cache"
    if request.url.path.startswith("/api/prepared"):
        response.headers["X-Frame-Options"] = "DENY"
    return response


@app.get("/api/health")
def health():
    return {"ok": True, "version": __version__, "read_only": False,
            "features": ["native-observation-v2", "material-slots-v2", "confirmation-card", "traceable-retry", "print-history-v1", "prepared-print-v1", "parametric-rebuild-v1", "printability-check-v1", "physics-joints-v1"]}


@app.get('/api/history')
def print_history():
    return history.view()


@app.get("/api/projects")
def projects():
    return {"projects": core.list_projects()}


@app.get("/api/projects/{pid}")
def project(pid: str):
    return core.detail(pid)


class RebuildRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    values: dict[str, Any]
    client_hash: str | None = None
    mode: Literal["draft", "commit"] = "commit"


def _check_same_origin(request: Request) -> None:
    if request.headers.get("sec-fetch-site") == "cross-site":
        raise HTTPException(403, "僅允許同源請求")
    origin = request.headers.get("origin")
    host = request.headers.get("host", "")
    if origin and host and urlsplit(origin).netloc != host:
        raise HTTPException(403, "請求來源不符")


@app.get("/api/projects/{pid}/params")
def project_params(pid: str):
    try:
        return parametric.get_params(pid)
    except parametric.ParamValidationError as exc:
        raise HTTPException(422, str(exc)) from exc


@app.post("/api/projects/{pid}/rebuild")
async def project_rebuild(pid: str, body: RebuildRequest, request: Request):
    _check_same_origin(request)
    try:
        return await asyncio.to_thread(parametric.rebuild, pid, body.values, body.client_hash, 120, body.mode)
    except parametric.ParamValidationError as exc:
        raise HTTPException(422, str(exc)) from exc
    except core.WorkflowError as exc:
        raise HTTPException(404, str(exc)) from exc


@app.get("/api/projects/{pid}/printability")
async def project_printability(pid: str, rev: str | None = None):
    return await asyncio.to_thread(printability.project_printability, pid, rev)


@app.get("/api/projects/{pid}/physics")
def project_physics(pid: str):
    project_dir = core.project_path(pid)
    meta = core.read_json(project_dir / "project.json", {})
    project_id = meta.get("id", pid)
    try:
        spec_path = core.safe_path(project_dir, "Sources/physics.json", require_file=True)
    except core.WorkflowError:
        return {"available": False, "project_id": project_id, "fixed_parts": [], "joints": []}
    try:
        data = json.loads(spec_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise HTTPException(422, f"Invalid Sources/physics.json: {exc}") from exc
    if not isinstance(data, dict):
        raise HTTPException(422, "Sources/physics.json must be a JSON object")
    fixed_parts = data.get("fixed_parts", [])
    joints = data.get("joints", [])
    if not isinstance(fixed_parts, list) or not all(isinstance(x, str) for x in fixed_parts):
        raise HTTPException(422, "fixed_parts must be an array of strings")
    if not isinstance(joints, list) or not all(isinstance(j, dict) for j in joints):
        raise HTTPException(422, "joints must be an array of objects")
    return {
        "available": True,
        "project_id": project_id,
        "schema_version": data.get("schema_version", 1),
        "fixed_parts": fixed_parts,
        "disable_internal_contacts": data.get("disable_internal_contacts") is True,
        "joints": joints,
    }


@app.get("/api/projects/{pid}/confirmation")
def confirmation_card(pid: str, job: str | None = None):
    from . import confirmation
    card = confirmation.card(pid, job)
    if card.get("job_id"):
        directory = core.job_path(pid, card["job_id"])
        card["validation_alerts"] = core.read_json(directory / "validation-alerts.json", [])
    return card


@app.get("/api/library")
def library():
    return core.library()


@app.get("/api/shop")
def shopping(project: str | None = None):
    return shop.view(project)


@app.get("/api/device")
def device():
    return bambuddy.device()


@app.get("/api/overview")
def overview():
    projects = core.list_projects()
    with ThreadPoolExecutor(max_workers=2) as pool:
        a, b = pool.submit(bambuddy.device), pool.submit(bambuddy.inventory)
        device, inventory = a.result(), b.result()
    counts = {s: sum(p.get("status") == s for p in projects) for s in ("designing", "awaiting_review", "printing", "completed")}
    counts["total"] = len(projects)
    counts["active"] = sum(p.get("status") in {"preparing", "running", "printing", "paused", "dispatching", "submitted"} for p in projects)
    actions = [{"title": p["name"], "detail": "模型待確認" if p["status"] == "awaiting_review" else "列印結束，等待實物檢查", "project_id": p["id"]} for p in projects if p.get("status") in {"awaiting_review", "awaiting_physical_review"}]
    if device["state"] != "online" or device.get("stale"):
        actions.append({"title": "裝置連線待核驗", "detail": device["message"]})
    return {"projects": projects, "counts": counts, "device": device, "inventory": inventory,
            "bambuddy_url": core.config().get("bambuddy_url", "http://127.0.0.1:8017"),
            "updated_at": core.now(), "library_count": len(core.library()["documents"]), "action_items": actions}


def artifact_response(path: Path):
    inline = {".png": "image/png", ".jpg": "image/jpeg", ".jpeg": "image/jpeg", ".webp": "image/webp", ".glb": "model/gltf-binary", ".pdf": "application/pdf"}
    if path.suffix.lower() in inline:
        return FileResponse(path, media_type=inline[path.suffix.lower()])
    if path.suffix.lower() in {".md", ".txt", ".json", ".py", ".svg", ".html", ".js"}:
        return FileResponse(path, media_type="text/plain", headers={"Content-Security-Policy": "default-src 'none'; sandbox"})
    return FileResponse(path, media_type="application/octet-stream", filename=path.name)


@app.get("/api/files/{pid}/{relative:path}")
def project_file(pid: str, relative: str):
    return artifact_response(core.public_project_file(pid, relative))


@app.get("/api/documents/{relative:path}")
def document(relative: str):
    return artifact_response(core.public_document(relative))


app.include_router(prepared_router)

# Mount last so a SPA route cannot shadow an API endpoint.
dist = core.ROOT / "Harness/studio/dist"
if dist.is_dir():
    if (dist / "assets").is_dir():
        app.mount("/assets", StaticFiles(directory=dist / "assets"), name="assets")

    @app.get("/{path:path}")
    def frontend(path: str):
        if path.startswith("api/"):
            raise HTTPException(404)
        target = core.safe_path(dist, path or "index.html", require_file=False)
        if not target.is_file():
            target = dist / "index.html"
        return FileResponse(target)
