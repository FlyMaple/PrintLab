"""Schema-driven parametric CAD rebuild manager for PrintLab projects."""
from __future__ import annotations

import hashlib
import json
import math
import os
import re
import shutil
import signal
import subprocess
import time
import uuid
from pathlib import Path
from typing import Any

from . import core

RESULT_MARKER = "__PARAMETRIC_RESULT__:"
MAX_OUTPUT_CHARS = 256_000
PARAMS_REL = "Sources/params.json"
DEFAULT_DESIGN_REL = "Sources/design.py"


class ParamValidationError(ValueError):
    """Raised when params.json schema or incoming rebuild values are invalid."""


def _canonical_hash(values: dict[str, Any]) -> str:
    payload = json.dumps(values, sort_keys=True, separators=(",", ":"), ensure_ascii=False)
    return hashlib.sha256(payload.encode("utf-8")).hexdigest()[:16]


def _load_schema(project_dir: Path) -> dict[str, Any] | None:
    params_path = project_dir / PARAMS_REL
    if not params_path.is_file():
        return None
    if params_path.is_symlink() or params_path.parent.is_symlink():
        raise ParamValidationError("params.json must not be a symbolic link")
    try:
        data = json.loads(params_path.read_text(encoding="utf-8"))
    except json.JSONDecodeError as exc:
        raise ParamValidationError(f"Invalid JSON in {PARAMS_REL}: {exc}") from exc
    if not isinstance(data, dict):
        raise ParamValidationError(f"{PARAMS_REL} must be a JSON object")
    items = data.get("params")
    if not isinstance(items, list):
        raise ParamValidationError(f"{PARAMS_REL} must contain a 'params' array")
    seen: set[str] = set()
    for item in items:
        if not isinstance(item, dict):
            raise ParamValidationError("Each parameter entry must be an object")
        key = item.get("key")
        if not isinstance(key, str) or not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]{0,63}", key):
            raise ParamValidationError(f"Invalid parameter key: {key!r}")
        if key in seen:
            raise ParamValidationError(f"Duplicate parameter key: {key}")
        seen.add(key)
        ptype = item.get("type")
        if ptype not in {"number", "boolean", "select"}:
            raise ParamValidationError(f"Unsupported parameter type for '{key}': {ptype!r}")
        if ptype == "select":
            opts = item.get("options")
            if not isinstance(opts, list) or not opts:
                raise ParamValidationError(f"Select parameter '{key}' must define non-empty 'options'")
    return data


def _current_values(schema: dict[str, Any]) -> dict[str, Any]:
    out: dict[str, Any] = {}
    for item in schema["params"]:
        key = item["key"]
        out[key] = item.get("value", item.get("default"))
    return out


def _validate_values(schema: dict[str, Any], incoming: dict[str, Any]) -> dict[str, Any]:
    if not isinstance(incoming, dict):
        raise ParamValidationError("Parameter values must be an object")
    defs = {item["key"]: item for item in schema["params"]}
    unknown = sorted(set(incoming.keys()) - set(defs.keys()))
    if unknown:
        raise ParamValidationError(f"Unknown parameter keys: {', '.join(unknown)}")

    validated: dict[str, Any] = {}
    for key, spec in defs.items():
        raw = incoming[key] if key in incoming else spec.get("value", spec.get("default"))
        ptype = spec["type"]
        if ptype == "number":
            if isinstance(raw, bool) or not isinstance(raw, (int, float)):
                raise ParamValidationError(f"Parameter '{key}' must be a number")
            val = float(raw)
            if not math.isfinite(val):
                raise ParamValidationError(f"Parameter '{key}' must be finite (no NaN/Inf)")
            min_v = spec.get("min")
            max_v = spec.get("max")
            if min_v is not None and val < float(min_v):
                raise ParamValidationError(f"Parameter '{key}' ({val}) is below minimum {min_v}")
            if max_v is not None and val > float(max_v):
                raise ParamValidationError(f"Parameter '{key}' ({val}) exceeds maximum {max_v}")
            validated[key] = int(val) if isinstance(raw, int) and (spec.get("step", 1) == 1) else val
        elif ptype == "boolean":
            if not isinstance(raw, bool):
                raise ParamValidationError(f"Parameter '{key}' must be a boolean")
            validated[key] = raw
        elif ptype == "select":
            options = spec.get("options", [])
            allowed = [opt["value"] if isinstance(opt, dict) else opt for opt in options]
            if raw not in allowed:
                raise ParamValidationError(f"Parameter '{key}' must be one of {allowed}")
            validated[key] = raw
    return validated


def _next_revision(exports_dir: Path) -> str:
    highest = 0
    if exports_dir.is_dir():
        for entry in exports_dir.iterdir():
            if entry.is_dir():
                m = re.fullmatch(r"v(\d+)", entry.name)
                if m:
                    highest = max(highest, int(m.group(1)))
    return f"v{highest + 1:03d}"


def _build_env() -> dict[str, str]:
    harness_dir = str((core.ROOT / "Harness").resolve())
    allow = ("PATH", "HOME", "TMPDIR", "LANG", "LC_ALL")
    env = {k: os.environ[k] for k in allow if k in os.environ}
    env["PRINTLAB_ROOT"] = str(core.ROOT)
    env["PYTHONPATH"] = harness_dir
    env["PYTHONDONTWRITEBYTECODE"] = "1"
    return env


def _python_executable() -> str:
    venv_py = core.ROOT / "Runtime/venv/bin/python"
    if venv_py.is_file() and os.access(venv_py, os.X_OK):
        return str(venv_py)
    import sys

    return sys.executable


def _parse_runner_output(stdout: str) -> dict[str, Any] | None:
    for line in reversed(stdout.splitlines()):
        if line.startswith(RESULT_MARKER):
            raw = line[len(RESULT_MARKER) :].strip()
            try:
                parsed = json.loads(raw)
                if isinstance(parsed, dict):
                    return parsed
            except json.JSONDecodeError:
                return None
    return None


def get_params(pid: str) -> dict[str, Any]:
    project_dir = core.project_path(pid)
    project_meta = core.read_json(project_dir / "project.json", {})
    schema = _load_schema(project_dir)
    if schema is None:
        return {
            "available": False,
            "project_id": project_meta.get("id", pid),
            "params": [],
        }
    values = _current_values(schema)
    return {
        "available": True,
        "project_id": project_meta.get("id", pid),
        "schema_version": schema.get("schema_version", 1),
        "design_file": schema.get("design_file", DEFAULT_DESIGN_REL),
        "params": schema["params"],
        "values": values,
        "params_hash": _canonical_hash(values),
        "current_revision": project_meta.get("current_revision"),
    }


def rebuild(
    pid: str,
    values: dict[str, Any],
    client_hash: str | None = None,
    timeout_sec: int = 120,
    mode: str = "commit",
) -> dict[str, Any]:
    if mode not in {"draft", "commit"}:
        raise ParamValidationError(f"Unsupported rebuild mode: {mode!r}")
    is_draft = mode == "draft"
    started = time.monotonic()
    project_dir = core.project_path(pid)
    schema = _load_schema(project_dir)
    if schema is None:
        raise core.WorkflowError(f"Project {pid} has no {PARAMS_REL}")

    validated = _validate_values(schema, values)
    params_hash = _canonical_hash(validated)
    design_rel = schema.get("design_file", DEFAULT_DESIGN_REL)
    if not isinstance(design_rel, str):
        raise ParamValidationError("design_file must be a relative path string")
    try:
        design_path = core.safe_path(project_dir, design_rel, require_file=True)
    except core.WorkflowError as exc:
        raise ParamValidationError(f"Invalid design_file '{design_rel}': {exc}") from exc

    build_id = uuid.uuid4().hex[:12]
    runner_path = Path(__file__).resolve().with_name("parametric_runner.py")
    py_exe = _python_executable()
    project_meta_path = project_dir / "project.json"

    with core.lock(f"parametric-{project_dir.name}"):
        exports_dir = project_dir / "Exports"
        preview_dir = project_dir / "Preview"
        exports_dir.mkdir(parents=True, exist_ok=True)
        preview_dir.mkdir(parents=True, exist_ok=True)
        rev = "_draft" if is_draft else _next_revision(exports_dir)

        staging_root = core.ROOT / "Runtime" / "staging" / f"build-{build_id}"
        staging_exports = staging_root / "exports"
        staging_preview = staging_root / "preview"
        staging_params = staging_root / "values.json"
        staging_exports.mkdir(parents=True, exist_ok=True)
        staging_preview.mkdir(parents=True, exist_ok=True)
        core.write_json(staging_params, validated)

        cmd = [
            py_exe,
            str(runner_path),
            "--source",
            str(design_path),
            "--params",
            str(staging_params),
            "--out-dir",
            str(staging_exports),
            "--preview-dir",
            str(staging_preview),
            "--cpu-limit",
            str(max(5, timeout_sec)),
        ]

        try:
            proc = subprocess.Popen(
                cmd,
                cwd=str(staging_root),
                env=_build_env(),
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                start_new_session=True,
            )
            try:
                stdout, stderr = proc.communicate(timeout=timeout_sec)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                try:
                    proc.communicate(timeout=5)
                except Exception:
                    pass
                elapsed = int((time.monotonic() - started) * 1000)
                return {
                    "ok": False,
                    "build_id": build_id,
                    "params_hash": params_hash,
                    "duration_ms": elapsed,
                    "error": {
                        "code": "timeout",
                        "stage": "build",
                        "message": f"Build exceeded {timeout_sec}s timeout and was terminated.",
                        "hint": "Check for infinite loops or overly complex fillets/booleans in design.py.",
                    },
                }

            stdout = (stdout or "")[-MAX_OUTPUT_CHARS:]
            stderr = (stderr or "")[-MAX_OUTPUT_CHARS:]
            payload = _parse_runner_output(stdout)
            elapsed = int((time.monotonic() - started) * 1000)

            if payload is None or not payload.get("ok"):
                err = (payload or {}).get("error") or {
                    "code": "runner_failed",
                    "stage": "build",
                    "message": f"Parametric runner exited with code {proc.returncode}",
                    "traceback_excerpt": "\n".join((stderr or stdout).splitlines()[-30:]),
                    "hint": "Inspect design.py and runner output for errors.",
                }
                return {
                    "ok": False,
                    "build_id": build_id,
                    "params_hash": params_hash,
                    "duration_ms": elapsed,
                    "error": err,
                }

            # Move staging artifacts atomically into the new revision directories.
            dest_exports = exports_dir / rev
            dest_preview = preview_dir / rev
            telemetry = payload["telemetry"]
            build_record = {
                "engine": "build123d",
                "revision": rev,
                "is_draft": is_draft,
                "build_id": build_id,
                "params_hash": params_hash,
                "client_hash": client_hash,
                "params": validated,
                "built_at": core.now(),
                "units": {"parameters": "mm", "geometry_engine": "mm", "stl": "mm", "glb": "m"},
                "dimensions_mm": payload["dimensions_list_mm"],
                "volume_mm3": payload["volume_mm3"],
                "checks": payload["checks"],
                "verified": bool(telemetry["verified"]),
                "telemetry": telemetry,
                "printability": payload.get("printability"),
                "tools": payload.get("tools", {}),
            }
            core.write_json(staging_exports / "build.json", build_record)
            if is_draft:
                # Replace previous _draft directories cleanly without incrementing vNNN.
                if dest_exports.exists():
                    shutil.rmtree(dest_exports)
                if dest_preview.exists():
                    shutil.rmtree(dest_preview)
            os.replace(staging_exports, dest_exports)
            os.replace(staging_preview, dest_preview)

            meta = core.read_json(project_meta_path, {})
            if not is_draft:
                # Persist latest parameter values in Sources/params.json and promote current_revision.
                for item in schema["params"]:
                    item["value"] = validated[item["key"]]
                core.write_json(project_dir / PARAMS_REL, schema)

                meta["current_revision"] = rev
                meta["updated_at"] = core.now()
                if meta.get("status") not in {"preparing", "running", "printing", "paused", "dispatching", "submitted", "completed"}:
                    meta["status"] = "awaiting_review"
                core.write_json(project_meta_path, meta)

                # Clean up any leftover draft after a formal commit.
                shutil.rmtree(exports_dir / "_draft", ignore_errors=True)
                shutil.rmtree(preview_dir / "_draft", ignore_errors=True)

            project_id = meta.get("id", pid)
            cover_exists = (dest_preview / "cover.png").is_file()
            exports_map = {
                "glb": f"/api/files/{project_id}/Exports/{rev}/model.glb?b={build_id}" if (dest_exports / "model.glb").is_file() else None,
                "stl": f"/api/files/{project_id}/Exports/{rev}/model.stl?b={build_id}" if (dest_exports / "model.stl").is_file() else None,
                "step": f"/api/files/{project_id}/Exports/{rev}/model.step?b={build_id}" if (dest_exports / "model.step").is_file() else None,
                "threemf": f"/api/files/{project_id}/Exports/{rev}/model.3mf?b={build_id}" if (dest_exports / "model.3mf").is_file() else None,
            }
            return {
                "ok": True,
                "rev": rev,
                "is_draft": is_draft,
                "build_id": build_id,
                "params_hash": params_hash,
                "duration_ms": elapsed,
                "model_url": exports_map["glb"],
                "cover_url": f"/api/files/{project_id}/Preview/{rev}/cover.png?b={build_id}" if cover_exists else None,
                "exports": exports_map,
                "telemetry": telemetry,
                "printability": payload.get("printability"),
                "values": validated,
            }
        finally:
            shutil.rmtree(staging_root, ignore_errors=True)
