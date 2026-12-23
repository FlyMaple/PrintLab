#!/usr/bin/env python3
"""Isolated subprocess worker for parametric build123d CAD builds.

Dimensions in build123d / STEP / STL are Z-up millimetres.
GLB output is Y-up metres (scale 0.001, rotate -pi/2 around X) to match PrintLab Studio.
"""
from __future__ import annotations

import argparse
import ast
import json
import math
import os
import resource
import runpy
import sys
import traceback
from pathlib import Path
from typing import Any

RESULT_MARKER = "__PARAMETRIC_RESULT__:"
MEMORY_LIMIT_BYTES = 4 * 1024 * 1024 * 1024  # 4 GiB data segment limit
CPU_LIMIT_SECONDS = 120


def _emit(payload: dict[str, Any]) -> None:
    print(f"\n{RESULT_MARKER}{json.dumps(payload, ensure_ascii=False)}", flush=True)


def _apply_limits(cpu_seconds: int = CPU_LIMIT_SECONDS, mem_bytes: int = MEMORY_LIMIT_BYTES) -> None:
    """Apply best-effort process resource limits before running user CAD code."""
    try:
        resource.setrlimit(resource.RLIMIT_CPU, (cpu_seconds, cpu_seconds + 5))
    except (ValueError, OSError):
        pass
    try:
        # Use RLIMIT_DATA instead of RLIMIT_AS because OCCT reserves large virtual mappings.
        soft, hard = resource.getrlimit(resource.RLIMIT_DATA)
        target_hard = mem_bytes if hard == resource.RLIM_INFINITY else min(mem_bytes, hard)
        target_soft = min(mem_bytes, target_hard)
        resource.setrlimit(resource.RLIMIT_DATA, (target_soft, target_hard))
    except (ValueError, OSError):
        pass


def _truncate_traceback(exc: BaseException, max_lines: int = 30) -> tuple[str, int | None]:
    tb_lines = traceback.format_exception(type(exc), exc, exc.__traceback__)
    flat = "".join(tb_lines).splitlines()
    excerpt = "\n".join(flat[-max_lines:])
    line_no: int | None = None
    if isinstance(exc, SyntaxError):
        line_no = exc.lineno
    else:
        tb = exc.__traceback__
        while tb is not None:
            if tb.tb_frame.f_code.co_filename.endswith("design.py") or tb.tb_next is None:
                line_no = tb.tb_lineno
            tb = tb.tb_next
    return excerpt, line_no


def _fail(code: str, stage: str, exc: BaseException, hint: str = "") -> None:
    excerpt, line_no = _truncate_traceback(exc)
    _emit(
        {
            "ok": False,
            "error": {
                "code": code,
                "stage": stage,
                "message": f"{type(exc).__name__}: {exc}",
                "line": line_no,
                "traceback_excerpt": excerpt,
                "hint": hint or "Check design.py parameters, sketches, and fillet/boolean operations.",
            },
        }
    )


def _normalize_shape(obj: Any, b123: Any) -> Any:
    if isinstance(obj, b123.BuildPart):
        return obj.part
    if isinstance(obj, b123.Shape):
        return obj
    raise TypeError(f"Unsupported shape type: {type(obj).__name__}. Return a build123d Shape/Part/Compound or dict[str, Shape].")


def _export_glb_from_parts(parts: list[tuple[str, Any]], out_dir: Path, b123: Any) -> None:
    import trimesh

    scene = trimesh.Scene()
    rot = trimesh.transformations.rotation_matrix(-math.pi / 2, [1, 0, 0])
    tmp_dir = out_dir / ".parts_tmp"
    tmp_dir.mkdir(parents=True, exist_ok=True)
    try:
        for idx, (name, shape) in enumerate(parts):
            safe_name = "".join(ch if (ch.isalnum() or ch in "_-") else "_" for ch in str(name)).strip("_") or f"part_{idx + 1}"
            part_stl = tmp_dir / f"{idx:02d}_{safe_name}.stl"
            b123.export_stl(shape, str(part_stl))
            mesh = trimesh.load(part_stl, force="mesh")
            mesh.apply_scale(0.001)
            mesh.apply_transform(rot)
            scene.add_geometry(mesh, node_name=safe_name, geom_name=safe_name)
        scene.export(out_dir / "model.glb")
    finally:
        for f in tmp_dir.glob("*"):
            try:
                f.unlink()
            except OSError:
                pass
        try:
            tmp_dir.rmdir()
        except OSError:
            pass


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", required=True)
    parser.add_argument("--params", required=True)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--preview-dir", required=True)
    parser.add_argument("--cpu-limit", type=int, default=CPU_LIMIT_SECONDS)
    args = parser.parse_args()

    source_path = Path(args.source).resolve()
    params_path = Path(args.params).resolve()
    out_dir = Path(args.out_dir).resolve()
    preview_dir = Path(args.preview_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    preview_dir.mkdir(parents=True, exist_ok=True)

    # Syntax check before importing heavy CAD kernel or executing code.
    try:
        source_text = source_path.read_text(encoding="utf-8")
        ast.parse(source_text, filename=str(source_path))
    except SyntaxError as exc:
        _fail("syntax_error", "parse", exc, hint="Fix Python syntax error in design.py.")
        return 1
    except Exception as exc:
        _fail("source_read_error", "parse", exc, hint="Ensure design.py exists and is readable UTF-8 text.")
        return 1

    try:
        params = json.loads(params_path.read_text(encoding="utf-8"))
        if not isinstance(params, dict):
            raise ValueError("params payload must be a JSON object")
    except Exception as exc:
        _fail("params_error", "parse", exc, hint="Ensure parameter values form a valid JSON object.")
        return 1

    _apply_limits(cpu_seconds=max(5, args.cpu_limit))

    try:
        import build123d as b123
        import numpy as np
        import trimesh
    except Exception as exc:
        _fail("kernel_import_error", "import", exc, hint="Check build123d / trimesh installation in Runtime/venv.")
        return 1

    try:
        namespace = runpy.run_path(str(source_path), run_name="__parametric_design__")
        builder = namespace.get("build")
        if not callable(builder):
            raise ValueError("design.py must define a callable build(params: dict)")
        raw_result = builder(params)
    except Exception as exc:
        _fail("build_error", "build", exc, hint="Inspect CAD geometry logic, dimensions, or boolean/fillet operations.")
        return 1

    named_parts: list[tuple[str, Any]] = []
    try:
        if isinstance(raw_result, dict):
            if not raw_result:
                raise ValueError("build(params) returned an empty dict")
            for k, v in raw_result.items():
                named_parts.append((str(k), _normalize_shape(v, b123)))
            combined = b123.Compound(children=[shape for _, shape in named_parts]) if len(named_parts) > 1 else named_parts[0][1]
        else:
            single = _normalize_shape(raw_result, b123)
            named_parts.append(("part_1", single))
            combined = single
    except Exception as exc:
        _fail("shape_error", "build", exc, hint="build(params) must return a build123d Shape/Part/Compound or dict[str, Shape].")
        return 1

    warnings: list[str] = []
    try:
        b123.export_step(combined, str(out_dir / "model.step"))
        b123.export_stl(combined, str(out_dir / "model.stl"))
        _export_glb_from_parts(named_parts, out_dir, b123)
    except Exception as exc:
        _fail("export_error", "export", exc, hint="Failed exporting STEP/STL/GLB; verify the solid is valid and non-empty.")
        return 1

    # Export 3MF via build123d Mesher (Z-up, mm) for direct slicer import.
    try:
        mesher = b123.Mesher()
        for name, shape in named_parts:
            mesher.add_shape(shape, part_number=name)
        mesher.write(str(out_dir / "model.3mf"))
    except Exception as exc:
        warnings.append(f"3MF export skipped/failed: {exc}")

    forma_summary: dict[str, Any] | None = None
    forma_version_str: str | None = None
    try:
        harness_dir = Path(__file__).resolve().parents[1]
        if str(harness_dir) not in sys.path:
            sys.path.insert(0, str(harness_dir))
        from forma_check import forma_version, resolve_forma_bin, run_forma_check

        forma_bin = resolve_forma_bin()
        if forma_bin is not None:
            forma_summary, forma_log = run_forma_check(
                out_dir / "model.stl",
                preview_dir,
                forma_bin,
                size=1024,
                views="all",
                unit="mm",
                strict=False,
                quad_name="quad.png",
                report_name="forma_check.json",
            )
            (preview_dir / "render.log").write_text(forma_log, encoding="utf-8")
            forma_version_str = forma_version(forma_bin)
        else:
            warnings.append("Native Forma binary not found; PNG previews were skipped.")
    except Exception as exc:
        warnings.append(f"Forma render skipped/failed: {exc}")

    try:
        mesh = trimesh.load(out_dir / "model.stl", force="mesh")
        extents = [round(float(x), 3) for x in mesh.extents]
        volume = round(float(mesh.volume), 3) if mesh.is_watertight else round(float(abs(mesh.volume)), 3)
        watertight = bool(mesh.is_watertight)
        consistent = bool(mesh.is_winding_consistent)
        finite = bool(np.isfinite(mesh.vertices).all())
        nonzero = bool((mesh.extents > 0).all())
        forma_watertight = bool(forma_summary["watertight"]) if forma_summary is not None else watertight
        forma_manifold = bool(forma_summary["non_manifold_edges"] == 0) if forma_summary is not None else consistent
        manifold = bool(consistent and forma_manifold)
        within_a1 = bool((mesh.extents <= [256.0, 256.0, 256.0]).all())
        if not within_a1:
            warnings.append("Bounding box exceeds Bambu Lab A1 256x256x256 mm build volume.")
        if not watertight:
            warnings.append("Mesh is not watertight.")
        if not manifold:
            warnings.append("Mesh has non-manifold or inconsistently wound edges.")

        checks = {
            "finite": finite,
            "watertight": watertight,
            "consistent_winding": consistent,
            "positive_volume": bool(volume > 0),
            "nonzero_dimensions": nonzero,
            "within_a1_volume": within_a1,
        }
        if forma_summary is not None:
            checks["forma_watertight"] = forma_watertight
            checks["forma_manifold"] = forma_manifold

        telemetry = {
            "dimensions_mm": {"x": extents[0], "y": extents[1], "z": extents[2]},
            "volume_mm3": volume,
            "watertight": bool(watertight and forma_watertight),
            "manifold": manifold,
            "part_count": len(named_parts),
            "part_names": [name for name, _ in named_parts],
            "verified": bool(finite and watertight and forma_watertight and manifold and volume > 0 and nonzero),
            "warnings": warnings,
        }
        tools = {"build123d": getattr(b123, "__version__", "unknown"), "trimesh": getattr(trimesh, "__version__", "unknown")}
        if forma_version_str:
            tools["forma"] = forma_version_str

        printability_report: dict[str, Any] | None = None
        try:
            from printlab import printability as printability_mod

            printability_report = printability_mod.analyze_stl(out_dir / "model.stl")
        except Exception as exc:
            warnings.append(f"Printability analysis skipped/failed: {exc}")

        _emit(
            {
                "ok": True,
                "telemetry": telemetry,
                "checks": checks,
                "dimensions_list_mm": extents,
                "volume_mm3": volume,
                "tools": tools,
                "printability": printability_report,
            }
        )
        return 0
    except Exception as exc:
        _fail("telemetry_error", "telemetry", exc, hint="Failed computing mesh telemetry from exported STL.")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
