#!/usr/bin/env python3
"""Headless mesh verification and multi-view PNG preview wrapper using native Forma."""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(os.environ.get("PRINTLAB_ROOT", Path(__file__).resolve().parent.parent)).expanduser().resolve()


def _load_config(root: Path) -> dict:
    cfg_path = root / "Runtime/config.json"
    if not cfg_path.is_file():
        return {}
    try:
        return json.loads(cfg_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return {}


def resolve_forma_bin(
    root: Path = ROOT,
    config: dict | None = None,
    explicit: str | Path | None = None,
) -> Path | None:
    """Resolve executable native Forma binary in priority order."""
    candidates: list[Path] = []
    if explicit:
        candidates.append(Path(explicit).expanduser())
    cfg = config if config is not None else _load_config(root)
    if cfg.get("forma_path"):
        candidates.append(Path(str(cfg["forma_path"])).expanduser())
    candidates.append(root / "Runtime/third-party/forma/forma")

    for candidate in candidates:
        if candidate.is_file() and os.access(candidate, os.X_OK):
            return candidate.resolve()
    return None


def forma_version(forma_bin: Path) -> str:
    """Return the version string reported by the native Forma binary."""
    proc = subprocess.run([str(forma_bin), "--version"], capture_output=True, text=True, timeout=15)
    if proc.returncode != 0:
        raise RuntimeError(f"Failed to query Forma version: {(proc.stderr or proc.stdout).strip()}")
    return (proc.stdout or proc.stderr).strip()


def _forma_pipe_script(mesh_path: Path, unit: str) -> str:
    escaped = str(mesh_path.resolve()).replace("\\", "\\\\").replace('"', '\\"')
    return f'units("{unit}")\npart = load("{escaped}")\n'


def run_forma_check(
    input_mesh: Path,
    out_dir: Path,
    forma_bin: Path,
    *,
    size: int = 1024,
    views: str = "quad",
    draw: bool = False,
    unit: str = "mm",
    strict: bool = True,
    quad_name: str | None = None,
    report_name: str | None = None,
) -> tuple[dict, str]:
    """Run Forma geometry inspection and headless PNG (plus optional SVG) rendering.

    Returns (summary_dict, combined_log). Raises RuntimeError if execution fails to produce
    valid output or strict manifold verification fails.
    """
    mesh = input_mesh.expanduser().resolve()
    if not mesh.is_file():
        raise FileNotFoundError(f"Input mesh not found: {mesh}")

    out_dir = out_dir.expanduser().resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    stem = mesh.stem
    script = _forma_pipe_script(mesh, unit)

    quad_path = out_dir / (quad_name or f"{stem}_quad.png")
    report_path = out_dir / (report_name or f"{stem}_forma_check.json")
    svg_path = (out_dir / f"{stem}_blueprint.svg") if draw else None

    eval_cmd = [
        str(forma_bin),
        "eval",
        "--strict" if strict else "--no-strict",
        "--critique",
        "--unit",
        unit,
        "--size",
        str(size),
        "--view",
        "quad",
        "--render",
        str(quad_path),
        "--json",
    ]
    if svg_path is not None:
        eval_cmd.extend(["--draw", str(svg_path)])
    eval_cmd.append("-")

    logs: list[str] = []
    eval_run = subprocess.run(eval_cmd, input=script, capture_output=True, text=True, timeout=120)
    logs.append(f"$ {' '.join(eval_cmd)}\n{eval_run.stdout}{eval_run.stderr}")

    raw_eval: dict = {}
    if eval_run.stdout.strip():
        try:
            raw_eval = json.loads(eval_run.stdout)
        except json.JSONDecodeError:
            raw_eval = {"raw_stdout": eval_run.stdout}

    if eval_run.returncode != 0 or not raw_eval.get("ok", False):
        err_msg = raw_eval.get("error") or eval_run.stderr.strip() or f"exit code {eval_run.returncode}"
        raise RuntimeError(f"Forma eval failed ({mesh.name}): {err_msg}")

    rendered_views: dict[str, str] = {"quad": str(quad_path)}
    if views == "all":
        extra_views = [("cover", "iso"), ("front", "front"), ("right", "right"), ("top", "top")]
        for filename_stem, forma_view in extra_views:
            target = out_dir / f"{filename_stem}.png"
            render_cmd = [
                str(forma_bin),
                "render",
                "--size",
                str(size),
                "--view",
                forma_view,
                "--out",
                str(target),
                "-",
            ]
            r = subprocess.run(render_cmd, input=script, capture_output=True, text=True, timeout=120)
            logs.append(f"$ {' '.join(render_cmd)}\n{r.stdout}{r.stderr}")
            if r.returncode != 0:
                raise RuntimeError(f"Forma render --view {forma_view} failed: {(r.stderr or r.stdout).strip()}")
            rendered_views[filename_stem] = str(target)

    part_info = (raw_eval.get("parts") or {}).get("part", {})
    summary = {
        "ok": True,
        "tool": "forma",
        "version": forma_version(forma_bin),
        "input_mesh": str(mesh),
        "unit": unit,
        "strict": strict,
        "elapsed_ms": raw_eval.get("elapsed_ms"),
        "watertight": bool(part_info.get("watertight", False)),
        "non_manifold_edges": int(part_info.get("non_manifold_edges", -1)),
        "non_manifold_verts": int(part_info.get("non_manifold_verts", -1)),
        "boundary_edges": int(part_info.get("boundary_edges", -1)),
        "components": int(part_info.get("components", -1)),
        "consistent_winding": bool(part_info.get("consistent_winding", False)),
        "degenerate_faces": int(part_info.get("degenerate_faces", -1)),
        "genus": part_info.get("genus"),
        "verts": part_info.get("verts"),
        "faces": part_info.get("faces"),
        "volume": part_info.get("volume"),
        "surface_area": part_info.get("surface_area"),
        "size_mm": part_info.get("size"),
        "bbox_min": part_info.get("bbox_min"),
        "bbox_max": part_info.get("bbox_max"),
        "lint": raw_eval.get("lint", {}),
        "outputs": {
            "report_json": str(report_path),
            "views": rendered_views,
            **({"blueprint_svg": str(svg_path)} if svg_path is not None else {}),
        },
    }
    report_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return summary, "\n".join(logs)


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Run headless Forma watertight/manifold check and PNG preview on an STL/GLB/OBJ mesh."
    )
    parser.add_argument("input_mesh", help="Path to input mesh (.stl, .glb, or .obj)")
    parser.add_argument("--forma-bin", help="Override path to native forma binary")
    parser.add_argument("--out-dir", help="Output directory (defaults to input file's directory)")
    parser.add_argument("--size", type=int, default=1024, help="Preview PNG size in pixels (default: 1024)")
    parser.add_argument("--views", choices=["quad", "all"], default="quad", help="Render quad or quad+cover/front/right/top")
    parser.add_argument("--draw", action="store_true", help="Also emit <stem>_blueprint.svg")
    parser.add_argument("--unit", choices=["m", "cm", "mm", "um", "in", "ft"], default="mm", help="Model unit (default: mm)")
    parser.add_argument("--no-strict", action="store_true", help="Disable strict watertight manifold check")
    args = parser.parse_args()

    forma_bin = resolve_forma_bin(ROOT, explicit=args.forma_bin)
    if not forma_bin:
        print(
            "Native Forma binary not found. Install it with: Runtime/venv/bin/python scripts/install_forma.py",
            file=sys.stderr,
        )
        sys.exit(1)

    mesh_path = Path(args.input_mesh)
    out_dir = Path(args.out_dir) if args.out_dir else mesh_path.resolve().parent

    try:
        summary, _ = run_forma_check(
            mesh_path,
            out_dir,
            forma_bin,
            size=args.size,
            views=args.views,
            draw=args.draw,
            unit=args.unit,
            strict=not args.no_strict,
        )
    except (FileNotFoundError, RuntimeError, subprocess.TimeoutExpired) as exc:
        print(json.dumps({"ok": False, "error": str(exc)}, ensure_ascii=False), file=sys.stderr)
        sys.exit(2)

    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
