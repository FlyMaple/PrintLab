"""Automated FDM printability analysis using trimesh (Bambu Lab A1 defaults)."""
from __future__ import annotations

import re
from pathlib import Path
from typing import Any

from . import core

SCHEMA_VERSION = 1
DEFAULT_PRINTER = "A1"
DEFAULT_BUILD_VOLUME_MM = (256.0, 256.0, 256.0)
BED_Z_TOLERANCE_MM = 0.25


def analyze_stl(
    stl_path: Path,
    printer: str = DEFAULT_PRINTER,
    build_volume_mm: tuple[float, float, float] = DEFAULT_BUILD_VOLUME_MM,
) -> dict[str, Any]:
    """Inspect a Z-up millimetre STL mesh for basic FDM printability metrics."""
    import numpy as np
    import trimesh

    mesh = trimesh.load(str(stl_path), force="mesh")
    if not isinstance(mesh, trimesh.Trimesh) or len(mesh.faces) == 0 or len(mesh.vertices) == 0:
        return {
            "schema_version": SCHEMA_VERSION,
            "printer": printer,
            "build_volume_mm": list(build_volume_mm),
            "status": "fail",
            "dimensions_mm": [0.0, 0.0, 0.0],
            "margin_mm": list(build_volume_mm),
            "within_build_volume": False,
            "watertight": False,
            "consistent_winding": False,
            "volume_mm3": 0.0,
            "surface_area_mm2": 0.0,
            "triangle_count": 0,
            "bed_contact_area_mm2": 0.0,
            "bed_contact_ratio": 0.0,
            "overhang_45_area_mm2": 0.0,
            "overhang_60_area_mm2": 0.0,
            "overhang_45_pct": 0.0,
            "overhang_60_pct": 0.0,
            "issues": [
                {
                    "level": "fail",
                    "code": "empty_mesh",
                    "message": "網格為空或無法解析有效三角面",
                    "suggestion": "請確認 CAD 建置結果為非空實體後重新匯出 STL。",
                }
            ],
            "disclaimer": "僅為網格幾何估算，實際列印強度與配合仍需切片確認與實印驗證。",
        }

    extents = [float(x) for x in mesh.extents]
    margins = [round(build_volume_mm[i] - extents[i], 2) for i in range(3)]
    within_volume = bool(all(extents[i] <= build_volume_mm[i] for i in range(3)))
    finite = bool(np.isfinite(mesh.vertices).all())
    watertight = bool(mesh.is_watertight)
    consistent_winding = bool(mesh.is_winding_consistent)
    volume_mm3 = round(float(abs(mesh.volume)), 2) if finite else 0.0
    face_areas = np.asarray(mesh.area_faces, dtype=np.float64)
    total_area = float(face_areas.sum()) if len(face_areas) else 0.0

    normals = np.asarray(mesh.face_normals, dtype=np.float64)
    centroids_z = np.asarray(mesh.triangles_center[:, 2], dtype=np.float64)
    min_z = float(mesh.bounds[0][2])

    # Bed contact: faces near min_z whose normals point downward.
    bed_mask = (centroids_z <= min_z + BED_Z_TOLERANCE_MM) & (normals[:, 2] < -0.95)
    bed_contact_area = float(face_areas[bed_mask].sum())
    footprint_area = max(extents[0] * extents[1], 1e-6)
    bed_contact_ratio = round(min(bed_contact_area / footprint_area, 1.0), 4)

    # Overhang angle measured from vertical wall: 0 deg = vertical, 90 deg = horizontal downward.
    down_non_bed = (~bed_mask) & (normals[:, 2] < 0.0)
    if np.any(down_non_bed):
        nz_clipped = np.clip(-normals[down_non_bed, 2], 0.0, 1.0)
        angles_deg = np.degrees(np.arcsin(nz_clipped))
        down_areas = face_areas[down_non_bed]
        overhang_45_area = float(down_areas[angles_deg > 45.0].sum())
        overhang_60_area = float(down_areas[angles_deg > 60.0].sum())
    else:
        overhang_45_area = 0.0
        overhang_60_area = 0.0

    overhang_45_pct = round((overhang_45_area / total_area * 100.0) if total_area > 0 else 0.0, 2)
    overhang_60_pct = round((overhang_60_area / total_area * 100.0) if total_area > 0 else 0.0, 2)

    issues: list[dict[str, str]] = []
    if not finite or volume_mm3 <= 0:
        issues.append(
            {
                "level": "fail",
                "code": "invalid_geometry",
                "message": "網格含無效座標或體積為 0",
                "suggestion": "檢查布林運算與實體閉合性，確保模型具備有效體積。",
            }
        )
    if not watertight:
        issues.append(
            {
                "level": "fail",
                "code": "not_watertight",
                "message": "模型不是水密實體（可能存在破洞或開放邊）",
                "suggestion": "修正 CAD 實體破面或改以閉合實體重新匯出。",
            }
        )
    if not within_volume:
        issues.append(
            {
                "level": "fail",
                "code": "exceeds_build_volume",
                "message": f"模型尺寸 {round(extents[0], 1)}×{round(extents[1], 1)}×{round(extents[2], 1)} mm 超出 {printer} {int(build_volume_mm[0])}×{int(build_volume_mm[1])}×{int(build_volume_mm[2])} mm 範圍",
                "suggestion": "縮小尺寸、調整擺放方向，或拆分成多件組裝。",
            }
        )
    if watertight and not consistent_winding:
        issues.append(
            {
                "level": "warn",
                "code": "winding_inconsistent",
                "message": "三角面法向量繞向不一致",
                "suggestion": "在切片軟體執行修復或重新檢查 CAD 匯出設定。",
            }
        )
    if bed_contact_area < 50.0:
        issues.append(
            {
                "level": "warn",
                "code": "low_bed_contact",
                "message": f"床面接觸面積偏小（{round(bed_contact_area, 1)} mm²）",
                "suggestion": "建議開啟 Brim 防止翹邊／脫落，或改選較大平面朝下擺放。",
            }
        )
    if overhang_60_area > 20.0:
        issues.append(
            {
                "level": "warn",
                "code": "steep_overhang",
                "message": f"偵測到高角度懸空（>60°）：{round(overhang_60_area, 1)} mm²（佔表面 {overhang_60_pct}%）",
                "suggestion": "建議確認是否需要開啟支撐（Tree/Normal），或旋轉模型減少懸空。",
            }
        )
    elif overhang_45_area > 100.0:
        issues.append(
            {
                "level": "warn",
                "code": "moderate_overhang",
                "message": f"偵測到中度懸空（>45°）：{round(overhang_45_area, 1)} mm²（佔表面 {overhang_45_pct}%）",
                "suggestion": "建議在切片時檢查橋接參數與散熱，必要時加入局部支撐。",
            }
        )

    if any(i["level"] == "fail" for i in issues):
        status = "fail"
    elif any(i["level"] == "warn" for i in issues):
        status = "warn"
    else:
        status = "pass"

    return {
        "schema_version": SCHEMA_VERSION,
        "printer": printer,
        "build_volume_mm": [float(v) for v in build_volume_mm],
        "status": status,
        "dimensions_mm": [round(v, 2) for v in extents],
        "margin_mm": margins,
        "within_build_volume": within_volume,
        "watertight": watertight,
        "consistent_winding": consistent_winding,
        "volume_mm3": volume_mm3,
        "surface_area_mm2": round(total_area, 2),
        "triangle_count": int(len(mesh.faces)),
        "bed_contact_area_mm2": round(bed_contact_area, 2),
        "bed_contact_ratio": bed_contact_ratio,
        "overhang_45_area_mm2": round(overhang_45_area, 2),
        "overhang_60_area_mm2": round(overhang_60_area, 2),
        "overhang_45_pct": overhang_45_pct,
        "overhang_60_pct": overhang_60_pct,
        "issues": issues,
        "disclaimer": "僅為網格幾何估算，實際列印強度與配合仍需切片確認與實印驗證。",
    }


def _resolve_target_stl(exports_rev_dir: Path) -> Path | None:
    preferred = exports_rev_dir / "model.stl"
    if preferred.is_file() and not preferred.is_symlink():
        return preferred
    candidates = sorted(p for p in exports_rev_dir.glob("*.stl") if p.is_file() and not p.is_symlink())
    return candidates[0] if candidates else None


def project_printability(pid: str, rev: str | None = None) -> dict[str, Any]:
    """Return printability report for a project revision (cached from build.json when available)."""
    project_dir = core.project_path(pid)
    meta = core.read_json(project_dir / "project.json", {})
    project_id = meta.get("id", pid)
    target_rev = rev or meta.get("current_revision")
    if not target_rev or not re.fullmatch(r"v\d+", str(target_rev)):
        return {"available": False, "project_id": project_id, "rev": target_rev}

    rev_dir = core.safe_path(project_dir, f"Exports/{target_rev}", require_file=False)
    if not rev_dir.is_dir():
        return {"available": False, "project_id": project_id, "rev": target_rev}

    build_json = rev_dir / "build.json"
    if build_json.is_file() and not build_json.is_symlink():
        record = core.read_json(build_json, {})
        cached = record.get("printability")
        if isinstance(cached, dict) and cached.get("schema_version") == SCHEMA_VERSION:
            return {
                "available": True,
                "project_id": project_id,
                "rev": target_rev,
                "source_file": f"Exports/{target_rev}/model.stl",
                "cached": True,
                **cached,
            }

    stl_path = _resolve_target_stl(rev_dir)
    if stl_path is None:
        return {"available": False, "project_id": project_id, "rev": target_rev}

    report = analyze_stl(stl_path)
    return {
        "available": True,
        "project_id": project_id,
        "rev": target_rev,
        "source_file": str(stl_path.relative_to(project_dir)),
        "cached": False,
        **report,
    }
