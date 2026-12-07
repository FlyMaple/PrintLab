#!/usr/bin/env python3
"""Download and verify the independent native Forma binary (GPL-3.0); never embed its source in PrintLab."""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import platform
import shutil
import subprocess
import tarfile
import tempfile
import urllib.request
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
FORMA_TAG = "v0.4.5"
FORMA_VERSION = "0.4.5"
UPSTREAM_REPO = "https://github.com/wrong-nebula/forma"
LICENSE_NAME = "GPL-3.0"


def _sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def _detect_arch() -> str:
    sys_name = platform.system().lower()
    if sys_name != "linux":
        raise SystemExit(
            f"Unsupported OS for static musl installer: {platform.system()}. "
            f"Obtain Forma {FORMA_TAG} from {UPSTREAM_REPO}/releases."
        )
    machine = platform.machine().lower()
    arch_map = {
        "x86_64": "x86_64",
        "amd64": "x86_64",
        "aarch64": "aarch64",
        "arm64": "aarch64",
    }
    if machine not in arch_map:
        raise SystemExit(
            f"Unsupported Linux architecture: {machine}. "
            f"Obtain Forma {FORMA_TAG} from {UPSTREAM_REPO}/releases."
        )
    return arch_map[machine]


def _check_version(binary: Path) -> str | None:
    if not binary.is_file() or not os.access(binary, os.X_OK):
        return None
    proc = subprocess.run([str(binary), "--version"], capture_output=True, text=True, timeout=15)
    if proc.returncode != 0:
        return None
    out = (proc.stdout or proc.stderr).strip()
    return out if FORMA_VERSION in out else None


def _write_manifest(
    manifest_path: Path,
    binary: Path,
    arch: str,
    url: str,
    archive_sha256: str | None = None,
) -> None:
    data = {
        "name": "forma",
        "tag": FORMA_TAG,
        "version": FORMA_VERSION,
        "license": LICENSE_NAME,
        "upstream": UPSTREAM_REPO,
        "arch": arch,
        "download_url": url,
        "binary_path": str(binary),
        "binary_sha256": _sha256(binary),
        "archive_sha256": archive_sha256,
        "installed_at": datetime.now(timezone.utc).isoformat(),
    }
    manifest_path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description="Install isolated native Forma binary into Runtime/third-party/forma.")
    parser.add_argument("--force", action="store_true", help="Re-download and overwrite existing binary.")
    args = parser.parse_args()

    arch = _detect_arch()
    url = f"{UPSTREAM_REPO}/releases/download/{FORMA_TAG}/forma-linux-{arch}-musl.tar.gz"
    target_dir = ROOT / "Runtime/third-party/forma"
    target_dir.mkdir(parents=True, exist_ok=True)
    binary = target_dir / "forma"
    manifest = target_dir / "manifest.json"

    existing_ver = _check_version(binary)
    if existing_ver and not args.force:
        if not manifest.is_file():
            _write_manifest(manifest, binary, arch, url, archive_sha256=None)
        print(f"Verified existing Forma binary: {existing_ver} ({binary})")
        return

    with tempfile.TemporaryDirectory(prefix="forma-install-") as tmp_dir:
        archive_path = Path(tmp_dir) / f"forma-linux-{arch}-musl.tar.gz"
        print(f"Downloading {url} ...")
        req = urllib.request.Request(url, headers={"User-Agent": "PrintLab-Forma-Installer/1.0"})
        with urllib.request.urlopen(req, timeout=60) as resp, archive_path.open("wb") as out:
            shutil.copyfileobj(resp, out)
        archive_sha = _sha256(archive_path)

        extracted_path = Path(tmp_dir) / "forma"
        with tarfile.open(archive_path, "r:gz") as tf:
            member = next(
                (m for m in tf.getmembers() if m.isfile() and Path(m.name).name == "forma"),
                None,
            )
            if member is None:
                raise SystemExit(f"Archive from {url} did not contain a 'forma' binary.")
            src_fh = tf.extractfile(member)
            if src_fh is None:
                raise SystemExit("Failed to extract 'forma' binary from archive.")
            with src_fh, extracted_path.open("wb") as dst_fh:
                shutil.copyfileobj(src_fh, dst_fh)

        extracted_path.chmod(0o755)
        staged_ver = _check_version(extracted_path)
        if not staged_ver:
            raise SystemExit(f"Downloaded Forma binary failed version verification (expected {FORMA_VERSION}).")

        tmp_dest = target_dir / "forma.tmp"
        shutil.copy2(extracted_path, tmp_dest)
        tmp_dest.chmod(0o755)
        tmp_dest.replace(binary)
        _write_manifest(manifest, binary, arch, url, archive_sha256=archive_sha)
        print(f"Independent Forma installed: {staged_ver} ({LICENSE_NAME}) at {binary}")


if __name__ == "__main__":
    main()
