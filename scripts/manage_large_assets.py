#!/usr/bin/env python3
"""Audit, verify, bundle, and fetch large binary assets tracked by Autonomy.

Usage:
  python3 scripts/manage_large_assets.py audit
  python3 scripts/manage_large_assets.py verify
  python3 scripts/manage_large_assets.py export-bundle --out /tmp/autonomy-assets
  python3 scripts/manage_large_assets.py fetch [--base-url URL] [--category CAT]
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
import subprocess
import sys
import urllib.request
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
MANIFEST_PATH = REPO_ROOT / "scripts" / "large_assets_manifest.json"


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def load_manifest() -> dict:
    return json.loads(MANIFEST_PATH.read_text(encoding="utf-8"))


def release_asset_name(rel_path: str) -> str:
    return rel_path.replace("/", "__")


def cmd_audit(_args: argparse.Namespace) -> int:
    manifest = load_manifest()
    threshold = manifest["policy"]["max_new_file_bytes"]
    tracked = subprocess.check_output(["git", "ls-files"], cwd=REPO_ROOT).decode().splitlines()
    total = 0
    count = 0
    for rel in tracked:
        full = REPO_ROOT / rel
        if full.is_file():
            sz = full.stat().st_size
            if sz >= threshold:
                total += sz
                count += 1
                print(f"{sz / (1024 * 1024):7.2f} MiB  {rel}")
    print(f"\nTotal tracked files >= {threshold // (1024 * 1024)} MiB: {count} ({total / (1024 * 1024):.2f} MiB)")
    print(
        "\nRecommended GitHub Release migration flow:\n"
        "  1. python3 scripts/manage_large_assets.py export-bundle --out /tmp/autonomy-assets\n"
        "  2. gh release create assets-v0.4.0 /tmp/autonomy-assets/* --title 'Binary Assets v0.4.0'\n"
        "  3. Untrack migrated files & clean history with git-filter-repo (requires force-push coordination)."
    )
    return 0


def cmd_verify(_args: argparse.Namespace) -> int:
    manifest = load_manifest()
    ok = True
    for entry in manifest["assets"]:
        full = REPO_ROOT / entry["path"]
        if not full.is_file():
            print(f"MISSING  {entry['path']}")
            continue
        actual = sha256_file(full)
        if actual != entry["sha256"]:
            print(f"MISMATCH {entry['path']} (expected {entry['sha256'][:12]}, got {actual[:12]})")
            ok = False
        else:
            print(f"OK       {entry['path']}")
    return 0 if ok else 1


def cmd_export_bundle(args: argparse.Namespace) -> int:
    manifest = load_manifest()
    out_dir = Path(args.out).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    exported = 0
    for entry in manifest["assets"]:
        src = REPO_ROOT / entry["path"]
        if not src.is_file():
            continue
        dst = out_dir / release_asset_name(entry["path"])
        shutil.copy2(src, dst)
        exported += 1
    shutil.copy2(MANIFEST_PATH, out_dir / "large_assets_manifest.json")
    print(f"Exported {exported} assets + manifest to {out_dir}")
    return 0


def cmd_fetch(args: argparse.Namespace) -> int:
    manifest = load_manifest()
    base_url = (
        args.base_url
        or os.environ.get(manifest["policy"]["release_base_url_env"])
        or manifest["policy"]["default_release_base_url"]
    ).rstrip("/")
    for entry in manifest["assets"]:
        if args.category and entry.get("category") != args.category:
            continue
        dst = REPO_ROOT / entry["path"]
        if dst.is_file() and sha256_file(dst) == entry["sha256"]:
            print(f"SKIP (verified) {entry['path']}")
            continue
        url = f"{base_url}/{release_asset_name(entry['path'])}"
        dst.parent.mkdir(parents=True, exist_ok=True)
        print(f"FETCH {url} -> {entry['path']}")
        tmp = dst.with_suffix(dst.suffix + ".part")
        urllib.request.urlretrieve(url, tmp)
        digest = sha256_file(tmp)
        if digest != entry["sha256"]:
            tmp.unlink(missing_ok=True)
            print(
                f"ERROR: SHA-256 mismatch for {entry['path']} "
                f"(expected {entry['sha256']}, got {digest})",
                file=sys.stderr,
            )
            return 1
        tmp.replace(dst)
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("audit", help="List tracked files >= 5 MiB and show migration steps.")
    sub.add_parser("verify", help="Verify SHA-256 checksums of present manifest assets.")
    exp = sub.add_parser("export-bundle", help="Copy present manifest assets into a flat upload dir.")
    exp.add_argument("--out", required=True, help="Output directory for release artifacts.")
    fet = sub.add_parser("fetch", help="Download missing manifest assets from GitHub Releases.")
    fet.add_argument("--base-url", default="", help="Override asset release base URL.")
    fet.add_argument("--category", default="", help="Only fetch assets in this category.")
    args = parser.parse_args()
    return {
        "audit": cmd_audit,
        "verify": cmd_verify,
        "export-bundle": cmd_export_bundle,
        "fetch": cmd_fetch,
    }[args.command](args)


if __name__ == "__main__":
    sys.exit(main())
