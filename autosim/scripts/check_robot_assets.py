#!/usr/bin/env python3
# Copyright 2026 The Openbot Authors (duyongquan)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Audit shipped robot assets against their ``source.json`` manifests.

Every robot folder records where its meshes came from (repository + revision
or an upstream path) and a SHA-256 per converted file.  A stale hash means the
mesh on disk no longer matches the provenance note; a missing file means the
URDF will draw an empty link.  Both are caught here, plus URDF meshes that are
not tracked in the manifest.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import re
import sys
from dataclasses import dataclass
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from autosim.robot.urdf import mesh_references, missing_meshes


_REVISION = re.compile(r"^[0-9a-f]{7,40}$")


@dataclass(frozen=True)
class Finding:
    """One audit result; ``level`` is ``error`` or ``warn``."""

    profile: str
    level: str
    message: str


def robot_folders(root: Path) -> list[Path]:
    """Folders under ``robot/`` that ship a ``source.json``."""
    return sorted(
        path.parent for path in (root / "robot").glob("*/source.json")
    )


def sha256(path: Path) -> str:
    """Streaming digest, so multi-megabyte GLBs do not load into memory."""
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def audit_robot(folder: Path, *, hashes: bool = True) -> list[Finding]:
    """Check one robot folder; returns every finding."""
    profile = folder.name
    findings: list[Finding] = []
    manifest_path = folder / "source.json"
    try:
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        return [Finding(profile, "error", f"source.json unreadable: {exc}")]
    if not isinstance(manifest, dict):
        return [Finding(profile, "error", "source.json must be an object")]

    repository = str(manifest.get("repository") or "").strip()
    revision = str(manifest.get("revision") or "").strip()
    upstream = str(manifest.get("upstream") or "").strip()
    if not (repository or upstream):
        findings.append(
            Finding(profile, "error", "manifest needs repository or upstream")
        )
    if revision and not _REVISION.match(revision):
        findings.append(Finding(profile, "error", f"bad revision: {revision}"))

    files = manifest.get("files")
    if not isinstance(files, dict):
        return findings + [Finding(profile, "error", "files must be an object")]
    tracked: set[str] = set()
    for relative, entry in sorted(files.items()):
        if not isinstance(entry, dict):
            findings.append(Finding(profile, "error", f"{relative}: entry not an object"))
            continue
        tracked.add(Path(relative).as_posix())
        path = folder / relative
        if not path.is_file():
            findings.append(Finding(profile, "error", f"missing file: {relative}"))
            continue
        expected = str(entry.get("sha256") or "").strip()
        if not expected:
            findings.append(Finding(profile, "error", f"{relative}: sha256 missing"))
        elif hashes and sha256(path) != expected:
            findings.append(Finding(profile, "error", f"{relative}: sha256 mismatch"))
        fmt = str(entry.get("format") or "").strip().lower()
        if fmt and not relative.lower().endswith(f".{fmt}"):
            findings.append(
                Finding(profile, "error", f"{relative}: format={fmt} but extension differs")
            )

    urdf = folder / f"{profile}.urdf"
    if not urdf.is_file():
        findings.append(Finding(profile, "error", f"{urdf.name} missing"))
        return findings
    missing = missing_meshes(urdf)
    if missing:
        findings.append(
            Finding(profile, "error", "URDF references missing meshes: " + ", ".join(missing[:5]))
        )
    for _raw, resolved in mesh_references(urdf):
        try:
            relative = resolved.relative_to(folder).as_posix()
        except ValueError:
            continue
        if relative not in tracked:
            findings.append(
                Finding(profile, "error", f"URDF mesh not in manifest: {relative}")
            )
    inventory = {
        path.relative_to(folder).as_posix()
        for path in folder.rglob("*")
        if path.is_file() and path.suffix.lower() in (".glb", ".stl", ".dae", ".obj")
    }
    for extra in sorted(inventory - tracked):
        findings.append(Finding(profile, "warn", f"untracked asset: {extra}"))
    return findings


def audit(root: Path, *, hashes: bool = True) -> list[Finding]:
    """Audit every robot folder under ``root``."""
    findings: list[Finding] = []
    for folder in robot_folders(root):
        findings.extend(audit_robot(folder, hashes=hashes))
    return findings


def main(argv: list[str] | None = None) -> int:
    """Entry point; prints findings and a per-robot summary."""
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=root)
    parser.add_argument("--profile", action="append")
    parser.add_argument("--no-hashes", action="store_true")
    args = parser.parse_args(argv)
    base = args.root.resolve()
    folders = robot_folders(base)
    if args.profile:
        folders = [folder for folder in folders if folder.name in set(args.profile)]
    findings = [
        finding
        for folder in folders
        for finding in audit_robot(folder, hashes=not args.no_hashes)
    ]
    for finding in findings:
        print(f"{finding.level:5} {finding.profile}: {finding.message}")
    errors = sum(1 for finding in findings if finding.level == "error")
    warns = len(findings) - errors
    print(f"{len(folders)} robots, {errors} errors, {warns} warnings")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
