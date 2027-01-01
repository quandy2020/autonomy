#!/usr/bin/env python3
"""Repository hygiene, license boundary, and quality gate checker.

Runs in CI (.github/workflows/ci.yml) and locally via pre-commit or CLI:
  python3 scripts/check_repo_hygiene.py
  python3 scripts/check_repo_hygiene.py --staged
"""

from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
MANIFEST_PATH = REPO_ROOT / "scripts" / "large_assets_manifest.json"
MAX_NEW_FILE_BYTES = 5 * 1024 * 1024  # 5 MiB

# Only these opt-in directories may contain GPLv3 source files.
ALLOWED_GPL_PREFIXES = (
    "autonomy/localization/atlas/",
    "autonomy/localization/argus/argus/frontend/visual/",
    "autonomy/localization/argus/thirdparty/orb_slam3/",
)

FORBIDDEN_PATH_PATTERNS = (
    re.compile(r"(^|/)\.superpowers(/|$)"),
    re.compile(r"(^|/)\.DS_Store$"),
    re.compile(r"(^|/)\._"),
    re.compile(r"(^|/)Thumbs\.db$"),
    re.compile(r"(^|/)\.last-(token|port)$"),
    re.compile(r"\.pid$"),
    re.compile(r"\.(INFO|WARNING|ERROR|FATAL)(\.|$)"),
)

GPL_LICENSE_HEADER_RE = re.compile(
    r"(GNU General Public License|"
    r"GNU Lesser General Public License|"
    r"GNU Affero General Public License|"
    r"terms of the\s+(?:GNU\s+)?(?:A|L)?GPL|"
    r"Licensed under[^.\n]*\b(?:A|L)?GPLv?[23]\b)",
    re.IGNORECASE,
)

SOURCE_EXTS = {".c", ".cc", ".cpp", ".cxx", ".h", ".hpp", ".hh", ".py"}
CPP_EXTS = {".cc", ".cpp", ".cxx", ".h", ".hpp", ".hh"}
CPP20_REMOVED_RE = re.compile(r"\bstd::result_of\s*<")


def git_files(staged_only: bool) -> list[str]:
    if staged_only:
        cmd = ["git", "diff", "--cached", "--name-only", "--diff-filter=ACMR"]
    else:
        cmd = ["git", "ls-files"]
    out = subprocess.check_output(cmd, cwd=REPO_ROOT).decode("utf-8", errors="replace")
    return [line.strip() for line in out.splitlines() if line.strip()]


def load_large_asset_allowlist() -> set[str]:
    if not MANIFEST_PATH.is_file():
        return set()
    data = json.loads(MANIFEST_PATH.read_text(encoding="utf-8"))
    return {entry["path"] for entry in data.get("assets", [])}


def check_gpl_cmake_defaults(errors: list[str]) -> None:
    root_cmake = (REPO_ROOT / "CMakeLists.txt").read_text(encoding="utf-8")
    if not re.search(
        r'option\(\s*AUTONOMY_ENABLE_GPL_SLAM\s+"[^"]*"\s+OFF\s*\)',
        root_cmake,
        re.DOTALL,
    ):
        errors.append(
            "CMakeLists.txt must declare option(AUTONOMY_ENABLE_GPL_SLAM ... OFF) "
            "so default builds stay Apache-2.0 clean."
        )

    argus_cmake_path = REPO_ROOT / "autonomy" / "localization" / "argus" / "CMakeLists.txt"
    if argus_cmake_path.is_file():
        argus_cmake = argus_cmake_path.read_text(encoding="utf-8")
        if not re.search(
            r'option\(\s*ARGUS_BUILD_VISUAL_SLAM\s+"[^"]*"\s+OFF\s*\)',
            argus_cmake,
            re.DOTALL,
        ):
            errors.append(
                "autonomy/localization/argus/CMakeLists.txt must default "
                "ARGUS_BUILD_VISUAL_SLAM to OFF."
            )


def check_forbidden_paths(files: list[str], errors: list[str]) -> None:
    for rel in files:
        for pat in FORBIDDEN_PATH_PATTERNS:
            if pat.search(rel):
                errors.append(f"Forbidden runtime/OS artifact tracked in git: {rel}")
                break


_WINDOWS_INVALID_PATH_CHARS = re.compile(r'[<>:"|?*\x00-\x1f]')


def check_portable_paths(files: list[str], errors: list[str]) -> None:
    """Reject paths that cannot be checked out on Windows runners (e.g. ``:``)."""
    for rel in files:
        if _WINDOWS_INVALID_PATH_CHARS.search(rel):
            errors.append(f"Path is not portable to Windows checkouts: {rel}")


def check_gpl_isolation(files: list[str], errors: list[str]) -> None:
    for rel in files:
        if rel == "scripts/check_repo_hygiene.py":
            continue
        p = Path(rel)
        if p.suffix.lower() not in SOURCE_EXTS:
            continue
        if any(rel.startswith(prefix) for prefix in ALLOWED_GPL_PREFIXES):
            continue
        if "thirdparty/" in rel.lower() or "third_party/" in rel.lower():
            continue
        full = REPO_ROOT / rel
        if not full.is_file():
            continue
        try:
            head = full.read_text(encoding="utf-8", errors="ignore")[:1500]
        except OSError:
            continue
        if GPL_LICENSE_HEADER_RE.search(head):
            errors.append(
                f"Copyleft license header outside opt-in GPL directories: {rel}"
            )


def check_large_files(files: list[str], errors: list[str]) -> None:
    allowlist = load_large_asset_allowlist()
    for rel in files:
        full = REPO_ROOT / rel
        if not full.is_file():
            continue
        size = full.stat().st_size
        if size >= MAX_NEW_FILE_BYTES and rel not in allowlist:
            mb = size / (1024 * 1024)
            errors.append(
                f"File exceeds 5 MiB limit ({mb:.2f} MiB) and is not in "
                f"scripts/large_assets_manifest.json: {rel}. "
                "Host binary assets in GitHub Releases or object storage instead."
            )


def load_submodule_paths() -> list[str]:
    gitmodules = REPO_ROOT / ".gitmodules"
    if not gitmodules.is_file():
        return []
    paths: list[str] = []
    for line in gitmodules.read_text(encoding="utf-8", errors="ignore").splitlines():
        m = re.match(r"^\s*path\s*=\s*(.+?)\s*$", line)
        if m:
            paths.append(m.group(1).strip().strip("/"))
    return paths


def check_readme_links(errors: list[str]) -> None:
    readme = REPO_ROOT / "README.md"
    if not readme.is_file():
        return
    submodules = load_submodule_paths()
    text = readme.read_text(encoding="utf-8")
    for m in re.finditer(r"\[[^\]]*\]\(([^)#\s]+)", text):
        target = m.group(1)
        if target.startswith(("http://", "https://", "mailto:", "#")):
            continue
        norm = target.lstrip("./")
        in_uninit_submodule = any(
            (norm == sub or norm.startswith(sub + "/"))
            and not (REPO_ROOT / sub / ".git").exists()
            for sub in submodules
        )
        if in_uninit_submodule:
            continue
        resolved = (REPO_ROOT / target).resolve()
        if not resolved.exists():
            errors.append(f"Broken local link in README.md: {target}")


def check_cpp20_compat(files: list[str], errors: list[str]) -> None:
    for rel in files:
        if Path(rel).suffix.lower() not in CPP_EXTS:
            continue
        if "thirdparty/" in rel.lower() or "third_party/" in rel.lower():
            continue
        full = REPO_ROOT / rel
        if not full.is_file():
            continue
        try:
            text = full.read_text(encoding="utf-8", errors="ignore")
        except OSError:
            continue
        if CPP20_REMOVED_RE.search(text):
            errors.append(
                f"C++20-removed std::result_of used in {rel}; use std::invoke_result_t instead."
            )


def check_package_xmls(files: list[str], errors: list[str]) -> None:
    for rel in files:
        if os.path.basename(rel) != "package.xml":
            continue
        full = REPO_ROOT / rel
        if not full.is_file():
            continue
        try:
            ET.parse(full)
        except ET.ParseError as exc:
            errors.append(f"Invalid XML in {rel}: {exc}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--staged",
        action="store_true",
        help="Inspect only git-staged files (for pre-commit).",
    )
    args = parser.parse_args()

    files = git_files(staged_only=args.staged)
    errors: list[str] = []

    check_gpl_cmake_defaults(errors)
    check_forbidden_paths(files, errors)
    check_portable_paths(files, errors)
    check_gpl_isolation(files, errors)
    check_cpp20_compat(files, errors)
    check_large_files(files, errors)
    if not args.staged or "README.md" in files:
        check_readme_links(errors)
    check_package_xmls(files, errors)

    if errors:
        print(f"Repository hygiene check FAILED ({len(errors)} issue(s)):", file=sys.stderr)
        for item in errors:
            print(f"  - {item}", file=sys.stderr)
        return 1

    scope = f"{len(files)} staged" if args.staged else f"{len(files)} tracked"
    print(f"Repository hygiene check PASSED ({scope} files).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
