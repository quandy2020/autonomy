#!/usr/bin/env bash
# Run incremental clang-tidy using the root .clang-tidy configuration and a
# CMake compile_commands.json database.
#
# Usage:
#   ./scripts/run_clang_tidy.sh [build_dir] [file1.cpp file2.cpp ...]
#
# If no files are passed, inspects modified C++ translation units in git diff
# against origin/main (or HEAD~1 when origin/main is unavailable) that exist in
# compile_commands.json.

set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${1:-${REPO_ROOT}/build/autonomy-minimal}"
if [[ $# -gt 0 ]]; then
  shift
fi

COMPDB="${BUILD_DIR}/compile_commands.json"
if [[ ! -f "${COMPDB}" ]]; then
  echo "error: missing ${COMPDB}" >&2
  echo "hint: configure with -DCMAKE_EXPORT_COMPILE_COMMANDS=ON first." >&2
  exit 2
fi

CLANG_TIDY_BIN="${CLANG_TIDY:-$(command -v clang-tidy || true)}"
if [[ -z "${CLANG_TIDY_BIN}" ]]; then
  echo "error: clang-tidy not found in PATH (set CLANG_TIDY=...)" >&2
  exit 2
fi

declare -a TARGET_FILES=()
if [[ $# -gt 0 ]]; then
  for arg in "$@"; do
    TARGET_FILES+=("$(python3 -c 'import os,sys; print(os.path.realpath(sys.argv[1]))' "${arg}")")
  done
else
  BASE_REF="${CLANG_TIDY_BASE_REF:-}"
  if [[ -z "${BASE_REF}" ]]; then
    if git -C "${REPO_ROOT}" rev-parse --verify origin/main >/dev/null 2>&1; then
      BASE_REF="origin/main...HEAD"
    else
      BASE_REF="HEAD~1...HEAD"
    fi
  fi
  while IFS= read -r rel; do
    [[ -n "${rel}" ]] || continue
    TARGET_FILES+=("${REPO_ROOT}/${rel}")
  done < <(
    git -C "${REPO_ROOT}" diff --name-only --diff-filter=ACMR "${BASE_REF}" \
      -- '*.cpp' '*.cc' '*.cxx' \
      | grep -Ev '(thirdparty|third_party)/' || true
  )
fi

if [[ "${#TARGET_FILES[@]}" -eq 0 ]]; then
  echo "[clang-tidy] No candidate C++ translation units to check."
  exit 0
fi

# Filter to files actually registered in compile_commands.json.
mapfile -t IN_COMPDB < <(
  python3 - "${COMPDB}" "${TARGET_FILES[@]}" <<'PY'
import json, os, sys
compdb = json.load(open(sys.argv[1], encoding="utf-8"))
known = {os.path.realpath(entry["file"]) for entry in compdb if "file" in entry}
for path in sys.argv[2:]:
    rp = os.path.realpath(path)
    if rp in known and os.path.isfile(rp):
        print(rp)
PY
)

if [[ "${#IN_COMPDB[@]}" -eq 0 ]]; then
  echo "[clang-tidy] None of the modified C++ files belong to ${COMPDB}; skipping."
  exit 0
fi

echo "[clang-tidy] Checking ${#IN_COMPDB[@]} translation unit(s) against ${COMPDB}..."
status=0
for src in "${IN_COMPDB[@]}"; do
  echo "  -> ${src#${REPO_ROOT}/}"
  if ! "${CLANG_TIDY_BIN}" -p "${BUILD_DIR}" --config-file="${REPO_ROOT}/.clang-tidy" "${src}"; then
    status=1
  fi
done
exit "${status}"
