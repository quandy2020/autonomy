#!/usr/bin/env bash
# Documentation gate: structure, numbering, and a warning-free Sphinx build.
#
# Usage:  bash docs/tools/check_docs.sh [source-dir]
# Exit:   0 clean, non-zero on the first failing stage.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SRC="${1:-$ROOT/docs/source}"

echo "[1/3] structure (headings, size, fences, links, tables)"
python3 "$ROOT/docs/tools/doc_lint.py" "$SRC" --quiet

echo "[2/3] numbering contract"
python3 "$ROOT/docs/tools/doc_numbering_check.py" "$SRC"

echo "[3/3] sphinx build (-W: warnings are errors)"
if ! python3 -c "import sphinx" >/dev/null 2>&1; then
  echo "sphinx is not installed; skipping the build stage" >&2
  echo "  pip install -r $ROOT/docs/requirements.txt" >&2
  exit 0
fi
OUT="$(mktemp -d)"
python3 -m sphinx -W -q -b html "$SRC" "$OUT"
echo "docs ok (html in $OUT)"
