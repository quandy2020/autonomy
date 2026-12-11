#!/usr/bin/env bash
# Documentation gate: structure, numbering, counted facts, and a warning-free
# Sphinx build.
#
# Usage:  bash docs/tools/check_docs.sh [source-dir]
# Exit:   0 clean, non-zero on the first failing stage.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SRC="${1:-$ROOT/docs/source}"

echo "[1/6] structure (headings, size, fences, links, tables)"
python3 "$ROOT/docs/tools/doc_lint.py" "$SRC" --quiet

echo "[2/6] numbering contract"
python3 "$ROOT/docs/tools/doc_numbering_check.py" "$SRC"

echo "[3/6] counted facts, paths, flags, inert claims"
python3 "$ROOT/docs/tools/audit_counts.py"
python3 "$ROOT/docs/tools/audit_counts.py" --verify-presets
python3 "$ROOT/docs/tools/audit_param_names.py"
python3 "$ROOT/docs/tools/audit_cli_usage.py"
python3 "$ROOT/docs/tools/audit_terms.py"
python3 "$ROOT/docs/tools/audit_symbols.py"
python3 "$ROOT/docs/tools/audit_flow.py"
python3 "$ROOT/docs/tools/audit_channels.py"
python3 "$ROOT/docs/tools/audit_flags.py"
python3 "$ROOT/docs/tools/audit_consistency.py"
python3 "$ROOT/docs/tools/audit_inert_claims.py"
python3 "$ROOT/docs/tools/audit_references.py" --strict

echo "[4/6] generated pages are current"
python3 "$ROOT/docs/tools/gen_automsgs_fields.py" --check
python3 "$ROOT/docs/tools/gen_fact_audit.py" --check
python3 "$ROOT/docs/tools/gen_algorithm_map.py" --check

echo "[5/6] sphinx build (-W: warnings are errors)"
if ! python3 -c "import sphinx" >/dev/null 2>&1; then
  echo "sphinx is not installed; skipping the build stage" >&2
  echo "  pip install -r $ROOT/docs/requirements.txt" >&2
  exit 0
fi
OUT="$(mktemp -d)"
python3 -m sphinx -W -q -b html "$SRC" "$OUT"
echo "docs ok (html in $OUT)"

echo "[6/6] material for mkdocs (second renderer, optional)"
MKDOCS_DEPS="${MKDOCS_DEPS:-/tmp/mkdeps}"
if ! PYTHONPATH="$MKDOCS_DEPS" python3 -c "import mkdocs" >/dev/null 2>&1; then
  echo "mkdocs-material is not installed; skipping the Material build" >&2
  echo "  pip install --target $MKDOCS_DEPS mkdocs-material mkdocs-glightbox" >&2
  exit 0
fi
NO_MKDOCS_2_WARNING=1 PYTHONPATH="$MKDOCS_DEPS" python3 "$ROOT/docs/tools/mkdocs_build.py" | tail -3
