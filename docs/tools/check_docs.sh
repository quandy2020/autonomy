#!/usr/bin/env bash
# Documentation gate: structure, numbering, counted facts, and a warning-free
# Sphinx build.
#
# Usage:  bash docs/tools/check_docs.sh [source-dir]
# Exit:   0 clean, non-zero on the first failing stage.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SRC="${1:-$ROOT/docs/source}"

echo "[1/7] structure (headings, size, fences, links, tables)"
python3 "$ROOT/docs/tools/doc_lint.py" "$SRC" --quiet

echo "[2/7] numbering contract"
python3 "$ROOT/docs/tools/doc_numbering_check.py" "$SRC"

echo "[3/7] counted facts, paths, flags, usage, inert claims"
python3 "$ROOT/docs/tools/audit_counts.py"
python3 "$ROOT/docs/tools/audit_counts.py" --verify-presets
python3 "$ROOT/docs/tools/audit_param_names.py"
python3 "$ROOT/docs/tools/audit_cli_usage.py"
python3 "$ROOT/docs/tools/audit_terms.py"
python3 "$ROOT/docs/tools/audit_symbols.py"
python3 "$ROOT/docs/tools/audit_channels.py"
python3 "$ROOT/docs/tools/audit_flags.py"
python3 "$ROOT/docs/tools/audit_consistency.py"
python3 "$ROOT/docs/tools/audit_inert_claims.py"
python3 "$ROOT/docs/tools/audit_usage.py" "$SRC"
python3 "$ROOT/docs/tools/audit_layout.py" "$SRC"
python3 "$ROOT/docs/tools/audit_references.py" --strict

echo "[4/7] generated pages are current"
python3 "$ROOT/docs/tools/gen_automsgs_fields.py" --check
python3 "$ROOT/docs/tools/gen_fact_audit.py" --check
python3 "$ROOT/docs/tools/gen_algorithm_map.py" --check
python3 "$ROOT/docs/tools/gen_param_index.py" --check
python3 "$ROOT/docs/tools/gen_reading_path_svg.py" --check
python3 "$ROOT/docs/tools/gen_comm_figures.py" --check
python3 "$ROOT/docs/tools/gen_chapter_figures.py" --check
python3 "$ROOT/docs/tools/gen_build_figures.py" --check
python3 "$ROOT/docs/tools/gen_start_figures.py" --check

echo "[5/7] sphinx build (-W: warnings are errors)"
if ! python3 -c "import sphinx" >/dev/null 2>&1; then
  echo "sphinx is not installed; skipping the build stage" >&2
  echo "  pip install -r $ROOT/docs/requirements.txt" >&2
  exit 0
fi
OUT="$(mktemp -d)"
cleanup_docs_html() {
  if [ "${KEEP_DOCS_HTML:-0}" != "1" ]; then
    rm -rf "$OUT"
  fi
}
trap cleanup_docs_html EXIT
python3 -m sphinx -W -q -b html "$SRC" "$OUT"
echo "docs ok (html in $OUT; set KEEP_DOCS_HTML=1 to keep it)"

echo "[6/7] C++ examples (standalone blocks)"
python3 "$ROOT/docs/tools/audit_cpp_snippets.py"

echo "[7/7] material for mkdocs (second renderer, optional)"
MKDOCS_DEPS="${MKDOCS_DEPS:-/tmp/mkdeps}"
if ! PYTHONPATH="$MKDOCS_DEPS" python3 -c "import mkdocs" >/dev/null 2>&1; then
  echo "mkdocs-material is not installed; skipping the Material build" >&2
  echo "  pip install --target $MKDOCS_DEPS mkdocs-material mkdocs-glightbox" >&2
  exit 0
fi
NO_MKDOCS_2_WARNING=1 PYTHONPATH="$MKDOCS_DEPS" python3 "$ROOT/docs/tools/mkdocs_build.py" | tail -3
