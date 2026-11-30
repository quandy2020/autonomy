#!/usr/bin/env bash
# Thin wrapper: prefer scripts/run.py.
set -euo pipefail
AUTOSIM="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PY=/usr/bin/python3
[[ -x /opt/venv/bin/python3 ]] && PY=/opt/venv/bin/python3
exec "${PY}" "${AUTOSIM}/scripts/run.py" "$@"
