#!/usr/bin/env python3
# Copyright 2026 The Openbot Authors (duyongquan)
#
# Stop the current autosim / teleop instance.
#   python3 src/autonomy/autosim/scripts/stop.py

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path


def _load_run():
    path = Path(__file__).resolve().with_name("run.py")
    spec = importlib.util.spec_from_file_location("autosim_scripts_run", path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def main() -> int:
    return _load_run().stop_autosim()


if __name__ == "__main__":
    raise SystemExit(main())
