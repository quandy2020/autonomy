#!/usr/bin/env python3
# Copyright 2026 The Openbot Authors (duyongquan)
#
# Keyboard teleop for a running autosim instance.
#   python3 src/autonomy/autosim/scripts/teleop.py --backend habitat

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


def main(argv=None) -> int:
    run = _load_run()
    args = run.parse_args(argv)
    sim_argv, backend, _config = run.build_autosim_argv(args)
    python = run.setup_runtime(backend)
    run.exec_python(
        python,
        [
            "-c",
            "import sys; from autosim.bridge.teleop import Teleop; "
            "Teleop.main(sys.argv[1:])",
            *sim_argv,
        ],
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
