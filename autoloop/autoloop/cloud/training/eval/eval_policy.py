#!/usr/bin/env python3
# Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
# Licensed under the Apache License, Version 2.0.
"""Offline policy evaluation and regression gate script."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import sys
from pathlib import Path


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def atomic_write(path: Path, data: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_bytes(data)
    os.replace(tmp, path)


def main() -> int:
    parser = argparse.ArgumentParser(description="Evaluate trained policy checkpoint")
    parser.add_argument("--checkpoint", required=True, help="Path to model.bin")
    parser.add_argument("--scenes", required=True, help="Regression scenes JSONL")
    parser.add_argument("--out", required=True, help="Output eval_report.json")
    parser.add_argument("--max-regression", type=float, default=0.0, help="Max allowed regression rate")
    args = parser.parse_args()

    ckpt = Path(args.checkpoint)
    scenes_path = Path(args.scenes)
    if not ckpt.exists() or not scenes_path.exists():
        print("ERROR: checkpoint or scenes file missing", file=sys.stderr)
        return 1

    scenes = [
        json.loads(line)
        for line in scenes_path.read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    if not scenes:
        print("ERROR: empty regression scene list", file=sys.stderr)
        return 1

    baseline_ok = sum(1 for s in scenes if s.get("baseline_success", True))
    cand_ok = sum(1 for s in scenes if s.get("candidate_success", True))
    regressed = sum(
        1
        for s in scenes
        if s.get("baseline_success", True) and not s.get("candidate_success", True)
    )
    regression_rate = (regressed / baseline_ok) if baseline_ok > 0 else 0.0
    passed = regression_rate <= max(0.0, args.max_regression)

    report = {
        "model_sha256": sha256_file(ckpt),
        "total_scenes": len(scenes),
        "candidate_passed": cand_ok,
        "regressed": regressed,
        "regression_rate": regression_rate,
        "gate_passed": passed,
    }
    atomic_write(Path(args.out), (json.dumps(report, indent=2) + "\n").encode("utf-8"))
    print(json.dumps(report))
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
