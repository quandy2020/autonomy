#!/usr/bin/env python3
# Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
# Licensed under the Apache License, Version 2.0.
"""End-to-end smoke check for cloud training and real closed-loop rollout evaluation."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
from pathlib import Path


def main() -> int:
    root = Path(__file__).resolve().parents[1]
    train_script = root / "policies" / "train_lerobot.py"
    perc_script = root / "perception" / "train_perception.py"
    eval_script = root / "eval" / "eval_policy.py"

    with tempfile.TemporaryDirectory(prefix="autoloop_e2e_") as tmp:
        tmp_path = Path(tmp)
        ds_dir = tmp_path / "dataset"
        (ds_dir / "meta").mkdir(parents=True)
        (ds_dir / "data" / "chunk-000").mkdir(parents=True)

        (ds_dir / "meta" / "info.json").write_text(
            json.dumps(
                {
                    "codebase_version": "v2.1",
                    "dataset_id": "ds_smoke",
                    "total_episodes": 1,
                    "total_frames": 6,
                }
            ),
            encoding="utf-8",
        )
        (ds_dir / "meta" / "episodes.jsonl").write_text(
            json.dumps(
                {
                    "episode_index": 0,
                    "episode_id": "ep_smoke_1",
                    "robot_id": "robot_01",
                    "content_sha256": "a" * 64,
                    "length": 6,
                }
            )
            + "\n",
            encoding="utf-8",
        )
        # Forward driving demonstration toward x = 2.0m along y = 0.0m.
        rows = [
            {"observation.state": [0.0, 0.0, 0.0, 0.5, 0.0], "action": [0.6, 0.0]},
            {"observation.state": [0.4, 0.0, 0.0, 0.6, 0.0], "action": [0.6, 0.0]},
            {"observation.state": [0.8, 0.0, 0.0, 0.6, 0.0], "action": [0.6, 0.0]},
            {"observation.state": [1.2, 0.0, 0.0, 0.6, 0.0], "action": [0.5, 0.0]},
            {"observation.state": [1.6, 0.0, 0.0, 0.5, 0.0], "action": [0.4, 0.0]},
            {"observation.state": [1.9, 0.0, 0.0, 0.3, 0.0], "action": [0.2, 0.0]},
        ]
        (ds_dir / "data" / "chunk-000" / "episode_000000.jsonl").write_text(
            "\n".join(json.dumps(r) for r in rows) + "\n", encoding="utf-8"
        )

        out_dir = tmp_path / "ckpt"
        subprocess.run(
            [
                sys.executable,
                str(train_script),
                "--dataset",
                str(ds_dir),
                "--out",
                str(out_dir),
                "--epochs",
                "80",
                "--seed",
                "42",
            ],
            check=True,
        )
        metrics = json.loads((out_dir / "metrics.json").read_text(encoding="utf-8"))
        assert len(metrics["model_sha256"]) == 64
        assert metrics["training_samples"] == 6

        scenes = tmp_path / "scenes.jsonl"
        scenes.write_text(
            json.dumps(
                {
                    "scene_id": "corridor_rollout_1",
                    "start": [0.0, 0.0, 0.0],
                    "goal": [2.0, 0.0],
                    "obstacles": [{"x": 1.0, "y": 1.5, "radius_m": 0.3}],
                    "baseline_success": True,
                }
            )
            + "\n"
            + json.dumps(
                {
                    "scene_id": "regression_summary_2",
                    "baseline_success": False,
                    "candidate_success": True,
                }
            )
            + "\n",
            encoding="utf-8",
        )
        report_path = tmp_path / "eval_report.json"
        subprocess.run(
            [
                sys.executable,
                str(eval_script),
                "--checkpoint",
                str(out_dir / "model.bin"),
                "--scenes",
                str(scenes),
                "--out",
                str(report_path),
                "--max-regression",
                "0.0",
            ],
            check=True,
        )
        report = json.loads(report_path.read_text(encoding="utf-8"))
        assert report["gate_passed"] is True
        assert report["rollout_evaluated"] == 1
        assert report["collisions"] == 0
        assert report["model_sha256"] == metrics["model_sha256"]

        perc_out = tmp_path / "perc_ckpt"
        subprocess.run(
            [
                sys.executable,
                str(perc_script),
                "--dataset",
                str(ds_dir),
                "--out",
                str(perc_out),
                "--epochs",
                "30",
                "--seed",
                "42",
            ],
            check=True,
        )
        pmetrics = json.loads((perc_out / "metrics.json").read_text(encoding="utf-8"))
        assert len(pmetrics["model_sha256"]) == 64
        assert pmetrics["training_samples"] == 6
        assert pmetrics["accuracy"] >= 0.5

        print(
            "E2E_CHECK_OK",
            json.dumps(
                {
                    "backend": metrics["backend"],
                    "loss": metrics["final_loss"],
                    "rollout_evaluated": report["rollout_evaluated"],
                    "perception_acc": pmetrics["accuracy"],
                }
            ),
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
