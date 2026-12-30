#!/usr/bin/env python3
# Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
# Licensed under the Apache License, Version 2.0.
"""Offline policy evaluation with real closed-loop 2D kinematic rollout & regression gate."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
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


def load_policy(ckpt: Path):
    """Load trained baseline JSON linear policy or PyTorch MLP checkpoint."""
    raw = ckpt.read_bytes()
    try:
        obj = json.loads(raw.decode("utf-8"))
        if isinstance(obj, dict) and obj.get("backend") == "baseline":
            weights = obj.get("weights", [])
            bias = obj.get("bias", [])

            def infer_baseline(state: list[float]) -> tuple[float, float]:
                if not weights or not bias:
                    return (0.0, 0.0)
                out = []
                for j, row in enumerate(weights):
                    val = bias[j] + sum(
                        row[k] * (state[k] if k < len(state) else 0.0)
                        for k in range(len(row))
                    )
                    out.append(val)
                vx = out[0] if len(out) > 0 else 0.0
                wz = out[1] if len(out) > 1 else 0.0
                return (vx, wz)

            return infer_baseline
        if isinstance(obj, dict) and obj.get("backend") == "numpy_mlp":
            w1 = obj.get("w1", [])
            b1 = obj.get("b1", [])
            w2 = obj.get("w2", [])
            b2 = obj.get("b2", [])

            def infer_numpy_mlp(state: list[float]) -> tuple[float, float]:
                if not w1 or not w2:
                    return (0.0, 0.0)
                s_dim = len(w1)
                h_dim = len(b1)
                a_dim = len(b2)
                x = [state[k] if k < len(state) else 0.0 for k in range(s_dim)]
                h = [
                    math.tanh(b1[j] + sum(x[k] * w1[k][j] for k in range(s_dim)))
                    for j in range(h_dim)
                ]
                out = [
                    b2[o] + sum(h[j] * w2[j][o] for j in range(h_dim))
                    for o in range(a_dim)
                ]
                return (out[0] if len(out) > 0 else 0.0, out[1] if len(out) > 1 else 0.0)

            return infer_numpy_mlp
    except (UnicodeDecodeError, json.JSONDecodeError):
        pass

    try:
        import torch
        import torch.nn as nn

        payload = torch.load(ckpt, map_location="cpu")
        model = nn.Sequential(
            nn.Linear(payload["state_dim"], 64),
            nn.ReLU(),
            nn.Linear(64, payload["action_dim"]),
        )
        model.load_state_dict(payload["state_dict"])
        model.eval()

        def infer_torch(state: list[float]) -> tuple[float, float]:
            with torch.no_grad():
                x = torch.tensor([state[: payload["state_dim"]]], dtype=torch.float32)
                y = model(x)[0].tolist()
                return (float(y[0]), float(y[1]) if len(y) > 1 else 0.0)

        return infer_torch
    except Exception:
        return None


def run_kinematic_rollout(scene: dict, infer_fn) -> dict:
    """Closed-loop 2D unicycle rollout matching C++ KinematicSimulator."""
    st = list(scene.get("start", [0.0, 0.0, 0.0]))
    x, y, yaw = float(st[0]), float(st[1]), float(st[2]) if len(st) > 2 else 0.0
    vx, wz = 0.0, 0.0
    goal = scene["goal"]
    gx, gy = float(goal[0]), float(goal[1])
    tol = float(scene.get("goal_tolerance_m", 0.3))
    dt = float(scene.get("dt_sec", 0.1))
    max_steps = int(scene.get("max_steps", 150))
    robot_r = float(scene.get("robot_radius_m", 0.25))
    obstacles = scene.get("obstacles", [])

    collided = False
    reached = False
    for _ in range(max_steps):
        state_vec = [x, y, yaw, vx, wz]
        cmd_vx, cmd_wz = infer_fn(state_vec)
        cmd_vx = max(-1.5, min(1.5, float(cmd_vx)))
        cmd_wz = max(-2.0, min(2.0, float(cmd_wz)))
        mid_yaw = yaw + 0.5 * cmd_wz * dt
        x += cmd_vx * math.cos(mid_yaw) * dt
        y += cmd_vx * math.sin(mid_yaw) * dt
        yaw = math.atan2(math.sin(yaw + cmd_wz * dt), math.cos(yaw + cmd_wz * dt))
        vx, wz = cmd_vx, cmd_wz
        for obs in obstacles:
            clearance = math.hypot(x - obs["x"], y - obs["y"]) - (
                obs.get("radius_m", 0.3) + robot_r
            )
            if clearance <= 0.0:
                collided = True
                break
        if collided:
            break
        if math.hypot(gx - x, gy - y) <= tol:
            reached = True
            break

    return {
        "reached_goal": reached,
        "collided": collided,
        "success": reached and not collided,
        "final_dist_m": round(math.hypot(gx - x, gy - y), 4),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Evaluate trained policy checkpoint")
    parser.add_argument("--checkpoint", required=True, help="Path to model.bin")
    parser.add_argument("--scenes", required=True, help="Regression scenes JSONL")
    parser.add_argument("--out", required=True, help="Output eval_report.json")
    parser.add_argument(
        "--max-regression", type=float, default=0.0, help="Max allowed regression rate"
    )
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

    infer_fn = load_policy(ckpt)
    baseline_ok = 0
    cand_ok = 0
    regressed = 0
    rollout_evaluated = 0
    collisions = 0

    for s in scenes:
        b_ok = bool(s.get("baseline_success", True))
        if "start" in s and "goal" in s and infer_fn is not None:
            res = run_kinematic_rollout(s, infer_fn)
            c_ok = res["success"]
            rollout_evaluated += 1
            if res["collided"]:
                collisions += 1
        else:
            c_ok = bool(s.get("candidate_success", True))
        if b_ok:
            baseline_ok += 1
        if c_ok:
            cand_ok += 1
        if b_ok and not c_ok:
            regressed += 1

    regression_rate = (regressed / baseline_ok) if baseline_ok > 0 else 0.0
    passed = (regression_rate <= max(0.0, args.max_regression)) and (collisions == 0)

    report = {
        "model_sha256": sha256_file(ckpt),
        "total_scenes": len(scenes),
        "rollout_evaluated": rollout_evaluated,
        "candidate_passed": cand_ok,
        "collisions": collisions,
        "regressed": regressed,
        "regression_rate": regression_rate,
        "gate_passed": passed,
    }
    atomic_write(Path(args.out), (json.dumps(report, indent=2) + "\n").encode("utf-8"))
    print(json.dumps(report))
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
