#!/usr/bin/env python3
# Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
# Licensed under the Apache License, Version 2.0.
"""Offline LeRobot v2.1 policy training entrypoint (PyTorch or stdlib baseline)."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import random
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


def validate_and_load_dataset(dataset_dir: Path) -> dict:
    info_path = dataset_dir / "meta" / "info.json"
    eps_path = dataset_dir / "meta" / "episodes.jsonl"
    if not info_path.exists() or not eps_path.exists():
        raise FileNotFoundError(f"Invalid LeRobot dataset at {dataset_dir}")
    info = json.loads(info_path.read_text(encoding="utf-8"))
    episodes = []
    for line in eps_path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        row = json.loads(line)
        for req in ("episode_id", "robot_id", "content_sha256"):
            if not row.get(req):
                raise ValueError(f"Episode missing provenance field: {req}")
        episodes.append(row)
    if not episodes:
        raise ValueError("Dataset contains zero episodes")

    states: list[list[float]] = []
    actions: list[list[float]] = []
    data_root = dataset_dir / "data"
    if data_root.exists():
        for jsonl in sorted(data_root.rglob("*.jsonl")):
            for line in jsonl.read_text(encoding="utf-8").splitlines():
                if not line.strip():
                    continue
                row = json.loads(line)
                st = row.get("observation.state")
                act = row.get("action")
                if isinstance(st, list) and isinstance(act, list) and st and act:
                    states.append([float(x) for x in st])
                    actions.append([float(x) for x in act])
    return {"info": info, "episodes": episodes, "states": states, "actions": actions}


def train_torch(
    states: list[list[float]],
    actions: list[list[float]],
    epochs: int,
    seed: int,
    ckpt_path: Path,
) -> tuple[str, float]:
    import torch
    import torch.nn as nn

    torch.manual_seed(seed)
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    x = torch.tensor(states, dtype=torch.float32, device=device)
    y = torch.tensor(actions, dtype=torch.float32, device=device)
    model = nn.Sequential(
        nn.Linear(x.shape[1], 64),
        nn.ReLU(),
        nn.Linear(64, y.shape[1]),
    ).to(device)
    opt = torch.optim.Adam(model.parameters(), lr=1e-2)
    loss_fn = nn.MSELoss()
    final_loss = 0.0
    for _ in range(max(epochs, 1)):
        opt.zero_grad()
        loss = loss_fn(model(x), y)
        loss.backward()
        opt.step()
        final_loss = float(loss.item())

    tmp = ckpt_path.with_suffix(".pt.tmp")
    torch.save(
        {
            "state_dim": x.shape[1],
            "action_dim": y.shape[1],
            "state_dict": {k: v.cpu() for k, v in model.state_dict().items()},
            "seed": seed,
        },
        tmp,
    )
    os.replace(tmp, ckpt_path)
    return f"torch:{device.type}", round(final_loss, 6)


def train_baseline(
    states: list[list[float]],
    actions: list[list[float]],
    epochs: int,
    seed: int,
    policy: str,
    dataset_id: str,
    total_episodes: int,
    ckpt_path: Path,
) -> tuple[str, float]:
    # Pure-stdlib deterministic SGD linear policy over (observation.state -> action).
    random.seed(seed)
    if not states or not actions:
        payload = {
            "backend": "baseline",
            "policy": policy,
            "seed": seed,
            "dataset_id": dataset_id,
            "total_episodes": total_episodes,
            "weights": [],
            "bias": [],
        }
        atomic_write(ckpt_path, json.dumps(payload, sort_keys=True, indent=2).encode("utf-8"))
        return "baseline", 0.0

    s_dim = len(states[0])
    a_dim = len(actions[0])
    w = [[0.0 for _ in range(s_dim)] for _ in range(a_dim)]
    b = [0.0 for _ in range(a_dim)]
    lr = 0.01
    final_loss = 0.0
    n = len(states)
    for _ in range(max(epochs, 1)):
        sq_err = 0.0
        for st, act in zip(states, actions):
            for j in range(a_dim):
                pred = b[j] + sum(w[j][k] * st[k] for k in range(s_dim))
                err = pred - act[j]
                sq_err += err * err
                b[j] -= lr * err / n
                for k in range(s_dim):
                    w[j][k] -= lr * err * st[k] / n
        final_loss = sq_err / (n * a_dim)

    payload = {
        "backend": "baseline",
        "policy": policy,
        "seed": seed,
        "dataset_id": dataset_id,
        "total_episodes": total_episodes,
        "state_dim": s_dim,
        "action_dim": a_dim,
        "weights": w,
        "bias": b,
    }
    atomic_write(ckpt_path, json.dumps(payload, sort_keys=True, indent=2).encode("utf-8"))
    return "baseline", round(final_loss, 6)


def main() -> int:
    parser = argparse.ArgumentParser(description="Train LeRobot policy")
    parser.add_argument("--dataset", required=True, help="LeRobot v2.1 dataset dir")
    parser.add_argument("--out", required=True, help="Output checkpoint dir")
    parser.add_argument("--policy", default="act", help="Policy architecture (act|diffusion)")
    parser.add_argument("--backend", default="auto", choices=["auto", "torch", "baseline"])
    parser.add_argument("--seed", type=int, default=42, help="Deterministic seed")
    parser.add_argument("--epochs", type=int, default=10, help="Training epochs")
    args = parser.parse_args()

    ds = validate_and_load_dataset(Path(args.dataset))
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    ckpt_path = out_dir / "model.bin"
    dataset_id = ds["info"].get("dataset_id", Path(args.dataset).name)

    use_torch = False
    if args.backend in ("auto", "torch") and ds["states"]:
        try:
            import torch  # noqa: F401

            use_torch = True
        except ImportError:
            if args.backend == "torch":
                print("ERROR: --backend torch requested but PyTorch is not installed", file=sys.stderr)
                return 1

    if use_torch:
        backend_used, final_loss = train_torch(
            ds["states"], ds["actions"], args.epochs, args.seed, ckpt_path
        )
    else:
        backend_used, final_loss = train_baseline(
            ds["states"],
            ds["actions"],
            args.epochs,
            args.seed,
            args.policy,
            dataset_id,
            len(ds["episodes"]),
            ckpt_path,
        )

    model_sha = sha256_file(ckpt_path)
    metrics = {
        "backend": backend_used,
        "policy": args.policy,
        "seed": args.seed,
        "epochs": args.epochs,
        "final_loss": final_loss,
        "model_sha256": model_sha,
        "dataset_episodes": len(ds["episodes"]),
        "training_samples": len(ds["states"]),
    }
    atomic_write(out_dir / "metrics.json", (json.dumps(metrics, indent=2) + "\n").encode("utf-8"))
    print(json.dumps(metrics))
    return 0


if __name__ == "__main__":
    sys.exit(main())
