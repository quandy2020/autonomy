#!/usr/bin/env python3
# Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
# Licensed under the Apache License, Version 2.0.
"""Offline L4 perception obstacle-risk detector trainer (binary Parquet/JSONL + NumPy/stdlib)."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "policies"))
from train_lerobot import extract_vectors_from_parquet, read_parquet_columns  # noqa: E402


def atomic_write(path: Path, data: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_bytes(data)
    os.replace(tmp, path)


def load_perception_samples(dataset_dir: Path) -> tuple[list[list[float]], list[float], str]:
    """Extract (feature_vec, hazard_label) from observation.lidar_summary or observation.state."""
    feats: list[list[float]] = []
    labels: list[float] = []
    fmt = "none"
    data_root = dataset_dir / "data"
    if not data_root.exists():
        return feats, labels, fmt

    parquets = sorted(data_root.rglob("*.parquet"))
    if parquets:
        fmt = "parquet"
        for pq in parquets:
            cols = read_parquet_columns(pq)
            lidar = extract_vectors_from_parquet(cols, "observation.lidar_summary")
            state = extract_vectors_from_parquet(cols, "observation.state")
            src = lidar if lidar else state
            for v in src:
                feats.append(v)
                # Label hazard = 1.0 when front/min obstacle clearance < 1.0m (or high speed near origin).
                hazard = 1.0 if (lidar and v[0] < 1.0) or (not lidar and abs(v[0]) < 1.0) else 0.0
                labels.append(hazard)

    if not feats:
        for jsonl in sorted(data_root.rglob("*.jsonl")):
            fmt = "jsonl"
            for line in jsonl.read_text(encoding="utf-8").splitlines():
                if not line.strip():
                    continue
                row = json.loads(line)
                lidar = row.get("observation.lidar_summary")
                state = row.get("observation.state")
                if isinstance(lidar, list) and lidar:
                    v = [float(x) for x in lidar]
                    feats.append(v)
                    labels.append(1.0 if v[0] < 1.0 else 0.0)
                elif isinstance(state, list) and state:
                    v = [float(x) for x in state]
                    feats.append(v)
                    labels.append(1.0 if abs(v[0]) < 1.0 else 0.0)
    return feats, labels, fmt


def train_logistic(
    feats: list[list[float]], labels: list[float], epochs: int, seed: int
) -> tuple[list[float], float, dict]:
    random.seed(seed)
    if not feats:
        return [], 0.0, {"accuracy": 0.0, "precision": 0.0, "recall": 0.0, "f1": 0.0, "loss": 0.0}
    dim = len(feats[0])
    w = [0.0] * dim
    b = 0.0
    lr = 0.25
    n = len(feats)
    idxs = list(range(n))
    random.shuffle(idxs)
    if n >= 10:
        split = max(1, int(0.8 * n))
        tr_idx, va_idx = idxs[:split], idxs[split:]
    else:
        tr_idx, va_idx = idxs, idxs
    x_tr = [feats[i] for i in tr_idx]
    y_tr = [labels[i] for i in tr_idx]
    x_va = [feats[i] for i in va_idx]
    y_va = [labels[i] for i in va_idx]

    def sigmoid(z: float) -> float:
        z = max(-30.0, min(30.0, z))
        return 1.0 / (1.0 + math.exp(-z))

    final_loss = 0.0
    for _ in range(max(epochs, 1)):
        gw = [0.0] * dim
        gb = 0.0
        loss_sum = 0.0
        for x, y in zip(x_tr, y_tr):
            p = sigmoid(b + sum(wk * xk for wk, xk in zip(w, x)))
            err = p - y
            loss_sum += -(y * math.log(max(p, 1e-9)) + (1.0 - y) * math.log(max(1.0 - p, 1e-9)))
            gb += err
            for k in range(dim):
                gw[k] += err * x[k]
        m = len(x_tr)
        b -= lr * gb / m
        for k in range(dim):
            w[k] -= lr * gw[k] / m
        final_loss = loss_sum / m

    tp = fp = fn = tn = 0
    for x, y in zip(x_va, y_va):
        pred = 1.0 if sigmoid(b + sum(wk * xk for wk, xk in zip(w, x))) >= 0.5 else 0.0
        if pred == 1.0 and y == 1.0:
            tp += 1
        elif pred == 1.0 and y == 0.0:
            fp += 1
        elif pred == 0.0 and y == 1.0:
            fn += 1
        else:
            tn += 1
    acc = (tp + tn) / max(1, tp + tn + fp + fn)
    prec = tp / max(1, tp + fp) if (tp + fp) > 0 else (1.0 if fn == 0 else 0.0)
    rec = tp / max(1, tp + fn) if (tp + fn) > 0 else (1.0 if fp == 0 else 0.0)
    f1 = (2.0 * prec * rec / (prec + rec)) if (prec + rec) > 0 else 0.0
    return w, b, {
        "loss": round(final_loss, 6),
        "accuracy": round(acc, 4),
        "precision": round(prec, 4),
        "recall": round(rec, 4),
        "f1": round(f1, 4),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Train perception obstacle-risk detector")
    parser.add_argument("--dataset", required=True, help="LeRobot v2.1 dataset root")
    parser.add_argument("--out", required=True, help="Output artifact directory")
    parser.add_argument("--model", default="obstacle_detector", help="Model name")
    parser.add_argument("--seed", type=int, default=42, help="Deterministic seed")
    parser.add_argument("--epochs", type=int, default=30, help="Training epochs")
    args = parser.parse_args()

    ds_dir = Path(args.dataset)
    if not (ds_dir / "meta" / "info.json").exists():
        print(f"ERROR: missing meta/info.json in {ds_dir}", file=sys.stderr)
        return 1

    feats, labels, data_format = load_perception_samples(ds_dir)
    weights, bias, eval_metrics = train_logistic(feats, labels, args.epochs, args.seed)

    out_dir = Path(args.out)
    payload = json.dumps(
        {
            "model": args.model,
            "backend": "logistic_obstacle_detector",
            "seed": args.seed,
            "epochs": args.epochs,
            "feature_dim": len(weights),
            "weights": weights,
            "bias": bias,
        },
        sort_keys=True,
        indent=2,
    ).encode("utf-8")
    ckpt_path = out_dir / "model.bin"
    atomic_write(ckpt_path, payload)
    sha = hashlib.sha256(payload).hexdigest()
    metrics = {
        "model": args.model,
        "data_format": data_format,
        "training_samples": len(feats),
        "seed": args.seed,
        "epochs": args.epochs,
        "model_sha256": sha,
        **eval_metrics,
    }
    atomic_write(out_dir / "metrics.json", (json.dumps(metrics, indent=2) + "\n").encode("utf-8"))
    print(json.dumps(metrics))
    return 0


if __name__ == "__main__":
    sys.exit(main())
