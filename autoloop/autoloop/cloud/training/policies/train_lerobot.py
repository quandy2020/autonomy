#!/usr/bin/env python3
# Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
# Licensed under the Apache License, Version 2.0.
"""Offline LeRobot v2.1 policy training entrypoint (native binary Parquet + PyTorch/NumPy/stdlib)."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import random
import struct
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


# ============================================================================
# Pure-Python Thrift Compact Apache Parquet v1 Reader (cross-checks C++ writer)
# ============================================================================


class _CompactReader:
    def __init__(self, buf: bytes, pos: int = 0) -> None:
        self.buf = buf
        self.pos = pos

    def read_byte(self) -> int:
        b = self.buf[self.pos]
        self.pos += 1
        return b

    def read_varint(self) -> int:
        res = 0
        shift = 0
        while True:
            b = self.read_byte()
            res |= (b & 0x7F) << shift
            if (b & 0x80) == 0:
                return res
            shift += 7

    def read_zigzag(self) -> int:
        v = self.read_varint()
        return (v >> 1) ^ -(v & 1)

    def read_string(self) -> str:
        n = self.read_varint()
        s = self.buf[self.pos : self.pos + n].decode("utf-8", errors="replace")
        self.pos += n
        return s

    def read_field_header(self, last_id: int) -> tuple[int, int]:
        b = self.read_byte()
        if b == 0:
            return (0, 0)
        delta = b >> 4
        ft = b & 0x0F
        fid = (last_id + delta) if delta != 0 else self.read_zigzag()
        return (fid, ft)

    def read_list_header(self) -> tuple[int, int]:
        b = self.read_byte()
        et = b & 0x0F
        sz = b >> 4
        if sz == 15:
            sz = self.read_varint()
        return (et, sz)

    def skip(self, ft: int) -> None:
        if ft in (1, 2):
            return
        if ft == 3:
            self.pos += 1
        elif ft in (4, 5, 6):
            self.read_varint()
        elif ft == 7:
            self.pos += 8
        elif ft == 8:
            n = self.read_varint()
            self.pos += n
        elif ft in (9, 10):
            et, sz = self.read_list_header()
            for _ in range(sz):
                self.skip(et)
        elif ft == 11:
            sz = self.read_varint()
            if sz > 0:
                kv = self.read_byte()
                for _ in range(sz):
                    self.skip(kv >> 4)
                    self.skip(kv & 0x0F)
        elif ft == 12:
            last = 0
            while True:
                fid, nft = self.read_field_header(last)
                if nft == 0:
                    return
                last = fid
                self.skip(nft)


def read_parquet_columns(path: Path) -> dict[str, list]:
    """Read columns from a binary Parquet file via pyarrow or native Compact decoder."""
    try:
        import pyarrow.parquet as pq  # type: ignore

        tbl = pq.read_table(path)
        return tbl.to_pydict()
    except ImportError:
        pass

    raw = path.read_bytes()
    if len(raw) < 12 or raw[:4] != b"PAR1" or raw[-4:] != b"PAR1":
        raise ValueError(f"Invalid Parquet PAR1 magic: {path}")
    footer_len = struct.unpack("<I", raw[-8:-4])[0]
    footer_start = len(raw) - 8 - footer_len
    r = _CompactReader(raw, footer_start)

    num_rows = 0
    col_chunks: list[tuple[str, int, int, int]] = []  # (name, pq_type, offset, num_values)
    last = 0
    while True:
        fid, ft = r.read_field_header(last)
        if ft == 0:
            break
        last = fid
        if fid == 3 and ft == 6:
            num_rows = r.read_zigzag()
        elif fid == 4 and ft == 9:
            _, rg_n = r.read_list_header()
            for _ in range(rg_n):
                rglast = 0
                while True:
                    rfid, rft = r.read_field_header(rglast)
                    if rft == 0:
                        break
                    rglast = rfid
                    if rfid == 1 and rft == 9:
                        _, cc_n = r.read_list_header()
                        for _ in range(cc_n):
                            cclast = 0
                            while True:
                                cfid, cft = r.read_field_header(cclast)
                                if cft == 0:
                                    break
                                cclast = cfid
                                if cfid == 3 and cft == 12:
                                    cmlast = 0
                                    pq_type = 0
                                    col_name = ""
                                    nvals = num_rows
                                    data_off = 0
                                    while True:
                                        mfid, mft = r.read_field_header(cmlast)
                                        if mft == 0:
                                            break
                                        cmlast = mfid
                                        if mfid == 1 and mft == 5:
                                            pq_type = r.read_zigzag()
                                        elif mfid == 3 and mft == 9:
                                            _, pn = r.read_list_header()
                                            parts = [r.read_string() for _ in range(pn)]
                                            col_name = ".".join(parts)
                                        elif mfid == 5 and mft == 6:
                                            nvals = r.read_zigzag()
                                        elif mfid == 9 and mft == 6:
                                            data_off = r.read_zigzag()
                                        else:
                                            r.skip(mft)
                                    col_chunks.append((col_name, pq_type, data_off, nvals))
                                else:
                                    r.skip(cft)
                    else:
                        r.skip(rft)
        else:
            r.skip(ft)

    cols: dict[str, list] = {}
    for name, pq_type, data_off, nvals in col_chunks:
        pr = _CompactReader(raw, data_off)
        pr.skip(12)  # Skip PageHeader struct.
        p = pr.pos
        vals: list = []
        if pq_type == 2:  # INT64
            vals = list(struct.unpack(f"<{nvals}q", raw[p : p + 8 * nvals]))
        elif pq_type == 5:  # DOUBLE
            vals = list(struct.unpack(f"<{nvals}d", raw[p : p + 8 * nvals]))
        elif pq_type == 0:  # BOOLEAN
            for i in range(nvals):
                vals.append(bool((raw[p + (i // 8)] >> (i % 8)) & 1))
        elif pq_type == 6:  # BYTE_ARRAY
            cur = p
            for _ in range(nvals):
                slen = struct.unpack("<I", raw[cur : cur + 4])[0]
                cur += 4
                vals.append(raw[cur : cur + slen].decode("utf-8", errors="replace"))
                cur += slen
        cols[name] = vals
    return cols


def extract_vectors_from_parquet(cols: dict[str, list], prefix: str) -> list[list[float]]:
    indexed: list[tuple[int, list]] = []
    dot = prefix + "."
    for k, v in cols.items():
        if k.startswith(dot):
            suffix = k[len(dot) :]
            if suffix.isdigit():
                indexed.append((int(suffix), v))
    if not indexed:
        return []
    indexed.sort(key=lambda pair: pair[0])
    n = len(indexed[0][1])
    return [[float(col[i]) for _, col in indexed] for i in range(n)]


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
    data_format = "none"
    data_root = dataset_dir / "data"
    if data_root.exists():
        parquets = sorted(data_root.rglob("*.parquet"))
        if parquets:
            data_format = "parquet"
            for pq_file in parquets:
                cols = read_parquet_columns(pq_file)
                st_vecs = extract_vectors_from_parquet(cols, "observation.state")
                act_vecs = extract_vectors_from_parquet(cols, "action")
                if st_vecs and act_vecs and len(st_vecs) == len(act_vecs):
                    states.extend(st_vecs)
                    actions.extend(act_vecs)
        if not states:
            for jsonl in sorted(data_root.rglob("*.jsonl")):
                data_format = "jsonl"
                for line in jsonl.read_text(encoding="utf-8").splitlines():
                    if not line.strip():
                        continue
                    row = json.loads(line)
                    st = row.get("observation.state")
                    act = row.get("action")
                    if isinstance(st, list) and isinstance(act, list) and st and act:
                        states.append([float(x) for x in st])
                        actions.append([float(x) for x in act])
    return {
        "info": info,
        "episodes": episodes,
        "states": states,
        "actions": actions,
        "data_format": data_format,
    }


def train_torch(
    states: list[list[float]],
    actions: list[list[float]],
    epochs: int,
    seed: int,
    ckpt_path: Path,
    exp_log: list[dict],
) -> tuple[str, float, float]:
    import torch
    import torch.nn as nn

    torch.manual_seed(seed)
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    x = torch.tensor(states, dtype=torch.float32, device=device)
    y = torch.tensor(actions, dtype=torch.float32, device=device)
    split = max(1, int(0.8 * len(states))) if len(states) >= 5 else len(states)
    x_tr, y_tr = x[:split], y[:split]
    x_va, y_va = (x[split:], y[split:]) if split < len(states) else (x, y)

    model = nn.Sequential(
        nn.Linear(x.shape[1], 64),
        nn.ReLU(),
        nn.Linear(64, y.shape[1]),
    ).to(device)
    opt = torch.optim.Adam(model.parameters(), lr=1e-2)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=max(epochs, 1))
    loss_fn = nn.MSELoss()
    final_train, final_val = 0.0, 0.0
    for ep in range(max(epochs, 1)):
        model.train()
        opt.zero_grad()
        loss = loss_fn(model(x_tr), y_tr)
        loss.backward()
        nn.utils.clip_grad_norm_(model.parameters(), 1.0)
        opt.step()
        sched.step()
        model.eval()
        with torch.no_grad():
            vloss = float(loss_fn(model(x_va), y_va).item())
        final_train = float(loss.item())
        final_val = vloss
        exp_log.append({"epoch": ep + 1, "train_loss": round(final_train, 6), "val_loss": round(final_val, 6)})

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
    return f"torch:{device.type}", round(final_train, 6), round(final_val, 6)


def train_numpy_mlp(
    states: list[list[float]],
    actions: list[list[float]],
    epochs: int,
    seed: int,
    policy: str,
    dataset_id: str,
    total_episodes: int,
    ckpt_path: Path,
    exp_log: list[dict],
) -> tuple[str, float, float]:
    import numpy as np

    rng = np.random.default_rng(seed)
    x = np.asarray(states, dtype=np.float64)
    y = np.asarray(actions, dtype=np.float64)
    n, s_dim = x.shape
    a_dim = y.shape[1]
    hidden = 32
    if n >= 10:
        perm = rng.permutation(n)
        split = max(1, int(0.8 * n))
        x_tr, y_tr = x[perm[:split]], y[perm[:split]]
        x_va, y_va = x[perm[split:]], y[perm[split:]]
    else:
        x_tr, y_tr = x, y
        x_va, y_va = x, y

    w1 = rng.normal(0.0, math.sqrt(2.0 / max(1, s_dim)), size=(s_dim, hidden))
    b1 = np.zeros((1, hidden), dtype=np.float64)
    w2 = rng.normal(0.0, math.sqrt(2.0 / hidden), size=(hidden, a_dim))
    b2 = np.zeros((1, a_dim), dtype=np.float64)

    params = [w1, b1, w2, b2]
    m_adam = [np.zeros_like(p) for p in params]
    v_adam = [np.zeros_like(p) for p in params]
    base_lr = 0.02
    weight_decay = 1e-4
    beta1, beta2, eps = 0.9, 0.999, 1e-8
    final_train, final_val = 0.0, 0.0
    total_ep = max(epochs, 1)

    for ep in range(1, total_ep + 1):
        lr = base_lr * 0.5 * (1.0 + math.cos(math.pi * (ep - 1) / max(1, total_ep)))
        h_pre = x_tr @ w1 + b1
        h = np.tanh(h_pre)
        pred = h @ w2 + b2
        diff = pred - y_tr
        final_train = float(np.mean(diff * diff))

        dpred = (2.0 / diff.size) * diff
        gw2 = h.T @ dpred + weight_decay * w2
        gb2 = np.sum(dpred, axis=0, keepdims=True)
        dh = (dpred @ w2.T) * (1.0 - h * h)
        gw1 = x_tr.T @ dh + weight_decay * w1
        gb1 = np.sum(dh, axis=0, keepdims=True)

        grads = [gw1, gb1, gw2, gb2]
        for idx, (p, g) in enumerate(zip(params, grads)):
            g = np.clip(g, -1.0, 1.0)
            m_adam[idx] = beta1 * m_adam[idx] + (1.0 - beta1) * g
            v_adam[idx] = beta2 * v_adam[idx] + (1.0 - beta2) * (g * g)
            m_hat = m_adam[idx] / (1.0 - beta1**ep)
            v_hat = v_adam[idx] / (1.0 - beta2**ep)
            p -= lr * m_hat / (np.sqrt(v_hat) + eps)

        v_pred = np.tanh(x_va @ w1 + b1) @ w2 + b2
        final_val = float(np.mean((v_pred - y_va) ** 2))
        exp_log.append(
            {
                "epoch": ep,
                "lr": round(lr, 6),
                "train_loss": round(final_train, 6),
                "val_loss": round(final_val, 6),
            }
        )

    payload = {
        "backend": "numpy_mlp",
        "policy": policy,
        "seed": seed,
        "dataset_id": dataset_id,
        "total_episodes": total_episodes,
        "state_dim": int(s_dim),
        "hidden_dim": int(hidden),
        "action_dim": int(a_dim),
        "w1": w1.tolist(),
        "b1": b1[0].tolist(),
        "w2": w2.tolist(),
        "b2": b2[0].tolist(),
    }
    atomic_write(ckpt_path, json.dumps(payload, sort_keys=True, indent=2).encode("utf-8"))
    return "numpy_mlp", round(final_train, 6), round(final_val, 6)


def train_baseline(
    states: list[list[float]],
    actions: list[list[float]],
    epochs: int,
    seed: int,
    policy: str,
    dataset_id: str,
    total_episodes: int,
    ckpt_path: Path,
    exp_log: list[dict],
) -> tuple[str, float, float]:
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
        return "baseline", 0.0, 0.0

    s_dim = len(states[0])
    a_dim = len(actions[0])
    w = [[0.0 for _ in range(s_dim)] for _ in range(a_dim)]
    b = [0.0 for _ in range(a_dim)]
    lr = 0.01
    final_loss = 0.0
    n = len(states)
    for ep in range(max(epochs, 1)):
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
        exp_log.append({"epoch": ep + 1, "train_loss": round(final_loss, 6), "val_loss": round(final_loss, 6)})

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
    return "baseline", round(final_loss, 6), round(final_loss, 6)


def main() -> int:
    parser = argparse.ArgumentParser(description="Train LeRobot policy")
    parser.add_argument("--dataset", required=True, help="LeRobot v2.1 dataset dir")
    parser.add_argument("--out", required=True, help="Output checkpoint dir")
    parser.add_argument("--policy", default="act", help="Policy architecture (act|diffusion)")
    parser.add_argument(
        "--backend", default="auto", choices=["auto", "torch", "numpy", "baseline"]
    )
    parser.add_argument("--seed", type=int, default=42, help="Deterministic seed")
    parser.add_argument("--epochs", type=int, default=10, help="Training epochs")
    args = parser.parse_args()

    ds = validate_and_load_dataset(Path(args.dataset))
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    ckpt_path = out_dir / "model.bin"
    dataset_id = ds["info"].get("dataset_id", Path(args.dataset).name)
    exp_log: list[dict] = []

    backend = args.backend
    if backend == "auto" and ds["states"]:
        try:
            import torch  # noqa: F401

            backend = "torch"
        except ImportError:
            try:
                import numpy  # noqa: F401

                backend = "numpy"
            except ImportError:
                backend = "baseline"
    elif not ds["states"]:
        backend = "baseline"

    if backend == "torch":
        backend_used, final_loss, val_loss = train_torch(
            ds["states"], ds["actions"], args.epochs, args.seed, ckpt_path, exp_log
        )
    elif backend == "numpy":
        backend_used, final_loss, val_loss = train_numpy_mlp(
            ds["states"],
            ds["actions"],
            args.epochs,
            args.seed,
            args.policy,
            dataset_id,
            len(ds["episodes"]),
            ckpt_path,
            exp_log,
        )
    else:
        backend_used, final_loss, val_loss = train_baseline(
            ds["states"],
            ds["actions"],
            args.epochs,
            args.seed,
            args.policy,
            dataset_id,
            len(ds["episodes"]),
            ckpt_path,
            exp_log,
        )

    model_sha = sha256_file(ckpt_path)
    metrics = {
        "backend": backend_used,
        "policy": args.policy,
        "data_format": ds["data_format"],
        "seed": args.seed,
        "epochs": args.epochs,
        "final_loss": final_loss,
        "val_loss": val_loss,
        "model_sha256": model_sha,
        "dataset_episodes": len(ds["episodes"]),
        "training_samples": len(ds["states"]),
    }
    atomic_write(out_dir / "metrics.json", (json.dumps(metrics, indent=2) + "\n").encode("utf-8"))
    if exp_log:
        log_text = "\n".join(json.dumps(row) for row in exp_log) + "\n"
        atomic_write(out_dir / "experiment_log.jsonl", log_text.encode("utf-8"))
    print(json.dumps(metrics))
    return 0


if __name__ == "__main__":
    sys.exit(main())
