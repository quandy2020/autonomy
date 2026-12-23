#!/usr/bin/env python3
# Copyright 2026 The Openbot Authors (duyongquan)
"""Export a DreamWaQ_Lab-shaped ONNX graph (Qinzx03/DreamWaQ_Lab).

Deploy I/O from Lab ``dreamwaq_exporter.py``:
  current_obs:  float32 [1, 45]
  history_obs:  float32 [1, 225]   (5 × 45, frame-major)
  actions:      float32 [1, 12]

CENet: history 225 → 128 ELU → 64 ELU → vel(3) + latent_mu(16)
Actor: cat(vel, latent, current) 64 → 512 ELU → 256 ELU → 128 ELU → 12

Last actor layer is zero (untrained hold). Replace with play_dreamwaq.py
export (policy.onnx) via DREAMWAQ_ONNX. IR 8 / opset 13 for onboard ORT.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np


def _elu(helper, nodes, xin: str, xout: str) -> None:
    nodes.append(helper.make_node("Elu", [xin], [xout]))


def _gemm(helper, numpy_helper, nodes, inits, name, xin, w, b, xout, trans_b=1):
    inits.append(numpy_helper.from_array(np.asarray(w, np.float32), name=f"{name}_W"))
    inits.append(numpy_helper.from_array(np.asarray(b, np.float32), name=f"{name}_b"))
    nodes.append(
        helper.make_node("Gemm", [xin, f"{name}_W", f"{name}_b"], [xout], transB=trans_b)
    )


def _xavier(rng: np.random.Generator, out_f: int, in_f: int) -> np.ndarray:
    scale = np.sqrt(2.0 / (in_f + out_f))
    return rng.normal(0.0, scale, size=(out_f, in_f)).astype(np.float32)


def _graph() -> bytes:
    import onnx
    from onnx import TensorProto, helper, numpy_helper

    rng = np.random.default_rng(2026)
    n_cur, n_hist, n_act = 45, 225, 12
    hid_e1, hid_e2 = 128, 64
    vel_d, lat_d = 3, 16
    actor_in = vel_d + lat_d + n_cur  # 64
    a_h = (512, 256, 128)

    current = helper.make_tensor_value_info("current_obs", TensorProto.FLOAT, [1, n_cur])
    history = helper.make_tensor_value_info("history_obs", TensorProto.FLOAT, [1, n_hist])
    actions = helper.make_tensor_value_info("actions", TensorProto.FLOAT, [1, n_act])
    nodes: list = []
    inits: list = []

    _gemm(
        helper,
        numpy_helper,
        nodes,
        inits,
        "e1",
        "history_obs",
        _xavier(rng, hid_e1, n_hist),
        np.zeros(hid_e1, np.float32),
        "e1l",
    )
    _elu(helper, nodes, "e1l", "e1e")
    _gemm(
        helper,
        numpy_helper,
        nodes,
        inits,
        "e2",
        "e1e",
        _xavier(rng, hid_e2, hid_e1),
        np.zeros(hid_e2, np.float32),
        "e2l",
    )
    _elu(helper, nodes, "e2l", "feat")
    _gemm(
        helper,
        numpy_helper,
        nodes,
        inits,
        "vmu",
        "feat",
        _xavier(rng, vel_d, hid_e2),
        np.zeros(vel_d, np.float32),
        "vel",
    )
    _gemm(
        helper,
        numpy_helper,
        nodes,
        inits,
        "zmu",
        "feat",
        _xavier(rng, lat_d, hid_e2),
        np.zeros(lat_d, np.float32),
        "lat",
    )
    nodes.append(helper.make_node("Concat", ["vel", "lat", "current_obs"], ["ain"], axis=1))

    prev = "ain"
    prev_w = actor_in
    for i, h in enumerate(a_h):
        lin = f"a{i}l"
        elu = f"a{i}e"
        _gemm(
            helper,
            numpy_helper,
            nodes,
            inits,
            f"a{i}",
            prev,
            _xavier(rng, h, prev_w),
            np.zeros(h, np.float32),
            lin,
        )
        _elu(helper, nodes, lin, elu)
        prev, prev_w = elu, h
    _gemm(
        helper,
        numpy_helper,
        nodes,
        inits,
        "pi",
        prev,
        np.zeros((n_act, prev_w), np.float32),
        np.zeros(n_act, np.float32),
        "pi_raw",
    )
    inits.append(numpy_helper.from_array(np.array(-2.0, dtype=np.float32), "clip_lo"))
    inits.append(numpy_helper.from_array(np.array(2.0, dtype=np.float32), "clip_hi"))
    nodes.append(
        helper.make_node("Clip", ["pi_raw", "clip_lo", "clip_hi"], ["actions"])
    )

    model = helper.make_model(
        helper.make_graph(
            nodes,
            "dreamwaq_lab_cenet_actor",
            [current, history],
            [actions],
            inits,
        ),
        producer_name="autonomy.policy_controller",
        ir_version=8,
        opset_imports=[helper.make_opsetid("", 13)],
    )
    onnx.checker.check_model(model)
    return model.SerializeToString()


def main() -> int:
    root = Path(__file__).resolve().parents[3]
    default = root / "testdata/dreamwaq/dreamwaq_stub.onnx"
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("-o", "--output", type=Path, default=default)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_bytes(_graph())
    print(f"wrote {args.output} ({args.output.stat().st_size} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
