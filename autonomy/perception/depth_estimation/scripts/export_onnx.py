#!/usr/bin/env python3
"""Export LingBot-Depth (MDMModel v2) to ONNX for the C++ deployment.

The graph takes a normalized RGB image and a raw metric depth map and returns
the refined depth (metres) plus a confidence mask in [0, 1]:

    image     float32 (1, 3, H, W)  RGB in [0, 1]
    depth     float32 (1, H, W)     metres, 0 / nan / inf means invalid
    depth_out float32 (1, 1, H, W)  refined depth in metres
    mask_out  float32 (1, 1, H, W)  confidence, > 0.5 keeps the pixel

Upstream drops depth tokens without measurements and relies on xFormers'
variable-length attention. The export replaces the dropping with an additive
attention mask over the full sequence, which is mathematically equivalent and
keeps the shapes static; the script verifies both paths before writing.

Usage:
    python3 export_onnx.py \
        --checkpoint /workspace/autonomy/.deps/lingbot/models/model.pt \
        --out models/lingbot_depth_vitl14_640x480.onnx
"""

from __future__ import annotations

import argparse
import math
import time
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn

import lb_depth_runtime as rt

rt.install_xformers_cpu_shim()

from mdm.model.v2 import MDMModel  # noqa: E402  (needs the shim first)


class DepthExport(nn.Module):
    """Return only the tensors the robot stack needs."""

    def __init__(self, model: MDMModel, num_tokens: int, rows: int, cols: int,
                 masked: bool) -> None:
        super().__init__()
        self.model = model
        self.num_tokens = num_tokens
        self.rows = rows
        self.cols = cols
        self.masked = masked
        self.prefix_tokens = 1 + int(getattr(model.encoder.backbone,
                                            "num_register_tokens", 0))

    def forward(self, image: torch.Tensor, depth: torch.Tensor):
        if self.masked:
            rt.set_attention_mask(
                rt.build_token_mask(depth, self.rows, self.cols,
                                    self.prefix_tokens))
            out = self.model.forward(image, num_tokens=self.num_tokens,
                                     depth=depth, enable_depth_mask=False)
            rt.clear_attention_mask()
        else:
            out = self.model.forward(image, num_tokens=self.num_tokens,
                                     depth=depth)
        depth_m = out["depth_reg"]
        mask = out.get("mask")
        if mask is None:
            mask = torch.ones_like(depth_m)
        return depth_m.unsqueeze(1), mask.unsqueeze(1)


def token_grid(num_tokens: int, height: int, width: int):
    aspect = width / height
    rows = round(math.sqrt(num_tokens / aspect))
    cols = round(math.sqrt(num_tokens * aspect))
    return rows, cols


def build_dummy(height: int, width: int):
    image = torch.rand(1, 3, height, width)
    depth = torch.rand(1, height, width) * 4.0 + 0.4
    depth[:, ::2, :] = 0.0
    depth[:, :, ::3] = 0.0
    return image, depth


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--checkpoint", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--num-tokens", type=int, default=1600,
                        help="encoder token budget; 3600 = upstream level 9")
    parser.add_argument("--opset", type=int, default=17)
    parser.add_argument("--skip-check", action="store_true")
    args = parser.parse_args()

    torch.set_grad_enabled(False)
    print(f"[1/5] loading {args.checkpoint}", flush=True)
    model = MDMModel.from_pretrained(args.checkpoint)
    model.eval()
    # Removes the antialias / interpolate-offset branches the tracer cannot
    # reproduce; the encoder property propagates the flag into the backbone.
    model.encoder.onnx_compatible_mode = True
    rows, cols = token_grid(args.num_tokens, args.height, args.width)
    print(f"      layers={model.encoder.intermediate_layers} "
          f"tokens={rows}x{cols}={rows * cols}", flush=True)

    image, depth = build_dummy(args.height, args.width)
    upstream = DepthExport(model, args.num_tokens, rows, cols, masked=False)
    masked = DepthExport(model, args.num_tokens, rows, cols, masked=True)

    print("[2/5] reference forward (upstream token dropping)", flush=True)
    t0 = time.time()
    ref_depth, ref_mask = upstream(image, depth)
    print(f"      {time.time() - t0:.1f}s, depth "
          f"{float(ref_depth.min()):.2f}..{float(ref_depth.max()):.2f} m",
          flush=True)

    print("[3/5] masked forward (export path)", flush=True)
    t0 = time.time()
    got_depth, got_mask = masked(image, depth)
    print(f"      {time.time() - t0:.1f}s", flush=True)
    depth_diff = float((got_depth - ref_depth).abs().max())
    mask_diff = float((got_mask - ref_mask).abs().max())
    print(f"      |masked - upstream|: depth {depth_diff:.3e} m, "
          f"mask {mask_diff:.3e}", flush=True)
    if depth_diff > 5e-3 or mask_diff > 5e-3:
        raise SystemExit("masked path does not match the upstream dropping path")

    print("[4/5] exporting", flush=True)
    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    rt.patch_attention_with_mask()
    t0 = time.time()
    torch.onnx.export(
        masked,
        (image, depth),
        str(out_path),
        input_names=["image", "depth"],
        output_names=["depth_out", "mask_out"],
        opset_version=args.opset,
        do_constant_folding=True,
    )
    print(f"      {time.time() - t0:.1f}s, "
          f"{out_path.stat().st_size / 1e6:.1f} MB", flush=True)

    if args.skip_check:
        return

    print("[5/5] checking with onnxruntime (CPU)", flush=True)
    import onnxruntime as ort

    session = ort.InferenceSession(str(out_path),
                                   providers=["CPUExecutionProvider"])
    onnx_depth, onnx_mask = session.run(
        None, {"image": image.numpy(), "depth": depth.numpy()})
    d = float(np.abs(onnx_depth - ref_depth.numpy()).max())
    m = float(np.abs(onnx_mask - ref_mask.numpy()).max())
    print(f"      |onnx - upstream|: depth {d:.3e} m, mask {m:.3e}", flush=True)
    if d > 5e-3:
        raise SystemExit(f"onnx mismatch too large: {d:.3e} m")
    print("      OK", flush=True)


if __name__ == "__main__":
    main()
