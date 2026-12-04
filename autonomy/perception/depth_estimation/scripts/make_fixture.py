#!/usr/bin/env python3
"""Build the C++ numeric fixture for depth_estimation.

The fixture stores the preprocessed network inputs (letterboxed RGB and metric
depth) plus PyTorch reference outputs, so the C++ unit test can compare ONNX
Runtime against the upstream implementation.

Usage:
    python3 make_fixture.py --rgb testdata/rgb.png \
        --depth testdata/raw_depth.png --out testdata/fixture.bin
"""

from __future__ import annotations

import argparse
import struct
from pathlib import Path

import cv2
import numpy as np
import torch

import lb_depth_runtime as rt

rt.install_xformers_cpu_shim()

from mdm.model.v2 import MDMModel  # noqa: E402
from export_onnx import DepthExport, token_grid  # noqa: E402

MAGIC = b"LBDEPTH1"


def load_rgb(path: Path) -> np.ndarray:
    image = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if image is None:
        raise SystemExit(f"cannot read {path}")
    return cv2.cvtColor(image, cv2.COLOR_BGR2RGB)


def load_depth(path: Path, scale: float) -> np.ndarray:
    depth = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
    if depth is None:
        raise SystemExit(f"cannot read {path}")
    depth = depth.astype(np.float32) / scale
    depth[~np.isfinite(depth)] = 0.0
    depth[depth < 0.0] = 0.0
    return depth


def letterbox(image: np.ndarray, width: int, height: int):
    """Resize keeping the aspect ratio and centre the result.

    Must stay identical to ``depth_preprocess.cpp``.
    """
    src_h, src_w = image.shape[:2]
    scale = min(width / src_w, height / src_h)
    new_w = max(1, int(round(src_w * scale)))
    new_h = max(1, int(round(src_h * scale)))
    resized = cv2.resize(image, (new_w, new_h), interpolation=cv2.INTER_LINEAR)
    if image.ndim == 3:
        canvas = np.zeros((height, width, image.shape[2]), dtype=image.dtype)
    else:
        canvas = np.zeros((height, width), dtype=image.dtype)
    off_y = (height - new_h) // 2
    off_x = (width - new_w) // 2
    canvas[off_y:off_y + new_h, off_x:off_x + new_w] = resized
    return canvas, (new_h, new_w, off_y, off_x)


def colorize(depth: np.ndarray, vmin: float, vmax: float) -> np.ndarray:
    valid = np.isfinite(depth) & (depth > 0)
    clean = np.zeros_like(depth)
    clean[valid] = np.clip((depth[valid] - vmin) / max(1e-6, vmax - vmin),
                           0.0, 1.0)
    gray = (clean * 255).astype(np.uint8)
    color = cv2.applyColorMap(gray, cv2.COLORMAP_TURBO)
    color[~valid] = (0, 0, 0)
    return color


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rgb", required=True)
    parser.add_argument("--depth", required=True)
    parser.add_argument("--checkpoint",
                        default="/workspace/autonomy/.deps/lingbot/models/model.pt")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--num-tokens", type=int, default=1600)
    parser.add_argument("--depth-scale", type=float, default=1000.0)
    parser.add_argument("--out", required=True)
    parser.add_argument("--preview-dir", default=None)
    parser.add_argument("--max-range", type=float, default=6.0)
    args = parser.parse_args()

    rgb = load_rgb(Path(args.rgb))
    depth = load_depth(Path(args.depth), args.depth_scale)
    if depth.shape[:2] != rgb.shape[:2]:
        depth = cv2.resize(depth, (rgb.shape[1], rgb.shape[0]),
                           interpolation=cv2.INTER_NEAREST)

    rgb_canvas, (new_h, new_w, off_y, off_x) = letterbox(
        rgb, args.width, args.height)
    depth_canvas, _ = letterbox(depth, args.width, args.height)

    image_t = torch.from_numpy(
        rgb_canvas.astype(np.float32) / 255.0).permute(2, 0, 1)[None]
    depth_t = torch.from_numpy(depth_canvas.astype(np.float32))[None]

    model = MDMModel.from_pretrained(args.checkpoint)
    model.eval()
    model.encoder.onnx_compatible_mode = True
    rows, cols = token_grid(args.num_tokens, args.height, args.width)

    print("running upstream reference (token dropping)", flush=True)
    wrapper = DepthExport(model, args.num_tokens, rows, cols, masked=False)
    with torch.no_grad():
        ref_depth, ref_mask = wrapper(image_t, depth_t)
    ref_depth = ref_depth[0, 0].numpy()
    ref_mask = ref_mask[0, 0].numpy()

    image_np = image_t[0].numpy()
    depth_np = depth_t[0].numpy()

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("wb") as fh:
        fh.write(MAGIC)
        fh.write(struct.pack("<8i", args.height, args.width, new_h, new_w,
                             off_y, off_x, 1, 0))
        fh.write(image_np.astype(np.float32).tobytes())
        fh.write(depth_np.astype(np.float32).tobytes())
        fh.write(ref_depth.astype(np.float32).tobytes())
        fh.write(ref_mask.astype(np.float32).tobytes())
    print(f"fixture written: {out} ({out.stat().st_size / 1e6:.2f} MB)")

    refined = ref_depth[ref_mask > 0.5]
    print(f"input sparse coverage {(depth_np > 0).mean() * 100:.1f}%, "
          f"refined coverage {(ref_mask > 0.5).mean() * 100:.1f}%")
    if refined.size:
        print(f"refined depth {refined.min():.2f}..{refined.max():.2f} m")

    if args.preview_dir:
        preview = Path(args.preview_dir)
        preview.mkdir(parents=True, exist_ok=True)
        raw_color = colorize(depth_np, 0.0, args.max_range)
        ref_vis = ref_depth.copy()
        ref_vis[ref_mask <= 0.5] = 0.0
        ref_color = colorize(ref_vis, 0.0, args.max_range)
        rgb_bgr = cv2.cvtColor(rgb_canvas, cv2.COLOR_RGB2BGR)
        gap = np.full((rgb_bgr.shape[0], 8, 3), 32, dtype=np.uint8)
        bar = np.hstack([rgb_bgr, gap, raw_color, gap, ref_color])
        cv2.imwrite(str(preview / "depth_comparison.png"), bar)
        cv2.imwrite(str(preview / "depth_input.png"), raw_color)
        cv2.imwrite(str(preview / "depth_refined.png"), ref_color)
        print(f"preview written: {preview}")


if __name__ == "__main__":
    main()
