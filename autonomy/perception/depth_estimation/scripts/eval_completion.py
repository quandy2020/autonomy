#!/usr/bin/env python3
"""Score depth completion against a dense reference.

``autonomy.perception_depth_replay --raw-out`` writes ``int32 rows, int32 cols``
followed by ``float32`` metres. This script compares that output with the dense
ground truth, restricted to the pixels the sparse input could not see.

Usage:
    python3 eval_completion.py --sparse testdata/raw_depth_sparse5.png \
        --gt testdata/raw_depth.png --refined /tmp/refined.bin \
        --rgb testdata/rgb.png --preview /tmp/completion.png
"""

from __future__ import annotations

import argparse
import struct
from pathlib import Path

import cv2
import numpy as np


def load_depth(path: Path, scale: float) -> np.ndarray:
    depth = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
    if depth is None:
        raise SystemExit(f"cannot read {path}")
    depth = depth.astype(np.float32) / scale
    depth[~np.isfinite(depth)] = 0.0
    return depth


def load_refined(path: Path) -> np.ndarray:
    with path.open("rb") as fh:
        rows, cols = struct.unpack("<2i", fh.read(8))
        data = np.frombuffer(fh.read(rows * cols * 4), dtype=np.float32)
    return data.reshape(rows, cols)


def colorize(depth: np.ndarray, vmin: float, vmax: float) -> np.ndarray:
    valid = np.isfinite(depth) & (depth > 0)
    norm = np.zeros_like(depth)
    norm[valid] = np.clip((depth[valid] - vmin) / max(1e-6, vmax - vmin), 0, 1)
    color = cv2.applyColorMap((norm * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
    color[~valid] = (0, 0, 0)
    return color


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sparse", required=True)
    parser.add_argument("--gt", required=True)
    parser.add_argument("--refined", required=True)
    parser.add_argument("--depth-scale", type=float, default=1000.0)
    parser.add_argument("--max-range", type=float, default=6.0)
    parser.add_argument("--rgb", default=None)
    parser.add_argument("--preview", default=None)
    args = parser.parse_args()

    sparse = load_depth(Path(args.sparse), args.depth_scale)
    gt = load_depth(Path(args.gt), args.depth_scale)
    refined = load_refined(Path(args.refined))
    if refined.shape != gt.shape:
        raise SystemExit(f"shape mismatch: {refined.shape} vs {gt.shape}")

    missing = (sparse <= 0) & (gt > 0)
    if not missing.any():
        raise SystemExit("no pixels are missing in the sparse input")
    error = refined[missing] - gt[missing]
    abs_error = np.abs(error)
    covered = refined[missing] > 0
    print(f"sparse valid        : {100.0 * (sparse > 0).mean():.2f}%")
    print(f"evaluated (missing) : {int(missing.sum())} px "
          f"({100.0 * missing.mean():.1f}%)")
    print(f"refined coverage    : {100.0 * covered.mean():.1f}% of missing px")
    print(f"MAE  {abs_error.mean() * 100:.2f} cm   "
          f"RMSE {np.sqrt((error ** 2).mean()) * 100:.2f} cm   "
          f"median {np.median(abs_error) * 100:.2f} cm   "
          f"p90 {np.percentile(abs_error, 90) * 100:.2f} cm")
    within = [
        float(np.mean(abs_error < limit)) * 100.0
        for limit in (0.01, 0.02, 0.05, 0.10)
    ]
    print("abs err < 1cm {:.1f}%  < 2cm {:.1f}%  < 5cm {:.1f}%  < 10cm {:.1f}%"
          .format(*within))

    # RMSE is dominated by a handful of pixels (depth edges, masked holes), so
    # report a trimmed figure next to it instead of the raw one alone.
    cutoff = float(np.percentile(abs_error, 99))
    trimmed = error[abs_error <= cutoff]
    print(f"trimmed RMSE (drop worst 1% > {cutoff * 100:.1f} cm) "
          f"{np.sqrt((trimmed ** 2).mean()) * 100:.2f} cm")
    for limit in (0.10, 0.30, 0.50):
        mask = abs_error > limit
        share = 100.0 * float(mask.mean())
        if mask.any():
            gt_here = gt[missing][mask]
            print(f"  err > {limit * 100:.0f} cm: {share:.2f}% of pixels "
                  f"(their ref depth {np.median(gt_here):.2f} m median)")

    # Reference points so the numbers are readable: a constant fill and the
    # achievable error split by depth band.
    constant = np.full_like(gt, np.median(sparse[sparse > 0]))
    baseline = constant[missing] - gt[missing]
    print(f"baseline (constant {np.median(sparse[sparse > 0]):.2f} m): "
          f"MAE {np.abs(baseline).mean() * 100:.2f} cm   "
          f"RMSE {np.sqrt((baseline ** 2).mean()) * 100:.2f} cm")
    print("error by reference depth:")
    for lo, hi in ((0, 1), (1, 2), (2, 3), (3, 4), (4, 5), (5, 99)):
        band = missing & (gt >= lo) & (gt < hi)
        if not band.any():
            continue
        band_error = np.abs(refined[band] - gt[band])
        print(f"  {lo}-{hi} m: {100.0 * band.sum() / missing.sum():5.1f}% px   "
              f"MAE {band_error.mean() * 100:6.2f} cm   "
              f"median {np.median(band_error) * 100:5.2f} cm")

    if args.preview:
        panels = []
        if args.rgb:
            rgb = cv2.imread(args.rgb, cv2.IMREAD_COLOR)
            if rgb is not None:
                panels.append(("RGB", cv2.resize(rgb, (gt.shape[1], gt.shape[0]))))
        panels.append(("sparse input", colorize(sparse, 0, args.max_range)))
        panels.append(("refined", colorize(refined, 0, args.max_range)))
        panels.append(("reference", colorize(gt, 0, args.max_range)))
        gap = np.full((gt.shape[0], 8, 3), 32, dtype=np.uint8)
        row = []
        for index, (label, image) in enumerate(panels):
            if index:
                row.append(gap)
            row.append(image)
        bar = np.hstack(row)
        x = 6
        for label, image in panels:
            cv2.rectangle(bar, (x, 6), (x + 8 * len(label) + 8, 26), (0, 0, 0),
                          cv2.FILLED)
            cv2.putText(bar, label, (x + 4, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                        (230, 230, 230), 1, cv2.LINE_AA)
            x += image.shape[1] + 8
        Path(args.preview).parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(args.preview, bar)
        print(f"preview written: {args.preview}")


if __name__ == "__main__":
    main()
