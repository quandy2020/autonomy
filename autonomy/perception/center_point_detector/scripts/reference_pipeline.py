#!/usr/bin/env python3
"""Numpy reference for the Autoware-style CenterPoint pipeline.

Used to validate the C++ implementation and to generate parity fixtures:
  points -> voxels -> encoder.onnx -> scatter -> head.onnx -> decode -> NMS

Usage:
  reference_pipeline.py --model <dir with base/*.onnx> --points scan.npy \
      --out result.npz [--dump boxes.png]
"""
import argparse
import json
import math
import sys

import numpy as np

CLASS_NAMES = ["CAR", "TRUCK", "BUS", "BICYCLE", "PEDESTRIAN"]


class Config:
    def __init__(self, pkg):
        self.class_size = 5
        self.point_feature_size = 4
        self.max_point_in_voxel = 32
        self.max_voxel = 40000
        self.range_min = np.array(pkg["point_cloud_range"][:3], np.float32)
        self.range_max = np.array(pkg["point_cloud_range"][3:], np.float32)
        voxel = pkg["voxel_size"]
        self.voxel_size = np.array(voxel, np.float32)
        self.encoder_in_feature = pkg["encoder_in_feature_size"]
        self.encoder_out_feature = 32
        self.downsample_factor = pkg["downsample_factor"]
        self.range_min = self.range_min
        self.grid = ((self.range_max - self.range_min) / self.voxel_size).astype(np.int64)
        self.grid_x = int(self.grid[0])
        self.grid_y = int(self.grid[1])
        self.grid_z = int(self.grid[2])
        self.offset = self.range_min + self.voxel_size / 2.0
        self.down_grid_x = self.grid_x // self.downsample_factor
        self.down_grid_y = self.grid_y // self.downsample_factor
        self.thresholds = pkg["detection_score_thresholds"]
        self.yaw_norm = np.array(pkg["yaw_norm_thresholds"], np.float32)


def voxelize(points, cfg):
    """Returns voxel features (N,32,9), coords (N,3) as zyx, num_points (N,)."""
    mask = np.zeros(cfg.grid_x * cfg.grid_y, dtype=np.int32)
    voxels = np.zeros((cfg.grid_x * cfg.grid_y, cfg.max_point_in_voxel,
                       cfg.point_feature_size), dtype=np.float32)
    x, y, z, i = (points[:, k] for k in range(4))
    inside = ((x >= cfg.range_min[0]) & (x < cfg.range_max[0]) &
              (y >= cfg.range_min[1]) & (y < cfg.range_max[1]) &
              (z >= cfg.range_min[2]) & (z < cfg.range_max[2]))
    x = x[inside]
    y = y[inside]
    z = z[inside]
    i = i[inside]
    vx = np.floor((x - cfg.range_min[0]) / cfg.voxel_size[0]).astype(np.int64)
    vy = np.floor((y - cfg.range_min[1]) / cfg.voxel_size[1]).astype(np.int64)
    vx = np.clip(vx, 0, cfg.grid_x - 1)
    vy = np.clip(vy, 0, cfg.grid_y - 1)
    linear = (cfg.grid_x - 1 - vx) * cfg.grid_y + vy
    order = np.argsort(linear, kind="stable")
    linear = linear[order]
    pts = np.stack([x[order], y[order], z[order], i[order]], axis=1)

    counts = np.zeros(cfg.grid_x * cfg.grid_y, dtype=np.int32)
    starts = np.searchsorted(linear, np.arange(cfg.grid_x * cfg.grid_y))
    ends = np.searchsorted(linear, np.arange(cfg.grid_x * cfg.grid_y),
                           side="right")
    coords = []
    feats = []
    for cell in range(cfg.grid_x * cfg.grid_y):
        start = starts[cell]
        end = min(ends[cell], start + cfg.max_point_in_voxel)
        count = end - start
        if count <= 0:
            continue
        block = pts[start:end]
        inverted = cell // cfg.grid_y
        idy = cell % cfg.grid_y
        idx = cfg.grid_x - 1 - inverted
        mean = block[:, :3].mean(axis=0)
        offset = cfg.offset + np.array([idx, idy, 0]) * cfg.voxel_size
        out = np.zeros((cfg.max_point_in_voxel, cfg.encoder_in_feature),
                       dtype=np.float32)
        n = min(count, cfg.max_point_in_voxel)
        out[:n, 0:4] = block[:n]
        out[:n, 4:7] = block[:n, :3] - mean
        out[:n, 7:9] = block[:n, :2] - offset[:2]
        coords.append([0, idy, idx])
        feats.append(out)
    if feats:
        return (np.stack(feats), np.array(coords, np.int32),
                np.array([f.shape[0] for f in feats], np.int32))
    return (np.zeros((0, cfg.max_point_in_voxel, cfg.encoder_in_feature),
                     np.float32), np.zeros((0, 3), np.int32), np.zeros(0, np.int32))


def sigmoid(x):
    return 1.0 / (1.0 + np.exp(-x))


def decode(heatmap, reg, height, dim, rot, vel, cfg):
    cls = heatmap[0]
    labels = np.argmax(cls, axis=0)
    scores = sigmoid(np.max(cls, axis=0))
    ys, xs = np.meshgrid(np.arange(cfg.down_grid_y, dtype=np.float32),
                         np.arange(cfg.down_grid_x, dtype=np.float32),
                         indexing="ij")
    x = cfg.voxel_size[0] * cfg.downsample_factor * (xs + reg[0, 0]) + cfg.range_min[0]
    y = cfg.voxel_size[1] * cfg.downsample_factor * (ys + reg[0, 1]) + cfg.range_min[1]
    radial = np.sqrt(x * x + y * y)
    limits = np.array(cfg.thresholds["distance_bin_upper_limits"], np.float32)
    bucket = np.full(radial.shape, -1, np.int32)
    for i, limit in enumerate(limits):
        sel = (bucket < 0) & (radial < limit)
        bucket[sel] = i
    table = np.zeros((len(limits), cfg.class_size), np.float32)
    for ci, name in enumerate(CLASS_NAMES):
        table[:, ci] = cfg.thresholds["min_confidence_scores"][name]
    threshold = np.zeros(radial.shape, np.float32)
    valid_bucket = bucket >= 0
    threshold[valid_bucket] = table[bucket[valid_bucket], labels[valid_bucket]]
    yaw_sin = rot[0, 0]
    yaw_cos = rot[0, 1]
    yaw_norm = np.sqrt(yaw_sin ** 2 + yaw_cos ** 2)
    valid = (bucket >= 0) & (scores >= threshold) & (yaw_norm >= cfg.yaw_norm[labels])

    boxes = []
    for yi, xi in zip(*np.nonzero(valid)):
        label = int(labels[yi, xi])
        boxes.append(dict(
            x=float(x[yi, xi]), y=float(y[yi, xi]), z=float(height[0, 0, yi, xi]),
            w=float(np.exp(dim[0, 0, yi, xi])),
            l=float(np.exp(dim[0, 1, yi, xi])),
            h=float(np.exp(dim[0, 2, yi, xi])),
            yaw=float(np.arctan2(yaw_sin[yi, xi], yaw_cos[yi, xi])),
            vx=float(vel[0, 0, yi, xi]), vy=float(vel[0, 1, yi, xi]),
            label=label, score=float(scores[yi, xi])))
    return boxes


def circle_nms(boxes, threshold):
    boxes = sorted(boxes, key=lambda b: -b["score"])
    kept = []
    for box in boxes:
        if all((box["x"] - k["x"]) ** 2 + (box["y"] - k["y"]) ** 2 >=
               threshold ** 2 for k in kept):
            kept.append(box)
    return kept


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", required=True, help="dir with base/")
    parser.add_argument("--points", required=True, help=".npy (N,4) xyz+i")
    parser.add_argument("--out", required=True, help="result .npz")
    parser.add_argument("--nms", type=float, default=0.5)
    parser.add_argument("--fixture", default="")
    args = parser.parse_args()

    import onnxruntime as ort

    model_dir = args.model.rstrip("/")
    pkg = None
    import yaml
    with open(f"{model_dir}/ml_package.param.yaml") as stream:
        pkg = yaml.safe_load(stream)["/**"]["ros__parameters"]["model_params"]
    cfg = Config(pkg)

    points = np.load(args.points).astype(np.float32)
    print("points", points.shape)
    feats, coords, counts = voxelize(points, cfg)
    print("voxels", feats.shape, "max", coords.max(axis=0) if len(coords) else None)

    providers = [p for p in ["CUDAExecutionProvider", "CPUExecutionProvider"]
                 if p in ort.get_available_providers()]
    encoder = ort.InferenceSession(f"{model_dir}/pts_voxel_encoder.onnx",
                                   providers=providers)
    head = ort.InferenceSession(f"{model_dir}/pts_backbone_neck_head.onnx",
                                providers=providers)
    pillar = encoder.run(None, {"input_features": feats})[0]
    pillar = pillar.reshape(pillar.shape[0], -1)
    print("pillar", pillar.shape)

    spatial = np.zeros((1, cfg.encoder_out_feature, cfg.grid_y, cfg.grid_x),
                       np.float32)
    for i in range(coords.shape[0]):
        _, iy, ix = coords[i]
        spatial[0, :, iy, ix] = pillar[i]
    outs = head.run(None, {"spatial_features": spatial})
    names = [o.name for o in head.get_outputs()]
    result = dict(zip(names, outs))
    print("head outs", {k: v.shape for k, v in result.items()})

    boxes = decode(result["heatmap"], result["reg"], result["height"],
                   result["dim"], result["rot"], result["vel"], cfg)
    print("raw boxes", len(boxes))
    boxes = circle_nms(boxes, args.nms)
    print("after nms", len(boxes))
    for box in boxes[:20]:
        print(f"  {CLASS_NAMES[box['label']]:>10} score={box['score']:.3f} "
              f"xyz=({box['x']:.2f},{box['y']:.2f},{box['z']:.2f}) "
              f"lwh=({box['l']:.2f},{box['w']:.2f},{box['h']:.2f}) "
              f"yaw={box['yaw']:.2f}")

    np.savez(args.out, boxes=np.array([[b["x"], b["y"], b["z"], b["l"],
                                        b["w"], b["h"], b["yaw"],
                                        b["vx"], b["vy"], b["label"],
                                        b["score"]] for b in boxes],
                                      dtype=np.float32),
             num_voxels=np.array([coords.shape[0]], np.int32))
    if args.fixture:
        np.savez(args.fixture, points=points, voxels=feats,
                 coords=coords, counts=counts, pillar=pillar,
                 spatial=spatial,
                 heatmap=result["heatmap"], reg=result["reg"],
                 height=result["height"], dim=result["dim"],
                 rot=result["rot"], vel=result["vel"],
                 boxes=np.array([[b["x"], b["y"], b["z"], b["l"], b["w"],
                                  b["h"], b["yaw"], b["vx"], b["vy"],
                                  b["label"], b["score"]] for b in boxes],
                                dtype=np.float32))
        print("fixture", args.fixture)
    return 0


if __name__ == "__main__":
    sys.exit(main())
