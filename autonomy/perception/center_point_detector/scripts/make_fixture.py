#!/usr/bin/env python3
"""Build the C++ parity fixture for center_point_detector.

Inputs : KITTI-style scan (.bin, float32 x/y/z/intensity)
Outputs: fixture.bin  (magic CPFIX001, points/voxels/coords/pillar/boxes)
         kitti_000000.bin copy, boxes.txt
"""
import argparse
import struct
import sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from reference_pipeline import Config, circle_nms, decode, voxelize  # noqa: E402


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", required=True)
    parser.add_argument("--scan", required=True)
    parser.add_argument("--out", required=True)
    args = parser.parse_args()

    import onnxruntime as ort

    model = args.model.rstrip("/")
    with open(f"{model}/ml_package.param.yaml") as stream:
        pkg = yaml.safe_load(stream)["/**"]["ros__parameters"]["model_params"]
    cfg = Config(pkg)

    points = np.fromfile(args.scan, dtype=np.float32).reshape(-1, 4)
    feats, coords, _counts = voxelize(points, cfg)
    print("points", points.shape, "voxels", feats.shape)

    providers = ["CPUExecutionProvider"]
    encoder = ort.InferenceSession(f"{model}/pts_voxel_encoder.onnx",
                                   providers=providers)
    head = ort.InferenceSession(f"{model}/pts_backbone_neck_head.onnx",
                                providers=providers)
    pillar = encoder.run(None, {"input_features": feats})[0]
    pillar = pillar.reshape(pillar.shape[0], -1)

    spatial = np.zeros((1, cfg.encoder_out_feature, cfg.grid_y, cfg.grid_x),
                       np.float32)
    for i in range(coords.shape[0]):
        _, iy, ix = coords[i]
        spatial[0, :, iy, ix] = pillar[i]
    outs = head.run(None, {"spatial_features": spatial})
    names = [o.name for o in head.get_outputs()]
    result = dict(zip(names, outs))
    boxes = decode(result["heatmap"], result["reg"], result["height"],
                   result["dim"], result["rot"], result["vel"], cfg)
    raw_boxes = len(boxes)
    boxes = circle_nms(boxes, 0.5)
    print("boxes", len(boxes), "raw", raw_boxes)

    box_array = np.array([[b["x"], b["y"], b["z"], b["l"], b["w"], b["h"],
                           b["yaw"], b["vx"], b["vy"], b["label"],
                           b["score"]] for b in boxes], dtype=np.float32)

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    with open(out, "wb") as stream:
        stream.write(b"CPFIX001")
        stream.write(struct.pack("<8i", points.shape[0], coords.shape[0],
                                 box_array.shape[0], 9, 32, cfg.grid_x,
                                 raw_boxes, cfg.grid_y))
        stream.write(points.astype("<f4").tobytes())
        stream.write(feats.astype("<f4").tobytes())
        stream.write(coords.astype("<i4").tobytes())
        stream.write(pillar.astype("<f4").tobytes())
        stream.write(box_array.astype("<f4").tobytes())
    print("fixture", out, out.stat().st_size // 1024, "KiB")
    with open(out.parent / "boxes.txt", "w") as stream:
        for b in box_array:
            stream.write(" ".join(f"{v:.4f}" for v in b) + "\n")


if __name__ == "__main__":
    main()
