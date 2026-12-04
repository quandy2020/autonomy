#!/usr/bin/env python3
"""Export DINOv3 and SigLIP patch-token graphs used by MiniCPM-RobotTrack.

dino_patch.onnx   : image[1,3,384,384] -> tokens[1,576,384]
siglip_patch.onnx : image[1,3,384,384] -> tokens[1,576,1152]  (grid pooled 27x27->24x24)

The fusion (concat -> 1536 dims -> 2x2 / 8x8 average pooling) happens in C++.
"""
import argparse
import sys

import numpy as np
import torch
from torch import nn
import torch.nn.functional as F


class DinoPatch(nn.Module):
    def __init__(self, model):
        super().__init__()
        self.model = model
        self.drop = 1 + int(getattr(model.config, "num_register_tokens", 0) or 0)

    def forward(self, image):
        try:
            out = self.model(pixel_values=image, interpolate_pos_encoding=True)
        except TypeError:
            out = self.model(pixel_values=image)
        return out.last_hidden_state[:, self.drop:, :]


def adaptive_pool_matrix(in_size, out_size):
    matrix = torch.zeros(out_size, in_size)
    for i in range(out_size):
        start = (i * in_size) // out_size
        end = -(-(i + 1) * in_size // out_size)
        matrix[i, start:end] = 1.0 / (end - start)
    return matrix


class SiglipPatch(nn.Module):
    def __init__(self, model, image_size=384, patch_size=14, out_side=24):
        super().__init__()
        self.model = model
        self.out_side = out_side
        self.side = image_size // patch_size
        self.register_buffer("pool_h", adaptive_pool_matrix(self.side, out_side))
        self.register_buffer("pool_w", adaptive_pool_matrix(self.side, out_side))

    def forward(self, image):
        out = self.model(pixel_values=image)
        tokens = out.last_hidden_state
        if tokens.size(1) == self.side * self.side + 1:
            tokens = tokens[:, 1:, :]
        batch, _, channels = tokens.shape
        features = tokens.transpose(1, 2).reshape(
            batch, channels, self.side, self.side)
        # 27 -> 24 is not an integer factor, so use the exact adaptive
        # average-pooling matrix (PyTorch start/end formula).
        pooled = torch.einsum("ij,bcjk,lk->bcil", self.pool_h, features,
                              self.pool_w)
        return pooled.flatten(2).transpose(1, 2).contiguous()


def export(module, path, input_name, output_name):
    image = torch.randn(1, 3, 384, 384)
    with torch.inference_mode():
        reference = module(image)
    torch.onnx.export(module, (image,), path, input_names=[input_name],
                      output_names=[output_name], opset_version=17,
                      do_constant_folding=True, dynamo=False)
    import onnx
    onnx.checker.check_model(onnx.load(path))
    import onnxruntime as ort
    session = ort.InferenceSession(path, providers=["CPUExecutionProvider"])
    got = session.run(None, {input_name: image.numpy()})[0]
    error = float(np.max(np.abs(got - reference.numpy())))
    print(path, "shape", tuple(reference.shape),
          "MB", round(len(open(path, "rb").read()) / 1e6, 1), "parity", error)
    assert tuple(reference.shape) == ((1, 576, 384) if "dino" in path
                                      else (1, 576, 1152))
    assert error < 1e-3, error


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--dino", required=True)
    parser.add_argument("--siglip", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--transformers-path", default="")
    parser.add_argument("--skip", default="")
    args = parser.parse_args()
    if args.transformers_path:
        sys.path.insert(0, args.transformers_path)
    skip = set(filter(None, args.skip.split(",")))

    if "dino" not in skip:
        from transformers import AutoModel
        dino = AutoModel.from_pretrained(args.dino).eval().float()
        export(DinoPatch(dino).eval(), f"{args.out}/dino_patch.onnx",
               "image", "tokens")
    if "siglip" not in skip:
        from transformers import SiglipVisionModel
        siglip = SiglipVisionModel.from_pretrained(args.siglip).eval().float()
        export(SiglipPatch(siglip).eval(), f"{args.out}/siglip_patch.onnx",
               "image", "tokens")


if __name__ == "__main__":
    main()
