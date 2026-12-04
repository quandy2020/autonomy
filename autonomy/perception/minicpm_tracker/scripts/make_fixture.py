#!/usr/bin/env python3
"""Build the C++ parity fixture for MiniCPM-RobotTrack.

Produces:
  testdata/sample_scene.png   synthetic 640x480 RGB scene
  testdata/fixture.bin        image + preprocessed tensor + tokens + waypoints
"""
import argparse
import json
import struct
import sys

import numpy as np
import torch
from PIL import Image


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--checkpoint", required=True)
    parser.add_argument("--vision-dir", required=True, help="dir with dino/siglip onnx")
    parser.add_argument("--policy", required=True, help="minicpm_policy.onnx")
    parser.add_argument("--out", required=True)
    parser.add_argument("--transformers-path", default="")
    args = parser.parse_args()
    if args.transformers_path:
        sys.path.insert(0, args.transformers_path)

    import onnxruntime as ort
    from transformers import AutoTokenizer

    # ---- synthetic scene -------------------------------------------------
    scene = np.zeros((480, 640, 3), dtype=np.uint8)
    for r in range(480):
        for c in range(640):
            scene[r, c] = (50 + c * 80 // 640, 60 + r * 90 // 480, 130)
    scene[250:430, 60:200] = (40, 180, 90)
    scene[230:430, 430:580] = (180, 90, 40)
    scene[234:326, 274:366] = (30, 200, 230)
    # The fixture stores BGR bytes for C++; PIL/PNG uses RGB.
    image = Image.fromarray(scene[:, :, ::-1])

    # ---- official preprocessing -----------------------------------------
    resized = image.convert("RGB").resize((384, 384), Image.BICUBIC)
    pixels = np.asarray(resized, dtype=np.float32) / 255.0

    dino = (pixels - np.array([0.485, 0.456, 0.406], np.float32)) / np.array(
        [0.229, 0.224, 0.225], np.float32)
    siglip = (pixels - 0.5) / 0.5
    dino_chw = np.transpose(dino, (2, 0, 1))[None].astype(np.float32)
    siglip_chw = np.transpose(siglip, (2, 0, 1))[None].astype(np.float32)

    dino_s = ort.InferenceSession(f"{args.vision_dir}/dino_patch.onnx",
                                  providers=["CUDAExecutionProvider"])
    sig_s = ort.InferenceSession(f"{args.vision_dir}/siglip_patch.onnx",
                                 providers=["CUDAExecutionProvider"])
    dino_tokens = dino_s.run(None, {"image": dino_chw})[0]
    sig_tokens = sig_s.run(None, {"image": siglip_chw})[0]
    fused = np.concatenate([dino_tokens, sig_tokens], axis=-1)[0]  # [576,1536]

    grid = fused.reshape(24, 24, 1536)
    coarse = grid.reshape(2, 12, 2, 12, 1536).mean(axis=(1, 3))  # [2,2,1536]
    fine = grid.reshape(8, 3, 8, 3, 1536).mean(axis=(1, 3))      # [8,8,1536]
    coarse = coarse.reshape(4, 1536).astype(np.float32)[None]
    fine = fine.reshape(64, 1536).astype(np.float32)[None]
    # The policy graph consumes the full 31-frame history: one coarse frame
    # is repeated so C++ and Python see identical inputs.
    coarse_history = np.repeat(coarse, 31, axis=0).reshape(1, 124, 1536)

    instruction = "Follow the person in the red shirt."
    tokenizer = AutoTokenizer.from_pretrained(args.checkpoint,
                                              trust_remote_code=True)
    text = tokenizer([instruction], return_tensors="pt", padding=True,
                     truncation=True, max_length=128)
    ids = text.input_ids.numpy().astype(np.int64)
    mask = text.attention_mask.numpy().astype(np.int64)

    policy = ort.InferenceSession(args.policy,
                                  providers=["CUDAExecutionProvider"])
    waypoints = policy.run(None, {"input_ids": ids, "attention_mask": mask,
                                  "coarse": coarse_history, "fine": fine})[0]
    print("ids", ids.tolist())
    print("waypoints", waypoints[0, 1].tolist())

    # ---- write fixture ---------------------------------------------------
    payload = {
        "instruction": instruction,
        "image_shape": [480, 640, 3],
        "token_ids": ids.reshape(-1).tolist(),
        "dino": dino_tokens.reshape(-1).tolist(),
        "siglip": sig_tokens.reshape(-1).tolist(),
        "coarse": coarse_history.reshape(-1).tolist(),
        "fine": fine.reshape(-1).tolist(),
        "waypoints": waypoints.reshape(-1).tolist(),
    }
    import os
    os.makedirs(args.out, exist_ok=True)
    with open(f"{args.out}/fixture.bin", "wb") as f:
        f.write(b"MCPTRK01")
        f.write(struct.pack("<11i", 480, 640, 3, ids.size, 576 * 384,
                            576 * 1152, 124 * 1536, 64 * 1536, 8 * 3,
                            len(instruction), 0))
        f.write(scene.astype(np.uint8).tobytes())
        f.write(instruction.encode())
        f.write(dino_chw.astype("<f4").tobytes())
        f.write(siglip_chw.astype("<f4").tobytes())
        f.write(dino_tokens.astype("<f4").tobytes())
        f.write(sig_tokens.astype("<f4").tobytes())
        f.write(coarse_history.astype("<f4").tobytes())
        f.write(fine.astype("<f4").tobytes())
        f.write(ids.reshape(-1).astype("<i8").tobytes())
        f.write(mask.reshape(-1).astype("<i8").tobytes())
        f.write(waypoints.astype("<f4").tobytes())
    image.save(f"{args.out}/sample_scene.png")
    scene_rgb = np.ascontiguousarray(scene[:, :, ::-1])
    print("fixture written to", args.out)


if __name__ == "__main__":
    main()
