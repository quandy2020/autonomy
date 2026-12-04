#!/usr/bin/env python3
"""Load the real MiniCPM-RobotTrack checkpoint and run one policy forward.

Visual features are zero-filled because the DINOv3 weights are license-gated;
this script only verifies the 0.5B checkpoint, tokenizer, sequence assembly and
the 8x3 trajectory head used by minicpm_tracker.
"""
import argparse
import sys
import time

import numpy as np


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--checkpoint", required=True)
    parser.add_argument("--transformers-path", default="")
    args = parser.parse_args()
    if args.transformers_path:
        sys.path.insert(0, args.transformers_path)

    import torch
    from transformers import AutoModel, AutoTokenizer

    device = "cuda" if torch.cuda.is_available() else "cpu"
    dtype = torch.bfloat16 if device == "cuda" else torch.float32
    tokenizer = AutoTokenizer.from_pretrained(args.checkpoint,
                                              trust_remote_code=True)
    model = AutoModel.from_pretrained(args.checkpoint, trust_remote_code=True,
                                      torch_dtype=dtype)
    model.eval().to(device)

    text = tokenizer(["Follow the person ahead."], return_tensors="pt",
                     padding=True, truncation=True, max_length=128)
    coarse = torch.zeros(1, 31 * 4, 1536)
    coarse_t = torch.arange(31).repeat_interleave(4).unsqueeze(0)
    fine = torch.zeros(1, 64, 1536)
    fine_t = torch.full((1, 64), 31, dtype=torch.long)
    with torch.inference_mode():
        start = time.time()
        out = model(input_ids=text.input_ids.to(device),
                    attention_mask=text.attention_mask.to(device),
                    coarse_tokens=coarse.to(device),
                    coarse_time_indices=coarse_t.to(device),
                    fine_tokens=fine.to(device),
                    fine_time_indices=fine_t.to(device))
        if device == "cuda":
            torch.cuda.synchronize()
        elapsed = time.time() - start
    trajectory = out.trajectories.float().cpu().numpy()
    assert trajectory.shape == (1, 8, 3), trajectory.shape
    assert np.isfinite(trajectory).all()
    print("checkpoint:", args.checkpoint)
    print("device:", device, "forward_s:", round(elapsed, 3))
    print("trajectory_shape:", trajectory.shape)
    print("first_waypoint:", trajectory[0, 0].tolist())
    print("last_waypoint:", trajectory[0, -1].tolist())


if __name__ == "__main__":
    main()
