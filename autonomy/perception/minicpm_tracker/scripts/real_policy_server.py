#!/usr/bin/env python3
"""Diagnostic /eval_dual server backed by the real MiniCPM-RobotTrack model.

Zero visual features are used because DINOv3 is license-gated. This validates
the real 0.5B checkpoint and the C++ component's HTTP/JSON contract; it is not
a substitute for the official DINO/SigLIP feature pipeline.
"""
import argparse
import json
import sys
import time
from http.server import BaseHTTPRequestHandler, HTTPServer

import numpy as np


class Handler(BaseHTTPRequestHandler):
    model = None
    tokenizer = None
    device = "cpu"
    text = None

    def do_POST(self):
        length = int(self.headers.get("Content-Length", "0"))
        self.rfile.read(length)
        import torch

        start = time.time()
        with torch.inference_mode():
            out = self.model(
                input_ids=self.text.input_ids.to(self.device),
                attention_mask=self.text.attention_mask.to(self.device),
                coarse_tokens=torch.zeros(1, 124, 1536, device=self.device),
                coarse_time_indices=torch.arange(31, device=self.device)
                .repeat_interleave(4).unsqueeze(0),
                fine_tokens=torch.zeros(1, 64, 1536, device=self.device),
                fine_time_indices=torch.full((1, 64), 31, dtype=torch.long,
                                             device=self.device),
            )
        elapsed = (time.time() - start) * 1000.0
        waypoints = out.trajectories.float().cpu().numpy()[0].tolist()
        payload = {
            "waypoints": waypoints,
            "base_velocity": [0.12, 0.0, 0.05],
            "e2e_ms": elapsed,
        }
        body = json.dumps(payload).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *_args):
        pass


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--checkpoint", required=True)
    parser.add_argument("--transformers-path", default="")
    parser.add_argument("--port", type=int, default=5801)
    args = parser.parse_args()
    if args.transformers_path:
        sys.path.insert(0, args.transformers_path)
    import torch
    from transformers import AutoModel, AutoTokenizer

    device = "cuda" if torch.cuda.is_available() else "cpu"
    dtype = torch.bfloat16 if device == "cuda" else torch.float32
    Handler.tokenizer = AutoTokenizer.from_pretrained(
        args.checkpoint, trust_remote_code=True)
    Handler.model = AutoModel.from_pretrained(
        args.checkpoint, trust_remote_code=True, torch_dtype=dtype)
    Handler.model.eval().to(device)
    Handler.device = device
    Handler.text = Handler.tokenizer(
        ["Follow the person ahead."], return_tensors="pt", padding=True,
        truncation=True, max_length=128)
    print("MiniCPM-RobotTrack ready on", device, flush=True)
    HTTPServer(("127.0.0.1", args.port), Handler).serve_forever()


if __name__ == "__main__":
    main()
