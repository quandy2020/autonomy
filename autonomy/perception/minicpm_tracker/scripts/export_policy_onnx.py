#!/usr/bin/env python3
"""Export MiniCPM-RobotTrack policy (0.5B) to ONNX with static marker layout.

Canonical layout used by the official realtime server:
  history  : 31 frames x 4 coarse tokens, one marker before each group
  current  : 1 marker (t=31) + 64 fine tokens
  control  : 1 query token appended at the end

Inputs : input_ids[1,T], attention_mask[1,T], coarse[1,124,1536], fine[1,64,1536]
Output : trajectories[1,8,3]
"""
import argparse
import sys

import numpy as np
import torch
from torch import nn


class PolicyWrapper(nn.Module):
    def __init__(self, model):
        super().__init__()
        self.model = model
        self.history = int(model.config.history_frames)
        self.coarse_per_frame = int(model.config.coarse_tokens_per_frame)
        self.fine_tokens = int(model.config.fine_tokens_current_frame)

    def forward(self, input_ids, attention_mask, coarse, fine):
        m = self.model
        batch = coarse.size(0)
        history_len = self.history * self.coarse_per_frame

        text = m.backbone.get_input_embeddings()(input_ids)
        hist = m.vision_projector(coarse)
        dim = hist.size(-1)
        hist = hist.view(batch, self.history, self.coarse_per_frame, dim)

        hist_marker = (
            m.temporal_markers.time_embedding.weight[: self.history]
            + m.temporal_markers.stream_embedding.weight[0]
            + m.temporal_markers.camera_embedding.weight[0]
        )
        hist_marker = hist_marker.view(1, self.history, 1, dim).expand(
            batch, -1, -1, -1)
        hist = torch.cat((hist_marker, hist), dim=2).reshape(
            batch, history_len + self.history, dim)

        cur = m.vision_projector(fine)
        cur_marker = (
            m.temporal_markers.time_embedding.weight[self.history]
            + m.temporal_markers.stream_embedding.weight[1]
            + m.temporal_markers.camera_embedding.weight[0]
        ).view(1, 1, dim).expand(batch, -1, -1)
        cur = torch.cat((cur_marker, cur), dim=1)

        query = m.control_query.expand(batch, -1, -1)
        sequence = torch.cat((text, hist, cur, query), dim=1)
        sequence = sequence.to(m.backbone.get_input_embeddings().weight.dtype)

        ones_hist = torch.ones(batch, hist.size(1), dtype=attention_mask.dtype,
                               device=attention_mask.device)
        ones_cur = torch.ones(batch, cur.size(1), dtype=attention_mask.dtype,
                              device=attention_mask.device)
        ones_q = torch.ones(batch, 1, dtype=attention_mask.dtype,
                            device=attention_mask.device)
        mask = torch.cat((attention_mask, ones_hist, ones_cur, ones_q), dim=1)

        out = m.backbone(inputs_embeds=sequence, attention_mask=mask,
                         use_cache=False, return_dict=True)
        state = out.last_hidden_state[:, -1].to(
            next(m.trajectory_head.parameters()).dtype)
        normalized = m.trajectory_head(state)
        return normalized * m.output_scale.to(normalized.dtype)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--checkpoint", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--transformers-path", default="")
    parser.add_argument("--fp16", action="store_true")
    args = parser.parse_args()
    if args.transformers_path:
        sys.path.insert(0, args.transformers_path)

    from transformers import AutoModel, AutoTokenizer

    tokenizer = AutoTokenizer.from_pretrained(args.checkpoint,
                                              trust_remote_code=True)
    model = AutoModel.from_pretrained(args.checkpoint, trust_remote_code=True,
                                      attn_implementation="eager")
    model.eval()
    model = model.half() if args.fp16 else model.float()

    wrapper = PolicyWrapper(model).eval()
    dtype = torch.float16 if args.fp16 else torch.float32

    instruction = "Follow the person in the red shirt."
    text = tokenizer([instruction], return_tensors="pt", padding=True,
                     truncation=True, max_length=128)
    batch = 1
    coarse = torch.zeros(batch, 31 * 4, 1536, dtype=dtype)
    fine = torch.zeros(batch, 64, 1536, dtype=dtype)
    inputs = (text.input_ids, text.attention_mask, coarse, fine)

    with torch.inference_mode():
        reference = wrapper(*inputs)

    for name, tensor in (("coarse", coarse), ("fine", fine)):
        for i, value in enumerate([0.02, -0.05, 0.1, 0.03]):
            tensor.view(batch, -1, 1536)[0, i, :] = value
    with torch.inference_mode():
        reference = wrapper(*inputs)

    onnx_path = args.out
    torch.onnx.export(
        wrapper,
        inputs,
        onnx_path,
        input_names=["input_ids", "attention_mask", "coarse", "fine"],
        output_names=["trajectories"],
        dynamic_axes={"input_ids": {1: "text_len"},
                      "attention_mask": {1: "text_len"}},
        opset_version=17,
        do_constant_folding=True,
        dynamo=False,
    )

    import onnx
    graph = onnx.load(onnx_path)
    onnx.checker.check_model(graph)
    import onnxruntime as ort

    providers = ["CUDAExecutionProvider", "CPUExecutionProvider"]         if args.fp16 else ["CPUExecutionProvider"]
    session = ort.InferenceSession(onnx_path, providers=providers)
    got = session.run(None, {
        "input_ids": text.input_ids.numpy(),
        "attention_mask": text.attention_mask.numpy(),
        "coarse": coarse.float().numpy(),
        "fine": fine.float().numpy(),
    })[0]
    ref = reference.float().numpy()
    error = float(np.max(np.abs(got - ref)))
    print("onnx", onnx_path, round(len(open(onnx_path, 'rb').read()) / 1e6, 1),
          "MB")
    print("parity_max", error)
    print("ref_first", ref[0, 0].tolist())
    print("ref_last", ref[0, -1].tolist())
    assert error < 5e-3, error


if __name__ == "__main__":
    main()
