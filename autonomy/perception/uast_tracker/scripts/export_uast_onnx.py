#!/usr/bin/env python3
"""Export the UAST tracking policy to ONNX and write a C++ parity fixture.

The published UAST checkpoint (saved/UAST_track/epoch50.pth) contains the
simplified tracking network from policy/uast_network.py:

    depth [1, 1, 96, 160] + mask [1, 1, 24, 40] + obs [1, 9, 3, 5]
        -> endstate [1, 9, 3, 5] (tanh), score [1, 3, 5] (softplus)

The paper's RGB target branch (AlexNet + correlation) is *not* part of this
checkpoint; the deployment keeps the tracked-target mask as the input, which
is what the open-source test driver feeds the network as well.

Usage (inside SpaceHero):

    /opt/venv/bin/python export_uast_onnx.py \
        --source /workspace/autonomy/data/uast-source \
        --out /workspace/autonomy/src/autonomy/autonomy/perception/uast_tracker
"""

import argparse
import os
import struct
import sys

import numpy as np
import torch
from torch import nn


IMAGE_HEIGHT = 96
IMAGE_WIDTH = 160
MASK_HEIGHT = 24
MASK_WIDTH = 40
HORIZON_NUM = 5
VERTICAL_NUM = 3
RADIO_RANGE = 5.0
VEL_MAX = 6.0
ACC_MAX = 6.0
HORIZON_ANCHOR_FOV = 30.0
VERTICAL_ANCHOR_FOV = 30.0
HORIZON_FOV = 90.0
VERTICAL_FOV = 60.0


class TrackNet(nn.Module):
    """Mirror of policy.uast_network.UASTNetworkTrack without the YAML import."""

    def __init__(self, observation_dim=9, output_dim=10, hidden_state=64):
        super().__init__()
        from policy.models.backbone import MaskBackbone, YopoBackbone
        from policy.models.head import YopoHead

        self.image_backbone = YopoBackbone(hidden_state)
        self.mask_backbone = MaskBackbone(hidden_state // 8)
        self.state_backbone = nn.Sequential()
        self.yopo_head = YopoHead(
            hidden_state + hidden_state // 8 + observation_dim, output_dim)

    def forward(self, depth, mask, obs):
        depth_feature = self.image_backbone(depth)
        mask_feature = self.mask_backbone(mask)
        obs_feature = self.state_backbone(obs)
        x = torch.cat((obs_feature, depth_feature, mask_feature), 1)
        out = self.yopo_head(x)
        endstate = torch.tanh(out[:, :9])
        score = torch.nn.functional.softplus(out[:, 9])
        return endstate, score


def lattice():
    """Port of policy.primitive.LatticePrimitive for the configured 3x5 grid."""
    direction_diff = (HORIZON_FOV / 180.0 * np.pi) / HORIZON_NUM
    altitude_diff = (VERTICAL_FOV / 180.0 * np.pi) / VERTICAL_NUM
    yaw = np.zeros((VERTICAL_NUM * HORIZON_NUM,), dtype=np.float32)
    pitch = np.zeros_like(yaw)
    rot = np.zeros((VERTICAL_NUM * HORIZON_NUM, 3, 3), dtype=np.float32)
    k = 0
    for i in range(VERTICAL_NUM):
        for j in range(HORIZON_NUM):
            alpha = -direction_diff * (HORIZON_NUM - 1) / 2 + j * direction_diff
            beta = -altitude_diff * (VERTICAL_NUM - 1) / 2 + i * altitude_diff
            yaw[k] = alpha
            pitch[k] = beta
            ca, sa = np.cos(alpha), np.sin(alpha)
            cb, sb = np.cos(-beta), np.sin(-beta)
            rz = np.array([[ca, -sa, 0.0], [sa, ca, 0.0], [0.0, 0.0, 1.0]])
            ry = np.array([[cb, 0.0, sb], [0.0, 1.0, 0.0], [-sb, 0.0, cb]])
            rot[k] = rz @ ry
            k += 1
    return yaw, pitch, rot


def pred_to_endstate(pred):
    """Port of StateTransform.pred_to_endstate_cpu for one/all lattice cells."""
    yaw, pitch, rot = lattice()
    yaw = yaw[::-1]
    pitch = pitch[::-1]
    rot = rot[::-1]
    delta_yaw = pred[:, 0] * (0.5 * HORIZON_ANCHOR_FOV / 180.0 * np.pi)
    delta_pitch = pred[:, 1] * (0.5 * VERTICAL_ANCHOR_FOV / 180.0 * np.pi)
    radio = (pred[:, 2] + 1.0) * RADIO_RANGE
    y = yaw + delta_yaw
    p = pitch + delta_pitch
    pos = np.stack([
        np.cos(p) * np.cos(y) * radio,
        np.cos(p) * np.sin(y) * radio,
        np.sin(p) * radio,
    ], axis=1)
    vel = np.einsum("nij,nj->ni", rot, pred[:, 3:6] * VEL_MAX)
    acc = np.einsum("nij,nj->ni", rot, pred[:, 6:9] * ACC_MAX)
    return np.concatenate([pos, vel, acc], axis=1).astype(np.float32)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", required=True,
                        help="UAST/UAST checkout (contains policy/)")
    parser.add_argument("--out", required=True,
                        help="uast_tracker package directory")
    parser.add_argument("--weights", default=None)
    args = parser.parse_args()

    sys.path.insert(0, args.source)
    weights = args.weights or os.path.join(
        args.source, "saved", "UAST_track", "epoch50.pth")
    model_dir = os.path.join(args.out, "models")
    testdata_dir = os.path.join(args.out, "testdata")
    os.makedirs(model_dir, exist_ok=True)
    os.makedirs(testdata_dir, exist_ok=True)

    model = TrackNet()
    state = torch.load(weights, map_location="cpu", weights_only=True)
    model.load_state_dict(state)
    model.eval()

    rng = np.random.RandomState(7)
    depth = np.zeros((1, 1, IMAGE_HEIGHT, IMAGE_WIDTH), dtype=np.float32)
    # Smooth floor/wall gradient with a few closer blocks: a plausible
    # inpainted depth frame rather than noise.
    xs = np.linspace(0.0, 1.0, IMAGE_WIDTH, dtype=np.float32)
    ys = np.linspace(0.0, 1.0, IMAGE_HEIGHT, dtype=np.float32)
    grid = 1.2 + 14.0 * np.sqrt(xs[None, :] ** 2 + (0.35 * ys[:, None]) ** 2)
    depth[0, 0] = grid
    for _ in range(5):
        u = rng.randint(4, IMAGE_WIDTH - 24)
        v = rng.randint(4, IMAGE_HEIGHT - 24)
        depth[0, 0, v:v + 20, u:u + 18] = rng.uniform(1.0, 6.0)
    depth = np.clip(depth, 0.02, 1.0)

    mask = np.zeros((1, 1, MASK_HEIGHT, MASK_WIDTH), dtype=np.float32)
    mask[0, 0, 9:15, 20:26] = 1.0
    obs = np.array([
        0.42, 0.05, -0.02,
        0.10, -0.04, 0.02,
        0.95, 0.30, -0.10,
    ], dtype=np.float32)
    yaw, pitch, rot = lattice()
    rot = rot[::-1]
    obs_lattice = np.einsum("ij,njk->nik", obs.reshape(3, 3), rot)
    obs_input = obs_lattice.transpose(0, 2, 1).reshape(1, 9, VERTICAL_NUM,
                                                      HORIZON_NUM)
    obs_input = np.ascontiguousarray(obs_input, dtype=np.float32)

    depth_t = torch.from_numpy(depth)
    mask_t = torch.from_numpy(mask)
    obs_t = torch.from_numpy(obs_input)
    with torch.no_grad():
        endstate, score = model(depth_t, mask_t, obs_t)

    onnx_path = os.path.join(model_dir, "uast_track.onnx")
    torch.onnx.export(
        model,
        (depth_t, mask_t, obs_t),
        onnx_path,
        input_names=["depth", "mask", "obs"],
        output_names=["endstate", "score"],
        opset_version=17,
        do_constant_folding=True,
        dynamo=False,
    )

    import onnx
    graph = onnx.load(onnx_path)
    onnx.checker.check_model(graph)

    import onnxruntime as ort
    session = ort.InferenceSession(onnx_path, providers=["CPUExecutionProvider"])
    got = session.run(None, {
        "depth": depth,
        "mask": mask,
        "obs": obs_input,
    })
    err_end = float(np.max(np.abs(got[0] - endstate.numpy())))
    err_score = float(np.max(np.abs(got[1] - score.numpy())))
    assert err_end < 1e-4 and err_score < 1e-4, (err_end, err_score)

    pred = endstate.numpy().reshape(9, VERTICAL_NUM * HORIZON_NUM).T
    body = pred_to_endstate(pred)

    fixture = os.path.join(testdata_dir, "uast_track_fixture.bin")
    arrays = [
        depth.reshape(-1), mask.reshape(-1), obs_input.reshape(-1),
        endstate.numpy().reshape(-1), score.numpy().reshape(-1),
        body.reshape(-1),
    ]
    with open(fixture, "wb") as f:
        f.write(b"UASTFIX1")
        f.write(struct.pack("<6i", *[a.size for a in arrays]))
        for a in arrays:
            f.write(np.asarray(a, dtype="<f4").tobytes())

    print(f"onnx: {onnx_path} ({os.path.getsize(onnx_path) / 1e6:.1f} MB)")
    print(f"fixture: {fixture}")
    print(f"parity: max|d_endstate|={err_end:.3e} max|d_score|={err_score:.3e}")
    print(f"score range: [{score.min():.3f}, {score.max():.3f}] "
          f"best cell={int(np.argmin(score.numpy()))}")


if __name__ == "__main__":
    main()
