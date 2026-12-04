#!/usr/bin/env python3
"""Runtime helpers shared by the LingBot-Depth export scripts.

The upstream model drops depth tokens whose patch has no valid measurement
and relies on xFormers' variable-length attention for the ragged sequence.
A CPU-only PyTorch install has no xFormers, so this module provides:

* ``install_xformers_cpu_shim`` - a per-sequence SDPA implementation of the
  two xFormers entry points the model uses at inference time, so the upstream
  code path (with token dropping) can be executed and used as a reference;
* ``patch_attention_with_mask`` - replaces the attention forward with one that
  applies an additive key mask. Dropping invalid depth tokens is equivalent to
  masking their keys with -inf (image / cls queries never depend on the removed
  rows), which keeps the sequence length fixed and therefore exportable.
"""

from __future__ import annotations

import sys
import types

import torch
import torch.nn.functional as F


class _BlockDiagonalMask:
    """Minimal stand-in for ``xformers.ops.fmha.BlockDiagonalMask``."""

    def __init__(self, seqlens):
        self.seqlens = list(seqlens)
        self._batch_sizes = None

    @classmethod
    def from_seqlens(cls, seqlens):
        return cls(seqlens)

    def split(self, tensor):
        return list(torch.split(tensor, self.seqlens, dim=1))


def _memory_efficient_attention(q, k, v, attn_bias=None, **_kwargs):
    # xFormers layout is (batch, seq, heads, dim).
    def _sdpa(qs, ks, vs):
        return F.scaled_dot_product_attention(
            qs.transpose(1, 2), ks.transpose(1, 2), vs.transpose(1, 2)
        ).transpose(1, 2)

    if attn_bias is None:
        return _sdpa(q, k, v)
    pieces = []
    offset = 0
    for length in attn_bias.seqlens:
        pieces.append(
            _sdpa(q[:, offset:offset + length], k[:, offset:offset + length],
                  v[:, offset:offset + length]))
        offset += length
    return torch.cat(pieces, dim=1)


def install_xformers_cpu_shim() -> None:
    """Register a minimal ``xformers`` package before ``mdm`` is imported."""
    if "xformers" in sys.modules:
        return
    ops = types.ModuleType("xformers.ops")
    ops.memory_efficient_attention = _memory_efficient_attention
    ops.unbind = torch.unbind
    ops.fmha = types.SimpleNamespace(BlockDiagonalMask=_BlockDiagonalMask)
    ops.scaled_index_add = None
    ops.index_select_cat = None
    pkg = types.ModuleType("xformers")
    pkg.ops = ops
    sys.modules["xformers"] = pkg
    sys.modules["xformers.ops"] = ops


_MASK = {"value": None}


def _masked_attention_forward(self, x, attn_bias=None):
    batch, tokens, channels = x.shape
    qkv = (self.qkv(x)
           .reshape(batch, tokens, 3, self.num_heads, channels // self.num_heads)
           .permute(2, 0, 3, 1, 4))
    q, k, v = qkv.unbind(0)
    mask = _MASK["value"] if attn_bias is None else attn_bias
    out = F.scaled_dot_product_attention(q, k, v, mask)
    out = out.permute(0, 2, 1, 3).reshape(batch, tokens, channels)
    out = self.proj(out)
    return self.proj_drop(out)


def patch_attention_with_mask() -> None:
    from mdm.model.dinov2_rgbd.layers.attention import Attention, MemEffAttention

    Attention.forward = _masked_attention_forward
    MemEffAttention.forward = _masked_attention_forward


def build_token_mask(depth: torch.Tensor, rows: int, cols: int,
                     num_prefix_tokens: int, patch_size: int = 14) -> torch.Tensor:
    """Replicate ``depth_masking`` as an additive attention mask.

    A patch is invalid when it contains no pixel inside the upstream valid
    range (-9.5, 200). Token order is [prefix..., image, depth].
    """
    batch = depth.shape[0]
    padded = F.interpolate(depth.unsqueeze(1),
                           (rows * patch_size, cols * patch_size),
                           mode="nearest")
    padded = torch.nan_to_num(padded, nan=0.0, posinf=0.0, neginf=0.0)
    raw = padded.masked_fill(padded == 0, -10.0)
    pixels = raw.view(batch, 1, rows, patch_size, cols, patch_size)
    pixels = pixels.permute(0, 2, 4, 1, 3, 5).reshape(batch, rows * cols, -1)
    valid = (pixels >= -9.5) & (pixels <= 200.0)
    depth_valid = valid.to(padded.dtype).sum(-1) >= 1.0

    keep = torch.cat([
        torch.ones(batch, num_prefix_tokens, dtype=torch.bool,
                   device=depth.device),
        torch.ones(batch, rows * cols, dtype=torch.bool, device=depth.device),
        depth_valid,
    ], dim=1)
    keys = keep[:, None, None, :]
    zeros = torch.zeros(keys.shape, dtype=padded.dtype, device=depth.device)
    return zeros.masked_fill(~keys, float("-inf"))


def set_attention_mask(mask: torch.Tensor) -> None:
    _MASK["value"] = mask


def clear_attention_mask() -> None:
    _MASK["value"] = None
