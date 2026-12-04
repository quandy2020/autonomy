#!/usr/bin/env python3
"""Convert a Hugging Face tokenizer.json into the compact binary the C++ loader
reads.

Layout (little endian):
  magic  "MCPTOK01"
  int32  vocab count,   then (int32 id, int32 len, bytes token) * count
  int32  merge count,   then (int32 l1, bytes left, int32 l2, bytes right)
  int32  special count, then (int32 id, int32 len, bytes token)
  int32  bos id

The binary form exists because autolink also compiles nlohmann::json; sharing
the same template symbols across two shared libraries crashed on parse.
"""
import argparse
import json
import struct
from pathlib import Path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--tokenizer", required=True)
    parser.add_argument("--out", required=True)
    args = parser.parse_args()

    data = json.loads(Path(args.tokenizer).read_text())
    vocab = data["model"]["vocab"]
    merges = data["model"]["merges"]
    specials = [(t["content"], t["id"]) for t in data.get("added_tokens", [])
                if t.get("content")]
    bos = vocab.get("<s>", 1)

    buf = bytearray(b"MCPTOK01")
    buf += struct.pack("<i", len(vocab))
    for token, idx in vocab.items():
        raw = token.encode("utf-8")
        buf += struct.pack("<ii", idx, len(raw)) + raw
    buf += struct.pack("<i", len(merges))
    for merge in merges:
        left, right = (merge[0], merge[1]) if isinstance(merge, list) \
            else merge.split(" ", 1)
        a, b = left.encode("utf-8"), right.encode("utf-8")
        buf += struct.pack("<i", len(a)) + a + struct.pack("<i", len(b)) + b
    buf += struct.pack("<i", len(specials))
    for content, idx in specials:
        raw = content.encode("utf-8")
        buf += struct.pack("<ii", idx, len(raw)) + raw
    buf += struct.pack("<i", bos)

    Path(args.out).write_bytes(bytes(buf))
    print(f"{args.out}: {len(buf)} bytes, vocab={len(vocab)}, "
          f"merges={len(merges)}, specials={len(specials)}")


if __name__ == "__main__":
    main()
