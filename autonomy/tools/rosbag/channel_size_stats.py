# Copyright 2026 The Openbot Authors (duyongquan)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Print per-channel message counts and average sizes (Apollo channel_size_stats)."""

from __future__ import annotations

import argparse
from pathlib import Path

from autonomy.tools.rosbag.record_reader import RecordReader


class ChannelSizeStats:
    """Accumulate payload sizes for every (or selected) channel."""

    def add_arguments(self, parser: argparse.ArgumentParser) -> None:
        parser.add_argument("record", type=Path, help="input autolink .record")
        parser.add_argument(
            "--topics",
            nargs="*",
            default=None,
            help="optional channel whitelist; default is all channels",
        )

    def run(self, args: argparse.Namespace) -> int:
        path = args.record.expanduser().resolve()
        if not path.is_file():
            print(f"error: record not found: {path}")
            return 1
        allowed = set(args.topics) if args.topics else None
        stats: dict[str, dict[str, float]] = {}
        with RecordReader(path) as reader:
            for msg in reader.read_messages():
                if allowed is not None and msg.channel_name not in allowed:
                    continue
                entry = stats.setdefault(
                    msg.channel_name, {"total": 0.0, "num": 0.0, "type": msg.data_type}
                )
                entry["total"] += len(msg.data)
                entry["num"] += 1.0
        if not stats:
            print("no matching messages")
            return 0
        print(f"----- {path.name} -----")
        for name in sorted(stats):
            entry = stats[name]
            avg = entry["total"] / entry["num"]
            print(
                f"{name}  type={entry['type']}  num={int(entry['num'])}  "
                f"avg size={avg:.1f}  total={int(entry['total'])}"
            )
        return 0
