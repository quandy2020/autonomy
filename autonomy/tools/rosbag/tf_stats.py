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

"""Count TF parent=>child pairs in a record (Apollo tf_stats)."""

from __future__ import annotations

import argparse
from pathlib import Path

from autonomy.tools.rosbag.message_codec import MessageCodec
from autonomy.tools.rosbag.record_reader import RecordReader


class TfStats:
    """Summarize frame edges published on ``/tf`` / ``/tf_static``."""

    DEFAULT_CHANNELS = ("/tf", "tf", "/tf_static", "tf_static")

    def add_arguments(self, parser: argparse.ArgumentParser) -> None:
        parser.add_argument("record", type=Path, help="input autolink .record")
        parser.add_argument(
            "--channel",
            action="append",
            dest="channels",
            default=None,
            help="TF channel (repeatable); default /tf and /tf_static",
        )

    def run(self, args: argparse.Namespace) -> int:
        path = args.record.expanduser().resolve()
        if not path.is_file():
            print(f"error: record not found: {path}")
            return 1
        channels = set(args.channels or self.DEFAULT_CHANNELS)
        codec = MessageCodec()
        counts: dict[str, int] = {}
        messages = 0
        with RecordReader(path) as reader:
            for msg in reader.read_messages():
                if msg.channel_name not in channels:
                    continue
                try:
                    parsed = codec.parse(msg.data_type, msg.data)
                except KeyError:
                    continue
                transforms = getattr(parsed, "transforms", None)
                if transforms is None:
                    continue
                messages += 1
                for transform in transforms:
                    parent = transform.header.frame_id
                    child = transform.child_frame_id
                    key = f"{parent}=>{child}"
                    counts[key] = counts.get(key, 0) + 1
        print(f"tf messages: {messages}")
        print(f"tf stats: {counts}")
        return 0
