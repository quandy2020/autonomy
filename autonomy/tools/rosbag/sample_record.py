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

"""Filter an autolink record to a channel subset (Apollo sample_pnc_topics)."""

from __future__ import annotations

import argparse
from pathlib import Path

from autonomy.tools.rosbag.record_reader import RecordReader
from autonomy.tools.rosbag.record_writer import RecordWriter


class SampleRecord:
    """Copy selected channels from one record into another."""

    def add_arguments(self, parser: argparse.ArgumentParser) -> None:
        parser.add_argument("input", type=Path, help="input autolink .record")
        parser.add_argument("output", type=Path, help="output autolink .record")
        parser.add_argument(
            "--topics",
            nargs="+",
            required=True,
            help="channels to keep",
        )
        parser.add_argument(
            "--compress",
            choices=("lz4", "bz2", "none"),
            default="lz4",
            help="chunk compression for the sampled record",
        )

    def run(self, args: argparse.Namespace) -> int:
        src = args.input.expanduser().resolve()
        dst = args.output.expanduser().resolve()
        if not src.is_file():
            print(f"error: record not found: {src}")
            return 1
        allowed = set(args.topics)
        dst.parent.mkdir(parents=True, exist_ok=True)

        writer = RecordWriter(compress=args.compress)
        writer.open_record(str(dst))
        registered: set[str] = set()
        counts: dict[str, int] = {}
        try:
            with RecordReader(src) as reader:
                for msg in reader.read_messages():
                    if msg.channel_name not in allowed:
                        continue
                    if msg.channel_name not in registered:
                        writer.write_channel(
                            msg.channel_name, msg.data_type, msg.proto_desc
                        )
                        registered.add(msg.channel_name)
                        counts[msg.channel_name] = 0
                    writer.write_message(
                        msg.channel_name, msg.data, msg.timestamp
                    )
                    counts[msg.channel_name] += 1
        finally:
            writer.close_record()

        print(f"sampled {src.name} -> {dst}")
        for name, count in sorted(counts.items()):
            print(f"  {name}: {count}")
        missing = sorted(allowed - set(counts))
        if missing:
            print("warning: topics not in record: " + ", ".join(missing))
        return 0
