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

"""Dump autolink record protobuf messages to text files (Apollo dump_record)."""

from __future__ import annotations

import argparse
from pathlib import Path

from autonomy.tools.rosbag.message_codec import MessageCodec
from autonomy.tools.rosbag.record_reader import RecordReader


class DumpRecord:
    """Write one ``.pb.txt`` file per selected record message."""

    def add_arguments(self, parser: argparse.ArgumentParser) -> None:
        parser.add_argument("record", type=Path, help="input autolink .record")
        parser.add_argument(
            "out_dir",
            type=Path,
            help="output directory for dumped text files",
        )
        parser.add_argument(
            "--topic",
            default=None,
            help="dump only this channel; default dumps every channel",
        )
        parser.add_argument(
            "--start-time",
            type=float,
            default=None,
            help="start timestamp in seconds (values > 1e12 are treated as ns)",
        )
        parser.add_argument(
            "--duration",
            type=float,
            default=None,
            help="seconds after --start-time; default is the rest of the file",
        )

    def run(self, args: argparse.Namespace) -> int:
        record_path = args.record.expanduser().resolve()
        out_dir = args.out_dir.expanduser().resolve()
        if not record_path.is_file():
            print(f"error: record not found: {record_path}")
            return 1
        out_dir.mkdir(parents=True, exist_ok=True)

        start_ns = _to_ns(args.start_time)
        stop_ns = None
        if start_ns is not None and args.duration is not None:
            stop_ns = start_ns + int(args.duration * 1e9)

        codec = MessageCodec()
        seq = 0
        dumped = 0
        with RecordReader(record_path) as reader:
            for msg in reader.read_messages():
                if start_ns is not None and msg.timestamp < start_ns:
                    continue
                if stop_ns is not None and msg.timestamp >= stop_ns:
                    break
                if args.topic and msg.channel_name != args.topic:
                    seq += 1
                    continue
                stem = msg.channel_name.replace("/", "_")
                path = out_dir / f"{seq:06d}{stem}.pb.txt"
                try:
                    parsed = codec.parse(msg.data_type, msg.data)
                    text = str(parsed)
                except KeyError:
                    text = (
                        f"# unknown type {msg.data_type}\n"
                        f"# bytes={len(msg.data)}\n"
                    )
                path.write_text(text, encoding="utf-8")
                dumped += 1
                seq += 1
        print(f"dumped {dumped} messages to {out_dir}")
        return 0


def _to_ns(value: float | None) -> int | None:
    if value is None:
        return None
    if value > 1e12:
        return int(value)
    return int(value * 1e9)
