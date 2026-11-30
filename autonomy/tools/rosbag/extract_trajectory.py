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

"""Extract x y z qx qy qz qw from pose/odometry channels (Apollo extract_trajectory)."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import Any, TextIO

from autonomy.tools.rosbag.message_codec import MessageCodec
from autonomy.tools.rosbag.record_reader import RecordReader


class ExtractTrajectory:
    """Write timestamped poses, one line per message."""

    DEFAULT_TOPICS = (
        "/tracked_pose",
        "tracked_pose",
        "/odom",
        "odom",
        "/odometry",
        "odometry",
        "/pose",
        "pose",
    )

    def add_arguments(self, parser: argparse.ArgumentParser) -> None:
        parser.add_argument(
            "records",
            nargs="+",
            type=Path,
            help="input autolink .record file(s)",
        )
        parser.add_argument(
            "--output",
            type=Path,
            default=None,
            help="output text file; default is stdout",
        )
        parser.add_argument(
            "--topic",
            default=None,
            help="pose channel; default is the first matching PoseStamped/Odometry",
        )

    def run(self, args: argparse.Namespace) -> int:
        out = (
            args.output.expanduser().resolve().open("w", encoding="utf-8")
            if args.output
            else sys.stdout
        )
        try:
            total = 0
            for path in args.records:
                record = path.expanduser().resolve()
                if not record.is_file():
                    print(f"error: record not found: {record}", file=sys.stderr)
                    return 1
                total += self._extract_record(record, out, args.topic)
            print(f"extracted {total} poses", file=sys.stderr)
        finally:
            if out is not sys.stdout:
                out.close()
        return 0

    def _extract_record(
        self, path: Path, out: TextIO, topic: str | None
    ) -> int:
        codec = MessageCodec()
        count = 0
        selected: str | None = topic
        with RecordReader(path) as reader:
            info = reader.inspect()
            if selected is None:
                names = {channel.name for channel in info.channels}
                selected = next(
                    (name for name in self.DEFAULT_TOPICS if name in names),
                    None,
                )
            for msg in reader.read_messages():
                if selected is not None and msg.channel_name != selected:
                    continue
                try:
                    parsed = codec.parse(msg.data_type, msg.data)
                except KeyError:
                    continue
                pose = _pose_xyz_quat(parsed)
                if pose is None:
                    continue
                if selected is None:
                    selected = msg.channel_name
                stamp, x, y, z, qx, qy, qz, qw = pose
                if stamp <= 0:
                    stamp = msg.timestamp / 1e9
                out.write(
                    f"{stamp:.9f} {x} {y} {z} {qx} {qy} {qz} {qw}\n"
                )
                count += 1
        return count


def _stamp_sec(header: Any) -> float:
    stamp = getattr(header, "stamp", None)
    if stamp is None:
        return 0.0
    sec = float(getattr(stamp, "sec", 0) or 0)
    nsec = float(
        getattr(stamp, "nanosec", None)
        or getattr(stamp, "nsec", None)
        or 0
    )
    return sec + nsec * 1e-9


def _pose_xyz_quat(msg: Any) -> tuple[float, float, float, float, float, float, float, float] | None:
    name = msg.DESCRIPTOR.name
    if name == "PoseStamped":
        pose = msg.pose
        stamp = _stamp_sec(msg.header)
    elif name == "Odometry":
        pose = msg.pose.pose
        stamp = _stamp_sec(msg.header)
    elif name == "Pose":
        pose = msg
        stamp = 0.0
    else:
        return None
    p = pose.position
    o = pose.orientation
    return (stamp, p.x, p.y, p.z, o.x, o.y, o.z, o.w)
