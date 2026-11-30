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

"""Subcommand CLI modeled on Apollo ``modules/tools/rosbag``."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from autonomy.tools.rosbag.bag_convert_cli import BagConvertCli
from autonomy.tools.rosbag.channel_size_stats import ChannelSizeStats
from autonomy.tools.rosbag.dependency_checker import DependencyChecker
from autonomy.tools.rosbag.dump_record import DumpRecord
from autonomy.tools.rosbag.extract_trajectory import ExtractTrajectory
from autonomy.tools.rosbag.record_reader import RecordReader
from autonomy.tools.rosbag.sample_record import SampleRecord
from autonomy.tools.rosbag.tf_stats import TfStats

_SUBCOMMANDS = frozenset(
    {
        "convert",
        "info",
        "dump",
        "sample",
        "stats",
        "tf-stats",
        "extract-trajectory",
        "list-types",
    }
)


class RecordInfoCli:
    """Print bag or record channel summaries."""

    def add_arguments(self, parser: argparse.ArgumentParser) -> None:
        parser.add_argument(
            "paths",
            nargs="+",
            type=Path,
            help="ROS1 .bag and/or autolink .record files",
        )

    def run(self, args: argparse.Namespace) -> int:
        convert = BagConvertCli()
        needs_bag = any(_is_bag(path) for path in args.paths)
        DependencyChecker(convert._config).check_runtime_dependencies(
            convert=needs_bag
        )
        for raw in args.paths:
            path = raw.expanduser().resolve()
            if not path.is_file():
                print(f"error: not found: {path}", file=sys.stderr)
                return 1
            if _is_bag(path):
                info = convert._converter.inspect_bag(path)
                print(f"{info.path}")
                print(
                    f"  duration: {info.duration_sec:.1f}s  "
                    f"messages: {info.message_count}"
                )
                for topic in info.topics:
                    print(
                        f"    {topic.topic:40s} {topic.msgtype:32s} "
                        f"{topic.msgcount}"
                    )
                continue
            with RecordReader(path) as reader:
                info = reader.inspect()
            print(f"{info.path}")
            print(
                f"  duration: {info.duration_sec:.1f}s  "
                f"messages: {info.message_count}  "
                f"compress: {info.compress}  "
                f"complete: {info.is_complete}"
            )
            for channel in info.channels:
                print(
                    f"    {channel.name:40s} {channel.message_type:40s} "
                    f"{channel.message_number}"
                )
        return 0


class ListTypesCli:
    """Print ROS types that map onto automsgs proto."""

    def add_arguments(self, parser: argparse.ArgumentParser) -> None:
        return

    def run(self, args: argparse.Namespace) -> int:
        convert = BagConvertCli()
        DependencyChecker(convert._config).check_runtime_dependencies(convert=False)
        for ros_type in convert._registry.list_supported_ros_types():
            print(ros_type)
        return 0


def _is_bag(path: Path) -> bool:
    name = path.name
    return name.endswith(".bag") or name.endswith(".bag_raw") or name.endswith(".bag_tf")


def _normalize_argv(argv: list[str]) -> list[str]:
    if not argv or argv[0] in ("-h", "--help"):
        return argv
    if argv[0] in _SUBCOMMANDS:
        return argv
    return ["convert", *argv]


def run_main(argv: list[str] | None = None) -> int:
    raw = list(sys.argv[1:] if argv is None else argv)
    argv = _normalize_argv(raw)
    parser = argparse.ArgumentParser(
        prog="autonomy.tools.rosbag",
        description=(
            "ROS1 bag and autolink record tools "
            "(convert, dump, sample, stats, trajectory)."
        ),
    )
    sub = parser.add_subparsers(dest="command")

    convert = BagConvertCli()
    convert_parser = sub.add_parser(
        "convert", help="ROS1 .bag → autolink .record"
    )
    convert.add_arguments(convert_parser)
    convert_parser.set_defaults(_run=convert.run)

    info = RecordInfoCli()
    info_parser = sub.add_parser("info", help="summarize .bag or .record")
    info.add_arguments(info_parser)
    info_parser.set_defaults(_run=info.run)

    list_types = ListTypesCli()
    list_parser = sub.add_parser(
        "list-types", help="list ROS types mapped to automsgs proto"
    )
    list_types.add_arguments(list_parser)
    list_parser.set_defaults(_run=list_types.run)

    dump = DumpRecord()
    dump_parser = sub.add_parser(
        "dump", help="dump record messages to .pb.txt files"
    )
    dump.add_arguments(dump_parser)
    dump_parser.set_defaults(_run=dump.run)

    sample = SampleRecord()
    sample_parser = sub.add_parser(
        "sample", help="copy a subset of record channels"
    )
    sample.add_arguments(sample_parser)
    sample_parser.set_defaults(_run=sample.run)

    stats = ChannelSizeStats()
    stats_parser = sub.add_parser(
        "stats", help="per-channel count and average size"
    )
    stats.add_arguments(stats_parser)
    stats_parser.set_defaults(_run=stats.run)

    tf_stats = TfStats()
    tf_parser = sub.add_parser("tf-stats", help="count TF parent=>child edges")
    tf_stats.add_arguments(tf_parser)
    tf_parser.set_defaults(_run=tf_stats.run)

    extract = ExtractTrajectory()
    extract_parser = sub.add_parser(
        "extract-trajectory", help="write timestamped poses from a record"
    )
    extract.add_arguments(extract_parser)
    extract_parser.set_defaults(_run=extract.run)

    if not argv:
        parser.print_help()
        return 0
    args = parser.parse_args(argv)
    run = getattr(args, "_run", None)
    if run is None:
        parser.print_help()
        return 0
    if args.command in {
        "dump",
        "sample",
        "stats",
        "tf-stats",
        "extract-trajectory",
        "info",
        "list-types",
    }:
        if args.command != "info":
            DependencyChecker().check_runtime_dependencies(
                convert=False
            )
        elif not any(_is_bag(path) for path in getattr(args, "paths", [])):
            DependencyChecker().check_runtime_dependencies(convert=False)
    return int(run(args))
