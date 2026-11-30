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

"""CARMEN / Freiburg CLF logs to autolink .record."""

from __future__ import annotations

import gzip
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, TextIO, Tuple

from autonomy.tools.rosbag.bag_convert_config import BagConvertConfig
from autonomy.tools.rosbag.proto_registry import ProtoRegistry
from autonomy.tools.rosbag.record_writer import RecordWriter

_SCAN_TAGS = frozenset({"FLASER", "RLASER", "ROBOTLASER1"})
_RAW_TAGS = frozenset({"RAWLASER1", "RAWLASER6"})


@dataclass(frozen=True)
class _Scan:
    time: float
    ranges: Tuple[float, ...]
    fov: float
    range_max: float


class CarmenConverter:
    """Parse CARMEN text logs and write LaserScan / Odometry / TF records."""

    def __init__(self, config: BagConvertConfig | None = None) -> None:
        self._config = config or BagConvertConfig.create_default()
        self._registry = ProtoRegistry(self._config)

    def convert_log(
        self,
        input_log: Path,
        output_record: Path,
        *,
        fov_deg: float = 180.0,
        range_min: float = 0.1,
        range_max: float = 50.0,
        mirror: bool = True,
        compress: str = "lz4",
    ) -> Tuple[int, Dict[str, int]]:
        self._registry.setup_proto_import_path()
        from automsgs.msgs.geometry_msgs.point_pb2 import Point
        from automsgs.msgs.geometry_msgs.quaternion_pb2 import Quaternion
        from automsgs.msgs.geometry_msgs.transform_pb2 import Transform
        from automsgs.msgs.geometry_msgs.transform_stamped_pb2 import TransformStamped
        from automsgs.msgs.geometry_msgs.vector3_pb2 import Vector3
        from automsgs.msgs.nav_msgs.odometry_pb2 import Odometry
        from automsgs.msgs.sensor_msgs.laser_scan_pb2 import LaserScan
        from automsgs.msgs.tf2_msgs.tf_message_pb2 import TFMessage

        scans, odoms = _parse(input_log)
        if not scans:
            raise RuntimeError(f"no laser scans in {input_log}")

        default_fov = math.radians(fov_deg)
        sign = -1.0 if mirror else 1.0
        t0 = scans[0].time
        base = 1000.0

        def ns_of(t: float) -> int:
            return int(round((base + t - t0) * 1e9))

        events: list[tuple[int, int, object]] = []
        for scan in scans:
            ns = ns_of(scan.time)
            events.append(
                (
                    ns,
                    0,
                    _make_scan(
                        LaserScan,
                        ns,
                        scan.ranges,
                        scan.fov or default_fov,
                        range_min,
                        scan.range_max or range_max,
                        mirror,
                    ),
                )
            )
        for t, x, y, th, tv, rv in odoms:
            ns = ns_of(t)
            yaw = sign * th
            events.append(
                (ns, 1, _make_odom(Odometry, Point, Quaternion, Vector3, ns, x, y, yaw, tv, sign * rv))
            )
            events.append(
                (ns, 2, _make_tf(TFMessage, TransformStamped, Transform, Vector3, Quaternion, ns, x, y, yaw))
            )
        events.sort(key=lambda item: (item[0], item[1]))

        writer = RecordWriter(compress=compress)
        writer.open_record(str(output_record))
        counts: Dict[str, int] = {}
        try:
            scan_msg = LaserScan()
            writer.write_channel(
                "/scan",
                scan_msg.DESCRIPTOR.full_name,
                RecordWriter.encode_proto_desc(scan_msg),
            )
            counts["/scan"] = 0
            if odoms:
                odom_msg = Odometry()
                tf_msg = TFMessage()
                writer.write_channel(
                    "/odom",
                    odom_msg.DESCRIPTOR.full_name,
                    RecordWriter.encode_proto_desc(odom_msg),
                )
                writer.write_channel(
                    "/tf",
                    tf_msg.DESCRIPTOR.full_name,
                    RecordWriter.encode_proto_desc(tf_msg),
                )
                writer.write_channel(
                    "/tf_static",
                    tf_msg.DESCRIPTOR.full_name,
                    RecordWriter.encode_proto_desc(tf_msg),
                )
                counts["/odom"] = 0
                counts["/tf"] = 0
                counts["/tf_static"] = 0
                ident = _make_static_tf(
                    TFMessage, TransformStamped, Transform, Vector3, Quaternion, events[0][0]
                )
                writer.write_message("/tf_static", ident.SerializeToString(), events[0][0])
                counts["/tf_static"] += 1
            for ns, kind, msg in events:
                if kind == 0:
                    channel = "/scan"
                elif kind == 1:
                    channel = "/odom"
                else:
                    channel = "/tf"
                writer.write_message(channel, msg.SerializeToString(), ns)
                counts[channel] = counts.get(channel, 0) + 1
        finally:
            writer.close_record()
        return sum(counts.values()), counts


def _sane_time(ts: float, last: float | None) -> float:
    if ts > 1e7 or ts < -1e3:
        return (last + 1e-3) if last is not None else 0.0
    return ts


def _has_tag(path: Path, tags: frozenset[str]) -> bool:
    with _open_text(path) as handle:
        for line in handle:
            token = line.split()[:1]
            if token and token[0] in tags:
                return True
    return False


def _open_text(path: Path) -> TextIO:
    if path.name.endswith(".gz"):
        return gzip.open(path, "rt", errors="replace")
    return path.open("rt", encoding="utf-8", errors="replace")


def _parse(path: Path) -> Tuple[List[_Scan], List[List[float]]]:
    use_raw = not _has_tag(path, _SCAN_TAGS)
    primary: List[_Scan] = []
    raw: List[_Scan] = []
    odoms: List[List[float]] = []
    pending: List[List[float]] = []
    last_ts: float | None = None

    def add_scan(bucket: List[_Scan], ts: float, scan: _Scan) -> float:
        nonlocal last_ts, pending, odoms
        if last_ts is not None and ts <= last_ts:
            ts = last_ts + 1e-3
        scan = _Scan(ts, scan.ranges, scan.fov, scan.range_max)
        if pending:
            t_prev = bucket[-1].time if bucket else ts - 0.2
            for k, odom in enumerate(pending, 1):
                odoms.append([t_prev + (ts - t_prev) * k / (len(pending) + 1)] + odom)
            pending = []
        bucket.append(scan)
        return ts

    with _open_text(path) as handle:
        for line in handle:
            if not line or line[0] == "#":
                continue
            parts = line.split()
            if not parts:
                continue
            tag = parts[0]
            if tag in _SCAN_TAGS or (use_raw and tag in _RAW_TAGS):
                parsed = _parse_laser(parts)
                if parsed is None:
                    continue
                ts, scan = parsed
                ts = _sane_time(ts, last_ts)
                bucket = primary if tag in _SCAN_TAGS else raw
                last_ts = add_scan(bucket, ts, scan)
            elif tag == "ODOM":
                try:
                    pending.append([float(v) for v in parts[1:6]])
                except ValueError:
                    continue
    scans = primary or raw
    if pending and scans:
        for k, odom in enumerate(pending, 1):
            odoms.append([scans[-1].time + 0.05 * k] + odom)
    return scans, odoms


def _parse_laser(parts: List[str]) -> Tuple[float, _Scan] | None:
    tag = parts[0]
    try:
        ts = float(parts[-1])
        if tag in ("FLASER", "RLASER"):
            count = int(parts[1])
            ranges = tuple(float(v) for v in parts[2 : 2 + count])
            if len(ranges) != count:
                return None
            return ts, _Scan(ts, ranges, 0.0, 0.0)
        if tag.startswith("ROBOTLASER") or tag.startswith("RAWLASER"):
            fov = float(parts[3])
            range_max = float(parts[5])
            count = int(parts[8])
            ranges = tuple(float(v) for v in parts[9 : 9 + count])
            if len(ranges) != count:
                return None
            return ts, _Scan(ts, ranges, fov, range_max)
    except (ValueError, IndexError):
        return None
    return None


def _stamp(header, ns: int) -> None:
    if ns < 0:
        ns = 0
    sec = int(ns // 1_000_000_000)
    nsec = int(ns % 1_000_000_000)
    if sec > 2_147_483_647:
        sec = 2_147_483_647
        nsec = 0
    header.stamp.sec = sec
    header.stamp.nanosec = nsec


def _quat(quaternion_cls, yaw: float):
    q = quaternion_cls()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


def _make_scan(scan_cls, ns: int, ranges: Tuple[float, ...], fov: float, rmin: float, rmax: float, mirror: bool):
    src = list(reversed(ranges)) if mirror else list(ranges)
    increment = fov / max(len(src) - 1, 1)
    msg = scan_cls()
    _stamp(msg.header, ns)
    msg.header.frame_id = "laser"
    msg.angle_min = -fov / 2.0
    msg.angle_max = -fov / 2.0 + increment * (len(src) - 1)
    msg.angle_increment = increment
    msg.range_min = float(rmin)
    msg.range_max = float(rmax)
    invalid = rmax + 1.0
    for value in src:
        if math.isfinite(value) and rmin <= value <= rmax:
            msg.ranges.append(float(value))
        else:
            msg.ranges.append(invalid)
    return msg


def _make_odom(odom_cls, point_cls, quat_cls, vec_cls, ns: int, x: float, y: float, yaw: float, tv: float, rv: float):
    msg = odom_cls()
    _stamp(msg.header, ns)
    msg.header.frame_id = "odom"
    msg.child_frame_id = "base_link"
    _stamp(msg.pose.pose.header, ns)
    msg.pose.pose.header.frame_id = "odom"
    msg.pose.pose.pose.position.x = float(x)
    msg.pose.pose.pose.position.y = float(y)
    msg.pose.pose.pose.orientation.CopyFrom(_quat(quat_cls, yaw))
    msg.pose.covariance.extend([0.0] * 36)
    msg.twist.twist.linear.x = float(tv)
    msg.twist.twist.angular.z = float(rv)
    msg.twist.covariance.extend([0.0] * 36)
    return msg


def _make_tf(tf_cls, stamped_cls, transform_cls, vec_cls, quat_cls, ns: int, x: float, y: float, yaw: float):
    msg = tf_cls()
    item = msg.transforms.add()
    _stamp(item.header, ns)
    item.header.frame_id = "odom"
    item.child_frame_id = "base_link"
    item.transform.translation.x = float(x)
    item.transform.translation.y = float(y)
    item.transform.rotation.CopyFrom(_quat(quat_cls, yaw))
    return msg


def _make_static_tf(tf_cls, stamped_cls, transform_cls, vec_cls, quat_cls, ns: int):
    msg = tf_cls()
    item = msg.transforms.add()
    _stamp(item.header, ns)
    item.header.frame_id = "base_link"
    item.child_frame_id = "laser"
    item.transform.rotation.w = 1.0
    return msg
