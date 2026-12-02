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

"""Oxford Spires raw lidar/IMU to autolink .record (Argus /points + /imu)."""

from __future__ import annotations

from pathlib import Path
from typing import Dict, Iterable, List, Tuple

import numpy as np

from autonomy.tools.rosbag.bag_convert_config import BagConvertConfig
from autonomy.tools.rosbag.proto_registry import ProtoRegistry
from autonomy.tools.rosbag.record_writer import RecordWriter, atomic_record_writer

_PCD_TYPE = {
    ("F", 4): "<f4",
    ("F", 8): "<f8",
    ("U", 1): "<u1",
    ("U", 2): "<u2",
    ("U", 4): "<u4",
    ("I", 1): "<i1",
    ("I", 2): "<i2",
    ("I", 4): "<i4",
}


class OxfordSpiresConverter:
    """Write one record per sequence from ``raw/lidar-clouds`` and ``raw/imu.csv``."""

    def __init__(self, config: BagConvertConfig | None = None) -> None:
        self._config = config or BagConvertConfig.create_default()
        self._registry = ProtoRegistry(self._config)

    def convert_sequence(
        self,
        sequence_dir: Path,
        output_record: Path,
        *,
        compress: str = "lz4",
        include_gt: bool = True,
    ) -> Tuple[int, Dict[str, int]]:
        self._registry.setup_proto_import_path()
        from automsgs.msgs.geometry_msgs.pose_stamped_pb2 import PoseStamped
        from automsgs.msgs.sensor_msgs.imu_pb2 import Imu
        from automsgs.msgs.sensor_msgs.point_cloud2_pb2 import PointCloud2

        raw = _raw_dir(sequence_dir)
        lidar_dir = raw / "lidar-clouds"
        imu_csv = raw / "imu.csv"
        clouds = sorted(lidar_dir.glob("*.pcd"))
        if not clouds:
            raise RuntimeError(f"no pcd under {lidar_dir}")
        if not imu_csv.is_file():
            raise RuntimeError(f"missing {imu_csv}")

        # Commit only a fully indexed record. An input/IO failure must not
        # publish a partial record or replace a previous valid conversion.
        counts: Dict[str, int] = {}
        with atomic_record_writer(output_record, compress) as writer:
            cloud0 = PointCloud2()
            imu0 = Imu()
            writer.write_channel(
                "/points", cloud0.DESCRIPTOR.full_name, RecordWriter.encode_proto_desc(cloud0)
            )
            writer.write_channel(
                "/imu", imu0.DESCRIPTOR.full_name, RecordWriter.encode_proto_desc(imu0)
            )
            counts["/points"] = 0
            counts["/imu"] = 0
            gt_path = _gt_path(sequence_dir) if include_gt else None
            if gt_path is not None:
                pose0 = PoseStamped()
                writer.write_channel(
                    "/gt", pose0.DESCRIPTOR.full_name, RecordWriter.encode_proto_desc(pose0)
                )
                counts["/gt"] = 0

            extras: List[Tuple[int, int, bytes]] = []
            for imu_ns, imu_payload in _iter_imu(imu_csv):
                extras.append((imu_ns, 1, imu_payload))
            if gt_path is not None:
                for gt_ns, gt_payload in _iter_tum(gt_path):
                    extras.append((gt_ns, 2, gt_payload))
            extras.sort(key=lambda item: (item[0], item[1]))

            extra_i = 0
            for index, pcd in enumerate(clouds, 1):
                cloud_ns = _stem_to_ns(pcd.stem)
                while extra_i < len(extras) and extras[extra_i][0] <= cloud_ns:
                    ns, kind, payload = extras[extra_i]
                    channel = "/imu" if kind == 1 else "/gt"
                    writer.write_message(channel, payload, ns)
                    counts[channel] += 1
                    extra_i += 1
                payload = _pcd_to_pointcloud2(pcd, cloud_ns)
                writer.write_message("/points", payload, cloud_ns)
                counts["/points"] += 1
                if index % 200 == 0:
                    print(f"  clouds {index}/{len(clouds)}", flush=True)
            while extra_i < len(extras):
                ns, kind, payload = extras[extra_i]
                channel = "/imu" if kind == 1 else "/gt"
                writer.write_message(channel, payload, ns)
                counts[channel] += 1
                extra_i += 1
        return sum(counts.values()), counts


def _raw_dir(sequence_dir: Path) -> Path:
    if (sequence_dir / "lidar-clouds").is_dir():
        return sequence_dir
    return sequence_dir / "raw"


def _gt_path(sequence_dir: Path) -> Path | None:
    # Only measured ground truth may be published on /gt. VILENS and HBA
    # outputs are estimated reference trajectories, even if a copied file
    # happens to be named gt.tum.
    candidates = [
        sequence_dir / "processed" / "trajectory" / "gt-tum.txt",
    ]
    for path in candidates:
        if path.is_file():
            return path
    return None


def _stem_to_ns(stem: str) -> int:
    return int(round(float(stem) * 1e9))


def _stamp(header, ns: int) -> None:
    if ns < 0:
        ns = 0
    header.stamp.sec = int(ns // 1_000_000_000)
    header.stamp.nanosec = int(ns % 1_000_000_000)


def _iter_imu(path: Path) -> Iterable[Tuple[int, bytes]]:
    from automsgs.msgs.sensor_msgs.imu_pb2 import Imu

    with path.open("r", encoding="utf-8", errors="replace") as handle:
        header = handle.readline()
        if "acc_x" not in header:
            handle.seek(0)
        for line in handle:
            parts = line.strip().split(",")
            if len(parts) < 8:
                continue
            try:
                sec = int(parts[0])
                nsec = int(parts[1])
                ax, ay, az = (float(parts[2]), float(parts[3]), float(parts[4]))
                gx, gy, gz = (float(parts[5]), float(parts[6]), float(parts[7]))
            except ValueError:
                continue
            ns = sec * 1_000_000_000 + nsec
            msg = Imu()
            _stamp(msg.header, ns)
            msg.header.frame_id = "imu_link"
            msg.orientation.w = 1.0
            msg.orientation_covariance.extend([-1.0] + [0.0] * 8)
            msg.angular_velocity.x = gx
            msg.angular_velocity.y = gy
            msg.angular_velocity.z = gz
            msg.angular_velocity_covariance.extend([0.0] * 9)
            msg.linear_acceleration.x = ax
            msg.linear_acceleration.y = ay
            msg.linear_acceleration.z = az
            msg.linear_acceleration_covariance.extend([0.0] * 9)
            yield ns, msg.SerializeToString()


def _iter_tum(path: Path) -> Iterable[Tuple[int, bytes]]:
    from automsgs.msgs.geometry_msgs.pose_stamped_pb2 import PoseStamped

    with path.open("r", encoding="utf-8", errors="replace") as handle:
        for line in handle:
            if not line or line[0] == "#":
                continue
            parts = line.split()
            if len(parts) < 8:
                continue
            try:
                t, x, y, z, qx, qy, qz, qw = (float(v) for v in parts[:8])
            except ValueError:
                continue
            ns = int(round(t * 1e9))
            msg = PoseStamped()
            _stamp(msg.header, ns)
            msg.header.frame_id = "map"
            msg.pose.position.x = x
            msg.pose.position.y = y
            msg.pose.position.z = z
            msg.pose.orientation.x = qx
            msg.pose.orientation.y = qy
            msg.pose.orientation.z = qz
            msg.pose.orientation.w = qw
            yield ns, msg.SerializeToString()


def _pcd_to_pointcloud2(path: Path, stamp_ns: int) -> bytes:
    from automsgs.msgs.sensor_msgs.point_cloud2_pb2 import PointCloud2
    from automsgs.msgs.sensor_msgs.point_field_pb2 import PointField

    points = _read_pcd_xyzit(path)
    msg = PointCloud2()
    _stamp(msg.header, stamp_ns)
    msg.header.frame_id = "lidar_link"
    msg.height = 1
    msg.width = int(points.shape[0])
    msg.is_bigendian = False
    msg.is_dense = True
    msg.point_step = 24
    msg.row_step = msg.point_step * msg.width
    for name, offset, dtype in (
        ("x", 0, PointField.FLOAT32),
        ("y", 4, PointField.FLOAT32),
        ("z", 8, PointField.FLOAT32),
        ("intensity", 12, PointField.FLOAT32),
        ("timestamp", 16, PointField.FLOAT64),
    ):
        field = msg.fields.add()
        field.name = name
        field.offset = offset
        field.datatype = dtype
        field.count = 1
    packed = np.empty(
        points.shape[0],
        dtype=[
            ("x", "<f4"),
            ("y", "<f4"),
            ("z", "<f4"),
            ("intensity", "<f4"),
            ("timestamp", "<f8"),
        ],
    )
    packed["x"] = points["x"]
    packed["y"] = points["y"]
    packed["z"] = points["z"]
    packed["intensity"] = points["intensity"]
    packed["timestamp"] = points["t"]
    msg.data = packed.tobytes()
    return msg.SerializeToString()


def _read_pcd_xyzit(path: Path) -> np.ndarray:
    header: dict[str, str] = {}
    offset = 0
    with path.open("rb") as handle:
        while True:
            line = handle.readline()
            if not line:
                raise RuntimeError(f"truncated pcd header: {path}")
            text = line.decode("ascii", errors="replace").strip()
            if text.startswith("#") or not text:
                continue
            key, _, value = text.partition(" ")
            header[key.upper()] = value.strip()
            if key.upper() == "DATA":
                offset = handle.tell()
                break
    if header.get("DATA", "").lower() != "binary":
        raise RuntimeError(f"unsupported pcd DATA mode in {path}: {header.get('DATA')}")
    fields = header["FIELDS"].split()
    sizes = [int(v) for v in header["SIZE"].split()]
    types = header["TYPE"].split()
    counts = [int(v) for v in header["COUNT"].split()]
    npoints = int(header.get("POINTS") or header["WIDTH"])
    dtype_fields = []
    names: dict[str, str] = {}
    for index, (name, size, ptype, count) in enumerate(zip(fields, sizes, types, counts)):
        np_type = _PCD_TYPE[(ptype, size)]
        field_name = name if name != "_" else f"_pad{index}"
        if count == 1:
            dtype_fields.append((field_name, np_type))
        else:
            dtype_fields.append((field_name, np_type, (count,)))
        if name in {"x", "y", "z", "intensity", "timestamp", "time", "t"}:
            names[name] = field_name
    if npoints <= 0:
        raise RuntimeError(f"invalid PCD point count in {path}: {npoints}")
    raw = np.fromfile(path, dtype=np.dtype(dtype_fields), count=npoints, offset=offset)
    if raw.size != npoints:
        raise RuntimeError(f"truncated PCD payload in {path}: {raw.size}/{npoints} points")
    out = np.empty(
        raw.shape[0],
        dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("intensity", "<f4"), ("t", "<f8")],
    )
    out["x"] = raw[names["x"]]
    out["y"] = raw[names["y"]]
    out["z"] = raw[names["z"]]
    if "intensity" in names:
        out["intensity"] = raw[names["intensity"]]
    else:
        out["intensity"] = 0
    t_key = next((k for k in ("timestamp", "time", "t") if k in names), None)
    if t_key is not None:
        out["t"] = raw[names[t_key]]
    else:
        out["t"] = 0
    return out
