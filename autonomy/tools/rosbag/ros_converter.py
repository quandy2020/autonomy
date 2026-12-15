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

"""ROS1 message to automsgs protobuf conversion."""

from __future__ import annotations

import struct
from typing import Any, Tuple

from google.protobuf.descriptor import FieldDescriptor
from google.protobuf.message import Message

from autonomy.tools.rosbag.proto_registry import ProtoRegistry

_MISSING = object()
_FIELD_ALIASES = {
    "sec": ("sec", "secs"),
    "nanosec": ("nanosec", "nsecs", "nsec"),
}


class RosConverter:
    """Reflectively map ROS messages to automsgs protobuf."""

    _INT_TYPES = frozenset(
        {
            FieldDescriptor.TYPE_INT32,
            FieldDescriptor.TYPE_INT64,
            FieldDescriptor.TYPE_SINT32,
            FieldDescriptor.TYPE_SINT64,
            FieldDescriptor.TYPE_SFIXED32,
            FieldDescriptor.TYPE_SFIXED64,
            FieldDescriptor.TYPE_UINT32,
            FieldDescriptor.TYPE_UINT64,
            FieldDescriptor.TYPE_FIXED32,
            FieldDescriptor.TYPE_FIXED64,
            FieldDescriptor.TYPE_ENUM,
        }
    )

    def __init__(self, registry: ProtoRegistry | None = None) -> None:
        self._registry = registry or ProtoRegistry()

    def convert_ros_message(self, ros_type: str, msg: Any) -> Tuple[Message, str]:
        parts = ros_type.split("/")
        if ros_type.startswith("msg/"):
            normalized = ros_type
        elif len(parts) == 3 and parts[1] == "msg":
            normalized = f"{parts[0]}/{parts[2]}"
        else:
            normalized = ros_type

        if "/" in normalized:
            pkg, name = normalized.split("/", 1)
            aliases = (f"{pkg}/{name}", f"{pkg}/msg/{name}")
        else:
            aliases = (normalized,)

        if "livox" in ros_type.lower() and "CustomMsg" in ros_type:
            return self._livox_custom_to_pointcloud2(msg)

        proto_cls = None
        for candidate in aliases:
            try:
                proto_cls = self._registry.resolve_proto_class(candidate)
                break
            except KeyError:
                continue
        if proto_cls is None:
            raise KeyError(f"no automsgs proto for ROS type: {ros_type}")

        proto = proto_cls()
        self._copy_fields(proto, msg)
        self._fill_empty_sensor_frame(proto, ros_type)
        return proto, proto.DESCRIPTOR.full_name

    @staticmethod
    def _fill_empty_sensor_frame(proto: Message, ros_type: str) -> None:
        """Livox IMU/TF often ship empty frame_id; Foxglove shows that as \"\"."""
        header = getattr(proto, "header", None)
        if header is not None and not getattr(header, "frame_id", ""):
            lowered = ros_type.lower()
            if "imu" in lowered:
                header.frame_id = "imu_link"
            elif "pointcloud" in lowered or "point_cloud" in lowered:
                header.frame_id = "livox_frame"
        if not hasattr(proto, "transforms"):
            return
        field = proto.transforms
        kept = [
            item.SerializeToString()
            for item in field
            if getattr(item.header, "frame_id", "")
            and getattr(item, "child_frame_id", "")
        ]
        if len(kept) == len(field):
            return
        proto.ClearField("transforms")
        for blob in kept:
            proto.transforms.add().ParseFromString(blob)

    def _livox_custom_to_pointcloud2(self, msg: Any) -> Tuple[Message, str]:
        from automsgs.msgs.sensor_msgs.point_cloud2_pb2 import PointCloud2
        from automsgs.msgs.sensor_msgs.point_field_pb2 import PointField

        points = getattr(msg, "points", None) or ()
        cloud = PointCloud2()
        header = getattr(msg, "header", None)
        if header is not None:
            self._copy_fields(cloud.header, header)
        if not cloud.header.frame_id:
            cloud.header.frame_id = "livox_frame"
        cloud.height = 1
        cloud.width = len(points)
        cloud.is_bigendian = False
        cloud.is_dense = True
        cloud.point_step = 20
        cloud.row_step = cloud.point_step * cloud.width
        for name, offset, dtype in (
            ("x", 0, PointField.FLOAT32),
            ("y", 4, PointField.FLOAT32),
            ("z", 8, PointField.FLOAT32),
            ("intensity", 12, PointField.FLOAT32),
            ("t", 16, PointField.UINT32),
        ):
            field = cloud.fields.add()
            field.name = name
            field.offset = offset
            field.datatype = dtype
            field.count = 1
        pack = struct.pack
        step = cloud.point_step
        buf = bytearray(cloud.row_step)
        view = memoryview(buf)
        for i, point in enumerate(points):
            view[i * step : (i + 1) * step] = pack(
                "<ffffI",
                float(getattr(point, "x", 0.0)),
                float(getattr(point, "y", 0.0)),
                float(getattr(point, "z", 0.0)),
                float(getattr(point, "reflectivity", 0)),
                int(getattr(point, "offset_time", 0)) & 0xFFFFFFFF,
            )
        cloud.data = bytes(buf)
        return cloud, cloud.DESCRIPTOR.full_name

    def _copy_fields(self, dst: Message, src: Any) -> None:
        for field in dst.DESCRIPTOR.fields:
            value = self._src_value(src, field.name)
            if value is _MISSING:
                continue
            if field.label == FieldDescriptor.LABEL_REPEATED:
                if value is None:
                    continue
                if field.type == FieldDescriptor.TYPE_MESSAGE:
                    for item in value:
                        self._copy_fields(getattr(dst, field.name).add(), item)
                    continue
                dst_field = getattr(dst, field.name)
                for item in self._iter_values(value):
                    dst_field.append(self._coerce(item, field))
                continue
            if field.type == FieldDescriptor.TYPE_MESSAGE:
                if value is not None:
                    self._copy_fields(getattr(dst, field.name), value)
                continue
            setattr(dst, field.name, self._coerce(value, field))

    def _src_value(self, src: Any, field_name: str) -> Any:
        names = _FIELD_ALIASES.get(field_name, (field_name,))
        for name in names:
            if hasattr(src, name):
                return getattr(src, name)
            if isinstance(src, dict) and name in src:
                return src[name]
        return _MISSING

    def _coerce(self, value: Any, field: FieldDescriptor) -> Any:
        if field.type == FieldDescriptor.TYPE_BYTES:
            return self._to_bytes(value)
        if field.type in (FieldDescriptor.TYPE_FLOAT, FieldDescriptor.TYPE_DOUBLE):
            return float(value)
        if field.type in self._INT_TYPES:
            return int(value)
        if field.type == FieldDescriptor.TYPE_BOOL:
            return bool(value)
        if field.type == FieldDescriptor.TYPE_STRING:
            return str(value)
        return value

    @staticmethod
    def _iter_values(value: Any) -> Any:
        if hasattr(value, "tolist") and not isinstance(value, (bytes, bytearray, str)):
            try:
                return value.tolist()
            except TypeError:
                pass
        return value

    @staticmethod
    def _to_bytes(value: Any) -> bytes:
        if isinstance(value, (bytes, bytearray, memoryview)):
            return bytes(value)
        if hasattr(value, "tobytes"):
            return value.tobytes()
        if isinstance(value, str):
            return value.encode("utf-8")
        return bytes(bytearray(value))
