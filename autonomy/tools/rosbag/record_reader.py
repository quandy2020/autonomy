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

"""Read autolink .record files written by RecordWriter / autolink recorder."""

from __future__ import annotations

import bz2
import struct
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterator, Tuple

from autonomy.tools.rosbag.bag_convert_config import BagConvertConfig
from autonomy.tools.rosbag.proto_registry import ProtoRegistry
from autonomy.tools.rosbag.record_writer import _HEADER_LENGTH, _SECTION


@dataclass(frozen=True)
class RecordChannelInfo:
    name: str
    message_type: str
    message_number: int
    proto_desc: bytes


@dataclass(frozen=True)
class RecordInfo:
    path: Path
    begin_time_ns: int
    end_time_ns: int
    duration_sec: float
    message_count: int
    compress: str
    is_complete: bool
    channels: Tuple[RecordChannelInfo, ...]


@dataclass(frozen=True)
class RecordMessage:
    channel_name: str
    data: bytes
    data_type: str
    timestamp: int
    proto_desc: bytes


class RecordReader:
    """Sequential Cyber/autolink record reader (pure Python)."""

    def __init__(
        self,
        path: Path | str,
        config: BagConvertConfig | None = None,
    ) -> None:
        self._path = Path(path)
        self._config = config or BagConvertConfig.create_default()
        self._fp = None
        self._record_proto = None
        self._header = None
        self._channels: Dict[str, RecordChannelInfo] = {}

    def open(self) -> None:
        ProtoRegistry(self._config).setup_proto_import_path()
        from autolink.proto import record_pb2

        self._record_proto = record_pb2
        self._fp = open(self._path, "rb")
        section = self._read_section()
        if section is None:
            raise RuntimeError(f"empty record: {self._path}")
        stype, payload = section
        if stype != record_pb2.SECTION_HEADER:
            raise RuntimeError(f"not an autolink record: {self._path}")
        self._header = record_pb2.Header()
        self._header.ParseFromString(payload)
        self._channels = {}

    def close(self) -> None:
        if self._fp is not None:
            self._fp.close()
            self._fp = None

    def __enter__(self) -> RecordReader:
        self.open()
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()

    def inspect(self) -> RecordInfo:
        if self._header is None or self._fp is None:
            raise RuntimeError("record is not open")
        self._load_index_channels()
        if not self._channels:
            for _ in self.read_messages():
                pass
            self._rewind_after_header()
        channels = list(self._channels.values())
        begin = int(self._header.begin_time)
        end = int(self._header.end_time)
        duration = (end - begin) / 1e9 if end > begin else 0.0
        compress = {
            self._record_proto.COMPRESS_NONE: "none",
            self._record_proto.COMPRESS_LZ4: "lz4",
            self._record_proto.COMPRESS_BZ2: "bz2",
        }.get(self._header.compress, str(self._header.compress))
        return RecordInfo(
            path=self._path,
            begin_time_ns=begin,
            end_time_ns=end,
            duration_sec=duration,
            message_count=int(self._header.message_number),
            compress=compress,
            is_complete=bool(self._header.is_complete),
            channels=tuple(sorted(channels, key=lambda c: c.name)),
        )

    def get_channel_list(self) -> tuple[str, ...]:
        return tuple(self._channels)

    def get_message_type(self, channel: str) -> str:
        return self._channels[channel].message_type

    def get_proto_desc(self, channel: str) -> bytes:
        return self._channels[channel].proto_desc

    def read_messages(self) -> Iterator[RecordMessage]:
        if self._fp is None or self._record_proto is None:
            raise RuntimeError("record is not open")
        pb = self._record_proto
        while True:
            section = self._read_section()
            if section is None:
                return
            stype, payload = section
            if stype == pb.SECTION_CHANNEL:
                channel = pb.Channel()
                channel.ParseFromString(payload)
                info = RecordChannelInfo(
                    name=channel.name,
                    message_type=channel.message_type,
                    message_number=0,
                    proto_desc=channel.proto_desc,
                )
                self._channels[channel.name] = info
                continue
            if stype == pb.SECTION_CHUNK_HEADER:
                continue
            if stype == pb.SECTION_CHUNK_BODY:
                body = pb.ChunkBody()
                body.ParseFromString(self._decompress(payload))
                for msg in body.messages:
                    info = self._channels.get(msg.channel_name)
                    data_type = info.message_type if info else ""
                    proto_desc = info.proto_desc if info else b""
                    if info is not None:
                        self._channels[msg.channel_name] = RecordChannelInfo(
                            name=info.name,
                            message_type=info.message_type,
                            message_number=info.message_number + 1,
                            proto_desc=info.proto_desc,
                        )
                    yield RecordMessage(
                        channel_name=msg.channel_name,
                        data=msg.content,
                        data_type=data_type,
                        timestamp=int(msg.time),
                        proto_desc=proto_desc,
                    )
                continue
            if stype == pb.SECTION_INDEX:
                continue

    def _rewind_after_header(self) -> None:
        assert self._fp is not None
        self._fp.seek(_SECTION.size + _HEADER_LENGTH)

    def _load_index_channels(self) -> None:
        if self._header is None or self._fp is None or self._record_proto is None:
            return
        if not self._header.is_complete or not self._header.index_position:
            return
        pos = self._fp.tell()
        try:
            self._fp.seek(int(self._header.index_position))
            section = self._read_section()
            if section is None:
                return
            stype, payload = section
            if stype != self._record_proto.SECTION_INDEX:
                return
            index = self._record_proto.Index()
            index.ParseFromString(payload)
            for item in index.indexes:
                if item.type != self._record_proto.SECTION_CHANNEL:
                    continue
                cache = item.channel_cache
                self._channels[cache.name] = RecordChannelInfo(
                    name=cache.name,
                    message_type=cache.message_type,
                    message_number=int(cache.message_number),
                    proto_desc=cache.proto_desc,
                )
        finally:
            self._fp.seek(pos)

    def _read_section(self) -> tuple[int, bytes] | None:
        assert self._fp is not None
        header = self._fp.read(_SECTION.size)
        if not header:
            return None
        if len(header) != _SECTION.size:
            raise RuntimeError(f"truncated section header in {self._path}")
        stype, size = _SECTION.unpack(header)
        payload = self._fp.read(size)
        if len(payload) != size:
            raise RuntimeError(f"truncated section body in {self._path}")
        if (
            self._record_proto is not None
            and stype == self._record_proto.SECTION_HEADER
        ):
            pad = _HEADER_LENGTH - size
            if pad > 0:
                skipped = self._fp.read(pad)
                if len(skipped) != pad:
                    raise RuntimeError(f"truncated header padding in {self._path}")
        return stype, payload

    def _decompress(self, payload: bytes) -> bytes:
        pb = self._record_proto
        compress = self._header.compress if self._header is not None else 0
        if compress == pb.COMPRESS_NONE:
            return payload
        return _decompress_prefixed(compress, payload, pb)


def _decompress_prefixed(compress: int, payload: bytes, record_pb2) -> bytes:
    if compress == record_pb2.COMPRESS_NONE:
        return payload
    if len(payload) < 8:
        raise RuntimeError("compressed chunk missing size prefix")
    raw_size = struct.unpack_from("<Q", payload, 0)[0]
    blob = payload[8:]
    if compress == record_pb2.COMPRESS_LZ4:
        import lz4.block

        return lz4.block.decompress(blob, uncompressed_size=int(raw_size))
    if compress == record_pb2.COMPRESS_BZ2:
        decoded = bz2.decompress(blob)
        if len(decoded) != int(raw_size):
            raise RuntimeError("bz2 chunk size mismatch")
        return decoded
    raise RuntimeError(f"unknown record compress type: {compress}")
