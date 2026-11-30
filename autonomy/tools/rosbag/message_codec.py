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

"""Decode record payloads with automsgs protobuf classes."""

from __future__ import annotations

from google.protobuf.message import Message

from autonomy.tools.rosbag.proto_registry import ProtoRegistry


class MessageCodec:
    """Parse serialized record bodies using the automsgs type registry."""

    def __init__(self, registry: ProtoRegistry | None = None) -> None:
        self._registry = registry or ProtoRegistry()

    def parse(self, data_type: str, payload: bytes) -> Message:
        cls = self._registry.resolve_proto_class(data_type)
        msg = cls()
        msg.ParseFromString(payload)
        return msg
