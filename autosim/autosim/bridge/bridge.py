# Copyright 2026 The Openbot Authors (duyongquan)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Autolink Node adapter: sensor writers and a ``cmd_vel`` reader."""

from __future__ import annotations

from typing import Any, Dict


class CommandReader:
    """Poll the latest ``cmd_vel`` message from an autolink callback reader."""

    def __init__(
        self, node: Any, channel: str, dtype: Any, *, queue: bool = False
    ) -> None:
        self.pending_message: Any = None
        self.has_message = False
        self._queue = bool(queue)
        self._pending: list[Any] = []

        def on_message(message: Any) -> None:
            if self._queue:
                self._pending.append(message)
                return
            self.pending_message = message
            self.has_message = True

        node.create_reader(channel, on_message, dtype)

    def has_msg(self) -> bool:
        """Return True when a new command is waiting."""
        if self._queue:
            return bool(self._pending)
        return self.has_message

    def get_msg(self) -> Any:
        """Consume and return the pending command message."""
        if self._queue:
            return self._pending.pop(0)
        self.has_message = False
        return self.pending_message


class Bridge:
    """Thin writer/reader wrapper around an Autolink ``Node``."""

    def __init__(self, node: Any, channels: Dict[str, str], types: Dict[str, Any]) -> None:
        """Create writers and the command reader from channel and type maps.

        Args:
            node: Autolink ``Node`` with ``create_writer`` / ``create_reader``.
            channels: Logical key → channel name, e.g. ``{"scan": "/scan"}``.
            types: Logical key → protobuf type. Writers are created for every
                key except ``cmd_vel``, which always becomes a reader.
        """
        self.node = node
        self.channels = channels
        self.writers = {
            key: node.create_writer(channels[key], types[key], qos_depth=10)
            for key in types
            if key in channels
            and key
            not in (
                "cmd_vel",
                "joint_command",
                "joint_trajectory",
                "gripper_trajectory",
                "object_pose",
                "goal_pose",
            )
        }
        self.command_reader = CommandReader(
            node, channels["cmd_vel"], types["cmd_vel"]
        )
        self.joint_command_reader = None
        if "joint_command" in channels and "joint_command" in types:
            self.joint_command_reader = CommandReader(
                node, channels["joint_command"], types["joint_command"]
            )
        self.joint_trajectory_reader = None
        if "joint_trajectory" in channels and "joint_trajectory" in types:
            self.joint_trajectory_reader = CommandReader(
                node, channels["joint_trajectory"], types["joint_trajectory"]
            )
        self.gripper_trajectory_reader = None
        if "gripper_trajectory" in channels and "gripper_trajectory" in types:
            self.gripper_trajectory_reader = CommandReader(
                node, channels["gripper_trajectory"], types["gripper_trajectory"]
            )
        self.object_pose_reader = None
        if "object_pose" in channels and "object_pose" in types:
            self.object_pose_reader = CommandReader(
                node,
                channels["object_pose"],
                types["object_pose"],
                queue=True,
            )

    def publish(self, key: str, message: Any) -> None:
        """Publish on a registered logical channel; ignore unknown keys.

        Args:
            key: Logical stream name such as ``scan`` or ``odom``.
            message: Protobuf message instance.
        """
        writer = self.writers.get(key)
        if writer is not None:
            writer.write(message)
