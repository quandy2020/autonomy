# Copyright 2026 The Openbot Authors (duyongquan)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.

"""Autoviz 2D Goal Pose (/goal_pose) → FollowPath for the quadruped."""

from __future__ import annotations

import logging
import math
import threading
from typing import Any, Callable, Mapping

from automsgs.msgs.geometry_msgs.pose_stamped_pb2 import PoseStamped
from automsgs.msgs.nav_msgs.path_pb2 import Path as NavPath

from autosim.bridge.bridge import CommandReader

logger = logging.getLogger(__name__)

PoseFn = Callable[[], tuple[float, float, float]]


def yaw_from_quat(z: float, w: float) -> float:
    """Planar yaw from a Pose quaternion (x=y=0)."""
    return math.atan2(2.0 * float(w) * float(z), 1.0 - 2.0 * float(z) * float(z))


def straight_path(
    start: tuple[float, float, float],
    goal_xy_yaw: tuple[float, float, float],
    *,
    spacing: float = 0.30,
    frame_id: str = "map",
) -> NavPath:
    """Interpolate a planar path from ``start`` (x, y, yaw) to the goal."""
    x0, y0, _yaw0 = (float(start[0]), float(start[1]), float(start[2]))
    x1, y1, yaw1 = (
        float(goal_xy_yaw[0]),
        float(goal_xy_yaw[1]),
        float(goal_xy_yaw[2]),
    )
    dx, dy = x1 - x0, y1 - y0
    dist = math.hypot(dx, dy)
    heading = math.atan2(dy, dx) if dist > 1e-4 else yaw1
    count = max(2, int(math.ceil(dist / max(float(spacing), 0.05))) + 1)
    path = NavPath()
    path.header.frame_id = str(frame_id)
    for i in range(count):
        t = i / float(count - 1)
        pose = path.poses.add()
        pose.header.frame_id = str(frame_id)
        pose.pose.position.x = x0 + t * dx
        pose.pose.position.y = y0 + t * dy
        yaw = heading if t < 0.95 else yaw1
        pose.pose.orientation.z = math.sin(0.5 * yaw)
        pose.pose.orientation.w = math.cos(0.5 * yaw)
    return path


class GoalFollow:
    """Poll ``/goal_pose`` and send ``/follow_path`` (policy_controller)."""

    def __init__(
        self,
        node: Any,
        pose_fn: PoseFn,
        *,
        goal_channel: str = "/goal_pose",
        plan_writer: Any | None = None,
        action_name: str = "/follow_path",
        controller_id: str = "policy_controller",
        spacing_m: float = 0.30,
    ) -> None:
        self._pose_fn = pose_fn
        self._plan_writer = plan_writer
        self._action_name = str(action_name)
        self._controller_id = str(controller_id)
        self._spacing = float(spacing_m)
        self._node = node
        self._reader = CommandReader(node, str(goal_channel), PoseStamped)
        self._client: Any = None
        self._handle: Any = None
        self._lock = threading.Lock()
        self._worker: threading.Thread | None = None

    def poll(self) -> None:
        """Consume a new 2D goal if Autoviz published one."""
        if not self._reader.has_msg():
            return
        message = self._reader.get_msg()
        if message is None:
            return
        self.submit(message)

    def submit(self, message: PoseStamped) -> None:
        """Build a path from the current pose to ``message`` and follow it."""
        try:
            x0, y0, yaw0 = self._pose_fn()
        except Exception as exc:
            logger.warning("goal_follow pose: %s", exc)
            return
        gx = float(message.pose.position.x)
        gy = float(message.pose.position.y)
        gyaw = yaw_from_quat(
            float(message.pose.orientation.z),
            float(message.pose.orientation.w) or 1.0,
        )
        path = straight_path(
            (float(x0), float(y0), float(yaw0)),
            (gx, gy, gyaw),
            spacing=self._spacing,
            frame_id=str(message.header.frame_id or "map"),
        )
        if self._plan_writer is not None:
            try:
                self._plan_writer.write(path)
            except Exception as exc:
                logger.debug("goal_follow /plan: %s", exc)
        logger.info(
            "2D Goal Pose → FollowPath (%.2f, %.2f) → (%.2f, %.2f)",
            x0,
            y0,
            gx,
            gy,
        )
        worker = threading.Thread(
            target=self._send_follow_path,
            args=(path,),
            name="goal_follow",
            daemon=True,
        )
        with self._lock:
            self._worker = worker
        worker.start()

    def _ensure_client(self) -> Any | None:
        if self._client is not None:
            return self._client
        try:
            import autolink
            from automsgs.actions.nav_actions_pb2 import FollowPathAction

            self._client = autolink.ActionClient(
                self._node,
                self._action_name,
                goal_type=FollowPathAction.Goal,
                feedback_type=FollowPathAction.Feedback,
                result_type=FollowPathAction.Result,
            )
        except Exception as exc:
            logger.warning("goal_follow ActionClient: %s", exc)
            return None
        return self._client

    def _send_follow_path(self, path: NavPath) -> None:
        client = self._ensure_client()
        if client is None:
            return
        try:
            if not client.wait_for_server(timeout_sec=8.0):
                logger.warning("goal_follow: %s not ready", self._action_name)
                return
            from automsgs.actions.nav_actions_pb2 import FollowPathAction

            with self._lock:
                handle = self._handle
            if handle is not None:
                try:
                    handle.cancel(timeout_sec=1.0)
                except Exception:
                    pass
            goal = FollowPathAction.Goal()
            goal.path.CopyFrom(path)
            goal.controller_id = self._controller_id
            handle = client.send_goal(goal, timeout_sec=30.0)
            with self._lock:
                self._handle = handle
            if handle is None:
                logger.warning("goal_follow: FollowPath rejected")
                return
            handle.get_result(timeout_sec=180.0)
        except Exception as exc:
            logger.warning("goal_follow FollowPath: %s", exc)


def from_settings(
    node: Any,
    pose_fn: PoseFn,
    plan_writer: Any | None,
    habitat: Mapping[str, Any],
) -> GoalFollow | None:
    """Construct when ``habitat.goal_follow.enabled``."""
    block = habitat.get("goal_follow") or {}
    if not isinstance(block, Mapping) or not block.get("enabled", False):
        return None
    return GoalFollow(
        node,
        pose_fn,
        goal_channel=str(block.get("goal_channel") or "/goal_pose"),
        plan_writer=plan_writer,
        action_name=str(block.get("action") or "/follow_path"),
        controller_id=str(block.get("controller_id") or "policy_controller"),
        spacing_m=float(block.get("spacing_m") or 0.30),
    )
