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

"""Sample a ``trajectory_msgs/JointTrajectory`` at a local time."""

from __future__ import annotations

from typing import Any, Mapping


def duration_seconds(stamp: Any) -> float:
    """Return seconds from a ``builtin_interfaces/Duration``-like object."""
    if stamp is None:
        return 0.0
    sec = float(getattr(stamp, "sec", 0) or 0)
    nanosec = float(getattr(stamp, "nanosec", 0) or 0)
    return sec + nanosec * 1e-9


def trajectory_duration(message: Any) -> float:
    """Return ``time_from_start`` of the last trajectory point, in seconds."""
    points = list(getattr(message, "points", []) or [])
    if not points:
        return 0.0
    return duration_seconds(getattr(points[-1], "time_from_start", None))


def sample_joint_trajectory(message: Any, elapsed: float) -> Mapping[str, float]:
    """Linearly interpolate joint positions at ``elapsed`` seconds from start.

    Args:
        message: Protobuf ``JointTrajectory`` (``joint_names`` + ``points``).
        elapsed: Seconds since the trajectory was accepted.

    Returns:
        Joint name → position. Empty when the message has no usable points.
    """
    names = list(getattr(message, "joint_names", []) or [])
    points = list(getattr(message, "points", []) or [])
    if not names or not points:
        return {}
    times = [duration_seconds(getattr(pt, "time_from_start", None)) for pt in points]
    t = max(0.0, float(elapsed))
    if t <= times[0]:
        return _point_map(names, points[0])
    if t >= times[-1]:
        return _point_map(names, points[-1])
    for index in range(1, len(points)):
        t1 = times[index]
        if t > t1:
            continue
        t0 = times[index - 1]
        span = t1 - t0
        u = 0.0 if span <= 1e-12 else (t - t0) / span
        a = _point_map(names, points[index - 1])
        b = _point_map(names, points[index])
        return {name: a[name] + (b[name] - a[name]) * u for name in a if name in b}
    return _point_map(names, points[-1])


def _point_map(names: list[str], point: Any) -> dict[str, float]:
    positions = list(getattr(point, "positions", []) or [])
    out: dict[str, float] = {}
    for index, name in enumerate(names):
        if index >= len(positions):
            break
        out[str(name)] = float(positions[index])
    return out
