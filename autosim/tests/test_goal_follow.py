# Copyright 2026 The Openbot Authors (duyongquan)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.

"""2D Goal Pose → straight FollowPath."""

from __future__ import annotations

import math

from autosim.bridge.goal_follow import straight_path, yaw_from_quat


def test_straight_path_reaches_goal():
    path = straight_path((-5.5, 0.0, 0.0), (3.0, 0.2, 0.0), spacing=0.5)
    assert path.header.frame_id == "map"
    assert len(path.poses) >= 3
    last = path.poses[-1].pose.position
    assert last.x == 3.0
    assert last.y == 0.2
    first = path.poses[0].pose.position
    assert first.x == -5.5
    assert first.y == 0.0


def test_yaw_from_quat_pi():
    yaw = math.pi
    got = yaw_from_quat(math.sin(0.5 * yaw), math.cos(0.5 * yaw))
    err = abs(((got - yaw + math.pi) % (2 * math.pi)) - math.pi)
    assert err < 1e-6
