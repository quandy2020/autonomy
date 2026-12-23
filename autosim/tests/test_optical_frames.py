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

"""``camera.optical_frame``: image frame ids and the fixed TF child link."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from autosim.runtime import Config, Runner
from tests.fake_simulator import FakeSimulator
from tests.test_runner_smoke import FakeLink


def _runner(optical: str | None) -> Runner:
    root = Path(__file__).resolve().parents[1]
    settings = Config.load(root / "config" / "habitat.yaml")
    sensors = settings.data["habitat"]["sensors"]
    sensors["lidar_2d"]["enabled"] = False
    sensors["lidar_3d"]["enabled"] = False
    sensors["imu"]["enabled"] = False
    sensors["odom"]["enabled"] = False
    sensors["camera"]["enabled"] = True
    sensors["camera"]["frame"] = "camera_link"
    sensors["camera"]["axes"] = "body"
    if optical is not None:
        sensors["camera"]["optical_frame"] = optical
    settings.data["habitat"]["map"]["enabled"] = False
    settings.data["habitat"]["robot"]["tf"]["enabled"] = True
    settings.data["habitat"]["robot"]["clock"]["enabled"] = False
    settings.data["habitat"]["robot"]["footprint"]["enabled"] = False
    settings.data["habitat"]["sensors"]["joint_states"]["enabled"] = False
    return Runner(settings, max_steps=1, link=FakeLink(), simulator=FakeSimulator())


def _tf_static_edges(runner: Runner) -> dict[tuple[str, str], object]:
    runner.publish_tf((1, 0))
    return {
        (item.header.frame_id, item.child_frame_id): item.transform
        for message in runner.node.writers["/tf_static"].msgs
        for item in message.transforms
    }


def test_images_are_stamped_on_the_optical_frame():
    runner = _runner("camera_link_optical")
    color = np.zeros((8, 8, 3), dtype=np.uint8)
    depth = np.ones((8, 8), dtype=np.float32)
    runner.encode_publish_camera(color, depth, (1, 0))
    assert runner.node.writers["/camera/rgb/image_raw"].msgs[0].header.frame_id == (
        "camera_link_optical"
    )
    assert runner.node.writers["/camera/depth/image_raw"].msgs[0].header.frame_id == (
        "camera_link_optical"
    )
    assert runner.node.writers["/camera/camera_info"].msgs[0].header.frame_id == (
        "camera_link_optical"
    )


def test_optical_frame_is_a_fixed_child_of_the_camera_link():
    runner = _runner("camera_link_optical")
    edges = _tf_static_edges(runner)
    transform = edges[("camera_link", "camera_link_optical")]
    rotation = transform.rotation
    assert (rotation.x, rotation.y, rotation.z, rotation.w) == pytest.approx(
        (-0.5, 0.5, -0.5, 0.5)
    )
    assert transform.translation.x == 0.0
    assert transform.translation.z == 0.0


def test_without_optical_frame_images_keep_the_body_link():
    runner = _runner(None)
    color = np.zeros((8, 8, 3), dtype=np.uint8)
    depth = np.ones((8, 8), dtype=np.float32)
    runner.encode_publish_camera(color, depth, (1, 0))
    assert runner.node.writers["/camera/rgb/image_raw"].msgs[0].header.frame_id == (
        "camera_link"
    )
    assert ("camera_link", "camera_link_optical") not in _tf_static_edges(runner)


def test_optical_frame_equal_to_the_link_adds_no_edge():
    runner = _runner("camera_link")
    edges = _tf_static_edges(runner)
    assert ("camera_link", "camera_link") not in edges


def test_depth_cloud_and_fov_marker_stay_in_the_body_frame():
    root = Path(__file__).resolve().parents[1]
    settings = Config.load(root / "config" / "habitat.yaml")
    camera = settings.data["habitat"]["sensors"]["camera"]
    camera["enabled"] = True
    camera["frame"] = "camera_link"
    camera["axes"] = "body"
    camera["optical_frame"] = "camera_link_optical"
    camera["depth_points_channel"] = "/camera/points"
    camera["fov_marker_channel"] = "/camera/fov"
    settings.data["habitat"]["sensors"]["lidar_2d"]["enabled"] = False
    settings.data["habitat"]["sensors"]["lidar_3d"]["enabled"] = False
    settings.data["habitat"]["map"]["enabled"] = False
    settings.data["habitat"]["robot"]["tf"]["enabled"] = False
    settings.data["habitat"]["robot"]["clock"]["enabled"] = False
    settings.data["habitat"]["robot"]["footprint"]["enabled"] = False
    settings.data["habitat"]["sensors"]["joint_states"]["enabled"] = False
    runner = Runner(
        settings, max_steps=1, link=FakeLink(), simulator=FakeSimulator()
    )
    runner.encode_publish_camera(
        np.zeros((8, 8, 3), dtype=np.uint8),
        np.ones((8, 8), dtype=np.float32),
        (1, 0),
    )
    cloud = runner.node.writers["/camera/points"].msgs[0]
    assert cloud.header.frame_id == "camera_link"
    marker = runner.node.writers["/camera/fov"].msgs[0]
    assert marker.header.frame_id == "camera_link"
