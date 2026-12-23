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

"""MuJoCo backend: registry, mj_ray lidar, scenario occupancy map."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest

from autosim.backends import WorldBackend, create_backend
from autosim.backends.mujoco.scene import occupancy_boxes, visual_boxes_from_mjcf
from autosim.runtime import Config
from autosim.runtime.presets import backend_config_path, compose_config

ROOT = Path(__file__).resolve().parents[1]
mujoco = pytest.importorskip("mujoco")


def test_occupancy_boxes_merges_row_runs():
    occupied = np.zeros((3, 4, 2), dtype=bool)
    occupied[1, 1:3, 1] = True
    origin = np.array([0.0, 0.0, 0.0], dtype=np.float64)
    boxes = occupancy_boxes(occupied, origin, 1.0, z_min=0.1, wall_height=2.0)
    assert len(boxes) == 1
    cx, cy, cz, sx, sy, sz = boxes[0]
    assert cx == pytest.approx(1.5)
    assert cy == pytest.approx(2.0)
    assert sy == pytest.approx(1.0)
    assert sz == pytest.approx(1.0)


def test_visual_boxes_from_mjcf_include_stairs():
    xml = (ROOT / "config" / "mujoco" / "stairs.xml").read_text(encoding="utf-8")
    boxes = visual_boxes_from_mjcf(xml)
    names = {item[0] for item in boxes}
    assert "stair_up_00" in names
    assert "stair_dn_09" in names
    assert "stair_upper" in names
    assert "wall_py" not in names
    assert "wall_ny" not in names
    assert "floor" in names
    up = next(item for item in boxes if item[0] == "stair_up_00")
    # GB 50096: first tread surface 0.16 m (center z = 0.135, half-height 0.025).
    assert up[3] == pytest.approx(0.110, abs=0.02)
    assert up[6] == pytest.approx(0.05, abs=0.01)
    assert up[5] == pytest.approx(4.0, abs=0.05)


def test_load_mujoco_yaml():
    settings = Config.load(ROOT / "config" / "mujoco.yaml")
    assert settings["habitat"]["backend"] == "mujoco"
    assert settings["habitat"]["scenario"]["enabled"] is True


def test_create_mujoco_backend_pose_and_scan():
    settings = Config.load(ROOT / "config" / "mujoco.yaml")
    world = create_backend(settings.data)
    try:
        assert isinstance(world, WorldBackend)
        world.reset(0.0, 0.0, 0.0)
        assert world.pose() == pytest.approx((0.0, 0.0, 0.0))
        ranges = world.laser_ranges(-3.14, 3.14, 36, 20.0)
        assert ranges.shape == (36,)
        assert np.isfinite(ranges).any()
        color, depth = world.color_depth()
        assert color.ndim == 3 and depth.ndim == 2
        cloud, grid, *_ = world.map_builder.sample()
        assert cloud.shape[1] == 3
        assert grid is not None
        assert np.any(grid == 0) and np.any(grid == 100)
        world.step()
    finally:
        world.close()


def test_mujoco_yaml_spawn_scan_after_occupied_cell():
    settings = Config.load(ROOT / "config" / "mujoco.yaml")
    world = create_backend(settings.data)
    try:
        ranges = world.laser_ranges(-3.14, 3.14, 36, 20.0)
        assert int(np.isfinite(ranges).sum()) >= 24
        color, depth = world.color_depth()
        assert color.shape[2] == 3
        assert np.isfinite(depth).any()
    finally:
        world.close()


def test_compose_burger_mujoco_scan_after_runner_reset():
    settings = compose_config(
        backend_config_path("mujoco"), mode="nav", robot="turtlebot3_burger"
    )
    world = create_backend(settings.data)
    try:
        spawn = settings["habitat"]["spawn"]
        world.reset(float(spawn[0]), float(spawn[1]), float(spawn[2]))
        world.ensure_lidar_spawn()
        ranges = world.laser_ranges(-3.14, 3.14, 36, 20.0)
        assert int(np.isfinite(ranges).sum()) >= 24
        assert world.block_motion is False
    finally:
        world.close()


def test_mujoco_stairs_walkable_and_height():
    settings = Config.load(ROOT / "config" / "mujoco.yaml")
    data = dict(settings.data)
    habitat = dict(data["habitat"])
    habitat["path"] = str(ROOT / "config" / "mujoco" / "stairs.xml")
    habitat["scenario"] = dict(habitat["scenario"])
    habitat["scenario"]["enabled"] = False
    data["habitat"] = habitat
    from autosim.backends.mujoco.world import MujocoWorld

    world = MujocoWorld.from_settings(data)
    try:
        world.set_pose(-5.5, 0.0, 0.0)
        assert world._grid_occupied(-5.5, 0.0) is False
        assert world.terrain_height(-5.5, 0.0) < 0.1
        world.set_pose(3.0, 0.0, 0.0)
        assert world._grid_occupied(3.0, 0.0) is False
        assert world.terrain_height(3.0, 0.0) == pytest.approx(1.60, abs=0.03)
        assert world.z == pytest.approx(1.60, abs=0.03)
        assert world._grid_occupied(2.0, 1.85) is False
    finally:
        world.close()


def test_mujoco_xml_scene_hits_wall():
    settings = Config.load(ROOT / "config" / "mujoco.yaml")
    data = dict(settings.data)
    habitat = dict(data["habitat"])
    habitat["path"] = str(ROOT / "config" / "mujoco" / "room.xml")
    habitat["scenario"] = dict(habitat["scenario"])
    habitat["scenario"]["enabled"] = False
    data["habitat"] = habitat
    # Config.load validates; construct backend directly with a patched mapping.
    from autosim.backends.mujoco.world import MujocoWorld

    world = MujocoWorld.from_settings(data)
    try:
        world.set_pose(0.0, 0.0, 0.0)
        # Room wall is at x≈5 m; +X beam should hit near 5 m.
        ranges = world.laser_ranges(0.0, 0.0, 1, 20.0)
        assert ranges.shape == (1,)
        assert 4.5 <= float(ranges[0]) <= 5.2
        assert world.map_builder is not None
        assert world.map_builder.grid is not None
        cells = world.map_builder.grid[0]
        assert np.any(cells == 0) and np.any(cells == 100)
        assert world._grid_occupied(0.0, 0.0) is False
        assert world._grid_occupied(5.0, 0.0) is True
    finally:
        world.close()


def test_compose_burger_mujoco_chase_rgb():
    settings = compose_config(
        backend_config_path("mujoco"), mode="nav", robot="turtlebot3_burger"
    )
    world = create_backend(settings.data)
    try:
        world.reset(0.0, 0.0, 0.0)
        chase = world.render_chase()
        assert chase is not None
        assert chase.ndim == 3 and chase.shape[2] == 3
        assert chase.size > 0
    finally:
        world.close()


def test_mujoco_renderer_depth_is_camera_z():
    settings = Config.load(ROOT / "config" / "mujoco.yaml")
    settings.data["habitat"]["sensors"]["camera"]["width"] = 64
    settings.data["habitat"]["sensors"]["camera"]["height"] = 48
    world = create_backend(settings.data)
    try:
        world.reset(0.0, 0.0, 0.0)
        _, depth = world.color_depth()
        assert depth.shape == (48, 64)
        assert np.isfinite(depth).any()
        # Off-axis pixels store camera Z, so a hit is not larger than range_max.
        finite = depth[np.isfinite(depth)]
        assert float(finite.min()) > 0.05
    finally:
        world.close()


def test_mujoco_traffic_obstacle_hits_scan_and_depth():
    from autosim.backends.mujoco.world import MujocoWorld
    from autosim.scene.traffic import Traffic

    settings = Config.load(ROOT / "config" / "mujoco.yaml")
    data = dict(settings.data)
    habitat = dict(data["habitat"])
    habitat["path"] = str(ROOT / "config" / "mujoco" / "room.xml")
    data["habitat"] = habitat
    world = MujocoWorld.from_settings(data)
    try:
        world.set_pose(0.0, 0.0, 0.0)
        traffic = Traffic.from_block(habitat["scenario"], world.map_builder.grid)
        world.traffic = traffic
        traffic.obstacle.position[0] = (1.2, 0.0)
        for index in range(1, traffic.obstacle.position.shape[0]):
            traffic.obstacle.position[index] = (8.0, 8.0)
        ranges = world.laser_ranges(-0.02, 0.02, 1, 20.0)
        assert 0.7 <= float(ranges[0]) <= 0.9
        _, depth = world.color_depth()
        center = float(depth[depth.shape[0] // 2, depth.shape[1] // 2])
        assert 0.6 <= center <= 0.9
    finally:
        world.close()


def test_mujoco_capability_matrix_allows_chase():
    from autosim.runtime.capabilities import support_matrix

    matrix = support_matrix({"profile": "turtlebot3_burger"}, "mujoco")
    assert matrix["camera"].supported is True
    assert matrix["chase"].supported is True
    assert matrix["topdown"].supported is True
    assert matrix["stereo"].supported is False


def test_mujoco_runner_smoke(monkeypatch):
    import autosim.runtime.runner as runner_module
    from autosim.runtime import Runner
    from tests.test_runner_smoke import FakeLink

    monkeypatch.setattr(runner_module.time, "sleep", lambda seconds: None)
    monkeypatch.setattr(
        runner_module.SensorWorker,
        "submit",
        lambda self, fn, *args, **kwargs: fn(*args),
    )
    settings = Config.load(ROOT / "config" / "mujoco.yaml")
    settings.data["habitat"]["robot"]["control_hz"] = 20.0
    settings.data["habitat"]["map"]["rate_hz"] = 20.0
    settings.data["habitat"]["sensors"]["camera"]["rate_hz"] = 20.0
    settings.data["habitat"]["sensors"]["camera"]["width"] = 64
    settings.data["habitat"]["sensors"]["camera"]["height"] = 48
    settings.data["habitat"]["sensors"]["camera"]["depth_points_stride"] = 4
    settings.data["habitat"]["sensors"]["lidar_2d"]["num_beams"] = 36

    before = set(sys.modules)
    runner = Runner(settings, max_steps=5, link=FakeLink(), simulator=None)
    assert runner.backend == "mujoco"
    runner.run()
    assert "habitat_sim" not in sys.modules or "habitat_sim" in before
    writers = runner.link.node.writers
    assert "/scan" in writers
    assert "/odom" in writers
    assert "/map" in writers
    assert len(writers["/scan"].msgs) >= 1
    ranges = np.asarray(writers["/scan"].msgs[-1].ranges, dtype=np.float64)
    assert np.isfinite(ranges).sum() >= 8
    pose = runner.simulator.pose()
    assert runner.simulator._grid_occupied(pose[0], pose[1]) is False


def test_load_manip_mujoco_yaml():
    settings = Config.load(ROOT / "config" / "manip_mujoco.yaml")
    habitat = settings["habitat"]
    assert habitat["backend"] == "mujoco"
    assert habitat["robot"]["profile"] == "panda"
    channels = settings.channel_map()
    assert channels["joint_states"] == "/joint_states"
    assert channels["joint_trajectory"] == "/arm_controller/joint_trajectory"


def test_mujoco_panda_kinematic_joints():
    from autosim.backends.mujoco.world import MujocoWorld

    settings = Config.load(ROOT / "config" / "manip_mujoco.yaml")
    world = MujocoWorld.from_settings(settings.data)
    try:
        names = set(world.joint_states())
        assert names >= {"panda_joint1", "panda_joint2"}
        world.set_joint_positions({"panda_joint1": 0.5, "panda_joint2": -0.25})
        world.step()
        now = world.joint_states()
        assert now["panda_joint1"] == pytest.approx(0.5)
        assert now["panda_joint2"] == pytest.approx(-0.25)
        with pytest.raises(ValueError, match="unknown"):
            world.set_joint_positions({"missing": 0.0})
    finally:
        world.close()


def test_mujoco_panda_runner_joint_states(monkeypatch):
    import autosim.runtime.runner as runner_module
    from autosim.runtime import Runner
    from tests.test_runner_smoke import FakeLink

    monkeypatch.setattr(runner_module.time, "sleep", lambda seconds: None)
    settings = Config.load(ROOT / "config" / "manip_mujoco.yaml")
    settings.data["habitat"]["robot"]["control_hz"] = 20.0
    runner = Runner(settings, max_steps=3, link=FakeLink(), simulator=None)
    runner.run()
    writers = runner.link.node.writers
    assert "/joint_states" in writers
    assert "/robot_description" in writers
    msg = writers["/joint_states"].msgs[-1]
    assert set(msg.name) >= {"panda_joint1", "panda_joint2"}
    assert "/arm_controller/joint_trajectory" in runner.link.node.readers


def test_mujoco_go2_policy_pd_not_ik():
    from autosim.backends.mujoco.world import MujocoWorld

    settings = Config.load(ROOT / "config" / "dreamwaq_mujoco.yaml")
    world = MujocoWorld.from_settings(settings.data)
    try:
        assert world.dynamic_base is True
        assert world._use_vmc is False
        names = set(world.joint_states())
        assert names >= {
            "FL_hip_joint",
            "FL_thigh_joint",
            "FL_calf_joint",
            "RR_calf_joint",
        }
        world.set_cmd_vel(0.4, 0.0)
        policy = {
            "FL_hip_joint": 0.0,
            "FL_thigh_joint": 1.15,
            "FL_calf_joint": -1.64,
            "FR_hip_joint": 0.0,
            "FR_thigh_joint": 1.15,
            "FR_calf_joint": -1.64,
            "RL_hip_joint": 0.0,
            "RL_thigh_joint": 1.15,
            "RL_calf_joint": -1.64,
            "RR_hip_joint": 0.0,
            "RR_thigh_joint": 1.15,
            "RR_calf_joint": -1.64,
        }
        world.drive_gait(0.4, 0.0, 0.02, manual_joints=policy)
        assert world._joint_ref["FL_thigh_joint"] == pytest.approx(1.15)
        assert world._policy_pd is True
    finally:
        world.close()


def test_go2_settles_on_feet_not_hovering():
    from autosim.backends.mujoco.world import MujocoWorld

    settings = Config.load(ROOT / "config" / "dreamwaq_mujoco.yaml")
    world = MujocoWorld.from_settings(settings.data)
    try:
        world.reset(-5.5, 0.0, 0.0)
        world.set_cmd_vel(0.0, 0.0)
        for _ in range(80):
            world.drive_gait(0.0, 0.0, 0.02)
            world.step()
        gap = float(world.z) - world.terrain_height(world.x, world.y)
        assert 0.22 < gap < 0.40
        assert float(world.z) < 0.45
    finally:
        world.close()

