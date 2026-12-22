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

"""Gazebo Sim backend: registry, box-ray lidar, scenario occupancy map."""

from __future__ import annotations

import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from autosim.backends import WorldBackend, create_backend
from autosim.backends.gzsim.scene import occupancy_boxes
from autosim.runtime import Config
from autosim.runtime.presets import backend_config_path, compose_config

ROOT = Path(__file__).resolve().parents[1]


def _gzsim_cli_ready() -> bool:
    """True only when this machine has a working ``gz sim`` / ``ign gazebo``."""
    exe = shutil.which("gz") or shutil.which("ign")
    if exe is None:
        return False
    verb = "sim" if Path(exe).name == "gz" else "gazebo"
    try:
        probe = subprocess.run(
            [exe, verb, "--help"], capture_output=True, text=True, timeout=15
        )
    except (OSError, subprocess.SubprocessError):
        return False
    text = (probe.stdout or "") + (probe.stderr or "")
    return probe.returncode == 0 and "Invalid arguments" not in text


if not _gzsim_cli_ready():
    pytest.skip("gz sim CLI not available", allow_module_level=True)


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


def test_load_gzsim_yaml():
    settings = Config.load(ROOT / "config" / "gzsim.yaml")
    assert settings["habitat"]["backend"] == "gzsim"
    assert settings["habitat"]["scenario"]["enabled"] is True


def test_create_gzsim_backend_pose_and_scan():
    settings = Config.load(ROOT / "config" / "gzsim.yaml")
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


def test_gzsim_yaml_spawn_scan_after_occupied_cell():
    settings = Config.load(ROOT / "config" / "gzsim.yaml")
    world = create_backend(settings.data)
    try:
        ranges = world.laser_ranges(-3.14, 3.14, 36, 20.0)
        assert int(np.isfinite(ranges).sum()) >= 24
        color, depth = world.color_depth()
        assert color.shape[2] == 3
        assert np.isfinite(depth).any()
    finally:
        world.close()


def test_compose_burger_gzsim_scan_after_runner_reset():
    settings = compose_config(
        backend_config_path("gzsim"), mode="nav", robot="turtlebot3_burger"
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


def test_gzsim_sdf_scene_hits_wall():
    settings = Config.load(ROOT / "config" / "gzsim.yaml")
    data = dict(settings.data)
    habitat = dict(data["habitat"])
    habitat["path"] = str(ROOT / "config" / "gzsim" / "room.sdf")
    habitat["scenario"] = dict(habitat["scenario"])
    habitat["scenario"]["enabled"] = False
    data["habitat"] = habitat
    from autosim.backends.gzsim.world import GzsimWorld

    world = GzsimWorld.from_settings(data)
    try:
        world.set_pose(0.0, 0.0, 0.0)
        ranges = world.laser_ranges(0.0, 0.0, 1, 20.0)
        assert ranges.shape == (1,)
        assert 4.5 <= float(ranges[0]) <= 5.2
    finally:
        world.close()


def test_gzsim_runner_smoke(monkeypatch):
    import autosim.runtime.runner as runner_module
    from autosim.runtime import Runner
    from tests.test_runner_smoke import FakeLink

    monkeypatch.setattr(runner_module.time, "sleep", lambda seconds: None)
    monkeypatch.setattr(
        runner_module.SensorWorker,
        "submit",
        lambda self, fn, *args, **kwargs: fn(*args),
    )
    settings = Config.load(ROOT / "config" / "gzsim.yaml")
    settings.data["habitat"]["robot"]["control_hz"] = 20.0
    settings.data["habitat"]["map"]["rate_hz"] = 20.0
    settings.data["habitat"]["sensors"]["camera"]["rate_hz"] = 20.0
    settings.data["habitat"]["sensors"]["camera"]["width"] = 64
    settings.data["habitat"]["sensors"]["camera"]["height"] = 48
    settings.data["habitat"]["sensors"]["camera"]["depth_points_stride"] = 4
    settings.data["habitat"]["sensors"]["lidar_2d"]["num_beams"] = 36

    before = set(sys.modules)
    runner = Runner(settings, max_steps=5, link=FakeLink(), simulator=None)
    assert runner.backend == "gzsim"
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
