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

"""Tests for Map PLY cloud and grid projection (no Habitat)."""

from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from autosim.scene import Map


def test_habitat_semantic_ply_y_up_to_map_frame():
    # Habitat Y-up house: X/Z floor ~20 m, height ~3 m.
    xyz = np.array(
        [
            [0.0, 0.0, 0.0],
            [20.0, 0.0, 0.0],
            [0.0, 3.0, 10.0],
            [20.0, 3.0, 10.0],
            [5.0, 1.2, 2.0],
            [8.0, 0.1, 4.0],
            [12.0, 2.5, 6.0],
            [15.0, 1.0, 8.0],
        ],
        dtype=np.float64,
    )
    ros = Map.habitat_semantic_ply_to_map(xyz)
    np.testing.assert_allclose(ros[4], [5.0, -2.0, 1.2])
    # Already Z-up / ROS: leave (x, y, z).
    z_up = np.array(
        [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 8.0, 0.0], [10.0, 8.0, 0.0],
         [1.0, 1.0, 0.2], [2.0, 2.0, 1.5], [3.0, 3.0, 2.0], [4.0, 4.0, 0.5]],
        dtype=np.float64,
    )
    same = Map.habitat_semantic_ply_to_map(z_up)
    np.testing.assert_allclose(same, z_up)


def test_project_grid_carves_free_and_marks_occupied():
    builder = Map(
        {
            "ply": {
                "file": "",
                "channel": "/map/points",
                "range_max": 10.0,
                "horizontal": {"angle_min": -1, "angle_max": 1, "num_beams": 2},
                "vertical": {"angle_min": -0.1, "angle_max": 0.1, "num_rings": 2},
            },
            "grid": {
                "channel": "/map",
                "resolution": 1.0,
                "z_min": 0.1,
                "z_max": 2.0,
            },
        }
    )
    # Wall (z>=0.1) + floor (z<=0) so both occupied and free cells appear.
    cloud = np.array([[2.5, 0.5, 1.0], [1.5, 0.5, 0.0]], dtype=np.float32)
    grid, resolution, ox, oy, width, height = builder.project_grid(
        cloud, builder.settings["grid"], origin=(0.5, 0.5, 0.5)
    )
    assert resolution == 1.0
    assert np.any(grid == 100)
    assert np.any(grid == 0)


def test_paint_occupied_onto_preserves_navmesh_free():
    # Free corridor with unknown sides; wall lattice paints every cell occupied.
    base = np.array(
        [
            [-1, 0, -1],
            [-1, 0, -1],
        ],
        dtype=np.int8,
    )
    walls = np.full((2, 3), 100, dtype=np.int8)
    Map.paint_occupied_onto(base, 0.0, 0.0, 1.0, walls, 0.0, 0.0, 1.0)
    np.testing.assert_array_equal(
        base,
        np.array(
            [
                [100, 0, 100],
                [100, 0, 100],
            ],
            dtype=np.int8,
        ),
    )


def test_sample_writes_ply(tmp_path):
    from tests.fake_simulator import FakeSimulator

    ply_path = tmp_path / "scene.ply"
    builder = Map(
        {
            "ply": {
                "channel": "",
                "file": str(ply_path),
                "range_max": 10.0,
                "horizontal": {"angle_min": -np.pi, "angle_max": np.pi, "num_beams": 8},
                "vertical": {"angle_min": -0.2, "angle_max": 0.2, "num_rings": 2},
            },
            "grid": {
                "channel": "/map",
                "resolution": 0.5,
                "z_min": 0.0,
                "z_max": 2.0,
            },
        }
    )
    cloud, grid, *_ = builder.sample(FakeSimulator(), (0.0, 0.0))
    assert cloud.shape[0] == 16
    assert grid.dtype == np.int8
    text = Path(ply_path).read_text(encoding="utf-8")
    assert text.startswith("ply")
    assert "element vertex 16" in text


class _FakePathFinder:
    is_loaded = True

    def get_random_navigable_point(self):
        return (0.0, 1.25, 0.0)

    def get_bounds(self):
        return ((0.0, 0.0, 0.0), (2.0, 0.0, 2.0))

    def get_topdown_view(self, resolution, floor_height, island_radius):
        assert resolution > 0
        assert floor_height == 1.25
        assert island_radius == 0.5
        return np.array(
            [
                [True, False, True, False],
                [True, True, False, False],
            ],
            dtype=bool,
        )


def test_ground_relative_cloud_shifts_elevated_floor_to_zero():
    cloud = np.array([[1.0, 2.0, 4.5], [0.0, 0.0, 4.5]], dtype=np.float32)
    shifted = Map.ground_relative_cloud(cloud, 4.5)
    np.testing.assert_allclose(shifted[:, 2], 0.0)
    np.testing.assert_allclose(shifted[:, :2], cloud[:, :2])
    unchanged = Map.ground_relative_cloud(cloud, 0.0)
    np.testing.assert_array_equal(unchanged, cloud)


def test_sample_prefers_semantic_ply_over_navmesh(tmp_path):
    from tests.fake_simulator import FakeSimulator

    ply_path = tmp_path / "house_semantic.ply"
    points = []
    for x in range(6):
        for y in range(6):
            points.append((float(x), float(y), 0.0))
    for y in range(6):
        points.append((2.0, float(y), 1.0))
    with ply_path.open("w", encoding="utf-8") as handle:
        handle.write("ply\nformat ascii 1.0\n")
        handle.write(f"element vertex {len(points)}\n")
        handle.write("property float x\nproperty float y\nproperty float z\n")
        handle.write("end_header\n")
        for x, y, z in points:
            handle.write(f"{x} {y} {z}\n")

    simulator = FakeSimulator()
    simulator.session = SimpleNamespace(pathfinder=_FakePathFinder())
    simulator.semantic_ply_path = lambda: ply_path
    builder = Map(
        {
            "ply": {
                "channel": "/map/points",
                "file": "",
                "range_max": 10.0,
                "horizontal": {"angle_min": -1, "angle_max": 1, "num_beams": 2},
                "vertical": {"angle_min": -0.1, "angle_max": 0.1, "num_rings": 2},
            },
            "grid": {
                "channel": "/map",
                "resolution": 1.0,
                "z_min": 0.1,
                "z_max": 2.0,
            },
        }
    )
    _, grid, *_ = builder.sample(simulator, (0.0, 0.0))
    assert np.any(grid == 0)
    # Outside navmesh is unknown (-1); PLY walls may also stamp 100.
    assert np.any(grid != 0)
    assert set(np.unique(grid).tolist()).issubset({-1, 0, 100})


def test_sample_prefers_navmesh_grid_when_available():
    from tests.fake_simulator import FakeSimulator

    simulator = FakeSimulator()
    simulator.session = SimpleNamespace(pathfinder=_FakePathFinder())
    # Empty panoramic cloud so this test only checks navmesh free/unknown cells.
    simulator.world_cloud = lambda *args, **kwargs: np.zeros((0, 3), dtype=np.float32)
    builder = Map(
        {
            "ply": {
                "channel": "/map/points",
                "file": "",
                "range_max": 10.0,
                "horizontal": {"angle_min": -np.pi, "angle_max": np.pi, "num_beams": 8},
                "vertical": {"angle_min": -0.2, "angle_max": 0.2, "num_rings": 2},
            },
            "grid": {
                "channel": "/map",
                "resolution": 0.5,
                "z_min": 0.1,
                "z_max": 1.8,
            },
        }
    )

    _, grid, resolution, ox, oy, width, height = builder.sample(simulator, (0.0, 0.0))
    assert resolution == 0.5
    assert (width, height) == (4, 2)
    # origin_y = -(min_habitat_z + height * resolution) after row flip.
    assert (ox, oy) == (0.0, -1.0)
    np.testing.assert_array_equal(
        grid,
        np.array(
            [
                [0, 0, 100, 100],
                [0, 100, 0, 100],
            ],
            dtype=np.int8,
        ),
    )
    # Habitat (x=0.25, z=0.25) → ROS cell (col=0, row=0), which is free.
    assert grid[0, 0] == 0


def test_occupancy_range_stops_at_first_wall():
    grid = np.array(
        [
            [0, 0, 100, 0],
            [0, 0, 100, 0],
        ],
        dtype=np.int8,
    )
    # Origin in free cell (0.25, 0.25); shoot +X into occupied column 2.
    distance = Map.occupancy_range(
        origin_x=0.25,
        origin_y=0.25,
        yaw=0.0,
        grid=grid,
        resolution=1.0,
        grid_origin_x=0.0,
        grid_origin_y=0.0,
        range_max=10.0,
    )
    assert distance is not None
    assert 1.5 <= distance <= 2.5


def test_disc_occupied_detects_wall_cells():
    builder = Map({"grid": {"resolution": 1.0, "z_min": 0.1, "z_max": 2.0}})
    builder.cached_grid = (
        np.array([[0, 0, 100]], dtype=np.int8),
        1.0,
        0.0,
        0.0,
        3,
        1,
    )
    assert builder.disc_occupied(0.5, 0.5, radius=0.12) is False
    assert builder.disc_occupied(2.5, 0.5, radius=0.12) is True
    # Overlap the occupied square, not only its centre.
    assert builder.disc_occupied(1.89, 0.5, radius=0.12) is True


def test_last_free_on_segment_stops_before_wall():
    builder = Map({"grid": {"resolution": 1.0, "z_min": 0.1, "z_max": 2.0}})
    builder.cached_grid = (
        np.array([[0, 0, 100]], dtype=np.int8),
        1.0,
        0.0,
        0.0,
        3,
        1,
    )
    x, y = builder.last_free_on_segment(0.5, 0.5, 2.5, 0.5, radius=0.12)
    assert x < 2.0
    assert y == pytest.approx(0.5)
    assert builder.disc_occupied(x, y, radius=0.12) is False
    rx, ry = builder.recover_from_occupied(2.5, 0.5, radius=0.12)
    assert builder.disc_occupied(rx, ry, radius=0.12) is False


def test_clip_laser_ranges_blocks_through_wall_hits():
    builder = Map({"grid": {"resolution": 1.0, "z_min": 0.1, "z_max": 2.0}})
    builder.cached_grid = (
        np.array([[0, 0, 100, 0]], dtype=np.int8),
        1.0,
        0.0,
        0.0,
        4,
        1,
    )
    # Fake Habitat hit beyond the wall (3.5 m); clip must shrink to wall.
    ranges = np.array([3.5], dtype=np.float32)
    clipped = builder.clip_laser_ranges(
        ranges,
        np.array([0.0]),
        origin_x=0.25,
        origin_y=0.25,
        yaw=0.0,
        range_max=10.0,
    )
    assert clipped[0] < 3.0
    assert clipped[0] >= 1.5


def test_clip_laser_ranges_ignores_empty_warmup_stub():
    builder = Map({"grid": {"resolution": 0.05, "z_min": 0.1, "z_max": 2.0}})
    builder.cached_grid = (
        np.full((1, 1), -1, dtype=np.int8),
        0.05,
        0.0,
        0.0,
        1,
        1,
    )
    ranges = np.array([np.inf], dtype=np.float32)
    clipped = builder.clip_laser_ranges(
        ranges,
        np.array([0.0]),
        origin_x=0.0,
        origin_y=0.0,
        yaw=0.0,
        range_max=30.0,
    )
    assert not np.isfinite(clipped[0])


def test_occupancy_cloud_from_occupied_cells():
    grid = np.zeros((2, 3), dtype=np.int8)
    grid[1, 2] = 100
    cloud = Map.occupancy_cloud(grid, 1.0, 0.0, 0.0)
    assert cloud.shape == (1, 3)
    assert cloud[0, 0] == pytest.approx(2.5)
    assert cloud[0, 1] == pytest.approx(1.5)


def test_occupancy_range_skips_footprint_cells():
    grid = np.zeros((4, 80), dtype=np.int8)
    grid[0, :2] = 100
    grid[0, 40] = 100
    distance = Map.occupancy_range(
        origin_x=0.025,
        origin_y=0.025,
        yaw=0.0,
        grid=grid,
        resolution=0.05,
        grid_origin_x=0.0,
        grid_origin_y=0.0,
        range_max=10.0,
    )
    assert distance is not None
    assert distance >= 0.12
    assert 1.8 <= distance <= 2.2
