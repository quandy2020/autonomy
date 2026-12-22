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

"""Build Gazebo SDF from scenario occupancy or a user ``.sdf`` / ``.world``."""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Iterable

import numpy as np


def sdf_scene_path(path: str) -> Path | None:
    """Return a readable SDF world path, else ``None``."""
    text = str(path or "").strip()
    if not text:
        return None
    candidate = Path(text).expanduser()
    if candidate.suffix.lower() not in {".sdf", ".world"}:
        return None
    if candidate.is_file():
        return candidate.resolve()
    return None


def occupancy_boxes(
    occupied: np.ndarray,
    origin: np.ndarray,
    resolution: float,
    *,
    z_min: float = 0.1,
    wall_height: float = 2.0,
) -> list[tuple[float, float, float, float, float, float]]:
    """Merge occupied voxel columns into axis-aligned wall boxes.

    Returns:
        ``(cx, cy, cz, sx, sy, sz)`` half-extents in the map frame (z-up).
    """
    volume = np.asarray(occupied, dtype=bool)
    if volume.ndim != 3 or volume.size == 0 or resolution <= 0.0:
        return []
    origin = np.asarray(origin, dtype=np.float64).reshape(3)
    centers_z = origin[2] + (np.arange(volume.shape[2]) + 0.5) * float(resolution)
    use = centers_z >= float(z_min)
    columns = volume[:, :, use].any(axis=2) if np.any(use) else volume.any(axis=2)
    nx, ny = int(columns.shape[0]), int(columns.shape[1])
    height = max(float(wall_height), float(resolution))
    half_z = 0.5 * height
    boxes: list[tuple[float, float, float, float, float, float]] = []
    res = float(resolution)
    for ix in range(nx):
        iy = 0
        while iy < ny:
            if not bool(columns[ix, iy]):
                iy += 1
                continue
            iy2 = iy + 1
            while iy2 < ny and bool(columns[ix, iy2]):
                iy2 += 1
            cx = float(origin[0] + (ix + 0.5) * res)
            cy = float(origin[1] + 0.5 * (iy + iy2) * res)
            sx = 0.5 * res
            sy = 0.5 * (iy2 - iy) * res
            boxes.append((cx, cy, half_z, sx, sy, half_z))
            iy = iy2
    return boxes


def default_room_boxes(
    half_extent: float = 5.0, wall_height: float = 2.0, thickness: float = 0.1
) -> list[tuple[float, float, float, float, float, float]]:
    """Four walls of an axis-aligned room centered at the origin."""
    half = float(half_extent)
    thick = 0.5 * float(thickness)
    hz = 0.5 * float(wall_height)
    return [
        (half, 0.0, hz, thick, half + thick, hz),
        (-half, 0.0, hz, thick, half + thick, hz),
        (0.0, half, hz, half + thick, thick, hz),
        (0.0, -half, hz, half + thick, thick, hz),
    ]


def _box_model(name: str, cx: float, cy: float, cz: float, sx: float, sy: float, sz: float) -> str:
    """SDF static box; ``s*`` are MuJoCo-style half-extents."""
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 0</pose>
      <link name="link">
        <collision name="c">
          <geometry><box><size>{2.0 * sx:.4f} {2.0 * sy:.4f} {2.0 * sz:.4f}</size></box></geometry>
        </collision>
        <visual name="v">
          <geometry><box><size>{2.0 * sx:.4f} {2.0 * sy:.4f} {2.0 * sz:.4f}</size></box></geometry>
          <material>
            <ambient>0.55 0.55 0.58 1</ambient>
            <diffuse>0.55 0.55 0.58 1</diffuse>
          </material>
        </visual>
      </link>
    </model>"""


def build_sdf(
    boxes: Iterable[tuple[float, float, float, float, float, float]],
    *,
    timestep: float = 0.004,
    robot_radius: float = 0.105,
    world_name: str = "autosim",
) -> str:
    """Compile a z-up SDF world with floor, walls, and a static robot."""
    models = [
        _box_model(f"wall_{index}", cx, cy, cz, sx, sy, sz)
        for index, (cx, cy, cz, sx, sy, sz) in enumerate(boxes)
    ]
    radius = max(0.04, float(robot_radius))
    dt = max(1e-4, float(timestep))
    body = "\n".join(models)
    return f"""<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="{world_name}">
    <physics name="step" type="ignored">
      <max_step_size>{dt:.6f}</max_step_size>
      <real_time_factor>0</real_time_factor>
    </physics>
    <plugin filename="ignition-gazebo-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="ignition-gazebo-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <model name="ground_plane">
      <static>true</static>
      <pose>0 0 -0.05 0 0 0</pose>
      <link name="link">
        <collision name="c">
          <geometry><box><size>80 80 0.1</size></box></geometry>
        </collision>
        <visual name="v">
          <geometry><box><size>80 80 0.1</size></box></geometry>
        </visual>
      </link>
    </model>
{body}
    <model name="robot">
      <static>true</static>
      <pose>0 0 0.08 0 0 0</pose>
      <link name="base">
        <collision name="c">
          <geometry><cylinder><radius>{radius:.4f}</radius><length>0.16</length></cylinder></geometry>
        </collision>
        <visual name="v">
          <geometry><cylinder><radius>{radius:.4f}</radius><length>0.16</length></cylinder></geometry>
          <material>
            <ambient>0.15 0.55 0.85 1</ambient>
            <diffuse>0.15 0.55 0.85 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
  </world>
</sdf>
"""


def world_name_from_sdf(text: str, default: str = "autosim") -> str:
    """Read ``<world name>`` from SDF text."""
    try:
        root = ET.fromstring(text)
    except ET.ParseError:
        return default
    world = root.find("world")
    if world is None:
        return default
    return str(world.get("name") or default)


def boxes_from_sdf(text: str) -> list[tuple[float, float, float, float, float, float]]:
    """Parse static box models from a simple SDF world (half-extents)."""
    try:
        root = ET.fromstring(text)
    except ET.ParseError:
        return []
    world = root.find("world")
    if world is None:
        return []
    boxes: list[tuple[float, float, float, float, float, float]] = []
    for model in world.findall("model"):
        name = str(model.get("name") or "")
        if name in {"robot", "ground_plane"}:
            continue
        pose_text = (model.findtext("pose") or "0 0 0 0 0 0").split()
        try:
            mx, my, mz = (float(pose_text[i]) for i in range(3))
        except (IndexError, ValueError):
            mx = my = mz = 0.0
        size_node = model.find(".//collision/geometry/box/size")
        if size_node is None or not (size_node.text or "").strip():
            continue
        parts = size_node.text.split()
        if len(parts) < 3:
            continue
        try:
            lx, ly, lz = (float(parts[i]) for i in range(3))
        except ValueError:
            continue
        boxes.append((mx, my, mz, 0.5 * lx, 0.5 * ly, 0.5 * lz))
    return boxes
