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

"""Build MuJoCo MJCF from scenario occupancy or a user XML path."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Iterable, Mapping

import numpy as np


def xml_scene_path(path: str) -> Path | None:
    """Return a readable ``.xml`` MJCF path, else ``None``."""
    text = str(path or "").strip()
    if not text:
        return None
    candidate = Path(text).expanduser()
    if candidate.suffix.lower() != ".xml":
        return None
    if candidate.is_file():
        return candidate.resolve()
    package = Path(__file__).resolve().parents[3]
    relative = package / text
    if relative.is_file():
        return relative.resolve()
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


def traffic_slot_counts(
    scenario_cfg: Mapping[str, Any] | None,
) -> tuple[int, int, float, float, float, float]:
    """Return obstacle/pedestrian slot counts and cylinder sizes."""
    block = dict(scenario_cfg or {})
    obstacle = dict(block.get("obstacle") or {})
    pedestrian = dict(block.get("pedestrian") or {})
    n_obs = int(obstacle.get("count", 0) or 0) if obstacle.get("enabled", False) else 0
    n_ped = (
        int(pedestrian.get("count", 0) or 0) if pedestrian.get("enabled", False) else 0
    )
    obs_r = float(obstacle.get("radius", 0.4) or 0.4)
    obs_h = float(obstacle.get("height", 1.0) or 1.0)
    ped_r = float(pedestrian.get("radius", 0.2) or 0.2)
    ped_h = float(pedestrian.get("height", 1.7) or 1.7)
    return max(0, n_obs), max(0, n_ped), obs_r, obs_h, ped_r, ped_h


def _mocap_cylinder(name: str, radius: float, height: float, rgba: str) -> str:
    half = 0.5 * max(float(height), 0.05)
    rad = max(float(radius), 0.02)
    return (
        f'    <body name="{name}" mocap="true" pos="0 0 -10">\n'
        f'      <geom name="{name}_geom" type="cylinder" size="{rad:.4f} {half:.4f}" '
        f'rgba="{rgba}" contype="0" conaffinity="0"/>\n'
        f"    </body>"
    )


def traffic_mocap_xml(
    n_obs: int,
    n_ped: int,
    obs_r: float,
    obs_h: float,
    ped_r: float,
    ped_h: float,
) -> str:
    """MJCF mocap cylinders for dynamic obstacles and pedestrians."""
    parts = [
        _mocap_cylinder(f"dyn_obs_{i}", obs_r, obs_h, "0.85 0.45 0.15 1")
        for i in range(max(0, int(n_obs)))
    ]
    parts.extend(
        _mocap_cylinder(f"dyn_ped_{i}", ped_r, ped_h, "0.20 0.55 0.35 1")
        for i in range(max(0, int(n_ped)))
    )
    return "\n".join(parts)


def inject_traffic_mocap(xml_text: str, mocap_xml: str) -> str:
    """Append traffic mocap bodies before ``</worldbody>`` when missing."""
    if not mocap_xml.strip():
        return xml_text
    if 'name="dyn_obs_0"' in xml_text or 'name="dyn_ped_0"' in xml_text:
        return xml_text
    marker = "</worldbody>"
    index = xml_text.rfind(marker)
    if index < 0:
        return xml_text
    return xml_text[:index] + mocap_xml + "\n  " + xml_text[index:]


def boxes_from_mjcf(text: str) -> list[tuple[float, float, float, float, float, float]]:
    """Parse static box geoms from MJCF (half-extents)."""
    try:
        root = ET.fromstring(text)
    except ET.ParseError:
        return []
    boxes: list[tuple[float, float, float, float, float, float]] = []
    for geom in root.findall(".//geom"):
        if str(geom.get("type") or "sphere") != "box":
            continue
        name = str(geom.get("name") or "")
        # Walkable treads/landings use stair_* so 2D occupancy stays a hallway.
        # Go2 limb/torso ``*_col`` boxes are the robot, not walls.
        if (
            name in {"floor", "ground", "robot_geom", "base_col"}
            or name.startswith("stair_")
            or name.startswith("rail_")
            or name.endswith("_col")
        ):
            continue
        pose = (geom.get("pos") or "0 0 0").split()
        size = (geom.get("size") or "").split()
        if len(pose) < 3 or len(size) < 3:
            continue
        try:
            cx, cy, cz = (float(pose[i]) for i in range(3))
            sx, sy, sz = (float(size[i]) for i in range(3))
        except ValueError:
            continue
        boxes.append((cx, cy, cz, sx, sy, sz))
    return boxes


_SCENE_RGB = {
    "floor": (0.40, 0.38, 0.34),
    "grid": (0.40, 0.38, 0.34),
    "concrete": (0.62, 0.60, 0.56),
    "conc": (0.62, 0.60, 0.56),
    "tread": (0.72, 0.58, 0.38),
    "riser": (0.55, 0.42, 0.28),
    "wall": (0.78, 0.79, 0.80),
    "rail": (0.18, 0.20, 0.22),
}


def visual_boxes_from_mjcf(
    text: str,
) -> list[tuple[str, float, float, float, float, float, float, tuple[float, float, float]]]:
    """Axis-aligned boxes for Autoviz 3D View (includes stair_* / walls / floor)."""
    try:
        root = ET.fromstring(text)
    except ET.ParseError:
        return []
    materials: dict[str, tuple[float, float, float]] = dict(_SCENE_RGB)
    for material in root.findall(".//material"):
        name = str(material.get("name") or "")
        rgba = (material.get("rgba") or "").split()
        if name and len(rgba) >= 3:
            try:
                materials[name] = (float(rgba[0]), float(rgba[1]), float(rgba[2]))
            except ValueError:
                pass
    boxes: list[
        tuple[str, float, float, float, float, float, float, tuple[float, float, float]]
    ] = []
    for geom in root.findall(".//geom"):
        name = str(geom.get("name") or "")
        if name in {"robot_geom"} or name.startswith("dyn_"):
            continue
        gtype = str(geom.get("type") or "sphere")
        pose = (geom.get("pos") or "0 0 0").split()
        size = (geom.get("size") or "").split()
        if len(pose) < 3 or len(size) < 2:
            continue
        try:
            cx, cy, cz = (float(pose[i]) for i in range(3))
            sx, sy = float(size[0]), float(size[1])
            sz = float(size[2]) if len(size) > 2 else 0.02
        except ValueError:
            continue
        if gtype == "plane":
            sz = 0.02
            cz = float(cz)
        elif gtype != "box":
            continue
        rgb = materials.get("wall", (0.7, 0.7, 0.7))
        mat = str(geom.get("material") or "")
        if mat in materials:
            rgb = materials[mat]
        elif name.startswith("stair_up") or name.startswith("stair_dn"):
            rgb = materials.get("tread", rgb)
        elif name.startswith("stair_"):
            rgb = materials.get("concrete", rgb)
        elif name.startswith("wall"):
            rgb = materials.get("wall", rgb)
        elif name.startswith("rail"):
            rgb = materials.get("rail", rgb)
        elif name in {"floor", "ground"}:
            rgb = materials.get("floor", rgb)
        rgba = (geom.get("rgba") or "").split()
        if len(rgba) >= 3:
            try:
                rgb = (float(rgba[0]), float(rgba[1]), float(rgba[2]))
            except ValueError:
                pass
        boxes.append((name or f"geom_{len(boxes)}", cx, cy, cz, sx, sy, sz, rgb))
    return boxes


def occupancy_from_boxes(
    boxes: Iterable[tuple[float, float, float, float, float, float]],
    *,
    resolution: float = 0.1,
    pad: float = 0.5,
    z_length: float = 3.0,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Rasterize axis-aligned boxes into an occupancy volume and point cloud."""
    items = list(boxes)
    res = max(float(resolution), 1e-3)
    if not items:
        # Walkable MJCF (stairs, no walls): keep spawn inside free space.
        origin = np.array([-16.0, -8.0, 0.0], dtype=np.float64)
        nx = max(1, int(math.ceil(32.0 / res)))
        ny = max(1, int(math.ceil(16.0 / res)))
        occupied = np.zeros((nx, ny, 1), dtype=bool)
        return occupied, origin, np.zeros((0, 3), dtype=np.float32)
    xmin = min(cx - sx for cx, cy, cz, sx, sy, sz in items) - pad
    xmax = max(cx + sx for cx, cy, cz, sx, sy, sz in items) + pad
    ymin = min(cy - sy for cx, cy, cz, sx, sy, sz in items) - pad
    ymax = max(cy + sy for cx, cy, cz, sx, sy, sz in items) + pad
    nx = max(1, int(math.ceil((xmax - xmin) / res - 1e-12)))
    ny = max(1, int(math.ceil((ymax - ymin) / res - 1e-12)))
    nz = max(1, int(math.ceil(float(z_length) / res - 1e-12)))
    occupied = np.zeros((nx, ny, nz), dtype=bool)
    origin = np.array([xmin, ymin, 0.0], dtype=np.float64)
    for cx, cy, cz, sx, sy, sz in items:
        ix0 = max(0, int(math.floor((cx - sx - xmin) / res)))
        ix1 = min(nx - 1, int(math.floor((cx + sx - xmin) / res)))
        iy0 = max(0, int(math.floor((cy - sy - ymin) / res)))
        iy1 = min(ny - 1, int(math.floor((cy + sy - ymin) / res)))
        iz0 = max(0, int(math.floor((cz - sz) / res)))
        iz1 = min(nz - 1, int(math.floor((cz + sz) / res)))
        occupied[ix0 : ix1 + 1, iy0 : iy1 + 1, iz0 : iz1 + 1] = True
    points = []
    for ix, iy, iz in np.argwhere(occupied):
        points.append(
            (
                xmin + (ix + 0.5) * res,
                ymin + (iy + 0.5) * res,
                (iz + 0.5) * res,
            )
        )
    cloud = (
        np.asarray(points, dtype=np.float32)
        if points
        else np.zeros((0, 3), dtype=np.float32)
    )
    return occupied, origin, cloud


def build_mjcf(
    boxes: Iterable[tuple[float, float, float, float, float, float]],
    *,
    timestep: float = 0.002,
    camera_fovy: float = 70.0,
    camera_z: float = 0.6,
    robot_radius: float = 0.105,
    traffic_xml: str = "",
) -> str:
    """Compile a z-up MJCF scene with floor, walls, and a mocap robot."""
    geoms = []
    for index, (cx, cy, cz, sx, sy, sz) in enumerate(boxes):
        geoms.append(
            '    <geom name="wall_{i}" type="box" pos="{x:.4f} {y:.4f} {z:.4f}" '
            'size="{sx:.4f} {sy:.4f} {sz:.4f}" rgba="0.55 0.55 0.58 1" '
            'contype="1" conaffinity="1"/>'.format(
                i=index, x=cx, y=cy, z=cz, sx=sx, sy=sy, sz=sz
            )
        )
    radius = max(0.04, float(robot_radius))
    fovy = max(10.0, min(float(camera_fovy), 170.0))
    cam_z = max(0.05, float(camera_z))
    dt = max(1e-4, float(timestep))
    body = "\n".join(geoms)
    traffic = traffic_xml.strip()
    traffic_block = f"\n{traffic}" if traffic else ""
    return f"""<mujoco model="autosim_mujoco">
  <option timestep="{dt:.6f}" gravity="0 0 -9.81" integrator="implicitfast"/>
  <visual>
    <global offwidth="1280" offheight="960"/>
  </visual>
  <asset>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.25 0.28 0.30"
             rgb2="0.18 0.20 0.22" width="512" height="512"/>
    <material name="floor" texture="grid" texrepeat="8 8" reflectance="0.05"/>
  </asset>
  <worldbody>
    <light name="sun" pos="0 0 6" dir="0 0 -1" diffuse="0.8 0.8 0.8"/>
    <geom name="floor" type="plane" size="40 40 0.1" material="floor"
          contype="1" conaffinity="1"/>
{body}{traffic_block}
    <body name="robot" mocap="true" pos="0 0 0">
      <geom name="robot_geom" type="cylinder" size="{radius:.4f} 0.08"
            pos="0 0 0.08" rgba="0.15 0.55 0.85 1" contype="0" conaffinity="0"/>
      <camera name="onboard" pos="0.06 0 {cam_z:.4f}" xyaxes="0 -1 0 0 0 1"
              fovy="{fovy:.2f}"/>
    </body>
  </worldbody>
</mujoco>
"""


def load_user_xml(path: Path) -> str:
    """Read a user MJCF file."""
    return path.read_text(encoding="utf-8")
