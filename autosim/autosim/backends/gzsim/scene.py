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

"""Build and parse Gazebo SDF worlds for ``gz sim`` and ``ign gazebo``."""

from __future__ import annotations

import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Iterable, Mapping

import numpy as np

# Standard system plugins that share the same C++ class name across
# Ignition Fortress (``ignition-gazebo-*-system``) and modern Gazebo Sim
# (``gz-sim-*-system``).
_CORE_PLUGIN_STEMS = (
    "physics",
    "user-commands",
    "scene-broadcaster",
    "sensors",
    "imu",
    "contact",
    "diff-drive",
    "odometry-publisher",
    "joint-state-publisher",
)


def sdf_scene_path(path: str) -> Path | None:
    """Return a readable ``.sdf`` / ``.world`` path, else ``None``.

    Checks both the direct/expanded path and relative to the ``autosim``
    package root (mirroring ``mujoco.scene.xml_scene_path``).
    """
    text = str(path or "").strip()
    if not text:
        return None
    candidate = Path(text).expanduser()
    if candidate.suffix.lower() not in {".sdf", ".world"}:
        return None
    if candidate.is_file():
        return candidate.resolve()
    package = Path(__file__).resolve().parents[3]
    relative = package / text
    if relative.is_file():
        return relative.resolve()
    return None


def rewrite_sdf_plugins(text: str, plugin_prefix: str) -> str:
    """Adapt standard Gazebo Sim plugin filenames to match ``plugin_prefix``.

    Allows an SDF authored for ``ignition-gazebo-*-system`` (e.g.
    ``config/gzsim/room.sdf``) to load cleanly under ``gz sim``
    (``gz-sim-*-system``), and vice versa.
    """
    target = str(plugin_prefix or "gz-sim").strip()
    if target == "gz-sim":
        source = "ignition-gazebo"
    elif target == "ignition-gazebo":
        source = "gz-sim"
    else:
        return text
    result = text
    for stem in _CORE_PLUGIN_STEMS:
        old = f"{source}-{stem}-system"
        new = f"{target}-{stem}-system"
        result = result.replace(old, new)
    if target == "gz-sim":
        result = re.sub(
            r'name="ignition::gazebo::systems::',
            'name="gz::sim::systems::',
            result,
        )
    return result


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


def occupancy_from_boxes(
    boxes: Iterable[tuple[float, float, float, float, float, float]],
    *,
    resolution: float = 0.1,
    pad: float = 0.5,
    z_length: float = 3.0,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Rasterize axis-aligned SDF boxes into an occupancy volume and cloud."""
    items = list(boxes)
    res = max(float(resolution), 1e-3)
    if not items:
        origin = np.array([-10.0, -10.0, 0.0], dtype=np.float64)
        nx = max(1, int(math.ceil(20.0 / res)))
        ny = max(1, int(math.ceil(20.0 / res)))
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
    idx = np.argwhere(occupied)
    if idx.size == 0:
        cloud = np.zeros((0, 3), dtype=np.float32)
    else:
        cloud = np.column_stack(
            (
                xmin + (idx[:, 0] + 0.5) * res,
                ymin + (idx[:, 1] + 0.5) * res,
                (idx[:, 2] + 0.5) * res,
            )
        ).astype(np.float32)
    return occupied, origin, cloud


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


def _traffic_cylinder_model(
    name: str, radius: float, height: float, rgba: str
) -> str:
    rad = max(float(radius), 0.02)
    length = max(float(height), 0.05)
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>0 0 -10 0 0 0</pose>
      <link name="link">
        <visual name="v">
          <geometry><cylinder><radius>{rad:.4f}</radius><length>{length:.4f}</length></cylinder></geometry>
          <material>
            <ambient>{rgba}</ambient>
            <diffuse>{rgba}</diffuse>
          </material>
        </visual>
      </link>
    </model>"""


def traffic_sdf_xml(
    n_obs: int,
    n_ped: int,
    obs_r: float,
    obs_h: float,
    ped_r: float,
    ped_h: float,
) -> str:
    """SDF models for dynamic obstacles and pedestrians (moved via ``set_pose``)."""
    parts = [
        _traffic_cylinder_model(f"dyn_obs_{i}", obs_r, obs_h, "0.85 0.45 0.15 1")
        for i in range(max(0, int(n_obs)))
    ]
    parts.extend(
        _traffic_cylinder_model(f"dyn_ped_{i}", ped_r, ped_h, "0.20 0.55 0.35 1")
        for i in range(max(0, int(n_ped)))
    )
    return "\n".join(parts)


def inject_traffic_sdf(sdf_text: str, traffic_xml: str) -> str:
    """Append traffic SDF models before ``</world>`` when not already present."""
    if not traffic_xml.strip():
        return sdf_text
    if 'name="dyn_obs_0"' in sdf_text or 'name="dyn_ped_0"' in sdf_text:
        return sdf_text
    marker = "</world>"
    index = sdf_text.rfind(marker)
    if index < 0:
        return sdf_text
    return sdf_text[:index] + traffic_xml + "\n  " + sdf_text[index:]


def _box_model(
    name: str, cx: float, cy: float, cz: float, sx: float, sy: float, sz: float
) -> str:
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


def _robot_sensors_xml(
    *,
    world_name: str,
    robot_model: str,
    eye_height: float,
    camera_width: int,
    camera_height: int,
    camera_hfov_rad: float,
    lidar_beams: int,
    lidar_range_max: float,
    enable_lidar_3d: bool = False,
    lidar_3d_h_beams: int = 360,
    lidar_3d_v_rings: int = 16,
    lidar_3d_v_min: float = -0.26,
    lidar_3d_v_max: float = 0.26,
    enable_imu: bool = True,
) -> str:
    """Optional Gazebo Sim GPU 2D/3D lidar, RGBD camera, and IMU on robot link."""
    sensor_z = max(0.02, float(eye_height) - 0.08)
    w = max(16, int(camera_width))
    h = max(16, int(camera_height))
    hfov = max(0.2, min(float(camera_hfov_rad), 2.9))
    beams = max(8, int(lidar_beams))
    rmax = max(1.0, float(lidar_range_max))
    prefix = f"/world/{world_name}/model/{robot_model}"
    blocks = [
        f"""        <sensor name="lidar_2d" type="gpu_lidar">
          <pose>0 0 {sensor_z:.4f} 0 0 0</pose>
          <topic>{prefix}/scan</topic>
          <update_rate>15</update_rate>
          <lidar>
            <scan>
              <horizontal>
                <samples>{beams}</samples>
                <resolution>1</resolution>
                <min_angle>-3.14159</min_angle>
                <max_angle>3.14159</max_angle>
              </horizontal>
            </scan>
            <range>
              <min>0.1</min>
              <max>{rmax:.2f}</max>
            </range>
          </lidar>
          <always_on>true</always_on>
        </sensor>""",
        f"""        <sensor name="rgbd_camera" type="rgbd_camera">
          <pose>0.06 0 {sensor_z:.4f} 0 0 0</pose>
          <topic>{prefix}/rgbd</topic>
          <update_rate>15</update_rate>
          <camera>
            <horizontal_fov>{hfov:.4f}</horizontal_fov>
            <image>
              <width>{w}</width>
              <height>{h}</height>
              <format>R8G8B8</format>
            </image>
            <clip>
              <near>0.1</near>
              <far>{rmax:.2f}</far>
            </clip>
          </camera>
          <always_on>true</always_on>
        </sensor>""",
    ]
    if enable_lidar_3d:
        h3 = max(8, int(lidar_3d_h_beams))
        v3 = max(2, int(lidar_3d_v_rings))
        blocks.append(
            f"""        <sensor name="lidar_3d" type="gpu_lidar">
          <pose>0 0 {sensor_z:.4f} 0 0 0</pose>
          <topic>{prefix}/points</topic>
          <update_rate>10</update_rate>
          <lidar>
            <scan>
              <horizontal>
                <samples>{h3}</samples>
                <resolution>1</resolution>
                <min_angle>-3.14159</min_angle>
                <max_angle>3.14159</max_angle>
              </horizontal>
              <vertical>
                <samples>{v3}</samples>
                <resolution>1</resolution>
                <min_angle>{float(lidar_3d_v_min):.4f}</min_angle>
                <max_angle>{float(lidar_3d_v_max):.4f}</max_angle>
              </vertical>
            </scan>
            <range>
              <min>0.1</min>
              <max>{rmax:.2f}</max>
            </range>
          </lidar>
          <always_on>true</always_on>
        </sensor>"""
        )
    if enable_imu:
        blocks.append(
            f"""        <sensor name="imu" type="imu">
          <pose>0 0 0 0 0 0</pose>
          <topic>{prefix}/imu</topic>
          <update_rate>100</update_rate>
          <always_on>true</always_on>
        </sensor>"""
        )
    return "\n".join(blocks)


def _diff_drive_robot_xml(
    *,
    world_name: str,
    robot_model: str,
    plugin_prefix: str,
    robot_radius: float,
    wheel_separation: float,
    wheel_radius: float,
    robot_sensors: str,
) -> str:
    """Dynamic differential-drive robot model with ``DiffDrive`` plugin."""
    r = max(0.05, float(robot_radius))
    wr = max(0.02, float(wheel_radius))
    sep = max(2.0 * wr + 0.02, float(wheel_separation))
    half_sep = 0.5 * sep
    body_z = wr + 0.04
    prefix = str(plugin_prefix or "gz-sim").strip()
    odom_topic = f"/world/{world_name}/model/{robot_model}/odometry"
    cmd_topic = f"/model/{robot_model}/cmd_vel"
    return f"""    <model name="{robot_model}">
      <static>false</static>
      <pose>0 0 {body_z:.4f} 0 0 0</pose>
      <link name="base">
        <inertial>
          <mass>5.0</mass>
          <inertia><ixx>0.08</ixx><iyy>0.08</iyy><izz>0.12</izz></inertia>
        </inertial>
        <collision name="c">
          <geometry><cylinder><radius>{r:.4f}</radius><length>0.12</length></cylinder></geometry>
        </collision>
        <visual name="v">
          <geometry><cylinder><radius>{r:.4f}</radius><length>0.12</length></cylinder></geometry>
          <material>
            <ambient>0.15 0.55 0.85 1</ambient>
            <diffuse>0.15 0.55 0.85 1</diffuse>
          </material>
        </visual>{robot_sensors}
      </link>
      <link name="left_wheel">
        <pose>0 {half_sep:.4f} {-0.04:.4f} -1.5707963 0 0</pose>
        <inertial>
          <mass>0.5</mass>
          <inertia><ixx>0.002</ixx><iyy>0.002</iyy><izz>0.002</izz></inertia>
        </inertial>
        <collision name="c">
          <geometry><cylinder><radius>{wr:.4f}</radius><length>0.02</length></cylinder></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
        <visual name="v">
          <geometry><cylinder><radius>{wr:.4f}</radius><length>0.02</length></cylinder></geometry>
        </visual>
      </link>
      <link name="right_wheel">
        <pose>0 {-half_sep:.4f} {-0.04:.4f} -1.5707963 0 0</pose>
        <inertial>
          <mass>0.5</mass>
          <inertia><ixx>0.002</ixx><iyy>0.002</iyy><izz>0.002</izz></inertia>
        </inertial>
        <collision name="c">
          <geometry><cylinder><radius>{wr:.4f}</radius><length>0.02</length></cylinder></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
        <visual name="v">
          <geometry><cylinder><radius>{wr:.4f}</radius><length>0.02</length></cylinder></geometry>
        </visual>
      </link>
      <link name="caster">
        <pose>{-0.7 * r:.4f} 0 {-0.04 - 0.5 * wr:.4f} 0 0 0</pose>
        <inertial>
          <mass>0.2</mass>
          <inertia><ixx>0.0005</ixx><iyy>0.0005</iyy><izz>0.0005</izz></inertia>
        </inertial>
        <collision name="c">
          <geometry><sphere><radius>{0.5 * wr:.4f}</radius></sphere></geometry>
          <surface><friction><ode><mu>0.01</mu><mu2>0.01</mu2></ode></friction></surface>
        </collision>
      </link>
      <joint name="left_wheel_joint" type="revolute">
        <parent>base</parent>
        <child>left_wheel</child>
        <axis><xyz>0 0 1</xyz></axis>
      </joint>
      <joint name="right_wheel_joint" type="revolute">
        <parent>base</parent>
        <child>right_wheel</child>
        <axis><xyz>0 0 1</xyz></axis>
      </joint>
      <joint name="caster_joint" type="ball">
        <parent>base</parent>
        <child>caster</child>
      </joint>
      <plugin filename="{prefix}-diff-drive-system" name="gz::sim::systems::DiffDrive">
        <left_joint>left_wheel_joint</left_joint>
        <right_joint>right_wheel_joint</right_joint>
        <wheel_separation>{sep:.4f}</wheel_separation>
        <wheel_radius>{wr:.4f}</wheel_radius>
        <odom_publish_frequency>50</odom_publish_frequency>
        <topic>{cmd_topic}</topic>
        <odom_topic>{odom_topic}</odom_topic>
      </plugin>
    </model>"""


def build_sdf(
    boxes: Iterable[tuple[float, float, float, float, float, float]],
    *,
    timestep: float = 0.004,
    robot_radius: float = 0.105,
    world_name: str = "autosim",
    robot_model: str = "robot",
    plugin_prefix: str = "gz-sim",
    traffic_xml: str = "",
    enable_gazebo_sensors: bool = False,
    render_engine: str = "ogre2",
    eye_height: float = 0.6,
    camera_width: int = 640,
    camera_height: int = 480,
    camera_hfov_deg: float = 90.0,
    lidar_beams: int = 360,
    lidar_range_max: float = 30.0,
    enable_lidar_3d: bool = False,
    lidar_3d_h_beams: int = 360,
    lidar_3d_v_rings: int = 16,
    lidar_3d_v_min: float = -0.26,
    lidar_3d_v_max: float = 0.26,
    enable_imu: bool = True,
    physics_drive: bool = False,
    wheel_separation: float = 0.16,
    wheel_radius: float = 0.033,
) -> str:
    """Compile a z-up SDF world with floor, walls, optional traffic, and robot."""
    models = [
        _box_model(f"wall_{index}", cx, cy, cz, sx, sy, sz)
        for index, (cx, cy, cz, sx, sy, sz) in enumerate(boxes)
    ]
    radius = max(0.04, float(robot_radius))
    dt = max(1e-4, float(timestep))
    prefix = str(plugin_prefix or "gz-sim").strip()
    body = "\n".join(models)
    traffic = traffic_xml.strip()
    traffic_block = f"\n{traffic}" if traffic else ""

    sensors_plugin = ""
    robot_sensors = ""
    if enable_gazebo_sensors:
        engine = str(render_engine or "ogre2").strip()
        sensors_plugin = (
            f'\n    <plugin filename="{prefix}-sensors-system" '
            f'name="gz::sim::systems::Sensors">'
            f"<render_engine>{engine}</render_engine></plugin>"
        )
        if enable_imu:
            sensors_plugin += (
                f'\n    <plugin filename="{prefix}-imu-system" '
                f'name="gz::sim::systems::Imu"/>'
            )
        robot_sensors = "\n" + _robot_sensors_xml(
            world_name=world_name,
            robot_model=robot_model,
            eye_height=eye_height,
            camera_width=camera_width,
            camera_height=camera_height,
            camera_hfov_rad=math.radians(float(camera_hfov_deg)),
            lidar_beams=lidar_beams,
            lidar_range_max=lidar_range_max,
            enable_lidar_3d=enable_lidar_3d,
            lidar_3d_h_beams=lidar_3d_h_beams,
            lidar_3d_v_rings=lidar_3d_v_rings,
            lidar_3d_v_min=lidar_3d_v_min,
            lidar_3d_v_max=lidar_3d_v_max,
            enable_imu=enable_imu,
        )

    if physics_drive:
        robot_xml = _diff_drive_robot_xml(
            world_name=world_name,
            robot_model=robot_model,
            plugin_prefix=prefix,
            robot_radius=radius,
            wheel_separation=wheel_separation,
            wheel_radius=wheel_radius,
            robot_sensors=robot_sensors,
        )
    else:
        robot_xml = f"""    <model name="{robot_model}">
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
        </visual>{robot_sensors}
      </link>
    </model>"""

    return f"""<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="{world_name}">
    <physics name="step" type="ignored">
      <max_step_size>{dt:.6f}</max_step_size>
      <real_time_factor>0</real_time_factor>
    </physics>
    <plugin filename="{prefix}-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="{prefix}-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="{prefix}-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>{sensors_plugin}
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <pose>0 0 -0.05 0 0 0</pose>
      <link name="link">
        <collision name="c">
          <geometry><box><size>80 80 0.1</size></box></geometry>
        </collision>
        <visual name="v">
          <geometry><box><size>80 80 0.1</size></box></geometry>
          <material>
            <ambient>0.35 0.35 0.36 1</ambient>
            <diffuse>0.35 0.35 0.36 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
{body}{traffic_block}
{robot_xml}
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


def _parse_pose(node: ET.Element | None) -> tuple[float, float, float, float, float, float]:
    """Parse an SDF ``<pose>x y z r p y</pose>`` element."""
    if node is None:
        return 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    text = (node.findtext("pose") or "").strip()
    if not text:
        return 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    parts = text.split()
    vals = [0.0] * 6
    for i in range(min(len(parts), 6)):
        try:
            vals[i] = float(parts[i])
        except ValueError:
            vals[i] = 0.0
    return vals[0], vals[1], vals[2], vals[3], vals[4], vals[5]


def _compose_planar_pose(
    parent: tuple[float, float, float, float, float, float],
    child: tuple[float, float, float, float, float, float],
) -> tuple[float, float, float, float, float, float]:
    """Compose two poses with planar yaw rotation."""
    px, py, pz, pr, pp, pyaw = parent
    cx, cy, cz, cr, cp, cyaw = child
    c = math.cos(pyaw)
    s = math.sin(pyaw)
    return (
        px + c * cx - s * cy,
        py + s * cx + c * cy,
        pz + cz,
        pr + cr,
        pp + cp,
        pyaw + cyaw,
    )


def _rotated_half_extents(sx: float, sy: float, sz: float, yaw: float) -> tuple[float, float, float]:
    """Conservative AABB half-extents for a yaw-rotated box."""
    c = abs(math.cos(yaw))
    s = abs(math.sin(yaw))
    return c * sx + s * sy, s * sx + c * sy, sz


def _geometry_half_extents(geom: ET.Element | None) -> tuple[float, float, float] | None:
    """Extract half-extents from SDF ``<box>`` or ``<cylinder>`` geometry."""
    if geom is None:
        return None
    box_size = geom.find("box/size")
    if box_size is not None and (box_size.text or "").strip():
        parts = box_size.text.split()
        if len(parts) >= 3:
            try:
                return 0.5 * float(parts[0]), 0.5 * float(parts[1]), 0.5 * float(parts[2])
            except ValueError:
                return None
    cyl = geom.find("cylinder")
    if cyl is not None:
        try:
            r = float((cyl.findtext("radius") or "").strip())
            length = float((cyl.findtext("length") or "").strip())
            return abs(r), abs(r), 0.5 * abs(length)
        except ValueError:
            return None
    return None


def boxes_from_sdf(
    text: str, *, robot_model: str = "robot"
) -> list[tuple[float, float, float, float, float, float]]:
    """Parse static collision boxes/cylinders from an SDF world (half-extents)."""
    try:
        root = ET.fromstring(text)
    except ET.ParseError:
        return []
    world = root.find("world")
    if world is None:
        return []
    skip_names = {str(robot_model or "robot"), "ground_plane", "floor", "sun"}
    boxes: list[tuple[float, float, float, float, float, float]] = []
    for model in world.findall("model"):
        name = str(model.get("name") or "")
        if name in skip_names or name.startswith("dyn_"):
            continue
        mpose = _parse_pose(model)
        links = model.findall("link")
        for link in links:
            lpose = _compose_planar_pose(mpose, _parse_pose(link))
            for collision in link.findall("collision"):
                cpose = _compose_planar_pose(lpose, _parse_pose(collision))
                ext = _geometry_half_extents(collision.find("geometry"))
                if ext is None:
                    continue
                sx, sy, sz = _rotated_half_extents(ext[0], ext[1], ext[2], cpose[5])
                boxes.append((cpose[0], cpose[1], cpose[2], sx, sy, sz))
    return boxes


def _visual_rgb(visual: ET.Element, default: tuple[float, float, float]) -> tuple[float, float, float]:
    """Parse diffuse or ambient RGB from an SDF ``<visual>``."""
    for tag in ("material/diffuse", "material/ambient"):
        node = visual.find(tag)
        if node is not None and (node.text or "").strip():
            parts = node.text.split()
            if len(parts) >= 3:
                try:
                    return (
                        max(0.0, min(1.0, float(parts[0]))),
                        max(0.0, min(1.0, float(parts[1]))),
                        max(0.0, min(1.0, float(parts[2]))),
                    )
                except ValueError:
                    pass
    return default


def visual_boxes_from_sdf(
    text: str, *, robot_model: str = "robot"
) -> list[tuple[str, float, float, float, float, float, float, tuple[float, float, float]]]:
    """Axis-aligned visual boxes for Autoviz 3D View (``scene_markers``)."""
    try:
        root = ET.fromstring(text)
    except ET.ParseError:
        return []
    world = root.find("world")
    if world is None:
        return []
    skip_names = {str(robot_model or "robot"), "sun"}
    boxes: list[
        tuple[str, float, float, float, float, float, float, tuple[float, float, float]]
    ] = []
    for model in world.findall("model"):
        name = str(model.get("name") or "")
        if name in skip_names or name.startswith("dyn_"):
            continue
        mpose = _parse_pose(model)
        default_rgb = (0.35, 0.35, 0.36) if name in {"ground_plane", "floor"} else (0.62, 0.63, 0.66)
        for link in model.findall("link"):
            lpose = _compose_planar_pose(mpose, _parse_pose(link))
            visuals = link.findall("visual")
            elements = visuals if visuals else link.findall("collision")
            for idx, elem in enumerate(elements):
                epose = _compose_planar_pose(lpose, _parse_pose(elem))
                ext = _geometry_half_extents(elem.find("geometry"))
                if ext is None:
                    continue
                sx, sy, sz = _rotated_half_extents(ext[0], ext[1], ext[2], epose[5])
                rgb = _visual_rgb(elem, default_rgb) if visuals else default_rgb
                label = name if idx == 0 else f"{name}_{idx}"
                boxes.append((label, epose[0], epose[1], epose[2], sx, sy, sz, rgb))
    return boxes
