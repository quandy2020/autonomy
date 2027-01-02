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

"""Gazebo Sim WorldBackend: thin orchestrator over transport, server, raycast, sensors."""

from __future__ import annotations

import math
import os
from pathlib import Path
from typing import Any, Mapping, Optional, Tuple

import numpy as np

from autosim.backends.capabilities import GZSIM_CAPABILITIES
from autosim.backends.fake.map import Map as FakeMap
from autosim.backends.gzsim.raycast import BoxRaycaster, ray_aabb_scalar
from autosim.backends.gzsim.scene import (
    boxes_from_sdf,
    build_sdf,
    default_room_boxes,
    inject_traffic_sdf,
    occupancy_boxes,
    occupancy_from_boxes,
    rewrite_sdf_plugins,
    sdf_scene_path,
    traffic_sdf_xml,
    traffic_slot_counts,
    visual_boxes_from_sdf,
    world_name_from_sdf,
)
from autosim.backends.gzsim.sensors import GzSensorSuite
from autosim.backends.gzsim.server import GzServer
from autosim.backends.gzsim.transport import GzFlavor, GzTransport, detect_flavor
from autosim.robot.urdf import UrdfModel
from autosim.scene.gen.volume import Volume

# Backward-compatible aliases
_ray_aabb = ray_aabb_scalar


def _ign_bin(preferred: str = "auto") -> str:
    """Return the Gazebo Sim CLI path (``gz`` or ``ign``)."""
    return detect_flavor(preferred).binary


def _bind_box_map(
    map_cfg: Mapping[str, Any] | None,
    boxes: list[tuple[float, float, float, float, float, float]],
    *,
    z_length: float = 3.0,
) -> FakeMap | None:
    """Build a FakeMap from SDF wall boxes so ``/map`` matches the loaded scene."""
    if not map_cfg or not map_cfg.get("enabled", False):
        return None
    grid_cfg = map_cfg.get("grid") if isinstance(map_cfg.get("grid"), Mapping) else {}
    resolution = float((grid_cfg or {}).get("resolution", 0.1) or 0.1)
    occupied, origin, points = occupancy_from_boxes(
        boxes, resolution=resolution, z_length=z_length
    )
    built = FakeMap(map_cfg)
    built.occupied = occupied
    built.origin = origin
    built.resolution = float(resolution)
    built.points = points
    built.grid = Volume.planar(occupied, origin, resolution, z_max=2.5)
    built.cached_cloud = points
    built.cached_grid = built.grid
    return built


class GzsimWorld:
    """WorldBackend orchestrating Gazebo Sim server, transport, map, and full sensors."""

    capabilities = GZSIM_CAPABILITIES

    def __init__(
        self,
        *,
        camera: Mapping[str, Any],
        map_cfg: Mapping[str, Any] | None,
        scenario_cfg: Mapping[str, Any] | None,
        gzsim_cfg: Mapping[str, Any] | None = None,
        sensors_cfg: Mapping[str, Any] | None = None,
        path: str = "",
        urdf_path: str = "",
        robot_radius: float = 0.105,
        base_link_height: float = 0.0,
        wheel_separation: float = 0.16,
        wheel_radius: float = 0.033,
        block_motion: bool = False,
        control_hz: float = 50.0,
        x: float = 0.0,
        y: float = 0.0,
        yaw: float = 0.0,
        transport: GzTransport | None = None,
        start_server: bool = True,
    ) -> None:
        gz_cfg = dict(gzsim_cfg or {})
        flavor_pref = str(gz_cfg.get("flavor") or "auto").strip().lower()
        if transport is not None:
            self.transport = transport
            self.flavor: GzFlavor = transport.flavor
        else:
            self.flavor = detect_flavor(flavor_pref)
            partition = f"autosim_gz_{os.getpid()}_{id(self) & 0xFFFF:x}"
            self.transport = GzTransport(self.flavor, partition)
        self.partition = self.transport.partition
        self.ign = self.flavor.binary

        self.x = float(x)
        self.y = float(y)
        self.z = 0.0
        self.yaw = float(yaw)
        self.robot_radius = float(robot_radius)
        self.base_link_height = float(base_link_height or 0.0)
        self.wheel_separation = float(wheel_separation or 0.16)
        self.wheel_radius = float(wheel_radius or 0.033)
        self.robot_model = str(gz_cfg.get("robot_model") or "robot").strip() or "robot"
        self.gui = bool(gz_cfg.get("gui", False))
        self.realtime = bool(gz_cfg.get("realtime", False))
        self.physics_drive = bool(gz_cfg.get("physics_drive", False))
        self.dynamic_base = self.physics_drive
        self._cmd_linear = 0.0
        self._cmd_angular = 0.0
        self.render_engine = str(gz_cfg.get("render_engine") or "ogre2").strip() or "ogre2"
        self.sensor_source = str(gz_cfg.get("sensor_source") or "raycast").strip().lower()
        if self.sensor_source not in {"raycast", "gazebo", "auto"}:
            self.sensor_source = "raycast"
        self.extra_args = [str(a) for a in (gz_cfg.get("extra_args") or ()) if str(a).strip()]
        sync_traffic_opt = gz_cfg.get("sync_traffic")
        self.sync_traffic = (
            bool(sync_traffic_opt)
            if sync_traffic_opt is not None
            else bool(self.transport.is_native)
        )
        self.block_motion = bool(block_motion or gz_cfg.get("block_motion", False))
        self.traffic: Any = None
        self._last_synced_pose: tuple[float, float, float] | None = None
        self._last_traffic_poses: dict[str, tuple[float, float, float]] = {}

        try:
            self.urdf = UrdfModel.load(str(urdf_path or ""))
        except (FileNotFoundError, ValueError):
            self.urdf = None

        self.timestep = max(1e-4, float(gz_cfg.get("timestep", 0.004)))
        hz = max(1.0, float(control_hz or 50.0))
        self.steps_per_tick = max(1, int(round((1.0 / hz) / self.timestep)))
        enable_gz_sensors = self.sensor_source == "gazebo" or (
            self.sensor_source == "auto" and self.transport.is_native
        )
        self._enable_gz_sensors = bool(enable_gz_sensors)

        # Build scene SDF + map + static boxes
        self.map_builder: Optional[FakeMap] = None
        scenario_on = bool(scenario_cfg and scenario_cfg.get("enabled", False))
        n_obs, n_ped, obs_r, obs_h, ped_r, ped_h = traffic_slot_counts(scenario_cfg)
        self._traffic_slots = (n_obs, n_ped)
        traffic_xml = traffic_sdf_xml(n_obs, n_ped, obs_r, obs_h, ped_r, ped_h)

        s_cfg = dict(sensors_cfg or {})
        lidar_cfg = s_cfg.get("lidar_2d") or {}
        lidar3d_cfg = s_cfg.get("lidar_3d") or {}
        lidar3d_h = lidar3d_cfg.get("horizontal") or {}
        lidar3d_v = lidar3d_cfg.get("vertical") or {}
        imu_cfg = s_cfg.get("imu") or {}

        sdf_path = sdf_scene_path(path)
        self._sdf_scene = sdf_path is not None
        if sdf_path is not None:
            raw_sdf = sdf_path.read_text(encoding="utf-8")
            sdf_text = rewrite_sdf_plugins(raw_sdf, self.flavor.plugin_prefix)
            sdf_text = inject_traffic_sdf(sdf_text, traffic_xml)
            self.world_name = world_name_from_sdf(sdf_text)
            self.boxes = (
                boxes_from_sdf(sdf_text, robot_model=self.robot_model)
                or default_room_boxes()
            )
            z_length = float((scenario_cfg or {}).get("z_length", 3.0) or 3.0)
            self.map_builder = _bind_box_map(map_cfg, self.boxes, z_length=z_length)
            self.scenario_points = (
                np.asarray(self.map_builder.points, dtype=np.float32).reshape(-1, 3)
                if self.map_builder is not None
                else np.zeros((0, 3), dtype=np.float32)
            )
            self._sdf_source: Path | None = sdf_path
            self._sdf_text = sdf_text
        else:
            if map_cfg and map_cfg.get("enabled", False) and scenario_on:
                self.map_builder = FakeMap(map_cfg).build(scenario_cfg)
            boxes = default_room_boxes()
            if self.map_builder is not None and self.map_builder.occupied is not None:
                wall_h = float((scenario_cfg or {}).get("z_length", 2.0) or 2.0)
                boxes = occupancy_boxes(
                    self.map_builder.occupied,
                    self.map_builder.origin,
                    float(self.map_builder.resolution),
                    wall_height=wall_h,
                ) or default_room_boxes()
                self.scenario_points = np.asarray(
                    self.map_builder.points, dtype=np.float32
                ).reshape(-1, 3)
            else:
                self.scenario_points = np.zeros((0, 3), dtype=np.float32)
            self.boxes = boxes
            self.world_name = "autosim"
            self._sdf_source = None
            eye_h = float(camera.get("sensor_height", 0.6) or 0.6)
            self._sdf_text = build_sdf(
                boxes,
                timestep=self.timestep,
                robot_radius=float(robot_radius),
                world_name=self.world_name,
                robot_model=self.robot_model,
                plugin_prefix=self.flavor.plugin_prefix,
                traffic_xml=traffic_xml,
                enable_gazebo_sensors=self._enable_gz_sensors,
                render_engine=self.render_engine,
                eye_height=eye_h,
                camera_width=int(camera.get("width", 640) or 640),
                camera_height=int(camera.get("height", 480) or 480),
                camera_hfov_deg=float(camera.get("hfov_deg", 90.0) or 90.0),
                lidar_beams=int(lidar_cfg.get("num_beams", 360) or 360),
                lidar_range_max=float(lidar_cfg.get("range_max", 30.0) or 30.0),
                enable_lidar_3d=bool(lidar3d_cfg.get("enabled", False)),
                lidar_3d_h_beams=int(lidar3d_h.get("num_beams", 360) or 360),
                lidar_3d_v_rings=int(lidar3d_v.get("num_rings", 16) or 16),
                lidar_3d_v_min=float(lidar3d_v.get("angle_min", -0.26) or -0.26),
                lidar_3d_v_max=float(lidar3d_v.get("angle_max", 0.26) or 0.26),
                enable_imu=bool(imu_cfg.get("enabled", True)),
                physics_drive=self.physics_drive,
                wheel_separation=self.wheel_separation,
                wheel_radius=self.wheel_radius,
            )

        self.scene_boxes = visual_boxes_from_sdf(
            self._sdf_text, robot_model=self.robot_model
        )
        self.raycaster = BoxRaycaster(self.boxes)
        self.sensors = GzSensorSuite(
            raycaster=self.raycaster,
            transport=self.transport,
            world_name=self.world_name,
            robot_model=self.robot_model,
            camera_cfg=camera,
            sensors_cfg=s_cfg,
            urdf=self.urdf,
            base_link_height=self.base_link_height,
            enable_gazebo_sensors=self._enable_gz_sensors,
            subscribe_odom=self.physics_drive,
        )
        self.ray_sensor = self.sensors.ray_sensor
        self.width = self.sensors.width
        self.height = self.sensors.height

        if self.map_builder is not None and not self._sdf_scene:
            self.x, self.y = self.nearest_free_xy(self.x, self.y)

        self.server = GzServer(
            self.transport,
            self._sdf_text,
            self.world_name,
            gui=self.gui,
            realtime=self.realtime,
            headless_rendering=self._enable_gz_sensors,
            extra_args=self.extra_args,
        )
        if start_server:
            self.server.start()
        self.reset(self.x, self.y, self.yaw)

    @classmethod
    def from_settings(cls, settings: Mapping[str, Any]) -> "GzsimWorld":
        """Build from full config ``{"habitat": {...}}``."""
        habitat = (
            settings.get("habitat")
            if isinstance(settings.get("habitat"), Mapping)
            else settings
        )
        if not isinstance(habitat, Mapping):
            raise ValueError("settings must contain a habitat mapping")
        sensors = habitat.get("sensors") or {}
        camera = sensors.get("camera") or {}
        spawn = habitat.get("spawn") or [0.0, 0.0, 0.0]
        robot = habitat.get("robot") or {}
        radius = float(robot.get("robot_radius", 0.105) or 0.105)
        gz_cfg = habitat.get("gzsim") or {}
        return cls(
            camera=camera,
            map_cfg=habitat.get("map"),
            scenario_cfg=habitat.get("scenario"),
            gzsim_cfg=gz_cfg,
            sensors_cfg=sensors,
            path=str(habitat.get("path") or ""),
            urdf_path=str(robot.get("urdf") or ""),
            robot_radius=radius,
            base_link_height=float(robot.get("base_link_height", 0.0) or 0.0),
            wheel_separation=float(robot.get("wheel_separation", 0.16) or 0.16),
            wheel_radius=float(robot.get("wheel_radius", 0.033) or 0.033),
            block_motion=bool(gz_cfg.get("block_motion", False)),
            control_hz=float(robot.get("control_hz", 50.0) or 50.0),
            x=float(spawn[0]),
            y=float(spawn[1]),
            yaw=float(spawn[2]),
        )

    # ------------------------------------------------------------------
    # Lifecycle, Pose & Map Helpers
    # ------------------------------------------------------------------

    def reset(self, x: float, y: float, yaw: float) -> None:
        self._last_synced_pose = None
        self._last_traffic_poses.clear()
        self.set_pose(x, y, yaw, force=True)

    def nearest_free_xy(self, x: float, y: float) -> Tuple[float, float]:
        if not self._grid_occupied(float(x), float(y)):
            return float(x), float(y)
        built = self.map_builder
        if built is None or built.grid is None:
            return float(x), float(y)
        cells, resolution, ox, oy, _, _ = built.grid
        free_rows, free_cols = np.where(np.asarray(cells) < 50)
        if free_rows.size == 0:
            return float(x), float(y)
        cxs = float(ox) + (free_cols.astype(np.float64) + 0.5) * float(resolution)
        cys = float(oy) + (free_rows.astype(np.float64) + 0.5) * float(resolution)
        idx = int(np.argmin((cxs - float(x)) ** 2 + (cys - float(y)) ** 2))
        return float(cxs[idx]), float(cys[idx])

    def ensure_lidar_spawn(self) -> bool:
        nx, ny = self.nearest_free_xy(self.x, self.y)
        if abs(nx - self.x) < 1e-9 and abs(ny - self.y) < 1e-9:
            return False
        self.reset(nx, ny, self.yaw)
        return True

    def _grid_occupied(self, x: float, y: float) -> bool:
        built = self.map_builder
        if built is None or built.grid is None:
            return False
        cells, resolution, ox, oy, width, height = built.grid
        col = int(math.floor((float(x) - float(ox)) / float(resolution)))
        row = int(math.floor((float(y) - float(oy)) / float(resolution)))
        if row < 0 or col < 0 or row >= int(height) or col >= int(width):
            return True
        return int(cells[row, col]) >= 50

    def _occupied_hit(self, x: float, y: float, radius: float | None = None) -> bool:
        built = self.map_builder
        if built is None or built.grid is None:
            return False
        cells, resolution, ox, oy, width, height = built.grid
        reach = max(float(self.robot_radius if radius is None else radius), 0.0)
        col0 = int(math.floor((x - reach - ox) / resolution))
        col1 = int(math.floor((x + reach - ox) / resolution))
        row0 = int(math.floor((y - reach - oy) / resolution))
        row1 = int(math.floor((y + reach - oy) / resolution))
        r2 = reach * reach
        for row in range(row0, row1 + 1):
            if row < 0 or row >= height:
                continue
            y0, y1 = oy + row * resolution, oy + (row + 1) * resolution
            for col in range(col0, col1 + 1):
                if col < 0 or col >= width or int(cells[row, col]) < 50:
                    continue
                x0, x1 = ox + col * resolution, ox + (col + 1) * resolution
                qx = min(max(x, x0), x1)
                qy = min(max(y, y0), y1)
                if (qx - x) ** 2 + (qy - y) ** 2 <= r2:
                    return True
        return False

    def set_pose(self, x: float, y: float, yaw: float, *, force: bool = False) -> None:
        if not force and self.block_motion and self._occupied_hit(float(x), float(y)):
            return
        self.x = float(x)
        self.y = float(y)
        self.yaw = float(yaw)
        self._sync_robot(force=force)

    def pose(self) -> Tuple[float, float, float]:
        return self.x, self.y, self.yaw

    def _sync_robot(self, *, force: bool = False) -> None:
        cur = (self.x, self.y, self.yaw)
        if not force and self._last_synced_pose is not None:
            px, py, pyaw = self._last_synced_pose
            if abs(cur[0] - px) < 1e-5 and abs(cur[1] - py) < 1e-5 and abs(cur[2] - pyaw) < 1e-5:
                return
        self.transport.set_pose(
            self.world_name, self.robot_model, self.x, self.y, 0.08, self.yaw
        )
        self._last_synced_pose = cur

    def _sync_traffic(self) -> None:
        if not self.sync_traffic or self.traffic is None:
            return
        n_obs, n_ped = self._traffic_slots
        if n_obs == 0 and n_ped == 0:
            return
        bodies = getattr(self.traffic, "bodies", None)
        if not bodies:
            return
        obs_idx = ped_idx = 0
        for body in bodies:
            kind = str(getattr(body, "kind", "obstacle") or "obstacle").lower()
            bx = float(getattr(body, "x", 0.0))
            by = float(getattr(body, "y", 0.0))
            bh = float(getattr(body, "height", 1.0))
            byaw = float(getattr(body, "yaw", 0.0))
            if kind == "pedestrian" and ped_idx < n_ped:
                name = f"dyn_ped_{ped_idx}"
                ped_idx += 1
            elif obs_idx < n_obs:
                name = f"dyn_obs_{obs_idx}"
                obs_idx += 1
            else:
                continue
            prev = self._last_traffic_poses.get(name)
            if prev is not None and (
                abs(bx - prev[0]) < 1e-4
                and abs(by - prev[1]) < 1e-4
                and abs(byaw - prev[2]) < 1e-4
            ):
                continue
            self.transport.set_pose(self.world_name, name, bx, by, 0.5 * bh, byaw)
            self._last_traffic_poses[name] = (bx, by, byaw)

    def set_cmd_vel(self, linear: float, angular: float) -> None:
        """Forward ``/cmd_vel`` to Gazebo DiffDrive when ``physics_drive`` is active."""
        self._cmd_linear = float(linear)
        self._cmd_angular = float(angular)
        if self.physics_drive:
            self.transport.publish_twist(
                f"/model/{self.robot_model}/cmd_vel",
                self._cmd_linear,
                self._cmd_angular,
            )

    def step(self) -> None:
        if not self.physics_drive:
            self._sync_robot()
        self._sync_traffic()
        if not self.realtime:
            self.transport.step_world(self.world_name, self.steps_per_tick, pause=True)
        if self.physics_drive:
            odom_pose = self.sensors.read_odom_pose()
            if odom_pose is not None:
                self.x, self.y, self.z, self.yaw = odom_pose

    def close(self) -> None:
        try:
            self.transport.close()
        except Exception:
            pass
        self.server.close()

    def occupancy_volume(self) -> tuple[np.ndarray, np.ndarray, float] | None:
        built = self.map_builder
        if built is None or built.occupied is None:
            return None
        return built.occupied, built.origin, float(built.resolution)

    def world_cloud(
        self,
        planar_x: float,
        planar_y: float,
        eye_y: float,
        h_angles: np.ndarray,
        v_angles: np.ndarray,
        range_max: float,
    ) -> np.ndarray:
        del planar_x, planar_y, eye_y, h_angles, v_angles, range_max
        if self.scenario_points.size:
            return np.asarray(self.scenario_points, dtype=np.float32).reshape(-1, 3)
        return np.zeros((0, 3), dtype=np.float32)

    # ------------------------------------------------------------------
    # Full Sensor Delegation -> GzSensorSuite
    # ------------------------------------------------------------------

    def eye_height(self) -> float:
        return self.sensors.eye_height()

    def lidar_mount(self) -> tuple[float, float, float]:
        return self.sensors.lidar_mount()

    def linspace_angles(self, angle_min: float, angle_max: float, count: int) -> np.ndarray:
        return self.sensors.linspace_angles(angle_min, angle_max, count)

    def _ray(self, origin: np.ndarray, direction: np.ndarray) -> float:
        return self.raycaster.cast_single(origin, direction)

    def laser_ranges(
        self, angle_min: float, angle_max: float, num_beams: int, range_max: float
    ) -> np.ndarray:
        return self.sensors.laser_ranges(
            self.pose(),
            angle_min,
            angle_max,
            num_beams,
            range_max,
            base_z=self.z,
            traffic=self.traffic,
        )

    def lidar_points(
        self,
        h_min: float,
        h_max: float,
        h_beams: int,
        v_min: float,
        v_max: float,
        v_rings: int,
        range_max: float,
        **kwargs: Any,
    ) -> Tuple[np.ndarray, np.ndarray]:
        del kwargs
        return self.sensors.lidar_points(
            self.pose(),
            h_min,
            h_max,
            h_beams,
            v_min,
            v_max,
            v_rings,
            range_max,
            base_z=self.z,
            traffic=self.traffic,
        )

    def color_depth(self) -> Tuple[np.ndarray, np.ndarray]:
        return self.sensors.color_depth(self.pose(), base_z=self.z, traffic=self.traffic)

    def color_depth_semantic(self) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        return self.sensors.color_depth_semantic(
            self.pose(), base_z=self.z, traffic=self.traffic
        )

    def sample_depth_points(self) -> np.ndarray:
        return self.sensors.sample_depth_points(
            self.pose(), base_z=self.z, traffic=self.traffic
        )

    def render_topdown(self) -> np.ndarray | None:
        return self.sensors.render_topdown(self.pose(), traffic=self.traffic)

    def render_chase(self) -> np.ndarray | None:
        return self.sensors.render_chase(self.pose(), traffic=self.traffic)

    def render_surround(self) -> dict[str, np.ndarray]:
        return self.sensors.render_surround(self.pose(), traffic=self.traffic)

    def stereo_observations(self) -> dict[str, np.ndarray]:
        return self.sensors.stereo_observations(self.pose(), traffic=self.traffic)

    def range_observations(self) -> dict[str, float]:
        return self.sensors.range_observations(self.pose(), traffic=self.traffic)

    def read_imu(self) -> dict[str, tuple[float, ...]] | None:
        return self.sensors.read_imu()

    def joint_states(self) -> dict[str, float]:
        return self.sensors.joint_states()

    def joint_velocities(self) -> dict[str, float]:
        return self.sensors.joint_velocities()

    def set_joint_positions(self, targets: Mapping[str, float]) -> None:
        self.sensors.set_joint_positions(targets)
