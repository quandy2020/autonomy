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

"""MuJoCo WorldBackend: MJCF scene, mj_ray lidar, optional offscreen RGB-D."""

from __future__ import annotations

import math
import os
import tempfile
from pathlib import Path
from typing import Any, Mapping, Optional, Tuple

import numpy as np

from autosim.backends.capabilities import MUJOCO_CAPABILITIES
from autosim.backends.fake.map import Map as FakeMap
from autosim.backends.fake.sensor import Sensor as FakeSensor
from autosim.backends.mujoco.go2 import go2_home, install_go2_plant
from autosim.backends.mujoco.scene import (
    boxes_from_mjcf,
    build_mjcf,
    default_room_boxes,
    inject_traffic_mocap,
    occupancy_boxes,
    occupancy_from_boxes,
    traffic_mocap_xml,
    traffic_slot_counts,
    visual_boxes_from_mjcf,
    xml_scene_path,
)
from autosim.bridge.chase import chase_spec
from autosim.bridge.topdown import topdown_spec
from autosim.robot.urdf import UrdfModel
from autosim.scene.gen.volume import Volume


def _import_mujoco() -> Any:
    try:
        import mujoco
    except ImportError as exc:
        raise ImportError(
            "MuJoCo backend requires the 'mujoco' package. "
            "Install with: pip install 'autosim[mujoco]'"
        ) from exc
    return mujoco


def _bind_box_map(
    map_cfg: Mapping[str, Any] | None,
    boxes: list[tuple[float, float, float, float, float, float]],
    *,
    z_length: float = 3.0,
) -> FakeMap | None:
    """Fill a FakeMap from MJCF wall boxes so ``/map`` matches the loaded scene."""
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


class MujocoWorld:
    """WorldBackend backed by MuJoCo physics + raycast / Renderer sensors."""

    capabilities = MUJOCO_CAPABILITIES

    def __init__(
        self,
        *,
        camera: Mapping[str, Any],
        map_cfg: Mapping[str, Any] | None,
        scenario_cfg: Mapping[str, Any] | None,
        mujoco_cfg: Mapping[str, Any] | None = None,
        sensors_cfg: Mapping[str, Any] | None = None,
        gait_cfg: Mapping[str, Any] | None = None,
        path: str = "",
        urdf_path: str = "",
        root_height: float = 0.32,
        robot_radius: float = 0.105,
        block_motion: bool = False,
        control_hz: float = 50.0,
        use_vmc: bool = True,
        x: float = 0.0,
        y: float = 0.0,
        yaw: float = 0.0,
    ) -> None:
        self.mujoco = _import_mujoco()
        os.environ.setdefault("MUJOCO_GL", "egl")
        self._qpos_adr: dict[str, int] = {}
        self._qvel_adr: dict[str, int] = {}
        self._shadow_qpos: dict[str, float] = {}
        self._shadow_qvel: dict[str, float] = {}
        self._gait_cfg = dict(gait_cfg or {})
        self._gait: Any = None
        self.root_height = float(root_height)
        self.dynamic_base = False
        self._free_qpos = -1
        self._act_adr: dict[str, int] = {}
        self._cmd_lin = 0.0
        self._cmd_ang = 0.0
        self._use_vmc = bool(use_vmc)
        self._policy_pd = False
        self._joint_ref: dict[str, float] = {}
        self.robot_radius = float(robot_radius)
        self.x = float(x)
        self.y = float(y)
        self.z = 0.0
        self.yaw = float(yaw)
        self._terrain: list[tuple[np.ndarray, np.ndarray]] = []
        self._foot_body: list[int] = []
        self.scene_boxes: list[
            tuple[str, float, float, float, float, float, float, tuple[float, float, float]]
        ] = []
        self.traffic: Any = None
        self.block_motion = bool(block_motion)
        self.sensors_cfg = dict(sensors_cfg or {})
        try:
            self.urdf = UrdfModel.load(str(urdf_path or ""))
        except (FileNotFoundError, ValueError):
            self.urdf = None
        self.ray_sensor = FakeSensor(camera)
        self.width = int(self.ray_sensor.width)
        self.height = int(self.ray_sensor.height)
        self.map_builder: Optional[FakeMap] = None
        scenario_on = bool(scenario_cfg and scenario_cfg.get("enabled", False))
        n_obs, n_ped, obs_r, obs_h, ped_r, ped_h = traffic_slot_counts(scenario_cfg)
        self._traffic_slots = (n_obs, n_ped)
        traffic_xml = traffic_mocap_xml(n_obs, n_ped, obs_r, obs_h, ped_r, ped_h)

        mj_cfg = dict(mujoco_cfg or {})
        timestep = float(mj_cfg.get("timestep", 0.002))
        hz = max(1.0, float(control_hz or 50.0))
        self.timestep = max(1e-4, timestep)
        self.steps_per_tick = max(1, int(round((1.0 / hz) / self.timestep)))
        xml_path = xml_scene_path(path)
        xml = None
        self._xml_scene = xml_path is not None
        self._tmpdir: tempfile.TemporaryDirectory[str] | None = None
        xml_load_path = xml_path
        if xml_path is not None:
            xml_text = inject_traffic_mocap(
                xml_path.read_text(encoding="utf-8"), traffic_xml
            )
            if "unitree_go2" in str(urdf_path):
                xml_text = install_go2_plant(
                    xml_text, root_height=float(root_height)
                )
            xml = xml_text
            if xml_text != xml_path.read_text(encoding="utf-8") or "name=\"root\"" in xml_text:
                self._tmpdir = tempfile.TemporaryDirectory(prefix="autosim_mujoco_")
                xml_load_path = Path(self._tmpdir.name) / xml_path.name
                xml_load_path.write_text(xml_text, encoding="utf-8")
            boxes = boxes_from_mjcf(xml_text)
            z_length = 3.0
            if scenario_cfg:
                z_length = float(scenario_cfg.get("z_length", 3.0) or 3.0)
            self.map_builder = _bind_box_map(map_cfg, boxes, z_length=z_length)
            self.scenario_points = (
                np.asarray(self.map_builder.points, dtype=np.float32).reshape(-1, 3)
                if self.map_builder is not None
                else np.zeros((0, 3), dtype=np.float32)
            )
        else:
            if map_cfg and map_cfg.get("enabled", False) and scenario_on:
                self.map_builder = FakeMap(map_cfg).build(scenario_cfg)
            boxes = default_room_boxes()
            if self.map_builder is not None and self.map_builder.occupied is not None:
                wall_h = 2.0
                if scenario_cfg:
                    wall_h = float(scenario_cfg.get("z_length", 2.0) or 2.0)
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
            xml = build_mjcf(
                boxes,
                timestep=timestep,
                camera_fovy=float(self.ray_sensor.vfov_deg),
                camera_z=float(self.ray_sensor.sensor_height),
                robot_radius=float(robot_radius),
                traffic_xml=traffic_xml,
            )

        if xml:
            self.scene_boxes = visual_boxes_from_mjcf(xml)

        # YAML spawn is often copied from fake.yaml and can sit inside a post.
        # mj_ray from inside a solid returns misses; snap to the nearest free cell.
        # Authored MJCF (stairs hall) keeps YAML spawn — occupancy is empty/open.
        if self.map_builder is not None and boxes and not self._xml_scene:
            self.x, self.y = self.nearest_free_xy(self.x, self.y)

        if xml_load_path is not None:
            self.model = self.mujoco.MjModel.from_xml_path(str(xml_load_path))
        else:
            self.model = self.mujoco.MjModel.from_xml_string(xml)
        self.data = self.mujoco.MjData(self.model)
        self.robot_body = int(
            self.mujoco.mj_name2id(self.model, self.mujoco.mjtObj.mjOBJ_BODY, "robot")
        )
        if self.robot_body < 0:
            self.robot_body = int(
                self.mujoco.mj_name2id(self.model, self.mujoco.mjtObj.mjOBJ_BODY, "base")
            )
        self.mocap_id = -1
        if self.robot_body >= 0:
            self.mocap_id = int(self.model.body_mocapid[self.robot_body])
        self.camera_id = int(
            self.mujoco.mj_name2id(
                self.model, self.mujoco.mjtObj.mjOBJ_CAMERA, "onboard"
            )
        )
        self._traffic_mocap = self._index_traffic_mocap()
        self._object_mocap, self._object_pose = self._index_object_mocap()
        self.renderer = None
        self.renderer_ok = False
        self._aux_renderers: dict[tuple[int, int], Any] = {}
        self._geomid = np.zeros(1, dtype=np.int32)
        self.mujoco.mj_forward(self.model, self.data)
        self._index_hinge_joints()
        self._index_shadow_joints()
        self._index_actuators()
        self._index_free_base()
        self._index_terrain()
        self._index_feet()
        if self.dynamic_base:
            self._joint_ref = go2_home()
            self._write_ctrl(self._joint_ref)
        # Spawn must apply even when block_motion is on and the YAML cell is occupied.
        self.reset(self.x, self.y, self.yaw)
        sensors = self.sensors_cfg
        need_gl = any(
            bool((sensors.get(name) or {}).get("enabled", False))
            for name in ("camera", "chase", "topdown")
        )
        if need_gl:
            self._try_renderer()

    @classmethod
    def from_settings(cls, settings: Mapping[str, Any]) -> "MujocoWorld":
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
        mj_cfg = habitat.get("mujoco") or {}
        # Robot profiles default block_motion=true; scenario spawn cells are often
        # occupied on the coarse grid, which would freeze the plant. Honor only
        # habitat.mujoco.block_motion (default off).
        return cls(
            camera=camera,
            map_cfg=habitat.get("map"),
            scenario_cfg=habitat.get("scenario"),
            mujoco_cfg=mj_cfg,
            sensors_cfg=sensors,
            gait_cfg=robot.get("gait") or {},
            path=str(habitat.get("path") or ""),
            urdf_path=str(robot.get("urdf") or ""),
            root_height=float(robot.get("root_height", 0.32) or 0.32),
            robot_radius=radius,
            block_motion=bool(mj_cfg.get("block_motion", False)),
            control_hz=float(robot.get("control_hz", 50.0) or 50.0),
            use_vmc=bool(robot.get("vmc", True)),
            x=float(spawn[0]),
            y=float(spawn[1]),
            yaw=float(spawn[2]),
        )

    def _index_traffic_mocap(self) -> list[tuple[str, int]]:
        slots: list[tuple[str, int]] = []
        n_obs, n_ped = self._traffic_slots
        for prefix, count in (("dyn_obs", n_obs), ("dyn_ped", n_ped)):
            for index in range(count):
                name = f"{prefix}_{index}"
                body = int(
                    self.mujoco.mj_name2id(
                        self.model, self.mujoco.mjtObj.mjOBJ_BODY, name
                    )
                )
                if body < 0:
                    continue
                mocap = int(self.model.body_mocapid[body])
                if mocap >= 0:
                    slots.append((name, mocap))
        return slots

    def _index_object_mocap(
        self,
    ) -> tuple[list[tuple[str, int]], dict[str, tuple[float, float, float]]]:
        slots: list[tuple[str, int]] = []
        poses: dict[str, tuple[float, float, float]] = {}
        nbody = int(self.model.nbody)
        for body in range(nbody):
            name = self.mujoco.mj_id2name(
                self.model, self.mujoco.mjtObj.mjOBJ_BODY, body
            )
            if not name or not str(name).startswith("obj_"):
                continue
            mocap = int(self.model.body_mocapid[body])
            if mocap < 0:
                continue
            slots.append((str(name), mocap))
            xyz = self.data.mocap_pos[mocap]
            poses[str(name)] = (float(xyz[0]), float(xyz[1]), float(xyz[2]))
        return slots, poses

    def set_mocap_pose(
        self, name: str, xyz: tuple[float, float, float]
    ) -> None:
        """Set a named mocap object pose in the world frame (panda_link0)."""
        if name not in {item[0] for item in self._object_mocap}:
            raise ValueError(f"unknown mocap object: {name}")
        self._object_pose[name] = (float(xyz[0]), float(xyz[1]), float(xyz[2]))

    def _sync_object_mocap(self) -> None:
        for name, mocap in self._object_mocap:
            xyz = self._object_pose.get(name)
            if xyz is None:
                continue
            self.data.mocap_pos[mocap] = xyz

    def _try_renderer(self) -> None:
        try:
            self.renderer = self.mujoco.Renderer(
                self.model, height=self.height, width=self.width
            )
            self.renderer_ok = True
        except Exception:
            self.renderer = None
            self.renderer_ok = False

    def _offscreen_limits(self) -> tuple[int, int]:
        vis = self.model.vis.global_
        return max(1, int(vis.offwidth)), max(1, int(vis.offheight))

    def _renderer_for(self, width: int, height: int) -> Any:
        off_w, off_h = self._offscreen_limits()
        width = max(1, min(int(width), off_w))
        height = max(1, min(int(height), off_h))
        if (
            self.renderer_ok
            and self.renderer is not None
            and width == self.width
            and height == self.height
        ):
            return self.renderer
        key = (width, height)
        cached = self._aux_renderers.get(key)
        if cached is not None:
            return cached
        renderer = self.mujoco.Renderer(self.model, height=height, width=width)
        self._aux_renderers[key] = renderer
        return renderer

    def reset(self, x: float, y: float, yaw: float) -> None:
        self.set_pose(x, y, yaw, force=True)

    def nearest_free_xy(self, x: float, y: float) -> Tuple[float, float]:
        """Return ``(x, y)`` if the planar cell is free, else the nearest free center."""
        if not self._grid_occupied(float(x), float(y)):
            return float(x), float(y)
        built = self.map_builder
        if built is None or built.grid is None:
            return float(x), float(y)
        cells, resolution, ox, oy, width, height = built.grid
        best: Tuple[float, float] | None = None
        best_d = None
        for row in range(int(height)):
            for col in range(int(width)):
                if int(cells[row, col]) >= 50:
                    continue
                cx = float(ox) + (col + 0.5) * float(resolution)
                cy = float(oy) + (row + 0.5) * float(resolution)
                dist = (cx - float(x)) ** 2 + (cy - float(y)) ** 2
                if best_d is None or dist < best_d:
                    best_d = dist
                    best = (cx, cy)
        if best is None:
            return float(x), float(y)
        return best

    def ensure_lidar_spawn(self) -> bool:
        """Relocate when Runner resets onto an occupied YAML spawn cell."""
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

    def _occupied_hit(self, x: float, y: float, radius: float = 0.12) -> bool:
        built = self.map_builder
        if built is None or built.grid is None:
            return False
        cells, resolution, ox, oy, width, height = built.grid
        reach = max(float(radius), 0.0)
        col0 = int(math.floor((x - reach - ox) / resolution))
        col1 = int(math.floor((x + reach - ox) / resolution))
        row0 = int(math.floor((y - reach - oy) / resolution))
        row1 = int(math.floor((y + reach - oy) / resolution))
        r2 = reach * reach
        for row in range(row0, row1 + 1):
            if row < 0 or row >= height:
                continue
            y0 = oy + row * resolution
            y1 = y0 + resolution
            for col in range(col0, col1 + 1):
                if col < 0 or col >= width:
                    continue
                if int(cells[row, col]) < 50:
                    continue
                x0 = ox + col * resolution
                x1 = x0 + resolution
                qx = min(max(x, x0), x1)
                qy = min(max(y, y0), y1)
                if (qx - x) ** 2 + (qy - y) ** 2 <= r2:
                    return True
        return False

    def _dynamic_hit(self, x: float, y: float) -> bool:
        """True when (x, y) overlaps a moving cylinder (no mesh clipping)."""
        traffic = self.traffic
        obstacle = getattr(traffic, "obstacle", None) if traffic is not None else None
        if obstacle is None:
            return False
        positions = getattr(obstacle, "position", None)
        if positions is None:
            return False
        settings = getattr(obstacle, "settings", {}) or {}
        radius = float(settings.get("radius", 0.16) or 0.16) + max(
            float(self.robot_radius), 0.18
        )
        r2 = radius * radius
        for xy in np.asarray(positions).reshape(-1, 2):
            dx = float(x) - float(xy[0])
            dy = float(y) - float(xy[1])
            if dx * dx + dy * dy <= r2:
                return True
        return False

    def drive_gait(
        self,
        linear: float,
        angular: float,
        dt: float,
        *,
        manual_joints: object = (),
    ) -> None:
        """Apply policy q* (DreamWaQ++) or a visual IK gait fallback."""
        policy_q: dict[str, float] = {}
        if isinstance(manual_joints, Mapping):
            owned = {str(name) for name in manual_joints}
            for name, value in manual_joints.items():
                try:
                    policy_q[str(name)] = float(value)
                except (TypeError, ValueError):
                    continue
        else:
            owned = {str(name) for name in (manual_joints or ())}
        # Paper: 50 Hz joint targets, PD torque. Never blend IK into q*.
        if self.dynamic_base and len(policy_q) >= 8:
            self._policy_pd = True
            self.set_joint_positions(policy_q)
            return
        self._policy_pd = False
        home = dict(self._joint_ref) if self._joint_ref else dict(self._shadow_qpos)
        if not self._gait_cfg.get("enabled") or not home:
            return
        if self._gait is None:
            from autosim.robot.gait import GaitConfig, KinematicGait
            from autosim.robot.joints import load_joints

            if self.urdf is None:
                return
            try:
                self._gait = KinematicGait(
                    GaitConfig.from_mapping(self._gait_cfg),
                    home,
                    load_joints(self.urdf.path),
                )
            except (OSError, ValueError):
                self._gait_cfg["enabled"] = False
                return
        lin = float(linear)
        ang = float(angular)
        if abs(lin) < 0.04:
            lin = float(self._cmd_lin)
        if abs(ang) < 0.04:
            ang = float(self._cmd_ang)
        targets = self._gait.step(
            lin,
            ang,
            float(dt),
            manual_joints=() if self.dynamic_base else owned,
        )
        if targets:
            if self.dynamic_base:
                from autosim.robot.go2_ik import apply_go2_foot_ik
                from autosim.backends.mujoco.go2 import _HIP

                dh = float(self._stair_ahead(look=0.30))
                on_stairs = abs(dh) > 0.03
                gait_lin = lin
                if on_stairs:
                    gait_lin = math.copysign(min(abs(lin), 0.40), lin)
                ik = dict(targets)
                yaw_c, yaw_s = math.cos(self.yaw), math.sin(self.yaw)
                stand_z_by_leg: dict[str, float] = {}
                for prefix, hx, hy, _ty in _HIP:
                    fx = float(self.x) + yaw_c * float(hx) - yaw_s * float(hy)
                    fy = float(self.y) + yaw_s * float(hx) + yaw_c * float(hy)
                    terr = self.terrain_height(fx, fy)
                    stand_z_by_leg[prefix] = (terr + 0.022) - float(self.z)
                apply_go2_foot_ik(
                    ik,
                    phase=float(self._gait.phase),
                    linear=gait_lin,
                    angular=ang,
                    stand_z=-0.28,
                    stand_z_by_leg=stand_z_by_leg,
                    stride_m=max(
                        0.06,
                        min(0.18 if on_stairs else 0.16, 0.08 + 0.12 * abs(gait_lin)),
                    ),
                    lift_m=0.05
                    + (
                        min(0.12, 0.04 + 0.5 * abs(dh))
                        if abs(dh) > 0.03
                        else 0.0
                    ),
                    hip_roll_rad=float(self._gait.config.hip_roll_rad),
                )
                targets = ik
            self.set_joint_positions(targets)

    def set_pose(
        self, x: float, y: float, yaw: float, *, force: bool = False
    ) -> None:
        if not force and self.block_motion and (
            self._occupied_hit(float(x), float(y))
            or self._dynamic_hit(float(x), float(y))
        ):
            return
        self.x = float(x)
        self.y = float(y)
        self.yaw = float(yaw)
        if self.dynamic_base and self._free_qpos >= 0:
            z = self.terrain_height(self.x, self.y) + float(self.root_height)
            self.z = z
            adr = self._free_qpos
            self.data.qpos[adr : adr + 3] = (self.x, self.y, z)
            half = 0.5 * self.yaw
            self.data.qpos[adr + 3 : adr + 7] = (
                math.cos(half),
                0.0,
                0.0,
                math.sin(half),
            )
            self.data.qvel[:] = 0.0
            if self._joint_ref:
                for name, value in self._joint_ref.items():
                    if name in self._qpos_adr:
                        self.data.qpos[self._qpos_adr[name]] = float(value)
            self.mujoco.mj_forward(self.model, self.data)
            self._sync_traffic()
            self._sync_object_mocap()
            return
        self._sync_robot()

    def pose(self) -> Tuple[float, float, float]:
        if self.dynamic_base:
            self._read_free_pose()
        return self.x, self.y, self.yaw

    def set_cmd_vel(self, linear: float, angular: float) -> None:
        self._cmd_lin = float(linear)
        self._cmd_ang = float(angular)

    def _sync_robot(self) -> None:
        half = 0.5 * self.yaw
        quat = np.array(
            [math.cos(half), 0.0, 0.0, math.sin(half)], dtype=np.float64
        )
        if self.mocap_id >= 0:
            self.z = self.terrain_height(self.x, self.y)
            self.data.mocap_pos[self.mocap_id] = (self.x, self.y, self.z)
            self.data.mocap_quat[self.mocap_id] = quat
        self._sync_traffic()
        self._sync_object_mocap()
        self.mujoco.mj_forward(self.model, self.data)

    def _sync_traffic(self) -> None:
        if not self._traffic_mocap:
            return
        poses: dict[str, tuple[float, float, float]] = {}
        traffic = self.traffic
        n_obs, n_ped = self._traffic_slots
        if traffic is not None:
            obstacle = getattr(traffic, "obstacle", None)
            pedestrian = getattr(traffic, "pedestrian", None)
            if obstacle is not None:
                height = float(getattr(obstacle, "settings", {}).get("height", 1.0) or 1.0)
                for index, (x, y) in enumerate(np.asarray(obstacle.position).reshape(-1, 2)):
                    if index >= n_obs:
                        break
                    poses[f"dyn_obs_{index}"] = (float(x), float(y), 0.5 * height)
            if pedestrian is not None:
                height = float(
                    getattr(pedestrian, "settings", {}).get("height", 1.7) or 1.7
                )
                for index, (x, y) in enumerate(
                    np.asarray(pedestrian.position).reshape(-1, 2)
                ):
                    if index >= n_ped:
                        break
                    poses[f"dyn_ped_{index}"] = (float(x), float(y), 0.5 * height)
        for name, mocap in self._traffic_mocap:
            self.data.mocap_pos[mocap] = poses.get(name, (0.0, 0.0, -10.0))

    def step(self) -> None:
        if self.dynamic_base:
            self._sync_traffic()
            self._sync_object_mocap()
            self._apply_vmc()
            self._write_ctrl(self._joint_ref)
            for _ in range(self.steps_per_tick):
                self.mujoco.mj_step(self.model, self.data)
            self._read_free_pose()
            return
        self._sync_robot()
        # Hinge plants (Panda) stay kinematic: gravity would collapse the arm.
        if self._qpos_adr:
            return
        for _ in range(self.steps_per_tick):
            self.mujoco.mj_step(self.model, self.data)
        self._sync_robot()

    def close(self) -> None:
        renderer = self.renderer
        self.renderer = None
        self.renderer_ok = False
        extras = list(self._aux_renderers.values())
        self._aux_renderers = {}
        for item in [renderer, *extras]:
            if item is None:
                continue
            try:
                item.close()
            except Exception:
                pass
        tmp = getattr(self, "_tmpdir", None)
        if tmp is not None:
            try:
                tmp.cleanup()
            except Exception:
                pass
            self._tmpdir = None

    def eye_height(self) -> float:
        return float(self.ray_sensor.sensor_height)

    def plant_world_frame(self) -> str:
        """Frame for world-XYZ clouds (depth unproject, FoV). Panda world is the arm root."""
        root = getattr(self.urdf, "root", "") if self.urdf is not None else ""
        if root == "panda_link0":
            return "panda_link0"
        return "map"

    def _laser_offset(self) -> tuple[float, float, float]:
        """Lidar mount in the URDF root (base) frame."""
        if self.urdf is not None:
            xyz = self.urdf.laser_xyz()
            if any(abs(float(v)) > 1e-9 for v in xyz):
                return (float(xyz[0]), float(xyz[1]), float(xyz[2]))
        return (0.0, 0.0, float(self.eye_height()))

    def _laser_world_origin(self) -> np.ndarray:
        """World pose of ``laser_link`` so /scan and /points match TF."""
        if self.dynamic_base:
            self._read_free_pose()
        lx, ly, lz = self._laser_offset()
        yaw = float(self.yaw)
        cosine, sine = math.cos(yaw), math.sin(yaw)
        if self.dynamic_base:
            base_z = float(self.z)
        else:
            base_z = float(self.terrain_height(self.x, self.y) + self.root_height)
            if abs(base_z) < 1e-9:
                base_z = 0.0
        return np.array(
            [
                float(self.x) + cosine * lx - sine * ly,
                float(self.y) + sine * lx + cosine * ly,
                base_z + lz,
            ],
            dtype=np.float64,
        )

    def linspace_angles(
        self, angle_min: float, angle_max: float, count: int
    ) -> np.ndarray:
        if count <= 1:
            return np.array([float(angle_min)], dtype=np.float64)
        return np.linspace(
            float(angle_min), float(angle_max), num=int(count), dtype=np.float64
        )

    def occupancy_volume(self) -> tuple[np.ndarray, np.ndarray, float] | None:
        built = self.map_builder
        if built is None or built.occupied is None:
            return None
        return built.occupied, built.origin, float(built.resolution)

    def _ray(self, origin: np.ndarray, direction: np.ndarray) -> float:
        vec = np.asarray(direction, dtype=np.float64).reshape(3)
        norm = float(np.linalg.norm(vec))
        if norm <= 1e-12:
            return float("nan")
        vec = vec / norm
        pnt = np.asarray(origin, dtype=np.float64).reshape(3)
        dist = float(
            self.mujoco.mj_ray(
                self.model,
                self.data,
                pnt,
                vec,
                None,
                1,
                self.robot_body if self.robot_body >= 0 else -1,
                self._geomid,
            )
        )
        if dist < 0.0:
            return float("nan")
        return dist

    def _fuse_traffic(
        self, origin: np.ndarray, dirs: np.ndarray, depths: np.ndarray, rmax: float
    ) -> np.ndarray:
        if self.traffic is None or not hasattr(self.traffic, "nearest_batch"):
            return depths
        dynamic = self.traffic.nearest_batch(origin, dirs, float(rmax))
        better = np.isfinite(dynamic) & (np.isnan(depths) | (dynamic < depths))
        fused = np.array(depths, dtype=np.float64, copy=True)
        fused[better] = dynamic[better]
        return fused

    def laser_ranges(
        self,
        angle_min: float,
        angle_max: float,
        num_beams: int,
        range_max: float,
    ) -> np.ndarray:
        if self.dynamic_base:
            self._read_free_pose()
        else:
            self._sync_robot()
        angles = self.linspace_angles(angle_min, angle_max, num_beams)
        origin = self._laser_world_origin()
        depths = np.full((int(num_beams),), np.nan, dtype=np.float64)
        yaw0 = self.yaw
        rmax = float(range_max)
        for i, angle in enumerate(angles):
            direction = np.array(
                [math.cos(yaw0 + float(angle)), math.sin(yaw0 + float(angle)), 0.0],
                dtype=np.float64,
            )
            hit = self._ray(origin, direction)
            if math.isfinite(hit) and 0.05 < hit <= rmax:
                depths[i] = hit
        dirs = np.stack(
            [
                np.cos(yaw0 + angles),
                np.sin(yaw0 + angles),
                np.zeros_like(angles),
            ],
            axis=1,
        )
        depths = self._fuse_traffic(origin, dirs, depths, rmax)
        return depths.astype(np.float32)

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
        if self.dynamic_base:
            self._read_free_pose()
        else:
            self._sync_robot()
        h = self.linspace_angles(h_min, h_max, h_beams)
        v = self.linspace_angles(v_min, v_max, v_rings)
        yaw0 = self.yaw
        origin = self._laser_world_origin()
        rmax = float(range_max)
        lx, ly, lz = self._laser_offset()
        points: list[tuple[float, float, float]] = []
        rings: list[float] = []
        for ring_id, pitch in enumerate(v):
            cp = math.cos(float(pitch))
            sp = math.sin(float(pitch))
            dirs = np.stack(
                [
                    np.cos(yaw0 + h) * cp,
                    np.sin(yaw0 + h) * cp,
                    np.full(h.shape, sp),
                ],
                axis=1,
            )
            depths = np.full(h.shape, np.nan, dtype=np.float64)
            for i, angle in enumerate(h):
                hit = self._ray(origin, dirs[i])
                if math.isfinite(hit) and 0.0 < hit <= rmax:
                    depths[i] = hit
            depths = self._fuse_traffic(origin, dirs, depths, rmax)
            for i, depth in enumerate(depths):
                if not np.isfinite(depth):
                    continue
                local_yaw = float(h[i])
                # Base frame (laser_link is fixed, rpy=0 on Go2): Autoviz uses
                # the same odom→base TF as the robot mesh, so the cloud sits
                # on the occupancy map instead of at the identity.
                points.append(
                    (
                        lx + float(depth) * math.cos(local_yaw) * cp,
                        ly + float(depth) * math.sin(local_yaw) * cp,
                        lz + float(depth) * sp,
                    )
                )
                rings.append(float(ring_id))
        if not points:
            return np.zeros((0, 3), dtype=np.float32), np.zeros((0,), dtype=np.float32)
        return (
            np.asarray(points, dtype=np.float32),
            np.asarray(rings, dtype=np.float32),
        )

    def _camera_origin(self) -> np.ndarray:
        if self.camera_id >= 0:
            return np.asarray(self.data.cam_xpos[self.camera_id], dtype=np.float64)
        return np.array([self.x, self.y, self.eye_height()], dtype=np.float64)

    def _camera_axes(self) -> np.ndarray:
        """World-from-MuJoCo-camera rotation (columns = camera X/Y/Z)."""
        if self.camera_id >= 0:
            return np.asarray(
                self.data.cam_xmat[self.camera_id], dtype=np.float64
            ).reshape(3, 3)
        cosine = math.cos(self.yaw)
        sine = math.sin(self.yaw)
        return np.array(
            [[cosine, -sine, 0.0], [sine, cosine, 0.0], [0.0, 0.0, 1.0]],
            dtype=np.float64,
        )

    def _optical_world_dirs(self, optical: np.ndarray) -> np.ndarray:
        """OpenCV optical rays → world using the wrist/onboard camera pose."""
        rays = np.asarray(optical, dtype=np.float64)
        if rays.ndim == 1:
            rays = rays.reshape(1, 3)
        # MuJoCo camera looks along −Z, Y up; OpenCV looks +Z, Y down.
        cam = np.stack([rays[:, 0], -rays[:, 1], -rays[:, 2]], axis=1)
        return cam @ self._camera_axes().T

    def _fuse_traffic_depth(self, depth: np.ndarray) -> np.ndarray:
        """Take the nearer of rendered Z-depth and Traffic hits, stored as Z."""
        if self.traffic is None or not hasattr(self.traffic, "nearest_batch"):
            return depth
        fx = float(self.ray_sensor.matrix[0])
        fy = float(self.ray_sensor.matrix[4])
        cx = float(self.ray_sensor.matrix[2])
        cy = float(self.ray_sensor.matrix[5])
        if fx <= 0.0 or fy <= 0.0:
            return depth
        origin = self._camera_origin()
        rmax = float(self.ray_sensor.range_max)
        stride = max(1, int(self.ray_sensor.stride))
        fused = np.array(depth, dtype=np.float32, copy=True)
        us = np.arange(0, self.width, stride, dtype=np.float64) + 0.5
        vs = np.arange(0, self.height, stride, dtype=np.float64) + 0.5
        uu, vv = np.meshgrid(us, vs, indexing="xy")
        optical = np.stack(
            [(uu - cx) / fx, (vv - cy) / fy, np.ones_like(uu)],
            axis=-1,
        ).reshape(-1, 3)
        norms = np.linalg.norm(optical, axis=1, keepdims=True)
        optical = optical / np.maximum(norms, 1e-12)
        dirs = self._optical_world_dirs(optical)
        dynamic = self.traffic.nearest_batch(origin, dirs, rmax)
        z_hit = dynamic * optical[:, 2]
        for index, (u, v) in enumerate(zip(uu.reshape(-1), vv.reshape(-1))):
            hit = float(z_hit[index])
            if not math.isfinite(hit) or hit <= 0.0:
                continue
            row = int(v)
            col = int(u)
            current = fused[row : row + stride, col : col + stride]
            nearer = ~np.isfinite(current) | (hit < current)
            current[nearer] = np.float32(hit)
        return fused

    def color_depth(self) -> Tuple[np.ndarray, np.ndarray]:
        self._sync_robot()
        if self.renderer_ok and self.renderer is not None and self.camera_id >= 0:
            try:
                self.renderer.update_scene(self.data, camera=self.camera_id)
                color = np.asarray(self.renderer.render(), dtype=np.uint8)
                self.renderer.enable_depth_rendering()
                self.renderer.update_scene(self.data, camera=self.camera_id)
                depth = np.asarray(self.renderer.render(), dtype=np.float32)
                self.renderer.disable_depth_rendering()
                rmax = float(self.ray_sensor.range_max)
                rmin = float(self.ray_sensor.range_min)
                invalid = ~np.isfinite(depth) | (depth < rmin) | (depth > rmax)
                depth = np.array(depth, dtype=np.float32, copy=True)
                depth[invalid] = np.nan
                if color.ndim == 3 and color.shape[0] == self.height:
                    return color, self._fuse_traffic_depth(depth)
            except Exception:
                self.renderer_ok = False
        color, depth = self._raycast_color_depth()
        return color, self._fuse_traffic_depth(depth)

    def _raycast_color_depth(self) -> Tuple[np.ndarray, np.ndarray]:
        color = np.zeros((self.height, self.width, 3), dtype=np.uint8)
        color[..., 1] = 96
        color[..., 2] = 140
        fx = float(self.ray_sensor.matrix[0])
        fy = float(self.ray_sensor.matrix[4])
        cx = float(self.ray_sensor.matrix[2])
        cy = float(self.ray_sensor.matrix[5])
        depth = np.full((self.height, self.width), np.nan, dtype=np.float32)
        if fx <= 0.0 or fy <= 0.0:
            return color, depth
        origin = self._camera_origin()
        rmin = float(self.ray_sensor.range_min)
        rmax = float(self.ray_sensor.range_max)
        stride = max(1, int(self.ray_sensor.stride))
        for v in range(0, self.height, stride):
            for u in range(0, self.width, stride):
                optical = np.array(
                    [(u + 0.5 - cx) / fx, (v + 0.5 - cy) / fy, 1.0],
                    dtype=np.float64,
                )
                optical /= max(float(np.linalg.norm(optical)), 1e-12)
                direction = self._optical_world_dirs(optical)[0]
                hit = self._ray(origin, direction)
                if math.isfinite(hit) and rmin < hit < rmax:
                    # ROS / Runner depth is camera Z, not Euclidean range.
                    depth[v : v + stride, u : u + stride] = np.float32(
                        hit * float(optical[2])
                    )
        return color, depth

    def _free_camera_rgb(
        self,
        *,
        width: int,
        height: int,
        lookat: tuple[float, float, float],
        distance: float,
        azimuth: float,
        elevation: float,
    ) -> np.ndarray | None:
        if not self.renderer_ok:
            return None
        try:
            renderer = self._renderer_for(width, height)
            camera = self.mujoco.MjvCamera()
            self.mujoco.mjv_defaultFreeCamera(self.model, camera)
            camera.type = self.mujoco.mjtCamera.mjCAMERA_FREE
            camera.lookat[:] = lookat
            camera.distance = max(0.05, float(distance))
            camera.azimuth = float(azimuth)
            camera.elevation = float(elevation)
            renderer.update_scene(self.data, camera=camera)
            color = np.asarray(renderer.render(), dtype=np.uint8)
            if color.ndim == 3 and color.shape[-1] >= 3 and color.size > 0:
                return np.ascontiguousarray(color[..., :3])
        except Exception:
            if (int(width), int(height)) != (int(self.width), int(self.height)):
                return self._free_camera_rgb(
                    width=int(self.width),
                    height=int(self.height),
                    lookat=lookat,
                    distance=distance,
                    azimuth=azimuth,
                    elevation=elevation,
                )
            return None
        return None

    def _stair_ahead(self, look: float = 0.42) -> float:
        """Tread height delta a look-ahead step in front of the base."""
        yaw = float(self.yaw)
        x2 = float(self.x) + math.cos(yaw) * float(look)
        y2 = float(self.y) + math.sin(yaw) * float(look)
        return float(self.terrain_height(x2, y2) - self.terrain_height(self.x, self.y))

    def render_chase(self) -> np.ndarray | None:
        """Third-person RGB behind the robot."""
        cfg = chase_spec(self.sensors_cfg)
        if cfg is None:
            return None
        if self.dynamic_base:
            self._read_free_pose()
        else:
            self._sync_robot()
        distance_m = float(cfg["distance_m"])
        height_m = float(cfg["height_m"])
        look_z = float(cfg["look_at_height_m"])
        return self._free_camera_rgb(
            width=int(cfg["width"]),
            height=int(cfg["height"]),
            lookat=(self.x, self.y, look_z),
            distance=math.hypot(distance_m, height_m - look_z),
            azimuth=math.degrees(self.yaw),
            elevation=-math.degrees(math.atan2(height_m - look_z, max(distance_m, 1e-3))),
        )

    def render_topdown(self) -> np.ndarray | None:
        """Overhead RGB looking down at the robot / scene."""
        cfg = topdown_spec(self.sensors_cfg)
        if cfg is None:
            return None
        if self.dynamic_base:
            self._read_free_pose()
        else:
            self._sync_robot()
        height_m = float(cfg["height_m"])
        return self._free_camera_rgb(
            width=int(cfg["width"]),
            height=int(cfg["height"]),
            lookat=(self.x, self.y, float(self.z)),
            distance=max(height_m, 1.0),
            azimuth=90.0,
            elevation=-89.0,
        )

    def depth_to_world_points(
        self,
        depth: np.ndarray,
        *,
        stride: int = 1,
        min_depth: float = 0.08,
        max_depth: float = 1.6,
    ) -> np.ndarray:
        """Unproject a depth image into ``panda_link0`` / world using cam_xmat."""
        array = np.asarray(depth, dtype=np.float64)
        if array.ndim != 2:
            return np.zeros((0, 3), dtype=np.float32)
        step = max(1, int(stride))
        fx = float(self.ray_sensor.matrix[0])
        fy = float(self.ray_sensor.matrix[4])
        cx = float(self.ray_sensor.matrix[2])
        cy = float(self.ray_sensor.matrix[5])
        if fx <= 0.0 or fy <= 0.0:
            return np.zeros((0, 3), dtype=np.float32)
        height, width = array.shape[:2]
        us = np.arange(0, width, step, dtype=np.float64) + 0.5
        vs = np.arange(0, height, step, dtype=np.float64) + 0.5
        uu, vv = np.meshgrid(us, vs, indexing="xy")
        sampled = array[vv.astype(int), uu.astype(int)]
        valid = (
            np.isfinite(sampled)
            & (sampled > float(min_depth))
            & (sampled < float(max_depth))
        )
        if not np.any(valid):
            return np.zeros((0, 3), dtype=np.float32)
        z = sampled[valid]
        u = uu[valid]
        v = vv[valid]
        optical = np.stack([(u - cx) * z / fx, (v - cy) * z / fy, z], axis=1)
        origin = self._camera_origin()
        world = origin + self._optical_world_dirs(optical)
        return np.asarray(world, dtype=np.float32)

    def camera_fov_world_edges(
        self,
        hfov_deg: float,
        vfov_deg: float,
        range_min: float,
        range_max: float,
    ) -> np.ndarray:
        """LINE_LIST endpoints of the pinhole FoV in world (Nx3)."""
        near = max(1e-3, float(range_min))
        far = max(near + 1e-3, float(range_max))
        half_h = math.tan(0.5 * math.radians(float(hfov_deg)))
        half_v = math.tan(0.5 * math.radians(float(vfov_deg)))

        def optical_corners(depth: float) -> np.ndarray:
            y = depth * half_v
            x = depth * half_h
            return np.array(
                [
                    [x, y, depth],
                    [-x, y, depth],
                    [-x, -y, depth],
                    [x, -y, depth],
                ],
                dtype=np.float64,
            )

        origin = self._camera_origin()
        near_c = origin + self._optical_world_dirs(optical_corners(near))
        far_c = origin + self._optical_world_dirs(optical_corners(far))
        edges = []
        for ring in (near_c, far_c):
            for i in range(4):
                edges.append(ring[i])
                edges.append(ring[(i + 1) % 4])
        for i in range(4):
            edges.append(near_c[i])
            edges.append(far_c[i])
        return np.asarray(edges, dtype=np.float32)

    def sample_depth_points(self) -> np.ndarray:
        """RGBD FoV cloud in world (``panda_link0``)."""
        color, depth = self.color_depth()
        del color
        return self.depth_to_world_points(
            depth,
            stride=max(1, int(self.ray_sensor.stride)),
            min_depth=float(self.ray_sensor.range_min),
            max_depth=float(self.ray_sensor.range_max),
        )

    def _index_terrain(self) -> None:
        """Collect walkable stair_* box geoms for mocap height."""
        self._terrain = []
        box = int(self.mujoco.mjtGeom.mjGEOM_BOX)
        for index in range(int(self.model.ngeom)):
            if int(self.model.geom_type[index]) != box:
                continue
            name = self.mujoco.mj_id2name(
                self.model, self.mujoco.mjtObj.mjOBJ_GEOM, index
            )
            if not name or not str(name).startswith("stair_"):
                continue
            self._terrain.append(
                (
                    np.array(self.model.geom_pos[index], dtype=np.float64),
                    np.array(self.model.geom_size[index], dtype=np.float64),
                )
            )

    def terrain_height(self, x: float, y: float) -> float:
        """Highest stair/landing top under ``(x, y)``, else 0."""
        height = 0.0
        for pos, size in self._terrain:
            if abs(float(x) - float(pos[0])) > float(size[0]):
                continue
            if abs(float(y) - float(pos[1])) > float(size[1]):
                continue
            height = max(height, float(pos[2] + size[2]))
        return height

    def _index_feet(self) -> None:
        """Cache Go2 foot body ids for support-height queries."""
        self._foot_body = []
        for prefix in ("FL", "FR", "RL", "RR"):
            body = int(
                self.mujoco.mj_name2id(
                    self.model, self.mujoco.mjtObj.mjOBJ_BODY, f"{prefix}_foot"
                )
            )
            if body >= 0:
                self._foot_body.append(body)

    def _support_height(self) -> float:
        """Lowest terrain under the four feet (stance, not torso)."""
        if not self._foot_body:
            return self.terrain_height(self.x, self.y)
        heights = [
            self.terrain_height(
                float(self.data.xpos[body][0]),
                float(self.data.xpos[body][1]),
            )
            for body in self._foot_body
        ]
        return min(heights) if heights else self.terrain_height(self.x, self.y)

    def _index_actuators(self) -> None:
        self._act_adr = {}
        for index in range(int(self.model.nu)):
            name = self.mujoco.mj_id2name(
                self.model, self.mujoco.mjtObj.mjOBJ_ACTUATOR, index
            )
            if name:
                self._act_adr[str(name)] = int(index)

    def _index_free_base(self) -> None:
        free = int(self.mujoco.mjtJoint.mjJNT_FREE)
        for index in range(int(self.model.njnt)):
            if int(self.model.jnt_type[index]) != free:
                continue
            self._free_qpos = int(self.model.jnt_qposadr[index])
            self.dynamic_base = True
            return
        self._free_qpos = -1
        self.dynamic_base = False

    def _write_ctrl(self, positions: Mapping[str, float]) -> None:
        for name, value in positions.items():
            adr = self._act_adr.get(name)
            if adr is None:
                continue
            self.data.ctrl[adr] = float(value)

    def _read_free_pose(self) -> None:
        if self._free_qpos < 0:
            return
        adr = self._free_qpos
        self.x = float(self.data.qpos[adr])
        self.y = float(self.data.qpos[adr + 1])
        self.z = float(self.data.qpos[adr + 2])
        w, x, y, z = (float(self.data.qpos[adr + i]) for i in range(3, 7))
        self.yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))

    def read_imu(self) -> dict[str, tuple[float, ...]] | None:
        """Base IMU for PolicyController: full SO(3) + body gyro (not yaw-only)."""
        if self._free_qpos < 0:
            return None
        adr = self._free_qpos
        qw, qx, qy, qz = (float(self.data.qpos[adr + i]) for i in range(3, 7))
        wx, wy, wz = (float(self.data.qvel[i]) for i in range(3, 6))
        # Specific force in body: gravity rotated by the same quat as training obs.
        gx = 2.0 * (qx * qz - qw * qy)
        gy = 2.0 * (qy * qz + qw * qx)
        gz = -(1.0 - 2.0 * (qx * qx + qy * qy))
        g = 9.81
        return {
            "orientation": (qx, qy, qz, qw),
            "ang_vel": (wx, wy, wz),
            "lin_acc": (gx * g, gy * g, gz * g),
            "lin_vel": (
                float(self.data.qvel[0]),
                float(self.data.qvel[1]),
                float(self.data.qvel[2]),
            ),
        }

    def _apply_vmc(self) -> None:
        """Torso wrench: track cmd_vel, hold height, level roll/pitch."""
        if self.robot_body < 0 or self._free_qpos < 0:
            return
        if not self._use_vmc or self._policy_pd:
            self.data.xfrc_applied[self.robot_body] = 0.0
            return
        vx, vy, vz = (float(self.data.qvel[i]) for i in range(3))
        wx, wy, wz = (float(self.data.qvel[i]) for i in range(3, 6))
        yaw = self.yaw
        c, s = math.cos(yaw), math.sin(yaw)
        v_fwd = c * vx + s * vy
        v_lat = -s * vx + c * vy
        cmd = float(self._cmd_lin)
        wcmd = float(self._cmd_ang)
        nx = self.x + c * 0.12
        ny = self.y + s * 0.12
        if self.block_motion and self._dynamic_hit(nx, ny):
            cmd = min(cmd, 0.0) if cmd > 0 else cmd
            if self._dynamic_hit(self.x, self.y):
                cmd = 0.0
                wcmd = 0.0
        dh = float(self._stair_ahead(look=0.42))
        support = float(self._support_height())
        spread = abs(float(self.terrain_height(self.x, self.y)) - support)
        on_stairs = abs(dh) > 0.03 or spread > 0.04
        if on_stairs:
            cmd = math.copysign(min(abs(cmd), 0.45), cmd)
        # Height from the lowest foot, not the tread under the torso — otherwise
        # the body is yanked onto the next step and the feet leave the ground.
        z_des = support + float(self.root_height)
        fx_b = 18.0 * cmd + 90.0 * (cmd - v_fwd) - 8.0 * v_fwd
        fx_b = max(-160.0, min(160.0, fx_b))
        fy_b = -50.0 * v_lat - 70.0 * float(self.y)
        fz = 280.0 * (z_des - self.z) - 55.0 * vz
        # Stay below mg (~160 N) so the body cannot hover without foot contact.
        fz = max(-120.0, min(110.0, fz))
        fx = c * fx_b - s * fy_b
        fy = s * fx_b + c * fy_b
        adr = self._free_qpos
        qw, qx, qy, qz = (float(self.data.qpos[adr + i]) for i in range(3, 7))
        roll = math.atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
        pitch = math.asin(max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx))))
        tx = -40.0 * roll - 4.0 * wx
        pitch_k = 14.0 if on_stairs else 40.0
        ty = -pitch_k * pitch - 4.0 * wy
        tz = 25.0 * (wcmd - wz) - 20.0 * yaw
        self.data.xfrc_applied[self.robot_body] = (fx, fy, fz, tx, ty, tz)

    def _index_hinge_joints(self) -> None:
        """Map hinge/slide joint names to qpos / qvel addresses."""
        self._qpos_adr: dict[str, int] = {}
        self._qvel_adr: dict[str, int] = {}
        hinge = int(self.mujoco.mjtJoint.mjJNT_HINGE)
        slide = int(self.mujoco.mjtJoint.mjJNT_SLIDE)
        for index in range(int(self.model.njnt)):
            jtype = int(self.model.jnt_type[index])
            if jtype not in (hinge, slide):
                continue
            name = self.mujoco.mj_id2name(
                self.model, self.mujoco.mjtObj.mjOBJ_JOINT, index
            )
            if not name:
                continue
            self._qpos_adr[str(name)] = int(self.model.jnt_qposadr[index])
            self._qvel_adr[str(name)] = int(self.model.jnt_dofadr[index])

    def _index_shadow_joints(self) -> None:
        """Publish URDF hinge overlay when the MJCF plant is mocap-only."""
        if self._qpos_adr or self.urdf is None:
            return
        from autosim.robot.joints import load_joints

        try:
            defs = load_joints(self.urdf.path)
        except (OSError, ValueError):
            return
        for name, joint in defs.items():
            self._shadow_qpos[str(name)] = float(joint.home())
            self._shadow_qvel[str(name)] = 0.0

    def joint_states(self) -> dict[str, float]:
        """Return hinge/slide positions keyed by joint name."""
        if self._qpos_adr:
            return {
                name: float(self.data.qpos[adr])
                for name, adr in self._qpos_adr.items()
            }
        return dict(self._shadow_qpos)

    def joint_velocities(self) -> dict[str, float]:
        """Return hinge/slide velocities keyed by joint name."""
        if self._qvel_adr:
            return {
                name: float(self.data.qvel[adr])
                for name, adr in self._qvel_adr.items()
            }
        return dict(self._shadow_qvel)

    def set_joint_positions(self, positions: Mapping[str, float]) -> None:
        """Kinematically set named hinge/slide joints and ``mj_forward``."""
        if not positions:
            return
        plant = self._qpos_adr or self._shadow_qpos
        unknown = [name for name in positions if name not in plant]
        if unknown:
            raise ValueError(f"unknown MuJoCo joints: {unknown}")
        if (
            "panda_finger_joint1" in positions
            and "panda_finger_joint2" not in positions
            and "panda_finger_joint2" in plant
        ):
            positions = dict(positions)
            positions["panda_finger_joint2"] = float(positions["panda_finger_joint1"])
        for name, value in positions.items():
            number = float(value)
            if not math.isfinite(number):
                raise ValueError(f"joint {name} position must be finite")
            self._joint_ref[name] = number
            if self.dynamic_base and name in self._act_adr:
                self.data.ctrl[self._act_adr[name]] = number
                continue
            if name in self._qpos_adr:
                self.data.qpos[self._qpos_adr[name]] = number
                vel_adr = self._qvel_adr.get(name)
                if vel_adr is not None:
                    self.data.qvel[vel_adr] = 0.0
            else:
                self._shadow_qpos[name] = number
                self._shadow_qvel[name] = 0.0
        if self._qpos_adr and not self.dynamic_base:
            self.mujoco.mj_forward(self.model, self.data)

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
