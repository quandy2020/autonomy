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

"""Gazebo Sim WorldBackend: SDF world server, kinematic pose, box raycast."""

from __future__ import annotations

import math
import os
import shutil
import subprocess
import tempfile
import time
from pathlib import Path
from typing import Any, Mapping, Optional, Tuple

import numpy as np

from autosim.backends.capabilities import GZSIM_CAPABILITIES
from autosim.backends.fake.map import Map as FakeMap
from autosim.backends.fake.sensor import Sensor as FakeSensor
from autosim.backends.gzsim.scene import (
    boxes_from_sdf,
    build_sdf,
    default_room_boxes,
    occupancy_boxes,
    sdf_scene_path,
    world_name_from_sdf,
)
from autosim.robot.urdf import UrdfModel


def _ign_bin() -> str:
    for name in ("ign", "gz"):
        path = shutil.which(name)
        if path:
            return path
    raise ImportError(
        "gzsim backend requires Gazebo Sim (`ign gazebo` / Fortress). "
        "Install ignition-fortress and ensure `ign` is on PATH."
    )


def _ray_aabb(
    origin: np.ndarray,
    direction: np.ndarray,
    box: tuple[float, float, float, float, float, float],
) -> float:
    """Nearest positive hit distance against an axis-aligned box, else nan."""
    cx, cy, cz, sx, sy, sz = box
    bmin = np.array([cx - sx, cy - sy, cz - sz], dtype=np.float64)
    bmax = np.array([cx + sx, cy + sy, cz + sz], dtype=np.float64)
    tmin = 0.0
    tmax = float("inf")
    for i in range(3):
        d = float(direction[i])
        o = float(origin[i])
        if abs(d) < 1e-12:
            if o < bmin[i] or o > bmax[i]:
                return float("nan")
            continue
        inv = 1.0 / d
        t1 = (bmin[i] - o) * inv
        t2 = (bmax[i] - o) * inv
        lo, hi = (t1, t2) if t1 <= t2 else (t2, t1)
        tmin = max(tmin, lo)
        tmax = min(tmax, hi)
        if tmin > tmax:
            return float("nan")
    if tmax < 0.0:
        return float("nan")
    hit = tmin if tmin > 1e-6 else tmax
    if hit <= 1e-6:
        return float("nan")
    return float(hit)


class GzsimWorld:
    """WorldBackend backed by a headless ``ign gazebo`` server."""

    capabilities = GZSIM_CAPABILITIES

    def __init__(
        self,
        *,
        camera: Mapping[str, Any],
        map_cfg: Mapping[str, Any] | None,
        scenario_cfg: Mapping[str, Any] | None,
        gzsim_cfg: Mapping[str, Any] | None = None,
        path: str = "",
        urdf_path: str = "",
        robot_radius: float = 0.105,
        block_motion: bool = False,
        control_hz: float = 50.0,
        x: float = 0.0,
        y: float = 0.0,
        yaw: float = 0.0,
    ) -> None:
        self.ign = _ign_bin()
        self.x = float(x)
        self.y = float(y)
        self.yaw = float(yaw)
        self.traffic: Any = None
        self.block_motion = bool(block_motion)
        try:
            self.urdf = UrdfModel.load(str(urdf_path or ""))
        except (FileNotFoundError, ValueError):
            self.urdf = None
        self.ray_sensor = FakeSensor(camera)
        self.width = int(self.ray_sensor.width)
        self.height = int(self.ray_sensor.height)
        self.map_builder: Optional[FakeMap] = None
        scenario_on = bool(scenario_cfg and scenario_cfg.get("enabled", False))
        if map_cfg and map_cfg.get("enabled", False) and scenario_on:
            self.map_builder = FakeMap(map_cfg).build(scenario_cfg)

        gz_cfg = dict(gzsim_cfg or {})
        self.timestep = float(gz_cfg.get("timestep", 0.004))
        hz = max(1.0, float(control_hz or 50.0))
        self.steps_per_tick = max(1, int(round((1.0 / hz) / self.timestep)))
        sdf_path = sdf_scene_path(path)
        self.boxes: list[tuple[float, float, float, float, float, float]]
        if sdf_path is not None:
            sdf_text = sdf_path.read_text(encoding="utf-8")
            self.world_name = world_name_from_sdf(sdf_text)
            self.boxes = boxes_from_sdf(sdf_text) or default_room_boxes()
            self.scenario_points = np.zeros((0, 3), dtype=np.float32)
            self._sdf_source = sdf_path
            self._sdf_text = sdf_text
        else:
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
            self.boxes = boxes
            self.world_name = "autosim"
            self._sdf_source = None
            self._sdf_text = build_sdf(
                boxes,
                timestep=self.timestep,
                robot_radius=float(robot_radius),
                world_name=self.world_name,
            )

        if self.map_builder is not None:
            self.x, self.y = self.nearest_free_xy(self.x, self.y)

        self._tmpdir = tempfile.TemporaryDirectory(prefix="autosim_gzsim_")
        self._sdf_file = Path(self._tmpdir.name) / "world.sdf"
        self._sdf_file.write_text(self._sdf_text, encoding="utf-8")
        self._log = Path(self._tmpdir.name) / "server.log"
        self.partition = f"autosim_gz_{os.getpid()}_{id(self) & 0xFFFF:x}"
        self.proc: subprocess.Popen[str] | None = None
        self._start_server()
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
            path=str(habitat.get("path") or ""),
            urdf_path=str(robot.get("urdf") or ""),
            robot_radius=radius,
            block_motion=bool(gz_cfg.get("block_motion", False)),
            control_hz=float(robot.get("control_hz", 50.0) or 50.0),
            x=float(spawn[0]),
            y=float(spawn[1]),
            yaw=float(spawn[2]),
        )

    def _env(self) -> dict[str, str]:
        env = os.environ.copy()
        env["IGN_PARTITION"] = self.partition
        env["GZ_PARTITION"] = self.partition
        return env

    def _start_server(self) -> None:
        self._log_fp = self._log.open("w", encoding="utf-8")
        verb = "sim" if Path(self.ign).name == "gz" else "gazebo"
        cmd = [self.ign, verb, "-s", "-r", str(self._sdf_file)]
        self.proc = subprocess.Popen(
            cmd,
            stdout=self._log_fp,
            stderr=subprocess.STDOUT,
            env=self._env(),
            text=True,
        )
        # `ign service -l` discovery is ~2s; a 2s subprocess timeout always misses.
        deadline = time.time() + 30.0
        service = f"/world/{self.world_name}/set_pose"
        while time.time() < deadline:
            if self.proc.poll() is not None:
                self._log_fp.close()
                tail = self._log.read_text(encoding="utf-8")[-2000:]
                raise RuntimeError(f"gzsim server exited during startup:\n{tail}")
            listed = self._run_ign(["service", "-l"], timeout=8.0)
            if service in listed:
                return
            time.sleep(0.1)
        tail = ""
        try:
            if getattr(self, "_log_fp", None) is not None:
                self._log_fp.flush()
            tail = self._log.read_text(encoding="utf-8")[-2000:]
        except Exception:
            tail = ""
        self.close()
        raise RuntimeError(
            f"gzsim server did not advertise {service}\n{tail}"
        )

    def _run_ign(self, args: list[str], timeout: float = 8.0) -> str:
        try:
            out = subprocess.run(
                [self.ign, *args],
                check=False,
                capture_output=True,
                text=True,
                timeout=timeout,
                env=self._env(),
            )
        except (subprocess.TimeoutExpired, OSError):
            return ""
        return (out.stdout or "") + (out.stderr or "")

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

    def set_pose(
        self, x: float, y: float, yaw: float, *, force: bool = False
    ) -> None:
        if (
            not force
            and self.block_motion
            and self._occupied_hit(float(x), float(y))
        ):
            return
        self.x = float(x)
        self.y = float(y)
        self.yaw = float(yaw)
        self._sync_robot()

    def pose(self) -> Tuple[float, float, float]:
        return self.x, self.y, self.yaw

    def _sync_robot(self) -> None:
        half = 0.5 * self.yaw
        qw = math.cos(half)
        qz = math.sin(half)
        req = (
            f'name: "robot", position: {{x: {self.x:.6f}, y: {self.y:.6f}, z: 0.08}}, '
            f"orientation: {{z: {qz:.6f}, w: {qw:.6f}}}"
        )
        self._run_ign(
            [
                "service",
                "-s",
                f"/world/{self.world_name}/set_pose",
                "--reqtype",
                "ignition.msgs.Pose",
                "--reptype",
                "ignition.msgs.Boolean",
                "--timeout",
                "1000",
                "--req",
                req,
            ],
            timeout=5.0,
        )

    def step(self) -> None:
        self._sync_robot()
        self._run_ign(
            [
                "service",
                "-s",
                f"/world/{self.world_name}/control",
                "--reqtype",
                "ignition.msgs.WorldControl",
                "--reptype",
                "ignition.msgs.Boolean",
                "--timeout",
                "1000",
                "--req",
                f"pause: false, multi_step: {int(self.steps_per_tick)}",
            ],
            timeout=5.0,
        )
        self._sync_robot()

    def close(self) -> None:
        proc = self.proc
        self.proc = None
        if proc is not None and proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                proc.kill()
        log_fp = getattr(self, "_log_fp", None)
        if log_fp is not None:
            try:
                log_fp.close()
            except Exception:
                pass
            self._log_fp = None
        tmp = getattr(self, "_tmpdir", None)
        if tmp is not None:
            try:
                tmp.cleanup()
            except Exception:
                pass
            self._tmpdir = None

    def eye_height(self) -> float:
        return float(self.ray_sensor.sensor_height)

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
        best = float("nan")
        for box in self.boxes:
            hit = _ray_aabb(pnt, vec, box)
            if math.isfinite(hit) and (not math.isfinite(best) or hit < best):
                best = hit
        if abs(float(vec[2])) > 1e-9:
            t = (0.0 - float(pnt[2])) / float(vec[2])
            if t > 1e-4 and (not math.isfinite(best) or t < best):
                best = float(t)
        return best

    def laser_ranges(
        self,
        angle_min: float,
        angle_max: float,
        num_beams: int,
        range_max: float,
    ) -> np.ndarray:
        angles = self.linspace_angles(angle_min, angle_max, num_beams)
        eye = self.eye_height()
        origin = np.array([self.x, self.y, eye], dtype=np.float64)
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
        if self.traffic is not None and hasattr(self.traffic, "nearest_batch"):
            dirs = np.stack(
                [
                    np.cos(yaw0 + angles),
                    np.sin(yaw0 + angles),
                    np.zeros_like(angles),
                ],
                axis=1,
            )
            dynamic = self.traffic.nearest_batch(origin, dirs, rmax)
            better = np.isfinite(dynamic) & (np.isnan(depths) | (dynamic < depths))
            depths[better] = dynamic[better]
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
        h = self.linspace_angles(h_min, h_max, h_beams)
        v = self.linspace_angles(v_min, v_max, v_rings)
        yaw0 = self.yaw
        eye = self.eye_height()
        origin = np.array([self.x, self.y, eye], dtype=np.float64)
        rmax = float(range_max)
        points: list[tuple[float, float, float]] = []
        rings: list[float] = []
        for ring_id, pitch in enumerate(v):
            cp = math.cos(float(pitch))
            sp = math.sin(float(pitch))
            for angle in h:
                direction = np.array(
                    [
                        math.cos(yaw0 + float(angle)) * cp,
                        math.sin(yaw0 + float(angle)) * cp,
                        sp,
                    ],
                    dtype=np.float64,
                )
                hit = self._ray(origin, direction)
                if not math.isfinite(hit) or hit <= 0.0 or hit > rmax:
                    continue
                local_yaw = float(angle)
                points.append(
                    (
                        float(hit) * math.cos(local_yaw) * cp,
                        float(hit) * math.sin(local_yaw) * cp,
                        float(hit) * sp,
                    )
                )
                rings.append(float(ring_id))
        if not points:
            return np.zeros((0, 3), dtype=np.float32), np.zeros((0,), dtype=np.float32)
        return (
            np.asarray(points, dtype=np.float32),
            np.asarray(rings, dtype=np.float32),
        )

    def color_depth(self) -> Tuple[np.ndarray, np.ndarray]:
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
        origin = np.array(
            [self.x, self.y, self.eye_height()], dtype=np.float64
        )
        cosine = math.cos(self.yaw)
        sine = math.sin(self.yaw)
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
                cam = np.array(
                    [optical[2], -optical[0], -optical[1]], dtype=np.float64
                )
                direction = np.array(
                    [
                        cosine * cam[0] - sine * cam[1],
                        sine * cam[0] + cosine * cam[1],
                        cam[2],
                    ],
                    dtype=np.float64,
                )
                hit = self._ray(origin, direction)
                if math.isfinite(hit) and rmin < hit < rmax:
                    depth[v : v + stride, u : u + stride] = np.float32(hit)
        return color, depth

    def sample_depth_points(self) -> np.ndarray:
        """RGBD FoV cloud in ``camera_link``."""
        color, depth = self.color_depth()
        del color
        stride = max(1, int(self.ray_sensor.stride))
        sampled = np.asarray(depth[::stride, ::stride], dtype=np.float64)
        uu, vv = np.meshgrid(
            np.arange(sampled.shape[1], dtype=np.float64) * stride + 0.5,
            np.arange(sampled.shape[0], dtype=np.float64) * stride + 0.5,
            indexing="xy",
        )
        return self.ray_sensor.back_project(sampled, uu, vv)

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
