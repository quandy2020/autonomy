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

"""Full-sensor suite for Gazebo Sim (native gz.transport + accelerated BoxRaycaster)."""

from __future__ import annotations

import math
import threading
import time
from typing import Any, Mapping, Tuple

import numpy as np

from autosim.backends.fake.sensor import Sensor as FakeSensor
from autosim.backends.gzsim.raycast import BoxRaycaster
from autosim.backends.gzsim.transport import GzTransport
from autosim.bridge.cameras import camera_rig, resolve_surround
from autosim.bridge.chase import chase_body_mount, chase_spec
from autosim.bridge.range import range_sensors
from autosim.bridge.stereo import stereo_cameras
from autosim.bridge.stitch import PANORAMA_UUID, panorama_spec
from autosim.bridge.topdown import topdown_spec


# gz.msgs.PointCloudPacked.Field.DataType enum values
_GZ_DATATYPE_DTYPE: dict[int, np.dtype] = {
    1: np.dtype("<i1"),   # INT8
    2: np.dtype("<u1"),   # UINT8
    3: np.dtype("<i2"),   # INT16
    4: np.dtype("<u2"),   # UINT16
    5: np.dtype("<i4"),   # INT32
    6: np.dtype("<u4"),   # UINT32
    7: np.dtype("<f4"),   # FLOAT32
    8: np.dtype("<f8"),   # FLOAT64
}


def _parse_pointcloud_packed(
    msg: Any,
    *,
    v_min: float = -0.26,
    v_max: float = 0.26,
    v_rings: int = 16,
) -> Tuple[np.ndarray, np.ndarray] | None:
    """Decode a ``gz.msgs.PointCloudPacked`` protobuf into ``(Nx3, rings)``.

    Reads an explicit ``ring`` field when present; otherwise estimates the
    ring index from each point's elevation angle so ring-dependent 3D SLAM
    pipelines (e.g. LIO-SAM / LeGO-LOAM) work out of the box.
    """
    data = getattr(msg, "data", b"")
    point_step = int(getattr(msg, "point_step", 0) or 0)
    if not data or point_step < 12:
        return None
    fields = getattr(msg, "field", None) or getattr(msg, "fields", None) or ()
    offsets: dict[str, int] = {}
    dtypes: dict[str, np.dtype] = {}
    for f in fields:
        name = str(getattr(f, "name", "") or "")
        offsets[name] = int(getattr(f, "offset", 0) or 0)
        dt_code = int(getattr(f, "datatype", 0) or 0)
        if dt_code in _GZ_DATATYPE_DTYPE:
            dtypes[name] = _GZ_DATATYPE_DTYPE[dt_code]
    ox = offsets.get("x", 0)
    oy = offsets.get("y", 4)
    oz = offsets.get("z", 8)
    n_pts = len(data) // point_step
    if n_pts <= 0:
        return np.zeros((0, 3), dtype=np.float32), np.zeros((0,), dtype=np.float32)
    raw = np.frombuffer(data, dtype=np.uint8, count=n_pts * point_step).reshape(
        n_pts, point_step
    )
    x = np.frombuffer(raw[:, ox : ox + 4].tobytes(), dtype=np.float32)
    y = np.frombuffer(raw[:, oy : oy + 4].tobytes(), dtype=np.float32)
    z = np.frombuffer(raw[:, oz : oz + 4].tobytes(), dtype=np.float32)
    valid = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
    if not np.any(valid):
        return np.zeros((0, 3), dtype=np.float32), np.zeros((0,), dtype=np.float32)
    pts = np.column_stack((x[valid], y[valid], z[valid])).astype(np.float32)

    if "ring" in offsets:
        oring = offsets["ring"]
        rdtype = dtypes.get("ring", np.dtype("<u2"))
        rsize = int(rdtype.itemsize)
        if oring + rsize <= point_step:
            r_all = np.frombuffer(
                raw[:, oring : oring + rsize].tobytes(), dtype=rdtype
            )
            rings = r_all[valid].astype(np.float32)
            return pts, rings

    # Fallback: estimate ring index from vertical elevation angle
    n_rings = max(1, int(v_rings))
    if n_rings == 1 or float(v_max) <= float(v_min) + 1e-6:
        rings = np.zeros((pts.shape[0],), dtype=np.float32)
    else:
        horiz = np.hypot(pts[:, 0].astype(np.float64), pts[:, 1].astype(np.float64))
        elev = np.arctan2(pts[:, 2].astype(np.float64), np.maximum(horiz, 1e-9))
        norm = (elev - float(v_min)) / (float(v_max) - float(v_min))
        rings = np.clip(np.rint(norm * (n_rings - 1)), 0, n_rings - 1).astype(np.float32)
    return pts, rings


class GzSensorSuite:
    """Unified, high-cohesion sensor suite for ``GzsimWorld``.

    Covers every sensor modality defined by ``autosim``:
    - 2D LiDAR (``laser_ranges``)
    - 3D LiDAR (``lidar_points``)
    - RGB-D + Semantic + Depth cloud (``color_depth``, ``color_depth_semantic``, ``sample_depth_points``)
    - Top-down overhead camera (``render_topdown``)
    - Third-person chase camera (``render_chase``)
    - Surround camera rig + 360°×180° panorama (``render_surround``)
    - Calibrated stereo pair (``stereo_observations``)
    - ToF / cliff / ultrasound range beams (``range_observations``)
    - Live Gazebo IMU / Odometry (``read_imu``)
    - Joint states & position control (``joint_states``, ``joint_velocities``, ``set_joint_positions``)
    """

    def __init__(
        self,
        *,
        raycaster: BoxRaycaster,
        transport: GzTransport,
        world_name: str,
        robot_model: str,
        camera_cfg: Mapping[str, Any],
        sensors_cfg: Mapping[str, Any] | None = None,
        urdf: Any = None,
        base_link_height: float = 0.0,
        enable_gazebo_sensors: bool = False,
        subscribe_odom: bool = False,
    ) -> None:
        self.raycaster = raycaster
        self.transport = transport
        self.world_name = str(world_name)
        self.robot_model = str(robot_model)
        self.sensors_cfg = dict(sensors_cfg or {})
        self.urdf = urdf
        self.base_link_height = float(base_link_height or 0.0)
        self.enable_gazebo_sensors = bool(enable_gazebo_sensors)

        self.ray_sensor = FakeSensor(camera_cfg)
        self.width = int(self.ray_sensor.width)
        self.height = int(self.ray_sensor.height)
        self.hfov_deg = float(camera_cfg.get("hfov_deg", 90.0) or 90.0)
        self.vfov_deg = float(self.ray_sensor.vfov_deg)

        # Sensor frame names & 3D lidar vertical spec for ring fallback
        lidar2d_cfg = self.sensors_cfg.get("lidar_2d") or {}
        lidar3d_cfg = self.sensors_cfg.get("lidar_3d") or {}
        lidar3d_v = lidar3d_cfg.get("vertical") or {}
        self._laser_frame = str(lidar2d_cfg.get("frame") or "laser_link")
        self._lidar3d_frame = str(lidar3d_cfg.get("frame") or "lidar_link")
        self._camera_frame = str(camera_cfg.get("frame") or "camera_link")
        self._lidar3d_v_min = float(lidar3d_v.get("angle_min", -0.26) or -0.26)
        self._lidar3d_v_max = float(lidar3d_v.get("angle_max", 0.26) or 0.26)
        self._lidar3d_v_rings = int(lidar3d_v.get("num_rings", 16) or 16)
        self._mount_cache: dict[str, tuple[float, float, float, float] | None] = {}

        # Parse optional sensor specs once at construction
        self._topdown = topdown_spec(self.sensors_cfg)
        self._chase = chase_spec(self.sensors_cfg)
        self._panorama = panorama_spec(self.sensors_cfg)
        self._stereo = stereo_cameras(self.sensors_cfg)
        self._ranges = range_sensors(self.sensors_cfg)
        rig = camera_rig(self.sensors_cfg)
        self._surround = (
            resolve_surround(rig, urdf=self.urdf) if rig is not None else ()
        )

        # Double-buffered thread-safe caches for native Gazebo sensor callbacks
        self._lock = threading.Lock()
        self._gz_scan: np.ndarray | None = None
        self._gz_points: Tuple[np.ndarray, np.ndarray] | None = None
        self._gz_rgb: np.ndarray | None = None
        self._gz_depth: np.ndarray | None = None
        self._gz_imu: dict[str, tuple[float, ...]] | None = None
        self._gz_odom_lin_vel: tuple[float, float, float] | None = None
        self._gz_odom_pose: tuple[float, float, float, float] | None = None

        # Shadow + Gazebo joint state tables
        self._joint_pos: dict[str, float] = {}
        self._joint_vel: dict[str, float] = {}
        self._joint_stamp: float = time.monotonic()
        if self.urdf is not None:
            for jname in getattr(self.urdf, "movable_joints", ()) or ():
                self._joint_pos[str(jname)] = 0.0
                self._joint_vel[str(jname)] = 0.0

        if self.enable_gazebo_sensors:
            self.subscribe_gazebo_topics()
        elif subscribe_odom:
            self._subscribe_odometry()

    def eye_height(self) -> float:
        return float(self.ray_sensor.sensor_height)

    def _urdf_mount(self, frame: str) -> tuple[float, float, float, float] | None:
        """Cached ``(lx, ly, lz, lyaw)`` of ``frame`` relative to URDF root."""
        if frame in self._mount_cache:
            return self._mount_cache[frame]
        result: tuple[float, float, float, float] | None = None
        if self.urdf is not None and hasattr(self.urdf, "link_transform"):
            try:
                t_mat = np.asarray(self.urdf.link_transform(frame), dtype=np.float64)
                lx, ly, lz = float(t_mat[0, 3]), float(t_mat[1, 3]), float(t_mat[2, 3])
                lyaw = math.atan2(float(t_mat[1, 0]), float(t_mat[0, 0]))
                result = (lx, ly, lz + self.base_link_height, lyaw)
            except Exception:
                result = None
        self._mount_cache[frame] = result
        return result

    def lidar_mount(self) -> tuple[float, float, float]:
        """Sensor mount ``(x, y, z)`` in base frame for TF/ray alignment."""
        m = self._urdf_mount(self._laser_frame) or self._urdf_mount(self._lidar3d_frame)
        if m is not None:
            return m[0], m[1], m[2]
        return 0.0, 0.0, self.eye_height()

    def _sensor_world_pose(
        self,
        pose: tuple[float, float, float],
        frame: str,
        *,
        base_z: float = 0.0,
        fallback_z: float | None = None,
    ) -> tuple[np.ndarray, float]:
        """Transform a robot planar pose + ``base_z`` to a sensor's world origin & yaw."""
        x, y, yaw = pose
        m = self._urdf_mount(frame)
        if m is not None:
            lx, ly, lz, lyaw = m
            c, s = math.cos(yaw), math.sin(yaw)
            return (
                np.array([x + c * lx - s * ly, y + s * lx + c * ly, base_z + lz], dtype=np.float64),
                yaw + lyaw,
            )
        z = self.eye_height() if fallback_z is None else float(fallback_z)
        return np.array([x, y, base_z + z], dtype=np.float64), yaw

    @staticmethod
    def linspace_angles(angle_min: float, angle_max: float, count: int) -> np.ndarray:
        if count <= 1:
            return np.array([float(angle_min)], dtype=np.float64)
        return np.linspace(
            float(angle_min), float(angle_max), num=int(count), dtype=np.float64
        )

    # ------------------------------------------------------------------
    # Native Gazebo Sim topic subscriptions
    # ------------------------------------------------------------------

    def _subscribe_odometry(self) -> None:
        prefix = f"/world/{self.world_name}/model/{self.robot_model}"

        def _on_odom(msg: Any) -> None:
            pose = getattr(msg, "pose", None)
            if pose is not None:
                pos = getattr(pose, "position", None)
                ori = getattr(pose, "orientation", None)
                if pos is not None and ori is not None:
                    px = float(getattr(pos, "x", 0.0))
                    py = float(getattr(pos, "y", 0.0))
                    pz = float(getattr(pos, "z", 0.0))
                    qx = float(getattr(ori, "x", 0.0))
                    qy = float(getattr(ori, "y", 0.0))
                    qz = float(getattr(ori, "z", 0.0))
                    qw = float(getattr(ori, "w", 1.0))
                    yaw = math.atan2(
                        2.0 * (qw * qz + qx * qy),
                        1.0 - 2.0 * (qy * qy + qz * qz),
                    )
                    with self._lock:
                        self._gz_odom_pose = (px, py, pz, yaw)
            twist = getattr(msg, "twist", None)
            lin = getattr(twist, "linear", None) if twist is not None else None
            if lin is not None:
                vel = (
                    float(getattr(lin, "x", 0.0)),
                    float(getattr(lin, "y", 0.0)),
                    float(getattr(lin, "z", 0.0)),
                )
                with self._lock:
                    self._gz_odom_lin_vel = vel
                    if self._gz_imu is not None:
                        self._gz_imu["lin_vel"] = vel

        self.transport.subscribe(f"{prefix}/odometry", "odometry_pb2", "Odometry", _on_odom)

    def read_odom_pose(self) -> tuple[float, float, float, float] | None:
        """Return latest Gazebo ``(x, y, z, yaw)`` from odometry, or ``None``."""
        with self._lock:
            return self._gz_odom_pose

    def subscribe_gazebo_topics(self) -> None:
        """Subscribe to Gazebo Sim sensor topics when native transport is active."""
        prefix = f"/world/{self.world_name}/model/{self.robot_model}"

        def _on_scan(msg: Any) -> None:
            ranges = getattr(msg, "ranges", None)
            if ranges is None:
                return
            arr = np.asarray(list(ranges), dtype=np.float32)
            with self._lock:
                self._gz_scan = arr

        def _on_points(msg: Any) -> None:
            decoded = _parse_pointcloud_packed(
                msg,
                v_min=self._lidar3d_v_min,
                v_max=self._lidar3d_v_max,
                v_rings=self._lidar3d_v_rings,
            )
            if decoded is not None:
                with self._lock:
                    self._gz_points = decoded

        def _on_rgb(msg: Any) -> None:
            w = int(getattr(msg, "width", 0) or 0)
            h = int(getattr(msg, "height", 0) or 0)
            data = getattr(msg, "data", b"")
            if w <= 0 or h <= 0 or len(data) < w * h * 3:
                return
            img = np.frombuffer(data, dtype=np.uint8)[: w * h * 3].reshape(h, w, 3).copy()
            with self._lock:
                self._gz_rgb = img

        def _on_depth(msg: Any) -> None:
            w = int(getattr(msg, "width", 0) or 0)
            h = int(getattr(msg, "height", 0) or 0)
            data = getattr(msg, "data", b"")
            if w <= 0 or h <= 0 or len(data) < w * h * 4:
                return
            depth = np.frombuffer(data, dtype=np.float32)[: w * h].reshape(h, w).copy()
            depth[~np.isfinite(depth) | (depth <= 0.0)] = np.nan
            with self._lock:
                self._gz_depth = depth

        def _on_imu(msg: Any) -> None:
            ori = getattr(msg, "orientation", None)
            ang = getattr(msg, "angular_velocity", None)
            acc = getattr(msg, "linear_acceleration", None)
            data: dict[str, tuple[float, ...]] = {}
            if ori is not None:
                data["orientation"] = (
                    float(getattr(ori, "x", 0.0)),
                    float(getattr(ori, "y", 0.0)),
                    float(getattr(ori, "z", 0.0)),
                    float(getattr(ori, "w", 1.0)),
                )
            if ang is not None:
                data["ang_vel"] = (
                    float(getattr(ang, "x", 0.0)),
                    float(getattr(ang, "y", 0.0)),
                    float(getattr(ang, "z", 0.0)),
                )
            if acc is not None:
                data["lin_accel"] = (
                    float(getattr(acc, "x", 0.0)),
                    float(getattr(acc, "y", 0.0)),
                    float(getattr(acc, "z", 9.80665)),
                )
            if data:
                with self._lock:
                    if self._gz_odom_lin_vel is not None:
                        data["lin_vel"] = self._gz_odom_lin_vel
                    self._gz_imu = data

        def _on_joints(msg: Any) -> None:
            joints = getattr(msg, "joint", None) or ()
            if not joints:
                return
            with self._lock:
                for joint in joints:
                    name = str(getattr(joint, "name", "") or "")
                    if not name:
                        continue
                    axis1 = getattr(joint, "axis1", None)
                    if axis1 is not None:
                        self._joint_pos[name] = float(getattr(axis1, "position", 0.0))
                        self._joint_vel[name] = float(getattr(axis1, "velocity", 0.0))

        self.transport.subscribe(f"{prefix}/scan", "laserscan_pb2", "LaserScan", _on_scan)
        self.transport.subscribe(
            f"{prefix}/points/points", "pointcloud_packed_pb2", "PointCloudPacked", _on_points
        )
        self.transport.subscribe(f"{prefix}/rgbd/image", "image_pb2", "Image", _on_rgb)
        self.transport.subscribe(
            f"{prefix}/rgbd/depth_image", "image_pb2", "Image", _on_depth
        )
        self.transport.subscribe(f"{prefix}/imu", "imu_pb2", "IMU", _on_imu)
        self._subscribe_odometry()
        self.transport.subscribe(f"{prefix}/joint_state", "model_pb2", "Model", _on_joints)

    # ------------------------------------------------------------------
    # LiDAR (2D & 3D)
    # ------------------------------------------------------------------

    def laser_ranges(
        self,
        pose: tuple[float, float, float],
        angle_min: float,
        angle_max: float,
        num_beams: int,
        range_max: float,
        *,
        base_z: float = 0.0,
        traffic: Any = None,
    ) -> np.ndarray:
        n = int(num_beams)
        if self.enable_gazebo_sensors:
            with self._lock:
                gz_scan = self._gz_scan
            if gz_scan is not None and gz_scan.size == n:
                out = gz_scan.copy()
                out[(out <= 0.05) | (out > float(range_max))] = np.nan
                return out.astype(np.float32)

        angles = self.linspace_angles(angle_min, angle_max, n)
        origin, yaw0 = self._sensor_world_pose(pose, self._laser_frame, base_z=base_z)
        dirs = np.stack(
            (np.cos(yaw0 + angles), np.sin(yaw0 + angles), np.zeros_like(angles)),
            axis=1,
        )
        depths, _ = self.raycaster.cast_batch(
            origin, dirs, ground_z=0.0, traffic=traffic, range_max=float(range_max)
        )
        depths[(depths <= 0.05) | (depths > float(range_max))] = np.nan
        return depths.astype(np.float32)

    def lidar_points(
        self,
        pose: tuple[float, float, float],
        h_min: float,
        h_max: float,
        h_beams: int,
        v_min: float,
        v_max: float,
        v_rings: int,
        range_max: float,
        *,
        base_z: float = 0.0,
        traffic: Any = None,
    ) -> Tuple[np.ndarray, np.ndarray]:
        if self.enable_gazebo_sensors:
            with self._lock:
                gz_pts = self._gz_points
            if gz_pts is not None:
                pts, rings = gz_pts
                return pts.copy(), rings.copy()

        h = self.linspace_angles(h_min, h_max, h_beams)
        v = self.linspace_angles(v_min, v_max, v_rings)
        origin, yaw0 = self._sensor_world_pose(pose, self._lidar3d_frame, base_z=base_z)
        rmax = float(range_max)

        cos_hl, sin_hl = np.cos(h), np.sin(h)
        cos_hw, sin_hw = np.cos(yaw0 + h), np.sin(yaw0 + h)
        point_chunks: list[np.ndarray] = []
        ring_chunks: list[np.ndarray] = []
        for ring_id, pitch in enumerate(v):
            cp, sp = math.cos(float(pitch)), math.sin(float(pitch))
            dirs = np.stack(
                (cos_hw * cp, sin_hw * cp, np.full(h.shape, sp, dtype=np.float64)),
                axis=1,
            )
            depths, _ = self.raycaster.cast_batch(
                origin, dirs, ground_z=0.0, traffic=traffic, range_max=rmax
            )
            valid = np.isfinite(depths) & (depths > 0.0) & (depths <= rmax)
            if not np.any(valid):
                continue
            d = depths[valid]
            pts = np.column_stack(
                (d * cos_hl[valid] * cp, d * sin_hl[valid] * cp, d * sp)
            ).astype(np.float32)
            point_chunks.append(pts)
            ring_chunks.append(np.full((pts.shape[0],), float(ring_id), dtype=np.float32))
        if not point_chunks:
            return np.zeros((0, 3), dtype=np.float32), np.zeros((0,), dtype=np.float32)
        return np.concatenate(point_chunks, axis=0), np.concatenate(ring_chunks, axis=0)

    # ------------------------------------------------------------------
    # RGB-D, Semantic, Depth Cloud
    # ------------------------------------------------------------------

    def color_depth_semantic(
        self,
        pose: tuple[float, float, float],
        *,
        base_z: float = 0.0,
        traffic: Any = None,
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        if self.enable_gazebo_sensors:
            with self._lock:
                gz_rgb = self._gz_rgb
                gz_depth = self._gz_depth
            if (
                gz_rgb is not None
                and gz_depth is not None
                and gz_rgb.shape[:2] == (self.height, self.width)
                and gz_depth.shape[:2] == (self.height, self.width)
            ):
                sem = np.where(np.isfinite(gz_depth), 2, 0).astype(np.uint32)
                return gz_rgb.copy(), gz_depth.copy(), sem

        origin, yaw = self._sensor_world_pose(pose, self._camera_frame, base_z=base_z)
        return self.raycaster.render_pinhole(
            origin,
            yaw,
            width=self.width,
            height=self.height,
            hfov_deg=self.hfov_deg,
            vfov_deg=self.vfov_deg,
            stride=max(1, int(self.ray_sensor.stride)),
            range_min=float(self.ray_sensor.range_min),
            range_max=float(self.ray_sensor.range_max),
            traffic=traffic,
        )

    def color_depth(
        self,
        pose: tuple[float, float, float],
        *,
        base_z: float = 0.0,
        traffic: Any = None,
    ) -> Tuple[np.ndarray, np.ndarray]:
        color, depth, _ = self.color_depth_semantic(pose, base_z=base_z, traffic=traffic)
        return color, depth

    def sample_depth_points(
        self,
        pose: tuple[float, float, float],
        *,
        base_z: float = 0.0,
        traffic: Any = None,
    ) -> np.ndarray:
        _, depth = self.color_depth(pose, base_z=base_z, traffic=traffic)
        stride = max(1, int(self.ray_sensor.stride))
        sampled = np.asarray(depth[::stride, ::stride], dtype=np.float64)
        uu, vv = np.meshgrid(
            np.arange(sampled.shape[1], dtype=np.float64) * stride + 0.5,
            np.arange(sampled.shape[0], dtype=np.float64) * stride + 0.5,
            indexing="xy",
        )
        return self.ray_sensor.back_project(sampled, uu, vv)

    # ------------------------------------------------------------------
    # Auxiliary Cameras: Topdown, Chase, Surround, Panorama, Stereo
    # ------------------------------------------------------------------

    def render_topdown(
        self,
        pose: tuple[float, float, float],
        *,
        traffic: Any = None,
    ) -> np.ndarray | None:
        cfg = self._topdown
        if cfg is None:
            return None
        w, h = int(cfg["width"]), int(cfg["height"])
        xmin, xmax, ymin, ymax = self.raycaster.scene_bounds_xy()
        if cfg.get("fit_scene", True):
            cx = 0.5 * (xmin + xmax)
            cy = 0.5 * (ymin + ymax)
            margin = float(cfg.get("ortho_margin", 1.05))
            span = max(xmax - xmin, ymax - ymin, 2.0) * margin
            aspect = float(w) / max(float(h), 1.0)
            span_x = span * max(1.0, aspect)
            span_y = span / min(1.0, aspect) if aspect < 1.0 else span
        else:
            cx, cy, _ = pose
            height_m = float(cfg.get("height_m", 12.0))
            span_x = max(2.0, height_m)
            span_y = span_x * (float(h) / max(float(w), 1.0))
        return self.raycaster.render_topdown_ortho(
            cx,
            cy,
            span_x,
            span_y,
            width=w,
            height=h,
            robot_pose=pose,
            traffic=traffic,
        )

    def render_chase(
        self,
        pose: tuple[float, float, float],
        *,
        traffic: Any = None,
    ) -> np.ndarray | None:
        cfg = self._chase
        if cfg is None:
            return None
        x, y, yaw = pose
        (lx, ly, lz), (_, pitch, _) = chase_body_mount(cfg)
        c, s = math.cos(yaw), math.sin(yaw)
        origin = np.array([x + c * lx - s * ly, y + s * lx + c * ly, lz], dtype=np.float64)
        # Positive pitch in REP-103 pitches nose down; negate negative pitch_deg
        stride = max(1, int(self.ray_sensor.stride))
        rgb, _, _ = self.raycaster.render_pinhole(
            origin,
            yaw,
            pitch=-pitch,
            width=int(cfg["width"]),
            height=int(cfg["height"]),
            hfov_deg=float(cfg["hfov_deg"]),
            stride=stride,
            range_min=0.1,
            range_max=float(self.ray_sensor.range_max),
            traffic=traffic,
        )
        return rgb

    def render_surround(
        self,
        pose: tuple[float, float, float],
        *,
        traffic: Any = None,
    ) -> dict[str, np.ndarray]:
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        stride = max(1, int(self.ray_sensor.stride))
        images: dict[str, np.ndarray] = {}
        for cam in self._surround:
            ox = x + c * cam.x - s * cam.y
            oy = y + s * cam.x + c * cam.y
            oz = float(cam.z)
            rgb, _, _ = self.raycaster.render_pinhole(
                np.array([ox, oy, oz], dtype=np.float64),
                yaw + float(cam.yaw),
                width=int(cam.width),
                height=int(cam.height),
                hfov_deg=float(cam.hfov_deg),
                vfov_deg=float(cam.vfov_deg),
                stride=stride,
                range_min=0.1,
                range_max=float(self.ray_sensor.range_max),
                traffic=traffic,
            )
            images[cam.uuid] = rgb
        if self._panorama is not None:
            px, py, pz = self._panorama["xyz"]
            origin = np.array(
                [x + c * px - s * py, y + s * px + c * py, float(pz)], dtype=np.float64
            )
            images[PANORAMA_UUID] = self.raycaster.render_equirectangular(
                origin,
                yaw,
                width=int(self._panorama["width"]),
                height=int(self._panorama["height"]),
                range_min=0.1,
                range_max=float(self.ray_sensor.range_max),
                traffic=traffic,
            )
        return images

    def stereo_observations(
        self,
        pose: tuple[float, float, float],
        *,
        traffic: Any = None,
    ) -> dict[str, np.ndarray]:
        if not self._stereo:
            return {}
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        stride = max(1, int(self.ray_sensor.stride))
        out: dict[str, np.ndarray] = {}
        for cam in self._stereo:
            half_b = 0.5 * float(cam["baseline_m"])
            # Left camera is +Y (robot left), right camera is -Y (robot right)
            ly = half_b if cam["side"] == "left" else -half_b
            ox = x - s * ly
            oy = y + c * ly
            oz = self.eye_height()
            rgb, _, _ = self.raycaster.render_pinhole(
                np.array([ox, oy, oz], dtype=np.float64),
                yaw,
                width=int(cam["width"]),
                height=int(cam["height"]),
                hfov_deg=float(cam["hfov_deg"]),
                stride=stride,
                range_min=0.1,
                range_max=float(self.ray_sensor.range_max),
                traffic=traffic,
            )
            out[cam["side"]] = rgb
        return out

    # ------------------------------------------------------------------
    # Range sensors (ToF / Cliff / Ultrasound)
    # ------------------------------------------------------------------

    def range_observations(
        self,
        pose: tuple[float, float, float],
        *,
        traffic: Any = None,
    ) -> dict[str, float]:
        if not self._ranges:
            return {}
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        r_world = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        base_pos = np.array([x, y, 0.0], dtype=np.float64)
        readings: dict[str, float] = {}
        for spec in self._ranges:
            frame = str(spec["frame"])
            origin = np.array([x, y, self.eye_height()], dtype=np.float64)
            axis = np.array([c, s, 0.0], dtype=np.float64)
            if self.urdf is not None and hasattr(self.urdf, "link_transform"):
                try:
                    t_mat = np.asarray(self.urdf.link_transform(frame), dtype=np.float64)
                    origin = base_pos + r_world @ t_mat[:3, 3]
                    axis = r_world @ t_mat[:3, 0]
                except Exception:
                    pass
            norm = float(np.linalg.norm(axis))
            if norm > 1e-9:
                axis = axis / norm
            cone_rad = math.radians(float(spec.get("cone_deg", 0.0)))
            samples = max(1, int(spec.get("samples", 1)))
            if cone_rad <= 1e-6 or samples == 1:
                dirs = axis.reshape(1, 3)
            else:
                # Build orthonormal basis around beam axis
                up = np.array([0.0, 0.0, 1.0]) if abs(axis[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
                u_vec = np.cross(up, axis)
                u_vec /= max(float(np.linalg.norm(u_vec)), 1e-9)
                v_vec = np.cross(axis, u_vec)
                ring_n = samples - 1
                thetas = np.linspace(0.0, 2.0 * math.pi, num=ring_n, endpoint=False)
                half_c = 0.5 * cone_rad
                ca, sa = math.cos(half_c), math.sin(half_c)
                ring_dirs = (
                    ca * axis[None, :]
                    + sa * (np.cos(thetas)[:, None] * u_vec[None, :] + np.sin(thetas)[:, None] * v_vec[None, :])
                )
                dirs = np.vstack((axis.reshape(1, 3), ring_dirs))

            rmax = float(spec["max_range"])
            rmin = float(spec["min_range"])
            dists, _ = self.raycaster.cast_batch(
                origin, dirs, ground_z=0.0, traffic=traffic, range_max=rmax
            )
            valid = dists[np.isfinite(dists) & (dists >= rmin) & (dists <= rmax)]
            readings[frame] = float(np.min(valid)) if valid.size > 0 else float("inf")
        return readings

    # ------------------------------------------------------------------
    # IMU & Joint States
    # ------------------------------------------------------------------

    def read_imu(self) -> dict[str, tuple[float, ...]] | None:
        """Return live Gazebo IMU measurement if subscribed and received, else ``None``."""
        with self._lock:
            if self._gz_imu is None:
                return None
            return dict(self._gz_imu)

    def joint_states(self) -> dict[str, float]:
        with self._lock:
            return dict(self._joint_pos)

    def joint_velocities(self) -> dict[str, float]:
        with self._lock:
            return dict(self._joint_vel)

    def set_joint_positions(self, targets: Mapping[str, float]) -> None:
        now = time.monotonic()
        with self._lock:
            dt = max(1e-4, now - self._joint_stamp)
            for name, val in targets.items():
                key = str(name)
                new_v = float(val)
                prev_v = self._joint_pos.get(key, new_v)
                self._joint_vel[key] = (new_v - prev_v) / dt
                self._joint_pos[key] = new_v
            self._joint_stamp = now
