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

"""Gazebo Sim backend: modular offline full-sensor tests + live CLI tests."""

from __future__ import annotations

import math
import shutil
import struct
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from autosim.backends import WorldBackend, create_backend
from autosim.backends.gzsim.raycast import (
    SEMANTIC_DYNAMIC,
    SEMANTIC_GROUND,
    SEMANTIC_WALL,
    BoxRaycaster,
    ray_aabb_scalar,
)
from autosim.backends.gzsim.scene import (
    boxes_from_sdf,
    build_sdf,
    inject_traffic_sdf,
    occupancy_boxes,
    occupancy_from_boxes,
    rewrite_sdf_plugins,
    sdf_scene_path,
    traffic_sdf_xml,
    visual_boxes_from_sdf,
)
from autosim.backends.gzsim.transport import GzFlavor
from autosim.backends.gzsim.world import GzsimWorld
from autosim.bridge.stitch import PANORAMA_UUID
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


requires_gzsim = pytest.mark.skipif(
    not _gzsim_cli_ready(), reason="gz sim / ign gazebo CLI not available"
)


class _StubTransport:
    """In-memory GzTransport stub for deterministic offline GzsimWorld tests."""

    def __init__(self, flavor_name: str = "gz", *, native: bool = True) -> None:
        if flavor_name == "gz":
            self.flavor = GzFlavor(
                binary="/usr/bin/gz",
                name="gz",
                sim_verb="sim",
                msg_ns="gz.msgs",
                plugin_prefix="gz-sim",
            )
        else:
            self.flavor = GzFlavor(
                binary="/usr/bin/ign",
                name="ign",
                sim_verb="gazebo",
                msg_ns="ignition.msgs",
                plugin_prefix="ignition-gazebo",
            )
        self.partition = "stub_gz_partition"
        self._native = native
        self.poses: list[tuple[str, str, float, float, float, float]] = []
        self.steps: list[tuple[str, int, bool]] = []
        self.twists: list[tuple[str, float, float, float]] = []
        self.callbacks: dict[str, object] = {}
        self.closed = False

    @property
    def is_native(self) -> bool:
        return self._native

    def env(self) -> dict[str, str]:
        return {"GZ_PARTITION": self.partition, "IGN_PARTITION": self.partition}

    def service_list(self, timeout: float = 8.0) -> list[str]:
        del timeout
        return ["/world/autosim/set_pose", "/world/autosim/control"]

    def set_pose(
        self,
        world_name: str,
        entity_name: str,
        x: float,
        y: float,
        z: float,
        yaw: float,
        *,
        timeout_ms: int = 1000,
    ) -> bool:
        del timeout_ms
        self.poses.append((world_name, entity_name, x, y, z, yaw))
        return True

    def step_world(
        self,
        world_name: str,
        steps: int,
        *,
        pause: bool = True,
        timeout_ms: int = 1000,
    ) -> bool:
        del timeout_ms
        self.steps.append((world_name, int(steps), bool(pause)))
        return True

    def subscribe(self, topic: str, module_suffix: str, class_name: str, callback) -> bool:
        del module_suffix, class_name
        self.callbacks[topic] = callback
        return True

    def publish_twist(
        self, topic: str, linear_x: float, angular_z: float, *, linear_y: float = 0.0
    ) -> bool:
        self.twists.append((topic, float(linear_x), float(linear_y), float(angular_z)))
        return True

    def close(self) -> None:
        self.closed = True


class _StubTraffic:
    """Minimal dynamic traffic stub matching runner's traffic interface."""

    def __init__(self, hit_distance: float = 1.5) -> None:
        self.hit_distance = float(hit_distance)
        self.bodies = [
            SimpleNamespace(kind="obstacle", x=1.5, y=0.0, radius=0.4, height=1.0, yaw=0.0),
            SimpleNamespace(kind="pedestrian", x=2.0, y=1.0, radius=0.2, height=1.7, yaw=0.5),
        ]

    def nearest_batch(
        self, origin: np.ndarray, directions: np.ndarray, range_max: float
    ) -> np.ndarray:
        del origin, range_max
        dirs = np.asarray(directions, dtype=np.float64).reshape(-1, 3)
        out = np.full((dirs.shape[0],), np.nan, dtype=np.float64)
        forward = dirs[:, 0] > 0.98
        out[forward] = self.hit_distance
        return out


# ---------------------------------------------------------------------------
# Offline unit tests (always run, no gz/ign binary required)
# ---------------------------------------------------------------------------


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


def test_occupancy_from_boxes_rasterizes_walls():
    boxes = [(2.0, 0.0, 1.0, 0.2, 2.0, 1.0)]
    occupied, origin, cloud = occupancy_from_boxes(boxes, resolution=0.2, z_length=2.0)
    assert occupied.ndim == 3
    assert bool(occupied.any())
    assert origin.shape == (3,)
    assert cloud.ndim == 2 and cloud.shape[1] == 3 and cloud.shape[0] > 0


def test_sdf_scene_path_resolves_package_relative():
    resolved = sdf_scene_path("config/gzsim/room.sdf")
    assert resolved is not None
    assert resolved.is_file()
    assert resolved.name == "room.sdf"
    assert sdf_scene_path("config/mujoco/room.xml") is None


def test_rewrite_sdf_plugins_switches_between_gz_and_ign():
    room_sdf = (ROOT / "config" / "gzsim" / "room.sdf").read_text(encoding="utf-8")
    assert "ignition-gazebo-physics-system" in room_sdf

    gz_sdf = rewrite_sdf_plugins(room_sdf, "gz-sim")
    assert "gz-sim-physics-system" in gz_sdf
    assert "gz-sim-user-commands-system" in gz_sdf
    assert "gz-sim-scene-broadcaster-system" in gz_sdf
    assert "ignition-gazebo-" not in gz_sdf

    back_to_ign = rewrite_sdf_plugins(gz_sdf, "ignition-gazebo")
    assert "ignition-gazebo-physics-system" in back_to_ign


def test_build_sdf_supports_gz_and_ign_flavors_with_all_sensors_and_traffic():
    traffic_xml = traffic_sdf_xml(2, 1, 0.4, 1.0, 0.2, 1.7)
    sdf = build_sdf(
        [(3.0, 0.0, 1.0, 0.1, 2.0, 1.0)],
        plugin_prefix="gz-sim",
        traffic_xml=traffic_xml,
        enable_gazebo_sensors=True,
        enable_lidar_3d=True,
        enable_imu=True,
        render_engine="ogre2",
    )
    assert 'filename="gz-sim-physics-system"' in sdf
    assert 'filename="gz-sim-sensors-system"' in sdf
    assert 'filename="gz-sim-imu-system"' in sdf
    assert 'name="lidar_2d" type="gpu_lidar"' in sdf
    assert 'name="lidar_3d" type="gpu_lidar"' in sdf
    assert 'name="rgbd_camera" type="rgbd_camera"' in sdf
    assert 'name="imu" type="imu"' in sdf
    assert 'name="dyn_obs_0"' in sdf
    assert 'name="dyn_ped_0"' in sdf

    ign_sdf = build_sdf(
        [(3.0, 0.0, 1.0, 0.1, 2.0, 1.0)],
        plugin_prefix="ignition-gazebo",
    )
    assert 'filename="ignition-gazebo-physics-system"' in ign_sdf


def test_inject_traffic_sdf_is_idempotent():
    room_sdf = (ROOT / "config" / "gzsim" / "room.sdf").read_text(encoding="utf-8")
    traffic = traffic_sdf_xml(1, 1, 0.4, 1.0, 0.2, 1.7)
    injected = inject_traffic_sdf(room_sdf, traffic)
    assert 'name="dyn_obs_0"' in injected
    assert 'name="dyn_ped_0"' in injected
    assert inject_traffic_sdf(injected, traffic) == injected


def test_boxes_and_visual_boxes_from_sdf_handles_nested_poses_and_cylinders():
    sdf = """<?xml version="1.0"?>
    <sdf version="1.8">
      <world name="test_w">
        <model name="pillar">
          <static>true</static>
          <pose>2.0 1.0 0 0 0 0</pose>
          <link name="l">
            <pose>0.5 0 1.0 0 0 0</pose>
            <collision name="c">
              <geometry><cylinder><radius>0.3</radius><length>2.0</length></cylinder></geometry>
            </collision>
            <visual name="v">
              <geometry><cylinder><radius>0.3</radius><length>2.0</length></cylinder></geometry>
              <material><diffuse>0.8 0.2 0.1 1</diffuse></material>
            </visual>
          </link>
        </model>
        <model name="robot"><static>true</static></model>
      </world>
    </sdf>"""
    boxes = boxes_from_sdf(sdf)
    assert len(boxes) == 1
    assert boxes[0] == pytest.approx((2.5, 1.0, 1.0, 0.3, 0.3, 1.0))

    visuals = visual_boxes_from_sdf(sdf)
    assert len(visuals) == 1
    name, cx, cy, cz, sx, sy, sz, rgb = visuals[0]
    assert name == "pillar"
    assert (cx, cy, cz, sx, sy, sz) == pytest.approx((2.5, 1.0, 1.0, 0.3, 0.3, 1.0))
    assert rgb == pytest.approx((0.8, 0.2, 0.1))


def test_box_raycaster_cluster_broadphase_matches_scalar_exact():
    # Generate 64 boxes (> 2 clusters) so cluster broad-phase is exercised
    rng = np.random.default_rng(42)
    boxes = [
        (float(rng.uniform(-8, 8)), float(rng.uniform(-8, 8)), 1.0, 0.3, 0.3, 1.0)
        for _ in range(64)
    ]
    # Keep origin clear
    boxes = [b for b in boxes if math.hypot(b[0], b[1]) > 1.2]
    rc = BoxRaycaster(boxes)
    origin = np.array([0.0, 0.0, 0.6], dtype=np.float64)
    angles = np.linspace(-math.pi, math.pi, 72, endpoint=False)
    dirs = np.stack([np.cos(angles), np.sin(angles), np.zeros_like(angles)], axis=1)

    dists, sem = rc.cast_batch(origin, dirs, ground_z=0.0)
    for i, d in enumerate(dirs):
        expected = min(
            (h for h in (ray_aabb_scalar(origin, d, b) for b in boxes) if math.isfinite(h)),
            default=float("nan"),
        )
        if math.isnan(expected):
            assert math.isnan(float(dists[i]))
        else:
            assert float(dists[i]) == pytest.approx(expected, rel=1e-6)
            assert int(sem[i]) == SEMANTIC_WALL


def test_load_gzsim_yaml():
    settings = Config.load(ROOT / "config" / "gzsim.yaml")
    assert settings["habitat"]["backend"] == "gzsim"
    assert settings["habitat"]["scenario"]["enabled"] is True
    assert settings["habitat"]["gzsim"]["flavor"] == "auto"
    assert settings["habitat"]["gzsim"]["sensor_source"] == "raycast"


def test_gzsim_world_offline_full_sensors_and_step():
    transport = _StubTransport("gz", native=True)
    sensors_cfg = {
        "topdown": {"enabled": True, "width": 64, "height": 64, "fit_scene": True},
        "chase": {"enabled": True, "width": 32, "height": 24, "hfov_deg": 70.0},
        "panorama": {"enabled": True, "width": 64, "height": 32},
        "surround": {"enabled": True, "count": 4, "width": 32, "height": 24},
        "stereo": {"enabled": True, "width": 32, "height": 24, "baseline_m": 0.12},
        "range": {
            "enabled": True,
            "sensors": {
                "tof_front": {
                    "channel": "/range/front",
                    "min_range": 0.05,
                    "max_range": 10.0,
                    "cone_deg": 10.0,
                    "samples": 5,
                }
            },
        },
    }
    world = GzsimWorld(
        camera={"width": 32, "height": 24, "hfov_deg": 90.0, "depth_points_stride": 2},
        map_cfg={"enabled": True, "grid": {"resolution": 0.2}},
        scenario_cfg={
            "enabled": False,
            "obstacle": {"enabled": True, "count": 1, "radius": 0.4, "height": 1.0},
            "pedestrian": {"enabled": True, "count": 1, "radius": 0.2, "height": 1.7},
        },
        gzsim_cfg={"timestep": 0.004, "block_motion": True, "sync_traffic": True},
        sensors_cfg=sensors_cfg,
        path="config/gzsim/room.sdf",
        control_hz=50.0,
        transport=transport,
        start_server=False,
    )
    try:
        assert isinstance(world, WorldBackend)
        assert "gz-sim-physics-system" in world._sdf_text
        assert world.map_builder is not None
        assert len(world.scene_boxes) >= 4

        world.reset(0.0, 0.0, 0.0)
        # 2D LiDAR hits room wall at x=+4.9
        r = world.laser_ranges(0.0, 0.0, 1, 20.0)
        assert float(r[0]) == pytest.approx(4.9, abs=0.05)

        # Dynamic traffic overrides wall distance across laser, 3D lidar, RGB-D+semantic, range
        world.traffic = _StubTraffic(hit_distance=1.5)
        assert float(world.laser_ranges(0.0, 0.0, 1, 20.0)[0]) == pytest.approx(1.5, abs=1e-3)

        pts, rings = world.lidar_points(-0.1, 0.1, 5, 0.0, 0.0, 1, 20.0)
        assert pts.shape == (5, 3) and rings.shape == (5,)
        assert float(pts[:, 0].min()) == pytest.approx(1.5, abs=0.05)

        color, depth, sem = world.color_depth_semantic()
        assert color.shape == (24, 32, 3)
        assert depth.shape == (24, 32)
        assert sem.shape == (24, 32)
        assert float(depth[12, 16]) == pytest.approx(1.5, abs=0.1)
        assert int(sem[12, 16]) == SEMANTIC_DYNAMIC
        assert np.any(sem == SEMANTIC_GROUND)

        # Topdown & chase
        td = world.render_topdown()
        assert td is not None and td.shape == (64, 64, 3)
        ch = world.render_chase()
        assert ch is not None and ch.shape == (24, 32, 3)

        # Surround (4 cameras) + Panorama
        sur = world.render_surround()
        assert PANORAMA_UUID in sur
        assert sur[PANORAMA_UUID].shape == (32, 64, 3)
        assert len(sur) == 5

        # Stereo
        st = world.stereo_observations()
        assert set(st.keys()) == {"left", "right"}
        assert st["left"].shape == (24, 32, 3)
        assert st["right"].shape == (24, 32, 3)

        # Range
        rng_obs = world.range_observations()
        assert "tof_front" in rng_obs
        assert rng_obs["tof_front"] == pytest.approx(1.5, abs=0.05)

        # Joint states
        world.set_joint_positions({"arm_joint_1": 0.4})
        assert world.joint_states()["arm_joint_1"] == pytest.approx(0.4)
        assert "arm_joint_1" in world.joint_velocities()

        # Step: pose deduplication + traffic sync + diff-cache on second step
        pose_calls_before = len(transport.poses)
        world.step()
        assert transport.steps == [("autosim", 5, True)]
        synced = [p[1] for p in transport.poses[pose_calls_before:]]
        assert "robot" not in synced
        assert "dyn_obs_0" in synced and "dyn_ped_0" in synced

        # Second step with unchanged traffic poses must NOT resend set_pose
        pose_calls_after_first = len(transport.poses)
        world.step()
        assert len(transport.poses) == pose_calls_after_first

        # block_motion prevents moving inside the wall at x=5.0
        world.set_pose(5.0, 0.0, 0.0)
        assert world.pose() == pytest.approx((0.0, 0.0, 0.0))
    finally:
        world.close()
        assert transport.closed is True


def test_gzsim_world_offline_gazebo_native_sensor_subscriptions():
    transport = _StubTransport("gz", native=True)
    world = GzsimWorld(
        camera={"width": 16, "height": 12, "hfov_deg": 90.0},
        map_cfg=None,
        scenario_cfg=None,
        gzsim_cfg={"sensor_source": "gazebo"},
        sensors_cfg={"lidar_3d": {"enabled": True}, "imu": {"enabled": True}},
        transport=transport,
        start_server=False,
    )
    try:
        prefix = "/world/autosim/model/robot"
        assert f"{prefix}/scan" in transport.callbacks
        assert f"{prefix}/points/points" in transport.callbacks
        assert f"{prefix}/rgbd/image" in transport.callbacks
        assert f"{prefix}/rgbd/depth_image" in transport.callbacks
        assert f"{prefix}/imu" in transport.callbacks
        assert f"{prefix}/odometry" in transport.callbacks
        assert f"{prefix}/joint_state" in transport.callbacks

        # 2D LaserScan
        transport.callbacks[f"{prefix}/scan"](SimpleNamespace(ranges=[2.25, 3.5, 4.0, 5.0]))
        assert world.laser_ranges(-1.0, 1.0, 4, 10.0).tolist() == pytest.approx(
            [2.25, 3.5, 4.0, 5.0]
        )

        # 3D PointCloudPacked
        raw_pts = struct.pack("<fff", 1.0, 2.0, 0.5) + struct.pack("<fff", 3.0, -1.0, 0.25)
        pc_msg = SimpleNamespace(
            point_step=12,
            data=raw_pts,
            field=[
                SimpleNamespace(name="x", offset=0),
                SimpleNamespace(name="y", offset=4),
                SimpleNamespace(name="z", offset=8),
            ],
        )
        transport.callbacks[f"{prefix}/points/points"](pc_msg)
        pts, rings = world.lidar_points(-1.0, 1.0, 4, -0.2, 0.2, 2, 10.0)
        assert pts.shape == (2, 3)
        assert pts[0].tolist() == pytest.approx([1.0, 2.0, 0.5])

        # RGB-D
        rgb_arr = np.full((12, 16, 3), 77, dtype=np.uint8)
        depth_arr = np.full((12, 16), 2.5, dtype=np.float32)
        transport.callbacks[f"{prefix}/rgbd/image"](
            SimpleNamespace(width=16, height=12, data=rgb_arr.tobytes())
        )
        transport.callbacks[f"{prefix}/rgbd/depth_image"](
            SimpleNamespace(width=16, height=12, data=depth_arr.tobytes())
        )
        color, depth = world.color_depth()
        assert int(color[0, 0, 0]) == 77
        assert float(depth[0, 0]) == pytest.approx(2.5)

        # IMU + Odometry
        transport.callbacks[f"{prefix}/imu"](
            SimpleNamespace(
                orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
                angular_velocity=SimpleNamespace(x=0.0, y=0.0, z=0.5),
                linear_acceleration=SimpleNamespace(x=0.1, y=0.0, z=9.81),
            )
        )
        transport.callbacks[f"{prefix}/odometry"](
            SimpleNamespace(twist=SimpleNamespace(linear=SimpleNamespace(x=0.4, y=0.0, z=0.0)))
        )
        imu = world.read_imu()
        assert imu is not None
        assert imu["ang_vel"] == pytest.approx((0.0, 0.0, 0.5))
        assert imu["lin_vel"] == pytest.approx((0.4, 0.0, 0.0))

        # JointState from Gazebo
        transport.callbacks[f"{prefix}/joint_state"](
            SimpleNamespace(
                joint=[
                    SimpleNamespace(
                        name="wheel_left",
                        axis1=SimpleNamespace(position=1.2, velocity=0.8),
                    )
                ]
            )
        )
        assert world.joint_states()["wheel_left"] == pytest.approx(1.2)
        assert world.joint_velocities()["wheel_left"] == pytest.approx(0.8)
    finally:
        world.close()


def test_gzsim_3d_slam_ring_decoding_urdf_extrinsics_and_physics_drive():
    from autosim.backends.gzsim.sensors import _parse_pointcloud_packed

    # 1. Explicit UINT16 ring field decoding
    raw_explicit = struct.pack("<fffH", 2.0, 0.0, 0.0, 7) + struct.pack("<fffH", 3.0, 0.0, 0.5, 12)
    msg_explicit = SimpleNamespace(
        point_step=14,
        data=raw_explicit,
        field=[
            SimpleNamespace(name="x", offset=0, datatype=7),
            SimpleNamespace(name="y", offset=4, datatype=7),
            SimpleNamespace(name="z", offset=8, datatype=7),
            SimpleNamespace(name="ring", offset=12, datatype=4),
        ],
    )
    pts_e, rings_e = _parse_pointcloud_packed(msg_explicit)
    assert pts_e.shape == (2, 3)
    assert rings_e.tolist() == pytest.approx([7.0, 12.0])

    # 2. Elevation-angle ring fallback when ring field is absent
    raw_fallback = struct.pack("<fff", 10.0, 0.0, -2.66) + struct.pack("<fff", 10.0, 0.0, 2.66)
    msg_fb = SimpleNamespace(
        point_step=12,
        data=raw_fallback,
        field=[
            SimpleNamespace(name="x", offset=0, datatype=7),
            SimpleNamespace(name="y", offset=4, datatype=7),
            SimpleNamespace(name="z", offset=8, datatype=7),
        ],
    )
    _, rings_fb = _parse_pointcloud_packed(msg_fb, v_min=-0.26, v_max=0.26, v_rings=16)
    assert rings_fb.tolist() == pytest.approx([0.0, 15.0])

    # 3. URDF extrinsic alignment for laser_link + physics_drive 6-DoF odom
    class _StubUrdf:
        movable_joints = ()

        def link_transform(self, frame: str):
            t = np.eye(4, dtype=np.float64)
            if frame == "laser_link":
                t[0, 3] = 0.5  # mounted 0.5 m forward on base_link
                t[2, 3] = 0.25
            return t

    transport = _StubTransport("gz", native=True)
    world = GzsimWorld(
        camera={"width": 16, "height": 12, "hfov_deg": 90.0},
        map_cfg=None,
        scenario_cfg=None,
        gzsim_cfg={"physics_drive": True},
        sensors_cfg={"lidar_2d": {"frame": "laser_link"}},
        path="",
        base_link_height=0.05,
        transport=transport,
        start_server=False,
    )
    try:
        assert world.dynamic_base is True
        assert "<static>false</static>" in world._sdf_text
        assert "gz-sim-diff-drive-system" in world._sdf_text

        # Attach stub URDF and clear mount cache to verify shifted laser origin
        world.sensors.urdf = _StubUrdf()
        world.sensors._mount_cache.clear()
        assert world.lidar_mount() == pytest.approx((0.5, 0.0, 0.30))
        # Default room wall at x=+5.0 (thickness 0.1 -> inner face 4.95);
        # laser at x=+0.5 should measure 4.45 m
        world.reset(0.0, 0.0, 0.0)
        r = world.laser_ranges(0.0, 0.0, 1, 20.0)
        assert float(r[0]) == pytest.approx(4.45, abs=0.05)

        # Forward cmd_vel -> Twist and read back 6-DoF odometry pose on step()
        world.set_cmd_vel(0.6, -0.25)
        assert transport.twists[-1] == ("/model/robot/cmd_vel", 0.6, 0.0, -0.25)

        odom_topic = "/world/autosim/model/robot/odometry"
        assert odom_topic in transport.callbacks
        half_yaw = 0.5 * 0.5
        transport.callbacks[odom_topic](
            SimpleNamespace(
                pose=SimpleNamespace(
                    position=SimpleNamespace(x=1.25, y=-0.4, z=0.35),
                    orientation=SimpleNamespace(
                        x=0.0, y=0.0, z=math.sin(half_yaw), w=math.cos(half_yaw)
                    ),
                ),
                twist=SimpleNamespace(linear=SimpleNamespace(x=0.6, y=0.0, z=0.0)),
            )
        )
        poses_before = len(transport.poses)
        world.step()
        # In physics_drive mode, step() does not overwrite pose with set_pose
        assert len(transport.poses) == poses_before
        assert world.pose() == pytest.approx((1.25, -0.4, 0.5), abs=1e-5)
        assert world.z == pytest.approx(0.35, abs=1e-5)
    finally:
        world.close()


# ---------------------------------------------------------------------------
# Live Gazebo Sim CLI integration tests
# ---------------------------------------------------------------------------


@requires_gzsim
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


@requires_gzsim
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


@requires_gzsim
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


@requires_gzsim
def test_gzsim_sdf_scene_hits_wall():
    settings = Config.load(ROOT / "config" / "gzsim.yaml")
    data = dict(settings.data)
    habitat = dict(data["habitat"])
    habitat["path"] = str(ROOT / "config" / "gzsim" / "room.sdf")
    habitat["scenario"] = dict(habitat["scenario"])
    habitat["scenario"]["enabled"] = False
    data["habitat"] = habitat

    world = GzsimWorld.from_settings(data)
    try:
        world.set_pose(0.0, 0.0, 0.0)
        ranges = world.laser_ranges(0.0, 0.0, 1, 20.0)
        assert ranges.shape == (1,)
        assert 4.5 <= float(ranges[0]) <= 5.2
    finally:
        world.close()


@requires_gzsim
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
