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

"""Fixed-rate control loop for the sensor–actuator bridge.

Wires :class:`~autosim.runtime.Config`, :class:`~autosim.robot.Robot`,
:class:`~autosim.bridge.Sensors`, a :class:`~autosim.backends.WorldBackend`,
and :class:`~autosim.bridge.bridge.Bridge` into one publish/subscribe cycle.

Backend differences use :func:`~autosim.backends.capability` flags — this module
must not branch on ``habitat.backend`` name strings.

Naming: attributes are nouns (``last_scan``, ``sensor_worker``); methods are
verb phrases (``poll_command``, ``submit_scan``, ``warmup_map``).
"""

from __future__ import annotations

import argparse
import logging
import math
import os
import random
import time
import warnings
from pathlib import Path as FilePath
from typing import Any, Dict, Optional, Tuple

import numpy as np

logger = logging.getLogger(__name__)

from autosim.backends import capability, create_backend
from autosim.bridge.bridge import Bridge
from autosim.bridge.cameras import camera_rig, resolve_surround
from autosim.bridge.clock import Clock
from autosim.bridge.messages import Messages
from autosim.bridge.sensors import Sensors
from autosim.bridge.stitch import PANORAMA_UUID, panorama_spec
from autosim.bridge.chase import chase_body_mount, chase_spec
from autosim.bridge.timing import DelayQueue, SensorTiming
from autosim.bridge.topdown import topdown_spec
from autosim.dataset import DatasetCollector
from autosim.robot import Robot
from autosim.robot.description import load_robot_description
from autosim.robot.policy import PolicyDriver
from autosim.robot.profiles import apply_profile
from autosim.robot.urdf import UrdfModel
from autosim.runtime.instance_lock import InstanceLock, InstanceLockError
from autosim.runtime.health import HealthMonitor
from autosim.runtime.paths import project_root
from autosim.runtime.presets import compose_config, format_catalog
from autosim.runtime.settings import Config
from autosim.runtime.worker import SensorWorker
from autosim.scene import Map
from autosim.scene.world import World

from automsgs.msgs.geometry_msgs.pose_stamped_pb2 import PoseStamped
from automsgs.msgs.geometry_msgs.polygon_stamped_pb2 import PolygonStamped
from automsgs.msgs.geometry_msgs.twist_pb2 import Twist
from automsgs.msgs.geometry_msgs.twist_stamped_pb2 import TwistStamped
from automsgs.msgs.map_msgs.occupancy_grid_pb2 import OccupancyGrid
from automsgs.msgs.nav_msgs.odometry_pb2 import Odometry
from automsgs.msgs.nav_msgs.path_pb2 import Path
from automsgs.msgs.builtin_interfaces.time_pb2 import Time as TimeMsg
from automsgs.msgs.sensor_msgs.camera_info_pb2 import CameraInfo
from automsgs.msgs.sensor_msgs.image_pb2 import Image
from automsgs.msgs.sensor_msgs.imu_pb2 import Imu
from automsgs.msgs.sensor_msgs.joint_state_pb2 import JointState
from automsgs.msgs.trajectory_msgs.joint_trajectory_pb2 import JointTrajectory
from automsgs.msgs.sensor_msgs.laser_scan_pb2 import LaserScan
from automsgs.msgs.sensor_msgs.point_cloud2_pb2 import PointCloud2
from automsgs.msgs.sensor_msgs.range_pb2 import Range
from automsgs.msgs.std_msgs.string_pb2 import String
from automsgs.msgs.tf2_msgs.tf_message_pb2 import TFMessage
from automsgs.msgs.geometry_msgs.transform_stamped_pb2 import TransformStamped
from automsgs.msgs.visualization_msgs.marker_pb2 import Marker
from automsgs.msgs.visualization_msgs.marker_array_pb2 import MarkerArray

# Autolink /tf_static is volatile. Atlas subscribes after AutoSim starts and
# needs the optical chain before the first map→odom publish.
TF_STATIC_REPUBLISH_SEC = 0.05
ROBOT_DESCRIPTION_REPUBLISH_SEC = 1.0
# These publishers hand work to ``SensorWorker``; the worker records the
# completion and latency after the encode/publish actually finishes.
ASYNC_STREAMS = frozenset({"points", "depth_points"})
# After a Habitat GL/ray-cast sample, keep this many plant-only ticks so
# ``cmd_vel`` is applied near ``control_hz`` instead of hitching into the
# next camera/lidar frame on the same thread.
HEAVY_SENSOR_COOLDOWN_TICKS = 3


def cmd_vel_message_type(robot_cfg: Dict[str, Any]) -> Any:
    """Protobuf type for ``cmd_vel`` selected by ``robot.cmd_vel_type``.

    ``twist`` accepts a bare ``geometry_msgs/Twist`` (ROS 1 style, and what
    most Nav2-adjacent controllers publish); ``twist_stamped`` is the ROS 2
    default. The autolink reader is typed, so the choice must match the
    publisher or every command is dropped.

    Args:
        robot_cfg: ``habitat.robot`` mapping.

    Returns:
        :class:`Twist` or :class:`TwistStamped`.
    """
    kind = str(robot_cfg.get("cmd_vel_type") or "twist_stamped").strip().lower()
    return Twist if kind == "twist" else TwistStamped


class Runner:
    """Sensor–actuator bridge driven at ``control_hz``."""

    def __init__(
        self,
        settings: Config,
        max_steps: Optional[int] = None,
        link: Any = None,
        simulator: Any = None,
    ) -> None:
        """Assemble plant, sensors, and autolink I/O.

        Args:
            settings: Validated :class:`~autosim.runtime.Config`.
            max_steps: Stop after N cycles; ``None`` runs until shutdown.
            link: Injected autolink module (tests); otherwise ``import autolink``.
            simulator: Injected WorldBackend; else built via backend registry.

        Raises:
            ImportError: autolink is missing and ``link`` was not provided.
        """
        self.link = self.resolve_link(link)
        self.settings = settings
        self.max_steps = max_steps
        self.clock = Clock(start_sec=time.time())
        self.apply_settings(settings)
        # Load URDF XML before bind_bridge so the writer is created.
        self.robot_description_xml: Optional[str] = None
        self.robot_description_elapsed = ROBOT_DESCRIPTION_REPUBLISH_SEC
        self.robot_description_published = False
        urdf_rel = str(self.robot_cfg.get("urdf") or "").strip()
        if urdf_rel:
            self.robot_description_xml = load_robot_description(urdf_rel)
        self.assemble_plant(simulator)
        self.bind_bridge()
        self.scan_elapsed = 0.0
        self.points_elapsed = 0.0
        self.camera_elapsed = 0.0
        self.surround_elapsed = {camera.name: 0.0 for camera in self.surround}
        self.topdown_elapsed = 0.0
        self.chase_elapsed = 0.0
        self.depth_points_elapsed = 0.0
        self.inertial_elapsed = 0.0
        self.map_elapsed = 0.0
        self.map_published = False
        self.map_cloud_msg: Optional[Any] = None
        self.map_builder: Optional[Any] = None
        # Accumulated /odom poses for optional Path (nav_msgs) trajectory.
        self.odom_path_poses: list[Tuple[float, float, float, Tuple[int, int]]] = []
        self.odom_path_last: Optional[Tuple[float, float]] = None
        self.last_scan: Optional[Any] = None
        self.last_rgb: Optional[Any] = None
        self.last_action: Tuple[float, float] = (0.0, 0.0)
        self.policy_driver: Optional[PolicyDriver] = PolicyDriver.create_when_enabled(
            self.settings["habitat"]
        )
        self.dataset: Optional[DatasetCollector] = DatasetCollector.create_when_enabled(
            self.settings["habitat"]
        )
        self.warmup_map()
        # Worker for protobuf encoding + bridge publish only.
        # All Habitat GL/ray-cast calls remain on the main thread.
        self.health = HealthMonitor()
        self.sensor_worker = SensorWorker(self.health)
        # ``/autosim/status`` reports the counters above.
        self.status_elapsed = 0.0
        # Named joint commands: last target per joint plus the arrival time, so
        # a dropped publisher can be released instead of holding a pose forever.
        self.joint_targets: Dict[str, float] = {}
        self.joint_command_stamp: Optional[float] = None
        self.joint_trajectory: Any = None
        self.joint_trajectory_start: Optional[float] = None
        self.gripper_trajectory: Any = None
        self.gripper_trajectory_start: Optional[float] = None
        # Auto-grounding re-measures the rendered bounding box after joint
        # changes; ``None`` means the configured ``root_height`` still applies.
        self.grounding_cfg = dict(self.robot_cfg.get("grounding") or {})
        self.grounding_elapsed = 0.0
        self.ground_height_m: Optional[float] = None
        self.heavy_sensor_cooldown = 0
        self.heavy_sensor_cooldown_ticks = HEAVY_SENSOR_COOLDOWN_TICKS
        # Habitat serialize: after lidar, give camera the next heavy slot so
        # equal-rate lidar+RGB-D does not starve /camera/*/image_raw.
        self._prefer_camera_next = False
        self._set_pose_infer_supported: Optional[bool] = None
        self.log_session()

    def log_session(self) -> None:
        """Log backend / mode / scene / robot / enabled sensors once at startup."""
        habitat = self.settings["habitat"]
        mode = self.mode if self.mode in ("nav", "slam") else "nav"
        mode_label = "nav (导航)" if mode == "nav" else "slam (建图/定位)"
        scene_path = str(habitat.get("path") or "").strip()
        if scene_path:
            scene = FilePath(scene_path).stem or scene_path
        else:
            scenario = habitat.get("scenario") or {}
            scene = "empty" if scenario.get("enabled") else "(none)"
        robot = str(
            self.robot_cfg.get("profile")
            or FilePath(str(self.robot_cfg.get("urdf") or "")).stem
            or "(none)"
        )
        enabled: list[str] = []
        for name, block in (self.sensors_block or {}).items():
            if not isinstance(block, dict):
                continue
            if "enabled" in block and bool(block.get("enabled")):
                enabled.append(str(name))
        sensors = ", ".join(enabled) if enabled else "(none)"
        # Mode first and alone so it cannot be missed in the startup scroll.
        logger.info("mode=%s", mode_label)
        logger.info(
            "session backend=%s scene=%s robot=%s sensors=[%s]",
            self.backend,
            scene,
            robot,
            sensors,
        )

    @staticmethod
    def resolve_link(link: Any) -> Any:
        """Return ``link`` or import the autolink package.

        Args:
            link: Optional pre-bound autolink module.

        Returns:
            Usable autolink module.

        Raises:
            ImportError: Package not installed.
        """
        if link is not None:
            return link
        try:
            import autolink as resolved
        except ImportError as exc:
            raise ImportError("autolink Python package is required") from exc
        return resolved

    def apply_settings(self, settings: Config) -> None:
        """Cache nested habitat robot and sensor blocks.

        Args:
            settings: Loaded configuration.
        """
        habitat = settings["habitat"]
        # Kept for diagnostics / logs only — behaviour uses backend capabilities.
        self.backend = str(habitat.get("backend", "habitat")).strip().lower()
        sensors = habitat["sensors"]
        self.robot_cfg = apply_profile(habitat["robot"])
        self.lidar_2d = sensors["lidar_2d"]
        self.lidar_3d = sensors["lidar_3d"]
        self.camera = sensors["camera"]
        self.sensors_block = sensors
        # Perception streams can be held to mimic driver latency; odom, TF and
        # joint state stay on the control tick so pose and twist never disagree.
        self.timings = {
            name: SensorTiming.from_block(sensors.get(name), f"habitat.sensors.{name}")
            for name in ("camera", "stereo", "lidar_2d", "lidar_3d", "imu", "range")
        }
        self.delay_queue = DelayQueue()
        self.timing_rng = random.Random(int(sensors.get("timing_seed", 0) or 0))
        # Resolved in assemble_plant once WorldBackend capabilities are known.
        self.surround: tuple = ()
        self.panorama = None
        self.topdown = topdown_spec(sensors)
        self.chase = chase_spec(sensors)
        self.imu = sensors["imu"]
        self.odom = sensors["odom"]
        self.spawn = habitat["spawn"]
        self.map_cfg = habitat.get("map") or {"enabled": False}
        self.scenario_cfg = habitat.get("scenario") or {"enabled": False}
        self.tf_cfg = dict(self.robot_cfg.get("tf") or {"enabled": False})
        self.clock_cfg = self.robot_cfg.get("clock") or {"enabled": False}
        self.footprint = self.robot_cfg.get("footprint") or {"enabled": False}
        self.status_cfg = dict(self.robot_cfg.get("status") or {})
        self.tf_static_elapsed = TF_STATIC_REPUBLISH_SEC
        # slam: localization owns map→odom and OccupancyGrid ``/map``.
        # nav: autosim also publishes drift-corrected map→odom.
        # ``map.publish`` still controls GT ``/overall/map`` (and ``/map`` in nav).
        mode = str(habitat.get("mode", "nav")).strip().lower()
        self.mode = mode if mode in ("slam", "nav") else "nav"
        self.odom = dict(self.odom)
        if isinstance(self.footprint, dict):
            self.footprint = dict(self.footprint)
        self.map_publish = bool(self.map_cfg.get("publish", True))
        # slam: localization owns map→odom and OccupancyGrid ``/map`` — never
        # publish either here or Autoviz Fixed Frame=map fights the localizer
        # (initial pose / laser / robot TF split). Use Fixed Frame=odom until
        # Atlas/Argus/Cartographer starts. nav: drift-corrected map→odom + GT /map.
        if self.mode == "slam":
            self.tf_cfg["publish_map_odom"] = False
            self.map_grid_publish = False
        else:
            self.tf_cfg["publish_map_odom"] = True
            self.map_grid_publish = bool(self.map_publish)

    def assemble_plant(self, simulator: Any = None) -> None:
        """Construct robot, WorldBackend, and sensor sampler.

        Args:
            simulator: Optional injected backend; otherwise ``create_backend``.
        """
        imu_noise = self.imu.get("noise") or {}
        self.robot = Robot(
            max_linear=self.robot_cfg["max_linear"],
            max_angular=self.robot_cfg["max_angular"],
            watchdog_sec=self.robot_cfg["watchdog_sec"],
            odometry_noise=float(self.odom.get("noise", 0.0)),
            gyro_noise=float(imu_noise.get("gyro", 0.0)),
            accel_noise=float(imu_noise.get("accel", 0.0)),
            gyro_bias=float(imu_noise.get("gyro_bias", 0.0)),
            accel_bias=float(imu_noise.get("accel_bias", 0.0)),
            gravity=float(self.imu.get("gravity", Robot.GRAVITY)),
            wheel_separation=float(self.robot_cfg.get("wheel_separation", 0.5)),
            max_linear_accel=float(self.robot_cfg.get("max_linear_accel", 0.8)),
            max_linear_decel=float(self.robot_cfg.get("max_linear_decel", 1.2)),
            max_angular_accel=float(self.robot_cfg.get("max_angular_accel", 2.0)),
            x=float(self.spawn[0]),
            y=float(self.spawn[1]),
            yaw=float(self.spawn[2]),
        )
        self.simulator = (
            simulator if simulator is not None else create_backend(self.settings.data)
        )
        self.resolve_camera_rig()
        # Habitat open() already snapped/relocated. Resetting to YAML spawn
        # (usually [0,0,0]) puts every MP3D scene back inside a wall/void and
        # Cartographer waits forever on inf-only /scan.
        if getattr(self.simulator, "session", None) is None:
            self.simulator.reset(*self.robot.pose())
        snap = getattr(self.simulator, "snap_to_navmesh", None)
        if callable(snap):
            snap()
        ensure = getattr(self.simulator, "ensure_semantic_spawn", None)
        if callable(ensure):
            ensure()
        lidar_spawn = getattr(self.simulator, "ensure_lidar_spawn", None)
        if callable(lidar_spawn):
            lidar_spawn()
        # Re-ground after semantic/lidar relocate so any scene keeps the agent on floor.
        if callable(snap):
            snap()
        self.robot.teleport(*self.simulator.pose())
        cam_noise = self.camera.get("noise") or {}
        self.sensors = Sensors(
            angle_min=self.lidar_2d["angle_min"],
            angle_max=self.lidar_2d["angle_max"],
            num_beams=self.lidar_2d["num_beams"],
            range_min=self.lidar_2d["range_min"],
            range_max=self.lidar_2d["range_max"],
            noise=float(self.lidar_2d.get("noise", 0.0)),
            depth_noise=float(cam_noise.get("depth", 0.0)),
            lidar_3d=self.lidar_3d,
        )
        self.robot.reset_inertial(yaw=self.robot.pose()[2], t=0.0)
        grid = getattr(self.simulator, "scenario_grid", None)
        if grid is None and getattr(self.simulator, "map_builder", None) is not None:
            grid = getattr(self.simulator.map_builder, "grid", None)
        self.world = World.from_block(
            self.settings["habitat"].get("scenario"),
            grid,
        )
        self.traffic = self.world.traffic
        self.simulator.traffic = self.traffic
        bind_nav = getattr(self.simulator, "bind_traffic_navmesh", None)
        if callable(bind_nav):
            bind_nav(self.traffic)
        home = self.robot_cfg.get("joint_positions") or {}
        setter = getattr(self.simulator, "set_joint_positions", None)
        if home and callable(setter):
            try:
                setter({str(name): float(value) for name, value in home.items()})
            except (TypeError, ValueError, RuntimeError) as exc:
                logger.warning("initial joint_positions rejected: %s", exc)
        ped = self.traffic.pedestrian
        if ped is not None and int(getattr(ped, "position", np.zeros((0, 2))).shape[0]) > 0:
            field = self.world.field
            logger.info(
                "world pedestrians=%d field=%s arena=%s navmesh=%s",
                int(ped.position.shape[0]),
                "yes" if field is not None else "no",
                "yes" if ped.arena is not None else "no",
                "yes" if getattr(ped, "pathfinder", None) is not None else "no",
            )
        self.urdf_for_footprint = self.footprint_urdf()

    def resolve_camera_rig(self) -> None:
        """Enable surround / panorama only when the backend supports them."""
        sensors = getattr(self, "sensors_block", None) or {}
        try:
            camera_urdf = UrdfModel.load(str(self.robot_cfg.get("urdf") or ""))
        except (FileNotFoundError, ValueError):
            camera_urdf = None
        if capability(self.simulator, "surround"):
            self.surround = resolve_surround(camera_rig(sensors), urdf=camera_urdf)
        else:
            self.surround = ()
        self.panorama = (
            panorama_spec(sensors) if capability(self.simulator, "panorama") else None
        )

    def warmup_map(self) -> None:
        """Warm occupancy / cloud map for nav publish and laser clipping."""
        if not self.map_cfg.get("enabled", False):
            return
        # Backends that own a procedural / floorplan map expose map_builder.
        built = getattr(self.simulator, "map_builder", None)
        if built is not None:
            self.map_builder = built
            if getattr(built, "grid", None) is not None:
                self.world = World.from_block(self.scenario_cfg, built.grid)
                self.traffic = self.world.traffic
                self.simulator.traffic = self.traffic
                bind_nav = getattr(self.simulator, "bind_traffic_navmesh", None)
                if callable(bind_nav):
                    bind_nav(self.traffic)
                # Traffic was rebuilt after bind_bridge — re-attach HuNav.
                self.rebind_hunav_after_traffic()
            return
        if not capability(self.simulator, "navmesh_map_sample"):
            return
        self.map_builder = Map(self.map_cfg)
        self.simulator.map_builder = self.map_builder
        try:
            self.map_builder.sample(self.simulator, self.map_sample_origin())
        except Exception as exc:
            warnings.warn(
                f"autosim occupancy warmup failed (laser wall-clip disabled): {exc!r}",
                stacklevel=2,
            )
            return
        # Bind navmesh occupancy onto Traffic so pedestrians skirt walls
        # (without this, Habitat GLB scenes have no Field and walkers clip).
        packed = getattr(self.map_builder, "cached_grid", None)
        if packed is not None:
            self.world.rebind(packed)
            self.simulator.traffic = self.traffic
            bind_nav = getattr(self.simulator, "bind_traffic_navmesh", None)
            if callable(bind_nav):
                bind_nav(self.traffic)
            self.rebind_hunav_after_traffic()
            ped = self.traffic.pedestrian
            if ped is not None and int(getattr(ped, "position", np.zeros((0, 2))).shape[0]) > 0:
                logger.info(
                    "navmesh field bound for pedestrians=%d grid=%sx%s navmesh=%s",
                    int(ped.position.shape[0]),
                    packed[4],
                    packed[5],
                    "yes" if getattr(ped, "pathfinder", None) is not None else "no",
                )

    def rebind_hunav_after_traffic(self) -> None:
        """Refresh HuNav service / manager after ``World`` / Traffic recreate."""
        hunav_cfg = (self.settings.data.get("habitat") or {}).get("hunav") or {}
        if not isinstance(hunav_cfg, dict):
            hunav_cfg = {}
        ped = getattr(getattr(self, "traffic", None), "pedestrian", None)
        engine = getattr(self, "hunav_engine", None)
        if engine is not None and ped is not None:
            engine.pedestrian = ped
            engine.settings = dict(ped.settings)
        host = getattr(self, "hunav_host", None)
        if host is not None and ped is not None:
            host.engine.pedestrian = ped
            host.engine.settings = dict(ped.settings)
        if getattr(self.simulator, "hunav_manager", None) is not None:
            self.simulator.hunav_manager = None
            self.simulator.hunav_own_motion = False
        self.bind_hunav_manager(hunav_cfg)

    def message_types(self) -> Dict[str, Any]:
        """Build logical-key → protobuf type map for enabled streams.

        Returns:
            Writer/reader type dictionary for :class:`~autosim.bridge.Bridge`.
        """
        types: Dict[str, Any] = {"cmd_vel": cmd_vel_message_type(self.robot_cfg)}
        if self.odom.get("enabled", True):
            types["odom"] = Odometry
            if str(self.odom.get("path_channel") or "").strip():
                types["odom_path"] = Path
        if self.lidar_2d["enabled"]:
            types["scan"] = LaserScan
        if self.lidar_3d["enabled"]:
            types["points"] = PointCloud2
        depth_points_channel = str(
            self.camera.get("depth_points_channel") or ""
        ).strip()
        fov_marker_channel = str(self.camera.get("fov_marker_channel") or "").strip()
        if self.camera.get("enabled", False):
            types["rgb"] = Image
            types["depth"] = Image
            types["camera_info"] = CameraInfo
            if depth_points_channel:
                types["depth_points"] = PointCloud2
            if fov_marker_channel:
                types["fov_marker"] = Marker
            if self.camera.get("semantic_enabled", False) and str(
                self.camera.get("semantic_channel") or ""
            ).strip():
                types["semantic"] = Image
            if str(self.camera.get("semantic_ids_channel") or "").strip():
                types["semantic_ids"] = Image
        elif depth_points_channel:
            # Fake / Isaac: depth cloud without publishing RGB-D images.
            types["depth_points"] = PointCloud2
            if fov_marker_channel:
                types["fov_marker"] = Marker
        for camera in self.surround:
            types[camera.rgb_key] = Image
            types[camera.info_key] = CameraInfo
        from autosim.bridge.stereo import stereo_cameras

        for camera in stereo_cameras(self.sensors_block):
            types[camera['rgb_key']] = Image
            types[camera['info_key']] = CameraInfo
        from autosim.bridge.range import range_sensors

        for index, _spec in enumerate(range_sensors(self.sensors_block)):
            types[f'range_{index}'] = Range
        if self.panorama is not None:
            types["surround_panorama"] = Image
        if self.topdown is not None:
            types["topdown_rgb"] = Image
            types["topdown_info"] = CameraInfo
        if self.chase is not None:
            types["chase_rgb"] = Image
            types["chase_info"] = CameraInfo
        if self.imu.get("enabled", False):
            types["imu"] = Imu
        joint_cfg = (self.settings.data.get("habitat") or {}).get("sensors", {}).get(
            "joint_states"
        ) or {}
        if isinstance(joint_cfg, dict) and joint_cfg.get("enabled", False):
            types["joint_states"] = JointState
        if (self.robot_cfg.get("joint_command") or {}).get("enabled", False):
            types["joint_command"] = JointState
        if (self.robot_cfg.get("joint_trajectory") or {}).get("enabled", False):
            types["joint_trajectory"] = JointTrajectory
        if (self.robot_cfg.get("gripper_trajectory") or {}).get("enabled", False):
            types["gripper_trajectory"] = JointTrajectory
        types["object_pose"] = TransformStamped
        if self.robot_cfg["truth"]["enabled"]:
            types["gt_pose"] = PoseStamped
            if str(
                self.robot_cfg["truth"].get("odometry_channel") or ""
            ).strip():
                types["gt_odom"] = Odometry
        if self.footprint.get("enabled", False):
            types["footprint"] = PolygonStamped
        if self.map_cfg.get("enabled", False) and self.map_publish:
            if str((self.map_cfg.get("ply") or {}).get("channel") or "").strip():
                types["map_cloud"] = PointCloud2
            if getattr(self, "map_grid_publish", True):
                types["map_grid"] = OccupancyGrid
        if self.tf_cfg.get("enabled", False):
            types["tf"] = TFMessage
            types["tf_static"] = TFMessage
        if self.clock_cfg.get("enabled", False):
            types["clock"] = TimeMsg
        if self.robot_description_xml and str(
            self.robot_cfg.get("urdf") or ""
        ).strip():
            types["robot_description"] = String
        obstacle_cfg = (self.scenario_cfg or {}).get("obstacle") or {}
        if isinstance(obstacle_cfg, dict) and obstacle_cfg.get("enabled", False):
            types["dynamic_obstacles"] = MarkerArray
        habitat_cfg = self.settings.data.get("habitat") or {}
        if any(
            str(((habitat_cfg.get(k) or {}).get("scene_markers_channel")) or "").strip()
            for k in ("mujoco", "gzsim")
        ):
            types["scene_markers"] = MarkerArray
        goal_follow = (self.settings.data.get("habitat") or {}).get("goal_follow") or {}
        if isinstance(goal_follow, dict) and goal_follow.get("enabled", False):
            types["goal_pose"] = PoseStamped
            types["plan"] = Path
        hunav_cfg = (self.settings.data.get("habitat") or {}).get("hunav")
        if isinstance(hunav_cfg, dict) and hunav_cfg.get("publish_agents", True):
            try:
                from automsgs.msgs.nav_msgs import agents_pb2

                types["hunav_agents"] = agents_pb2.Agents
            except Exception:
                pass
        if self.status_cfg.get("enabled", False):
            try:
                from automsgs.msgs.diagnostic_msgs.diagnostic_array_pb2 import (
                    DiagnosticArray,
                )

                types["status"] = DiagnosticArray
            except ImportError:
                logger.warning(
                    "automsgs has no diagnostic_msgs; /autosim/status disabled"
                )
        return types

    def bind_bridge(self) -> None:
        """Initialize autolink and attach the channel bridge."""
        self.link.init("autosim")
        self.node = self.link.Node("autosim_bridge")
        self.bridge = Bridge(self.node, self.settings.channel_map(), self.message_types())
        self.hunav_host = None
        self.hunav_codec = None
        hunav_cfg = (self.settings.data.get("habitat") or {}).get("hunav") or {}
        if not isinstance(hunav_cfg, dict):
            hunav_cfg = {}
        ped_cfg = (self.scenario_cfg or {}).get("pedestrian") or {}
        self.hunav_engine = None
        if hunav_cfg.get("service", False) or hunav_cfg.get("manager", False):
            try:
                from autosim.scene.hunav.compute import ComputeAgentsEngine

                self.hunav_engine = ComputeAgentsEngine(ped_cfg)
                if getattr(self, "traffic", None) is not None:
                    # Share live Traffic.pedestrian so SFM /scan /agents align.
                    self.hunav_engine.pedestrian = self.traffic.pedestrian
                    self.hunav_engine.settings = dict(self.traffic.pedestrian.settings)
            except Exception as exc:
                logger.warning("HuNav ComputeAgentsEngine not created: %s", exc)
                self.hunav_engine = None
        if hunav_cfg.get("service", False):
            try:
                from autosim.scene.hunav.service import HunavServiceHost

                engine = self.hunav_engine
                if engine is None:
                    from autosim.scene.hunav.compute import ComputeAgentsEngine

                    engine = ComputeAgentsEngine(ped_cfg)
                    if getattr(self, "traffic", None) is not None:
                        engine.pedestrian = self.traffic.pedestrian
                        engine.settings = dict(self.traffic.pedestrian.settings)
                self.hunav_host = HunavServiceHost(
                    self.node,
                    engine,
                    channels=hunav_cfg.get("channels"),
                )
                self.hunav_host.start()
            except Exception as exc:
                logger.warning("HuNav service host not started: %s", exc)
        if hunav_cfg.get("publish_agents", True):
            try:
                from autosim.scene.hunav.codec import AgentCodec

                self.hunav_codec = AgentCodec()
            except Exception:
                self.hunav_codec = None
        self.bind_hunav_manager(hunav_cfg)
        self.goal_follow = None
        try:
            from autosim.bridge.goal_follow import from_settings as bind_goal_follow

            self.goal_follow = bind_goal_follow(
                self.node,
                lambda: self.robot.pose(),
                self.bridge.writers.get("plan"),
                self.settings.data.get("habitat") or {},
            )
        except Exception as exc:
            logger.warning("goal_follow not attached: %s", exc)

    def bind_hunav_manager(self, hunav_cfg: Dict[str, Any]) -> None:
        """Attach Isaac HuNavManager when ``habitat.hunav.manager`` is enabled."""
        if not hunav_cfg.get("manager", False):
            return
        attach = getattr(self.simulator, "attach_hunav", None)
        if not callable(attach):
            logger.warning("hunav.manager ignored: backend has no attach_hunav")
            return
        ped = getattr(getattr(self, "traffic", None), "pedestrian", None)
        if ped is None:
            return
        agents_path = str(hunav_cfg.get("agents") or "").strip()
        if not agents_path:
            agents_path = str(
                (self.scenario_cfg or {}).get("pedestrian", {}).get("agents") or ""
            )
        own_motion = bool(hunav_cfg.get("own_motion", True))
        client = None
        if hunav_cfg.get("remote_compute", False):
            try:
                from autosim.scene.hunav.client import create_compute_agents_client

                channel = str(
                    (hunav_cfg.get("channels") or {}).get(
                        "compute_agents", "/compute_agents"
                    )
                )
                client = create_compute_agents_client(self.node, channel)
            except Exception as exc:
                logger.warning("hunav remote client failed: %s", exc)

        def robot_pose() -> Tuple[float, float, float, float, float, float]:
            x, y, yaw = self.robot.pose()
            linear, angular = self.robot.velocity()
            # Body-frame linear → map-frame vx/vy for HuNav robot Agent.
            vx = float(linear) * math.cos(float(yaw))
            vy = float(linear) * math.sin(float(yaw))
            return (float(x), float(y), float(yaw), vx, vy, float(angular))

        try:
            attach(
                pedestrian=ped,
                config_file=agents_path,
                own_motion=own_motion,
                compute_client=client,
                engine=getattr(self, "hunav_engine", None),
                robot_pose_fn=robot_pose,
                dt=1.0 / float(self.robot_cfg.get("control_hz", 50.0)),
            )
            if own_motion and getattr(self, "traffic", None) is not None:
                self.traffic.skip_pedestrian_step = True
        except Exception as exc:
            logger.warning("HuNavManager attach failed: %s", exc)

    def publish_hunav_agents(self, stamp: Tuple[int, int]) -> None:
        """Publish ``/hunav/agents`` (HuNav Agents snapshot) when enabled."""
        codec = getattr(self, "hunav_codec", None)
        if codec is None or not codec.available:
            return
        if "hunav_agents" not in self.bridge.writers:
            return
        ped = getattr(getattr(self, "traffic", None), "pedestrian", None)
        if ped is None or int(ped.position.shape[0]) == 0:
            return
        try:
            msg = codec.pack_agents(ped, stamp=stamp, frame_id="map")
            self.bridge.publish("hunav_agents", msg)
        except Exception as exc:
            logger.debug("publish_hunav_agents failed: %s", exc)

    def run(self) -> None:
        """Spin at ``control_hz`` until shutdown or ``max_steps``.

        Always closes the simulator and calls ``link.shutdown()`` on exit.
        Integration uses the real elapsed dt so TF/odom match ``cmd_vel`` even
        when a slow Habitat/camera tick overruns the nominal period.
        """
        # Scene / backend init can take seconds after Clock was constructed.
        # Re-anchor so /odom Header.stamp tracks wall time like Teleop cmd_vel.
        self.clock.resync(time.time())
        mode = self.mode if self.mode in ("nav", "slam") else "nav"
        logger.info(
            "running mode=%s",
            "nav (导航)" if mode == "nav" else "slam (建图/定位)",
        )
        period = 1.0 / float(self.robot_cfg["control_hz"])
        last = time.perf_counter() - period
        steps = 0
        self.sensor_worker.start()
        interrupted = False
        try:
            while not self.link.is_shutdown():
                now = time.perf_counter()
                elapsed = now - last
                last = now
                # On schedule (and in tests that stub sleep) keep the nominal
                # period so sensor timers and cmd_vel stay aligned. After a
                # Habitat/camera overrun, integrate the real elapsed time so
                # TF/odom still match the commanded twist.
                if elapsed > period:
                    dt = min(elapsed, 0.25)
                else:
                    dt = period
                cycle_start = time.perf_counter()
                self.cycle(dt)
                self.health.record_cycle(
                    (time.perf_counter() - cycle_start) * 1000.0,
                    period * 1000.0,
                )
                steps += 1
                if self.max_steps is not None and steps >= self.max_steps:
                    break
                remaining = period - (time.perf_counter() - now)
                if remaining > 0.0:
                    time.sleep(remaining)
        except KeyboardInterrupt:
            interrupted = True
            logger.info("interrupted")
        finally:
            self.sensor_worker.stop()
            host = getattr(self, "hunav_host", None)
            if host is not None:
                try:
                    host.stop()
                except Exception:
                    pass
            if self.dataset is not None:
                try:
                    self.dataset.close()
                except Exception:
                    pass
            if self.simulator is not None:
                try:
                    self.simulator.close()
                except Exception:
                    pass
            try:
                self.link.shutdown()
            except Exception:
                pass
            if interrupted:
                # Reap wrappers / teleop / orphans after local cleanup.
                self._stop_all_autosim()

    @staticmethod
    def _stop_all_autosim() -> None:
        """SIGTERM/KILL every other autosim / teleop process."""
        try:
            from autosim.runtime.process import stop_all_autosim

            stop_all_autosim(exclude=(os.getpid(),))
        except Exception as exc:
            logger.warning("failed to stop sibling autosim processes: %s", exc)

    def cycle(self, dt: float) -> None:
        """Execute one control period.

        Physics, TF, and odometry always run on this thread so ``cmd_vel``
        stays smooth. Habitat GL/ray-cast cannot leave the session thread, so
        camera and lidar sampling still happen here — at most one expensive
        sensor per period, then several plant-only ticks so teleop is not
        queued behind back-to-back 3D clouds.

        Args:
            dt: Period length in seconds (``1 / control_hz``).
        """
        self.poll_command(dt)
        goal_follow = getattr(self, "goal_follow", None)
        if goal_follow is not None:
            try:
                goal_follow.poll()
            except Exception as exc:
                logger.debug("goal_follow poll: %s", exc)
        self.poll_joint_command()
        self.poll_joint_trajectory()
        self.poll_gripper_trajectory()
        self.poll_object_pose()
        self.update_grounding(dt)
        infer_sensors = self.heavy_sample_pending(dt)
        drive_wheels = getattr(self.simulator, "drive_wheels", None)
        wheeled = callable(drive_wheels) and getattr(self.simulator, "wheeled", None)
        dynamic = bool(getattr(self.simulator, "dynamic_base", False))
        if wheeled:
            # Differential-drive PhysX: plant integrates cmd, wheels get twist.
            x, y, yaw = self.robot.step(dt=dt, t=self.clock.now() + dt)
            linear, angular = self.robot.velocity()
            try:
                drive_wheels(float(linear), float(angular))
            except Exception:
                self.apply_simulator_pose(x, y, yaw, infer_sensors=infer_sensors)
            self.world.step(dt, robot=(float(x), float(y), float(yaw)))
            self.simulator.step()
            # Prefer measured pose when available; else keep plant.
            sx, sy, syaw = self.simulator.pose()
            if math.hypot(sx - x, sy - y) < 2.0:
                x, y, yaw = float(sx), float(sy), float(syaw)
                heading = self.robot.wrap_yaw(float(yaw))
                self.robot.x = self.robot.odometry_x = float(x)
                self.robot.y = self.robot.odometry_y = float(y)
                self.robot.yaw = self.robot.odometry_yaw = heading
            else:
                self.apply_simulator_pose(x, y, yaw, infer_sensors=infer_sensors)
        elif dynamic:
            # Contact plant skips Robot.step(), so velocity() stays 0. VMC and
            # IK must track the last /cmd_vel command (FollowPath / policy).
            v = float(getattr(self.robot, "cmd_linear", 0.0))
            w = float(getattr(self.robot, "cmd_angular", 0.0))
            set_cmd = getattr(self.simulator, "set_cmd_vel", None)
            if callable(set_cmd):
                set_cmd(v, w)
            gait = getattr(self.simulator, "drive_gait", None)
            if callable(gait):
                try:
                    gait(
                        v,
                        w,
                        dt,
                        manual_joints=self.joint_targets,
                    )
                except (RuntimeError, TypeError, ValueError) as exc:
                    logger.debug("drive_gait failed: %s", exc)
            self.world.step(dt, robot=self.simulator.pose())
            self.simulator.step()
            x, y, yaw = self.simulator.pose()
            heading = self.robot.wrap_yaw(float(yaw))
            self.robot.x = self.robot.odometry_x = float(x)
            self.robot.y = self.robot.odometry_y = float(y)
            self.robot.yaw = self.robot.odometry_yaw = heading
        else:
            start_x, start_y, _ = self.robot.pose()
            x, y, yaw = self.robot.step(dt=dt, t=self.clock.now() + dt)
            constrain = getattr(self.simulator, "constrain_motion", None)
            if callable(constrain):
                x, y = constrain(start_x, start_y, x, y)
                self.robot.x = float(x)
                self.robot.y = float(y)
                self.robot.odometry_x = float(x)
                self.robot.odometry_y = float(y)
            # SLAM: keep wheel odom glued to GT so Habitat laser rays (cast at GT)
            # match odom→the URDF root TF used by localization / Autoviz.
            # Noisy odom with GT-cast scans rotates /scan on the map.
            if self.mode == "slam":
                self.robot.odometry_x = float(x)
                self.robot.odometry_y = float(y)
                self.robot.odometry_yaw = float(yaw)
            self.apply_simulator_pose(x, y, yaw, infer_sensors=infer_sensors)
            spin = getattr(self.simulator, "spin_wheels", None)
            if callable(spin):
                # Differential-drive URDF: roll the wheels, or the body slides
                # across the floor with frozen wheels.
                v, w = self.robot.velocity()
                spin(float(v), float(w), dt)
            # Legged URDFs (Unitree G1 / Go2): drive a visual gait from the
            # measured velocity so the legs follow /cmd_vel. Joints owned by
            # /joint_commands keep manual priority.
            gait = getattr(self.simulator, "drive_gait", None)
            if callable(gait):
                v, w = self.robot.velocity()
                try:
                    gait(
                        float(v), float(w), dt,
                        manual_joints=self.joint_targets,
                    )
                except (RuntimeError, TypeError, ValueError) as exc:
                    logger.debug("drive_gait failed: %s", exc)
            # Step world before USD sync so pedestrians/obstacles draw at the
            # current pose (IsaacWorld.step → people.sync / HuNavManager).
            self.world.step(dt, robot=(float(x), float(y), float(yaw)))
            self.simulator.step()
        self.clock.tick(dt)
        stamp = self.clock.stamp()
        # Frames held by a sensor latency model reach the bridge here, still
        # carrying the stamp from the cycle that captured them.
        self.flush_delayed()
        # HuNavManager: SFM (+ USD People) after plant/world; stamp matches TF.
        step_hunav = getattr(self.simulator, "step_hunav", None)
        if callable(step_hunav) and getattr(self.simulator, "hunav_manager", None):
            try:
                step_hunav(dt, stamp=stamp)
            except Exception as exc:
                logger.debug("step_hunav failed: %s", exc)
        linear, angular = self.robot.velocity()
        # Do not fast-forward sensor due-ness after a hitch, or lidar+camera
        # all fire on the next tick and hitch again.
        self.advance_timers(min(dt, 0.05))
        self.emit("odom", self.publish_odometry, x, y, yaw, linear, angular, stamp)
        # Pass full sim ``dt`` (not the capped timer step) so hitch intervals
        # still fill /imu at rate_hz — lightning rejects IMU Δt > 0.1 s.
        self.emit("imu", self.publish_imu, yaw, linear, stamp, dt)
        self.emit("joint_states", self.publish_joint_states, stamp)
        # Kinematic joints only move when commanded; re-apply the held pose so
        # the finite-difference velocity decays to zero on the next tick.
        hold = getattr(self.simulator, "hold_joint_positions", None)
        if callable(hold):
            hold()
        self.emit("truth", self.publish_truth, stamp)
        self.emit("footprint", self.publish_footprint, stamp)
        self.emit("tf", self.publish_tf, stamp)
        self.emit("clock", self.publish_clock, stamp)
        self.emit("robot_description", self.publish_robot_description, stamp)
        self.emit("dynamic_obstacles", self.publish_dynamic_obstacles, stamp)
        self.emit("scene_markers", self.publish_scene_markers, stamp)
        self.emit("stereo", self.publish_stereo, stamp)
        self.emit("range", self.publish_range, stamp)
        self.emit("hunav_agents", self.publish_hunav_agents, stamp)
        # Occupancy / PLY map is static; never block teleop after first sample.
        self.emit("map", self.submit_map, stamp)
        # Habitat: serialize heavy GL samples so TF and image do not hitch.
        # Isaac (serialize_sensors=False): lidar is cheap CPU cast — never starve
        # RGB when /scan is also due, or Autoviz looks frozen under teleop.
        serialize = capability(self.simulator, "serialize_sensors", True)
        skip_heavy = serialize and self.heavy_sensor_cooldown > 0
        lidar_due = self.scan_is_due() or self.cloud_is_due()
        camera_due = self.camera_is_due()
        if skip_heavy:
            self.heavy_sensor_cooldown -= 1
        elif serialize:
            # Equal-rate lidar+camera: always picking lidar starves RGB-D (depth
            # echo empty while /scan and chase keep publishing). Alternate.
            take_camera = camera_due and (
                not lidar_due or self._prefer_camera_next
            )
            if lidar_due and not take_camera:
                self.emit("scan", self.submit_scan, stamp)
                self.emit("points", self.submit_cloud, stamp)
                self._prefer_camera_next = True
            else:
                self.emit("camera", self.submit_camera, stamp)
                # Depth cloud without RGB (fake) when camera.enabled is false.
                self.emit("depth_points", self.submit_depth_points_only, stamp)
                if camera_due:
                    self._prefer_camera_next = False
        else:
            if lidar_due:
                self.emit("scan", self.submit_scan, stamp)
                self.emit("points", self.submit_cloud, stamp)
            self.emit("camera", self.submit_camera, stamp)
            # Depth cloud without RGB (fake) when camera.enabled is false.
            self.emit("depth_points", self.submit_depth_points_only, stamp)
        if not skip_heavy:
            self.emit("surround", self.submit_surround, stamp)
            self.emit("chase", self.submit_chase, stamp)
        # Top-down is the second Autoviz image dock; do not let lidar/RGB
        # cooldown starve /camera/topdown/image_raw into a blank panel.
        self.emit("topdown", self.submit_topdown, stamp)
        self.emit("dataset", self.record_dataset_frame, stamp, dt)
        if self.status_cfg.get("enabled", False):
            rate = float(self.status_cfg.get("rate_hz", 1.0) or 1.0)
            self.status_elapsed += dt
            if self.status_elapsed >= 1.0 / max(rate, 1e-3):
                self.status_elapsed = 0.0
                self.emit("status", self.publish_status, stamp)

    def record_dataset_frame(self, stamp: Tuple[int, int], dt: float) -> None:
        """Append an imitation-learning frame when ``habitat.dataset`` is enabled."""
        if self.dataset is None:
            return
        x, y, yaw = self.robot.pose()
        vx, wz = self.robot.velocity()
        people = None
        if bool(getattr(self.dataset, "config", {}).get("include_people", False)):
            ped = getattr(getattr(self, "traffic", None), "pedestrian", None)
            if ped is not None and hasattr(ped, "people"):
                people = ped.people()
        self.dataset.record_frame(
            float(dt),
            timestamp=float(self.clock.now()),
            pose=(float(x), float(y), float(yaw)),
            velocity=(float(vx), float(wz)),
            action=self.last_action,
            rgb=self.last_rgb,
            laser=self.last_scan,
            people=people,
        )

    def apply_simulator_pose(
        self, x: float, y: float, yaw: float, *, infer_sensors: bool = True
    ) -> None:
        """Write the plant pose; Habitat infers sensor frames only when needed."""
        setter = self.simulator.set_pose
        supported = self._set_pose_infer_supported
        if supported is True:
            setter(float(x), float(y), float(yaw), infer_sensors=bool(infer_sensors))
            return
        if supported is False:
            setter(float(x), float(y), float(yaw))
            return
        try:
            setter(float(x), float(y), float(yaw), infer_sensors=bool(infer_sensors))
            self._set_pose_infer_supported = True
        except TypeError:
            setter(float(x), float(y), float(yaw))
            self._set_pose_infer_supported = False

    def heavy_sample_pending(self, dt: float) -> bool:
        """True when this tick will ray-cast or render a heavy Habitat sensor."""
        if not capability(self.simulator, "serialize_sensors", True):
            return False
        if self.heavy_sensor_cooldown > 0:
            return False
        step = min(max(0.0, float(dt)), 0.05)
        if self.lidar_2d["enabled"] and (
            self.scan_elapsed + step
            >= 1.0 / max(float(self.lidar_2d["rate_hz"]), 1e-3)
        ):
            return True
        if self.lidar_3d["enabled"] and (
            self.points_elapsed + step
            >= 1.0 / max(float(self.lidar_3d["rate_hz"]), 1e-3)
        ):
            return True
        if self.camera.get("enabled", False) and (
            self.camera_elapsed + step
            >= 1.0 / max(float(self.camera["rate_hz"]), 1e-3)
        ):
            return True
        for camera in self.surround:
            elapsed = self.surround_elapsed.get(camera.name, 0.0)
            if elapsed + step >= 1.0 / max(float(camera.rate_hz), 1e-3):
                return True
        if self.topdown is not None:
            rate = float(self.topdown.get("rate_hz", 15.0) or 15.0)
            if self.topdown_elapsed + step >= 1.0 / max(rate, 1e-3):
                return True
        if self.chase is not None:
            rate = float(self.chase.get("rate_hz", 15.0) or 15.0)
            if self.chase_elapsed + step >= 1.0 / max(rate, 1e-3):
                return True
        return False

    def note_heavy_sample(self) -> None:
        """Reserve plant-only ticks after a Habitat GL/ray-cast sample."""
        if capability(self.simulator, "serialize_sensors", True):
            self.heavy_sensor_cooldown = max(
                1, int(self.heavy_sensor_cooldown_ticks)
            )

    def scan_is_due(self) -> bool:
        """True when 2D lidar should sample this period."""
        if not self.lidar_2d["enabled"]:
            return False
        return self.scan_elapsed >= 1.0 / self.lidar_2d["rate_hz"]

    def cloud_is_due(self) -> bool:
        """True when 3D lidar should sample this period."""
        if not self.lidar_3d["enabled"]:
            return False
        return self.points_elapsed >= 1.0 / self.lidar_3d["rate_hz"]

    def camera_is_due(self) -> bool:
        """True when RGB-D should sample this period."""
        if not self.camera.get("enabled", False):
            return False
        return self.camera_elapsed >= 1.0 / max(
            float(self.camera["rate_hz"]), 1e-3
        )

    def submit_scan(self, stamp: Tuple[int, int]) -> None:
        """Ray-cast and publish lidar on the control thread.

        Instantaneous Habitat casts must share the same stamp as ``publish_tf``
        in this cycle. Async encode used to let Autoviz see the scan after many
        newer TFs arrived; with a latest-TF fallback that looked like spin
        motion distortion.
        """
        if not self.scan_is_due() or self.sensors is None:
            return
        self.scan_elapsed = 0.0
        self.note_heavy_sample()
        ranges = self.sensors.sample_laser(self.simulator)
        self.last_scan = np.asarray(ranges, dtype=np.float32)
        self.encode_publish_scan(ranges, stamp)

    def encode_publish_scan(self, ranges: Any, stamp: Tuple[int, int]) -> None:
        self.publish(
            "scan",
            Messages.encode_laser_scan(
                ranges=ranges,
                stamp=stamp,
                frame_id=self.lidar_2d["frame"],
                angle_min=self.sensors.angle_min,
                angle_max=self.sensors.angle_max,
                angle_increment=self.sensors.angle_increment,
                range_min=self.sensors.range_min,
                range_max=self.sensors.range_max,
                # One sweep per period: report the sweep duration and the
                # per-beam offset so consumers can deskew a moving scan.
                scan_time=1.0 / max(float(self.lidar_2d.get("rate_hz", 15.0)), 1e-3),
            ),
            sensor="lidar_2d",
        )

    def submit_cloud(self, stamp: Tuple[int, int]) -> None:
        """Ray-cast 3D lidar on the main thread, then encode/publish async."""
        if not self.cloud_is_due() or self.sensors is None:
            return
        self.points_elapsed = 0.0
        self.note_heavy_sample()
        linear, angular = self.robot.velocity()
        scan_period = 1.0 / max(float(self.lidar_3d.get("rate_hz", 15.0)), 1e-3)
        points = self.sensors.sample_points(
            self.simulator,
            linear=linear,
            angular=angular,
            scan_period=scan_period,
        )
        self.sensor_worker.submit(
            self.encode_publish_cloud, points, stamp, label="points"
        )

    def encode_publish_cloud(self, points: Any, stamp: Tuple[int, int],
                             rings: Any = None) -> None:
        intensity = None
        ring = None
        if isinstance(points, tuple):
            points, rings = points
        pts = np.asarray(points)
        if pts.size > 0:
            intensity = np.linalg.norm(pts.reshape(-1, 3), axis=1).astype(np.float32)
            if rings is not None:
                ring = np.asarray(rings, dtype=np.float32).reshape(-1)
        self.publish(
            "points",
            Messages.encode_point_cloud2(
                pts, stamp, self.lidar_3d["frame"], intensity=intensity, ring=ring
            ),
            sensor="lidar_3d",
        )

    def publish_stereo(self, stamp: Tuple[int, int]) -> None:
        """Publish rectified stereo images and intrinsics with one shared stamp."""
        from autosim.bridge.stereo import stereo_cameras

        cameras = stereo_cameras(self.sensors_block)
        if not cameras:
            return
        now = self.clock.now()
        if now - getattr(self, 'stereo_last_time', -float('inf')) < 1.0 / cameras[0]['rate_hz']:
            return
        read = getattr(self.simulator, 'stereo_observations', None)
        if not callable(read):
            return
        images = read()
        self.stereo_last_time = now
        delay = self.sensor_delay("stereo")
        for camera in cameras:
            image = images.get(camera['side'])
            if image is None:
                continue
            matrix = Messages.camera_intrinsics(camera['width'], camera['height'], camera['hfov_deg'])
            info = Messages.encode_camera_info(stamp, camera['frame'], camera['width'], camera['height'], matrix)
            # Right rectified projection encodes the baseline (Tx = -fx * B).
            if camera['side'] == 'right':
                info.p[3] = -float(matrix[0]) * camera['baseline_m']
            self.publish(
                camera['rgb_key'],
                Messages.encode_image(image, stamp, camera['frame'], 'rgb8'),
                sensor='stereo',
                delay=delay,
            )
            self.publish(camera['info_key'], info, sensor='stereo', delay=delay)

    def publish_range(self, stamp: Tuple[int, int]) -> None:
        """Publish ToF / cliff beams as ``sensor_msgs.Range``.

        Every beam shares one stamp so a consumer can fuse the ring as a
        single scan. The slowest configured rate gates the whole group.
        """
        from autosim.bridge.range import range_sensors

        specs = range_sensors(self.sensors_block)
        if not specs:
            return
        now = self.clock.now()
        rate = min(spec['rate_hz'] for spec in specs)
        if now - getattr(self, 'range_last_time', -float('inf')) < 1.0 / rate:
            return
        read = getattr(self.simulator, 'range_observations', None)
        if not callable(read):
            return
        readings = read()
        self.range_last_time = now
        delay = self.sensor_delay('range')
        for index, spec in enumerate(specs):
            distance = readings.get(spec['frame'])
            if distance is None:
                continue
            self.publish(
                f'range_{index}',
                Messages.encode_range(
                    stamp,
                    spec['frame'],
                    distance,
                    spec['min_range'],
                    spec['max_range'],
                    spec['fov'],
                    spec['radiation_type'],
                ),
                sensor='range',
                delay=delay,
            )

    def submit_camera(self, stamp: Tuple[int, int]) -> None:
        """Render and publish RGB-D on the control thread with one shared stamp.

        Habitat returns color+depth from one observation. Publishing them async
        via the sensor worker let Atlas see RGB_N with depth_N-1 (QoS/order),
        which looks like desynced timestamps. Keep encode+publish atomic.
        """
        if not self.camera.get("enabled", False) or self.sensors is None:
            return
        if self.camera_elapsed < 1.0 / self.camera["rate_hz"]:
            return
        self.camera_elapsed = 0.0
        self.note_heavy_sample()
        with_semantic = bool(
            self.camera.get("semantic_enabled", False)
            and "semantic" in self.bridge.writers
        )
        sampled = self.sensors.sample_camera(
            self.simulator, with_semantic=with_semantic
        )
        if with_semantic:
            color, depth, semantic = sampled
            self.last_rgb = np.asarray(color)
            self.encode_publish_camera(color, depth, stamp, semantic=semantic)
        else:
            color, depth = sampled
            self.last_rgb = np.asarray(color)
            self.encode_publish_camera(color, depth, stamp)

    def submit_depth_points_only(self, stamp: Tuple[int, int]) -> None:
        """Publish depth cloud when RGB is disabled (e.g. fake FoV raycast)."""
        if self.camera.get("enabled", False):
            return
        channel = str(self.camera.get("depth_points_channel") or "").strip()
        if not channel or "depth_points" not in self.bridge.writers:
            return
        rate = float(self.camera.get("rate_hz", 15.0))
        if self.depth_points_elapsed < 1.0 / max(rate, 1e-3):
            return
        sample = getattr(self.simulator, "sample_depth_points", None)
        if not callable(sample):
            return
        self.depth_points_elapsed = 0.0
        frame = str(self.camera.get("frame") or "camera_link")

        def encode_and_publish() -> None:
            points = sample()
            self.bridge.publish(
                "depth_points",
                Messages.encode_point_cloud2(points, stamp, frame),
            )
            self.publish_camera_fov_marker(stamp, frame)

        self.sensor_worker.submit(encode_and_publish, label="depth_points")

    def publish_camera_fov_marker(
        self, stamp: Tuple[int, int], frame: str | None = None
    ) -> None:
        """Publish the RGBD pinhole FoV wireframe on ``fov_marker``."""
        if "fov_marker" not in self.bridge.writers:
            return
        frame_id = str(frame or self.camera.get("frame") or "camera_link")
        vfov = self.camera.get("vfov_deg")
        if vfov is None:
            half_h = math.radians(float(self.camera.get("hfov_deg", 90.0))) * 0.5
            aspect = float(self.camera.get("height", 480)) / max(
                float(self.camera.get("width", 640)), 1.0
            )
            vfov = math.degrees(2.0 * math.atan(math.tan(half_h) * aspect))
        # Visualization length only — keep shorter than sensor range_max.
        marker_far = float(
            self.camera.get(
                "fov_marker_range",
                min(3.0, float(self.camera.get("range_max", 30.0))),
            )
        )
        marker_near = min(
            float(self.camera.get("range_min", 0.1)),
            0.5 * marker_far,
        )
        world_fov = getattr(self.simulator, "camera_fov_world_edges", None)
        if callable(world_fov):
            edges = world_fov(
                float(self.camera.get("hfov_deg", 90.0)),
                float(vfov),
                marker_near,
                marker_far,
            )
            plant_frame = getattr(self.simulator, "plant_world_frame", None)
            world_frame = str(
                plant_frame()
                if callable(plant_frame)
                else (self.odom.get("child_frame") or "map")
            )
            self.bridge.publish(
                "fov_marker",
                Messages.encode_line_list_marker(
                    stamp, world_frame, edges
                ),
            )
            return
        self.bridge.publish(
            "fov_marker",
            Messages.encode_camera_fov_marker(
                stamp,
                frame_id,
                float(self.camera.get("hfov_deg", 90.0)),
                float(vfov),
                marker_near,
                marker_far,
            ),
        )

    def submit_topdown(self, stamp: Tuple[int, int]) -> None:
        """Publish overhead RGB when ``sensors.topdown.enabled``."""
        cfg = self.topdown
        if cfg is None or "topdown_rgb" not in self.bridge.writers:
            return
        rate = float(cfg.get("rate_hz", 15.0))
        if self.topdown_elapsed < 1.0 / max(rate, 1e-3):
            return
        render = getattr(self.simulator, "render_topdown", None)
        if not callable(render):
            return
        color = render()
        if color is None:
            return
        self.topdown_elapsed = 0.0
        self.note_heavy_sample()
        frame = str(cfg.get("frame") or "topdown_link")
        rgb_msg = Messages.encode_image(color, stamp, frame, "rgb8")
        self.bridge.publish("topdown_rgb", rgb_msg)
        if "topdown_info" in self.bridge.writers:
            width = int(cfg["width"])
            height = int(cfg["height"])
            matrix = Messages.camera_intrinsics(
                width, height, float(cfg["hfov_deg"])
            )
            info = Messages.encode_camera_info(
                stamp, frame, width, height, matrix
            )
            info.header.stamp.sec = int(rgb_msg.header.stamp.sec)
            info.header.stamp.nanosec = int(rgb_msg.header.stamp.nanosec)
            self.bridge.publish("topdown_info", info)

    def submit_chase(self, stamp: Tuple[int, int]) -> None:
        """Publish third-person chase RGB when ``sensors.chase.enabled``."""
        cfg = self.chase
        if cfg is None or "chase_rgb" not in self.bridge.writers:
            return
        rate = float(cfg.get("rate_hz", 15.0))
        if self.chase_elapsed < 1.0 / max(rate, 1e-3):
            return
        render = getattr(self.simulator, "render_chase", None)
        if not callable(render):
            return
        color = render()
        if color is None:
            return
        self.chase_elapsed = 0.0
        self.note_heavy_sample()
        frame = str(cfg.get("frame") or "chase_link")
        rgb_msg = Messages.encode_image(color, stamp, frame, "rgb8")
        self.bridge.publish("chase_rgb", rgb_msg)
        if "chase_info" in self.bridge.writers:
            width = int(cfg["width"])
            height = int(cfg["height"])
            matrix = Messages.camera_intrinsics(
                width, height, float(cfg["hfov_deg"])
            )
            info = Messages.encode_camera_info(
                stamp, frame, width, height, matrix
            )
            info.header.stamp.sec = int(rgb_msg.header.stamp.sec)
            info.header.stamp.nanosec = int(rgb_msg.header.stamp.nanosec)
            self.bridge.publish("chase_info", info)

    def submit_surround(self, stamp: Tuple[int, int]) -> None:
        """Publish each surround camera (RGB + CameraInfo) at its own ``rate_hz``."""
        due = [
            camera
            for camera in self.surround
            if self.surround_elapsed.get(camera.name, 0.0) >= 1.0 / max(camera.rate_hz, 1e-3)
        ]
        if not due:
            return
        render = getattr(self.simulator, "render_surround", None)
        if not callable(render):
            return
        self.note_heavy_sample()
        images = render()
        for camera in due:
            self.surround_elapsed[camera.name] = 0.0
            color = images[camera.uuid]
            rgb_msg = Messages.encode_image(color, stamp, camera.frame, "rgb8")
            matrix = Messages.camera_intrinsics(
                camera.width, camera.height, camera.hfov_deg, camera.vfov_deg
            )
            info = Messages.encode_camera_info(
                stamp, camera.frame, camera.width, camera.height, matrix
            )
            info.header.stamp.sec = int(rgb_msg.header.stamp.sec)
            info.header.stamp.nanosec = int(rgb_msg.header.stamp.nanosec)
            self.bridge.publish(camera.rgb_key, rgb_msg)
            self.bridge.publish(camera.info_key, info)
        self.publish_panorama(images, stamp)

    def publish_panorama(self, images: Dict[str, Any], stamp: Tuple[int, int]) -> None:
        """Publish the equirectangular 360°×180° panorama."""
        if self.panorama is None:
            return
        color = images.get(PANORAMA_UUID)
        if color is None:
            return
        msg = Messages.encode_image(color, stamp, self.panorama["frame"], "rgb8")
        self.bridge.publish("surround_panorama", msg)

    def encode_publish_camera(
        self,
        color: Any,
        depth: Any,
        stamp: Tuple[int, int],
        *,
        semantic: Any | None = None,
    ) -> None:
        """Publish RGB, depth, semantic, and CameraInfo with identical ``header.stamp``."""
        # Body link that carries the mount (FOV marker / local clouds) versus
        # the frame id stamped on images (an optical child when configured).
        body_frame = self.camera["frame"]
        frame = self.camera_publish_frame()
        rgb_msg = Messages.encode_image(color, stamp, frame, "rgb8")
        # Force HxW float32 metres. A stray HxWxC buffer published as 32FC1
        # makes autoviz stride/colorize jump frame-to-frame.
        height, width = color.shape[:2]
        depth_hw = np.asarray(depth, dtype=np.float32)
        if depth_hw.ndim == 3:
            depth_hw = depth_hw[..., 0]
        if depth_hw.shape == (width, height):
            depth_hw = depth_hw.T
        elif depth_hw.shape != (height, width):
            if depth_hw.size == height * width:
                depth_hw = depth_hw.reshape(height, width)
            else:
                depth_hw = np.full((height, width), np.nan, dtype=np.float32)
        depth_hw = np.ascontiguousarray(depth_hw, dtype=np.float32)
        depth_msg = Messages.encode_image(depth_hw, stamp, frame, "32FC1")
        # Hard-sync stamps so Atlas / Autoviz never see RGB≠depth time.
        depth_msg.header.stamp.sec = int(rgb_msg.header.stamp.sec)
        depth_msg.header.stamp.nanosec = int(rgb_msg.header.stamp.nanosec)
        camera_matrix = Messages.camera_intrinsics(
            width, height, float(self.camera.get("hfov_deg", 90.0))
        )
        info_msg = Messages.encode_camera_info(
            stamp, frame, width, height, camera_matrix
        )
        info_msg.header.stamp.sec = int(rgb_msg.header.stamp.sec)
        info_msg.header.stamp.nanosec = int(rgb_msg.header.stamp.nanosec)
        # RGB, depth and intrinsics are one frame: hold them by the same delay
        # so a latency model cannot split the trio.
        delay = self.sensor_delay("camera")
        self.publish("rgb", rgb_msg, sensor="camera", delay=delay)
        self.publish("depth", depth_msg, sensor="camera", delay=delay)
        self.publish("camera_info", info_msg, sensor="camera", delay=delay)
        depth_points_channel = str(
            self.camera.get("depth_points_channel") or ""
        ).strip()
        if depth_points_channel and "depth_points" in self.bridge.writers:
            stride = int(self.camera.get("depth_points_stride", 1))
            min_depth = float(self.camera.get("range_min", 0.08))
            max_depth = float(self.camera.get("range_max", 1.6))
            world_unproject = getattr(self.simulator, "depth_to_world_points", None)
            plant_frame = getattr(self.simulator, "plant_world_frame", None)
            plant_name = str(plant_frame() if callable(plant_frame) else "")
            # Panda world == panda_link0. Go2/nav: keep the cloud in the URDF
            # camera link so Autoviz uses the same TF as the robot mesh.
            if callable(world_unproject) and plant_name == "panda_link0":
                points = world_unproject(
                    depth_hw,
                    stride=stride,
                    min_depth=min_depth,
                    max_depth=max_depth,
                )
                cloud_frame = plant_name
            else:
                points = Messages.optical_to_camera_link(
                    Messages.project_depth_to_points(
                        depth_hw,
                        camera_matrix,
                        stride=stride,
                        min_depth=min_depth,
                        max_depth=max_depth,
                    )
                )
                cloud_frame = body_frame
            if points.shape[0] > 0:
                self.publish(
                    "depth_points",
                    Messages.encode_point_cloud2(points, stamp, cloud_frame),
                    sensor="camera",
                    delay=delay,
                )
            self.publish_camera_fov_marker(stamp, body_frame)
        if (
            semantic is not None
            and self.camera.get("semantic_enabled", False)
            and "semantic" in self.bridge.writers
        ):
            colored_fn = getattr(self.simulator, "semantic_ids_to_colored_rgb", None)
            if not callable(colored_fn):
                raise RuntimeError("simulator cannot colorize semantic ids")
            colored = colored_fn(semantic)
            semantic_msg = Messages.encode_image(colored, stamp, frame, "rgb8")
            semantic_msg.header.stamp.sec = int(rgb_msg.header.stamp.sec)
            semantic_msg.header.stamp.nanosec = int(rgb_msg.header.stamp.nanosec)
            self.publish("semantic", semantic_msg, sensor="camera", delay=delay)
        ids_channel = str(self.camera.get("semantic_ids_channel") or "").strip()
        if semantic is not None and ids_channel and "semantic_ids" in self.bridge.writers:
            ids_msg = Messages.encode_image(
                np.asarray(semantic, dtype=np.uint16), stamp, frame, "mono16"
            )
            ids_msg.header.stamp.sec = int(rgb_msg.header.stamp.sec)
            ids_msg.header.stamp.nanosec = int(rgb_msg.header.stamp.nanosec)
            self.publish("semantic_ids", ids_msg, sensor="camera", delay=delay)

    def map_sample_origin(self) -> Tuple[float, float]:
        """Planar hint for map sampling; use robot pose after spawn relocation."""
        if self.simulator is not None:
            x, y, _ = self.simulator.pose()
        else:
            x, y, _ = self.robot.pose()
        return (float(x), float(y))

    def submit_map(self, stamp: Tuple[int, int]) -> None:
        """Publish OccupancyGrid at ``rate_hz``; sample ``/overall/map`` once.

        PointCloud2 is encoded once on the **main thread** (not SensorWorker).
        The worker queue is size-1 and camera frames would drop a multi-second
        encode before Autoviz ever sees ``/overall/map``. Later ticks republish
        the cached protobuf (stamp only) so late subscribers still see it.
        """
        if (
            self.map_builder is None
            or not self.map_cfg.get("enabled", False)
            or not self.map_publish
        ):
            return
        rate = float(self.map_cfg.get("rate_hz", 0.0))
        first = not self.map_published
        if not first:
            if rate <= 0.0:
                return
            if self.map_elapsed < 1.0 / rate:
                return
        self.map_elapsed = 0.0
        cloud, grid, resolution, ox, oy, _, _ = self.map_builder.sample(
            self.simulator, self.map_sample_origin()
        )
        if getattr(self, "map_grid_publish", True):
            self.encode_publish_map_grid(grid, resolution, ox, oy, stamp)
        self.map_published = True
        ply_cfg = self.map_cfg.get("ply") or {}
        if not str(ply_cfg.get("channel") or "").strip():
            return
        if "map_cloud" not in self.bridge.writers:
            return
        if first:
            cloud_rgb = getattr(self.map_builder, "cloud_rgb", None)
            stride = int(ply_cfg.get("stride", 1))
            if stride > 1:
                cloud = Runner.subsample_points(cloud, stride)
                if cloud_rgb is not None:
                    cloud_rgb = cloud_rgb[::stride]
            self.map_cloud_static = cloud
            self.map_cloud_static_rgb = cloud_rgb
            cloud, cloud_rgb = self.merge_traffic_into_map_cloud(
                cloud, cloud_rgb, float(resolution)
            )
            self.encode_publish_map_cloud(cloud, cloud_rgb, stamp)
            return
        # Cached protobuf — never re-encode hundreds of thousands of points.
        self.republish_map_cloud(stamp)

    def merge_traffic_into_map_cloud(
        self,
        cloud: Any,
        cloud_rgb: Any,
        resolution: float,
    ) -> tuple[Any, Any]:
        """Append dynamic obstacle / pedestrian surface points to the map cloud."""
        traffic = getattr(self, "traffic", None)
        if traffic is None:
            return cloud, cloud_rgb
        spacing = max(0.05, float(resolution))
        dynamic = traffic.cloud(spacing)
        if dynamic.shape[0] == 0:
            return cloud, cloud_rgb
        static = np.asarray(cloud, dtype=np.float32).reshape(-1, 3)
        merged = np.concatenate([static, dynamic], axis=0)
        if cloud_rgb is None:
            return merged, None
        rgb = np.asarray(cloud_rgb)
        if rgb.shape[0] != static.shape[0]:
            return merged, None
        # Warm tint for movers so they stand out on the static map.
        tint = np.tile(np.array([[255, 96, 32]], dtype=np.uint8), (dynamic.shape[0], 1))
        return merged, np.concatenate([rgb, tint], axis=0)

    def encode_publish_map_cloud(
        self,
        cloud: Any,
        cloud_rgb: Any,
        stamp: Tuple[int, int],
    ) -> None:
        """Encode once and publish; cache the protobuf for cheap republish."""
        ply_cfg = self.map_cfg.get("ply") or {}
        frame = self.map_cfg["frame"]
        ply_channel = str(ply_cfg.get("channel") or "").strip()
        if not ply_channel:
            return
        if cloud_rgb is not None and cloud_rgb.shape[0] == cloud.shape[0]:
            msg = Messages.encode_point_cloud2(cloud, stamp, frame, rgb=cloud_rgb)
        else:
            if cloud_rgb is not None and cloud_rgb.shape[0] != cloud.shape[0]:
                warnings.warn(
                    f"map cloud_rgb shape mismatch: xyz={cloud.shape[0]} "
                    f"rgb={cloud_rgb.shape[0]}; falling back to flat white",
                    stacklevel=2,
                )
            msg = Messages.encode_point_cloud2(cloud, stamp, frame)
        self.map_cloud_msg = msg
        self.bridge.publish("map_cloud", msg)

    def republish_map_cloud(self, stamp: Tuple[int, int]) -> None:
        """Re-send the cached ``/overall/map`` with an updated stamp."""
        msg = getattr(self, "map_cloud_msg", None)
        if msg is None or "map_cloud" not in self.bridge.writers:
            return
        msg.header.stamp.sec = int(stamp[0])
        msg.header.stamp.nanosec = int(stamp[1])
        self.bridge.publish("map_cloud", msg)

    def encode_publish_map(
        self,
        cloud: Any,
        cloud_rgb: Any,
        grid: Any,
        resolution: float,
        ox: float,
        oy: float,
        stamp: Tuple[int, int],
    ) -> None:
        """Publish PLY cloud and OccupancyGrid (tests / legacy callers)."""
        self.encode_publish_map_cloud(cloud, cloud_rgb, stamp)
        self.encode_publish_map_grid(grid, resolution, ox, oy, stamp)

    def encode_publish_map_grid(
        self,
        grid: Any,
        resolution: float,
        ox: float,
        oy: float,
        stamp: Tuple[int, int],
    ) -> None:
        """Republish OccupancyGrid only (late subscribers); skip the PLY cloud."""
        if "map_grid" not in self.bridge.writers:
            return
        frame = self.map_cfg["frame"]
        self.bridge.publish(
            "map_grid",
            Messages.encode_occupancy_grid(grid, resolution, ox, oy, stamp, frame),
        )
        if not getattr(self, "_logged_map_grid", False):
            cells = np.asarray(grid)
            logger.info(
                "map OccupancyGrid /map %dx%d origin=(%.2f,%.2f) res=%.3f "
                "free=%d occupied=%d unknown=%d",
                int(cells.shape[1]) if cells.ndim == 2 else 0,
                int(cells.shape[0]) if cells.ndim == 2 else 0,
                float(ox),
                float(oy),
                float(resolution),
                int(np.count_nonzero(cells == 0)) if cells.size else 0,
                int(np.count_nonzero(cells >= 50)) if cells.size else 0,
                int(np.count_nonzero(cells < 0)) if cells.size else 0,
            )
            self._logged_map_grid = True

    def emit(self, name: str, action: Any, *args: Any) -> None:
        """Run a publisher; log and continue on failure.

        Args:
            name: Stream label for warnings.
            action: Callable to invoke.
            *args: Forwarded to ``action``.
        """
        entry = self.health.stream(name)
        start = time.perf_counter()
        try:
            action(*args)
        except Exception as exc:
            entry.record_error(exc)
            warnings.warn(f"autosim {name} publish failed: {exc!r}", stacklevel=2)
        else:
            # ``points`` and ``depth_points`` are queued to SensorWorker. The
            # worker owns their completion/latency counters; recording here
            # would count one submitted frame twice and inflate the rate.
            if name not in ASYNC_STREAMS:
                entry.record((time.perf_counter() - start) * 1000.0)

    def publish_status(self, stamp: Tuple[int, int]) -> None:
        """Publish ``/autosim/status`` with per-stream health counters.

        Args:
            stamp: Timestamp ``(sec, nanosec)`` shared with TF.
        """
        if "status" not in self.bridge.writers:
            return
        rows = self.health.rows(
            hardware_id=str(self.robot_cfg.get("profile") or ""),
        )
        message = Messages.encode_diagnostics(
            stamp, str(self.robot_cfg.get("map_frame") or "map"), rows
        )
        self.bridge.publish("status", message)

    def sensor_delay(self, sensor: str | None) -> float:
        """Delivery delay for one frame of ``sensor`` (0 when timing is off).

        Args:
            sensor: Key into :attr:`timings`, e.g. ``camera`` or ``lidar_2d``.

        Returns:
            Seconds to hold the frame; jitter is drawn from a seeded RNG so a
            replay of the same config produces the same arrival order.
        """
        timing = self.timings.get(sensor) if sensor else None
        if timing is None or not timing.enabled:
            return 0.0
        return timing.delay(self.timing_rng)

    def publish(
        self,
        key: str,
        message: Any,
        sensor: str | None = None,
        delay: float | None = None,
    ) -> None:
        """Publish now, or hold the frame for the sensor's configured latency.

        Args:
            key: Logical bridge stream such as ``rgb`` or ``scan``.
            message: Encoded protobuf; its header keeps the capture stamp.
            sensor: Timing block to consult.
            delay: Shared delay for a group of messages (RGB + depth + info);
                ``None`` samples a fresh one.
        """
        if delay is None:
            delay = self.sensor_delay(sensor)
        if delay > 0.0:
            self.delay_queue.push(self.clock.now() + float(delay), key, message)
            return
        self.bridge.publish(key, message)

    def flush_delayed(self) -> None:
        """Release held sensor frames whose latency has elapsed."""
        if not len(self.delay_queue):
            return
        for key, message in self.delay_queue.pop_ready(self.clock.now()):
            self.bridge.publish(key, message)

    def poll_joint_command(self) -> None:
        """Consume named JointState position commands on the simulation thread.

        A command is a target, not a one-shot pose: ``max_step`` (largest
        change per control tick, rad or m) ramps the joints toward it so a
        large jump does not teleport the model, and
        ``timeout_sec`` releases the target when the publisher disappears.
        ``mode`` decides what happens on timeout: ``hold`` keeps the last
        pose, ``home`` returns to ``robot.joint_positions``, and ``zero``
        drives every commanded joint to 0.

        """
        cfg = self.robot_cfg.get("joint_command") or {}
        reader = getattr(self.bridge, "joint_command_reader", None)
        if reader is None:
            return
        now = self.clock.now()
        if reader.has_msg():
            message = reader.get_msg()
            try:
                names, positions = list(message.name), list(message.position)
                if (
                    not names
                    or len(names) != len(positions)
                    or len(set(names)) != len(names)
                ):
                    raise ValueError(
                        "joint command requires unique names and matching positions"
                    )
                targets = {}
                for name, position in zip(names, positions):
                    value = float(position)
                    if not math.isfinite(value):
                        raise ValueError(f"joint {name} position must be finite")
                    targets[name] = value
                self.joint_targets = targets
                self.joint_command_stamp = now
            except (TypeError, ValueError) as exc:
                logger.warning("joint command rejected: %s", exc)
                return
        if not self.joint_targets:
            return
        timeout = float(cfg.get("timeout_sec", 0.0) or 0.0)
        if (
            timeout > 0.0
            and self.joint_command_stamp is not None
            and now - self.joint_command_stamp > timeout
        ):
            mode = str(cfg.get("mode") or "hold").strip().lower()
            if mode == "home":
                home = self.robot_cfg.get("joint_positions") or {}
                self.joint_targets = {
                    name: float(home[name])
                    for name in self.joint_targets
                    if name in home
                }
            elif mode == "zero":
                self.joint_targets = {name: 0.0 for name in self.joint_targets}
            self.joint_command_stamp = None
            logger.info("joint command timed out after %.2fs; mode=%s", timeout, mode)
        current = self.simulator.joint_states()
        if not current:
            return
        max_step = float(cfg.get("max_step", 0.0) or 0.0)
        updates: Dict[str, float] = {}
        for name, target in self.joint_targets.items():
            if name not in current:
                continue
            value = float(target)
            if max_step > 0.0:
                delta = value - float(current[name])
                value = float(current[name]) + max(-max_step, min(max_step, delta))
            if abs(value - float(current[name])) < 1e-9:
                # Already there: skip the write so an idle command does not
                # keep resetting the finite-difference joint velocity.
                continue
            updates[name] = value
        if not updates:
            return
        try:
            self.simulator.set_joint_positions(updates)
        except (ValueError, RuntimeError) as exc:
            logger.warning("joint command rejected: %s", exc)

    def _follow_named_trajectory(
        self,
        reader_attr: str,
        message_attr: str,
        start_attr: str,
        *,
        clear_hold: bool,
    ) -> None:
        reader = getattr(self.bridge, reader_attr, None)
        if reader is None:
            return
        # Wall time: camera EGL overruns stall Clock.tick, which froze the
        # arm/gripper relative to Autoviz and the demo's grasp pauses.
        now = time.time()
        if reader.has_msg():
            message = reader.get_msg()
            names = list(getattr(message, "joint_names", []) or [])
            points = list(getattr(message, "points", []) or [])
            if not names or not points:
                logger.warning("joint trajectory rejected: empty names or points")
                return
            active = getattr(self, message_attr) is not None
            setattr(self, message_attr, message)
            # A 1-point hold from the controller must not restart the clock.
            if not active or len(points) > 1:
                setattr(self, start_attr, now)
            if clear_hold:
                self.joint_targets = {}
                self.joint_command_stamp = None
        message = getattr(self, message_attr)
        if message is None:
            return
        from autosim.robot.trajectory import sample_joint_trajectory, trajectory_duration

        start = getattr(self, start_attr)
        elapsed = now - (0.0 if start is None else float(start))
        targets = sample_joint_trajectory(message, elapsed)
        if not targets:
            return
        try:
            self.simulator.set_joint_positions(targets)
        except (ValueError, RuntimeError) as exc:
            logger.warning("joint trajectory rejected: %s", exc)
            setattr(self, message_attr, None)
            setattr(self, start_attr, None)
            return
        last = trajectory_duration(message)
        if elapsed > last:
            setattr(self, message_attr, None)
            setattr(self, start_attr, None)

    def poll_joint_trajectory(self) -> None:
        """Follow arm ``JointTrajectory`` on the simulation thread."""
        self._follow_named_trajectory(
            "joint_trajectory_reader",
            "joint_trajectory",
            "joint_trajectory_start",
            clear_hold=True,
        )

    def poll_gripper_trajectory(self) -> None:
        """Follow gripper ``JointTrajectory`` without clearing the arm path."""
        self._follow_named_trajectory(
            "gripper_trajectory_reader",
            "gripper_trajectory",
            "gripper_trajectory_start",
            clear_hold=False,
        )

    def poll_object_pose(self) -> None:
        """Apply world-frame mocap object poses (``header.frame_id=panda_link0``)."""
        reader = getattr(self.bridge, "object_pose_reader", None)
        setter = getattr(self.simulator, "set_mocap_pose", None)
        if reader is None or not callable(setter):
            return
        while reader.has_msg():
            message = reader.get_msg()
            name = str(getattr(message, "child_frame_id", "") or "")
            if not name:
                continue
            translation = message.transform.translation
            try:
                setter(
                    name,
                    (float(translation.x), float(translation.y), float(translation.z)),
                )
            except (ValueError, RuntimeError) as exc:
                logger.warning("object pose rejected: %s", exc)

    def update_grounding(self, dt: float) -> None:
        """Keep the lowest rendered vertex on the floor after joint changes.

        ``robot.grounding.enabled`` re-measures the articulated object's
        bounding box at ``update_hz`` and shifts ``root_height`` so feet,
        wheels or a lowered arm stay in contact instead of floating or
        sinking. ``mode: fixed`` keeps the configured height.
        """
        cfg = self.grounding_cfg
        if not cfg.get("enabled", False):
            return
        if str(cfg.get("mode") or "auto").strip().lower() == "fixed":
            return
        ground = getattr(self.simulator, "ground_robot", None)
        if not callable(ground):
            return
        rate = float(cfg.get("update_hz", 15.0) or 15.0)
        self.grounding_elapsed += float(dt)
        if rate > 0.0 and self.grounding_elapsed < 1.0 / rate:
            return
        self.grounding_elapsed = 0.0
        try:
            height = ground(
                float(cfg.get("clearance_m", 0.0) or 0.0),
                deadband_m=float(cfg.get("deadband_m", 0.01) or 0.01),
            )
        except TypeError:
            # Older injected backends may not accept deadband_m.
            try:
                height = ground(float(cfg.get("clearance_m", 0.0) or 0.0))
            except Exception as exc:
                logger.debug("auto-grounding failed: %s", exc)
                return
        except Exception as exc:
            logger.debug("auto-grounding failed: %s", exc)
            return
        if height is not None:
            self.ground_height_m = float(height)

    def ground_height(self) -> float:
        """Effective URDF root height (auto-grounding may override config)."""
        height = getattr(self.simulator, "root_height", None)
        if callable(height):
            try:
                return float(height())
            except Exception:
                pass
        return float(self.robot_cfg.get("root_height", 0.0))

    def poll_command(self, dt: float = 0.02) -> None:
        """Apply teleop ``cmd_vel`` and/or an optional ONNX twist policy.

        Teleop wins unless the policy is ``exclusive``.
        """
        reader = self.bridge.command_reader
        has_external = hasattr(reader, "has_msg") and reader.has_msg()
        policy = self.policy_driver
        twist_cmd: Optional[Tuple[float, float]] = None
        if has_external:
            linear, angular = Messages.parse_command_velocity(reader.get_msg())
            if not (math.isfinite(linear) and math.isfinite(angular)):
                logger.warning("cmd_vel rejected: velocities must be finite")
                self.robot.set_twist(0.0, 0.0, t=self.clock.now())
                return
            twist_cmd = (float(linear), float(angular))

        if has_external and not (policy is not None and policy.exclusive):
            assert twist_cmd is not None
            self.last_action = twist_cmd
            self.robot.set_twist(twist_cmd[0], twist_cmd[1], t=self.clock.now())
            return
        if policy is None:
            return
        x, y, yaw = self.robot.pose()
        linear, angular = self.robot.velocity()
        cmd = policy.compute_command(
            float(dt),
            pose=(float(x), float(y), float(yaw)),
            velocity=(float(linear), float(angular)),
            scan=self.last_scan,
            twist_cmd=twist_cmd,
        )
        if cmd is not None:
            self.last_action = (float(cmd[0]), float(cmd[1]))
            self.robot.set_twist(cmd[0], cmd[1], t=self.clock.now())

    def advance_timers(self, dt: float) -> None:
        """Accumulate per-sensor rate timers.

        Args:
            dt: Elapsed control period (s).
        """
        self.scan_elapsed += dt
        self.points_elapsed += dt
        self.camera_elapsed += dt
        self.depth_points_elapsed += dt
        self.topdown_elapsed += dt
        self.chase_elapsed += dt
        for name in self.surround_elapsed:
            self.surround_elapsed[name] += dt
        self.inertial_elapsed += dt
        self.map_elapsed += dt
        self.tf_static_elapsed += dt
        self.robot_description_elapsed += dt

    def publish_robot_description(self, stamp: Tuple[int, int]) -> None:
        """Publish ``/robot_description`` (URDF XML) for Autoviz RobotModel.

        Encoded once; republished on an interval so late subscribers still see
        it (Autolink writers are volatile, not latching).
        """
        del stamp
        xml = getattr(self, "robot_description_xml", None)
        if not xml or "robot_description" not in self.bridge.writers:
            return
        first = not self.robot_description_published
        if not first and self.robot_description_elapsed < ROBOT_DESCRIPTION_REPUBLISH_SEC:
            return
        self.robot_description_elapsed = 0.0
        self.robot_description_published = True
        self.bridge.publish("robot_description", Messages.encode_string(xml))

    def publish_dynamic_obstacles(self, stamp: Tuple[int, int]) -> None:
        """Publish moving cylinders for Autoviz (map frame)."""
        if "dynamic_obstacles" not in getattr(self.bridge, "writers", {}):
            return
        obstacle = getattr(getattr(self, "traffic", None), "obstacle", None)
        if obstacle is None:
            return
        positions = np.asarray(getattr(obstacle, "position", np.zeros((0, 2))))
        if positions.ndim != 2 or int(positions.shape[0]) == 0:
            return
        settings = getattr(obstacle, "settings", {}) or {}
        radius = float(settings.get("radius", 0.2) or 0.2)
        height = float(settings.get("height", 0.6) or 0.6)
        array = MarkerArray()
        sec, nsec = stamp
        for index, xy in enumerate(positions.reshape(-1, 2)):
            marker = array.markers.add()
            marker.header.frame_id = "map"
            marker.header.stamp.sec = int(sec)
            marker.header.stamp.nanosec = int(nsec)
            marker.ns = "dyn_obs"
            marker.id = int(index)
            marker.type = Marker.CYLINDER
            marker.action = Marker.ADD
            marker.pose.position.x = float(xy[0])
            marker.pose.position.y = float(xy[1])
            marker.pose.position.z = 0.5 * height
            marker.pose.orientation.w = 1.0
            marker.scale.x = 2.0 * radius
            marker.scale.y = 2.0 * radius
            marker.scale.z = height
            marker.color.r = 0.92
            marker.color.g = 0.42
            marker.color.b = 0.18
            marker.color.a = 0.92
        self.bridge.publish("dynamic_obstacles", array)

    def publish_scene_markers(self, stamp: Tuple[int, int]) -> None:
        """Publish MJCF boxes (stairs, walls, floor) for Autoviz 3D View."""
        if "scene_markers" not in getattr(self.bridge, "writers", {}):
            return
        boxes = getattr(self.simulator, "scene_boxes", None) or ()
        if not boxes:
            return
        array = MarkerArray()
        sec, nsec = stamp
        for index, item in enumerate(boxes):
            name, cx, cy, cz, sx, sy, sz, rgb = item
            marker = array.markers.add()
            marker.header.frame_id = "map"
            marker.header.stamp.sec = int(sec)
            marker.header.stamp.nanosec = int(nsec)
            marker.ns = "mjcf"
            marker.id = int(index)
            marker.type = Marker.CUBE
            marker.action = Marker.ADD
            marker.pose.position.x = float(cx)
            marker.pose.position.y = float(cy)
            marker.pose.position.z = float(cz)
            marker.pose.orientation.w = 1.0
            marker.scale.x = 2.0 * float(sx)
            marker.scale.y = 2.0 * float(sy)
            marker.scale.z = 2.0 * float(sz)
            marker.color.r = float(rgb[0])
            marker.color.g = float(rgb[1])
            marker.color.b = float(rgb[2])
            marker.color.a = 1.0 if str(name).startswith("stair_") else 0.92
            marker.frame_locked = True
        self.bridge.publish("scene_markers", array)

    def odom_child_frame(self) -> str:
        """Return the URDF root used by both ``/odom`` and dynamic TF."""
        fallback = str(self.odom.get("child_frame") or "base_link")
        if self.simulator is None:
            return fallback
        urdf = getattr(self.simulator, "urdf", None)
        if urdf is None:
            return fallback
        return str(urdf.odom_child_frame(fallback))

    def body_frame(self) -> str:
        """Robot body frame that owns sensor mounts."""
        if self.simulator is None:
            return str(self.odom.get("child_frame", "base_link"))
        urdf = getattr(self.simulator, "urdf", None)
        if urdf is None:
            return str(self.odom.get("child_frame", "base_link"))
        return urdf.body_frame()

    def camera_publish_frame(self) -> str:
        """Frame id for RGB, depth and CameraInfo.

        ``optical_frame`` names the ROS optical frame (x right, y down, z
        forward) published as a fixed child of ``camera.frame``.  Without it
        the body link is the frame id, matching robots whose URDF already
        ships an optical link.
        """
        optical = str(self.camera.get("optical_frame") or "").strip()
        return optical or str(self.camera.get("frame") or "")

    def footprint_points(self) -> Tuple[Tuple[float, float, float], ...]:
        """Footprint vertices in the published footprint frame (``base_link``).

        Explicit ``footprint.points`` win. Otherwise the
        URDF body box is projected; URDF-root polygons are mapped into ``base_link``.
        """
        points = self.footprint.get("points") or []
        if points:
            polygon = []
            for point in points:
                if len(point) == 2:
                    polygon.append((float(point[0]), float(point[1]), 0.0))
                else:
                    polygon.append(
                        (float(point[0]), float(point[1]), float(point[2]))
                    )
            return tuple(polygon)
        urdf = getattr(self.simulator, "urdf", None) if self.simulator is not None else None
        if urdf is None:
            urdf = self.footprint_urdf()
        if urdf is not None:
            polygon = tuple(urdf.footprint_polygon())
            if polygon:
                return self.footprint_in_base_link(urdf, polygon)
        return ()

    @staticmethod
    def footprint_in_base_link(
        urdf: UrdfModel,
        polygon: Tuple[Tuple[float, float, float], ...],
    ) -> Tuple[Tuple[float, float, float], ...]:
        """Map URDF-root polygon into ``base_link`` when the root is ``base_footprint``."""
        if urdf.root != "base_footprint" or "base_link" not in urdf.parents:
            return polygon
        parent, (px, py, pz) = urdf.parents["base_link"]
        if parent != "base_footprint":
            return polygon
        # parents stores translation of child in parent frame; invert for base_link.
        return tuple(
            (float(x) - float(px), float(y) - float(py), float(z) - float(pz))
            for x, y, z in polygon
        )

    def footprint_urdf(self) -> Optional[UrdfModel]:
        """Load / cache URDF for footprint when Habitat simulator is absent (fake)."""
        cached = getattr(self, "urdf_for_footprint", None)
        if cached is not None:
            return cached
        path = str(self.robot_cfg.get("urdf") or "").strip()
        if not path:
            return None
        try:
            model = UrdfModel.load(path)
        except (FileNotFoundError, ValueError):
            return None
        self.urdf_for_footprint = model
        return model

    def publish_odometry(
        self,
        x: float,
        y: float,
        yaw: float,
        linear: float,
        angular: float,
        stamp: Tuple[int, int],
    ) -> None:
        """Publish wheel odometry when ``odom.enabled``.

        Args:
            x, y, yaw: Ground-truth planar pose.
            linear, angular: Command velocities (m/s, rad/s).
            stamp: ``(sec, nanosec)`` header time.
        """
        if not self.odom.get("enabled", True):
            return
        ox, oy, oyaw = self.robot.update_odometry(x, y, yaw)
        if not Messages.planar_odometry_finite(ox, oy, oyaw, linear, angular):
            logger.warning(
                "skipping /odom publish: non-finite pose/twist "
                "(x=%r y=%r yaw=%r linear=%r angular=%r)",
                ox,
                oy,
                oyaw,
                linear,
                angular,
            )
            return
        variance = float(self.odom.get("noise", 0.0)) ** 2
        message = Messages.encode_odometry(
                ox,
                oy,
                oyaw,
                linear,
                angular,
                stamp,
                self.odom["frame"],
                self.odom_child_frame(),
                pose_variance=variance,
                twist_variance=variance,
            )
        # Planar wheel odom lives on z=0 unless the world reports terrain height.
        message.pose.pose.pose.position.z = float(
            getattr(self.simulator, "z", 0.0) or 0.0
        )
        # SRU / DreamWaQ need full SO(3) + measured twist, not yaw-only odom.
        read_imu = getattr(self.simulator, "read_imu", None)
        if callable(read_imu):
            try:
                imu = read_imu()
            except Exception:
                imu = None
            else:
                if isinstance(imu, dict) and imu.get("orientation"):
                    qx, qy, qz, qw = (float(v) for v in imu["orientation"])
                    ori = message.pose.pose.pose.orientation
                    ori.x, ori.y, ori.z, ori.w = qx, qy, qz, qw
                    if imu.get("lin_vel"):
                        lx, ly, lz = (float(v) for v in imu["lin_vel"])
                        message.twist.twist.linear.x = lx
                        message.twist.twist.linear.y = ly
                        message.twist.twist.linear.z = lz
                    if imu.get("ang_vel"):
                        ax, ay, az = (float(v) for v in imu["ang_vel"])
                        message.twist.twist.angular.x = ax
                        message.twist.twist.angular.y = ay
                        message.twist.twist.angular.z = az
        self.bridge.publish("odom", message)
        self.publish_odom_path(ox, oy, oyaw, stamp)

    def publish_odom_path(
        self,
        x: float,
        y: float,
        yaw: float,
        stamp: Tuple[int, int],
    ) -> None:
        """Append wheel-odom pose (distance-gated) and always republish Path.

        ``path_min_distance`` only controls sampling density. The full path is
        re-published every odom tick so late Autoviz subscribers still see data.
        """
        if "odom_path" not in self.bridge.writers:
            return
        min_dist = float(self.odom.get("path_min_distance", 0.05))
        append = self.odom_path_last is None
        if not append:
            dx = float(x) - self.odom_path_last[0]
            dy = float(y) - self.odom_path_last[1]
            append = (dx * dx + dy * dy) >= (min_dist * min_dist)
        if append:
            self.odom_path_poses.append((float(x), float(y), float(yaw), stamp))
            self.odom_path_last = (float(x), float(y))
            max_poses = max(2, int(self.odom.get("path_max_poses", 10000)))
            if len(self.odom_path_poses) > max_poses:
                overflow = len(self.odom_path_poses) - max_poses
                del self.odom_path_poses[:overflow]
        if not self.odom_path_poses:
            return
        self.bridge.publish(
            "odom_path",
            Messages.encode_path(self.odom_path_poses, stamp, self.odom["frame"]),
        )

    def publish_footprint(self, stamp: Tuple[int, int]) -> None:
        """Publish robot footprint as ``geometry_msgs/PolygonStamped``."""
        if not self.footprint.get("enabled", False):
            return
        polygon = self.footprint_points()
        if len(polygon) < 3:
            return
        msg = PolygonStamped()
        msg.header.frame_id = str(
            self.footprint.get("frame") or self.odom.get("child_frame", "base_footprint")
        )
        msg.header.stamp.sec = int(stamp[0])
        msg.header.stamp.nanosec = int(stamp[1])
        for x, y, z in polygon:
            point = msg.polygon.points.add()
            point.x = float(x)
            point.y = float(y)
            point.z = float(z)
        self.bridge.publish("footprint", msg)

    def publish_joint_states(self, stamp: Tuple[int, int]) -> None:
        """Publish ``/joint_states`` when configured and the backend provides them."""
        if "joint_states" not in getattr(self.bridge, "writers", {}):
            return
        joints = getattr(self.simulator, "joint_states", None)
        if not callable(joints):
            return
        positions = joints() or {}
        if not positions:
            return
        velocities = {}
        vel_fn = getattr(self.simulator, "joint_velocities", None)
        if callable(vel_fn):
            velocities = vel_fn() or {}
        names = list(positions.keys())
        pos = [float(positions[n]) for n in names]
        vel = [float(velocities.get(n, 0.0)) for n in names]
        frame = str(
            ((self.settings.data.get("habitat") or {}).get("sensors") or {})
            .get("joint_states", {})
            .get("frame")
            or ""
        )
        self.bridge.publish(
            "joint_states",
            Messages.encode_joint_state(
                names, pos, stamp, frame_id=frame, velocities=vel
            ),
        )

    def publish_scan(self, stamp: Tuple[int, int]) -> None:
        """Publish a 2D ``LaserScan`` when enabled and due.

        Args:
            stamp: Message timestamp.
        """
        if not self.lidar_2d["enabled"] or self.scan_elapsed < 1.0 / self.lidar_2d["rate_hz"]:
            return
        self.scan_elapsed = 0.0
        ranges = self.sensors.sample_laser(self.simulator)
        self.bridge.publish(
            "scan",
            Messages.encode_laser_scan(
                ranges=ranges,
                stamp=stamp,
                frame_id=self.lidar_2d["frame"],
                angle_min=self.sensors.angle_min,
                angle_max=self.sensors.angle_max,
                angle_increment=self.sensors.angle_increment,
                range_min=self.sensors.range_min,
                range_max=self.sensors.range_max,
                scan_time=1.0 / max(float(self.lidar_2d.get("rate_hz", 15.0)), 1e-3),
            ),
        )

    def publish_cloud(self, stamp: Tuple[int, int]) -> None:
        """Publish a 3D ``PointCloud2`` when enabled and due.

        Args:
            stamp: Message timestamp.
        """
        if not self.lidar_3d["enabled"] or self.points_elapsed < 1.0 / self.lidar_3d["rate_hz"]:
            return
        self.points_elapsed = 0.0
        linear, angular = self.robot.velocity()
        scan_period = 1.0 / max(float(self.lidar_3d.get("rate_hz", 15.0)), 1e-3)
        points, rings = self.sensors.sample_points(
            self.simulator,
            linear=linear,
            angular=angular,
            scan_period=scan_period,
        )
        intensity = None
        if points.size > 0:
            intensity = np.linalg.norm(points, axis=1).astype(np.float32)
        self.bridge.publish(
            "points",
            Messages.encode_point_cloud2(
                points,
                stamp,
                self.lidar_3d["frame"],
                intensity=intensity,
                ring=rings if points.size > 0 else None,
            ),
        )

    @staticmethod
    def subsample_points(
        cloud: np.ndarray,
        stride: int,
    ) -> np.ndarray:
        """Keep every ``stride``-th point for map / lidar downsampling."""
        step = max(1, int(stride))
        array = np.asarray(cloud, dtype=np.float32).reshape(-1, 3)
        if array.size == 0 or step <= 1:
            return array
        return array[::step]

    def publish_map(self, stamp: Tuple[int, int]) -> None:
        """Publish OccupancyGrid when due; sample PointCloud2 once, republish cache.

        Args:
            stamp: Message timestamp.
        """
        if (
            self.map_builder is None
            or not self.map_cfg.get("enabled", False)
            or not self.map_publish
        ):
            return
        rate = float(self.map_cfg.get("rate_hz", 0.0))
        first = not self.map_published
        if rate <= 0.0:
            if not first:
                return
        elif self.map_elapsed < 1.0 / rate and not first:
            return
        self.map_elapsed = 0.0
        cloud, grid, resolution, ox, oy, _, _ = self.map_builder.sample(
            self.simulator, self.map_sample_origin()
        )
        if getattr(self, "map_grid_publish", True):
            self.encode_publish_map_grid(grid, resolution, ox, oy, stamp)
        self.map_published = True
        ply_cfg = self.map_cfg.get("ply") or {}
        if not str(ply_cfg.get("channel") or "").strip():
            return
        if "map_cloud" not in self.bridge.writers:
            return
        if first:
            stride = int(ply_cfg.get("stride", 1))
            cloud = self.subsample_points(cloud, stride)
            cloud_rgb = getattr(self.map_builder, "cloud_rgb", None)
            if cloud_rgb is not None and stride > 1:
                cloud_rgb = cloud_rgb[::stride]
            self.map_cloud_static = cloud
            self.map_cloud_static_rgb = cloud_rgb
            cloud, cloud_rgb = self.merge_traffic_into_map_cloud(
                cloud, cloud_rgb, float(resolution)
            )
            self.encode_publish_map_cloud(cloud, cloud_rgb, stamp)
            return
        self.republish_map_cloud(stamp)

    def publish_camera(self, stamp: Tuple[int, int]) -> None:
        """Publish RGB, depth, and ``CameraInfo`` when enabled and due.

        Args:
            stamp: Message timestamp shared by RGB, depth, and CameraInfo.
        """
        if not self.camera.get("enabled", False):
            return
        if self.camera_elapsed < 1.0 / self.camera["rate_hz"]:
            return
        self.camera_elapsed = 0.0
        with_semantic = bool(
            self.camera.get("semantic_enabled", False)
            and "semantic" in self.bridge.writers
        )
        sampled = self.sensors.sample_camera(
            self.simulator, with_semantic=with_semantic
        )
        if with_semantic:
            color, depth, semantic = sampled
            self.last_rgb = np.asarray(color)
            self.encode_publish_camera(color, depth, stamp, semantic=semantic)
        else:
            color, depth = sampled
            self.last_rgb = np.asarray(color)
            self.encode_publish_camera(color, depth, stamp)

    def publish_imu(
        self,
        yaw: float,
        linear: float,
        stamp: Tuple[int, int],
        dt: float = 0.0,
    ) -> None:
        """Publish IMU when enabled.

        Habitat has no physics IMU. Specific force comes from
        :meth:`Robot.update_inertial`. One control tick may span a large sim
        ``dt`` when lidar hitches (~0.1 s); lightning aborts IMU predict when
        successive sample Δt > 0.1 s. Subdivide the interval at ``rate_hz`` so
        stamped IMU stays dense even if the control loop is slow.

        Args:
            yaw: Current heading (rad).
            linear: Current linear speed (m/s).
            stamp: End-of-interval message timestamp.
            dt: Sim time covered by this control cycle (s).
        """
        if not self.imu.get("enabled", False):
            return
        rate = max(1.0, float(self.imu.get("rate_hz", 50.0)))
        period = 1.0 / rate
        span = max(float(dt), 0.0)
        if span <= 0.0:
            span = period
        # Samples across [t_end - span, t_end]; cap to avoid flood on huge hitch.
        n = max(1, int(math.floor(span / period + 1e-9)))
        n = min(n, 50)
        sub_dt = span / float(n)
        t_end = float(stamp[0]) + float(stamp[1]) * 1e-9
        t_start = t_end - span
        yaw0 = float(getattr(self, "imu_yaw", yaw))
        dyaw = math.atan2(math.sin(float(yaw) - yaw0), math.cos(float(yaw) - yaw0))
        imu_noise = self.imu.get("noise") or {}
        gyro_var = float(imu_noise.get("gyro", 0.0)) ** 2
        accel_var = float(imu_noise.get("accel", 0.0)) ** 2
        frame = self.imu["frame"]
        # Isaac: prefer PhysX IMUSensor when mounted; else plant kinematics.
        isaac_imu = None
        read_imu = getattr(self.simulator, "read_imu", None)
        if callable(read_imu):
            try:
                isaac_imu = read_imu()
            except Exception:
                isaac_imu = None
        # One delay for the whole burst keeps the substeps in order.
        delay = self.sensor_delay("imu")
        for i in range(1, n + 1):
            alpha = float(i) / float(n)
            yaw_i = yaw0 + alpha * dyaw
            t_i = t_start + float(i) * sub_dt
            stamp_i = Clock(start_sec=t_i).stamp()
            if isinstance(isaac_imu, dict) and isaac_imu.get("lin_acc"):
                orientation = tuple(isaac_imu.get("orientation") or (0.0, 0.0, 0.0, 1.0))
                ang = tuple(isaac_imu.get("ang_vel") or (0.0, 0.0, 0.0))
                lin = tuple(isaac_imu.get("lin_acc") or (0.0, 0.0, 0.0))
                # Repeat latest Isaac sample across substeps (sensor owns rate).
                self.publish(
                    "imu",
                    Messages.encode_inertial(
                        stamp_i,
                        frame,
                        orientation,
                        ang,
                        lin,
                        gyro_variance=gyro_var,
                        accel_variance=accel_var,
                    ),
                    sensor="imu",
                    delay=delay,
                )
                continue
            gyro_z, accel_x, accel_y, accel_z = self.robot.update_inertial(
                yaw_i, linear, t_i
            )
            orientation, angular, specific = self.imu_sample(
                frame, yaw_i, gyro_z, (accel_x, accel_y, accel_z)
            )
            self.publish(
                "imu",
                Messages.encode_inertial(
                    stamp_i,
                    frame,
                    orientation,
                    angular,
                    specific,
                    gyro_variance=gyro_var,
                    accel_variance=accel_var,
                ),
                sensor="imu",
                delay=delay,
            )
        self.imu_yaw = float(yaw)

    def imu_sample(
        self,
        frame: str,
        yaw: float,
        gyro_z: float,
        accel: Tuple[float, float, float],
    ) -> Tuple[
        Tuple[float, float, float, float],
        Tuple[float, float, float],
        Tuple[float, float, float],
    ]:
        """Express base-link inertial readings in the mounted IMU frame.

        Habitat has no physics IMU, so the plant integrates yaw rate and
        specific force at ``base_link``. A tilted or arm-mounted sensor sees
        those vectors rotated into its own axes, and its orientation has to
        include the URDF link chain (G1 ``imu_in_torso`` sits above a yawing
        waist joint).

        Args:
            frame: IMU link from ``sensors.imu.frame``.
            yaw: Base heading for this sample (rad).
            gyro_z: Base yaw rate (rad/s).
            accel: Base specific force ``(ax, ay, az)`` (m/s²).

        Returns:
            ``(orientation, angular_velocity, linear_acceleration)``.
        """
        local = None
        rotation_fn = getattr(self.simulator, "link_rotation", None)
        if callable(rotation_fn):
            try:
                local = rotation_fn(str(frame))
            except Exception:
                local = None
        if local is None:
            half = 0.5 * float(yaw)
            return (
                (0.0, 0.0, math.sin(half), math.cos(half)),
                (0.0, 0.0, float(gyro_z)),
                (float(accel[0]), float(accel[1]), float(accel[2])),
            )
        rotation = np.asarray(local, dtype=float).reshape(3, 3)
        cos_y, sin_y = math.cos(float(yaw)), math.sin(float(yaw))
        world = np.array(
            [[cos_y, -sin_y, 0.0], [sin_y, cos_y, 0.0], [0.0, 0.0, 1.0]]
        ) @ rotation
        angular = rotation.T @ np.array([0.0, 0.0, float(gyro_z)])
        specific = rotation.T @ np.asarray(accel, dtype=float).reshape(3)
        return (
            Messages.rotation_to_quaternion(world),
            (float(angular[0]), float(angular[1]), float(angular[2])),
            (float(specific[0]), float(specific[1]), float(specific[2])),
        )

    def publish_tf(self, stamp: Tuple[int, int]) -> None:
        """Publish robot TF for Autoviz / Cartographer / planning.

        - ``nav``: ``map→odom`` corrects wheel drift so ``map→base`` = GT (laser
          rays are cast from GT; identity ``map→odom`` misplaces ``/scan`` on the
          GT map). ``odom→base_footprint`` stays wheel odometry.
        - ``slam``: only ``odom→base_footprint`` (+ URDF); the localization
          backend owns ``map→odom``.
        """
        if not self.tf_cfg.get("enabled", False):
            return
        map_frame = self.robot_cfg.get("map_frame", "map")
        odom_frame = self.odom["frame"]
        odom_child = self.odom_child_frame()
        body_frame = self.body_frame()
        # Must match /odom (wheel pose), not ground truth. Planar odom uses z=0;
        # URDF base_footprint→base_link carries clearance (not ground_height).
        ox, oy, oyaw = self.robot.odometry_pose()
        publish_map_odom = bool(self.tf_cfg.get("publish_map_odom", True))
        # Drift-corrected map→odom so Autoviz LaserScan (GT rays) lands on GT map.
        mx, my, myaw = self.robot.map_to_odom(
            self.robot.pose(), self.robot.odometry_pose()
        )
        terrain_z = float(getattr(self.simulator, "z", 0.0) or 0.0)
        # URDF root (`base`) sits above the sole; placing it on the stair top
        # drives legs through the tread. A free-base plant already stores base z.
        root_h = float(self.robot_cfg.get("root_height", 0.0) or 0.0)
        if bool(getattr(self.simulator, "dynamic_base", False)):
            base_z = terrain_z
        else:
            base_z = terrain_z + root_h
        map_odom = Messages.encode_transform(
            stamp, map_frame, odom_frame, (mx, my, 0.0), myaw
        )
        dynamic = [
            Messages.encode_transform(
                stamp, odom_frame, odom_child,
                (ox, oy, base_z), oyaw
            ),
        ]
        if publish_map_odom:
            dynamic.insert(0, map_odom)
        # map→odom is dynamic (tracks odom drift); never latch it on /tf_static.
        # tf2/Atlas: stamp 0 marks a timeless static edge. Non-zero sim stamps
        # age out (>100 ms) and Atlas skips map→odom as "invalid or stale TF".
        static_stamp = (0, 0)
        mounts = []
        camera_frame = str(self.camera.get("frame") or "").strip()
        camera_mounted = False
        urdf = getattr(self.simulator, "urdf", None) if self.simulator is not None else None
        if urdf is None:
            urdf = self.footprint_urdf()
        if capability(self.simulator, "fallback_camera_tf") and urdf is None:
            eye = float(self.camera.get("sensor_height", 0.6))
            frame = str(self.camera.get("frame") or "camera_link")
            mounts.append(
                Messages.encode_transform(
                    static_stamp, body_frame, frame, (0.0, 0.0, eye), 0.0
                )
            )
            camera_mounted = True
        elif urdf is not None:
            from autosim.robot.joints import load_joints, joint_transform

            joint_defs = getattr(urdf, "scalar_joints", None)
            if joint_defs is None:
                joint_defs = load_joints(urdf.path)
                urdf.scalar_joints = joint_defs
            state_fn = getattr(self.simulator, "joint_states", None)
            positions = state_fn() if callable(state_fn) else {}
            for child, (parent, xyz) in urdf.parents.items():
                if child == odom_child:
                    continue
                # Full joint RPY (wheel joints use roll=±π/2); yaw-only breaks meshes.
                rpy = urdf.joint_rpy.get(
                    child, (0.0, 0.0, float(urdf.joint_yaw.get(child, 0.0)))
                )
                name = urdf.joint_name.get(child)
                joint = joint_defs.get(name)
                if joint is not None and name in positions:
                    xyz, quaternion = joint_transform(
                        xyz, rpy, urdf.joint_axis.get(child, (1, 0, 0)),
                        joint.kind, positions[name],
                    )
                    transform = Messages.encode_transform(stamp, parent, child, xyz)
                    rotation = transform.transform.rotation
                    rotation.x, rotation.y, rotation.z, rotation.w = quaternion
                    dynamic.append(transform)
                else:
                    mounts.append(Messages.encode_transform(
                        static_stamp, parent, child, xyz, rpy=rpy,
                    ))
            if capability(self.simulator, "fallback_camera_tf"):
                # Prefer URDF camera_link; else place optics at sensor_height.
                cam_frame = str(self.camera.get("frame") or "camera_link")
                if cam_frame not in urdf.parents and cam_frame != urdf.root:
                    eye = float(self.camera.get("sensor_height", 0.6))
                    mounts.append(
                        Messages.encode_transform(
                            static_stamp, body_frame, cam_frame, (0.0, 0.0, eye), 0.0
                        )
                    )
                    camera_mounted = True
            laser_frame = str(self.lidar_2d.get("frame") or "laser_link")
            if laser_frame not in urdf.parents and laser_frame != urdf.root:
                # Articulated models carry no lidar link; publish the mount so
                # /scan has a parent instead of a dangling frame.
                mount = getattr(self.simulator, "lidar_mount", None)
                xyz = mount() if callable(mount) else (0.0, 0.0, 0.2)
                mounts.append(
                    Messages.encode_transform(
                        static_stamp, body_frame, laser_frame, xyz
                    )
                )
        else:
            mounts.append(
                Messages.encode_transform(
                    static_stamp,
                    body_frame,
                    self.lidar_2d.get("frame", "laser_link"),
                    (0.0, 0.0, 0.2),
                )
            )
        urdf_links = set(urdf.parents) if urdf is not None else set()
        optical = str(self.camera.get("optical_frame") or "").strip()
        if optical and camera_frame and optical != camera_frame:
            # Images are stamped optical because pinhole pixels are x-right,
            # y-down, z-forward.  A plain URDF link has no such child, so hang
            # one here: body x → optical z, body y → optical -x.
            if camera_frame in urdf_links or camera_mounted or (
                urdf is not None and camera_frame == urdf.root
            ):
                mounts.append(
                    Messages.encode_transform(
                        static_stamp,
                        camera_frame,
                        optical,
                        (0.0, 0.0, 0.0),
                        rpy=(-0.5 * math.pi, 0.0, -0.5 * math.pi),
                    )
                )
        for camera in self.surround:
            if camera.frame in urdf_links:
                continue
            mounts.append(
                Messages.encode_transform(
                    static_stamp,
                    body_frame,
                    camera.frame,
                    (camera.x, camera.y, camera.z),
                    camera.yaw,
                )
            )
        if self.topdown is not None:
            td_frame = str(self.topdown.get("frame") or "topdown_link")
            if td_frame not in urdf_links:
                # ROS z-up: camera above base; pitch −π/2 looks at the floor.
                mounts.append(
                    Messages.encode_transform(
                        static_stamp,
                        body_frame,
                        td_frame,
                        (0.0, 0.0, float(self.topdown["height_m"])),
                        rpy=(-0.5 * math.pi, 0.0, 0.0),
                    )
                )
        if self.chase is not None:
            chase_frame = str(self.chase.get("frame") or "chase_link")
            if chase_frame not in urdf_links:
                xyz, rpy = chase_body_mount(self.chase)
                # Same stamp as odom→base so Autoviz lookup(map, chase_link)
                # rides the chassis. Stamp-0 static was composed in the fixed
                # frame when the parent chain dropped, so the axes flew.
                dynamic.append(
                    Messages.encode_transform(
                        stamp, body_frame, chase_frame, xyz, rpy=rpy
                    )
                )
        # Dynamic and fixed edges must never have duplicate publishers. Static
        # transforms are periodically repeated because Autolink writers are
        # volatile rather than latched.
        self.bridge.publish("tf", Messages.encode_tf_message(dynamic))
        if self.tf_static_elapsed >= TF_STATIC_REPUBLISH_SEC:
            self.bridge.publish(
                "tf_static", Messages.encode_tf_message(mounts)
            )
            self.tf_static_elapsed = 0.0

    def publish_clock(self, stamp: Tuple[int, int]) -> None:
        """Publish simulation ``/clock`` when enabled."""
        if not self.clock_cfg.get("enabled", False):
            return
        self.bridge.publish("clock", Messages.encode_clock(stamp))

    def publish_truth(self, stamp: Tuple[int, int]) -> None:
        """Publish ground-truth pose and optional odometry.

        ``gt_pose`` remains the compact backwards-compatible stream. When
        ``robot.truth.odometry_channel`` is non-empty, ``gt_odom`` carries the
        same pose and timestamp as a ``map`` to ``base_link`` odometry sample
        so localization systems can consume truth without a message adapter.

        Args:
            stamp: Message timestamp.
        """
        if not self.robot_cfg["truth"]["enabled"]:
            return
        tx, ty, tyaw = self.robot.ground_truth()
        if not Messages.planar_odometry_finite(tx, ty, tyaw):
            logger.warning(
                "skipping ground-truth publish: non-finite pose "
                "(x=%r y=%r yaw=%r)",
                tx,
                ty,
                tyaw,
            )
            return
        self.bridge.publish(
            "gt_pose",
            Messages.encode_pose_stamped(tx, ty, tyaw, stamp, self.robot_cfg["map_frame"]),
        )
        if "gt_odom" not in self.bridge.writers:
            return
        linear, angular = self.robot.velocity()
        if not Messages.planar_odometry_finite(tx, ty, tyaw, linear, angular):
            logger.warning(
                "skipping /gt/odometry publish: non-finite twist "
                "(linear=%r angular=%r)",
                linear,
                angular,
            )
            return
        ground_truth_odometry = Messages.encode_odometry(
            tx,
            ty,
            tyaw,
            linear,
            angular,
            stamp,
            self.robot_cfg["map_frame"],
            "base_link",
        )
        # Ground truth describes base_link directly; its height is normally
        # supplied by the fixed base_footprint -> base_link URDF joint.
        ground_truth_odometry.pose.pose.pose.position.z = float(
            self.robot_cfg.get("base_link_height", 0.0)
        )
        self.bridge.publish("gt_odom", ground_truth_odometry)

    @staticmethod
    def main(argv: Optional[list[str]] = None) -> None:
        """CLI entry: select a scene/robot/sensors and start the runner.

        Args:
            argv: Argument vector; defaults to ``sys.argv``.
        """
        parser = argparse.ArgumentParser(
            prog="autosim",
            description="Run the autosim sensor-actuator bridge.",
            epilog=(
                "defaults via scripts/run.py: -b habitat -m slam "
                "-s kEZ7cmS4wCh -r turtlebot3\n"
                "examples:\n"
                "  autosim -b habitat -m slam -s kEZ7cmS4wCh -r turtlebot3\n"
                "  autosim -m nav -s empty -r google_robot\n"
                "  autosim -b fake\n"
                "  autosim -b mujoco -m nav\n"
                "  autosim -b gzsim -m nav"
            ),
            formatter_class=argparse.RawDescriptionHelpFormatter,
        )
        parser.add_argument(
            "-b",
            "--backend",
            choices=("habitat", "fake", "isaac", "mujoco", "gzsim"),
            help="platform base config (config/{backend}.yaml); ignored if --config set",
        )
        parser.add_argument(
            "-c",
            "--config",
            type=FilePath,
            default=None,
            help="base YAML (default: config/{backend}.yaml, backend=habitat)",
        )
        parser.add_argument(
            "-m",
            "--mode",
            choices=("nav", "slam"),
            help="nav (GT map + map→odom) or slam (localization owns map→odom)",
        )
        parser.add_argument(
            "-s",
            "--scene",
            help="scene name from --list, scene YAML, GLB/USD path, or empty",
        )
        parser.add_argument(
            "-r",
            "--robot",
            help="robot name from --list or a robot YAML path",
        )
        parser.add_argument(
            "-p",
            "--people",
            default=None,
            help="0/1: Habitat pedestrians+humanoids or Isaac HuNav",
        )
        parser.add_argument(
            "-l",
            "--list",
            action="store_true",
            help="list available backends, modes, scenes, and robots",
        )
        parser.add_argument(
            "--check-config",
            action="store_true",
            help=(
                "validate the composed config and every asset it references, "
                "then exit without starting Habitat"
            ),
        )
        parser.add_argument(
            "--print-config",
            action="store_true",
            help="print the composed config as YAML and exit",
        )
        args = parser.parse_args(argv)
        if args.list:
            print(format_catalog())
            return
        from autosim.runtime.presets import backend_config_path

        config_path = args.config
        if config_path is None:
            config_path = backend_config_path(args.backend or "habitat")
        try:
            selectors = (
                args.scene is not None
                or args.robot is not None
                or args.mode is not None
                or args.people is not None
            )
            if not selectors:
                settings = Config.load(config_path)
            else:
                settings = compose_config(
                    config_path,
                    scene=args.scene,
                    robot=args.robot,
                    mode=args.mode,
                    people=args.people,
                )
        except ValueError as error:
            parser.error(str(error))
        if args.print_config:
            import yaml as _yaml

            print(
                _yaml.safe_dump(
                    settings.data, sort_keys=False, default_flow_style=False
                ).rstrip()
            )
            return
        if args.check_config:
            try:
                lines = Config.preflight(settings.data)
            except ValueError as error:
                parser.error(str(error))
            print("\n".join(lines))
            print("ok: config is valid")
            return
        try:
            with InstanceLock.from_environment(config_path):
                Runner(settings).run()
        except KeyboardInterrupt:
            logger.info("interrupted")
            try:
                from autosim.runtime.process import stop_all_autosim

                stop_all_autosim()
            except Exception as exc:
                logger.warning("failed to stop autosim processes: %s", exc)
        except InstanceLockError as error:
            parser.error(str(error))
