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

"""YAML configuration load and startup validation for autosim."""

from __future__ import annotations

import copy
import os
import re
from pathlib import Path
from typing import Any, Dict, Mapping, MutableMapping, Union

import yaml

from autosim.bridge.cameras import camera_rig, covers_full_circle, resolve_surround
from autosim.bridge.stitch import panorama_spec
from autosim.robot.urdf import UrdfModel


class Config:
    """Validated habitat/robot/sensor configuration."""

    REQUIRED_SENSOR_KEYS = ("lidar_2d", "lidar_3d", "camera", "imu", "odom")

    def __init__(self, data: MutableMapping[str, Any]) -> None:
        """Wrap an already-validated mapping.

        Args:
            data: Config dict from :meth:`load`.
        """
        self.data = data

    def __getitem__(self, key: str) -> Any:
        """Top-level lookup.

        Args:
            key: e.g. ``habitat``.

        Returns:
            Mapped value.

        Raises:
            KeyError: Missing key.
        """
        return self.data[key]

    def get(self, key: str, default: Any = None) -> Any:
        """Top-level lookup with default.

        Args:
            key: Top-level key.
            default: Fallback when absent.

        Returns:
            Value or ``default``.
        """
        return self.data.get(key, default)

    def channel_map(self) -> Dict[str, str]:
        """Logical bridge keys → channel names."""
        robot = self.data["habitat"]["robot"]
        truth = robot["truth"]
        sensors = self.data["habitat"]["sensors"]
        mapping = self.data["habitat"].get("map") or {}
        ply = mapping.get("ply") or {}
        grid = mapping.get("grid") or {}
        tf_cfg = robot.get("tf") or {}
        clock_cfg = robot.get("clock") or {}
        footprint_cfg = robot.get("footprint") or {}
        channels = {
            "cmd_vel": robot["cmd_vel"],
            "scan": sensors["lidar_2d"]["channel"],
            "points": sensors["lidar_3d"]["channel"],
            "rgb": sensors["camera"]["rgb_channel"],
            "depth": sensors["camera"]["depth_channel"],
            "camera_info": sensors["camera"]["info_channel"],
            "imu": sensors["imu"]["channel"],
            "odom": sensors["odom"]["channel"],
            "gt_pose": truth["channel"],
            "map_grid": grid.get("channel", "/map"),
            "tf": tf_cfg.get("channel", "/tf"),
            "tf_static": tf_cfg.get("static_channel", "/tf_static"),
            "clock": clock_cfg.get("channel", "/clock"),
        }
        ground_truth_odometry_channel = str(
            truth.get("odometry_channel") or ""
        ).strip()
        if ground_truth_odometry_channel:
            channels["gt_odom"] = ground_truth_odometry_channel
        joint_cfg = sensors.get("joint_states") or {}
        from autosim.bridge.stereo import stereo_cameras

        for camera in stereo_cameras(sensors):
            channels[camera['rgb_key']] = camera['rgb_channel']
            channels[camera['info_key']] = camera['info_channel']
        from autosim.bridge.range import range_sensors

        for index, spec in enumerate(range_sensors(sensors)):
            channels[f'range_{index}'] = spec['channel']
        joint_command = robot.get("joint_command") or {}
        if isinstance(joint_command, Mapping) and joint_command.get("enabled", False):
            channels["joint_command"] = joint_command.get("channel", "/joint_commands")
        joint_trajectory = robot.get("joint_trajectory") or {}
        if isinstance(joint_trajectory, Mapping) and joint_trajectory.get(
            "enabled", False
        ):
            channels["joint_trajectory"] = joint_trajectory.get(
                "channel", "/arm_controller/joint_trajectory"
            )
        gripper_trajectory = robot.get("gripper_trajectory") or {}
        if isinstance(gripper_trajectory, Mapping) and gripper_trajectory.get(
            "enabled", False
        ):
            channels["gripper_trajectory"] = gripper_trajectory.get(
                "channel", "/gripper_controller/joint_trajectory"
            )
        channels["object_pose"] = "/autosim/object_pose"
        status_cfg = robot.get("status") or {}
        if isinstance(status_cfg, Mapping) and status_cfg.get("enabled", False):
            channels["status"] = str(
                status_cfg.get("channel") or "/autosim/status"
            )
        if isinstance(joint_cfg, Mapping) and joint_cfg.get("enabled", False):
            channels["joint_states"] = str(
                joint_cfg.get("channel") or "/joint_states"
            )
        if isinstance(footprint_cfg, Mapping) and footprint_cfg.get("enabled", False):
            channels["footprint"] = footprint_cfg.get("channel", "/footprint")
        odom_cfg = sensors.get("odom") or {}
        path_channel = str(odom_cfg.get("path_channel") or "").strip()
        if path_channel:
            channels["odom_path"] = path_channel
        camera_cfg = sensors.get("camera") or {}
        if camera_cfg.get("semantic_enabled", False):
            semantic_channel = str(camera_cfg.get("semantic_channel") or "").strip()
            if semantic_channel:
                channels["semantic"] = semantic_channel
            semantic_ids_channel = str(camera_cfg.get("semantic_ids_channel") or "").strip()
            if semantic_ids_channel:
                channels["semantic_ids"] = semantic_ids_channel
        depth_points_channel = str(camera_cfg.get("depth_points_channel") or "").strip()
        if depth_points_channel:
            channels["depth_points"] = depth_points_channel
        fov_marker_channel = str(camera_cfg.get("fov_marker_channel") or "").strip()
        if fov_marker_channel:
            channels["fov_marker"] = fov_marker_channel
        for camera in resolve_surround(camera_rig(sensors)):
            channels[camera.rgb_key] = camera.rgb_channel
            channels[camera.info_key] = camera.info_channel
        pano = panorama_spec(sensors)
        if pano is not None:
            channels["surround_panorama"] = pano["channel"]
        from autosim.bridge.chase import chase_spec
        from autosim.bridge.topdown import topdown_spec

        topdown = topdown_spec(sensors)
        if topdown is not None:
            channels["topdown_rgb"] = topdown["channel"]
            channels["topdown_info"] = topdown["info_channel"]
        chase = chase_spec(sensors)
        if chase is not None:
            channels["chase_rgb"] = chase["channel"]
            channels["chase_info"] = chase["info_channel"]
        ply_channel = str(ply.get("channel") or "").strip()
        if ply_channel:
            channels["map_cloud"] = ply_channel
        # Autoviz RobotModel needs /robot_description when a URDF is configured.
        # Resolve profile defaults — YAML may only set ``profile`` without urdf.
        from autosim.robot.profiles import apply_profile

        robot_resolved = apply_profile(robot)
        urdf = str(robot_resolved.get("urdf") or "").strip()
        desc_channel = str(
            robot_resolved.get("description_channel")
            or robot.get("description_channel")
            or ""
        ).strip()
        if urdf:
            channels["robot_description"] = desc_channel or "/robot_description"
        scenario = self.data["habitat"].get("scenario") or {}
        obstacle = scenario.get("obstacle") or {}
        if isinstance(obstacle, Mapping) and obstacle.get("enabled", False):
            channels["dynamic_obstacles"] = "/dynamic_obstacles"
        for backend_key in ("mujoco", "gzsim"):
            block = self.data["habitat"].get(backend_key) or {}
            if isinstance(block, Mapping):
                scene_markers = str(block.get("scene_markers_channel") or "").strip()
                if scene_markers:
                    channels["scene_markers"] = scene_markers
                    break
        goal_follow = self.data["habitat"].get("goal_follow") or {}
        if isinstance(goal_follow, Mapping) and goal_follow.get("enabled", False):
            channels["goal_pose"] = str(
                goal_follow.get("goal_channel") or "/goal_pose"
            )
            channels["plan"] = str(goal_follow.get("plan_channel") or "/plan")
        hunav = self.data["habitat"].get("hunav")
        if isinstance(hunav, Mapping) and hunav.get("publish_agents", True):
            channels["hunav_agents"] = str(
                hunav.get("agents_channel") or "/hunav/agents"
            )
        return channels

    @classmethod
    def load(cls, source: Union[str, Path, Mapping[str, Any]]) -> "Config":
        """Load YAML path or in-memory mapping, then validate.

        A file may start with ``extends: base.yaml`` (or a list of paths).
        Parents are resolved relative to the file that names them, merged
        left to right, and this file's keys win. Mappings merge recursively;
        lists and scalars replace the inherited value.

        Args:
            source: File path or mapping.

        Returns:
            Validated :class:`Config`.

        Raises:
            ValueError: Bad source or validation failure.
            OSError: File unreadable.
        """
        data = cls.read(source)
        if not isinstance(data, dict):
            raise ValueError("config root must be a mapping")
        cls.fill_omitted_sensors(data)
        cls.validate(data)
        return cls(data)

    @classmethod
    def read(cls, source: Union[str, Path, Mapping[str, Any]]) -> Dict[str, Any]:
        """Read a YAML path or mapping and resolve its ``extends`` chain.

        This is the unvalidated counterpart to :meth:`load`.  It is useful for
        composing a base config with scene/robot fragments before the final
        validation pass.

        Args:
            source: YAML path or in-memory mapping.

        Returns:
            Merged configuration mapping.

        Raises:
            ValueError: Unsupported source or invalid ``extends`` chain.
            OSError: File unreadable.
        """
        if isinstance(source, (str, Path)):
            return cls._load_yaml(Path(source))
        if isinstance(source, Mapping):
            return cls._expand_env(
                cls._merge_extends(dict(source), Path.cwd(), ())
            )
        raise ValueError(f"unsupported config source: {type(source)!r}")

    @classmethod
    def _load_yaml(cls, path: Path, seen: tuple[Path, ...] = ()) -> Dict[str, Any]:
        """Read one YAML file and resolve its ``extends`` chain."""
        path = Path(path).expanduser()
        if not path.is_absolute():
            path = Path.cwd() / path
        path = path.resolve()
        if path in seen:
            chain = " -> ".join(str(item) for item in (*seen, path))
            raise ValueError(f"config extends cycle: {chain}")
        with path.open("r", encoding="utf-8") as handle:
            data = yaml.safe_load(handle)
        if data is None:
            data = {}
        if not isinstance(data, dict):
            raise ValueError(f"config root must be a mapping: {path}")
        return cls._expand_env(
            cls._merge_extends(data, path.parent, (*seen, path))
        )

    @classmethod
    def _merge_extends(
        cls,
        data: MutableMapping[str, Any],
        base_dir: Path,
        seen: tuple[Path, ...],
    ) -> Dict[str, Any]:
        """Merge ``extends`` parents (left to right) under this file's keys."""
        extends = data.pop("extends", None)
        if extends is None:
            return copy.deepcopy(dict(data))
        parents = [extends] if isinstance(extends, str) else extends
        if not isinstance(parents, (list, tuple)) or not parents:
            raise ValueError(
                "config extends must be a path or a non-empty list of paths"
            )
        merged: Dict[str, Any] = {}
        for parent in parents:
            if not isinstance(parent, str) or not parent.strip():
                raise ValueError("config extends entries must be non-empty strings")
            parent_path = Path(parent).expanduser()
            if not parent_path.is_absolute():
                parent_path = base_dir / parent_path
            merged = cls._deep_merge(merged, cls._load_yaml(parent_path, seen))
        return cls._deep_merge(merged, data)

    _ENV_PATTERN = re.compile(r"\$\{([A-Za-z_][A-Za-z0-9_]*)(?::-([^}]*))?\}")

    @classmethod
    def _expand_env(cls, value: Any, path: str = "") -> Any:
        """Expand ``${VAR}`` / ``${VAR:-default}`` in every string value."""
        if isinstance(value, str):
            def replace(match: re.Match[str]) -> str:
                name, default = match.group(1), match.group(2)
                if name in os.environ:
                    return os.environ[name]
                if default is not None:
                    return default
                where = f" at {path}" if path else ""
                raise ValueError(
                    f"config environment variable {name} is not set{where}"
                )

            return cls._ENV_PATTERN.sub(replace, value)
        if isinstance(value, Mapping):
            return {
                key: cls._expand_env(item, f"{path}.{key}" if path else str(key))
                for key, item in value.items()
            }
        if isinstance(value, list):
            return [
                cls._expand_env(item, f"{path}[{index}]")
                for index, item in enumerate(value)
            ]
        return value

    @classmethod
    def _deep_merge(
        cls, base: Mapping[str, Any], override: Mapping[str, Any]
    ) -> Dict[str, Any]:
        """Recursively merge mappings; lists and scalars replace the parent."""
        result: Dict[str, Any] = copy.deepcopy(dict(base))
        for key, value in override.items():
            current = result.get(key)
            if isinstance(value, Mapping) and isinstance(current, Mapping):
                result[key] = cls._deep_merge(current, value)
            else:
                result[key] = copy.deepcopy(value)
        return result

    @classmethod
    def fill_omitted_sensors(cls, data: MutableMapping[str, Any]) -> None:
        """Insert a disabled stub for every sensor block a config omits.

        The runner indexes a fixed set of blocks. Filling omitted stubs keeps
        paths uniform: a missing block means "off", never "KeyError".
        """
        habitat = data.get("habitat")
        if not isinstance(habitat, dict):
            return
        robot = habitat.get("robot")
        if isinstance(robot, dict) and "truth" not in robot:
            robot["truth"] = {
                "enabled": False,
                "channel": "/gt/pose",
                "odometry_channel": "",
            }
        sensors = habitat.get("sensors")
        if not isinstance(sensors, dict):
            return
        stubs: Dict[str, Dict[str, Any]] = {
            "lidar_2d": {
                "enabled": False,
                "channel": "/scan",
                "frame": "laser_link",
                "angle_min": -3.14159,
                "angle_max": 3.14159,
                "range_min": 0.1,
                "range_max": 30.0,
                "num_beams": 1,
                "noise": 0.0,
            },
            "lidar_3d": {
                "enabled": False,
                "channel": "/points",
                "frame": "laser_link",
                "horizontal": {
                    "angle_min": -3.14159,
                    "angle_max": 3.14159,
                    "num_beams": 1,
                },
                "vertical": {"angle_min": -0.1, "angle_max": 0.1, "num_rings": 1},
                "range_min": 0.1,
                "range_max": 30.0,
                "noise": 0.0,
            },
            "camera": {
                "enabled": False,
                "width": 640,
                "height": 480,
                "hfov_deg": 90.0,
                "rgb_channel": "/camera/rgb/image_raw",
                "depth_channel": "/camera/depth/image_raw",
                "info_channel": "/camera/camera_info",
                "frame": "camera_link",
                "rate_hz": 15.0,
                "noise": {"depth": 0.0},
            },
            "imu": {
                "enabled": False,
                "channel": "/imu",
                "frame": "imu_link",
                "rate_hz": 50.0,
                "noise": {"gyro": 0.0, "accel": 0.0},
            },
            "odom": {
                "enabled": False,
                "channel": "/odom",
                "frame": "odom",
                "child_frame": "base_footprint",
                "noise": 0.0,
            },
            "stereo": {
                "enabled": False,
                "width": 640,
                "height": 480,
                "hfov_deg": 60.0,
                "rate_hz": 15.0,
                "baseline_m": 0.12,
            },
            "range": {
                "enabled": False,
                "rate_hz": 15.0,
                "min_range": 0.02,
                "max_range": 4.0,
                "cone_deg": 0.0,
                "samples": 1,
                "sensors": {},
            },
            "joint_states": {
                "enabled": False,
                "channel": "/joint_states",
            },
            "topdown": {
                "enabled": False,
                "width": 1024,
                "height": 1024,
                "rate_hz": 15.0,
                "channel": "/camera/topdown/image_raw",
                "info_channel": "/camera/topdown/camera_info",
            },
            "chase": {
                "enabled": False,
                "width": 640,
                "height": 480,
                "distance_m": 3.0,
                "height_m": 2.0,
                "rate_hz": 15.0,
                "channel": "/camera/chase/image_raw",
                "info_channel": "/camera/chase/camera_info",
            },
            # Camera table: an empty table means "no surround rig".
            "cameras": {},
            "panorama": {
                "enabled": False,
                "channel": "/surround/panorama",
                "width": 1920,
                "height": 960,
            },
        }
        for key, stub in stubs.items():
            if key not in sensors:
                sensors[key] = stub

    @classmethod
    def validate_isaac_usd(cls, habitat: Mapping[str, Any]) -> None:
        """Require a resolvable USD world path for the Isaac backend."""
        from autosim.robot.profiles import resolve_path

        usd = habitat.get("usd") if isinstance(habitat.get("usd"), Mapping) else {}
        world = str(habitat.get("path") or (usd or {}).get("world") or "").strip()
        if not world:
            raise ValueError(
                "habitat.backend=isaac requires habitat.path or habitat.usd.world"
            )
        path = resolve_path(world)
        if not path.is_file():
            raise ValueError(f"habitat Isaac USD world not found: {path}")

    @classmethod
    def validate_urdf(cls, urdf: Any) -> None:
        """Require ``habitat.robot.urdf`` empty or an existing file.

        Args:
            urdf: Path string or empty.

        Raises:
            ValueError: Non-string, missing file, or missing mesh asset.
        """
        if urdf is None:
            return
        if not isinstance(urdf, str):
            raise ValueError("habitat.robot.urdf must be a string")
        path = UrdfModel.resolve(urdf)
        if path is None:
            return
        if not path.is_file():
            raise ValueError(f"habitat.robot.urdf not found: {path}")
        from autosim.robot.urdf import missing_meshes

        missing = missing_meshes(path)
        if missing:
            shown = ", ".join(missing[:6])
            suffix = "" if len(missing) <= 6 else f" (+{len(missing) - 6} more)"
            raise ValueError(
                f"habitat.robot.urdf references missing mesh files: {shown}{suffix}"
            )

    @classmethod
    def require_bool(cls, block: Mapping[str, Any], path: str) -> None:
        """Require ``enabled`` to be a bool.

        Args:
            block: Mapping that must contain ``enabled``.
            path: Dotted path for error messages.

        Raises:
            ValueError: Missing or non-bool ``enabled``.
        """
        if "enabled" not in block or not isinstance(block["enabled"], bool):
            raise ValueError(f"{path}.enabled must be a bool")

    @classmethod
    def validate_control_timing(cls, robot: Mapping[str, Any]) -> None:
        """Validate the control loop rate, watchdog, and cmd_vel message type.

        Args:
            robot: ``habitat.robot`` mapping.

        Raises:
            ValueError: Non-positive rate, negative watchdog, or unknown type.
        """
        import math

        if "control_hz" in robot:
            try:
                rate = float(robot["control_hz"])
            except (TypeError, ValueError) as exc:
                raise ValueError("habitat.robot.control_hz must be a number") from exc
            # Control loop floor: sensors / teleop assume at least 15 Hz.
            if not math.isfinite(rate) or not 15.0 <= rate <= 1000.0:
                raise ValueError(
                    "habitat.robot.control_hz must be in [15, 1000]"
                )
        if "watchdog_sec" in robot:
            try:
                watchdog = float(robot["watchdog_sec"])
            except (TypeError, ValueError) as exc:
                raise ValueError(
                    "habitat.robot.watchdog_sec must be a number"
                ) from exc
            if not math.isfinite(watchdog) or watchdog < 0.0:
                raise ValueError("habitat.robot.watchdog_sec must be >= 0")
        cmd_vel_type = str(robot.get("cmd_vel_type") or "twist_stamped").strip().lower()
        if cmd_vel_type not in ("twist", "twist_stamped"):
            raise ValueError(
                "habitat.robot.cmd_vel_type must be 'twist' or 'twist_stamped'"
            )

    @classmethod
    def validate_gait(cls, robot: Mapping[str, Any]) -> None:
        """Validate the optional visual-gait block against the robot URDF."""
        block = robot.get("gait")
        if block is None:
            return
        if not isinstance(block, Mapping):
            raise ValueError("habitat.robot.gait must be a mapping")
        from autosim.robot.gait import GaitConfig, validate_gait
        from autosim.robot.joints import load_joints

        # Parse even when disabled so a typo in an unused block still fails.
        GaitConfig.from_mapping(block)
        if not bool(block.get("enabled", False)):
            return
        urdf = UrdfModel.resolve(str(robot.get("urdf") or "").strip())
        if urdf is None or not urdf.is_file():
            raise ValueError("habitat.robot.gait requires habitat.robot.urdf")
        validate_gait(load_joints(urdf), block)

    @classmethod
    def validate_sensor_frames(cls, sensors: Mapping[str, Any]) -> None:
        """Require a frame on every enabled sensor that publishes one.

        Args:
            sensors: ``habitat.sensors`` mapping.

        Raises:
            ValueError: Empty or non-string frame on an enabled sensor.
        """
        for key in ("lidar_2d", "lidar_3d", "camera", "imu", "odom"):
            block = sensors.get(key)
            if not isinstance(block, Mapping) or not block.get("enabled", False):
                continue
            if key == "camera" and "optical_frame" in block:
                optical = block.get("optical_frame")
                if not isinstance(optical, str) or not optical.strip():
                    raise ValueError(
                        "habitat.sensors.camera.optical_frame must be "
                        "a non-empty string"
                    )
            # ``follow_urdf`` mounts the camera on the URDF's camera link, so a
            # frame name is optional there.
            if key == "camera" and block.get("follow_urdf", False):
                continue
            frame = block.get("frame")
            if not isinstance(frame, str) or not frame.strip():
                raise ValueError(
                    f"habitat.sensors.{key}.frame must be a non-empty string"
                )
        odom = sensors.get("odom")
        if isinstance(odom, Mapping) and odom.get("enabled", False):
            child = odom.get("child_frame")
            if not isinstance(child, str) or not child.strip():
                raise ValueError(
                    "habitat.sensors.odom.child_frame must be a non-empty string"
                )

    @classmethod
    def validate_lidar_2d(cls, block: Mapping[str, Any]) -> None:
        """Validate planar lidar geometry and enable flag.

        Args:
            block: ``habitat.sensors.lidar_2d``.

        Raises:
            ValueError: Invalid fields.
        """
        cls.require_bool(block, "habitat.sensors.lidar_2d")
        if int(block.get("num_beams", 0)) < 1:
            raise ValueError("habitat.sensors.lidar_2d.num_beams must be >= 1")
        if float(block["angle_max"]) < float(block["angle_min"]):
            raise ValueError("habitat.sensors.lidar_2d angle_max must be >= angle_min")
        if float(block["range_max"]) <= float(block["range_min"]):
            raise ValueError("habitat.sensors.lidar_2d range_max must be > range_min")
        backend = str(block.get("backend") or "rtx").strip().lower()
        if backend not in ("cpu", "rtx", "merge"):
            raise ValueError(
                "habitat.sensors.lidar_2d.backend must be cpu|rtx|merge"
            )

    @classmethod
    def validate_lidar_3d(cls, block: Mapping[str, Any]) -> None:
        """Validate multi-ring lidar geometry and enable flag.

        Args:
            block: ``habitat.sensors.lidar_3d``.

        Raises:
            ValueError: Invalid fields.
        """
        cls.require_bool(block, "habitat.sensors.lidar_3d")
        horizontal = block.get("horizontal")
        vertical = block.get("vertical")
        if not isinstance(horizontal, Mapping) or not isinstance(vertical, Mapping):
            raise ValueError("habitat.sensors.lidar_3d requires horizontal and vertical mappings")
        if int(horizontal.get("num_beams", 0)) < 1:
            raise ValueError("habitat.sensors.lidar_3d.horizontal.num_beams must be >= 1")
        if int(vertical.get("num_rings", 0)) < 1:
            raise ValueError("habitat.sensors.lidar_3d.vertical.num_rings must be >= 1")
        if float(horizontal["angle_max"]) < float(horizontal["angle_min"]):
            raise ValueError("habitat.sensors.lidar_3d.horizontal angle_max must be >= angle_min")
        if float(vertical["angle_max"]) < float(vertical["angle_min"]):
            raise ValueError("habitat.sensors.lidar_3d.vertical angle_max must be >= angle_min")
        if float(block["range_max"]) <= float(block["range_min"]):
            raise ValueError("habitat.sensors.lidar_3d range_max must be > range_min")

    @classmethod
    def require_nonneg(cls, value: Any, path: str) -> float:
        """Require a finite noise stddev ≥ 0.

        Args:
            value: Candidate σ.
            path: Dotted path for errors.

        Returns:
            Parsed float σ.

        Raises:
            ValueError: Missing, non-numeric, or negative.
        """
        try:
            sigma = float(value)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{path} must be a number >= 0") from exc
        if sigma < 0.0:
            raise ValueError(f"{path} must be >= 0")
        return sigma

    @classmethod
    def validate_noise_fields(cls, sensors: Mapping[str, Any]) -> None:
        """Validate Gaussian σ fields on lidar / odom / imu / camera.

        Args:
            sensors: ``habitat.sensors`` mapping.

        Raises:
            ValueError: Negative or malformed noise.
        """
        cls.require_nonneg(sensors["lidar_2d"].get("noise", 0.0), "habitat.sensors.lidar_2d.noise")
        cls.require_nonneg(sensors["lidar_3d"].get("noise", 0.0), "habitat.sensors.lidar_3d.noise")
        cls.require_nonneg(sensors["odom"].get("noise", 0.0), "habitat.sensors.odom.noise")

        imu_noise = sensors["imu"].get("noise", {})
        if imu_noise is None:
            imu_noise = {}
        if not isinstance(imu_noise, Mapping):
            raise ValueError("habitat.sensors.imu.noise must be a mapping")
        cls.require_nonneg(imu_noise.get("gyro", 0.0), "habitat.sensors.imu.noise.gyro")
        cls.require_nonneg(imu_noise.get("accel", 0.0), "habitat.sensors.imu.noise.accel")
        cls.require_nonneg(
            sensors["imu"].get("gravity", 0.0), "habitat.sensors.imu.gravity"
        )

        cam_noise = sensors["camera"].get("noise", {})
        if cam_noise is None:
            cam_noise = {}
        if not isinstance(cam_noise, Mapping):
            raise ValueError("habitat.sensors.camera.noise must be a mapping")
        cls.require_nonneg(cam_noise.get("depth", 0.0), "habitat.sensors.camera.noise.depth")

    @classmethod
    def validate_surround(cls, block: Any, urdf: str = "") -> None:
        """Validate optional 4/6-camera BEV rig.

        Args:
            block: Camera table, legacy surround block, or ``None``.
            urdf: Robot URDF path. Camera frames are read from it.

        Raises:
            ValueError: Count, FOV, frame, or size cannot cover 360°.
        """
        if block is None:
            return
        if not isinstance(block, Mapping):
            raise ValueError("habitat.sensors.cameras must be a mapping")
        # A legacy ``surround`` block may ship disabled; only validate a rig
        # that is actually enabled.
        if "enabled" in block and not bool(block.get("enabled", False)):
            return
        model = UrdfModel.load(str(urdf or "")) if str(urdf or "").strip() else None
        cameras = resolve_surround(block, urdf=model)
        if len(cameras) not in (4, 6):
            raise ValueError("habitat.sensors.surround must enable 4 or 6 cameras")
        for camera in cameras:
            if camera.hfov_deg <= 0.0 or camera.hfov_deg >= 180.0:
                raise ValueError(f"surround camera {camera.name} hfov_deg must be in (0, 180)")
            if camera.vfov_deg <= 0.0 or camera.vfov_deg >= 180.0:
                raise ValueError(f"surround camera {camera.name} vfov_deg must be in (0, 180)")
            if camera.width < 1 or camera.height < 1:
                raise ValueError(f"surround camera {camera.name} width/height must be >= 1")
            if camera.rate_hz <= 0.0:
                raise ValueError(f"surround camera {camera.name} rate_hz must be > 0")
        if not covers_full_circle(cameras):
            raise ValueError("surround rig does not cover 360°")

    @classmethod
    def validate(cls, data: Mapping[str, Any]) -> None:
        """Validate habitat robot and sensor channel settings.

        Args:
            data: Root config mapping.

        Raises:
            ValueError: Structure, channel, or geometry errors.
        """
        from autosim.runtime import schema as config_schema

        # Reject unknown keys first: a misspelled field would otherwise fall
        # back to its default and look like the config was honoured.
        config_schema.check(data)

        habitat = data.get("habitat")
        if not isinstance(habitat, Mapping):
            raise ValueError("habitat must be a mapping")

        mode = habitat.get("mode", "nav")
        if mode is not None:
            if not isinstance(mode, str) or str(mode).strip().lower() not in ("slam", "nav"):
                raise ValueError("habitat.mode must be 'slam' or 'nav'")

        backend = str(habitat.get("backend", "habitat")).strip().lower()
        if backend not in ("fake", "habitat", "isaac", "mujoco", "gzsim"):
            raise ValueError(
                "habitat.backend must be 'fake', 'habitat', 'isaac', 'mujoco', or 'gzsim'"
            )

        robot = habitat.get("robot")
        if not isinstance(robot, Mapping):
            raise ValueError("habitat.robot must be a mapping")
        from autosim.robot.profiles import apply_profile, get_profile

        profile_name = str(robot.get("profile") or "").strip()
        if profile_name:
            try:
                get_profile(profile_name)
            except KeyError as exc:
                raise ValueError(str(exc)) from exc
        robot_resolved = apply_profile(robot)
        truth = robot.get("truth")
        if not isinstance(truth, Mapping) or "enabled" not in truth:
            raise ValueError("habitat.robot.truth.enabled required")
        if not isinstance(robot.get("cmd_vel"), str) or not robot["cmd_vel"].strip():
            raise ValueError("empty channel name: habitat.robot.cmd_vel")
        if not isinstance(truth.get("channel"), str) or not truth["channel"].strip():
            raise ValueError("empty channel name: habitat.robot.truth.channel")
        odometry_channel = truth.get("odometry_channel", "")
        if not isinstance(odometry_channel, str):
            raise ValueError(
                "habitat.robot.truth.odometry_channel must be a string"
            )
        cls.validate_urdf(robot_resolved.get("urdf", ""))
        cls.validate_joint_control(robot_resolved, sensors=habitat.get("sensors") or {}, backend=backend)
        cls.require_nonneg(robot.get("max_linear", 0.0), "habitat.robot.max_linear")
        cls.require_nonneg(robot.get("max_angular", 0.0), "habitat.robot.max_angular")
        cls.require_nonneg(
            robot.get("max_linear_accel", 0.0), "habitat.robot.max_linear_accel"
        )
        cls.require_nonneg(
            robot.get("max_linear_decel", 0.0), "habitat.robot.max_linear_decel"
        )
        cls.require_nonneg(
            robot.get("max_angular_accel", 0.0), "habitat.robot.max_angular_accel"
        )
        cls.validate_control_timing(robot)
        cls.validate_gait(robot_resolved)
        if "block_motion" in robot and not isinstance(robot.get("block_motion"), bool):
            raise ValueError("habitat.robot.block_motion must be a bool")

        sensors = habitat.get("sensors")
        if not isinstance(sensors, Mapping):
            raise ValueError("habitat.sensors must be a mapping")
        for key in cls.REQUIRED_SENSOR_KEYS:
            if key not in sensors or not isinstance(sensors[key], Mapping):
                raise ValueError(f"missing habitat.sensors.{key}")

        cls.validate_lidar_2d(sensors["lidar_2d"])
        cls.validate_lidar_3d(sensors["lidar_3d"])
        cls.validate_sensor_frames(sensors)
        cls.validate_noise_fields(sensors)
        cls.validate_surround(camera_rig(sensors), robot_resolved.get("urdf", ""))
        cls.validate_topdown(sensors.get("topdown"))
        cls.validate_chase(sensors.get("chase"))
        from autosim.bridge.stereo import stereo_cameras

        stereo = stereo_cameras(sensors)
        if stereo:
            if backend not in ('habitat', 'gzsim'):
                raise ValueError('stereo head cameras currently require the Habitat or gzsim backend')
            model = UrdfModel.load(robot_resolved.get('urdf', ''))
            if model is None:
                raise ValueError('stereo cameras require a URDF')
            for camera in stereo:
                model.link_transform(camera['frame'])
        from autosim.bridge.range import range_sensors

        beams = range_sensors(sensors)
        if beams:
            if backend not in ('habitat', 'gzsim'):
                raise ValueError('range sensors currently require the Habitat or gzsim backend')
            model = UrdfModel.load(robot_resolved.get('urdf', ''))
            if model is None:
                raise ValueError('range sensors require a URDF')
            for spec in beams:
                model.link_transform(spec['frame'])
        cls.validate_footprint(robot.get("footprint"), robot_resolved.get("urdf", ""))
        scenario_on = cls.validate_scenario(habitat.get("scenario"))
        if backend == "fake" and not scenario_on:
            raise ValueError("habitat.backend=fake requires habitat.scenario.enabled")
        if backend == "mujoco":
            xml_path = str(habitat.get("path") or "").strip().lower().endswith(".xml")
            if not scenario_on and not xml_path:
                raise ValueError(
                    "habitat.backend=mujoco requires habitat.scenario.enabled "
                    "or habitat.path ending in .xml"
                )
        if backend == "gzsim":
            scene = str(habitat.get("path") or "").strip().lower()
            sdf_path = scene.endswith(".sdf") or scene.endswith(".world")
            if not scenario_on and not sdf_path:
                raise ValueError(
                    "habitat.backend=gzsim requires habitat.scenario.enabled "
                    "or habitat.path ending in .sdf/.world"
                )
        if backend == "isaac":
            cls.validate_isaac_usd(habitat)
            if profile_name and get_profile(profile_name).articulated and not robot.get("usd_robot"):
                raise ValueError(f"profile {profile_name} provides Habitat URDF assets; Isaac requires robot.usd_robot")
        cls.validate_map(habitat.get("map"), procedural=scenario_on)
        cls.validate_dataset(habitat.get("dataset") or habitat.get("record"))
        cls.validate_hunav(habitat.get("hunav"))
        cls.validate_humanoids(habitat.get("humanoids"))

        names = [
            robot["cmd_vel"],
            sensors["lidar_2d"]["channel"],
            sensors["lidar_3d"]["channel"],
            sensors["camera"]["rgb_channel"],
            sensors["camera"]["depth_channel"],
            sensors["camera"]["info_channel"],
            sensors["imu"]["channel"],
            sensors["odom"]["channel"],
            truth["channel"],
        ]
        for camera in stereo:
            names.extend((camera['rgb_channel'], camera['info_channel']))
        for spec in beams:
            names.append(spec['channel'])
        joint_command = robot.get("joint_command") or {}
        if joint_command.get("enabled", False):
            names.append(joint_command.get("channel", "/joint_commands"))
        joint_trajectory = robot.get("joint_trajectory") or {}
        if joint_trajectory.get("enabled", False):
            names.append(
                joint_trajectory.get("channel", "/arm_controller/joint_trajectory")
            )
        gripper_trajectory = robot.get("gripper_trajectory") or {}
        if gripper_trajectory.get("enabled", False):
            names.append(
                gripper_trajectory.get(
                    "channel", "/gripper_controller/joint_trajectory"
                )
            )
        status_cfg = robot.get("status") or {}
        if isinstance(status_cfg, Mapping) and status_cfg.get("enabled", False):
            names.append(str(status_cfg.get("channel") or "/autosim/status"))
        joint_states = sensors.get("joint_states") or {}
        if joint_states.get("enabled", False):
            names.append(joint_states.get("channel", "/joint_states"))
        if odometry_channel.strip():
            names.append(odometry_channel.strip())
        camera_cfg = sensors.get("camera") or {}
        depth_points_channel = str(camera_cfg.get("depth_points_channel") or "").strip()
        if depth_points_channel:
            names.append(depth_points_channel)
        fov_marker_channel = str(camera_cfg.get("fov_marker_channel") or "").strip()
        if fov_marker_channel:
            names.append(fov_marker_channel)
        mapping = habitat.get("map")
        slam = str(habitat.get("mode", "nav")).strip().lower() == "slam"
        # Respect map.publish in both modes. In slam, OccupancyGrid ``/map`` is
        # still omitted (Atlas/Cartographer owns it); ``/overall/map`` may publish.
        map_publish = (
            bool(mapping.get("publish", True))
            if isinstance(mapping, Mapping)
            else True
        )
        if isinstance(mapping, Mapping) and mapping.get("enabled", False) and map_publish:
            ply = mapping.get("ply") or {}
            grid = mapping.get("grid") or {}
            ply_channel = str(ply.get("channel") or "").strip()
            if ply_channel:
                names.append(ply_channel)
            if not slam:
                names.append(grid["channel"])
        tf_cfg = robot.get("tf") or {}
        if isinstance(tf_cfg, Mapping) and tf_cfg.get("enabled", False):
            names.extend([tf_cfg.get("channel", "/tf"), tf_cfg.get("static_channel", "/tf_static")])
        clock_cfg = robot.get("clock") or {}
        if isinstance(clock_cfg, Mapping) and clock_cfg.get("enabled", False):
            names.append(clock_cfg.get("channel", "/clock"))
        footprint = robot.get("footprint")
        if isinstance(footprint, Mapping) and footprint.get("enabled", False):
            names.append(footprint.get("channel", "/footprint"))
        if str(robot_resolved.get("urdf") or "").strip():
            desc = str(robot.get("description_channel") or "").strip()
            names.append(desc or "/robot_description")
        from autosim.bridge.chase import chase_spec as _chase_spec
        from autosim.bridge.topdown import topdown_spec as _topdown_spec

        topdown = _topdown_spec(sensors)
        if topdown is not None:
            names.extend([topdown["channel"], topdown["info_channel"]])
        chase = _chase_spec(sensors)
        if chase is not None:
            names.extend([chase["channel"], chase["info_channel"]])
        hunav = habitat.get("hunav")
        if isinstance(hunav, Mapping) and hunav.get("publish_agents", True):
            names.append(str(hunav.get("agents_channel") or "/hunav/agents"))
        for name in names:
            if not isinstance(name, str) or not name.strip():
                raise ValueError("empty channel name in habitat.sensors or habitat.robot")
        if len(names) != len(set(names)):
            raise ValueError("duplicate channel names")

    @classmethod
    def preflight(cls, data: Mapping[str, Any]) -> list[str]:
        """Resolve every external asset a run needs and describe the result.

        ``validate`` rejects malformed values; this pass proves the files those
        values point at exist, so a run fails at startup instead of inside the
        renderer.  It is what ``autosim --check-config`` prints.

        Args:
            data: Validated root config mapping.

        Returns:
            One human-readable ``ok: ...`` line per checked resource.

        Raises:
            ValueError: A referenced scene, dataset config, or asset is missing.
        """
        from autosim.robot.profiles import apply_profile, resolve_path

        habitat = data["habitat"]
        backend = str(habitat.get("backend", "habitat")).strip().lower()
        robot = apply_profile(habitat["robot"])
        lines: list[str] = [f"ok: backend={backend}"]

        profile = str(robot.get("profile") or "").strip()
        lines.append(f"ok: robot profile={profile or '(none)'}")
        urdf = str(robot.get("urdf") or "").strip()
        if urdf:
            path = UrdfModel.resolve(urdf)
            lines.append(f"ok: urdf={path}")
        gait = robot.get("gait")
        if isinstance(gait, Mapping):
            if gait.get("enabled", False):
                from autosim.robot.gait import GaitConfig

                config = GaitConfig.from_mapping(gait)
                lines.append(
                    f"ok: gait style={config.style} "
                    f"frequency={config.frequency_hz:g}Hz"
                )
            else:
                lines.append("ok: gait disabled")

        scene = str(habitat.get("path") or "").strip()
        dataset_config = str(habitat.get("dataset_config") or "").strip()
        scene_id = str(habitat.get("scene_id") or "").strip()
        if dataset_config:
            ds_path = resolve_path(dataset_config)
            if not ds_path.is_file():
                raise ValueError(
                    f"habitat.dataset_config not found: {ds_path}"
                )
            lines.append(f"ok: dataset_config={ds_path}")
            if scene_id:
                lines.append(f"ok: scene_id={scene_id}")
        if scene:
            xml_scene = backend == "mujoco" and scene.lower().endswith(".xml")
            sdf_scene = backend == "gzsim" and (
                scene.lower().endswith(".sdf") or scene.lower().endswith(".world")
            )
            if backend == "mujoco" and not xml_scene:
                scenario = habitat.get("scenario") or {}
                kind = str(scenario.get("type") or "studio")
                lines.append(
                    f"ok: scene=mujoco scenario ({kind}); ignored path={scene}"
                )
            elif backend == "gzsim" and not sdf_scene:
                scenario = habitat.get("scenario") or {}
                kind = str(scenario.get("type") or "studio")
                lines.append(
                    f"ok: scene=gzsim scenario ({kind}); ignored path={scene}"
                )
            else:
                scene_path = resolve_path(scene)
                if scene_path.exists():
                    lines.append(f"ok: scene={scene_path}")
                elif scene_id or dataset_config:
                    # MP3D scene ids resolve through the dataset config, not cwd.
                    lines.append(f"ok: scene={scene} (resolved by dataset_config)")
                else:
                    raise ValueError(f"habitat.path not found: {scene_path}")
        else:
            scenario = habitat.get("scenario") or {}
            kind = str(scenario.get("type") or "studio")
            lines.append(f"ok: scene=empty ({kind} stage)")

        humanoids = habitat.get("humanoids") or {}
        if isinstance(humanoids, Mapping) and humanoids.get("enabled", False):
            root = resolve_path(str(humanoids.get("root") or "data/humanoids"))
            if not root.is_dir():
                raise ValueError(f"habitat.humanoids.root not found: {root}")
            lines.append(f"ok: humanoids={root}")

        sensors = habitat["sensors"]
        enabled = [
            key
            for key in (
                "camera",
                "lidar_2d",
                "lidar_3d",
                "stereo",
                "range",
                "imu",
                "odom",
                "chase",
                "topdown",
                "panorama",
                "joint_states",
            )
            if isinstance(sensors.get(key), Mapping)
            and sensors[key].get("enabled", False)
        ]
        # ``fill_omitted_sensors`` inserts an empty ``cameras`` stub; a legacy
        # ``surround`` block may ship disabled. Only a rig that normalizes to
        # an active table counts as an enabled stream.
        from autosim.bridge.cameras import normalize_camera_rig

        if normalize_camera_rig(camera_rig(sensors)):
            enabled.append("cameras")
        lines.append("ok: sensors=" + (", ".join(enabled) or "(none)"))
        return lines

    @classmethod
    def validate_joint_control(cls, robot: Mapping[str, Any], sensors: Mapping[str, Any], backend: str) -> None:
        from autosim.robot.joints import load_joints, complete_positions
        from autosim.robot.profiles import get_profile

        profile_name = str(robot.get("profile") or "").strip()
        articulated = bool(profile_name) and get_profile(profile_name).articulated

        plant_ok = backend in ("habitat", "mujoco") and bool(
            robot.get("instance", False)
        )
        for name in ("joint_command", "joint_trajectory", "gripper_trajectory"):
            block = robot.get(name)
            if block is not None:
                if not isinstance(block, Mapping):
                    raise ValueError(f"habitat.robot.{name} must be a mapping")
                cls.require_bool(block, f"habitat.robot.{name}")
                if block.get("enabled", False):
                    if not plant_ok:
                        raise ValueError(
                            f"{name} requires habitat or mujoco backend and "
                            "robot.instance=true"
                        )
                    if not articulated:
                        raise ValueError(
                            f"habitat.robot.{name} requires an articulated "
                            f"robot profile, got {profile_name or '(none)'}"
                        )
                    if name == "joint_command" and "timeout_sec" in block:
                        cls.require_nonneg(
                            block["timeout_sec"],
                            "habitat.robot.joint_command.timeout_sec",
                        )
        state = sensors.get("joint_states")
        if state is not None:
            if not isinstance(state, Mapping):
                raise ValueError("habitat.sensors.joint_states must be a mapping")
            cls.require_bool(state, "habitat.sensors.joint_states")
            if state.get("enabled", False) and not articulated and backend == "habitat":
                raise ValueError(
                    f"habitat.sensors.joint_states requires an articulated robot "
                    f"profile, got {profile_name or '(none)'}"
                )
        for name in ("instance", "fixed_base"):
            if name in robot and not isinstance(robot[name], bool):
                raise ValueError(f"habitat.robot.{name} must be a bool")
        if "root_height" in robot:
            import math

            height = cls.require_nonneg(robot["root_height"], "habitat.robot.root_height")
            if not math.isfinite(height):
                raise ValueError("habitat.robot.root_height must be finite")
        initial = robot.get("joint_positions")
        if initial is not None:
            if not isinstance(initial, Mapping):
                raise ValueError("habitat.robot.joint_positions must be a mapping")
            path = UrdfModel.resolve(robot.get("urdf", ""))
            if path is None:
                raise ValueError("joint_positions requires a URDF")
            joints = load_joints(path)
            for name in initial:
                if name in joints and joints[name].mimic:
                    raise ValueError(f"command mimic source instead of {name}")
            complete_positions(joints, initial)

    @classmethod
    def validate_footprint(cls, block: Any, urdf: Any = "") -> None:
        """Validate optional ``habitat.robot.footprint`` polygon output."""
        if block is None:
            return
        if not isinstance(block, Mapping):
            raise ValueError("habitat.robot.footprint must be a mapping")
        cls.require_bool(block, "habitat.robot.footprint")
        if not block.get("enabled", False):
            return
        if not isinstance(block.get("channel"), str) or not str(block["channel"]).strip():
            raise ValueError("habitat.robot.footprint.channel must be a non-empty string")
        if not isinstance(block.get("frame"), str) or not str(block["frame"]).strip():
            raise ValueError("habitat.robot.footprint.frame must be a non-empty string")
        points = block.get("points")
        if points is None:
            if str(urdf or "").strip():
                return
            raise ValueError(
                "habitat.robot.footprint.points required when URDF auto-derivation is unavailable"
            )
        if not isinstance(points, list) or len(points) < 3:
            raise ValueError("habitat.robot.footprint.points must contain at least 3 points")
        for index, point in enumerate(points):
            if not isinstance(point, (list, tuple)) or len(point) not in (2, 3):
                raise ValueError(
                    f"habitat.robot.footprint.points[{index}] must be [x, y] or [x, y, z]"
                )
            try:
                float(point[0])
                float(point[1])
                if len(point) == 3:
                    float(point[2])
            except (TypeError, ValueError) as exc:
                raise ValueError(
                    f"habitat.robot.footprint.points[{index}] must be numeric"
                ) from exc

    @classmethod
    def validate_topdown(cls, block: Any) -> None:
        """Validate optional ``habitat.sensors.topdown`` overhead RGB."""
        if block is None:
            return
        if not isinstance(block, Mapping):
            raise ValueError("habitat.sensors.topdown must be a mapping")
        if "enabled" in block and not isinstance(block["enabled"], bool):
            raise ValueError("habitat.sensors.topdown.enabled must be a bool")
        if not block.get("enabled", False):
            return
        for key in ("width", "height"):
            if key in block:
                cls.require_positive(block[key], f"habitat.sensors.topdown.{key}")
        for key in ("hfov_deg", "height_m", "rate_hz", "ortho_margin"):
            if key in block:
                cls.require_positive(block[key], f"habitat.sensors.topdown.{key}")
        if "ortho_fill" in block:
            fill = float(block["ortho_fill"])
            if fill <= 0.0 or fill >= 1.0:
                raise ValueError(
                    "habitat.sensors.topdown.ortho_fill must be in (0, 1)"
                )
        if "ortho_scale" in block and block["ortho_scale"] is not None:
            cls.require_positive(
                block["ortho_scale"], "habitat.sensors.topdown.ortho_scale"
            )
        if "fit_scene" in block and not isinstance(block["fit_scene"], bool):
            raise ValueError("habitat.sensors.topdown.fit_scene must be a bool")
        if "align_navmesh" in block and not isinstance(block["align_navmesh"], bool):
            raise ValueError("habitat.sensors.topdown.align_navmesh must be a bool")
        if "mode" in block:
            mode = str(block["mode"]).strip().lower()
            if mode not in ("orthographic", "pinhole"):
                raise ValueError(
                    "habitat.sensors.topdown.mode must be orthographic or pinhole"
                )

    @classmethod
    def validate_chase(cls, block: Any) -> None:
        """Validate optional ``habitat.sensors.chase`` third-person RGB."""
        if block is None:
            return
        if not isinstance(block, Mapping):
            raise ValueError("habitat.sensors.chase must be a mapping")
        if "enabled" in block and not isinstance(block["enabled"], bool):
            raise ValueError("habitat.sensors.chase.enabled must be a bool")
        if not block.get("enabled", False):
            return
        for key in ("width", "height"):
            if key in block:
                cls.require_positive(block[key], f"habitat.sensors.chase.{key}")
        for key in (
            "hfov_deg",
            "distance_m",
            "height_m",
            "rate_hz",
        ):
            if key in block:
                cls.require_positive(block[key], f"habitat.sensors.chase.{key}")
        if "look_at_height_m" in block:
            float(block["look_at_height_m"])
        if "pitch_deg" in block:
            float(block["pitch_deg"])

    @classmethod
    def validate_humanoids(cls, block: Any) -> None:
        """Validate optional ``habitat.humanoids`` (TrackVLA-style SMPL-X visuals)."""
        if block is None:
            return
        if not isinstance(block, Mapping):
            raise ValueError("habitat.humanoids must be a mapping")
        if "enabled" in block and not isinstance(block["enabled"], bool):
            raise ValueError("habitat.humanoids.enabled must be a bool")
        if "snap_navmesh" in block and not isinstance(block["snap_navmesh"], bool):
            raise ValueError("habitat.humanoids.snap_navmesh must be a bool")
        visual = str(block.get("visual") or "humanoid").strip().lower()
        if visual not in ("humanoid", "none", "off", "disabled"):
            raise ValueError(
                "habitat.humanoids.visual must be humanoid|none, "
                f"got {visual!r}"
            )
        if "sync_hz" in block:
            cls.require_nonneg(block["sync_hz"], "habitat.humanoids.sync_hz")
        if "base_offset_y" in block:
            cls.require_nonneg(
                block["base_offset_y"], "habitat.humanoids.base_offset_y"
            )
        if "motion_fps" in block:
            cls.require_positive(
                block["motion_fps"], "habitat.humanoids.motion_fps"
            )
        names = block.get("names")
        if names is not None and not isinstance(names, (list, tuple, str)):
            raise ValueError("habitat.humanoids.names must be a list or string")
        if "root" in block and block["root"] is not None:
            if not isinstance(block["root"], str):
                raise ValueError("habitat.humanoids.root must be a string")
        skin_map = block.get("skin_map")
        if skin_map is not None:
            if not isinstance(skin_map, Mapping):
                raise ValueError("habitat.humanoids.skin_map must be a mapping")
            for key, value in skin_map.items():
                try:
                    int(key)
                except (TypeError, ValueError) as exc:
                    raise ValueError(
                        "habitat.humanoids.skin_map keys must be integers"
                    ) from exc
                if not isinstance(value, str) or not str(value).strip():
                    raise ValueError(
                        "habitat.humanoids.skin_map values must be non-empty strings"
                    )

    @classmethod
    def validate_hunav(cls, block: Any) -> None:
        """Validate optional ``habitat.hunav`` (Autolink ComputeAgents / Agents)."""
        if block is None:
            return
        if not isinstance(block, Mapping):
            raise ValueError("habitat.hunav must be a mapping")
        for key in ("service", "manager", "publish_agents", "own_motion", "remote_compute"):
            if key in block and not isinstance(block[key], bool):
                raise ValueError(f"habitat.hunav.{key} must be a bool")
        if "agents_channel" in block:
            channel = str(block.get("agents_channel") or "").strip()
            if not channel:
                raise ValueError("habitat.hunav.agents_channel must be non-empty")
        channels = block.get("channels")
        if channels is not None:
            if not isinstance(channels, Mapping):
                raise ValueError("habitat.hunav.channels must be a mapping")
            for key, value in channels.items():
                if not isinstance(value, str) or not value.strip():
                    raise ValueError(f"habitat.hunav.channels.{key} must be non-empty")
        agents = block.get("agents")
        if agents not in (None, ""):
            if not isinstance(agents, str):
                raise ValueError("habitat.hunav.agents must be a path string")
            from pathlib import Path

            path = Path(str(agents)).expanduser()
            if not path.is_absolute():
                try:
                    from autosim.runtime.paths import project_root

                    path = (project_root() / path).resolve()
                except Exception:
                    path = path.resolve()
            if not path.is_file():
                raise ValueError(f"habitat.hunav.agents missing: {path}")
        if block.get("manager", False) and block.get("remote_compute", False):
            # Remote client needs Autolink service channel (default /compute_agents).
            service_channel = "/compute_agents"
            if isinstance(channels, Mapping):
                service_channel = str(
                    channels.get("compute_agents") or service_channel
                ).strip()
            if not service_channel:
                raise ValueError(
                    "habitat.hunav.remote_compute requires channels.compute_agents"
                )

    @classmethod
    def validate_scenario(cls, block: Any) -> bool:
        """Validate optional ``habitat.scenario`` (mockamap world without a GLB).

        Returns:
            True when the block is enabled.
        """
        if block is None:
            return False
        if not isinstance(block, Mapping):
            raise ValueError("habitat.scenario must be a mapping")
        if "enabled" in block and not isinstance(block["enabled"], bool):
            raise ValueError("habitat.scenario.enabled must be a bool")
        cls.validate_agents(block.get("obstacle"), "habitat.scenario.obstacle")
        cls.validate_agents(block.get("pedestrian"), "habitat.scenario.pedestrian")
        if not block.get("enabled", False):
            return False
        from autosim.scene import Scenario

        Scenario.kind_name(block.get("type", "perlin"))
        cls.require_positive(block.get("resolution", 0.1), "habitat.scenario.resolution")
        if "fill" in block:
            cls.require_between(block["fill"], "habitat.scenario.fill", 0.0, 1.0, closed=False)
        if "connectivity" in block:
            cls.require_between(
                block["connectivity"], "habitat.scenario.connectivity", 0.0, 1.0, closed=True
            )
        for key in ("x_length", "y_length", "z_length"):
            if key in block:
                cls.require_positive(block[key], f"habitat.scenario.{key}")
        if "door_width" in block:
            cls.require_nonneg(block["door_width"], "habitat.scenario.door_width")
        return True

    @classmethod
    def validate_agents(cls, block: Any, path: str) -> None:
        """Validate optional dynamic ``obstacle`` or ``pedestrian`` blocks."""
        if block is None:
            return
        if not isinstance(block, Mapping):
            raise ValueError(f"{path} must be a mapping")
        if "enabled" in block and not isinstance(block["enabled"], bool):
            raise ValueError(f"{path}.enabled must be a bool")
        if not block.get("enabled", False):
            return
        agents = block.get("agents")
        if agents not in (None, "", [], {}):
            if isinstance(agents, str):
                from pathlib import Path

                from autosim.runtime.paths import project_root

                file = Path(agents).expanduser()
                if not file.is_absolute():
                    file = (project_root() / file).resolve()
                if not file.is_file():
                    raise ValueError(f"{path}.agents file does not exist: {file}")
            elif not isinstance(agents, (list, Mapping)):
                raise ValueError(f"{path}.agents must be a path, list, or mapping")
        elif int(block.get("count", 0)) < 0:
            raise ValueError(f"{path}.count must be >= 0")
        cls.require_positive(block.get("radius", 0.3), f"{path}.radius")
        if "height" in block:
            cls.require_positive(block["height"], f"{path}.height")
        if "speed" in block:
            cls.require_positive(block["speed"], f"{path}.speed")
        if "speed_min" in block and "speed_max" in block:
            cls.require_speed_order(block, path)
        if "behavior" in block:
            from autosim.scene.agents.behavior import Behavior

            Behavior.kind_name(block["behavior"])
        if "social" in block and not isinstance(block["social"], bool):
            raise ValueError(f"{path}.social must be a bool")
        for flag in ("wander", "spread_spawn"):
            if flag in block and not isinstance(block[flag], bool):
                raise ValueError(f"{path}.{flag} must be a bool")
        for key in ("wander_min_dist", "spread_min_dist"):
            if key in block:
                cls.require_positive(block[key], f"{path}.{key}")

    @classmethod
    def require_between(
        cls, value: Any, path: str, low: float, high: float, closed: bool
    ) -> None:
        """Require ``value`` inside ``(low, high)`` or ``[low, high]``."""
        try:
            number = float(value)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{path} must be numeric") from exc
        inside = low <= number <= high if closed else low < number < high
        if not inside:
            span = f"[{low}, {high}]" if closed else f"({low}, {high})"
            raise ValueError(f"{path} must be in {span}")

    @classmethod
    def require_speed_order(cls, block: Mapping[str, Any], path: str) -> None:
        """Require ``speed_min <= speed_max`` when both are set."""
        try:
            low = float(block["speed_min"])
            high = float(block["speed_max"])
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{path}.speed_min and speed_max must be numeric") from exc
        if low > high:
            raise ValueError(f"{path}.speed_min must be <= speed_max")

    @classmethod
    def require_positive(cls, value: Any, path: str) -> None:
        """Require a numeric value strictly greater than zero."""
        try:
            number = float(value)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{path} must be > 0") from exc
        if number <= 0.0:
            raise ValueError(f"{path} must be > 0")

    @classmethod
    def validate_map(cls, block: Any, procedural: bool = False) -> None:
        """Validate optional ``habitat.map`` panoramic GT block."""
        if block is None:
            return
        if not isinstance(block, Mapping):
            raise ValueError("habitat.map must be a mapping")
        if "enabled" in block and not isinstance(block["enabled"], bool):
            raise ValueError("habitat.map.enabled must be a bool")
        if "publish" in block and not isinstance(block["publish"], bool):
            raise ValueError("habitat.map.publish must be a bool")
        if not block.get("enabled", False):
            return
        if not isinstance(block.get("frame"), str) or not str(block["frame"]).strip():
            raise ValueError("habitat.map.frame must be a non-empty string")
        ply = block.get("ply")
        grid = block.get("grid")
        if not isinstance(ply, Mapping):
            raise ValueError("habitat.map.ply must be a mapping")
        if not isinstance(grid, Mapping):
            raise ValueError("habitat.map.grid must be a mapping")
        file_path = str(ply.get("file") or "").strip()
        source_path = str(ply.get("source") or "").strip()
        channel = str(ply.get("channel") or "").strip()
        grid_channel = str(grid.get("channel") or "").strip()
        publish = bool(block.get("publish", True))
        # Grid-only publish is valid: empty ply.channel skips dense PointCloud2.
        if publish and not file_path and not source_path and not channel and not procedural:
            if not grid_channel:
                raise ValueError(
                    "habitat.map.ply requires file, source, and/or channel "
                    "(or grid.channel for occupancy-only publish)"
                )
        if publish and not grid_channel:
            raise ValueError("habitat.map.grid.channel must be a non-empty string")
        # horizontal/vertical/range_max are only required for Habitat ray-cast mode.
        # When ply.source is set the cloud is loaded from an external file and these
        # fields are not needed. Grid-only (empty ply.channel) also skips them.
        if not source_path and not procedural and channel:
            horizontal = ply.get("horizontal")
            vertical = ply.get("vertical")
            if not isinstance(horizontal, Mapping) or not isinstance(vertical, Mapping):
                raise ValueError("habitat.map.ply requires horizontal and vertical mappings")
            if int(horizontal.get("num_beams", 0)) < 1:
                raise ValueError("habitat.map.ply.horizontal.num_beams must be >= 1")
            if int(vertical.get("num_rings", 0)) < 1:
                raise ValueError("habitat.map.ply.vertical.num_rings must be >= 1")
            if float(ply.get("range_max", 0.0)) <= 0.0:
                raise ValueError("habitat.map.ply.range_max must be > 0")
        if float(grid.get("resolution", 0.0)) <= 0.0:
            raise ValueError("habitat.map.grid.resolution must be > 0")
        if float(grid["z_max"]) < float(grid["z_min"]):
            raise ValueError("habitat.map.grid z_max must be >= z_min")
        rate = float(block.get("rate_hz", 0.0))
        if rate < 0.0:
            raise ValueError("habitat.map.rate_hz must be >= 0")
        stride = int(ply.get("stride", 1))
        if stride < 1:
            raise ValueError("habitat.map.ply.stride must be >= 1")

    @classmethod
    def validate_dataset(cls, block: Any) -> None:
        """Validate optional ``habitat.dataset`` (LeRobot IL recording)."""
        if block is None:
            return
        if not isinstance(block, Mapping):
            raise ValueError("habitat.dataset must be a mapping")
        if "enabled" in block and not isinstance(block["enabled"], bool):
            raise ValueError("habitat.dataset.enabled must be a bool")
        if not block.get("enabled", False):
            return
        root = str(block.get("root") or block.get("path") or "").strip()
        if not root:
            raise ValueError("habitat.dataset.root must be a non-empty path")
        fps = float(block.get("fps", 10.0))
        if fps <= 0.0:
            raise ValueError("habitat.dataset.fps must be > 0")
        for key in ("episode_frames", "max_episodes", "chunks_size"):
            if key in block and int(block[key]) < 0:
                raise ValueError(f"habitat.dataset.{key} must be >= 0")
