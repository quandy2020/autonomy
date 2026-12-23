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

"""Compose a run from a base config, scene, robot, and mode."""

from __future__ import annotations

import re
from pathlib import Path
from typing import Any, Dict, Mapping, Sequence, Set, Tuple

from autosim.runtime.paths import project_root
from autosim.runtime.settings import Config


EMPTY_SCENES = frozenset({"empty", "none", "studio"})
BACKENDS = ("habitat", "fake", "isaac", "mujoco", "gzsim")
MODES = ("nav", "slam")

SENSOR_KEYS = (
    "camera",
    "lidar_2d",
    "lidar_3d",
    "stereo",
    "range",
    "imu",
    "odom",
    "chase",
    "topdown",
    "joint_states",
    "cameras",
    "panorama",
)

SENSOR_ALIASES = {
    "scan": "lidar_2d",
    "laser": "lidar_2d",
    "lidar3d": "lidar_3d",
    "points": "lidar_3d",
    "rgb": "camera",
    "depth": "camera",
    "tof": "range",
    "joints": "joint_states",
    "surround": "cameras",
    "pano": "panorama",
}

# Kept for tests / programmatic compose_config(sensors=...); not exposed on CLI.
SENSOR_PRESETS = {
    "basic": ("camera", "lidar_2d", "imu", "odom"),
    "rgbd": ("camera", "imu", "odom"),
    "lidar": ("lidar_2d", "imu", "odom"),
    "lidar3d": ("lidar_3d", "imu", "odom", "camera"),
    "atlas": ("camera", "imu", "odom", "chase"),
    "surround": ("cameras", "panorama", "odom"),
    "bev": ("cameras", "panorama", "odom"),
    "all": None,
    "none": (),
}

PROFILE_SPECIFIC_ROBOT_KEYS = (
    "urdf",
    "usd_robot",
    "usd_prim",
    "wheel_separation",
    "wheel_radius",
    "base_link_height",
    "sensor_frames",
    "instance",
    "fixed_base",
    "root_height",
    "joint_positions",
    "max_linear",
    "max_angular",
)


def _config_root() -> Path:
    """Return the autosim ``config`` directory."""
    return project_root() / "config"


def backend_config_path(backend: str) -> Path:
    """Resolve ``config/{backend}.yaml`` for a known platform name."""
    name = str(backend).strip().lower()
    if name not in BACKENDS:
        raise ValueError(f"unknown backend {backend!r}; known: {', '.join(BACKENDS)}")
    path = _config_root() / f"{name}.yaml"
    if not path.is_file():
        raise ValueError(f"backend config missing: {path}")
    return path


def _yaml_names(folder: Path) -> list[str]:
    """Return public YAML stems, excluding partials such as ``_base``."""
    if not folder.is_dir():
        return []
    return sorted(
        path.stem for path in folder.glob("*.yaml") if not path.name.startswith("_")
    )


def scene_names() -> list[str]:
    """Names accepted by ``--scene``."""
    return _yaml_names(_config_root() / "scenes")


def robot_names() -> list[str]:
    """Names accepted by ``--robot``."""
    return _yaml_names(_config_root() / "robots")


def sensor_names() -> list[str]:
    """Canonical sensor block names (YAML ``habitat.sensors`` keys)."""
    return list(SENSOR_KEYS)


def catalog() -> Dict[str, list[str]]:
    """Return the user-facing backend / mode / scene / robot catalog."""
    return {
        "backends": list(BACKENDS),
        "modes": list(MODES),
        "scenes": [*scene_names(), "empty"],
        "robots": robot_names(),
    }


def format_catalog() -> str:
    """Format the catalog for ``autosim --list``."""
    entries = catalog()
    lines = [
        "backends: " + ", ".join(entries["backends"]),
        "modes: " + ", ".join(entries["modes"]),
        "scenes: " + ", ".join(entries["scenes"]),
        "robots: " + ", ".join(entries["robots"]),
        "sensors: edit config/{backend}.yaml or config/robots/<profile>.yaml",
    ]
    return "\n".join(lines)


def _existing_path(value: str) -> Path | None:
    """Find a user path relative to cwd or the autosim project root."""
    path = Path(value).expanduser()
    candidates = [path] if path.is_absolute() else [Path.cwd() / path, project_root() / path]
    for candidate in candidates:
        if candidate.is_file():
            return candidate.resolve()
    return None


def _resolve_scene(value: str | Path) -> Tuple[Dict[str, Any], bool]:
    """Return a scene patch and whether it selects the empty studio."""
    text = str(value).strip()
    if not text:
        raise ValueError("--scene must not be empty")
    if text.lower() in EMPTY_SCENES:
        return {"habitat": {"path": ""}}, True

    suffix = Path(text).suffix.lower()
    if suffix in (".yaml", ".yml"):
        path = _existing_path(text)
        if path is None:
            named = _config_root() / "scenes" / Path(text).name
            path = named if named.is_file() else None
        if path is None:
            raise ValueError(f"scene file not found: {text}")
        return Config.read(path), False

    named = _config_root() / "scenes" / f"{text}.yaml"
    if named.is_file():
        return Config.read(named), False

    path = _existing_path(text)
    if path is not None:
        return {"habitat": {"path": str(path)}}, False
    if suffix in (".glb", ".usd", ".usda", ".usdc", ".xml", ".sdf", ".world"):
        return {"habitat": {"path": text}}, False
    raise ValueError(
        f"unknown scene {text!r}; use a name from --list or a .glb/.usd/.sdf/.yaml path"
    )


def _resolve_robot(value: str | Path) -> Dict[str, Any]:
    """Load a robot profile by name or YAML path."""
    text = str(value).strip()
    if not text:
        raise ValueError("--robot must not be empty")
    path = _existing_path(text)
    if path is None:
        named = _config_root() / "robots" / f"{text}.yaml"
        path = named if named.is_file() else None
    if path is None:
        raise ValueError(
            f"unknown robot {text!r}; use a name from --list or a robot YAML path"
        )
    return Config.read(path)


def _normalize_sensors(
    values: str | Sequence[str],
) -> Tuple[Set[str], bool]:
    """Expand comma/space-separated names and presets (programmatic use)."""
    if isinstance(values, str):
        values = [values]
    tokens: list[str] = []
    for value in values:
        tokens.extend(
            part for part in re.split(r"[\s,]+", str(value).strip()) if part
        )
    if not tokens:
        raise ValueError("sensors requires at least one sensor name")

    lowered = [token.lower() for token in tokens]
    if "none" in lowered:
        if len(lowered) != 1:
            raise ValueError("sensors none cannot be combined with other sensors")
        return set(), True
    if "all" in lowered:
        return set(SENSOR_KEYS), False

    selected: Set[str] = set()
    for token in lowered:
        if token in SENSOR_PRESETS:
            selected.update(SENSOR_PRESETS[token] or ())
        elif token in SENSOR_ALIASES:
            selected.add(SENSOR_ALIASES[token])
        elif token in SENSOR_KEYS:
            selected.add(token)
        else:
            known = ", ".join([*SENSOR_KEYS, *SENSOR_PRESETS])
            raise ValueError(f"unknown sensor {token!r}; known: {known}")
    return selected, True


def _set_enabled(sensors: Dict[str, Any], key: str, enabled: bool) -> bool:
    """Set ``enabled`` on a sensor block and report whether it exists."""
    block = sensors.get(key)
    if not isinstance(block, Mapping):
        return False
    updated = dict(block)
    updated["enabled"] = enabled
    sensors[key] = updated
    return True


def _sensor_support(habitat: Mapping[str, Any]) -> dict[str, Any]:
    """Build the capability matrix for the robot currently in ``habitat``."""
    from autosim.robot.profiles import apply_profile
    from autosim.robot.urdf import UrdfModel
    from autosim.runtime.capabilities import support_matrix

    robot = habitat.get("robot")
    if not isinstance(robot, Mapping):
        return {}
    resolved = apply_profile(robot)
    model = None
    urdf = str(resolved.get("urdf") or "").strip()
    if urdf:
        try:
            model = UrdfModel.load(urdf)
        except (OSError, ValueError):
            model = None
    backend = str(habitat.get("backend", "habitat")).strip().lower()
    return support_matrix(resolved, backend, model)


def _apply_sensor_selection(
    sensors: Dict[str, Any],
    selected: Set[str],
    strict: bool,
    support: Mapping[str, Any] | None = None,
    defined: Set[str] | None = None,
) -> None:
    """Enable exactly the selected sensor blocks (programmatic)."""
    missing: list[str] = []
    unsupported: list[str] = []
    declared = set(defined or ())
    stub_safe = {"camera", "lidar_2d", "lidar_3d", "imu", "odom", "chase", "topdown"}
    for key in SENSOR_KEYS:
        if key == "cameras":
            continue
        wanted = key in selected
        if wanted and not strict and key not in declared and key not in stub_safe:
            wanted = False
        if key == "panorama" and wanted and not (
            {"cameras", "surround", "panorama"} & declared or "cameras" in selected
        ):
            if "cameras" not in selected:
                wanted = False
        verdict = (support or {}).get(key)
        if wanted and verdict is not None and not verdict.supported:
            if strict:
                unsupported.append(f"{key} ({verdict.reason})")
            wanted = False
        if _set_enabled(sensors, key, wanted):
            continue
        if wanted and strict:
            missing.append(key)

    if "cameras" in selected:
        cameras = sensors.get("cameras")
        surround = sensors.get("surround")
        verdict = (support or {}).get("cameras")
        if verdict is not None and not verdict.supported:
            if strict:
                unsupported.append(f"cameras ({verdict.reason})")
            sensors.pop("cameras", None)
            sensors.pop("surround", None)
        elif isinstance(cameras, Mapping) and cameras:
            if "enabled" in cameras:
                updated = dict(cameras)
                updated["enabled"] = True
                sensors["cameras"] = updated
        elif isinstance(surround, Mapping):
            updated = dict(surround)
            updated["enabled"] = True
            sensors["surround"] = updated
        elif strict:
            missing.append("cameras")
    else:
        sensors.pop("cameras", None)
        sensors.pop("surround", None)

    if unsupported:
        names = "; ".join(unsupported)
        raise ValueError(f"sensor(s) not available for this robot: {names}")
    if missing:
        names = ", ".join(missing)
        raise ValueError(
            f"sensor(s) not defined in this config: {names}; "
            "choose a robot/config that provides them"
        )


def _apply_mode_patch(data: Dict[str, Any], mode: str) -> None:
    """Set ``habitat.mode`` and default ``map.publish`` for nav/slam."""
    name = str(mode).strip().lower()
    if name not in MODES:
        raise ValueError(f"--mode must be one of {', '.join(MODES)}")
    habitat = data.setdefault("habitat", {})
    if not isinstance(habitat, dict):
        raise ValueError("habitat must be a mapping")
    habitat["mode"] = name
    map_block = habitat.get("map")
    if not isinstance(map_block, dict):
        map_block = {}
        habitat["map"] = map_block
    map_block["publish"] = name == "nav"
    robot = habitat.get("robot")
    if isinstance(robot, dict):
        tf = robot.get("tf")
        if isinstance(tf, dict):
            # nav owns drift-corrected map→odom; slam leaves it to localization.
            tf["publish_map_odom"] = name == "nav"


def _apply_people_patch(data: Dict[str, Any], people: bool) -> None:
    """Enable Habitat pedestrians/humanoids or Isaac HuNav."""
    habitat = data.setdefault("habitat", {})
    if not isinstance(habitat, dict):
        raise ValueError("habitat must be a mapping")
    backend = str(habitat.get("backend", "habitat")).strip().lower()
    if backend == "isaac":
        hunav = habitat.get("hunav")
        if not isinstance(hunav, dict):
            hunav = {}
            habitat["hunav"] = hunav
        hunav["service"] = people
        hunav["publish_agents"] = people
        return

    scenario = habitat.get("scenario")
    if not isinstance(scenario, dict):
        scenario = {}
        habitat["scenario"] = scenario
    ped = scenario.get("pedestrian")
    if not isinstance(ped, dict):
        ped = {}
        scenario["pedestrian"] = ped
    ped["enabled"] = people
    if people:
        scenario["enabled"] = True
        ped.setdefault("agents", "config/scenarios/agents_habitat.yaml")
        ped.setdefault("count", 6)
        ped.setdefault("wander", True)
        ped.setdefault("social", True)

    humanoids = habitat.get("humanoids")
    if not isinstance(humanoids, dict):
        humanoids = {}
        habitat["humanoids"] = humanoids
    humanoids["enabled"] = people
    if people:
        humanoids.setdefault("root", "data/humanoids/humanoid_data")
        humanoids.setdefault("visual", "humanoid")


def _parse_people(value: Any) -> bool:
    """Parse ``--people`` / PEOPLE env as bool."""
    if isinstance(value, bool):
        return value
    text = str(value).strip().lower()
    if text in ("1", "true", "yes", "on"):
        return True
    if text in ("0", "false", "no", "off", ""):
        return False
    raise ValueError("--people must be 0/1 (or true/false)")


def _apply_backend_limits(data: dict) -> None:
    """Disable actuator / sensor blocks the selected backend cannot honour.

    ``fake`` and ``gzsim`` drive a kinematic chassis and have no articulated
    plant, so joint inputs and ``/joint_states`` are turned off instead of
    failing startup: the whole robot directory still answers ``/cmd_vel``.
    ``stereo`` and ``range`` are Habitat-only rigs; other backends drop them.
    """
    habitat = data.get("habitat")
    if not isinstance(habitat, dict):
        return
    backend = str(habitat.get("backend") or "habitat").strip().lower()
    robot = habitat.get("robot")
    sensors = habitat.get("sensors")
    if backend in ("fake", "gzsim"):
        if isinstance(robot, dict):
            for key in ("joint_command", "joint_trajectory", "gripper_trajectory"):
                block = robot.get(key)
                if isinstance(block, dict) and block.get("enabled"):
                    block["enabled"] = False
        if isinstance(sensors, dict):
            block = sensors.get("joint_states")
            if isinstance(block, dict) and block.get("enabled"):
                block["enabled"] = False
    if backend != "habitat" and isinstance(robot, dict):
        gait = robot.get("gait")
        if isinstance(gait, dict) and gait.get("enabled"):
            # Only the Habitat URDF plant grows legs; elsewhere the gait would
            # silently do nothing, so switch it off where --check-config sees it.
            gait["enabled"] = False
    if backend != "habitat" and isinstance(sensors, dict):
        for key in ("stereo", "range"):
            block = sensors.get(key)
            if isinstance(block, dict) and block.get("enabled"):
                block["enabled"] = False


def compose_config(
    base: str | Path | Mapping[str, Any],
    *,
    scene: str | Path | None = None,
    robot: str | Path | None = None,
    sensors: str | Sequence[str] | None = None,
    mode: str | None = None,
    people: Any = None,
) -> Config:
    """Compose and validate a run configuration.

    Merge order: ``extends → scene → robot → mode → sensors → people → validate``.

    Sensors normally come from the platform / robot YAML. The ``sensors``
    argument remains for tests and programmatic overrides only (not CLI).
    """
    data = Config.read(base)
    empty_scene = False
    if scene is not None:
        scene_patch, empty_scene = _resolve_scene(scene)
        data = Config._deep_merge(data, scene_patch)

    robot_data: Dict[str, Any] | None = None
    if robot is not None:
        robot_data = _resolve_robot(robot)
        base_habitat = data.get("habitat")
        base_robot = (
            base_habitat.get("robot")
            if isinstance(base_habitat, Mapping)
            else None
        )
        if isinstance(base_robot, dict):
            for key in PROFILE_SPECIFIC_ROBOT_KEYS:
                base_robot.pop(key, None)
        habitat = robot_data.get("habitat")
        habitat = habitat if isinstance(habitat, Mapping) else {}
        patch: Dict[str, Any] = {}
        for key in ("robot", "sensors"):
            block = habitat.get(key)
            if isinstance(block, Mapping):
                patch[key] = block
        if empty_scene:
            for key in ("scenario", "render", "spawn"):
                if key in habitat:
                    patch[key] = habitat[key]
        data = Config._deep_merge(data, {"habitat": patch})

    if empty_scene and robot_data is None:
        base_robot = Config.read(_config_root() / "robots" / "_base.yaml")
        habitat = base_robot.get("habitat")
        habitat = habitat if isinstance(habitat, Mapping) else {}
        patch = {
            key: habitat[key]
            for key in ("scenario", "render", "spawn")
            if key in habitat
        }
        data = Config._deep_merge(data, {"habitat": patch})

    if mode is not None:
        _apply_mode_patch(data, mode)

    declared: Set[str] = set()
    habitat_block = data.get("habitat")
    if isinstance(habitat_block, Mapping):
        sensor_table = habitat_block.get("sensors")
        if isinstance(sensor_table, Mapping):
            declared = {str(key) for key in sensor_table}

    Config.fill_omitted_sensors(data)

    if sensors is not None:
        selected, strict = _normalize_sensors(sensors)
        habitat = data.get("habitat")
        if not isinstance(habitat, dict):
            raise ValueError("habitat must be a mapping")
        sensor_block = habitat.get("sensors")
        if not isinstance(sensor_block, dict):
            raise ValueError("habitat.sensors must be a mapping")
        _apply_sensor_selection(
            sensor_block,
            selected,
            strict,
            support=_sensor_support(habitat),
            defined=declared,
        )

    if people is not None:
        _apply_people_patch(data, _parse_people(people))

    _apply_backend_limits(data)
    Config.validate(data)
    return Config(data)
