"""Scene/robot/sensor composition for the short CLI."""

from pathlib import Path

import pytest

from autosim.runtime import Config
from autosim.runtime.presets import (
    backend_config_path,
    compose_config,
    format_catalog,
    robot_names,
    scene_names,
    sensor_names,
)

ROOT = Path(__file__).resolve().parents[1]
DEFAULT = ROOT / "config" / "habitat.yaml"


def test_catalog_lists_shipped_selectors():
    assert "17DRP5sb8fy" in scene_names()
    assert "29hnd4uzFmX" in scene_names()
    assert "unitree_go2" in robot_names()
    assert "google_robot" in robot_names()
    assert "camera" in sensor_names()
    catalog = format_catalog()
    assert "empty" in catalog
    assert "backends:" in catalog
    assert "mujoco" in catalog
    assert "gzsim" in catalog
    assert "edit config/" in catalog


def test_every_scene_config_has_a_path():
    for name in scene_names():
        data = Config.read(ROOT / "config" / "scenes" / f"{name}.yaml")
        assert str(data["habitat"]["path"]).strip(), name


def test_compose_scene_and_robot():
    settings = compose_config(
        DEFAULT,
        scene="jtcxE69GiFV",
        robot="unitree_go2",
        sensors=["basic"],
    )
    habitat = settings["habitat"]
    assert habitat["path"].endswith("jtcxE69GiFV/jtcxE69GiFV.glb")
    assert habitat["robot"]["profile"] == "unitree_go2"
    assert habitat["sensors"]["camera"]["enabled"] is True
    assert habitat["sensors"]["lidar_2d"]["enabled"] is True
    assert habitat["sensors"]["imu"]["enabled"] is True
    assert habitat["sensors"]["odom"]["enabled"] is True
    assert habitat["sensors"]["lidar_3d"]["enabled"] is False


def test_robot_defaults_apply_when_sensors_are_omitted():
    settings = compose_config(DEFAULT, robot="google_robot")
    sensors = settings["habitat"]["sensors"]
    assert sensors["lidar_2d"]["enabled"] is False
    assert sensors["stereo"]["enabled"] is True
    assert sensors["range"]["enabled"] is True


def test_sensor_selection_can_disable_robot_extras():
    settings = compose_config(
        DEFAULT,
        robot="google_robot",
        sensors="camera,imu,odom",
    )
    sensors = settings["habitat"]["sensors"]
    assert sensors["camera"]["enabled"] is True
    assert sensors["imu"]["enabled"] is True
    assert sensors["odom"]["enabled"] is True
    assert sensors["stereo"]["enabled"] is False
    assert sensors["range"]["enabled"] is False
    assert sensors["chase"]["enabled"] is False


def test_empty_scene_uses_studio_floor():
    settings = compose_config(DEFAULT, scene="empty", robot="google_robot")
    habitat = settings["habitat"]
    assert habitat["path"] == ""
    assert habitat["scenario"]["enabled"] is True
    assert habitat["scenario"]["type"] == "floor"
    assert habitat["spawn"] == [0.0, 0.0, 0.0]


def test_unknown_selector_is_actionable():
    with pytest.raises(ValueError, match="unknown scene"):
        compose_config(DEFAULT, scene="missing_scene")
    with pytest.raises(ValueError, match="unknown sensor"):
        compose_config(DEFAULT, sensors=["missing_sensor"])


def test_compose_mode_slam_and_lidar3d():
    settings = compose_config(DEFAULT, mode="slam", sensors="lidar3d", scene="17DRP5sb8fy")
    habitat = settings["habitat"]
    assert habitat["mode"] == "slam"
    assert habitat["map"]["publish"] is False
    assert habitat["robot"]["tf"]["publish_map_odom"] is False
    assert habitat["sensors"]["lidar_3d"]["enabled"] is True
    assert habitat["sensors"]["lidar_3d"]["frame"] == "laser_link"
    assert habitat["sensors"]["lidar_2d"]["enabled"] is False


def test_compose_atlas_sensor_selection():
    # sensors= is programmatic-only; CLI no longer exposes --sensors.
    settings = compose_config(DEFAULT, mode="slam", sensors="atlas", scene="kEZ7cmS4wCh")
    habitat = settings["habitat"]
    assert habitat["mode"] == "slam"
    assert habitat["map"]["publish"] is False
    assert habitat["sensors"]["chase"]["enabled"] is True
    assert habitat["sensors"]["camera"]["enabled"] is True
    assert habitat["sensors"]["lidar_2d"]["enabled"] is False


def test_compose_people_enables_humanoids():
    settings = compose_config(DEFAULT, people=1)
    habitat = settings["habitat"]
    assert habitat["scenario"]["pedestrian"]["enabled"] is True
    assert habitat["humanoids"]["enabled"] is True


def test_backend_limits_keep_cmd_vel_and_drop_unsupported_blocks():
    for backend in ("fake", "gzsim"):
        settings = compose_config(backend_config_path(backend), robot="panda")
        robot = settings["habitat"]["robot"]
        assert robot["cmd_vel"] == "/cmd_vel"
        assert robot["joint_command"]["enabled"] is False
        assert robot["joint_trajectory"]["enabled"] is False
        assert robot["gripper_trajectory"]["enabled"] is False
        assert settings["habitat"]["sensors"]["joint_states"]["enabled"] is False


def test_backend_limits_drop_habitat_only_rigs_elsewhere():
    for backend in ("fake", "mujoco", "gzsim"):
        sensors = compose_config(backend_config_path(backend), robot="turtlebot3_burger")["habitat"][
            "sensors"
        ]
        assert sensors["stereo"]["enabled"] is False
        assert sensors["range"]["enabled"] is False
    habitat_sensors = compose_config(backend_config_path("habitat"), robot="google_robot")[
        "habitat"
    ]["sensors"]
    assert habitat_sensors["stereo"]["enabled"] is True
    assert habitat_sensors["range"]["enabled"] is True
