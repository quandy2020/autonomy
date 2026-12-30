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

"""Robot profile resolution tests."""

from __future__ import annotations

from pathlib import Path

import pytest

from autosim.runtime import Config
from autosim.robot.profiles import PROFILES, apply_profile, get_profile, resolve_path
from autosim.robot.urdf import UrdfModel

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize("name", sorted(PROFILES))
def test_profile_urdf_exists(name: str):
    profile = get_profile(name)
    path = UrdfModel.resolve(profile.urdf)
    assert path is not None and path.is_file(), profile.urdf
    if profile.usd_robot:
        usd = resolve_path(profile.usd_robot)
        assert usd.is_file(), profile.usd_robot


def test_apply_profile_fills_defaults():
    merged = apply_profile({"profile": "husky", "cmd_vel": "/cmd_vel"})
    assert merged["urdf"] == "robot/husky/husky.urdf"
    assert "usd_robot" in merged
    assert merged["wheel_separation"] == pytest.approx(0.512)


def test_apply_profile_keeps_overrides():
    merged = apply_profile(
        {
            "profile": "turtlebot3_burger",
            "urdf": "robot/husky/husky.urdf",
            "wheel_separation": 0.99,
        }
    )
    assert merged["urdf"] == "robot/husky/husky.urdf"
    assert merged["wheel_separation"] == pytest.approx(0.99)


def test_isaac_yaml_loads():
    try:
        settings = Config.load(ROOT / "config" / "isaac.yaml")
    except ValueError as exc:
        if "Isaac USD world not found" in str(exc):
            pytest.skip(str(exc))
        raise
    assert settings["habitat"]["backend"] == "isaac"
    assert settings["habitat"]["robot"]["profile"] == "turtlebot3_burger"
    assert settings.channel_map().get("robot_description") == "/robot_description"
    camera = settings["habitat"]["sensors"]["camera"]
    assert camera["enabled"] is True
    assert camera["depth_channel"]
    assert camera["rgb_channel"]
    path = resolve_path(settings["habitat"]["path"])
    assert path.is_file()


def test_config_rejects_unknown_backend():
    data = Config.load(ROOT / "config" / "habitat.yaml").data
    data["habitat"]["backend"] = "unity"
    with pytest.raises(ValueError, match="backend"):
        Config.validate(data)
