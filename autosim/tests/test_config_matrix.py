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

"""Every shipped robot profile preflights on the backends that own it."""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]


def _matrix_module():
    path = ROOT / "scripts" / "check_config_matrix.py"
    spec = importlib.util.spec_from_file_location("autosim_check_config_matrix", path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def _require_assets():
    if not (ROOT / "robot").is_dir():
        pytest.skip("robot assets are not part of this checkout")


def test_profiles_are_discovered():
    """The matrix walks the shipped ``config/robots`` YAML files."""
    profiles = _matrix_module().shipped_profiles(ROOT)
    assert "unitree_g1" in profiles
    assert "unitree_go2" in profiles


def test_fake_and_habitat_accept_every_profile():
    """A profile that preflights on neither backend is broken."""
    _require_assets()
    rows = _matrix_module().evaluate(ROOT, backends=["fake", "habitat"])
    assert rows
    assert [row for row in rows if row.state != "ok"] == []


def test_isaac_skips_profiles_without_usd():
    """URDF-only robots are a documented skip, not a failure."""
    _require_assets()
    rows = _matrix_module().evaluate(ROOT, backends=["isaac"], profiles=["unitree_g1"])
    assert [(row.backend, row.profile, row.state) for row in rows] == [
        ("isaac", "unitree_g1", "skip")
    ]


def test_preflight_reports_the_visual_gait():
    """``--check-config`` states whether the gait is active."""
    _require_assets()
    from autosim.runtime import Config
    from autosim.runtime.presets import compose_config

    config = compose_config(
        ROOT / "config" / "habitat.yaml", scene="empty", robot="unitree_go2"
    )
    lines = Config.preflight(config.data)
    assert any(line.startswith("ok: gait style=trot") for line in lines)


def test_non_habitat_backends_turn_the_gait_off():
    """Only the Habitat plant has legs; other backends say so up front."""
    _require_assets()
    from autosim.runtime import Config
    from autosim.runtime.presets import compose_config

    config = compose_config(
        ROOT / "config" / "mujoco.yaml", scene="empty", robot="unitree_go2"
    )
    assert "ok: gait disabled" in Config.preflight(config.data)
