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

"""The shipped gaits match the URDF-derived geometry, not hand tuning."""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]


def _physics_module():
    path = ROOT / "scripts" / "check_gait_physics.py"
    spec = importlib.util.spec_from_file_location("autosim_check_gait_physics", path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


pytestmark = pytest.mark.skipif(
    not (ROOT / "robot").is_dir(),
    reason="robot assets are not part of this checkout",
)


def _rows() -> dict:
    return {row.profile: row for row in _physics_module().evaluate(ROOT)}


def test_shipped_gaits_match_the_derivation():
    """Amplitude and cadence stay within the physical tolerance."""
    bad = [row.render() for row in _rows().values() if not row.ok]
    assert bad == []


def test_leg_lengths_come_from_the_urdf():
    """Forward kinematics at the home pose gives hip-to-foot drop."""
    rows = _rows()
    assert rows["unitree_go2"].leg_m == pytest.approx(0.291, abs=0.01)
    assert rows["unitree_g1"].leg_m == pytest.approx(0.752, abs=0.01)


def test_the_g1_swing_lever_is_shorter_than_its_leg():
    """Hip axis offset plus ankle counter-rotation make R < L on the G1."""
    rows = _rows()
    assert rows["unitree_go2"].lever_m == pytest.approx(0.291, abs=0.01)
    assert rows["unitree_g1"].lever_m == pytest.approx(0.631, abs=0.01)
    assert rows["unitree_g1"].lever_m < rows["unitree_g1"].leg_m


def test_walk_stride_tracks_its_derivation():
    """The G1 walk amplitude follows v·duty/(2fR), not the old 0.22 rad."""
    row = _rows()["unitree_g1"]
    assert row.stride_rad == pytest.approx(row.stride_star, rel=0.1)
    assert row.frequency_hz == pytest.approx(row.frequency_star, rel=0.1)
