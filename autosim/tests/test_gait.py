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

"""Visual gait: phase bookkeeping, manual override, limits, config checks."""

import math
from pathlib import Path

import pytest
import yaml

from autosim.robot.gait import (
    GaitConfig,
    KinematicGait,
    gait_joint_names,
    validate_gait,
)
from autosim.robot.joints import Joint


_GO2_LIMITS = {
    "hip": (-1.0472, 1.0472),
    "thigh": (-1.5708, 4.5379),
    "calf": (-2.7227, -0.83776),
}

GO2_JOINTS = {
    f"{leg}_{part}_joint": Joint(
        f"{leg}_{part}_joint", "revolute", f"{leg}_{part}", *_GO2_LIMITS[part]
    )
    for leg in ("FL", "FR", "RL", "RR")
    for part in ("hip", "thigh", "calf")
}

G1_JOINTS = {
    f"{side}_{part}_joint": Joint(
        f"{side}_{part}_joint", "revolute", f"{side}_{part}", -3.0, 3.0,
    )
    for side in ("left", "right")
    for part in ("hip_pitch", "knee", "ankle_pitch", "shoulder_pitch")
}

GO2_HOME = {
    f"{leg}_{part}_joint": value
    for leg in ("FL", "FR", "RL", "RR")
    for part, value in (("hip", 0.0), ("thigh", 0.82), ("calf", -1.64))
}

G1_HOME = {
    f"{side}_{part}_joint": value
    for side in ("left", "right")
    for part, value in (
        ("hip_pitch", -0.12), ("knee", 0.26), ("ankle_pitch", -0.14),
        ("shoulder_pitch", 0.10),
    )
}


def _trot(**overrides):
    block = {
        "enabled": True, "style": "trot", "frequency_hz": 2.0,
        "stride_rad": 0.3, "knee_rad": 0.0, "hip_roll_rad": 0.0,
        "ramp_sec": 0.05, "speed_ref": 0.5, "turn_ref": 1.0,
    }
    block.update(overrides)
    return KinematicGait(GaitConfig.from_mapping(block), GO2_HOME, GO2_JOINTS)


def _alternating(**overrides):
    block = {
        "enabled": True, "style": "alternating", "frequency_hz": 1.5,
        "stride_rad": 0.2, "knee_rad": 0.25, "arm_swing_rad": 0.1,
        "ramp_sec": 0.05, "speed_ref": 0.45, "turn_ref": 1.0,
    }
    block.update(overrides)
    return KinematicGait(GaitConfig.from_mapping(block), G1_HOME, G1_JOINTS)


def test_trot_pairs_diagonal_legs():
    gait = _trot()
    # At speed_ref the cadence is the configured 2 Hz, so 0.1 s is a quarter
    # of a cycle and both diagonal pairs sit at their extremes.
    targets = gait.step(0.5, 0.0, 0.1)
    # FL and RR share a phase; FR and RL are half a cycle away.
    assert targets["FL_thigh_joint"] == pytest.approx(targets["RR_thigh_joint"])
    assert targets["FR_thigh_joint"] == pytest.approx(targets["RL_thigh_joint"])
    # Quarter-cycle: FL/RR in swing reach (thigh −), FR/RL in stance retract (thigh +).
    assert targets["FL_thigh_joint"] < GO2_HOME["FL_thigh_joint"] - 0.1
    assert targets["FR_thigh_joint"] > GO2_HOME["FR_thigh_joint"] + 0.1


def test_alternating_legs_and_arms_are_opposed():
    gait = _alternating()
    targets = gait.step(0.45, 0.0, 0.1)
    assert targets["left_knee_joint"] > G1_HOME["left_knee_joint"]
    assert targets["right_knee_joint"] == pytest.approx(G1_HOME["right_knee_joint"])
    assert targets["left_hip_pitch_joint"] > G1_HOME["left_hip_pitch_joint"]
    assert targets["right_hip_pitch_joint"] < G1_HOME["right_hip_pitch_joint"]
    # Arms swing against the leg on the same side.
    assert targets["left_shoulder_pitch_joint"] < G1_HOME["left_shoulder_pitch_joint"]


def test_manual_joints_keep_priority():
    gait = _trot()
    targets = gait.step(
        1.0, 0.0, 0.1, manual_joints=("FL_thigh_joint", "FL_calf_joint")
    )
    assert "FL_thigh_joint" not in targets
    assert "FL_calf_joint" not in targets
    assert "FR_thigh_joint" in targets


def test_idle_gait_settles_back_to_home_once():
    gait = _trot()
    assert gait.step(1.0, 0.0, 0.05)
    settled = {}
    for _ in range(200):
        settled = gait.step(0.0, 0.0, 0.05)
        if settled:
            break
    assert settled, "idle gait must publish the home pose"
    for name, value in settled.items():
        assert value == pytest.approx(GO2_HOME[name])
    assert gait.step(0.0, 0.0, 0.05) == {}


def test_targets_stay_inside_urdf_limits():
    home = dict(GO2_HOME)
    home["FL_calf_joint"] = -2.7
    gait = KinematicGait(
        GaitConfig.from_mapping(
            {"enabled": True, "style": "trot", "knee_rad": 0.8, "ramp_sec": 0.05}
        ),
        home,
        GO2_JOINTS,
    )
    for _ in range(20):
        targets = gait.step(1.0, 0.0, 0.05)
        for name, value in targets.items():
            joint = GO2_JOINTS[name]
            assert joint.lower - 1e-9 <= value <= joint.upper + 1e-9


def test_zero_dt_is_a_noop():
    assert _trot().step(1.0, 0.0, 0.0) == {}


def _phase_rate(gait, linear, window=0.1, dt=0.01):
    """Cadence in rad/s, measured after the ramp-in has settled."""
    for _ in range(int(round(2.0 / dt))):
        gait.step(linear, 0.0, dt)
    start = gait.phase
    for _ in range(int(round(window / dt))):
        gait.step(linear, 0.0, dt)
    return ((gait.phase - start) % math.tau) / window


def test_cadence_matches_the_configured_frequency_at_reference_speed():
    assert _phase_rate(_trot(), 0.5) == pytest.approx(math.tau * 2.0, rel=0.02)


def test_cadence_follows_overspeed_so_the_stance_foot_keeps_up():
    """Above speed_ref the stride is capped, so f has to scale with v."""
    slow = _phase_rate(_trot(), 0.5)
    assert _phase_rate(_trot(), 1.0) / slow == pytest.approx(2.0, rel=0.03)


def test_cadence_stops_at_the_cap_instead_of_blurring():
    assert _phase_rate(_trot(), 5.0) == pytest.approx(
        math.tau * 2.0 * 4.0, rel=0.03
    )


def test_stride_stays_saturated_while_the_cadence_rises():
    """Amplitude must not grow past stride_rad once speed_ref is reached."""

    def peak(linear):
        gait = _trot()
        high = 0.0
        for _ in range(400):
            targets = gait.step(linear, 0.0, 0.01)
            offset = targets.get("FL_thigh_joint")
            if offset is not None:
                high = max(
                    high, abs(offset - GO2_HOME["FL_thigh_joint"])
                )
        return high

    assert peak(1.0) == pytest.approx(peak(0.5), rel=0.02)
    assert peak(1.0) == pytest.approx(0.30, rel=0.05)


def test_non_finite_inputs_are_rejected():
    with pytest.raises(ValueError):
        _trot().step(math.nan, 0.0, 0.05)


@pytest.mark.parametrize(
    "block",
    [
        {"enabled": True, "style": "gallop"},
        {"enabled": True, "frequency_hz": 0.0},
        {"enabled": True, "stride_rad": 3.0},
        {"enabled": "yes"},
    ],
)
def test_invalid_blocks_are_rejected(block):
    with pytest.raises(ValueError):
        GaitConfig.from_mapping(block)


def test_validate_gait_reports_missing_joints():
    with pytest.raises(ValueError, match="FL_hip_joint"):
        validate_gait(G1_JOINTS, {"enabled": True, "style": "trot"})


def test_gait_joint_names_cover_the_style():
    assert "FL_calf_joint" in gait_joint_names("trot")
    assert "left_ankle_pitch_joint" in gait_joint_names("alternating")


@pytest.mark.parametrize(
    ("profile", "style"),
    [("unitree_g1", "alternating"), ("unitree_go2", "trot")],
)
def test_shipped_unitree_configs_enable_their_gait(profile, style):
    root = Path(__file__).resolve().parents[1]
    data = yaml.safe_load((root / "config" / "robots" / f"{profile}.yaml").read_text())
    gait = data["habitat"]["robot"]["gait"]
    assert gait["enabled"] is True
    assert gait["style"] == style
    assert data["habitat"]["sensors"]["camera"]["optical_frame"].endswith("_frame")


def test_go2_ik_home_and_forward_touchdown():
    from autosim.robot.go2_ik import apply_go2_foot_ik, go2_leg_ik

    thigh, calf = go2_leg_ik(0.0, -0.29)
    assert thigh == pytest.approx(0.82, abs=0.08)
    assert calf == pytest.approx(-1.64, abs=0.12)
    td: dict[str, float] = {}
    apply_go2_foot_ik(td, phase=math.pi / 2, linear=0.5, angular=0.0)
    lo: dict[str, float] = {}
    apply_go2_foot_ik(lo, phase=3.0 * math.pi / 2, linear=0.5, angular=0.0)
    # Touchdown: foot anterior → thigh more flexed (smaller) than lift-off.
    assert td["FL_thigh_joint"] < lo["FL_thigh_joint"] - 0.08
