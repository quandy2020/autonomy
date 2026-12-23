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

"""Deterministic visual gait for the Unitree G1 and Go2 URDFs.

Habitat drives the robot base kinematically.  This module adds a repeatable
joint cycle so the legs follow ``/cmd_vel`` instead of sliding in a frozen pose.
It is deliberately not a balance controller or a learned locomotion policy:
the base still follows the planar plant, and the leg angles are visual targets.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable, Mapping

from autosim.robot.joints import Joint


_STYLES = ("trot", "alternating")

# Cadence may rise at most this far above ``frequency_hz`` when the stride is
# already saturated.  Beyond it the cycle reads as a blur, so the feet slide.
_CADENCE_LIMIT = 4.0


@dataclass(frozen=True)
class GaitConfig:
    """Validated visual-gait settings."""

    style: str
    frequency_hz: float = 1.5
    stride_rad: float = 0.20
    knee_rad: float = 0.24
    hip_roll_rad: float = 0.03
    arm_swing_rad: float = 0.06
    ramp_sec: float = 0.30
    speed_ref: float = 0.45
    turn_ref: float = 1.0

    @classmethod
    def from_mapping(cls, block: Mapping[str, object]) -> "GaitConfig":
        """Parse a ``habitat.robot.gait`` block.

        Args:
            block: Mapping from the robot YAML.

        Returns:
            Parsed immutable settings.

        Raises:
            ValueError: Invalid style, boolean, or numeric range.
        """
        if not isinstance(block, Mapping):
            raise ValueError("habitat.robot.gait must be a mapping")
        enabled = block.get("enabled", False)
        if not isinstance(enabled, bool):
            raise ValueError("habitat.robot.gait.enabled must be a bool")
        style = str(block.get("style") or "trot").strip().lower()
        if style not in _STYLES:
            raise ValueError(
                "habitat.robot.gait.style must be 'trot' or 'alternating'"
            )

        def number(key: str, default: float, low: float, high: float) -> float:
            try:
                value = float(block.get(key, default))
            except (TypeError, ValueError) as exc:
                raise ValueError(
                    f"habitat.robot.gait.{key} must be a number"
                ) from exc
            if not math.isfinite(value) or not low <= value <= high:
                raise ValueError(
                    f"habitat.robot.gait.{key} must be in [{low}, {high}]"
                )
            return value

        return cls(
            style=style,
            frequency_hz=number("frequency_hz", 1.5, 0.1, 5.0),
            stride_rad=number("stride_rad", 0.20, 0.0, 0.8),
            knee_rad=number("knee_rad", 0.24, 0.0, 0.8),
            hip_roll_rad=number("hip_roll_rad", 0.03, 0.0, 0.25),
            arm_swing_rad=number("arm_swing_rad", 0.06, 0.0, 0.4),
            ramp_sec=number("ramp_sec", 0.30, 0.05, 3.0),
            speed_ref=number("speed_ref", 0.45, 0.05, 5.0),
            turn_ref=number("turn_ref", 1.0, 0.1, 10.0),
        )


_TROT_LEGS = (
    {
        "name": "front_left",
        "phase": 0.0,
        "side": 1.0,
        "hip": "FL_hip_joint",
        "thigh": "FL_thigh_joint",
        "calf": "FL_calf_joint",
    },
    {
        "name": "front_right",
        "phase": math.pi,
        "side": -1.0,
        "hip": "FR_hip_joint",
        "thigh": "FR_thigh_joint",
        "calf": "FR_calf_joint",
    },
    {
        "name": "rear_left",
        "phase": math.pi,
        "side": 1.0,
        "hip": "RL_hip_joint",
        "thigh": "RL_thigh_joint",
        "calf": "RL_calf_joint",
    },
    {
        "name": "rear_right",
        "phase": 0.0,
        "side": -1.0,
        "hip": "RR_hip_joint",
        "thigh": "RR_thigh_joint",
        "calf": "RR_calf_joint",
    },
)

_ALTERNATING_LEGS = (
    {
        "name": "left",
        "phase": 0.0,
        "side": 1.0,
        "hip": "left_hip_pitch_joint",
        "knee": "left_knee_joint",
        "ankle": "left_ankle_pitch_joint",
        "arm": "left_shoulder_pitch_joint",
    },
    {
        "name": "right",
        "phase": math.pi,
        "side": -1.0,
        "hip": "right_hip_pitch_joint",
        "knee": "right_knee_joint",
        "ankle": "right_ankle_pitch_joint",
        "arm": "right_shoulder_pitch_joint",
    },
)


def gait_joint_names(style: str) -> tuple[str, ...]:
    """Return the URDF joints used by a visual-gait style."""
    if style == "trot":
        return tuple(
            name
            for leg in _TROT_LEGS
            for name in (leg["hip"], leg["thigh"], leg["calf"])
        )
    if style == "alternating":
        return tuple(
            name
            for leg in _ALTERNATING_LEGS
            for name in (leg["hip"], leg["knee"], leg["ankle"], leg["arm"])
        )
    raise ValueError(f"unknown gait style: {style}")


def validate_gait(joints: Mapping[str, Joint], block: Mapping[str, object]) -> GaitConfig:
    """Validate a gait block against the robot's actual joint names."""
    config = GaitConfig.from_mapping(block)
    missing = set(gait_joint_names(config.style)) - set(joints)
    if missing:
        raise ValueError(
            "habitat.robot.gait style "
            f"{config.style!r} requires URDF joints: {', '.join(sorted(missing))}"
        )
    return config


class KinematicGait:
    """Phase-driven joint targets blended with the configured home pose."""

    def __init__(
        self,
        config: GaitConfig,
        home: Mapping[str, float],
        joints: Mapping[str, Joint],
    ) -> None:
        self.config = config
        self.joints = dict(joints)
        self.home = {}
        for name in gait_joint_names(config.style):
            joint = self.joints.get(name)
            if joint is None:
                raise ValueError(f"gait joint missing from URDF: {name}")
            value = float(home.get(name, joint.home()))
            self.home[name] = joint.check(value)
        self.phase = 0.0
        self.strength = 0.0

    @staticmethod
    def _clamp(value: float, low: float, high: float) -> float:
        return max(low, min(high, value))

    def _bounded(self, name: str, value: float) -> float:
        joint = self.joints[name]
        if joint.lower is not None:
            value = max(float(joint.lower), value)
        if joint.upper is not None:
            value = min(float(joint.upper), value)
        return joint.check(value)

    def cadence(self, speed: float) -> float:
        """Cycle frequency for a speed ratio of ``speed`` (1.0 = ``speed_ref``).

        The no-slip relation ``stride = v * duty / (2 * f * L)`` can be met in
        two ways: grow the stride, or grow the frequency.  The stride saturates
        at ``speed_ref`` (joint limits bound it), so above that the cadence has
        to follow the speed or the stance foot starts skating.

        Args:
            speed: Commanded speed divided by ``speed_ref``, unclamped.

        Returns:
            Cycle frequency in Hz, at most ``_CADENCE_LIMIT`` times the
            configured value.
        """
        return self.config.frequency_hz * min(max(1.0, speed), _CADENCE_LIMIT)

    def step(
        self,
        linear: float,
        angular: float,
        dt: float,
        *,
        manual_joints: Iterable[str] = (),
    ) -> dict[str, float]:
        """Advance one control tick.

        Args:
            linear: Measured forward speed in m/s.
            angular: Measured yaw rate in rad/s.
            dt: Control period in seconds.
            manual_joints: Joint names currently owned by ``/joint_commands``.
                They are left untouched so manual control keeps priority.

        Returns:
            Partial joint targets.  An empty mapping means the gait is idle and
            already at its home pose.
        """
        for value in (linear, angular, dt):
            if not math.isfinite(float(value)):
                raise ValueError("gait inputs must be finite")
        dt = max(0.0, float(dt))
        if dt <= 0.0:
            return {}
        manual = {str(name) for name in manual_joints}

        speed = max(
            abs(float(linear)) / self.config.speed_ref,
            abs(float(angular)) / self.config.turn_ref,
        )
        moving = self._clamp((speed - 0.02) / 0.98, 0.0, 1.0)
        alpha = min(1.0, dt / self.config.ramp_sec)
        was_active = self.strength > 1e-4
        self.strength += (moving - self.strength) * alpha
        if self.strength < 1e-4:
            self.strength = 0.0
            if was_active:
                return {
                    name: value
                    for name, value in self.home.items()
                    if name not in manual
                }
            return {}

        direction = 1.0 if float(linear) >= 0.0 else -1.0
        turn = self._clamp(
            float(angular) / self.config.turn_ref, -1.0, 1.0
        )
        self.phase = (
            self.phase
            + math.tau * self.cadence(speed) * dt
        ) % math.tau
        offsets: dict[str, float] = {}

        if self.config.style == "trot":
            for leg in _TROT_LEGS:
                leg_phase = self.phase + float(leg["phase"])
                side_scale = self._clamp(
                    1.0 - 0.22 * float(leg["side"]) * turn, 0.55, 1.35
                )
                # Go2 thigh axis +Y: +q sends the foot aft. Forward walk is
                # anterior reach in swing (cos>0) and stance retraction, so
                # thigh offset is -sin(φ), not +sin (that is a reverse step).
                swing = -math.sin(leg_phase) * self.config.stride_rad
                swing *= self.strength * direction * side_scale
                lift = max(0.0, math.cos(leg_phase))
                lift *= self.config.knee_rad * self.strength * side_scale
                sway = math.sin(leg_phase) * self.config.hip_roll_rad
                sway *= self.strength * float(leg["side"])
                offsets[str(leg["hip"])] = sway
                offsets[str(leg["thigh"])] = swing
                offsets[str(leg["calf"])] = -lift
        else:
            for leg in _ALTERNATING_LEGS:
                leg_phase = self.phase + float(leg["phase"])
                side_scale = self._clamp(
                    1.0 - 0.18 * float(leg["side"]) * turn, 0.6, 1.3
                )
                swing = math.sin(leg_phase) * self.config.stride_rad
                swing *= self.strength * direction * side_scale
                lift = max(0.0, math.cos(leg_phase))
                lift *= self.config.knee_rad * self.strength * side_scale
                offsets[str(leg["knee"])] = lift
                offsets[str(leg["hip"])] = swing
                # Keep the sole approximately level through the visual swing.
                offsets[str(leg["ankle"])] = -(swing + lift)
                offsets[str(leg["arm"])] = -(
                    math.sin(leg_phase)
                    * self.config.arm_swing_rad
                    * self.strength
                    * direction
                )

        return {
            name: self._bounded(name, self.home[name] + offset)
            for name, offset in offsets.items()
            if name not in manual
        }
