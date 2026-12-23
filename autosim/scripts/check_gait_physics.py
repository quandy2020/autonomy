#!/usr/bin/env python3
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

"""Re-derive the visual gait from URDF geometry instead of taste.

During one stance phase the foot must travel backwards through the body by
s = v * duty / f.  Swinging the hip by +-theta moves the foot by 2 * R * theta,
where R is the lever from the hip pitch axis to the foot - measured by forward
kinematics, and shorter than the pelvis-to-foot drop whenever the hip axis is
offset.  The self-consistent amplitude is theta = v * duty / (2 * f * R), and
the cycle frequency follows the pendulum scale f ~ k * sqrt(g / L) with the
standing leg length L.

Both quantities come from the URDF and the robot YAML, so the check fails when
a mesh, a home pose or a speed changes without the gait being re-derived.
"""

from __future__ import annotations

import argparse
import math
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import yaml


GRAVITY = 9.80665

# Stance fraction of a cycle and the dimensionless cadence k in f = k sqrt(g/L).
# Trot spends half a cycle on each diagonal pair; a human walk keeps ~60%.
STYLES = {
    "trot": {"duty": 0.5, "cadence": 0.35},
    "alternating": {"duty": 0.6, "cadence": 0.30},
}

FEET = {
    "unitree_go2": "FL_foot",
    "unitree_g1": "left_ankle_roll_link",
}

# Joint whose offset marks the swing phase: zero means the foot is on the
# ground.  Trot bends the calf, the alternating walk bends the knee.
LIFT = {
    "unitree_go2": "FL_calf_joint",
    "unitree_g1": "left_knee_joint",
}

# Joint that swings the whole leg.  Its axis sits above the pelvis-to-foot
# drop on the G1 (hip pitch starts 0.103 m below the root), so the travel
# lever is shorter than ``L`` and has to be measured, not assumed.
SWING = {
    "unitree_go2": "FL_thigh_joint",
    "unitree_g1": "left_hip_pitch_joint",
}

# The alternating style counter-rotates the ankle by the hip swing to keep the
# sole level, which pulls the foot back a little: the lever has to include it.
LEVEL = {
    "unitree_g1": "left_ankle_pitch_joint",
}


@dataclass(frozen=True)
class Row:
    """One robot's measured geometry next to its configured gait."""

    profile: str
    style: str
    leg_m: float
    lever_m: float
    frequency_hz: float
    frequency_star: float
    stride_rad: float
    stride_star: float
    slip: float

    @property
    def ok(self) -> bool:
        """Amplitude within 30% and cadence within 50% of the derivation."""
        return self.slip <= 0.30 and abs(
            self.frequency_hz / self.frequency_star - 1.0
        ) <= 0.50

    def render(self) -> str:
        """One table line."""
        state = "ok  " if self.ok else "FAIL"
        return (
            f"{state} {self.profile:14} {self.style:11} "
            f"L={self.leg_m:.3f}m R={self.lever_m:.3f}m "
            f"f={self.frequency_hz:.2f}/{self.frequency_star:.2f}Hz "
            f"stride={self.stride_rad:.3f}/{self.stride_star:.3f}rad slip={self.slip:+.0%}"
        )


def _identity() -> list[list[float]]:
    return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]


def _rpy(r: float, p: float, y: float) -> list[list[float]]:
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def _axis_angle(axis: list[float], angle: float) -> list[list[float]]:
    norm = math.sqrt(sum(value * value for value in axis))
    if norm == 0.0 or angle == 0.0:
        return _identity()
    x, y, z = (value / norm for value in axis)
    c, s = math.cos(angle), math.sin(angle)
    k = 1.0 - c
    return [
        [c + x * x * k, x * y * k - z * s, x * z * k + y * s],
        [y * x * k + z * s, c + y * y * k, y * z * k - x * s],
        [z * x * k - y * s, z * y * k + x * s, c + z * z * k],
    ]


def _mul(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    return [
        [sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)]
        for i in range(3)
    ]


def _apply(rotation: list[list[float]], vector: list[float]) -> list[float]:
    return [sum(rotation[i][k] * vector[k] for k in range(3)) for i in range(3)]


def _numbers(value: str | None) -> list[float]:
    return [float(item) for item in (value or "0 0 0").split()]


@dataclass(frozen=True)
class LegChain:
    """Joint chain from the URDF root down to one foot."""

    foot: str
    joints: tuple[dict, ...]

    def offset(self, angles: dict[str, float]) -> list[float]:
        """Foot position relative to the URDF root, in metres."""
        rotation = _identity()
        offset = [0.0, 0.0, 0.0]
        for joint in self.joints:
            moved = _apply(rotation, joint["xyz"])
            offset = [offset[i] + moved[i] for i in range(3)]
            rotation = _mul(rotation, _rpy(*joint["rpy"]))
            moving = joint["type"] != "fixed"
            angle = float(angles.get(joint["name"], 0.0)) if moving else 0.0
            rotation = _mul(rotation, _axis_angle(joint["axis"], angle))
        return offset


def leg_chain(urdf: Path, foot: str) -> LegChain:
    """Collect the joint chain that carries one foot."""
    root = ET.parse(urdf).getroot()
    joints = []
    for joint in root.findall("joint"):
        origin = joint.find("origin")
        axis = joint.find("axis")
        joints.append(
            {
                "name": joint.get("name"),
                "parent": joint.find("parent").get("link"),
                "child": joint.find("child").get("link"),
                "xyz": _numbers(origin.get("xyz") if origin is not None else None),
                "rpy": _numbers(origin.get("rpy") if origin is not None else None),
                "axis": _numbers(axis.get("xyz") if axis is not None else None),
                "type": joint.get("type"),
            }
        )
    by_child = {joint["child"]: joint for joint in joints}
    links = [link.get("name") for link in root.findall("link")]
    if foot not in links:
        raise ValueError(f"{urdf.name}: no link named {foot}")
    chain = []
    current = foot
    while current in by_child:
        joint = by_child[current]
        chain.append(joint)
        current = joint["parent"]
    return LegChain(foot, tuple(reversed(chain)))


def leg_length(urdf: Path, foot: str, home: dict[str, float]) -> float:
    """Standing hip-to-foot drop from URDF forward kinematics."""
    return -leg_chain(urdf, foot).offset(home)[2]


def swing_lever(
    chain: LegChain,
    joint: str,
    home: dict[str, float],
    level: str | None = None,
    step: float = 0.01,
) -> float:
    """Metres of foot travel per radian of swing, by central difference.

    ``level`` is the joint the gait counter-rotates while swinging, so the
    derivative follows the pose the robot actually takes, not the hip alone.
    """
    high = dict(home)
    low = dict(home)
    base = float(home.get(joint, 0.0))
    high[joint] = base + step
    low[joint] = base - step
    if level is not None:
        ankle = float(home.get(level, 0.0))
        high[level] = ankle - step
        low[level] = ankle + step
    return abs(chain.offset(high)[0] - chain.offset(low)[0]) / (2.0 * step)


def evaluate(root: Path) -> list[Row]:
    """Derive and compare the gait of every profile that ships one."""
    rows: list[Row] = []
    for profile, foot in FEET.items():
        config_path = root / "config" / "robots" / f"{profile}.yaml"
        data = yaml.safe_load(config_path.read_text(encoding="utf-8"))
        robot = data["habitat"]["robot"]
        gait = robot.get("gait") or {}
        if not gait.get("enabled", False):
            continue
        style = str(gait.get("style") or "trot").strip().lower()
        if style not in STYLES:
            raise ValueError(f"{profile}: unknown gait style {style!r}")
        duty = STYLES[style]["duty"]
        cadence = STYLES[style]["cadence"]
        home = robot.get("joint_positions") or {}
        chain = leg_chain(root / "robot" / profile / f"{profile}.urdf", foot)
        length = -chain.offset(home)[2]
        lever = swing_lever(chain, SWING[profile], home, LEVEL.get(profile))
        frequency = float(gait.get("frequency_hz", 1.5))
        speed = float(gait.get("speed_ref", 0.45))
        stride = float(gait.get("stride_rad", 0.2))
        frequency_star = cadence * math.sqrt(GRAVITY / length)
        stride_star = speed * duty / (2.0 * frequency * lever)
        required = speed * duty / frequency
        actual = 2.0 * lever * stride
        rows.append(
            Row(
                profile=profile,
                style=style,
                leg_m=length,
                lever_m=lever,
                frequency_hz=frequency,
                frequency_star=frequency_star,
                stride_rad=stride,
                stride_star=stride_star,
                slip=abs(actual - required) / required,
            )
        )
    return rows


@dataclass(frozen=True)
class Cycle:
    """Stance-phase foot travel measured on the shipped gait code."""

    profile: str
    speed: float
    expected: float
    travel: float

    @property
    def error(self) -> float:
        """Relative difference between measured and predicted travel."""
        return self.travel / self.expected - 1.0 if self.expected else 0.0

    @property
    def ok(self) -> bool:
        """Travel within 15% of the no-slip prediction."""
        return abs(self.error) <= 0.15

    def render(self) -> str:
        """One table line."""
        state = "ok  " if self.ok else "FAIL"
        return (
            f"{state} {self.profile:14} v={self.speed:.2f}m/s "
            f"travel={self.travel:.3f}/{self.expected:.3f}m "
            f"err={self.error:+.1%}"
        )


def stance_travel(root: Path, profile: str, factor: float) -> Cycle:
    """Sample ``KinematicGait`` and measure the planted foot's travel.

    The formula check compares two numbers; this one runs the shipped gait at
    ``factor * speed_ref`` and measures where the foot actually ends up, so a
    change to the phase or amplitude maths cannot slip through.
    """
    package = str(root.resolve())
    if package not in sys.path:
        sys.path.insert(0, package)
    from autosim.robot.gait import GaitConfig, KinematicGait
    from autosim.robot.joints import load_joints

    data = yaml.safe_load(
        (root / "config" / "robots" / f"{profile}.yaml").read_text(encoding="utf-8")
    )
    robot = data["habitat"]["robot"]
    block = robot["gait"]
    home = {str(k): float(v) for k, v in (robot.get("joint_positions") or {}).items()}
    urdf = root / "robot" / profile / f"{profile}.urdf"
    joints = load_joints(urdf)
    config = GaitConfig.from_mapping(block)
    walker = KinematicGait(config, home, joints)
    chain = leg_chain(urdf, FEET[profile])
    lift_joint = LIFT[profile]

    speed = float(block.get("speed_ref", 0.45)) * factor
    cadence = walker.cadence(factor)
    dt = 1.0 / 240.0
    for _ in range(int(2.5 / dt)):
        walker.step(speed, 0.0, dt)
    xs = []
    for _ in range(int(round(3.0 / cadence / dt))):
        targets = walker.step(speed, 0.0, dt)
        lift = targets.get(lift_joint)
        if lift is None or abs(lift - home.get(lift_joint, 0.0)) > 1e-9:
            continue
        angles = {**home, **targets}
        xs.append(chain.offset(angles)[0])
    expected = speed * STYLES[config.style]["duty"] / cadence
    return Cycle(profile, speed, expected, max(xs) - min(xs))


def cycles(root: Path) -> list[Cycle]:
    """Measure every gait at its reference speed and at twice that speed."""
    return [
        stance_travel(root, profile, factor)
        for profile in FEET
        if (root / "robot" / profile / f"{profile}.urdf").is_file()
        for factor in (1.0, 2.0)
    ]


def main(argv: list[str] | None = None) -> int:
    """Print the derivation and cycle tables; exit 1 on a drifted gait."""
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=root)
    args = parser.parse_args(argv)
    rows = evaluate(args.root.resolve())
    for row in rows:
        print(row.render())
    bad = [row for row in rows if not row.ok]
    print(f"{len(rows)} gaits, {len(bad)} off the derivation")
    measured = cycles(args.root.resolve())
    for cycle in measured:
        print(cycle.render())
    slipped = [cycle for cycle in measured if not cycle.ok]
    print(f"{len(measured)} cycles, {len(slipped)} off the implementation check")
    return 1 if bad or slipped else 0


if __name__ == "__main__":
    sys.exit(main())
