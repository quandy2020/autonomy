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

"""``/cmd_vel`` reaches the visual gait; manual joints keep priority."""

from __future__ import annotations

from pathlib import Path

import pytest

from autosim.bridge.messages import Messages
from autosim.robot.urdf import UrdfModel
from autosim.runtime import Config, Runner
from tests.fake_simulator import FakeSimulator
from tests.test_runner_smoke import FakeLink

pytestmark = pytest.mark.skipif(
    not (Path(__file__).resolve().parents[1] / "robot").is_dir(),
    reason="robot assets are not part of this checkout",
)


def _runner(profile: str = "unitree_go2") -> tuple[Runner, list]:
    """Runner on the fake plant with ``drive_gait`` recorded, not simulated."""
    root = UrdfModel.package_root()
    data = Config.load(root / "config" / "robots" / f"{profile}.yaml").data
    data["habitat"]["sensors"]["chase"]["enabled"] = False
    simulator = FakeSimulator()
    simulator.urdf = UrdfModel.load(
        data["habitat"]["robot"].get("urdf") or f"robot/{profile}/{profile}.urdf"
    )
    calls: list = []

    def record(linear, angular, dt, manual_joints=()):
        calls.append((linear, angular, dt, tuple(manual_joints)))

    simulator.drive_gait = record
    # FakeSimulator has no joint plant; the joint-command path only needs a
    # readable pose so it can decide whether to write.
    simulator.joint_states = lambda: {}
    simulator.set_joint_positions = lambda targets: None
    runner = Runner(Config.load(data), link=FakeLink(), simulator=simulator)
    runner.sensor_worker.start()
    return runner, calls


def _drive(runner: Runner, linear: float, angular: float, ticks: int) -> None:
    reader = runner.bridge.command_reader
    for _ in range(ticks):
        reader.pending_message = Messages.encode_twist_stamped(
            linear, angular, runner.clock.stamp()
        )
        reader.has_message = True
        runner.cycle(0.02)


def test_cmd_vel_scales_the_visual_gait():
    """Measured /cmd_vel reaches the gait at the control period."""
    runner, calls = _runner()
    try:
        _drive(runner, 0.3, 0.0, ticks=100)
    finally:
        runner.sensor_worker.stop()
    assert calls
    peak = max(linear for linear, _angular, _dt, _manual in calls)
    assert peak > 0.2
    assert all(dt == pytest.approx(0.02) for _linear, _a, dt, _m in calls)


def test_manual_joints_are_reported_to_the_gait():
    """/joint_commands ownership is passed through so the gait skips it."""
    runner, calls = _runner()
    runner.joint_targets["FL_thigh_joint"] = 0.12
    try:
        _drive(runner, 0.3, 0.0, ticks=20)
    finally:
        runner.sensor_worker.stop()
    assert calls
    assert all("FL_thigh_joint" in manual for *_rest, manual in calls)
