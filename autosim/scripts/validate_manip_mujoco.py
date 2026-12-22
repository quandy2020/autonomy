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

"""Plant-only check: MuJoCo test_arm follows a named-state JointTrajectory.

Does not start Autolink. For the full stack:

  python3 src/autonomy/autosim/scripts/run.py -c src/autonomy/autosim/config/manip_mujoco.yaml
  automanip.manipulation --flagfile=src/autonomy/automanip/automanip/conf/manipulation_mujoco.pb.txt
  automanip.cli move-named ready
  # Autoviz: Panels → Manipulation; RobotModel on /robot_description + /joint_states
"""

from __future__ import annotations

import sys
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def main() -> int:
    import mujoco  # noqa: F401  — fail fast if the extra is missing

    from autosim.backends import create_backend
    from autosim.robot.trajectory import sample_joint_trajectory
    from autosim.runtime.settings import Config

    settings = Config.load(ROOT / "config" / "manip_mujoco.yaml")
    world = create_backend(settings.data)
    try:
        home = world.joint_states()
        assert set(home) >= {"joint1", "joint2"}, home
        world.set_joint_positions({"joint1": 0.0, "joint2": 0.0})
        message = SimpleNamespace(
            joint_names=["joint1", "joint2"],
            points=[
                SimpleNamespace(
                    positions=[0.0, 0.0],
                    time_from_start=SimpleNamespace(sec=0, nanosec=0),
                ),
                SimpleNamespace(
                    positions=[0.5, -0.25],
                    time_from_start=SimpleNamespace(sec=1, nanosec=0),
                ),
            ],
        )
        mid = sample_joint_trajectory(message, 0.5)
        world.set_joint_positions(mid)
        now = world.joint_states()
        assert abs(now["joint1"] - 0.25) < 1e-6
        assert abs(now["joint2"] + 0.125) < 1e-6
        end = sample_joint_trajectory(message, 1.0)
        world.set_joint_positions(end)
        world.step()
        ready = world.joint_states()
        assert abs(ready["joint1"] - 0.5) < 1e-6
        assert abs(ready["joint2"] + 0.25) < 1e-6
    finally:
        world.close()
    print("MANIP_MUJOCO_OK joint1=0.5 joint2=-0.25")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
