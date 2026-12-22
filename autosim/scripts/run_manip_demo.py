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

"""MoveIt RViz Quickstart-style demo on MuJoCo Franka Panda + gripper.

Opaque RobotModel is the scene robot. Green/orange ghosts are Query Start/Goal.
Plan publishes a pose trail; Execute moves the plant. Ctrl+C stops the plant
(not Autoviz).
"""

from __future__ import annotations

import os
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

AUTOSIM = Path(__file__).resolve().parents[1]
AUTONOMY = AUTOSIM.parent
CONF = AUTONOMY / "automanip/automanip/conf/manipulation_mujoco.pb.txt"
TEST_DATA = AUTONOMY / "automanip/automanip/test_data"
YAML = AUTOSIM / "config/manip_mujoco.yaml"
RUN = AUTOSIM / "scripts/run.py"


def _bin(name: str) -> Path:
    env = os.environ.get("PATH", "")
    for folder in env.split(":"):
        candidate = Path(folder) / name
        if candidate.is_file() and os.access(candidate, os.X_OK):
            return candidate
    env_root = os.environ.get("AUTONOMY_ROOT", "").strip()
    roots: list[Path] = []
    if env_root:
        roots.extend(
            (Path(env_root) / "install/autonomy", Path(env_root) / "build/autonomy")
        )
    roots.extend(
        (
            Path("/workspace/autonomy/install/autonomy"),
            Path("/workspace/autonomy/build/autonomy"),
            Path(os.environ.get("AUTONOMY_PATH", "")),
            AUTONOMY.parent.parent / "install/autonomy",
            AUTONOMY.parent.parent / "build/autonomy",
            AUTONOMY.parent / "build/autonomy",
        )
    )
    for root in roots:
        if not root:
            continue
        candidate = root / "bin" / name
        if candidate.is_file() and os.access(candidate, os.X_OK):
            return candidate
    raise FileNotFoundError(
        f"{name} not on PATH; source install/setup.bash or build automanip"
    )


def _run_cli(cli: Path, *args: str, timeout: float = 40.0) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [str(cli), *args],
        check=False,
        text=True,
        capture_output=True,
        timeout=timeout,
        env={**os.environ, "GLOG_minloglevel": "0"},
    )


def _print_cli(label: str, result: subprocess.CompletedProcess[str]) -> int:
    text = ((result.stdout or "") + (result.stderr or "")).rstrip()
    if text:
        print(f"[manip-demo] {label}\n{text}")
    else:
        print(f"[manip-demo] {label} ok" if result.returncode == 0 else f"[manip-demo] {label} failed")
    return result.returncode


def _display() -> str:
    """Prefer an existing X11 socket so Autoviz can open on the host."""
    raw = os.environ.get("DISPLAY", "").strip()
    if raw:
        num = raw.split(":", 1)[-1].split(".", 1)[0]
        if Path(f"/tmp/.X11-unix/X{num}").is_socket():
            return raw if raw.startswith(":") else f":{num}"
    for path in sorted(Path("/tmp/.X11-unix").glob("X*")):
        if path.is_socket():
            return f":{path.name[1:]}"
    return raw or ":0"


def _start_autoviz(workspace: Path) -> subprocess.Popen[str] | None:
    config = AUTONOMY / "autoviz/config/manip.autoviz"
    try:
        binary = _bin("autoviz")
    except FileNotFoundError:
        print("[manip-demo] autoviz binary not found; skip GUI", file=sys.stderr)
        return None
    if not config.is_file():
        print(f"[manip-demo] missing Autoviz config: {config}", file=sys.stderr)
        return None
    display = _display()
    assets = AUTONOMY / "automanip/bolza/examples/assets"
    env = {
        **os.environ,
        "DISPLAY": display,
        "QT_X11_NO_MITSHM": "1",
        "AUTOVIZ_ALLOW_ROOT_GUI": "1",
        "QT_OPENGL": os.environ.get("QT_OPENGL", "software"),
        "LIBGL_ALWAYS_SOFTWARE": os.environ.get("LIBGL_ALWAYS_SOFTWARE", "1"),
        "BOLZA_ROBOTIC_ASSETS": str(assets),
        "AUTOMANIP_ROBOTIC_ASSETS": str(assets),
        "AUTOVIZ_RESOURCE_PATH": str(assets),
    }
    xauth = workspace / ".docker.xauth"
    if xauth.is_file():
        env.setdefault("XAUTHORITY", str(xauth))
    print(f"[manip-demo] Autoviz DISPLAY={display} --config {config}")
    return subprocess.Popen(
        [str(binary), "--config", str(config)],
        env=env,
        start_new_session=True,
        text=True,
    )


def _pythonpath(workspace: Path) -> None:
    extras = [
        str(AUTOSIM / "scripts"),
        str(workspace / "build/autonomy/python"),
        str(workspace / "build/autonomy/automsgs/proto/gen/python"),
        str(workspace / "install/autonomy/lib/python"),
        str(workspace / "build/python"),
    ]
    current = os.environ.get("PYTHONPATH", "")
    parts = extras + ([current] if current else [])
    os.environ["PYTHONPATH"] = ":".join(p for p in parts if p)
    sys.path[:0] = [p for p in extras if p not in sys.path]


def _workspace() -> Path:
    """Colcon root that contains ``build/autonomy`` when present."""
    env = os.environ.get("AUTONOMY_ROOT", "").strip()
    if env:
        return Path(env)
    for candidate in (AUTONOMY.parent.parent, AUTONOMY.parent, AUTONOMY):
        if (candidate / "build/autonomy").is_dir() or (
            candidate / "install/autonomy"
        ).is_dir():
            return candidate
    return AUTONOMY


def main() -> int:
    workspace = _workspace()
    _pythonpath(workspace)
    os.environ.setdefault("AUTONOMY_ROOT", str(workspace))
    os.environ.setdefault(
        "AUTOLINK_PYTHON_DIR", str(workspace / "build/autonomy/python")
    )
    os.environ.setdefault("AUTONOMY_PATH", str(workspace / "install/autonomy"))
    # Use install/lib, not build/lib: mixing install binaries with the build
    # tree SIGSEGVs, and build libautomanip needs libompl.so.16 which is not
    # in this image.
    install_lib = workspace / "install/autonomy/lib"
    if install_lib.is_dir():
        os.environ["LD_LIBRARY_PATH"] = str(install_lib) + (
            (":" + os.environ["LD_LIBRARY_PATH"])
            if os.environ.get("LD_LIBRARY_PATH")
            else ""
        )
    if not CONF.is_file():
        print(f"missing conf: {CONF}", file=sys.stderr)
        return 1
    if not YAML.is_file():
        print(f"missing yaml: {YAML}", file=sys.stderr)
        return 1

    manipulation = _bin("automanip.manipulation")
    cli = _bin("automanip.cli")
    print(f"[manip-demo] manipulation={manipulation}")
    print(f"[manip-demo] cli={cli}")
    python = sys.executable
    children: list[subprocess.Popen[str]] = []

    def stop(_signum: int | None = None, _frame: object | None = None) -> None:
        for proc in reversed(children):
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
        deadline = time.time() + 5.0
        for proc in children:
            while proc.poll() is None and time.time() < deadline:
                time.sleep(0.1)
            if proc.poll() is None:
                proc.kill()

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)

    print("[manip-demo] AutoSim MuJoCo Franka Panda")
    sim = subprocess.Popen(
        [python, str(RUN), "-c", str(YAML), "-m", "nav"],
        text=True,
    )
    children.append(sim)
    time.sleep(2.0)
    if sim.poll() is not None:
        print("[manip-demo] AutoSim exited early", file=sys.stderr)
        return sim.returncode or 1

    urdf = TEST_DATA / "panda.urdf"
    srdf = TEST_DATA / "panda.srdf"
    # Installed ManipulationOptions proto has no enable_loopback / gripper_* /
    # pipelines keys; unknown fields make the whole text proto fail to parse.
    text = f"""# Panda plant — fields accepted by the installed automanip.manipulation.
robot_description: "{urdf}"
robot_description_semantic: "{srdf}"
planning_group: "arm"
planner_id: "pilz_ptp"
kinematics_solver: "kdl"
controller_id: "arm_controller"
enable_servo: false
planning_time_milliseconds: 8000
goal_joint_tolerance: 0.01
goal_position_tolerance: 0.005
goal_orientation_tolerance: 0.05
default_joints: "panda_joint1"
default_joints: "panda_joint2"
default_joints: "panda_joint3"
default_joints: "panda_joint4"
default_joints: "panda_joint5"
default_joints: "panda_joint6"
default_joints: "panda_joint7"
base_frame: "panda_link0"
tip_frame: "panda_hand_tcp"
use_joint_trajectory_controller: true
trajectory_topic: "/arm_controller/joint_trajectory"
action_name: "/automanip/move"
adapters: "fix_start_state_bounds"
adapters: "fix_start_state_path_constraints"
adapters: "dense_sample"
adapters: "time_parameterization"
adapters: "validate_path"
adapters: "check_constraints"
collision_detector: "fcl"
joint_states_topic: "/joint_states"
execution_timeout_seconds: 45
max_velocity: 1.0
max_acceleration: 2.0
max_translational_velocity: 0.5
max_translational_acceleration: 1.0
max_translational_deceleration: 1.0
max_rotational_velocity: 1.0
enable_scene_monitor: true
execution_deviation_tolerance: 0.0
execution_effort_tolerance: 0.0
effort_tracking_proportional_gain: 0.0
maximum_effort_command: 50.0
occupancy_self_filter_padding: 0.08
max_planning_attempts: 3
"""
    conf_file = Path(tempfile.gettempdir()) / "manipulation_mujoco.pb.txt"
    conf_file.write_text(text, encoding="utf-8")
    print("[manip-demo] automanip.manipulation (hardware JointTrajectory)")
    planner = subprocess.Popen(
        [str(manipulation), f"--conf={conf_file}"],
        text=True,
    )
    children.append(planner)
    time.sleep(1.5)

    ready = False
    status_out = ""
    for _ in range(30):
        if planner.poll() is not None:
            print("[manip-demo] planner exited early", file=sys.stderr)
            stop()
            return planner.returncode or 1
        try:
            result = _run_cli(cli, "status", timeout=20.0)
        except subprocess.TimeoutExpired as exc:
            status_out = (exc.stdout or "") + (exc.stderr or "") + " (timeout)"
            time.sleep(0.5)
            continue
        status_out = (result.stdout or "") + (result.stderr or "")
        if result.returncode == 0 and "ready=" in (result.stdout or ""):
            print("[manip-demo] status\n" + (result.stdout or "").rstrip())
            ready = True
            break
        time.sleep(0.5)
    if not ready:
        print("[manip-demo] planner not ready:\n" + status_out, file=sys.stderr)
        stop()
        return 1

    viz = _start_autoviz(workspace)
    if viz is not None:
        time.sleep(2.0)
        if viz.poll() is not None:
            print(
                f"[manip-demo] Autoviz exited immediately code={viz.returncode}",
                file=sys.stderr,
            )

    import autolink
    from manip_demo_viz import CLOSED, OPEN, WALL, ScenePublisher

    autolink.init("manip_demo_viz")
    overlay = ScenePublisher(autolink.Node("manip_demo_viz"))

    def alive() -> bool:
        return sim.poll() is None and planner.poll() is None

    def pause(seconds: float) -> bool:
        deadline = time.time() + seconds
        while time.time() < deadline:
            if not alive():
                return False
            time.sleep(0.2)
        return True

    def fail(msg: str, code: int = 1) -> int:
        print(f"[manip-demo] {msg}", file=sys.stderr)
        overlay.close()
        stop()
        return code

    overlay.set_start_named("home")
    overlay.set_goal_named("ready")
    overlay.caption = "Panda scene + Query Start (green) + Query Goal (orange)"
    print("[manip-demo] 1/6 Query Start / Goal (green / orange ghosts)")
    if not pause(3.0):
        return fail("a child process exited")

    print("[manip-demo] 2/6 Plan home → ready (Show Trail)")
    overlay.caption = "Plan: Show Trail of planned poses"
    planned = _run_cli(
        cli, "move-named", "ready", "--planner", "pilz_ptp", "--plan-only", timeout=25.0
    )
    _print_cli("plan-only ready", planned)
    if planned.returncode != 0:
        return fail("plan-only ready failed", planned.returncode)
    overlay.play_trail(3.0)
    if not pause(1.0):
        return fail("a child process exited")

    print("[manip-demo] 3/6 Execute planned trajectory")
    overlay.caption = "Execute (simulated hardware)"
    executed = _run_cli(cli, "move-named", "ready", "--planner", "pilz_ptp", timeout=45.0)
    _print_cli("execute ready", executed)
    if executed.returncode != 0:
        return fail("execute ready failed", executed.returncode)
    overlay.set_start_named("ready")
    if not pause(1.5):
        return fail("a child process exited")

    print("[manip-demo] 4/6 Gripper close / open")
    overlay.caption = "Parallel-jaw gripper close then open"
    overlay.gripper(CLOSED)
    if not pause(1.2):
        return fail("a child process exited")
    overlay.gripper(OPEN)
    if not pause(1.2):
        return fail("a child process exited")

    print("[manip-demo] 5/6 Planning scene: add box, PTP collides")
    overlay.show_wall = True
    overlay.set_goal_named("grasp")
    overlay.caption = "PTP through the wall fails; OMPL will go around"
    add_wall = _run_cli(
        cli,
        "add-box",
        "wall",
        "--x",
        str(WALL["x"]),
        "--y",
        str(WALL["y"]),
        "--z",
        str(WALL["z"]),
        "--sx",
        str(WALL["sx"]),
        "--sy",
        str(WALL["sy"]),
        "--sz",
        str(WALL["sz"]),
        timeout=10.0,
    )
    _print_cli("add-box wall", add_wall)
    if add_wall.returncode != 0:
        return fail("add-box wall failed", add_wall.returncode)
    ptp = _run_cli(
        cli, "move-named", "grasp", "--planner", "pilz_ptp", "--plan-only", timeout=20.0
    )
    _print_cli("pilz plan-only", ptp)
    if not pause(2.0):
        return fail("a child process exited")

    print("[manip-demo] 6/6 OMPL around the wall, trail, execute")
    overlay.caption = "OMPL planned path (trail) then Execute"
    ompl_plan = _run_cli(
        cli, "move-named", "grasp", "--planner", "ompl", "--plan-only", timeout=40.0
    )
    _print_cli("ompl plan-only", ompl_plan)
    if ompl_plan.returncode != 0:
        return fail("ompl plan-only failed", ompl_plan.returncode)
    overlay.play_trail(3.5)
    ompl_exec = _run_cli(
        cli, "move-named", "grasp", "--planner", "ompl", timeout=60.0
    )
    _print_cli("ompl execute", ompl_exec)
    if ompl_exec.returncode != 0:
        return fail("ompl execute failed", ompl_exec.returncode)
    overlay.set_start_named("grasp")
    overlay.gripper(CLOSED)
    if not pause(1.0):
        return fail("a child process exited")
    after = _run_cli(cli, "status", timeout=8.0)
    _print_cli("status", after)
    overlay.caption = "Manipulation dock: Plan / Execute. Ctrl+C stops the plant."
    print(
        "[manip-demo] Quickstart loop done. Manipulation dock: Plan / Execute. "
        "Plant running; Ctrl+C to stop."
    )
    while True:
        if not alive():
            overlay.close()
            print("[manip-demo] a child process exited", file=sys.stderr)
            stop()
            return 1
        time.sleep(1.0)


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(0)
