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


class _CliResult:
    def __init__(self, returncode: int, stdout: str = "", stderr: str = "") -> None:
        self.returncode = returncode
        self.stdout = stdout
        self.stderr = stderr


def _print_cli(label: str, result: _CliResult) -> int:
    text = ((result.stdout or "") + (result.stderr or "")).rstrip()
    if text:
        print(f"[manip-demo] {label}\n{text}")
    else:
        print(f"[manip-demo] {label} ok" if result.returncode == 0 else f"[manip-demo] {label} failed")
    return result.returncode


class ManipClient:
    """Action client used instead of automanip.cli (build CLI vs install lib ABI)."""

    def __init__(self) -> None:
        import autolink
        from automsgs.task.common_pb2 import Status
        from automsgs.task.manipulation_pb2 import ManipulationAction

        self._Status = Status
        self._Action = ManipulationAction
        autolink.init("manip_demo")
        self.node = autolink.Node("manip_demo")
        self._client = autolink.ActionClient(
            self.node,
            "/automanip/move",
            goal_type=ManipulationAction.Goal,
            feedback_type=ManipulationAction.Feedback,
            result_type=ManipulationAction.Result,
        )

    def wait(self, timeout: float = 20.0) -> bool:
        return bool(self._client.wait_for_server(timeout_sec=timeout))

    def send(self, goal: object, timeout: float) -> _CliResult:
        handle = self._client.send_goal(goal, timeout_sec=timeout)
        if handle is None:
            return _CliResult(1, stderr="goal rejected")
        result = handle.get_result(timeout_sec=timeout)
        failed = getattr(result, "status", 0) == self._Status.FAILED
        ok = handle.is_succeeded() and not failed
        detail = getattr(result, "detail", "") or getattr(result, "error", "")
        text = str(detail or ("ok" if ok else "failed"))
        return _CliResult(0 if ok else 1, stdout=text)

    def move(self, pose: str, planner: str, execute: bool, timeout: float) -> _CliResult:
        from manip_demo_viz import POSES

        return self.move_q(POSES[pose], planner, execute, timeout)

    def move_q(
        self,
        joints: tuple[float, ...] | list[float],
        planner: str,
        execute: bool,
        timeout: float,
    ) -> _CliResult:
        from manip_demo_viz import ARM

        goal = self._Action.Goal()
        goal.group = "arm"
        goal.planner = planner
        goal.execute = execute
        goal.joint_names.extend(ARM)
        goal.joint_positions.extend(float(v) for v in joints)
        return self.send(goal, timeout)

    def add_box(
        self,
        ident: str,
        x: float,
        y: float,
        z: float,
        sx: float,
        sy: float,
        sz: float,
    ) -> _CliResult:
        _ = (ident, x, y, z, sx, sy, sz)
        # Install automanip.manipulation Goal has no collision_object (field 15).
        # Newer Python stubs would be dropped on the wire, then the server
        # treats the goal as an empty motion plan.
        return _CliResult(0, stdout="via-ready PTP (no planning-scene box)")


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


def _onnx_root(workspace: Path) -> Path | None:
    candidates = (
        workspace / "data/perception_onnx",
        AUTONOMY.parent.parent / "data/perception_onnx",
        Path("/workspace/autonomy/data/perception_onnx"),
    )
    for path in candidates:
        if (path / "models/yolo26n.onnx").is_file():
            return path
    return None


def _start_yolo(workspace: Path) -> subprocess.Popen[str] | None:
    onnx = _onnx_root(workspace)
    dag = AUTONOMY / "autonomy/perception/yolo_detector/dag/manip_detect.dag"
    conf_root = AUTONOMY / "autonomy/perception/yolo_detector"
    if onnx is None:
        print("[manip-demo] yolo26n.onnx missing; skip detector", file=sys.stderr)
        return None
    if not dag.is_file():
        print(f"[manip-demo] missing {dag}", file=sys.stderr)
        return None
    try:
        binary = _bin("mainboard")
    except FileNotFoundError:
        print("[manip-demo] mainboard not found; skip YOLO", file=sys.stderr)
        return None
    install_lib = workspace / "install/autonomy/lib"
    env = {
        **os.environ,
        "AUTOLINK_LIB_PATH": str(install_lib),
        "AUTOLINK_CONF_PATH": str(conf_root),
        "GLOG_logtostderr": "1",
    }
    print(f"[manip-demo] YOLO mainboard cwd={onnx} dag={dag}")
    return subprocess.Popen(
        [str(binary), "-d", str(dag), "--disable_plugin_autoload"],
        cwd=str(onnx),
        env=env,
        start_new_session=True,
        text=True,
    )


def _prefer_build_automsgs(workspace: Path) -> None:
    """Prefer generated automsgs so Goal.collision_object is available."""
    gen = workspace / "build/autonomy/automsgs/proto/gen/python"
    pkg = gen / "automsgs"
    if not pkg.is_dir():
        return
    sys.path.insert(0, str(gen))
    if "automsgs" in sys.modules:
        automsgs = sys.modules["automsgs"]
        paths = [str(pkg)] + [
            item for item in list(getattr(automsgs, "__path__", [])) if item != str(pkg)
        ]
        automsgs.__path__[:] = paths
    task_name = "automsgs.task"
    if task_name in sys.modules:
        task = sys.modules[task_name]
        task_dir = str(pkg / "task")
        paths = [task_dir] + [
            item for item in list(getattr(task, "__path__", [])) if item != task_dir
        ]
        task.__path__[:] = paths
    for name in list(sys.modules):
        if name.endswith("manipulation_pb2"):
            del sys.modules[name]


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
    _prefer_build_automsgs(workspace)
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
    print(f"[manip-demo] manipulation={manipulation}")
    os.environ.setdefault("PYTHONUNBUFFERED", "1")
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

    os.environ.setdefault("MUJOCO_GL", "egl")
    print("[manip-demo] AutoSim MuJoCo Franka Panda + wrist RGB-D")
    sim = subprocess.Popen(
        [python, str(RUN), "-c", str(YAML), "-m", "nav"],
        text=True,
        env={**os.environ, "MUJOCO_GL": os.environ.get("MUJOCO_GL", "egl")},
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
collision_detector: "aabb"
joint_states_topic: "/joint_states"
execution_timeout_seconds: 20
max_velocity: 1.0
max_acceleration: 2.0
max_translational_velocity: 0.5
max_translational_acceleration: 1.0
max_translational_deceleration: 1.0
max_rotational_velocity: 1.0
enable_scene_monitor: false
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

    import autolink
    from manip_demo_viz import (
        CABINET_ITEMS,
        CLOSED,
        FURNITURE,
        GRASP,
        GRIP_DURATION,
        OBJECTS,
        OPEN,
        POSES,
        PREGRASP,
        TABLE_ITEMS,
        ScenePublisher,
    )

    client = ManipClient()
    ready = False
    for _ in range(40):
        if planner.poll() is not None:
            print("[manip-demo] planner exited early", file=sys.stderr)
            stop()
            return planner.returncode or 1
        if client.wait(0.5):
            ready = True
            print("[manip-demo] action server /automanip/move ready")
            time.sleep(1.5)
            break
    if not ready:
        print("[manip-demo] planner action server not ready", file=sys.stderr)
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

    overlay_node = autolink.Node("manip_demo_viz")
    overlay = ScenePublisher(overlay_node)
    from manip_demo_viz import PoseBridge

    for item in FURNITURE:
        result = client.add_box(*item)
        _print_cli(f"scene {item[0]}", result)

    poses = PoseBridge(
        overlay_node,
        objects_fn=lambda: overlay.objects,
        joints_fn=overlay.plant_q,
    )
    yolo_started = False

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
        poses.close()
        stop()
        return code

    def _near(joints: tuple[float, ...] | list[float]) -> bool:
        current = overlay.plant_q()
        return all(
            abs(float(left) - float(right)) < 0.04
            for left, right in zip(current, joints)
        )

    def go(pose: str) -> bool:
        overlay.set_goal_named(pose)
        if _near(POSES[pose]):
            overlay.set_start_named(pose)
            overlay.clear_traj()
            return True
        overlay.set_plan_q(overlay.plant_q(), POSES[pose])
        result = client.move(pose, "pilz_ptp", execute=True, timeout=45.0)
        _print_cli(pose, result)
        if result.returncode == 0:
            overlay.set_start_named(pose)
        return result.returncode == 0

    def go_q(joints: tuple[float, ...], label: str) -> bool:
        overlay.set_goal_q(joints)
        if _near(joints):
            overlay.set_start_q(joints)
            overlay.clear_traj()
            return True
        overlay.set_plan_q(overlay.plant_q(), joints)
        result = client.move_q(joints, "pilz_ptp", execute=True, timeout=45.0)
        _print_cli(label, result)
        if result.returncode == 0:
            overlay.set_start_q(joints)
        return result.returncode == 0

    def transfer(names: tuple[str, ...], dest: str) -> bool:
        src = "table" if dest == "cabinet" else "cabinet"
        src_look = "look_table" if dest == "cabinet" else "look_cabinet"
        overlay.caption = f"{src} look, then {src} → {dest}"
        overlay.gripper(OPEN)
        if not go(src_look):
            return False
        if not go("ready"):
            return False
        for name in names:
            overlay.caption = f"{name}: {src} → {dest}"
            print(f"[manip-demo] {overlay.caption}")
            overlay.gripper(OPEN)
            overlay.caption = f"{name}: approach {src}"
            if not go_q(PREGRASP[name][src], f"{name} pre-{src}"):
                return False
            overlay.caption = f"{name}: grasp"
            if not go_q(GRASP[name][src], f"{name} grasp-{src}"):
                return False
            overlay.gripper(CLOSED)
            if not pause(GRIP_DURATION):
                return False
            overlay.attach(name)
            overlay.caption = f"{name}: lift and transit"
            if not go_q(PREGRASP[name][src], f"{name} lift-{src}"):
                overlay.detach(name, OBJECTS[name][src])
                return False
            # Extract along the opening, then raise the carried body above
            # both furniture before the joint-space PTP to the other side.
            if src == "cabinet":
                if not go("clear"):
                    overlay.detach(name, OBJECTS[name][src])
                    return False
            if not go("ready"):
                overlay.detach(name, OBJECTS[name][src])
                return False
            overlay.caption = f"{name}: approach {dest}"
            if not go_q(PREGRASP[name][dest], f"{name} pre-{dest}"):
                overlay.detach(name, OBJECTS[name][dest])
                return False
            overlay.caption = f"{name}: place"
            if not go_q(GRASP[name][dest], f"{name} place-{dest}"):
                overlay.detach(name, OBJECTS[name][dest])
                return False
            overlay.gripper(OPEN)
            if not pause(GRIP_DURATION):
                overlay.detach(name, OBJECTS[name][dest])
                return False
            overlay.detach(name, OBJECTS[name][dest])
            if not go_q(PREGRASP[name][dest], f"{name} retreat-{dest}"):
                return False
            if not go("ready"):
                return False
        return True

    overlay.set_start_named("ready")
    overlay.set_goal_named("ready")
    overlay.caption = "World frame panda_link0: camera / gripper / objects"
    print("[manip-demo] ready")
    if not pause(0.4):
        return fail("a child process exited")
    if not go("ready"):
        return fail("execute ready failed")
    overlay.gripper(OPEN)
    if not yolo_started:
        yolo = _start_yolo(workspace)
        if yolo is not None:
            children.append(yolo)
        yolo_started = True
    print("[manip-demo] shuttle table ⇄ cabinet (world frame), looping")
    cycle = 0
    while True:
        if not alive():
            overlay.close()
            poses.close()
            print("[manip-demo] a child process exited", file=sys.stderr)
            stop()
            return 1
        cycle += 1
        table_names = TABLE_ITEMS if cycle % 2 == 1 else CABINET_ITEMS
        cabinet_names = CABINET_ITEMS if cycle % 2 == 1 else TABLE_ITEMS
        overlay.caption = f"cycle {cycle}: table → cabinet"
        if not transfer(table_names, "cabinet"):
            return fail("table → cabinet failed")
        overlay.caption = f"cycle {cycle}: cabinet → table"
        if not transfer(cabinet_names, "table"):
            return fail("cabinet → table failed")


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(0)
