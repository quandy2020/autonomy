#!/usr/bin/env python3
# Copyright 2026 The Openbot Authors (duyongquan)
"""AutoSim Go2 stairs + SRU ONNX nav + DreamWaQ joint PD + Autoviz.

SRU (VAE depth encoder + LSTM-SRU) publishes body /cmd_vel from Goal Pose.
PolicyController uses that command as the 45-D proprio cmd and tracks q*.
"""

from __future__ import annotations

import importlib.util
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

AUTOSIM = Path(__file__).resolve().parents[1]
DWQ = AUTOSIM / "scripts/run_dreamwaq_demo.py"
SRU_NODE = AUTOSIM / "scripts/sru_nav_node.py"


def _load_dwq():
    spec = importlib.util.spec_from_file_location("dreamwaq_demo", DWQ)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def main() -> int:
    dwq = _load_dwq()
    workspace = dwq._workspace()
    dwq._pythonpath(workspace)
    os.environ.setdefault("AUTONOMY_ROOT", str(workspace))
    os.environ.setdefault(
        "AUTOLINK_PYTHON_DIR", str(workspace / "build/autonomy/python")
    )
    os.environ.setdefault("AUTONOMY_PATH", str(workspace / "install/autonomy"))
    lib_dirs = [
        workspace / "build/autonomy/lib",
        workspace / "install/autonomy/lib",
    ]
    extra = [str(path) for path in lib_dirs if path.is_dir()]
    if extra:
        current = os.environ.get("LD_LIBRARY_PATH", "")
        os.environ["LD_LIBRARY_PATH"] = ":".join(
            extra + ([current] if current else [])
        )
    os.environ.setdefault("PYTHONUNBUFFERED", "1")
    os.environ.setdefault("MUJOCO_GL", "egl")

    onnx = dwq._ensure_onnx()
    controller_conf, _ = dwq._write_conf(onnx)
    control_bin = dwq._bin("autonomy.control")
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

    print("[sru] AutoSim MuJoCo Go2 stairs")
    sim_log = Path("/tmp/sru_autosim.log")
    sim_fp = sim_log.open("w", encoding="utf-8")
    sim = subprocess.Popen(
        [
            sys.executable,
            str(dwq.RUN),
            "-b",
            "mujoco",
            "-c",
            str(dwq.YAML),
            "-m",
            "nav",
        ],
        text=True,
        stdout=sim_fp,
        stderr=subprocess.STDOUT,
        env={**os.environ, "MUJOCO_GL": os.environ.get("MUJOCO_GL", "egl")},
    )
    children.append(sim)
    time.sleep(6.0)
    if sim.poll() is not None:
        print("[sru] AutoSim exited early", file=sys.stderr)
        return sim.returncode or 1

    print(f"[sru] autonomy.control {control_bin}")
    ctl_log = Path("/tmp/sru_control.log")
    ctl_fp = ctl_log.open("w", encoding="utf-8")
    control = subprocess.Popen(
        [str(control_bin), f"--conf={controller_conf}"],
        text=True,
        stdout=ctl_fp,
        stderr=subprocess.STDOUT,
    )
    children.append(control)
    time.sleep(1.5)
    if control.poll() is not None:
        print("[sru] controller exited early", file=sys.stderr)
        stop()
        return control.returncode or 1

    print("[sru] SRU ONNX nav node")
    sru_env = os.environ.copy()
    sru_env.setdefault("SRU_LOCK_GOAL", "1")
    sru_env.setdefault("SRU_GOAL_X", "3.0")
    sru_env.setdefault("SRU_GOAL_Y", "0.0")
    sru = subprocess.Popen(
        [sys.executable, "-u", str(SRU_NODE)],
        text=True,
        env=sru_env,
    )
    children.append(sru)
    time.sleep(1.0)
    if sru.poll() is not None:
        print("[sru] nav node exited early", file=sys.stderr)
        stop()
        return sru.returncode or 1

    import autolink
    from automsgs.actions.nav_actions_pb2 import FollowPathAction

    autolink.init("sru_demo")
    node = autolink.Node("sru_demo")
    client = autolink.ActionClient(
        node,
        "/follow_path",
        goal_type=FollowPathAction.Goal,
        feedback_type=FollowPathAction.Feedback,
        result_type=FollowPathAction.Result,
    )
    print("[sru] waiting for /follow_path (joint PD tick)")
    if not client.wait_for_server(timeout_sec=20.0):
        print("[sru] follow_path server missing", file=sys.stderr)
        stop()
        return 1
    print(
        "[sru] Autoviz 2D Goal Pose → SRU ONNX /cmd_vel + FollowPath (legs). "
        "Stack stays up until Ctrl-C."
    )

    from automsgs.msgs.geometry_msgs.pose_stamped_pb2 import PoseStamped
    from automsgs.msgs.nav_msgs.odometry_pb2 import Odometry

    goal_x = float(os.environ.get("SRU_GOAL_X", "3.0"))
    goal_y = float(os.environ.get("SRU_GOAL_Y", "0.0"))
    goal_w = node.create_writer("/goal_pose", PoseStamped)
    latest_odom = {"msg": None}

    def on_odom(msg):
        latest_odom["msg"] = msg

    node.create_reader("/odom", on_odom, Odometry)
    log_path = Path("/tmp/sru_eval.log")
    log_fp = log_path.open("w", encoding="utf-8")
    print(f"[sru] auto Goal Pose ({goal_x:.2f}, {goal_y:.2f}) → {log_path}")
    now0 = time.time()
    g0 = PoseStamped()
    g0.header.stamp.sec = int(now0)
    g0.header.stamp.nanosec = int((now0 % 1) * 1e9)
    g0.header.frame_id = "map"
    g0.pose.position.x = goal_x
    g0.pose.position.y = goal_y
    g0.pose.orientation.w = 1.0
    goal_w.write(g0)
    goal_pubs = 1
    last_goal_pub = now0
    print(f"[sru] published /goal_pose ({goal_x:.2f}, {goal_y:.2f})")
    viz = dwq._start_autoviz(workspace)
    if viz is not None:
        children.append(viz)
    try:
        while all(proc.poll() is None for proc in children):
            now = time.time()
            if goal_pubs < 8 and now - last_goal_pub >= 1.0:
                g = PoseStamped()
                g.header.stamp.sec = int(now)
                g.header.stamp.nanosec = int((now % 1) * 1e9)
                g.header.frame_id = "map"
                g.pose.position.x = goal_x
                g.pose.position.y = goal_y
                g.pose.orientation.w = 1.0
                goal_w.write(g)
                goal_pubs += 1
                last_goal_pub = now
                if goal_pubs == 1:
                    print(f"[sru] published /goal_pose ({goal_x:.2f}, {goal_y:.2f})")
            odom = latest_odom["msg"]
            if odom is not None:
                p = odom.pose.pose.pose.position
                log_fp.write(f"{now:.3f} {p.x:.4f} {p.y:.4f} {p.z:.4f}\n")
                log_fp.flush()
            time.sleep(0.2)
    except KeyboardInterrupt:
        pass
    log_fp.close()
    stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
