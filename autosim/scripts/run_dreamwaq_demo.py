#!/usr/bin/env python3
# Copyright 2026 The Openbot Authors (duyongquan)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
#
# MuJoCo Go2 stairs + PolicyController ONNX from Qinzx03/DreamWaQ_Lab.

"""Closed-loop DreamWaQ_Lab Go2 verification.

1. AutoSim MuJoCo stairs hall (Unitree Go2)
2. autonomy.control PolicyController (C++ ONNX, 12-DoF joints + cmd_vel)
3. Autoviz RobotModel / depth / lidar / stair markers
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
YAML = AUTOSIM / "config/dreamwaq_mujoco.yaml"
RUN = AUTOSIM / "scripts/run.py"
EXPORT = (
    AUTONOMY
    / "autonomy/control/controller/policy_controller/tools/export_dreamwaq_stub.py"
)
SIDECAR = AUTONOMY / "autonomy/control/conf/policy_config_dreamwaq.pb.txt"
CONTROLLER = AUTONOMY / "autonomy/control/conf/controller_dreamwaq.pb.txt"
AUTOVIZ_CFG = AUTONOMY / "autoviz/config/dreamwaq.autoviz"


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
    raise FileNotFoundError(f"{name} not on PATH; source install/setup.bash")


def _workspace() -> Path:
    env = os.environ.get("AUTONOMY_ROOT", "").strip()
    if env:
        return Path(env)
    for candidate in (AUTONOMY.parent.parent, AUTONOMY.parent, AUTONOMY):
        if (candidate / "build/autonomy").is_dir() or (
            candidate / "install/autonomy"
        ).is_dir():
            return candidate
    return AUTONOMY


def _pythonpath(workspace: Path) -> None:
    extras = [
        str(workspace / "build/autonomy/python"),
        str(AUTOSIM),
        str(workspace / "build/autonomy/automsgs/proto/gen/python"),
        str(workspace / "install/autonomy/lib/python"),
    ]
    current = os.environ.get("PYTHONPATH", "")
    parts = extras + ([current] if current else [])
    os.environ["PYTHONPATH"] = ":".join(p for p in parts if p)
    sys.path[:0] = [p for p in extras if p not in sys.path]


def _display() -> str:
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
    try:
        binary = _bin("autoviz")
    except FileNotFoundError:
        print("[dreamwaq] autoviz binary not found; skip GUI", file=sys.stderr)
        return None
    if not AUTOVIZ_CFG.is_file():
        print(f"[dreamwaq] missing Autoviz config: {AUTOVIZ_CFG}", file=sys.stderr)
        return None
    display = _display()
    env = {
        **os.environ,
        "DISPLAY": display,
        "QT_X11_NO_MITSHM": "1",
        "AUTOVIZ_ALLOW_ROOT_GUI": "1",
    }
    env.pop("LIBGL_ALWAYS_SOFTWARE", None)
    env.pop("QT_OPENGL", None)
    env["AUTOVIZ_USE_HARDWARE_GL"] = "1"
    for candidate in (
        os.environ.get("XAUTHORITY", "").strip(),
        "/tmp/.Xauthority-1000",
    ):
        if candidate and Path(candidate).is_file():
            env["XAUTHORITY"] = candidate
            break
    print(f"[dreamwaq] Autoviz DISPLAY={display} --config {AUTOVIZ_CFG}")
    log = Path(tempfile.gettempdir()) / "dreamwaq_autoviz.log"
    handle = log.open("w", encoding="utf-8")
    return subprocess.Popen(
        [str(binary), "--config", str(AUTOVIZ_CFG)],
        env=env,
        stdout=handle,
        stderr=subprocess.STDOUT,
        start_new_session=True,
        text=True,
    )


def _ensure_onnx() -> Path:
    override = os.environ.get("DREAMWAQ_ONNX", "").strip()
    if override:
        path = Path(override).expanduser()
        if not path.is_file():
            raise FileNotFoundError(f"DREAMWAQ_ONNX not found: {path}")
        print(f"[dreamwaq] trained/custom ONNX {path}")
        return path
    trained = AUTONOMY / "autonomy/control/testdata/dreamwaq/dreamwaq_lab.onnx"
    if trained.is_file() and trained.stat().st_size > 100:
        print(f"[dreamwaq] trained Lab ONNX {trained}")
        return trained
    out = AUTONOMY / "autonomy/control/testdata/dreamwaq/dreamwaq_stub.onnx"
    if out.is_file() and out.stat().st_size > 100:
        print(
            "[dreamwaq] using I/O stub dreamwaq_stub.onnx "
            "(not trained DreamWaQ++ weights; set DREAMWAQ_ONNX)"
        )
        return out
    print(f"[dreamwaq] export stub ONNX → {out}")
    subprocess.check_call([sys.executable, str(EXPORT), "-o", str(out)])
    return out


def _write_conf(onnx: Path) -> tuple[Path, Path]:
    sidecar = Path(tempfile.gettempdir()) / "policy_config_dreamwaq.pb.txt"
    text = SIDECAR.read_text(encoding="utf-8")
    lines = []
    for line in text.splitlines():
        if line.strip().startswith("model_path:"):
            lines.append(f'  model_path: "{onnx}"')
        else:
            lines.append(line)
    sidecar.write_text("\n".join(lines) + "\n", encoding="utf-8")
    controller = Path(tempfile.gettempdir()) / "controller_dreamwaq.pb.txt"
    ctext = CONTROLLER.read_text(encoding="utf-8")
    ctext = ctext.replace(
        'config_path: "src/autonomy/autonomy/control/conf/policy_config_dreamwaq.pb.txt"',
        f'config_path: "{sidecar}"',
    )
    controller.write_text(ctext, encoding="utf-8")
    return controller, sidecar


def main() -> int:
    workspace = _workspace()
    _pythonpath(workspace)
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

    onnx = _ensure_onnx()
    controller_conf, _sidecar = _write_conf(onnx)
    control_bin = _bin("autonomy.control")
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

    print("[dreamwaq] AutoSim MuJoCo Go2 stairs")
    sim_log = Path(tempfile.gettempdir()) / "dreamwaq_autosim.log"
    sim_fp = sim_log.open("w", encoding="utf-8")
    sim = subprocess.Popen(
        [sys.executable, str(RUN), "-b", "mujoco", "-c", str(YAML), "-m", "nav"],
        text=True,
        stdout=sim_fp,
        stderr=subprocess.STDOUT,
        env={**os.environ, "MUJOCO_GL": os.environ.get("MUJOCO_GL", "egl")},
    )
    children.append(sim)
    time.sleep(4.0)
    if sim.poll() is not None:
        sim_fp.close()
        print("[dreamwaq] AutoSim exited early", file=sys.stderr)
        try:
            print(sim_log.read_text(encoding="utf-8")[-4000:], file=sys.stderr)
        except OSError:
            pass
        return sim.returncode or 1

    print(f"[dreamwaq] autonomy.control {control_bin}")
    control = subprocess.Popen(
        [str(control_bin), f"--conf={controller_conf}"],
        text=True,
    )
    children.append(control)
    time.sleep(1.5)
    if control.poll() is not None:
        print("[dreamwaq] controller exited early", file=sys.stderr)
        stop()
        return control.returncode or 1

    viz = _start_autoviz(workspace)
    if viz is not None:
        children.append(viz)

    import autolink
    from automsgs.actions.nav_actions_pb2 import FollowPathAction

    autolink.init("dreamwaq_demo")
    node = autolink.Node("dreamwaq_demo")
    from automsgs.msgs.nav_msgs.path_pb2 import Path as NavPath

    plan_w = node.create_writer("/plan", NavPath, qos_depth=2)

    client = autolink.ActionClient(
        node,
        "/follow_path",
        goal_type=FollowPathAction.Goal,
        feedback_type=FollowPathAction.Feedback,
        result_type=FollowPathAction.Result,
    )
    print("[dreamwaq] waiting for /follow_path")
    if not client.wait_for_server(timeout_sec=20.0):
        print("[dreamwaq] follow_path server missing", file=sys.stderr)
        stop()
        return 1

    print(
        "[dreamwaq] Autoviz 2D Goal Pose → /goal_pose → /follow_path "
        "(policy_controller). Stack stays up until Ctrl-C."
    )
    try:
        while all(proc.poll() is None for proc in children):
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    stop()
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(0)
