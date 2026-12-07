#!/usr/bin/env python3
# Copyright 2026 The Openbot Authors (duyongquan)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.

"""Closed-loop SanD planner check on an AutoSim RGB-D world.

Each tick: fake pinhole depth + pose + goal → C++ PolicyModel PredictTwist
(ONNX denoiser + ESDF critic) → body Twist along Q1 → unicycle plant.
Does not attach production ControllerServer, so it can run beside a stack.

Example::

    python3 src/autonomy/autosim/scripts/validate_sand_planner.py \
        --out artifacts/sand_planner_autosim
"""

from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[4]
AUTOSIM_PACKAGE_ROOT = REPO_ROOT / "src/autonomy/autosim"
if str(AUTOSIM_PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(AUTOSIM_PACKAGE_ROOT))
for _proto_python in (
    REPO_ROOT / "build/autonomy/automsgs/proto/gen/python",
    REPO_ROOT / "build/automsgs/proto/gen/python",
    REPO_ROOT / "install/autonomy/lib/python",
):
    if (_proto_python / "automsgs").is_dir() and str(_proto_python) not in sys.path:
        sys.path.insert(0, str(_proto_python))

DEFAULT_CONFIG = (
    REPO_ROOT / "src/autonomy/autosim/config/scenarios/coverage/sand_planner.yaml"
)
DEFAULT_TOY_SIDECAR = (
    REPO_ROOT
    / "src/autonomy/autonomy/control/testdata/sand_planner/policy_config_sand_planner_toy.pb.txt"
)
DEFAULT_TOY_ONNX = (
    REPO_ROOT
    / "src/autonomy/autonomy/control/testdata/sand_planner/sand_planner_toy_denoiser_step.onnx"
)
DEFAULT_OFFICIAL_SIDECAR = (
    REPO_ROOT
    / "src/autonomy/autonomy/control/conf/policy_config_sand_planner_example.pb.txt"
)
DEFAULT_OFFICIAL_ONNX = (
    REPO_ROOT
    / "src/autonomy/autonomy/control/conf/models/sand_planner_nomax_denoiser_step.onnx"
)
DEFAULT_BINARY = (
    REPO_ROOT / "build/autonomy/bin/control.policy_sand_planner_autosim_probe"
)


def find_probe(explicit: str) -> Path:
    path = Path(explicit)
    if path.is_file():
        return path
    for candidate in (
        REPO_ROOT / "build/autonomy/bin/control.policy_sand_planner_autosim_probe",
        REPO_ROOT / "install/autonomy/lib/autonomy/control.policy_sand_planner_autosim_probe",
    ):
        if candidate.is_file():
            return candidate
    return path


class Occupancy:
    """2-D lethal mask from the scenario volume body band."""

    def __init__(self, world, robot_radius: float) -> None:
        self.robot_radius = float(robot_radius)
        volume = world.occupancy_volume()
        if volume is None:
            self.occupied = None
            return
        cells, origin, resolution = volume
        self.origin = np.asarray(origin, dtype=np.float64)
        self.resolution = float(resolution)
        band = np.zeros(cells.shape[:2], dtype=bool)
        nz = cells.shape[2]
        for iz in range(nz):
            z = self.origin[2] + (iz + 0.5) * self.resolution
            if 0.2 <= z <= 1.2:
                band |= cells[:, :, iz]
        self.occupied = band

    def collides(self, x: float, y: float) -> bool:
        if self.occupied is None:
            return False
        radius = max(1, int(math.ceil(self.robot_radius / self.resolution)))
        cx = int(math.floor((x - self.origin[0]) / self.resolution))
        cy = int(math.floor((y - self.origin[1]) / self.resolution))
        height, width = self.occupied.shape[1], self.occupied.shape[0]
        for dy in range(-radius, radius + 1):
            for dx in range(-radius, radius + 1):
                if dx * dx + dy * dy > radius * radius:
                    continue
                gx, gy = cx + dx, cy + dy
                if gx < 0 or gy < 0 or gx >= width or gy >= height:
                    return True
                if self.occupied[gx, gy]:
                    return True
        return False


def pick_goal(occupancy: Occupancy, spawn: Tuple[float, float, float],
              distance: float) -> Optional[Tuple[float, float]]:
    x0, y0, yaw = spawn
    for scale in (1.0, 0.75, 0.5, 1.25, 1.5):
        gx = x0 + math.cos(yaw) * distance * scale
        gy = y0 + math.sin(yaw) * distance * scale
        if not occupancy.collides(gx, gy):
            mid_x = 0.5 * (x0 + gx)
            mid_y = 0.5 * (y0 + gy)
            if not occupancy.collides(mid_x, mid_y):
                return gx, gy
    for heading in np.linspace(0.0, 2.0 * math.pi, 16, endpoint=False):
        gx = x0 + math.cos(heading) * distance
        gy = y0 + math.sin(heading) * distance
        if not occupancy.collides(gx, gy):
            return gx, gy
    return None


class SandProbe:
    """One long-lived C++ PolicyModel process."""

    def __init__(self, binary: Path, sidecar: Path, onnx: Path,
                 max_diffusion_steps: int) -> None:
        self._tmpdir = tempfile.TemporaryDirectory(prefix="sand_autosim_")
        self._status = Path(self._tmpdir.name) / "status"
        command = [
            str(binary),
            "--sidecar",
            str(sidecar),
            "--onnx",
            str(onnx),
            "--max-diffusion-steps",
            str(max_diffusion_steps),
            "--status",
            str(self._status),
        ]
        self.process = subprocess.Popen(
            command,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            cwd=str(REPO_ROOT),
        )
        assert self.process.stdout is not None and self.process.stdin is not None
        deadline = time.time() + 30.0
        while time.time() < deadline:
            if self.process.poll() is not None:
                raise RuntimeError("probe exited before ready")
            if self._status.is_file() and "ready" in self._status.read_text(
                    encoding="utf-8", errors="replace"):
                break
            time.sleep(0.05)
        else:
            raise RuntimeError("probe did not write status=ready")
        self._stdout_buf = b""
        os.set_blocking(self.process.stdout.fileno(), False)
        self._read_sand_line()

    def tick(self, depth: np.ndarray, stamp: float, pose: Tuple[float, float, float],
             velocity: Tuple[float, float], goal: Tuple[float, float]) -> dict:
        height, width = int(depth.shape[0]), int(depth.shape[1])
        raster = np.nan_to_num(depth.astype(np.float32, copy=False), nan=0.0)
        header = (
            f"{width} {height} {stamp:.6f} {pose[0]:.6f} {pose[1]:.6f} {pose[2]:.6f} "
            f"{velocity[0]:.6f} {velocity[1]:.6f} {goal[0]:.6f} {goal[1]:.6f}\n"
        )
        assert self.process.stdin is not None and self.process.stdout is not None
        self.process.stdin.write(header.encode("ascii"))
        self.process.stdin.write(raster.tobytes(order="C"))
        self.process.stdin.flush()
        line = self._read_sand_line()
        parts = line.split()
        if len(parts) < 2 or parts[1] != "ok":
            return {"ok": False, "error": line[9:] if line.startswith("SAND err ") else line}
        return {
            "ok": True,
            "vx": float(parts[2]),
            "wz": float(parts[3]),
            "infer_ms": float(parts[4]),
            "controls": int(float(parts[5])),
            "q1_x": float(parts[6]),
            "q1_y": float(parts[7]),
            "qn_x": float(parts[8]),
            "qn_y": float(parts[9]),
        }

    def _read_sand_line(self) -> str:
        assert self.process.stdout is not None
        deadline = time.time() + 60.0
        fd = self.process.stdout.fileno()
        while time.time() < deadline:
            if b"\n" not in self._stdout_buf:
                try:
                    chunk = os.read(fd, 4096)
                except BlockingIOError:
                    chunk = b""
                if chunk:
                    self._stdout_buf += chunk
                elif self.process.poll() is not None:
                    raise RuntimeError("probe exited")
                else:
                    time.sleep(0.01)
                    continue
            while b"\n" in self._stdout_buf:
                raw, self._stdout_buf = self._stdout_buf.split(b"\n", 1)
                line = raw.decode("utf-8", "replace").strip()
                if line.startswith("SAND "):
                    return line
        raise RuntimeError("timed out waiting for SAND reply")

    def close(self) -> None:
        if self.process.stdin:·
            try:
                self.process.stdin.write(b"quit\n")
                self.process.stdin.flush()
            except BrokenPipeError:
                pass
        self.process.kill()
        self.process.wait(timeout=5)
        self._tmpdir.cleanup()


def integrate(x: float, y: float, yaw: float, vx: float, wz: float,
              dt: float) -> Tuple[float, float, float]:
    yaw_next = yaw + wz * dt
    x_next = x + vx * math.cos(yaw) * dt
    y_next = y + vx * math.sin(yaw) * dt
    return x_next, y_next, yaw_next


def run(args: argparse.Namespace) -> int:
    from autosim.backends.registry import create_backend
    from autosim.runtime.settings import Config

    sidecar = Path(args.sidecar).resolve()
    onnx = Path(args.onnx).resolve()
    binary = find_probe(args.binary)
    if not sidecar.is_file():
        print(json.dumps({"error": f"missing sidecar {sidecar}"}))
        return 2
    if not onnx.is_file():
        print(json.dumps({"error": f"missing onnx {onnx}"}))
        return 2
    if not binary.is_file():
        print(json.dumps({
            "error": f"missing probe {binary}",
            "hint": "colcon build --packages-select autonomy --cmake-args -DBUILD_TEST=OFF",
        }))
        return 2

    config = Config.load(Path(args.config).resolve())
    habitat = config.data["habitat"]
    world = create_backend(config.data)
    spawn = tuple(float(v) for v in habitat.get("spawn", [0.0, 0.0, 0.0]))
    occupancy = Occupancy(world, args.robot_radius)
    world.set_pose(*spawn)
    goal = pick_goal(occupancy, spawn, args.goal_distance)
    if goal is None:
        world.close()
        print(json.dumps({"error": "no collision-free goal near spawn"}))
        return 1

    probe = SandProbe(binary, sidecar, onnx, args.max_diffusion_steps)
    x, y, yaw = spawn
    vx, wz = 0.0, 0.0
    start_distance = math.hypot(goal[0] - x, goal[1] - y)
    history: List[dict] = []
    collisions = 0
    infer_failures = 0
    started = time.time()
    try:
        for step in range(args.steps):
            world.set_pose(x, y, yaw)
            _color, depth = world.color_depth()
            stamp = 1000.0 + step * args.dt
            reply = probe.tick(depth, stamp, (x, y, yaw), (vx, wz), goal)
            if not reply.get("ok"):
                infer_failures += 1
                vx, wz = 0.0, 0.0
                history.append({"step": step, "ok": False, "error": reply.get("error"),
                                "x": x, "y": y, "distance": math.hypot(goal[0] - x, goal[1] - y)})
                continue
            vx = float(np.clip(reply["vx"], 0.0, args.max_vx))
            wz = float(np.clip(reply["wz"], -args.max_wz, args.max_wz))
            nx, ny, nyaw = integrate(x, y, yaw, vx, wz, args.dt)
            if occupancy.collides(nx, ny):
                collisions += 1
                vx, wz = 0.0, 0.0
            else:
                x, y, yaw = nx, ny, nyaw
            distance = math.hypot(goal[0] - x, goal[1] - y)
            history.append({
                "step": step,
                "ok": True,
                "x": round(x, 4),
                "y": round(y, 4),
                "yaw": round(yaw, 4),
                "vx": round(vx, 4),
                "wz": round(wz, 4),
                "infer_ms": round(reply["infer_ms"], 2),
                "q1_x": round(reply["q1_x"], 4),
                "q1_y": round(reply["q1_y"], 4),
                "qn_x": round(reply["qn_x"], 4),
                "qn_y": round(reply["qn_y"], 4),
                "distance": round(distance, 4),
            })
            if distance <= args.goal_tolerance:
                break
    finally:
        probe.close()
        world.close()

    final_distance = math.hypot(goal[0] - x, goal[1] - y)
    progress = start_distance - final_distance
    success = (
        infer_failures == 0
        and collisions == 0
        and (final_distance <= args.goal_tolerance or progress >= args.min_progress)
    )
    summary = {
        "config": str(Path(args.config).resolve()),
        "sidecar": str(sidecar),
        "onnx": str(onnx),
        "backend": habitat.get("backend"),
        "scenario": (habitat.get("scenario") or {}).get("type"),
        "spawn": list(spawn),
        "goal": [goal[0], goal[1]],
        "start_distance": round(start_distance, 4),
        "final_distance": round(final_distance, 4),
        "progress": round(progress, 4),
        "steps": len(history),
        "collisions": collisions,
        "infer_failures": infer_failures,
        "elapsed_sec": round(time.time() - started, 2),
        "success": success,
        "trajectory": history[-12:],
    }
    out_dir = Path(args.out).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "summary.json").write_text(
        json.dumps(summary, indent=2), encoding="utf-8"
    )
    print(json.dumps(summary, indent=2))
    return 0 if success else 1


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default=str(DEFAULT_CONFIG))
    parser.add_argument("--binary", default=str(DEFAULT_BINARY))
    parser.add_argument("--sidecar", default=str(DEFAULT_TOY_SIDECAR))
    parser.add_argument("--onnx", default=str(DEFAULT_TOY_ONNX))
    parser.add_argument("--official", action="store_true",
                        help="Use the official NoMax denoiser (slow on CPU).")
    parser.add_argument("--out", default=str(REPO_ROOT / "artifacts" / "sand_planner_autosim"))
    parser.add_argument("--steps", type=int, default=40)
    parser.add_argument("--dt", type=float, default=0.1)
    parser.add_argument("--goal-distance", type=float, default=2.0)
    parser.add_argument("--goal-tolerance", type=float, default=0.4)
    parser.add_argument("--min-progress", type=float, default=0.3)
    parser.add_argument("--robot-radius", type=float, default=0.18)
    parser.add_argument("--max-vx", type=float, default=0.5)
    parser.add_argument("--max-wz", type=float, default=1.0)
    parser.add_argument("--max-diffusion-steps", type=int, default=0)
    args = parser.parse_args(argv)
    if args.official:
        args.sidecar = str(DEFAULT_OFFICIAL_SIDECAR)
        args.onnx = str(DEFAULT_OFFICIAL_ONNX)
        if args.max_diffusion_steps == 0:
            args.max_diffusion_steps = 1
        if args.steps > 8:
            args.steps = 8
    return args


if __name__ == "__main__":
    os.environ.setdefault("GLOG_minloglevel", "2")
    sys.exit(run(parse_args()))
