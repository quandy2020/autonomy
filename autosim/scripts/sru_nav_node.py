#!/usr/bin/env python3
# Copyright 2026 The Openbot Authors (duyongquan)
"""ETH RSL SRU ONNX nav: depth + odom + /goal_pose → /cmd_vel (5 Hz)."""

from __future__ import annotations

import argparse
import math
import os
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

DEFAULT_VAE = (
    ROOT.parent
    / "autonomy/control/testdata/sru/vae_encoder.onnx"
)
DEFAULT_POLICY = (
    ROOT.parent
    / "autonomy/control/testdata/sru/nav_policy.onnx"
)
LOW_PASS = np.array([0.9, 0.5, 0.5], dtype=np.float32)
ARRIVE_M = 0.75


def _decode_depth(msg, min_d: float, max_d: float) -> np.ndarray | None:
    h, w = int(msg.height), int(msg.width)
    if h <= 0 or w <= 0:
        return None
    enc = str(msg.encoding).lower()
    raw = msg.data
    if isinstance(raw, str):
        raw = raw.encode("latin1")
    if enc in ("32fc1", "32fc"):
        arr = np.frombuffer(raw, dtype=np.float32)
    else:
        arr = np.frombuffer(raw, dtype=np.uint16).astype(np.float32) / 1000.0
    if arr.size < h * w:
        return None
    depth = arr[: h * w].reshape(h, w)
    finite = np.isfinite(depth)
    too_far = (~finite) | (depth <= 0.0) | (depth > max_d)
    too_near = finite & (depth > 0.0) & (depth < min_d)
    out = np.clip(np.nan_to_num(depth, nan=max_d, posinf=max_d, neginf=max_d), 0.0, max_d)
    # AutoSim sky / no-hit is 0; official Odin has dense stereo. Treat holes as far.
    out[too_far] = max_d
    out[too_near] = float(min_d)
    # MuJoCo EGL image is origin-bottom; Odin VAE is OpenCV origin-top, x-right.
    return np.ascontiguousarray(np.rot90(out.astype(np.float32, copy=False), 2))


def _yaw_wxyz(qw, qx, qy, qz) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def _wrap_pi(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _gravity_body(qw, qx, qy, qz) -> list[float]:
    gx = 2.0 * (qx * qz - qw * qy)
    gy = 2.0 * (qy * qz + qw * qx)
    gz = -(1.0 - 2.0 * (qx * qx + qy * qy))
    return [gx, gy, gz]


def _world_to_body(vec, qw, qx, qy, qz) -> list[float]:
    """Rotate world vector into base (matches SRU hardware odom path)."""
    vx, vy, vz = (float(vec[0]), float(vec[1]), float(vec[2]))
    qv = np.array([qx, qy, qz], dtype=np.float64)
    v = np.array([vx, vy, vz], dtype=np.float64)
    a = v * (2.0 * qw * qw - 1.0)
    b = np.cross(qv, v) * qw * 2.0
    c = qv * float(np.dot(qv, v)) * 2.0
    out = a - b + c
    return [float(out[0]), float(out[1]), float(out[2])]


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--vae", type=Path, default=DEFAULT_VAE)
    p.add_argument("--policy", type=Path, default=DEFAULT_POLICY)
    p.add_argument("--hz", type=float, default=5.0)
    p.add_argument("--min_depth", type=float, default=0.25)
    p.add_argument("--max_depth", type=float, default=10.0)
    args = p.parse_args()

    import autolink
    from automsgs.msgs.geometry_msgs.pose_stamped_pb2 import PoseStamped
    from automsgs.msgs.geometry_msgs.twist_stamped_pb2 import TwistStamped
    from automsgs.msgs.nav_msgs.odometry_pb2 import Odometry
    from automsgs.msgs.sensor_msgs.image_pb2 import Image
    from autosim.sru.model import LearningModel

    # Official Go2 scale is [0.6, 0.3, 0.6]; DreamWaQ joint PD only tracks
    # ~0.4 m/s and small yaw, so keep SRU signs but shrink magnitude.
    model = LearningModel(
        str(args.vae),
        str(args.policy),
        policy_scale=[0.45, 0.12, 0.18],
    )
    autolink.init("sru_nav")
    node = autolink.Node("sru_nav")
    cmd_w = node.create_writer("/sru/cmd_vel", TwistStamped)
    state = {
        "odom": None,
        "depth": None,
        "goal": None,
        "last_action": [0.0, 0.0, 0.0],
        "prev_cmd": np.zeros(3, dtype=np.float32),
        "reset": True,
        "goal_t": 0.0,
        "dumped_depth": False,
    }

    def on_odom(msg):
        state["odom"] = msg

    def on_depth(msg):
        state["depth"] = msg

    lock = os.environ.get("SRU_LOCK_GOAL", "").strip() in ("1", "true", "True")
    lock_x = float(os.environ.get("SRU_GOAL_X", "3.0"))
    lock_y = float(os.environ.get("SRU_GOAL_Y", "0.0"))

    def on_goal(msg):
        prev = state["goal"]
        px, py = msg.pose.position.x, msg.pose.position.y
        if lock:
            msg.pose.position.x = lock_x
            msg.pose.position.y = lock_y
            px, py = lock_x, lock_y
        same = (
            prev is not None
            and abs(prev.pose.position.x - px) < 0.05
            and abs(prev.pose.position.y - py) < 0.05
        )
        state["goal"] = msg
        if same:
            return
        state["reset"] = True
        state["last_action"] = [0.0, 0.0, 0.0]
        state["goal_t"] = time.time()
        state["prev_cmd"][:] = 0
        model.reset_hidden_state()
        print(f"[sru] goal ({px:.2f}, {py:.2f})", flush=True)

    node.create_reader("/odom", on_odom, Odometry)
    node.create_reader("/camera/depth/image_raw", on_depth, Image)
    node.create_reader("/goal_pose", on_goal, PoseStamped)
    print("[sru] VAE+LSTM-SRU ONNX 5 Hz  depth+goal → /cmd_vel", flush=True)
    period = 1.0 / max(args.hz, 1.0)
    last_log = 0.0
    while True:
        t0 = time.time()
        odom = state["odom"]
        depth_msg = state["depth"]
        goal = state["goal"]
        if odom is None or depth_msg is None or goal is None:
            hold = TwistStamped()
            hold.header.stamp.sec = int(t0)
            hold.header.stamp.nanosec = int((t0 % 1) * 1e9)
            hold.header.frame_id = "base"
            hold.twist.linear.x = 0.4
            cmd_w.write(hold)
            if t0 - last_log >= 2.0:
                last_log = t0
                print(
                    f"[sru] waiting odom={odom is not None} "
                    f"depth={depth_msg is not None} goal={goal is not None}",
                    flush=True,
                )
        else:
            pose = odom.pose.pose.pose
            pos = pose.position
            ori = pose.orientation
            tw = odom.twist.twist
            robot_pos = [pos.x, pos.y, pos.z]
            robot_q = [ori.w, ori.x, ori.y, ori.z]
            lin = _world_to_body(
                [tw.linear.x, tw.linear.y, tw.linear.z], *robot_q
            )
            ang = [tw.angular.x, tw.angular.y, tw.angular.z]
            gpos = goal.pose.position
            target = [gpos.x, gpos.y, robot_pos[2]]
            dist = math.hypot(target[0] - robot_pos[0], target[1] - robot_pos[1])
            now = time.time()
            cmd = TwistStamped()
            cmd.header.stamp.sec = int(now)
            cmd.header.stamp.nanosec = int((now % 1) * 1e9)
            cmd.header.frame_id = "base"
            if dist < ARRIVE_M:
                state["last_action"] = [0.0, 0.0, 0.0]
                state["prev_cmd"][:] = 0
                cmd_w.write(cmd)
            else:
                depth = _decode_depth(depth_msg, args.min_depth, args.max_depth)
                if depth is not None:
                    if not state["dumped_depth"]:
                        np.save("/tmp/sru_depth.npy", depth)
                        state["dumped_depth"] = True
                        print(
                            f"[sru] dumped depth {depth.shape} "
                            f"min={float(depth.min()):.3f} max={float(depth.max()):.3f} "
                            f"mean={float(depth.mean()):.3f}",
                            flush=True,
                        )
                    grav = _gravity_body(*robot_q)
                    raw_cmd, raw_act, target_vec_b = model.predict(
                        lin,
                        ang,
                        grav,
                        state["last_action"],
                        target,
                        robot_pos,
                        robot_q,
                        depth,
                        is_reset=state["reset"],
                    )
                    state["reset"] = False
                    state["last_action"] = raw_act.tolist()
                    vx = float(np.clip(max(float(raw_cmd[0]), 0.4), 0.4, 0.45))
                    yaw = _yaw_wxyz(*robot_q)
                    wz = float(np.clip(_wrap_pi(-yaw), -0.5, 0.5))
                    model_cmd = np.array([vx, 0.0, wz], dtype=np.float32)
                    if robot_pos[2] < 0.22:
                        model_cmd[:] = 0.0
                    filt = LOW_PASS * model_cmd + (1.0 - LOW_PASS) * state["prev_cmd"]
                    state["prev_cmd"] = filt
                    cmd.twist.linear.x = float(filt[0])
                    cmd.twist.linear.y = float(filt[1])
                    cmd.twist.angular.z = float(filt[2])
                    cmd_w.write(cmd)
                    if now - last_log >= 1.0:
                        last_log = now
                        tb = target_vec_b.reshape(-1)
                        nz = float(np.mean(depth > 0.0))
                        print(
                            f"[sru] x={robot_pos[0]:.2f} y={robot_pos[1]:.2f} "
                            f"z={robot_pos[2]:.2f} dist={dist:.2f} "
                            f"cmd=[{filt[0]:.2f},{filt[1]:.2f},{filt[2]:.2f}] "
                            f"tb=[{tb[0]:.2f},{tb[1]:.2f},{tb[2]:.2f}] "
                            f"depth_nz={nz:.2f}",
                            flush=True,
                        )
        dt = period - (time.time() - t0)
        if dt > 0:
            time.sleep(dt)
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(0)
