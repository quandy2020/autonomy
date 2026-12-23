#!/usr/bin/env python3
# Copyright 2026 The Openbot Authors (duyongquan)
"""PPO + CENet on AutoSim Go2 stairs, matching Qinzx03/DreamWaQ_Lab deploy I/O.

Trains current_obs[45] + history_obs[225] → actions[12], then writes IR-8 ONNX
for C++ PolicyController (same names as Lab dreamwaq_exporter.py).
"""

from __future__ import annotations

import argparse
import math
import os
import sys
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
os.environ.setdefault("MUJOCO_GL", "egl")

JOINTS = [
    "FL_hip_joint",
    "FL_thigh_joint",
    "FL_calf_joint",
    "FR_hip_joint",
    "FR_thigh_joint",
    "FR_calf_joint",
    "RL_hip_joint",
    "RL_thigh_joint",
    "RL_calf_joint",
    "RR_hip_joint",
    "RR_thigh_joint",
    "RR_calf_joint",
]
Q0 = np.array(
    [0.1, 0.8, -1.5, -0.1, 0.8, -1.5, 0.1, 1.0, -1.5, -0.1, 1.0, -1.5],
    dtype=np.float32,
)
SCALE = 0.25
ANG_S = 0.2
VEL_S = 0.05
H = 5
N_OBS = 45
N_HIST = H * N_OBS
N_ACT = 12
N_SCAN = 21
N_PRIV = 3 + N_SCAN


def _elu_mlp(sizes: list[int]) -> nn.Sequential:
    layers: list[nn.Module] = []
    for i in range(len(sizes) - 2):
        layers += [nn.Linear(sizes[i], sizes[i + 1]), nn.ELU()]
    layers.append(nn.Linear(sizes[-2], sizes[-1]))
    return nn.Sequential(*layers)


class DreamWaQLabPolicy(nn.Module):
    """CENet(history) + actor, Lab deploy graph."""

    def __init__(self) -> None:
        super().__init__()
        self.encoder = _elu_mlp([N_HIST, 128, 64])
        self.vel_mu = nn.Linear(64, 3)
        self.lat_mu = nn.Linear(64, 16)
        self.actor = _elu_mlp([64, 512, 256, 128, N_ACT])
        self.log_std = nn.Parameter(torch.full((N_ACT,), -1.2))
        self.critic = _elu_mlp([N_OBS + N_PRIV, 512, 256, 128, 1])
        nn.init.orthogonal_(self.actor[-1].weight, gain=0.01)
        nn.init.zeros_(self.actor[-1].bias)

    def act_det(self, current: torch.Tensor, history: torch.Tensor) -> torch.Tensor:
        feat = self.encoder(history)
        vel = self.vel_mu(feat)
        lat = self.lat_mu(feat)
        return self.actor(torch.cat((vel, lat, current), dim=-1)).clamp(-2.0, 2.0)

    def act_stoch(self, current: torch.Tensor, history: torch.Tensor):
        mean = self.act_det(current, history).clamp(-2.0, 2.0)
        std = self.log_std.clamp(-5.0, -0.7).exp().expand_as(mean)
        dist = torch.distributions.Normal(mean, std)
        action = dist.sample().clamp(-4.0, 4.0)
        logp = dist.log_prob(action).sum(-1)
        return action, logp, mean

    def value(self, current: torch.Tensor, priv: torch.Tensor) -> torch.Tensor:
        return self.critic(torch.cat((current, priv), dim=-1)).squeeze(-1)


def export_onnx(policy: DreamWaQLabPolicy, path: Path) -> None:
    """Write Lab I/O ONNX via the IR-8 exporter, stuffing trained weights."""

    from onnx import numpy_helper

    sys.path.insert(
        0,
        str(
            ROOT.parents[0]
            / "autonomy/control/controller/policy_controller/tools"
        ),
    )
    from export_dreamwaq_stub import _graph

    was_training = policy.training
    device = next(policy.parameters()).device
    policy.eval()
    cpu_policy = DreamWaQLabPolicy()
    cpu_policy.load_state_dict(policy.state_dict())
    cpu_policy.cpu()
    raw = _graph()
    import onnx

    model = onnx.load_from_string(raw)
    named = {init.name: init for init in model.graph.initializer}

    def _set(name: str, array: np.ndarray) -> None:
        named[name].CopyFrom(numpy_helper.from_array(np.asarray(array, np.float32), name=name))

    sd = cpu_policy.state_dict()
    _set("e1_W", sd["encoder.0.weight"].numpy())
    _set("e1_b", sd["encoder.0.bias"].numpy())
    _set("e2_W", sd["encoder.2.weight"].numpy())
    _set("e2_b", sd["encoder.2.bias"].numpy())
    _set("vmu_W", sd["vel_mu.weight"].numpy())
    _set("vmu_b", sd["vel_mu.bias"].numpy())
    _set("zmu_W", sd["lat_mu.weight"].numpy())
    _set("zmu_b", sd["lat_mu.bias"].numpy())
    # actor: Linear,ELU,Linear,ELU,Linear,ELU,Linear
    _set("a0_W", sd["actor.0.weight"].numpy())
    _set("a0_b", sd["actor.0.bias"].numpy())
    _set("a1_W", sd["actor.2.weight"].numpy())
    _set("a1_b", sd["actor.2.bias"].numpy())
    _set("a2_W", sd["actor.4.weight"].numpy())
    _set("a2_b", sd["actor.4.bias"].numpy())
    _set("pi_W", sd["actor.6.weight"].numpy())
    _set("pi_b", sd["actor.6.bias"].numpy())
    path.parent.mkdir(parents=True, exist_ok=True)
    onnx.save(model, str(path))
    policy.to(device)
    if was_training:
        policy.train()
    print(f"wrote {path} ir={model.ir_version}")


def load_from_onnx(policy: DreamWaQLabPolicy, path: Path) -> None:
    """Copy CENet/actor weights from an IR-8 Lab graph into ``policy``."""
    import onnx
    from onnx import numpy_helper

    model = onnx.load(str(path))
    named = {init.name: numpy_helper.to_array(init) for init in model.graph.initializer}
    mapping = {
        "encoder.0.weight": "e1_W",
        "encoder.0.bias": "e1_b",
        "encoder.2.weight": "e2_W",
        "encoder.2.bias": "e2_b",
        "vel_mu.weight": "vmu_W",
        "vel_mu.bias": "vmu_b",
        "lat_mu.weight": "zmu_W",
        "lat_mu.bias": "zmu_b",
        "actor.0.weight": "a0_W",
        "actor.0.bias": "a0_b",
        "actor.2.weight": "a1_W",
        "actor.2.bias": "a1_b",
        "actor.4.weight": "a2_W",
        "actor.4.bias": "a2_b",
        "actor.6.weight": "pi_W",
        "actor.6.bias": "pi_b",
    }
    sd = policy.state_dict()
    for key, onnx_name in mapping.items():
        sd[key] = torch.from_numpy(np.array(named[onnx_name], dtype=np.float32, copy=True))
    policy.load_state_dict(sd)


def _gravity_body(qw, qx, qy, qz) -> tuple[float, float, float]:
    gx = 2.0 * (qx * qz - qw * qy)
    gy = 2.0 * (qy * qz + qw * qx)
    gz = -(1.0 - 2.0 * (qx * qx + qy * qy))
    return gx, gy, gz


def _body_lin_vel(world) -> np.ndarray:
    vx, vy, vz = (float(world.data.qvel[i]) for i in range(3))
    yaw = float(world.yaw)
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([c * vx + s * vy, -s * vx + c * vy, vz], dtype=np.float32)


def _ang_body(world) -> np.ndarray:
    return np.array([float(world.data.qvel[i]) for i in range(3, 6)], dtype=np.float32)


def _foot_contacts(world) -> int:
    ids = getattr(world, "_foot_geom_ids", None)
    if ids is None:
        ids = []
        for prefix in ("FL", "FR", "RL", "RR"):
            try:
                ids.append(int(world.model.geom(f"{prefix}_foot_col").id))
            except Exception:
                continue
        world._foot_geom_ids = tuple(ids)
        ids = world._foot_geom_ids
    hit = set()
    ncon = int(world.data.ncon)
    for i in range(ncon):
        c = world.data.contact[i]
        if int(c.geom1) in ids:
            hit.add(int(c.geom1))
        if int(c.geom2) in ids:
            hit.add(int(c.geom2))
    return len(hit)


def _height_scan(world) -> np.ndarray:
    """Privileged terrain samples ahead of the base (critic only, Lab-style)."""
    yaw = float(world.yaw)
    c, s = math.cos(yaw), math.sin(yaw)
    z = float(world.z)
    vals = []
    for i in range(7):
        ahead = 0.12 + 0.12 * i
        for lat in (-0.12, 0.0, 0.12):
            x = float(world.x) + c * ahead - s * lat
            y = float(world.y) + s * ahead + c * lat
            th = float(world.terrain_height(x, y))
            vals.append(float(np.clip(th - (z - 0.32), -1.0, 1.0)))
    return np.asarray(vals, dtype=np.float32)


def _priv(env: "Go2StairsEnv") -> np.ndarray:
    return np.concatenate([_body_lin_vel(env.world), _height_scan(env.world)])


class Go2StairsEnv:
    def __init__(self, cmd_x: float = 0.6) -> None:
        from autosim.backends.mujoco.world import MujocoWorld
        from autosim.runtime import Config

        settings = Config.load(ROOT / "config" / "dreamwaq_mujoco.yaml")
        self.world = MujocoWorld.from_settings(settings.data)
        self.world._policy_pd = True
        self.cmd_x0 = float(cmd_x)
        self.spawn = (-5.4, -4.2)
        self.cmd = np.array([cmd_x, 0.0, 0.0], dtype=np.float32)
        self.last_action = np.zeros(N_ACT, dtype=np.float32)
        self.hist = np.zeros(N_HIST, dtype=np.float32)
        self.steps = 0
        self.rise = 1.0
        self._x_prev = 0.0
        self.dt = float(self.world.steps_per_tick) * float(self.world.timestep)

    def set_rise(self, scale: float) -> None:
        """Scale stair/landing tops toward GB 0.16 m (scale=1). Floor halls stay."""
        w = self.world
        if not hasattr(w, "_stair_geom_orig"):
            orig = []
            box = int(w.mujoco.mjtGeom.mjGEOM_BOX)
            for index in range(int(w.model.ngeom)):
                if int(w.model.geom_type[index]) != box:
                    continue
                name = w.mujoco.mj_id2name(
                    w.model, w.mujoco.mjtObj.mjOBJ_GEOM, index
                )
                if not name or not str(name).startswith("stair_"):
                    continue
                orig.append(
                    (
                        index,
                        np.array(w.model.geom_pos[index], dtype=np.float64),
                        np.array(w.model.geom_size[index], dtype=np.float64),
                    )
                )
            w._stair_geom_orig = orig
        self.rise = float(np.clip(scale, 0.12, 1.0))
        for index, pos, size in w._stair_geom_orig:
            top = float(pos[2] + size[2])
            if top <= 0.07:
                continue
            new_top = 0.06 + self.rise * (top - 0.06)
            sz = min(float(size[2]), max(0.02, 0.5 * new_top))
            w.model.geom_pos[index, 2] = new_top - sz
            w.model.geom_size[index, 2] = sz
        w._index_terrain()
        w.mujoco.mj_forward(w.model, w.data)

    def close(self) -> None:
        self.world.close()

    def _heading_cmd(self) -> None:
        yaw = float(self.world.yaw)
        err = math.atan2(math.sin(-yaw), math.cos(-yaw))
        self.cmd[2] = float(np.clip(err, -0.5, 0.5))

    def reset(self, x: float | None = None) -> tuple[np.ndarray, np.ndarray]:
        if x is None:
            if np.random.rand() < 0.55:
                x = float(np.random.uniform(-2.45, -1.50))
            else:
                x = float(np.random.uniform(self.spawn[0], self.spawn[1]))
        self.cmd[0] = float(np.clip(self.cmd_x0 + np.random.uniform(-0.15, 0.25), 0.25, 0.9))
        y0 = float(np.random.uniform(-0.20, 0.20))
        yaw0 = float(np.random.uniform(-0.12, 0.12))
        self.world.reset(float(x), y0, yaw0)
        self.world._policy_pd = True
        home = {n: float(Q0[i]) for i, n in enumerate(JOINTS)}
        self.world.set_joint_positions(home)
        for _ in range(40):
            self.world.step()
        self.world.data.qvel[0:6] = 0.0
        self.world.mujoco.mj_forward(self.world.model, self.world.data)
        self.world._read_free_pose()
        self.last_action[:] = 0
        self.hist[:] = 0
        self.steps = 0
        self._heading_cmd()
        cur = self._obs()
        self.hist[-N_OBS:] = cur
        self._x_prev = float(self.world.x)
        return cur, self.hist.copy()

    def _obs(self) -> np.ndarray:
        w = self.world
        adr = w._free_qpos
        qw, qx, qy, qz = (float(w.data.qpos[adr + i]) for i in range(3, 7))
        gx, gy, gz = _gravity_body(qw, qx, qy, qz)
        ang = _ang_body(w) * ANG_S
        q = np.array([w.joint_states().get(n, 0.0) for n in JOINTS], np.float32)
        dq = np.array([w.joint_velocities().get(n, 0.0) for n in JOINTS], np.float32)
        return np.concatenate(
            [ang, [gx, gy, gz], self.cmd, (q - Q0), dq * VEL_S, self.last_action]
        ).astype(np.float32)

    def step(self, action: np.ndarray) -> tuple[np.ndarray, np.ndarray, float, bool]:
        action = np.clip(action, -4.0, 4.0).astype(np.float32)
        qstar = Q0 + SCALE * action
        targets = {n: float(qstar[i]) for i, n in enumerate(JOINTS)}
        self.world.set_joint_positions(targets)
        self.world.step()
        self.last_action = action
        self._heading_cmd()
        cur = self._obs()
        self.hist = np.concatenate([self.hist[N_OBS:], cur])
        v = _body_lin_vel(self.world)
        wz = float(self.world.data.qvel[5])
        adr = self.world._free_qpos
        qw, qx, qy, qz = (float(self.world.data.qpos[adr + i]) for i in range(3, 7))
        gx, gy, gz = _gravity_body(qw, qx, qy, qz)
        th = float(
            self.world.terrain_height(self.world.x, self.world.y)
        )
        height = float(self.world.z) - th
        feet = _foot_contacts(self.world)
        self.steps += 1
        upright = 1.0 if height >= 0.26 and abs(gx) < 0.45 and abs(gy) < 0.45 else 0.0
        dxp = float(self.world.x) - self._x_prev
        self._x_prev = float(self.world.x)
        yaw = float(self.world.yaw)
        ylat = float(self.world.y)
        rew = (
            5.0 * float(np.clip(v[0], 0.0, 0.8)) * upright
            + 40.0 * dxp * upright
            + 3.0 * max(0.0, min(th, 1.6) - 0.07) * upright
            + 5.0 * max(0.0, min(th, 1.6) - 0.20) * upright
            + 1.5 * (1.0 if th >= 0.28 and upright else 0.0)
            + 0.45 * float(feet)
            + 2.0 * math.cos(yaw) * upright
            + 4.0 * (1.0 if th >= 0.10 and feet >= 2 and upright else 0.0)
            + 0.2 * math.exp(-(wz**2) / 0.08)
            - 4.0 * float(v[1] ** 2)
            - 3.5 * float(wz**2)
            - 2.5 * (ylat * ylat)
            - 2.0 * float(v[2] ** 2)
            - 5.0 * max(0.0, -float(v[2])) * upright
            - 2.0 * float(gx * gx + gy * gy)
            - 12.0 * float(max(0.26 - height, 0.0) ** 2)
            - 0.008 * float(np.sum(action**2))
        )
        fallen = height < 0.16 or abs(gx) > 0.7 or abs(gy) > 0.7
        timeout = self.steps >= 800
        if fallen:
            rew -= 8.0
        return cur, self.hist.copy(), float(rew), bool(fallen or timeout)


def ppo_update(policy, opt, batch, clip=0.2):
    cur, hist, act, old_logp, ret, adv, lin = batch
    mean = policy.act_det(cur, hist).clamp(-4.0, 4.0)
    std = policy.log_std.clamp(-5.0, 0.0).exp().expand_as(mean)
    dist = torch.distributions.Normal(mean, std)
    logp = dist.log_prob(act).sum(-1)
    ratio = (logp - old_logp).exp()
    surr = torch.min(ratio * adv, torch.clamp(ratio, 1 - clip, 1 + clip) * adv)
    value = policy.value(cur, lin)
    loss = (
        -surr.mean()
        + 0.5 * F.smooth_l1_loss(value, ret)
        - 0.008 * dist.entropy().sum(-1).mean()
    )
    feat = policy.encoder(hist)
    vel_hat = policy.vel_mu(feat)
    loss = loss + 0.05 * F.mse_loss(vel_hat, lin[..., :3])
    pos = (adv > 0).float().unsqueeze(-1)
    loss = loss + 0.25 * (pos * (mean - act.detach()).pow(2)).mean()
    opt.zero_grad()
    loss.backward()
    nn.utils.clip_grad_norm_(policy.parameters(), 1.0)
    opt.step()
    return float(loss.detach())


def _det_eval(
    policy: DreamWaQLabPolicy,
    device: torch.device,
    cmd_x: float,
    steps: int = 120,
    tag: str = "det",
    spawn: float = -4.8,
) -> tuple[float, float, float, float]:
    eval_env = Go2StairsEnv(cmd_x=cmd_x)
    dx = 0.0
    th = 0.0
    y_end = 0.0
    height = 0.0
    try:
        eval_env.set_rise(1.0)
        cur, hist = eval_env.reset(x=float(spawn))
        x0 = float(eval_env.world.x)
        z0 = float(eval_env.world.z)
        nmin = int(eval_env.world.data.ncon)
        for _ in range(steps):
            with torch.no_grad():
                a = policy.act_det(
                    torch.tensor(cur, dtype=torch.float32, device=device).unsqueeze(0),
                    torch.tensor(hist, dtype=torch.float32, device=device).unsqueeze(0),
                )
            cur, hist, _, done = eval_env.step(a.squeeze(0).cpu().numpy())
            nmin = min(nmin, int(eval_env.world.data.ncon))
            if done:
                break
        dx = float(eval_env.world.x - x0)
        y_end = float(eval_env.world.y)
        th = float(eval_env.world.terrain_height(eval_env.world.x, eval_env.world.y))
        height = float(eval_env.world.z) - th
        print(
            f"{tag} x {x0:.2f}->{eval_env.world.x:.2f} "
            f"y={eval_env.world.y:.2f} yaw={eval_env.world.yaw:.2f} "
            f"z {z0:.2f}->{eval_env.world.z:.2f} th={th:.3f} h={height:.2f} "
            f"ncon_min={nmin} dx={dx:.2f}",
            flush=True,
        )
    finally:
        eval_env.close()
    return dx, th, height, y_end


def train(args: argparse.Namespace) -> Path:
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    policy = DreamWaQLabPolicy().to(device)
    if args.init:
        init_path = Path(args.init)
        if init_path.suffix == ".pt":
            raw = torch.load(init_path, map_location=device)
            cur_sd = policy.state_dict()
            filtered = {
                k: v
                for k, v in raw.items()
                if k in cur_sd and tuple(cur_sd[k].shape) == tuple(v.shape)
            }
            missing, unexpected = policy.load_state_dict(filtered, strict=False)
            print(
                f"loaded {args.init} tensors={len(filtered)} "
                f"skip={len(missing)} extra={len(unexpected)}",
                flush=True,
            )
        else:
            load_from_onnx(policy, init_path)
            print(f"loaded onnx {args.init}", flush=True)
    opt = torch.optim.Adam(policy.parameters(), lr=3e-4)
    envs = [Go2StairsEnv(cmd_x=args.cmd_x) for _ in range(args.num_envs)]
    for env in envs:
        env.spawn = (float(args.spawn_min), float(args.spawn_max))
        env.set_rise(float(args.rise_start))
    obs = [e.reset() for e in envs]
    out = Path(args.output)
    last_rise = float(args.rise_start)
    from concurrent.futures import ThreadPoolExecutor

    pool = ThreadPoolExecutor(max_workers=max(1, args.num_envs))
    print(f"rise={last_rise:.2f}", flush=True)
    dx0, th0, h0, y0 = _det_eval(
        policy,
        device,
        args.cmd_x,
        steps=200,
        tag="init",
        spawn=float(args.eval_spawn),
    )
    climbed0 = h0 >= 0.26 and th0 >= 0.12
    best_score = (20.0 * th0 + max(dx0, 0.0)) if climbed0 else max(dx0, 0.0)
    print(f"init score={best_score:.2f}", flush=True)
    try:
        for it in range(args.iterations):
            rise = float(
                np.clip(
                    args.rise_start
                    + (args.rise_end - args.rise_start)
                    * it
                    / max(args.iterations * 0.7, 1.0),
                    min(args.rise_start, args.rise_end),
                    max(args.rise_start, args.rise_end),
                )
            )
            if abs(rise - last_rise) >= 0.05:
                last_rise = rise
                for env in envs:
                    env.set_rise(rise)
                obs = [e.reset() for e in envs]
                print(f"rise={rise:.2f}", flush=True)
            buf_c, buf_h, buf_a, buf_lp, buf_r, buf_v, buf_lin, buf_d = (
                [] for _ in range(8)
            )
            for _ in range(args.steps):
                cur = torch.tensor(
                    np.stack([o[0] for o in obs]), dtype=torch.float32, device=device
                )
                hist = torch.tensor(
                    np.stack([o[1] for o in obs]), dtype=torch.float32, device=device
                )
                with torch.no_grad():
                    act, logp, _ = policy.act_stoch(cur, hist)
                    lin = torch.tensor(
                        np.stack([_priv(e) for e in envs]),
                        dtype=torch.float32,
                        device=device,
                    )
                    val = policy.value(cur, lin)
                act_np = act.cpu().numpy()

                def _step_one(i: int):
                    ncur, nhist, rew, done = envs[i].step(act_np[i])
                    if done:
                        ncur, nhist = envs[i].reset()
                    return ncur, nhist, rew, done

                stepped = list(pool.map(_step_one, range(args.num_envs)))
                next_obs = [(s[0], s[1]) for s in stepped]
                rewards = [s[2] for s in stepped]
                dones = [s[3] for s in stepped]
                buf_c.append(cur)
                buf_h.append(hist)
                buf_a.append(act)
                buf_lp.append(logp)
                buf_r.append(
                    torch.tensor(rewards, dtype=torch.float32, device=device)
                )
                buf_v.append(val)
                buf_lin.append(lin)
                buf_d.append(
                    torch.tensor(dones, dtype=torch.float32, device=device)
                )
                obs = next_obs
            with torch.no_grad():
                cur = torch.tensor(
                    np.stack([o[0] for o in obs]), dtype=torch.float32, device=device
                )
                lin = torch.tensor(
                    np.stack([_priv(e) for e in envs]),
                    dtype=torch.float32,
                    device=device,
                )
                last_v = policy.value(cur, lin)
            adv = []
            gae = torch.zeros(args.num_envs, device=device)
            next_v = last_v
            for t in reversed(range(args.steps)):
                mask = 1.0 - buf_d[t]
                delta = buf_r[t] + 0.99 * next_v * mask - buf_v[t]
                gae = delta + 0.99 * 0.95 * mask * gae
                adv.append(gae)
                next_v = buf_v[t]
            adv = torch.stack(list(reversed(adv)))
            ret = adv + torch.stack(buf_v)
            adv = (adv - adv.mean()) / (adv.std() + 1e-8)
            batch = (
                torch.cat(buf_c),
                torch.cat(buf_h),
                torch.cat(buf_a),
                torch.cat(buf_lp).detach(),
                ret.reshape(-1).detach(),
                adv.reshape(-1).detach(),
                torch.cat(buf_lin),
            )
            n = batch[0].shape[0]
            loss = 0.0
            idx = torch.randperm(n, device=device)
            for _ in range(2):
                for start in range(0, n, 256):
                    sl = idx[start : start + 256]
                    mini = tuple(t[sl] for t in batch)
                    loss = ppo_update(policy, opt, mini)
            mean_r = float(torch.stack(buf_r).mean())
            xs = [e.world.x for e in envs]
            vxs = [_body_lin_vel(e.world)[0] for e in envs]
            hs = [
                float(e.world.z) - e.world.terrain_height(e.world.x, e.world.y)
                for e in envs
            ]
            ths = [e.world.terrain_height(e.world.x, e.world.y) for e in envs]
            print(
                f"iter {it:04d} reward={mean_r:.3f} loss={loss:.3f} "
                f"x={np.mean(xs):.2f} maxx={np.max(xs):.2f} "
                f"vx={np.mean(vxs):.3f} h={np.mean(hs):.3f} "
                f"th={np.mean(ths):.3f} maxth={np.max(ths):.3f}",
                flush=True,
            )
            if (it + 1) % args.save_every == 0:
                dx, th, height, y_end = _det_eval(
                    policy,
                    device,
                    args.cmd_x,
                    steps=450,
                    spawn=float(args.eval_spawn),
                )
                climbed = height >= 0.26 and th >= 0.12
                y_ok = abs(y_end) < 1.2
                score = (20.0 * th + max(dx, 0.0)) if climbed else max(dx, 0.0)
                if y_ok and score > best_score and (climbed or dx > 1.0):
                    best_score = score
                    export_onnx(policy, out)
                    torch.save(policy.state_dict(), out.with_suffix(".pt"))
                    print(
                        f"best score={best_score:.2f} th={th:.3f} h={height:.2f} "
                        f"dx={dx:.2f} saved {out}",
                        flush=True,
                    )
        dx, th, height, y_end = _det_eval(
            policy,
            device,
            args.cmd_x,
            steps=250,
            tag="eval",
            spawn=float(args.eval_spawn),
        )
        climbed = height >= 0.26 and th >= 0.12
        score = (20.0 * th + max(dx, 0.0)) if climbed else max(dx, 0.0)
        if score > best_score and (climbed or dx > 1.0):
            export_onnx(policy, out)
            torch.save(policy.state_dict(), out.with_suffix(".pt"))
    finally:
        pool.shutdown(wait=False)
        for env in envs:
            env.close()
    return out


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument(
        "-o",
        "--output",
        type=Path,
        default=ROOT.parents[0]
        / "autonomy/control/testdata/dreamwaq/dreamwaq_lab.onnx",
    )
    p.add_argument("--num_envs", type=int, default=8)
    p.add_argument("--steps", type=int, default=128)
    p.add_argument("--iterations", type=int, default=3000)
    p.add_argument("--save_every", type=int, default=10)
    p.add_argument("--cmd_x", type=float, default=0.4)
    p.add_argument("--init", type=Path, default=None)
    p.add_argument("--spawn_min", type=float, default=-5.4)
    p.add_argument("--spawn_max", type=float, default=-4.2)
    p.add_argument("--eval_spawn", type=float, default=-4.8)
    p.add_argument("--rise_start", type=float, default=1.0)
    p.add_argument("--rise_end", type=float, default=1.0)
    args = p.parse_args()
    train(args)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
