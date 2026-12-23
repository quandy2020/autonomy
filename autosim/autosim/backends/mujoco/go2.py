# Copyright 2026 The Openbot Authors (duyongquan)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.

"""Unitree Go2 floating-base MJCF plant (URDF kinematics + contact dynamics)."""

from __future__ import annotations

import re

# Hip / thigh / calf / foot from unitree_go2.urdf (meters, radians).
_HIP = (
    ("FL", 0.1934, 0.0465, 0.0955),
    ("FR", 0.1934, -0.0465, -0.0955),
    ("RL", -0.1934, 0.0465, 0.0955),
    ("RR", -0.1934, -0.0465, -0.0955),
)
_THIGH = 0.213
_CALF = 0.213
_FOOT_R = 0.022
_HIP_LIMIT = (-1.0472, 1.0472)
_THIGH_LIMIT_F = (-1.5708, 3.4907)
_THIGH_LIMIT_R = (-0.5236, 4.5379)
_CALF_LIMIT = (-2.7227, -0.83776)
# Qinzx03/DreamWaQ_Lab UNITREE_GO2_CFG.init_state.joint_pos
_HOME = {
    "L_hip": 0.1,
    "R_hip": -0.1,
    "F_thigh": 0.8,
    "R_thigh": 1.0,
    "calf": -1.5,
}


def _leg(prefix: str, hx: float, hy: float, ty: float) -> str:
    thigh_lim = _THIGH_LIMIT_F if prefix.startswith("F") else _THIGH_LIMIT_R
    hip_lo, hip_hi = _HIP_LIMIT
    th_lo, th_hi = thigh_lim
    ca_lo, ca_hi = _CALF_LIMIT
    return f"""
      <body name="{prefix}_hip" pos="{hx} {hy} 0">
        <inertial pos="0 0 0" mass="0.767" diaginertia="0.0009 0.0009 0.0009"/>
        <joint name="{prefix}_hip_joint" type="hinge" axis="1 0 0"
               range="{hip_lo} {hip_hi}" damping="0" armature="0.01"/>
        <geom name="{prefix}_hip_col" type="capsule" fromto="0 0 0 0 {ty} 0"
              size="0.04" rgba="0.18 0.18 0.20 1" contype="0" conaffinity="0"/>
        <body name="{prefix}_thigh" pos="0 {ty} 0">
          <inertial pos="0 0 -0.1" mass="1.241" diaginertia="0.005 0.005 0.001"/>
          <joint name="{prefix}_thigh_joint" type="hinge" axis="0 1 0"
                 range="{th_lo} {th_hi}" damping="0" armature="0.01"/>
          <geom name="{prefix}_thigh_col" type="capsule" fromto="0 0 0 0 0 -{_THIGH}"
                size="0.022" rgba="0.72 0.74 0.78 1" contype="0" conaffinity="0"/>
          <body name="{prefix}_calf" pos="0 0 -{_THIGH}">
            <inertial pos="0 0 -0.1" mass="0.283" diaginertia="0.003 0.003 0.0004"/>
            <joint name="{prefix}_calf_joint" type="hinge" axis="0 1 0"
                   range="{ca_lo} {ca_hi}" damping="0" armature="0.01"/>
            <geom name="{prefix}_calf_col" type="capsule" fromto="0 0 0 0 0 -{_CALF}"
                  size="0.016" rgba="0.12 0.12 0.14 1" contype="0" conaffinity="0"/>
            <body name="{prefix}_foot" pos="0 0 -{_CALF}">
              <inertial pos="0 0 0" mass="0.04" diaginertia="2e-5 2e-5 2e-5"/>
              <geom name="{prefix}_foot_col" type="sphere" size="{_FOOT_R}"
                    rgba="0.08 0.08 0.08 1" contype="1" conaffinity="1" condim="3"
                    friction="1.8 0.1 0.01" solref="0.004 1" solimp="0.95 0.99 0.001"/>
            </body>
          </body>
        </body>
      </body>"""


def go2_worldbody(z: float = 0.40) -> str:
    """Floating base named ``base`` (URDF root) plus four legs."""
    legs = "\n".join(_leg(*item) for item in _HIP)
    return f"""
    <body name="base" pos="0 0 {z:.4f}">
      <freejoint name="root"/>
      <inertial pos="0.021 0 -0.005" mass="6.921" diaginertia="0.0245 0.0981 0.107"/>
      <geom name="base_col" type="box" size="0.12 0.045 0.04"
            rgba="0.20 0.55 0.82 1" contype="0" conaffinity="0"/>
      <camera name="onboard" pos="0.32715 0 0.04297" xyaxes="0 -1 0 0 0 1" fovy="73.74"/>
      {legs}
    </body>"""


def go2_actuators() -> str:
    """Position actuators matching URDF effort limits (PD tracking)."""
    lines = ["  <actuator>"]
    for prefix, *_ in _HIP:
        thigh_lim = _THIGH_LIMIT_F if prefix.startswith("F") else _THIGH_LIMIT_R
        specs = (
            (f"{prefix}_hip_joint", _HIP_LIMIT, 23.7, 25.0),
            (f"{prefix}_thigh_joint", thigh_lim, 23.7, 25.0),
            (f"{prefix}_calf_joint", _CALF_LIMIT, 45.43, 25.0),
        )
        for name, (lo, hi), effort, kp in specs:
            lines.append(
                f'    <position name="{name}" joint="{name}" kp="{kp}" kv="0.5" '
                f'forcerange="{-effort} {effort}" ctrlrange="{lo} {hi}"/>'
            )
    lines.append("  </actuator>")
    return "\n".join(lines)


def go2_contact() -> str:
    pairs = []
    for prefix, *_ in _HIP:
        pairs.extend(
            [
                ("base", f"{prefix}_hip"),
                (f"{prefix}_hip", f"{prefix}_thigh"),
                (f"{prefix}_thigh", f"{prefix}_calf"),
                ("base", f"{prefix}_thigh"),
            ]
        )
    lines = ["  <contact>"]
    for a, b in pairs:
        lines.append(f'    <exclude body1="{a}" body2="{b}"/>')
    lines.append("  </contact>")
    return "\n".join(lines)


def go2_home() -> dict[str, float]:
    out: dict[str, float] = {}
    for prefix, *_ in _HIP:
        out[f"{prefix}_hip_joint"] = _HOME["L_hip" if prefix.endswith("L") else "R_hip"]
        thigh_key = "F_thigh" if prefix.startswith("F") else "R_thigh"
        out[f"{prefix}_thigh_joint"] = _HOME[thigh_key]
        out[f"{prefix}_calf_joint"] = _HOME["calf"]
    return out


_ROBOT_MOCAP = re.compile(
    r'[ \t]*<body name="robot" mocap="true"[\s\S]*?</body>\n',
    re.MULTILINE,
)


def install_go2_plant(xml_text: str, *, root_height: float = 0.3848) -> str:
    """Swap the mocap cylinder for a dynamic Go2 and enable tread contacts."""
    lines = []
    for line in xml_text.splitlines():
        if 'name="stair_' in line:
            line = line.replace(' contype="0" conaffinity="0"', "")
        if "_geom" in line and ("dyn_obs_" in line or "dyn_ped_" in line):
            line = line.replace(
                'contype="0" conaffinity="0"',
                'contype="1" conaffinity="1" condim="3" friction="0.9 0.02 0.01"',
            )
        lines.append(line)
    xml_text = "\n".join(lines) + "\n"
    xml_text = _ROBOT_MOCAP.sub(go2_worldbody(z=float(root_height)) + "\n", xml_text, count=1)
    if 'name="root"' not in xml_text:
        marker = "</worldbody>"
        index = xml_text.rfind(marker)
        if index >= 0:
            xml_text = xml_text[:index] + go2_worldbody(z=float(root_height)) + "\n  " + xml_text[index:]
    if "<actuator>" not in xml_text:
        xml_text = xml_text.replace("</mujoco>", go2_actuators() + "\n" + go2_contact() + "\n</mujoco>")
    xml_text = re.sub(
        r'(<option timestep="[0-9.]+" gravity="0 0 -9.81" integrator="implicitfast")(/>)',
        r'\1 cone="elliptic" impratio="10"\2',
        xml_text,
        count=1,
    )
    return xml_text
