# Copyright 2026 The Openbot Authors (duyongquan)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Planar hip–thigh–calf IK for Unitree Go2 (contact plant q*).

Hip frame: +X forward, +Z up. Thigh axis +Y; +thigh sends the foot aft
(``R_y(θ)·(0,0,-L) = (-L sin θ, 0, -L cos θ)``). Forward walking is therefore
anterior reach at touchdown and stance retraction — not a reverse joint cycle.
"""

from __future__ import annotations

import math
from typing import Mapping, MutableMapping

_L1 = 0.213
_L2 = 0.213
_THIGH_MIN, _THIGH_MAX = -0.52, 3.49
_CALF_MIN, _CALF_MAX = -2.72, -0.84

_LEGS = (
    ("FL", 0.0, 1.0),
    ("FR", math.pi, -1.0),
    ("RL", math.pi, 1.0),
    ("RR", 0.0, -1.0),
)


def go2_leg_ik(x: float, z: float) -> tuple[float, float]:
    """Return ``(thigh, calf)`` for a foot at hip-frame ``(x, z)``."""
    d2 = float(x) * float(x) + float(z) * float(z)
    d = math.sqrt(max(d2, 1e-10))
    reach = _L1 + _L2 - 1e-4
    short = abs(_L1 - _L2) + 1e-4
    d = min(max(d, short), reach)
    scale = d / math.sqrt(d2) if d2 > 1e-12 else 1.0
    x *= scale
    z *= scale
    cos_c = (x * x + z * z - _L1 * _L1 - _L2 * _L2) / (2.0 * _L1 * _L2)
    cos_c = max(-1.0, min(1.0, cos_c))
    calf = -math.acos(cos_c)
    k1 = _L1 + _L2 * math.cos(calf)
    k2 = _L2 * math.sin(calf)
    thigh = math.atan2(-x, -z) - math.atan2(k2, k1)
    thigh = max(_THIGH_MIN, min(_THIGH_MAX, thigh))
    calf = max(_CALF_MIN, min(_CALF_MAX, calf))
    return thigh, calf


def apply_go2_foot_ik(
    targets: MutableMapping[str, float],
    *,
    phase: float,
    linear: float,
    angular: float,
    stand_z: float = -0.30,
    stride_m: float = 0.08,
    lift_m: float = 0.06,
    hip_roll_rad: float = 0.03,
    stand_z_by_leg: Mapping[str, float] | None = None,
) -> None:
    """Overwrite thigh/calf with IK of a forward trot foot curve.

    ``x = stride * sin(φ)``: touchdown (φ=π/2) is anterior, lift-off is aft.
    Swing (cos φ > 0) raises the foot; stance stays at ``stand_z``.
    ``stand_z_by_leg`` sets each foot's stance height (hip frame) from terrain.
    """
    del angular
    direction = 1.0 if float(linear) >= 0.0 else -1.0
    stride = float(stride_m) * direction
    lift = max(0.0, float(lift_m))
    per_leg = dict(stand_z_by_leg or {})
    for prefix, offset, side in _LEGS:
        phi = float(phase) + float(offset)
        x = stride * math.sin(phi)
        height = float(per_leg.get(prefix, stand_z))
        height = max(-0.40, min(-0.12, height))
        z = height + lift * max(0.0, math.cos(phi))
        thigh, calf = go2_leg_ik(x, z)
        targets[f"{prefix}_thigh_joint"] = thigh
        targets[f"{prefix}_calf_joint"] = calf
        hip = f"{prefix}_hip_joint"
        if hip in targets:
            targets[hip] = float(hip_roll_rad) * float(side) * math.sin(phi)


def home_foot() -> tuple[float, float]:
    """Nominal standing foot in the hip frame."""
    return 0.0, -0.29
