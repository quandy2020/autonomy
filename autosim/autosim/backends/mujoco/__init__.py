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

"""MuJoCo WorldBackend (registry name ``mujoco``).

Public surface::

    MujocoWorld — WorldBackend
"""

from __future__ import annotations

from typing import Any, Mapping

from autosim.backends.registry import register


def create(settings: Mapping[str, Any]) -> Any:
    """Build a MujocoWorld from scenario occupancy or ``habitat.path`` MJCF."""
    from autosim.backends.mujoco.world import MujocoWorld

    return MujocoWorld.from_settings(settings)


register("mujoco", create)


def __getattr__(name: str) -> Any:
    if name == "MujocoWorld":
        from autosim.backends.mujoco.world import MujocoWorld

        return MujocoWorld
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


__all__ = ["MujocoWorld", "create"]
