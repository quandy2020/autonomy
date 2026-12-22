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

"""WorldBackend contract + engine implementations.

Root modules (no engine deps)::

    protocol.py · registry.py · capabilities.py

Engine packages (must not import each other)::

    habitat/ · fake/ · isaac/ · mujoco/ · gzsim/
"""

from autosim.backends.capabilities import capability
from autosim.backends.protocol import WorldBackend, optional_call
from autosim.backends.registry import BACKENDS, create_backend

__all__ = [
    "BACKENDS",
    "WorldBackend",
    "capability",
    "create_backend",
    "optional_call",
]
