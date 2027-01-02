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

"""Gazebo Sim CLI / native transport abstraction (``gz sim`` and ``ign gazebo``)."""

from __future__ import annotations

import importlib
import math
import os
import shutil
import subprocess
import threading
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Optional


@dataclass(frozen=True)
class GzFlavor:
    """CLI binary and protobuf/plugin naming for a Gazebo Sim distribution."""

    binary: str
    name: str  # "gz" (Garden/Harmonic/Ionic/Jetty) or "ign" (Fortress/Edifice)
    sim_verb: str  # "sim" or "gazebo"
    msg_ns: str  # "gz.msgs" or "ignition.msgs"
    plugin_prefix: str  # "gz-sim" or "ignition-gazebo"


def detect_flavor(preferred: str = "auto") -> GzFlavor:
    """Locate ``gz`` or ``ign`` on PATH and return its :class:`GzFlavor`.

    Args:
        preferred: ``"auto"`` (prefer ``gz``, fall back to ``ign``),
            ``"gz"``, or ``"ign"``.
    """
    pref = str(preferred or "auto").strip().lower()
    if pref == "gz":
        order = ("gz",)
    elif pref == "ign":
        order = ("ign",)
    else:
        order = ("gz", "ign")
    for candidate in order:
        path = shutil.which(candidate)
        if path:
            if candidate == "gz":
                return GzFlavor(
                    binary=path,
                    name="gz",
                    sim_verb="sim",
                    msg_ns="gz.msgs",
                    plugin_prefix="gz-sim",
                )
            return GzFlavor(
                binary=path,
                name="ign",
                sim_verb="gazebo",
                msg_ns="ignition.msgs",
                plugin_prefix="ignition-gazebo",
            )
    raise ImportError(
        "gzsim backend requires Gazebo Sim (`gz sim` Harmonic/Garden/Ionic "
        "or `ign gazebo` Fortress). Install gz-sim or ignition-fortress "
        "and ensure `gz` or `ign` is on PATH."
    )


def _load_native_modules(flavor_name: str) -> tuple[Any, Any] | None:
    """Attempt to import native Python transport + msgs bindings."""
    if flavor_name == "gz":
        transport_candidates = (
            "gz.transport14",
            "gz.transport13",
            "gz.transport12",
            "gz.transport",
        )
        msgs_candidates = (
            "gz.msgs11",
            "gz.msgs10",
            "gz.msgs9",
            "gz.msgs",
        )
    else:
        transport_candidates = (
            "ignition.transport11",
            "ignition.transport",
        )
        msgs_candidates = (
            "ignition.msgs8",
            "ignition.msgs",
        )
    tmod = None
    for mod_name in transport_candidates:
        try:
            tmod = importlib.import_module(mod_name)
            break
        except ImportError:
            continue
    if tmod is None or not hasattr(tmod, "Node"):
        return None

    mmod = None
    for mod_name in msgs_candidates:
        try:
            mmod = importlib.import_module(mod_name)
            break
        except ImportError:
            continue
    if mmod is None:
        return None
    return tmod, mmod


class GzTransport:
    """Service/topic client for Gazebo Sim.

    Uses native Python ``gz.transport`` / ``ignition.transport`` bindings when
    available for sub-millisecond RPCs and live sensor subscriptions, and falls
    back cleanly to ``gz service`` / ``ign service`` subprocess calls.
    """

    def __init__(
        self,
        flavor: GzFlavor,
        partition: str,
        *,
        use_native: bool = True,
    ) -> None:
        self.flavor = flavor
        self.partition = str(partition)
        self._node: Any = None
        self._msgs: Any = None
        self._native = False
        self._lock = threading.Lock()
        self._subscriptions: list[str] = []
        self._publishers: dict[str, Any] = {}

        if use_native:
            loaded = _load_native_modules(flavor.name)
            if loaded is not None:
                tmod, mmod = loaded
                prev_gz = os.environ.get("GZ_PARTITION")
                prev_ign = os.environ.get("IGN_PARTITION")
                try:
                    os.environ["GZ_PARTITION"] = self.partition
                    os.environ["IGN_PARTITION"] = self.partition
                    self._node = tmod.Node()
                    self._msgs = mmod
                    self._native = True
                except Exception:
                    self._node = None
                    self._msgs = None
                    self._native = False
                finally:
                    if prev_gz is None:
                        os.environ.pop("GZ_PARTITION", None)
                    else:
                        os.environ["GZ_PARTITION"] = prev_gz
                    if prev_ign is None:
                        os.environ.pop("IGN_PARTITION", None)
                    else:
                        os.environ["IGN_PARTITION"] = prev_ign

    @property
    def is_native(self) -> bool:
        return self._native

    def env(self) -> dict[str, str]:
        env = os.environ.copy()
        env["IGN_PARTITION"] = self.partition
        env["GZ_PARTITION"] = self.partition
        return env

    def run_cli(self, args: list[str], timeout: float = 8.0) -> str:
        try:
            out = subprocess.run(
                [self.flavor.binary, *args],
                check=False,
                capture_output=True,
                text=True,
                timeout=timeout,
                env=self.env(),
            )
        except (subprocess.TimeoutExpired, OSError):
            return ""
        return (out.stdout or "") + (out.stderr or "")

    def service_list(self, timeout: float = 8.0) -> list[str]:
        if self._native and self._node is not None:
            try:
                services = self._node.service_list()
                if services:
                    return [str(s) for s in services]
            except Exception:
                pass
        output = self.run_cli(["service", "-l"], timeout=timeout)
        return [line.strip() for line in output.splitlines() if line.strip()]

    def _msg_cls(self, module_suffix: str, class_name: str) -> Any:
        if self._msgs is None:
            return None
        cls = getattr(self._msgs, class_name, None)
        if cls is not None:
            return cls
        base = self._msgs.__name__
        try:
            sub = importlib.import_module(f"{base}.{module_suffix}")
            return getattr(sub, class_name, None)
        except ImportError:
            return None

    def set_pose(
        self,
        world_name: str,
        entity_name: str,
        x: float,
        y: float,
        z: float,
        yaw: float,
        *,
        timeout_ms: int = 1000,
    ) -> bool:
        """Set an entity pose in ``world_name``."""
        half = 0.5 * float(yaw)
        qw = math.cos(half)
        qz = math.sin(half)
        service = f"/world/{world_name}/set_pose"

        if self._native and self._node is not None:
            pose_cls = self._msg_cls("pose_pb2", "Pose")
            bool_cls = self._msg_cls("boolean_pb2", "Boolean")
            if pose_cls is not None and bool_cls is not None:
                req = pose_cls()
                req.name = str(entity_name)
                req.position.x = float(x)
                req.position.y = float(y)
                req.position.z = float(z)
                req.orientation.z = float(qz)
                req.orientation.w = float(qw)
                try:
                    with self._lock:
                        ok, rep = self._node.request(
                            service, req, pose_cls, bool_cls, int(timeout_ms)
                        )
                    return bool(ok and getattr(rep, "data", True))
                except Exception:
                    pass

        req_str = (
            f'name: "{entity_name}", '
            f"position: {{x: {float(x):.6f}, y: {float(y):.6f}, z: {float(z):.6f}}}, "
            f"orientation: {{z: {qz:.6f}, w: {qw:.6f}}}"
        )
        out = self.run_cli(
            [
                "service",
                "-s",
                service,
                "--reqtype",
                f"{self.flavor.msg_ns}.Pose",
                "--reptype",
                f"{self.flavor.msg_ns}.Boolean",
                "--timeout",
                str(int(timeout_ms)),
                "--req",
                req_str,
            ],
            timeout=max(5.0, timeout_ms / 1000.0 + 3.0),
        )
        return "data: true" in out.lower()

    def step_world(
        self,
        world_name: str,
        steps: int,
        *,
        pause: bool = True,
        timeout_ms: int = 1000,
    ) -> bool:
        """Advance Gazebo physics by ``steps`` iterations."""
        service = f"/world/{world_name}/control"
        n_steps = max(1, int(steps))

        if self._native and self._node is not None:
            ctrl_cls = self._msg_cls("world_control_pb2", "WorldControl")
            bool_cls = self._msg_cls("boolean_pb2", "Boolean")
            if ctrl_cls is not None and bool_cls is not None:
                req = ctrl_cls()
                req.pause = bool(pause)
                req.multi_step = n_steps
                try:
                    with self._lock:
                        ok, rep = self._node.request(
                            service, req, ctrl_cls, bool_cls, int(timeout_ms)
                        )
                    return bool(ok and getattr(rep, "data", True))
                except Exception:
                    pass

        pause_str = "true" if pause else "false"
        out = self.run_cli(
            [
                "service",
                "-s",
                service,
                "--reqtype",
                f"{self.flavor.msg_ns}.WorldControl",
                "--reptype",
                f"{self.flavor.msg_ns}.Boolean",
                "--timeout",
                str(int(timeout_ms)),
                "--req",
                f"pause: {pause_str}, multi_step: {n_steps}",
            ],
            timeout=max(5.0, timeout_ms / 1000.0 + 3.0),
        )
        return "data: true" in out.lower()

    def subscribe(
        self,
        topic: str,
        module_suffix: str,
        class_name: str,
        callback: Callable[[Any], None],
    ) -> bool:
        """Subscribe to a Gazebo topic (requires native transport bindings)."""
        if not self._native or self._node is None:
            return False
        msg_cls = self._msg_cls(module_suffix, class_name)
        if msg_cls is None:
            return False
        try:
            with self._lock:
                ok = bool(self._node.subscribe(msg_cls, topic, callback))
                if ok:
                    self._subscriptions.append(topic)
                return ok
        except Exception:
            return False

    def publish_twist(
        self,
        topic: str,
        linear_x: float,
        angular_z: float,
        *,
        linear_y: float = 0.0,
    ) -> bool:
        """Publish a planar ``Twist`` command to Gazebo Sim."""
        if self._native and self._node is not None:
            twist_cls = self._msg_cls("twist_pb2", "Twist")
            if twist_cls is not None:
                try:
                    with self._lock:
                        pub = self._publishers.get(topic)
                        if pub is None:
                            pub = self._node.advertise(topic, twist_cls)
                            self._publishers[topic] = pub
                    msg = twist_cls()
                    msg.linear.x = float(linear_x)
                    msg.linear.y = float(linear_y)
                    msg.angular.z = float(angular_z)
                    return bool(pub.publish(msg))
                except Exception:
                    pass

        payload = (
            f"linear: {{x: {float(linear_x):.6f}, y: {float(linear_y):.6f}}}, "
            f"angular: {{z: {float(angular_z):.6f}}}"
        )
        out = self.run_cli(
            [
                "topic",
                "-t",
                topic,
                "-m",
                f"{self.flavor.msg_ns}.Twist",
                "-p",
                payload,
            ],
            timeout=5.0,
        )
        return "error" not in out.lower()

    def close(self) -> None:
        if self._native and self._node is not None:
            with self._lock:
                for topic in self._subscriptions:
                    try:
                        self._node.unsubscribe(topic)
                    except Exception:
                        pass
                self._subscriptions.clear()
                self._publishers.clear()
        self._node = None
        self._msgs = None
        self._native = False
