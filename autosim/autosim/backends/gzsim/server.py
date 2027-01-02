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

"""Gazebo Sim server process lifecycle management."""

from __future__ import annotations

import subprocess
import tempfile
import time
from pathlib import Path
from typing import Any, Sequence

from autosim.backends.gzsim.transport import GzTransport


class GzServer:
    """Manage a headless or GUI ``gz sim`` / ``ign gazebo`` subprocess."""

    def __init__(
        self,
        transport: GzTransport,
        sdf_text: str,
        world_name: str,
        *,
        gui: bool = False,
        realtime: bool = False,
        headless_rendering: bool = False,
        extra_args: Sequence[str] = (),
        startup_timeout_s: float = 30.0,
    ) -> None:
        self.transport = transport
        self.world_name = str(world_name)
        self.gui = bool(gui)
        self.realtime = bool(realtime)
        self.headless_rendering = bool(headless_rendering)
        self.extra_args = [str(a) for a in extra_args if str(a).strip()]
        self.startup_timeout_s = max(1.0, float(startup_timeout_s))

        self._tmpdir: tempfile.TemporaryDirectory[str] | None = (
            tempfile.TemporaryDirectory(prefix="autosim_gzsim_")
        )
        self.sdf_file = Path(self._tmpdir.name) / "world.sdf"
        self.sdf_file.write_text(sdf_text, encoding="utf-8")
        self.log_file = Path(self._tmpdir.name) / "server.log"
        self._log_fp: Any = None
        self.proc: subprocess.Popen[str] | None = None

    def command(self) -> list[str]:
        """Build the CLI command to launch Gazebo Sim."""
        cmd = [self.transport.flavor.binary, self.transport.flavor.sim_verb]
        if not self.gui:
            cmd.append("-s")
        if self.realtime or self.gui:
            cmd.append("-r")
        if self.headless_rendering and not self.gui:
            cmd.append("--headless-rendering")
        cmd.extend(self.extra_args)
        cmd.append(str(self.sdf_file))
        return cmd

    def start(self) -> None:
        """Start the server subprocess and wait until ``set_pose`` is advertised."""
        if self.proc is not None and self.proc.poll() is None:
            return
        self._log_fp = self.log_file.open("w", encoding="utf-8")
        self.proc = subprocess.Popen(
            self.command(),
            stdout=self._log_fp,
            stderr=subprocess.STDOUT,
            env=self.transport.env(),
            text=True,
        )
        deadline = time.time() + self.startup_timeout_s
        service = f"/world/{self.world_name}/set_pose"
        while time.time() < deadline:
            if self.proc.poll() is not None:
                self._close_log()
                tail = self._read_log_tail()
                raise RuntimeError(f"gzsim server exited during startup:\n{tail}")
            listed = self.transport.service_list(timeout=8.0)
            if any(service in item for item in listed):
                return
            time.sleep(0.1)
        tail = self._read_log_tail()
        self.close()
        raise RuntimeError(f"gzsim server did not advertise {service}\n{tail}")

    def _close_log(self) -> None:
        if self._log_fp is not None:
            try:
                self._log_fp.flush()
                self._log_fp.close()
            except Exception:
                pass
            self._log_fp = None

    def _read_log_tail(self, chars: int = 2000) -> str:
        try:
            if self._log_fp is not None:
                self._log_fp.flush()
            return self.log_file.read_text(encoding="utf-8")[-chars:]
        except Exception:
            return ""

    def close(self) -> None:
        """Terminate the subprocess and clean up temporary files (idempotent)."""
        proc = self.proc
        self.proc = None
        if proc is not None and proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                proc.kill()
        self._close_log()
        tmp = self._tmpdir
        self._tmpdir = None
        if tmp is not None:
            try:
                tmp.cleanup()
            except Exception:
                pass
