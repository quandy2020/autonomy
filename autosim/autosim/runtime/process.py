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

"""Find / stop AutoSim processes and clear the instance lock."""

from __future__ import annotations

import logging
import os
import re
import signal
import subprocess
import time
from pathlib import Path
from typing import Iterable, Optional

from autosim.runtime.instance_lock import (
    DEFAULT_INSTANCE_LOCK_PATH,
    INSTANCE_LOCK_PATH_ENV,
)

logger = logging.getLogger(__name__)

_AUTOSIM_MARKERS = (
    "-m autosim",
    "autosim.bridge.teleop",
    "autosim/scripts/run.py",
    "autosim/scripts/teleop.py",
)


def lock_path() -> Path:
    override = os.environ.get(INSTANCE_LOCK_PATH_ENV, "").strip()
    return Path(override).expanduser() if override else DEFAULT_INSTANCE_LOCK_PATH


def pid_alive(pid: int) -> bool:
    return pid > 1 and Path(f"/proc/{pid}").is_dir()


def pid_cmdline(pid: int) -> str:
    try:
        return (
            Path(f"/proc/{pid}/cmdline")
            .read_bytes()
            .replace(b"\x00", b" ")
            .decode("utf-8", errors="ignore")
        )
    except OSError:
        return ""


def is_autosim_process(pid: int) -> bool:
    """True only for autosim / teleop entrypoints (never init or unrelated PIDs)."""
    if pid <= 1:
        return False
    cmd = pid_cmdline(pid)
    return any(marker in cmd for marker in _AUTOSIM_MARKERS)


def clear_instance_lock(path: Optional[Path] = None) -> None:
    target = path or lock_path()
    try:
        target.unlink(missing_ok=True)
    except OSError:
        pass


def discover_autosim_pids(*, exclude: Iterable[int] = ()) -> list[int]:
    """Return live autosim / teleop PIDs, optionally excluding some."""
    skipped = {os.getpid(), os.getppid(), *exclude}
    found: list[int] = []

    lock = lock_path()
    if lock.is_file():
        text = lock.read_text(encoding="utf-8", errors="ignore")
        match = re.search(r'"pid"\s*:\s*(\d+)', text)
        if match:
            found.append(int(match.group(1)))

    for pattern in (
        r"-m autosim\b",
        r"autosim\.bridge\.teleop",
        r"autosim/scripts/run\.py",
        r"autosim/scripts/teleop\.py",
    ):
        try:
            out = subprocess.check_output(
                ["pgrep", "-f", pattern], text=True, stderr=subprocess.DEVNULL
            )
        except (subprocess.CalledProcessError, FileNotFoundError):
            continue
        for line in out.splitlines():
            line = line.strip()
            if line.isdigit():
                found.append(int(line))

    seen: set[int] = set()
    unique: list[int] = []
    for pid in found:
        if pid in seen or pid in skipped:
            continue
        if not pid_alive(pid) or not is_autosim_process(pid):
            continue
        seen.add(pid)
        unique.append(pid)
        try:
            kids = subprocess.check_output(
                ["pgrep", "-P", str(pid)], text=True, stderr=subprocess.DEVNULL
            )
        except (subprocess.CalledProcessError, FileNotFoundError):
            continue
        for line in kids.splitlines():
            kid = line.strip()
            if not kid.isdigit():
                continue
            kid_i = int(kid)
            if (
                kid_i not in seen
                and kid_i not in skipped
                and pid_alive(kid_i)
                and is_autosim_process(kid_i)
            ):
                seen.add(kid_i)
                unique.append(kid_i)
    return unique


def stop_all_autosim(*, exclude: Iterable[int] = (), wait_sec: float = 5.0) -> int:
    """SIGTERM / SIGKILL every autosim process and clear the lock file.

    Returns:
        Number of processes signaled (0 if only a stale lock was cleared).
    """
    lock = lock_path()
    unique = discover_autosim_pids(exclude=exclude)
    if not unique:
        if lock.is_file():
            clear_instance_lock(lock)
            logger.info("cleared stale lock %s", lock)
        else:
            logger.info("no autosim process running")
        return 0

    logger.info("stopping autosim pids: %s", " ".join(map(str, unique)))
    for pid in unique:
        try:
            os.kill(pid, signal.SIGTERM)
        except OSError:
            pass

    deadline = time.monotonic() + wait_sec
    while time.monotonic() < deadline:
        if not any(pid_alive(pid) for pid in unique):
            break
        time.sleep(0.2)

    for pid in unique:
        if pid_alive(pid):
            logger.info("SIGKILL pid %s", pid)
            try:
                os.kill(pid, signal.SIGKILL)
            except OSError:
                pass

    clear_instance_lock(lock)
    logger.info("autosim stopped")
    return len(unique)
