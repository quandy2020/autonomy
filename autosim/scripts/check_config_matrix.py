#!/usr/bin/env python3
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

"""Cross-check every shipped robot profile against every backend.

Uses ``compose_config`` + ``Config.preflight`` so a config that names a
missing URDF, mesh, USD robot or scene fails here instead of halfway through a
run.  Isaac rows are reported as ``skip`` when the profile ships no USD robot,
which is the documented state of the URDF-only models.
"""

from __future__ import annotations

import argparse
import sys
from dataclasses import dataclass
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from autosim.robot.profiles import apply_profile, resolve_path
from autosim.runtime import Config
from autosim.runtime.presets import compose_config


BASES = {
    "fake": "config/fake.yaml",
    "habitat": "config/habitat.yaml",
    "isaac": "config/isaac.yaml",
    "mujoco": "config/mujoco.yaml",
    "gzsim": "config/gzsim.yaml",
}


@dataclass(frozen=True)
class Row:
    """One backend × robot outcome."""

    backend: str
    profile: str
    state: str  # ok | skip | fail
    detail: str = ""


def shipped_profiles(root: Path) -> list[str]:
    """Robot profiles that have a standalone ``config/robots`` YAML."""
    return sorted(
        path.stem
        for path in (root / "config" / "robots").glob("*.yaml")
        if not path.name.startswith("_")
    )


def isaac_robot_available(profile: str, root: Path) -> bool:
    """True when the profile names a USD robot that exists on disk."""
    path = root / "config" / "robots" / f"{profile}.yaml"
    data = Config.read(path)
    habitat = data.get("habitat") if isinstance(data.get("habitat"), dict) else {}
    robot = apply_profile(habitat.get("robot") or {})
    usd = str(robot.get("usd_robot") or "").strip()
    return bool(usd) and resolve_path(usd).is_file()


def evaluate(
    root: Path,
    *,
    backends: list[str] | None = None,
    profiles: list[str] | None = None,
) -> list[Row]:
    """Compose and preflight the requested combinations."""
    rows: list[Row] = []
    for backend in backends or list(BASES):
        base = root / BASES[backend]
        for profile in profiles or shipped_profiles(root):
            # Isaac keeps its own USD world; an empty studio has no path.
            scene = None if backend == "isaac" else "empty"
            try:
                config = compose_config(base, scene=scene, robot=profile)
                Config.preflight(config.data)
            except (FileNotFoundError, KeyError, ValueError) as exc:
                if backend == "isaac" and not isaac_robot_available(profile, root):
                    rows.append(Row(backend, profile, "skip", "no USD robot"))
                else:
                    rows.append(Row(backend, profile, "fail", str(exc)))
            else:
                rows.append(Row(backend, profile, "ok"))
    return rows


def main(argv: list[str] | None = None) -> int:
    """Print the matrix and fail on unexpected rows."""
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=root)
    parser.add_argument("--backend", action="append", choices=sorted(BASES))
    parser.add_argument("--robot", action="append")
    args = parser.parse_args(argv)
    rows = evaluate(args.root.resolve(), backends=args.backend, profiles=args.robot)
    width = max(len(row.profile) for row in rows) if rows else 0
    for row in rows:
        print(f"{row.state:4} {row.backend:8} {row.profile:{width}}  {row.detail}")
    failures = [row for row in rows if row.state == "fail"]
    skipped = [row for row in rows if row.state == "skip"]
    print(
        f"{len(rows)} combinations: "
        f"{len(rows) - len(failures) - len(skipped)} ok, "
        f"{len(skipped)} skipped, {len(failures)} failed"
    )
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
