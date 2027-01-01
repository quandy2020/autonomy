#!/usr/bin/env python3
# Copyright 2026 The Openbot Authors (duyongquan)
#
# Launch autosim bridge.
#
# Defaults: habitat + slam + kEZ7cmS4wCh + turtlebot3
#   python3 src/autonomy/autosim/scripts/run.py
#   python3 src/autonomy/autosim/scripts/run.py -b fake
#   python3 src/autonomy/autosim/scripts/run.py -m nav -s empty -r google_robot
# Sensors: config/{backend}.yaml or config/robots/<profile>.yaml
# Keyboard: scripts/teleop.py   Stop: scripts/stop.py

from __future__ import annotations

import os
import sys


def _cli_backend(argv: list[str]) -> str:
    """Best-effort backend from argv / $BACKEND before full argparse."""
    backend = (os.environ.get("BACKEND") or "habitat").strip().lower() or "habitat"
    i = 0
    while i < len(argv):
        arg = argv[i]
        if arg in ("-b", "--backend") and i + 1 < len(argv):
            return argv[i + 1].strip().lower()
        if arg.startswith("--backend="):
            return arg.split("=", 1)[1].strip().lower()
        if arg.startswith("-b=") and len(arg) > 3:
            return arg[3:].strip().lower()
        i += 1
    return backend


def _is_isaac_kit_path(part: str) -> bool:
    """True if a PATH/PYTHONPATH entry is Isaac Kit stdlib / site-packages."""
    low = part.replace("\\", "/").lower()
    markers = (
        "/_isaac_sim/",
        "/isaac-sim/",
        "kit/python/lib",
        "kit/pythonpackages",
        "kit/python/lib64",
    )
    return any(marker in low for marker in markers)


def scrub_non_isaac_env() -> bool:
    """Drop Isaac Kit PYTHONHOME / stdlib paths that break /opt/venv (3.10).

    Returns True if the process environment was modified.
    """
    changed = False
    for key in (
        "PYTHONHOME",
        "PYTHONSTARTUP",
        "CARB_APP_PATH",
        "ISAAC_PATH",
        "EXP_PATH",
    ):
        if key in os.environ:
            os.environ.pop(key, None)
            changed = True

    for key in ("PYTHONPATH", "LD_LIBRARY_PATH", "PATH"):
        cur = os.environ.get(key)
        if not cur:
            continue
        original = [p for p in cur.split(":") if p]
        kept = [p for p in original if not _is_isaac_kit_path(p)]
        if kept == original:
            continue
        changed = True
        if kept:
            os.environ[key] = ":".join(kept)
        else:
            os.environ.pop(key, None)
    return changed


def _bootstrap_env() -> None:
    """Re-exec once with a clean env so stdlib imports are not Kit 3.11."""
    if os.environ.get("_AUTOSIM_ENV_SCRUBBED") == "1":
        return
    if _cli_backend(sys.argv[1:]) == "isaac":
        return
    if not scrub_non_isaac_env():
        return
    os.environ["_AUTOSIM_ENV_SCRUBBED"] = "1"
    os.execv(sys.executable, [sys.executable, *sys.argv])


_bootstrap_env()

import argparse
import re
import subprocess
from pathlib import Path
from typing import Iterable, Optional, Sequence


SCRIPT = Path(__file__).resolve()
AUTOSIM = SCRIPT.parent.parent
AUTONOMY = AUTOSIM.parent


def _has_built_python(root: Path) -> bool:
    """True when ``root`` holds an autolink Python build or install tree."""
    for rel in (
        "install/autonomy/python/autolink",
        "install/autoviz/python/autolink",
        "build/autoviz/python/autolink",
        "build/autolink-python/python/autolink",
        "build/autonomy/python/autolink",
        "build/python/autolink",
    ):
        if (root / rel).is_dir():
            return True
    return False


def _workspace_root() -> Path:
    """Repo root that contains ``build/`` / ``install/``.

    Current tree: ``<repo>/autosim/scripts/run.py``.
    Legacy colcon: ``<ws>/src/autonomy/autosim/scripts/run.py``.
    ``src/autonomy`` is itself a CMake project in the legacy layout, so a
    CMakeLists.txt alone cannot identify the workspace; prefer the candidate
    that actually contains the built autolink Python package.
    """
    env = os.environ.get("AUTONOMY_ROOT", "").strip()
    if env:
        return Path(env)
    candidates: list[Path] = []
    if (AUTONOMY / "autosim").is_dir():
        candidates.append(AUTONOMY)
    legacy = AUTONOMY.parent.parent
    if (legacy / "src" / "autonomy" / "autosim").is_dir():
        candidates.append(legacy)
    for candidate in candidates:
        if _has_built_python(candidate):
            return candidate
    if candidates:
        return candidates[0]
    return AUTONOMY


ROOT = _workspace_root()

DEFAULT_BACKEND = "habitat"
DEFAULT_MODE = "slam"
DEFAULT_SCENE = "kEZ7cmS4wCh"
DEFAULT_ROBOT = "turtlebot3"

ROBOT_ALIASES = {
    "turtlebot3": "turtlebot3_burger",
    "tb3": "turtlebot3_burger",
    "burger": "turtlebot3_burger",
    "go2": "unitree_go2",
    "g1": "unitree_g1",
}


def stop_autosim() -> int:
    """Terminate autosim / teleop processes and clear the instance lock."""
    # Lightweight path for ``scripts/stop.py`` (may run without autosim on PYTHONPATH).
    autosim_root = Path(__file__).resolve().parent.parent
    if str(autosim_root) not in sys.path:
        sys.path.insert(0, str(autosim_root))
    from autosim.runtime.process import stop_all_autosim

    count = stop_all_autosim()
    if count == 0:
        print("[autosim] stop: not running / cleared stale lock")
    else:
        print(f"[autosim] stop: done ({count} process(es))")
    return 0


def resolve_config(backend: str, config: Optional[str]) -> Path:
    """Resolve CONFIG path under autosim / workspace."""
    if not config:
        config = f"config/{backend}.yaml"
    path = Path(config).expanduser()
    if path.is_absolute():
        return path
    for base in (AUTOSIM, Path(os.environ.get("AUTONOMY_ROOT", str(ROOT)))):
        candidate = base / path
        if candidate.is_file():
            return candidate.resolve()
    return (AUTOSIM / path).resolve()


def yaml_backend(config: Path, fallback: str) -> str:
    """Read ``habitat.backend`` from YAML when present."""
    if not config.is_file():
        return fallback
    try:
        text = config.read_text(encoding="utf-8")
    except OSError:
        return fallback
    match = re.search(r"(?m)^\s*backend:\s*[\"']?([A-Za-z0-9_]+)[\"']?", text)
    return match.group(1) if match else fallback


def resolve_isaac_python() -> Optional[Path]:
    """Prefer AUTOSIM_ISAAC_PYTHON, then Isaac Lab / Isaac Sim python.sh."""
    override = os.environ.get("AUTOSIM_ISAAC_PYTHON", "").strip()
    if override and Path(override).is_file() and os.access(override, os.X_OK):
        return Path(override)
    lab = Path(os.environ.get("ISAACLAB_PATH", "/workspace/isaaclab"))
    for candidate in (lab / "_isaac_sim" / "python.sh", Path("/isaac-sim/python.sh")):
        if candidate.is_file() and os.access(candidate, os.X_OK):
            return candidate
    return None


def default_python() -> Path:
    for candidate in (Path("/opt/venv/bin/python3"), Path("/usr/bin/python3")):
        if candidate.is_file() and os.access(candidate, os.X_OK):
            return candidate
    return Path(sys.executable)


def _libcuda_usable() -> bool:
    """True when ``libcuda.so.1`` loads and reports at least one device."""
    try:
        import ctypes

        lib = ctypes.CDLL("libcuda.so.1")
    except OSError:
        return False
    # cuInit(0); cuDeviceGetCount(&n)
    try:
        if hasattr(lib, "cuInit") and lib.cuInit(0) != 0:
            return False
        count = ctypes.c_int(0)
        if not hasattr(lib, "cuDeviceGetCount"):
            return False
        if lib.cuDeviceGetCount(ctypes.byref(count)) != 0:
            return False
        return int(count.value) > 0
    except Exception:
        return False


def prepare_habitat_gpu_env() -> None:
    """Make Magnum/Habitat headless EGL usable; fall back to CPU if CUDA is dead.

    Containers often ship 0-byte ``libcuda.so.*`` stubs and both NVIDIA + Mesa
    EGL ICDs. Magnum then fails with ``unable to find CUDA device 0 among N EGL
    devices`` / ``WindowlessContext: Unable to create windowless context``.

    - CUDA OK: prefer the NVIDIA EGL ICD (skip Mesa devices).
    - CUDA dead: force ``AUTOSIM_HABITAT_GPU=-1`` and do **not** pin NVIDIA
      EGL (broken stubs make ``EGL_BAD_PARAMETER``); Magnum CPU path can use
      Mesa / software.
    """
    cuda_ok = _libcuda_usable()
    nvidia_icd = Path("/usr/share/glvnd/egl_vendor.d/10_nvidia.json")
    if cuda_ok and nvidia_icd.is_file():
        os.environ.setdefault(
            "__EGL_VENDOR_LIBRARY_FILENAMES", str(nvidia_icd)
        )
        return
    if os.environ.get("AUTOSIM_HABITAT_GPU", "").strip():
        return
    if cuda_ok:
        return
    # Avoid a pinned NVIDIA ICD when libcuda is a 0-byte stub.
    os.environ.pop("__EGL_VENDOR_LIBRARY_FILENAMES", None)
    os.environ["AUTOSIM_HABITAT_GPU"] = "-1"
    print(
        "[autosim] CUDA/libcuda unavailable — Habitat using gpu=-1 (CPU). "
        "Recreate the container with --gpus all and fix host "
        "nvidia driver/userspace mismatch to restore GPU.",
        file=sys.stderr,
    )


def py_tag(python: Path) -> str:
    out = subprocess.check_output(
        [
            str(python),
            "-c",
            "import sys; print(f'cpython-{sys.version_info.major}{sys.version_info.minor}')",
        ],
        text=True,
        env=os.environ.copy(),
    )
    return out.strip()


def find_autolink_python_dir(tag: str) -> Optional[Path]:
    env = os.environ.get("AUTOLINK_PYTHON_DIR", "").strip()
    if env:
        return Path(env)
    for candidate in (
        ROOT / "install/autonomy/python",
        ROOT / "install/autoviz/python",
        ROOT / "build/autoviz/python",
        ROOT / "build/autolink-python/python",
        ROOT / "build/autonomy/python",
        ROOT / "build/python",
        AUTONOMY / "build/python",
        AUTONOMY / "build/autonomy/python",
    ):
        if list(candidate.glob(f"autolink/_core.{tag}*.so")):
            return candidate
    return None


def prepend_path(env_name: str, entries: Iterable[Path | str]) -> None:
    parts = [str(p) for p in entries if p and Path(p).exists()]
    current = os.environ.get(env_name, "")
    if current:
        parts.append(current)
    seen: set[str] = set()
    ordered: list[str] = []
    for part in parts:
        if part and part not in seen:
            seen.add(part)
            ordered.append(part)
    if ordered:
        os.environ[env_name] = ":".join(ordered)


def setup_runtime(backend: str) -> Path:
    """Export PYTHONPATH / LD_LIBRARY_PATH / Autolink and return interpreter."""
    os.environ.setdefault("AUTONOMY_ROOT", str(ROOT))
    if (ROOT / "build/autonomy").is_dir():
        os.environ.setdefault("AUTONOMY_BUILD_DIR", str(ROOT / "build/autonomy"))
    elif (AUTONOMY / "build").is_dir():
        os.environ.setdefault("AUTONOMY_BUILD_DIR", str(AUTONOMY / "build"))

    python = default_python()
    if backend == "isaac":
        isaac_py = resolve_isaac_python()
        if isaac_py is None:
            print(
                "error: habitat.backend=isaac but Isaac Sim python was not found.\n"
                "  Set ISAACLAB_PATH (default /workspace/isaaclab) or AUTOSIM_ISAAC_PYTHON.",
                file=sys.stderr,
            )
            sys.exit(1)
        python = isaac_py
        lab = Path(os.environ.get("ISAACLAB_PATH", "/workspace/isaaclab"))
        os.environ["ISAACLAB_PATH"] = str(lab)
        os.environ.setdefault("AUTOSIM_ISAAC_HEADLESS", "1")
        os.environ.setdefault("HEADLESS", os.environ["AUTOSIM_ISAAC_HEADLESS"])
        if (lab / "source/isaaclab").is_dir():
            prepend_path(
                "PYTHONPATH",
                [
                    lab / "source/isaaclab",
                    lab / "source/isaaclab_assets",
                    lab / "source/isaaclab_tasks",
                    lab / "source/isaaclab_rl",
                    lab / "source/isaaclab_mimic",
                ],
            )
        print(
            f"[autosim] backend=isaac → python {python} "
            f"(ISAACLAB_PATH={lab}, headless={os.environ['AUTOSIM_ISAAC_HEADLESS']})",
            file=sys.stderr,
        )
    else:
        # Habitat / fake must not inherit Kit 3.11 stdlib into /opt/venv 3.10.
        scrub_non_isaac_env()
        # Magnum prints Renderer / OpenGL / workarounds to stdout by default.
        os.environ.setdefault("MAGNUM_LOG", "quiet")
        os.environ.setdefault("HABITAT_SIM_LOG", "quiet")
        prepare_habitat_gpu_env()

    tag = py_tag(python)
    autolink_dir = find_autolink_python_dir(tag)
    if autolink_dir is None and "--check-config" in sys.argv[1:]:
        # Configuration validation does not talk to the autolink runtime, so it
        # must work on machines (e.g. CI smoke jobs) without compiled bindings.
        print(
            f"[autosim] autolink Python bindings for {tag} not found; "
            "continuing because --check-config does not need them.",
            file=sys.stderr,
        )
    elif autolink_dir is None:
        print(f"error: autolink Python bindings for {tag} were not found.", file=sys.stderr)
        if backend == "isaac":
            print(
                f"  Isaac Sim uses {tag}; rebuild autolink against Isaac's interpreter.\n"
                f"  Copy _core.{tag}-*.so under install/autonomy/python/autolink/.",
                file=sys.stderr,
            )
        else:
            print(
                f"Build/install autonomy so build/autonomy/python/autolink/_core.{tag}-*.so exists,\n"
                "or set AUTOLINK_PYTHON_DIR to that python directory.",
                file=sys.stderr,
            )
        sys.exit(1)
    if autolink_dir is not None:
        os.environ["AUTOLINK_PYTHON_DIR"] = str(autolink_dir)

    with_hunav: list[Path] = []
    other: list[Path] = []
    for candidate in (
        ROOT / "build/autonomy/automsgs/proto/gen/python",
        ROOT / "build/automsgs/proto/gen/python",
        ROOT / "install/autonomy/lib/python",
        Path("/usr/local/lib/python"),
    ):
        if not (candidate / "automsgs").is_dir():
            continue
        if (candidate / "automsgs/msgs/hunav_msgs").is_dir():
            with_hunav.append(candidate)
        else:
            other.append(candidate)

    prepend_path("PYTHONPATH", [AUTOSIM, *([autolink_dir] if autolink_dir else []), *with_hunav, *other])
    build_dir = Path(os.environ.get("AUTONOMY_BUILD_DIR", ""))
    prepend_path(
        "LD_LIBRARY_PATH",
        [
            ROOT / "install/autonomy/lib",
            build_dir / "lib" if build_dir else "",
            ROOT / "build/autonomy/lib",
        ],
    )

    os.environ.setdefault("AUTOLINK_PATH", str(AUTONOMY / "autolink"))
    os.environ.setdefault("GLOG_minloglevel", "1")
    os.environ.setdefault("GLOG_stderrthreshold", "2")
    log_dir = Path(os.environ.get("GLOG_log_dir", str(Path.home() / ".autonomy/log")))
    log_dir.mkdir(parents=True, exist_ok=True)
    os.environ["GLOG_log_dir"] = str(log_dir)
    return python


def normalize_robot(name: Optional[str]) -> Optional[str]:
    if not name:
        return None
    key = name.strip()
    return ROBOT_ALIASES.get(key.lower(), key)


def build_autosim_argv(args: argparse.Namespace) -> tuple[list[str], str, Path]:
    """Build argv for ``python -m autosim`` / teleop."""
    backend = args.backend or os.environ.get("BACKEND", DEFAULT_BACKEND)
    config = resolve_config(backend, args.config or os.environ.get("CONFIG"))
    backend = yaml_backend(config, backend)

    argv = ["--config", str(config), "--backend", backend]
    mode = args.mode or os.environ.get("MODE", DEFAULT_MODE)
    if mode in ("nav", "slam"):
        argv.extend(["--mode", mode])
    scene = args.scene or os.environ.get("SCENE")
    if not scene and backend not in ("mujoco", "gzsim"):
        scene = DEFAULT_SCENE
    if scene:
        argv.extend(["--scene", scene])
    if args.robot:
        robot = normalize_robot(args.robot)
    elif os.environ.get("ROBOT"):
        robot = normalize_robot(os.environ.get("ROBOT"))
    elif args.config or os.environ.get("CONFIG"):
        # Custom base YAML already names the plant; do not overlay turtlebot3.
        robot = None
    else:
        robot = normalize_robot(DEFAULT_ROBOT)
    if robot:
        argv.extend(["--robot", robot])
    people = args.people if args.people is not None else os.environ.get("PEOPLE")
    if people is not None and str(people) != "":
        argv.extend(["--people", str(people)])
    argv.extend(args.passthrough)
    return argv, backend, config


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        prog="run.py",
        description="Launch the autosim sensor-actuator bridge.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=(
            "defaults: -b habitat -m slam -s kEZ7cmS4wCh -r turtlebot3\n"
            "examples:\n"
            "  python3 scripts/run.py\n"
            "  python3 scripts/run.py -b fake\n"
            "  python3 scripts/run.py -m nav -s empty -r google_robot\n"
            "  python3 scripts/run.py -b isaac -m nav\n"
            "  python3 scripts/run.py -b mujoco -m nav\n"
            "  python3 scripts/run.py -b gzsim -m nav\n"
            "  python3 scripts/teleop.py -b habitat\n"
            "  python3 scripts/stop.py\n"
            "\n"
            "sensors: edit config/{backend}.yaml or config/robots/<profile>.yaml\n"
        ),
    )
    parser.add_argument(
        "-b",
        "--backend",
        choices=("habitat", "fake", "isaac", "mujoco", "gzsim"),
        default=None,
        help=f"platform base (default: {DEFAULT_BACKEND} or $BACKEND)",
    )
    parser.add_argument(
        "-c",
        "--config",
        default=None,
        help="base YAML path; default config/{backend}.yaml",
    )
    parser.add_argument(
        "-m",
        "--mode",
        choices=("nav", "slam"),
        default=None,
        help=f"nav or slam (default: {DEFAULT_MODE} or $MODE)",
    )
    parser.add_argument(
        "-s",
        "--scene",
        default=None,
        help=f"scene name / path / empty (default: {DEFAULT_SCENE})",
    )
    parser.add_argument(
        "-r",
        "--robot",
        default=None,
        help=f"robot profile (default: {DEFAULT_ROBOT}; turtlebot3 → burger)",
    )
    parser.add_argument(
        "-p",
        "--people",
        default=None,
        help="0/1: Habitat pedestrians/humanoids or Isaac HuNav",
    )
    args, unknown = parser.parse_known_args(argv)
    unknown = [a for a in unknown if a != "--"]
    removed = {"sim", "bridge", "teleop", "telop", "both", "stop"}
    stray = [a for a in unknown if not a.startswith("-") and a in removed]
    if stray:
        parser.error(
            f"removed subcommand {stray[0]!r}; "
            "use scripts/run.py for sim, scripts/teleop.py for teleop, "
            "scripts/stop.py to stop"
        )
    if any(a == "--sensors" or a.startswith("--sensors=") for a in unknown):
        parser.error(
            "--sensors was removed; enable sensors in config/{backend}.yaml "
            "or config/robots/<profile>.yaml"
        )
    if os.environ.get("SENSORS"):
        print(
            "[autosim] warning: $SENSORS is ignored; edit the YAML sensor blocks instead",
            file=sys.stderr,
        )
    args.passthrough = unknown
    return args


def exec_python(python: Path, argv: Sequence[str]) -> None:
    os.chdir(os.environ.get("AUTONOMY_ROOT", str(ROOT)))
    os.execvp(str(python), [str(python), *argv])


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = parse_args(argv)
    sim_argv, backend, _config = build_autosim_argv(args)
    python = setup_runtime(backend)
    exec_python(python, ["-m", "autosim", *sim_argv])
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except BrokenPipeError:
        raise SystemExit(0)
