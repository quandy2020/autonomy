# Autonomy

**A modular intelligence framework for autonomous mobile robots.**

Modern C++ · Autolink RT · Behavior trees · No ROS runtime required

[![CI](https://github.com/quandy2020/autonomy/actions/workflows/ci.yml/badge.svg)](https://github.com/quandy2020/autonomy/actions/workflows/ci.yml)
[![Companions & Stacks CI](https://github.com/quandy2020/autonomy/actions/workflows/companions.yml/badge.svg)](https://github.com/quandy2020/autonomy/actions/workflows/companions.yml)
[![Docs](https://github.com/quandy2020/autonomy/actions/workflows/docs.yml/badge.svg)](https://github.com/quandy2020/autonomy/actions/workflows/docs.yml)
[![Ansible Ops CI](https://github.com/quandy2020/autonomy/actions/workflows/ansible.yml/badge.svg)](https://github.com/quandy2020/autonomy/actions/workflows/ansible.yml)
[![Version](https://img.shields.io/badge/version-0.6.0-2563EB)![C++20](https://img.shields.io/badge/C%2B%2B-20-00599C?logo=cplusplus&logoColor=white)](version.json)![Platform](https://img.shields.io/badge/platform-Linux%20%7C%20ARM64-334155?logo=linux&logoColor=white)[![License](https://img.shields.io/badge/license-Apache--2.0-0891B2)](LICENSE)[![Docs](https://img.shields.io/badge/docs-readthedocs-8CA1AF?logo=readthedocs&logoColor=white)](https://autonomy.readthedocs.io/en/latest/index.html)

[Documentation](https://autonomy.readthedocs.io/en/latest/index.html) · [Quickstart (EN)](docs/QUICKSTART_EN.md) · [Demo](#demo) · [Standalone components](docs/STANDALONE_COMPONENTS.md) · [Roadmap](ROADMAP.md) · [Releasing](docs/RELEASING.md) · [Contributing](CONTRIBUTING.md)

![Autonomy](images/autonomy-cover-header.png)

---

## About

This tree is one robot product, split into packages that share **one message set** and **one IPC runtime**. It is not a ROS 2 workspace.

![Autonomy stack: tasks, robot core, automsgs, autolink, and satellite packages](images/autonomy_stack.png)

Hardware (or a simulator) never talks to planners directly. Drivers publish sensor streams; the core turns those into a map, a path, and `cmd_vel`; the chassis executes. Everything in between uses the same Protobuf types and the same Autolink channels.

| Package | Role | Maturity | License |
|---------|------|----------|---------|
| **autodriver** | Hardware I/O: sensors in, `cmd_vel` out. | Beta | Apache-2.0 |
| **autolink** | IPC: Node, Channel, Service, Action, Parameter (SHM / RTPS). | Stable | Apache-2.0 |
| **automsgs** | Shared Protobuf types for every process. | Stable | Apache-2.0 |
| **autonomy** | On-robot core (table below). | Beta | Apache-2.0\* |
| **automanip** | Arm planning and control (MoveIt-style + Bolza OCP). | Beta | Apache-2.0 / BSD |
| **autosim** | Sim (Habitat / Fake / MuJoCo / Gazebo / Isaac); same topics as hardware. | Beta | Apache-2.0 |
| **autoviz** | Native Qt6 + Ogre 3D view, teleop, operator UI (Linux / macOS / Windows). | Beta | Apache-2.0 |
| **autoloop** | Record, replay, LeRobot datasets, safety latch, signed OTA. | Beta | Apache-2.0 |
| **benchmark** | Arena-Rosnav-inspired evaluation suite & dashboard. | Beta | Apache-2.0 |
| **ansible** | Deploy and ship (with Docker + Molecule CI). | Stable | Apache-2.0 |

`autonomy/` **is the on-robot brain.** Servers and plugins live here; Autolink only moves bytes.

| Domain | Role | Maturity |
|--------|------|----------|
| **task** | BT jobs: navigate, recover, dock, follow, voice, teleop. | Beta |
| **perception** | Detect, track, depth, occupancy, room segmentation. | Beta |
| **localization** | SLAM / odom; TF `map → odom → base_link` (Cartographer, EKF, Argus Voxel-SLAM; opt-in GPLv3 Atlas / Argus ORB). | Beta |
| **map** | Occupancy, ESDF, grid maps, and costmaps. | Beta |
| **planning** | Global path (NavFn, Dijkstra, Theta\*, FAR, TARE, Fields2Cover). | Beta |
| **control** | Path → `cmd_vel` (MPPI, NMPC, Pure Pursuit, Graceful, Policy). | Beta |
| **bridge** | App / cloud (gRPC). | Beta |
| **system** | Monitor, safety, OTA, launch. | Beta |
| **transform / common** | TF buffer, math, YAML (`fkYAML`), CLI, logging. | Stable |
| **audio / sensor / vehicle / prediction** | Lightweight speech, sensor primitives, vehicle facade, and prediction scaffolding. | Experimental (WIP) |

\* Default builds (`-DAUTONOMY_ENABLE_GPL_SLAM=OFF`) are strictly permissive (Apache-2.0 / BSD / MIT). See [THIRD_PARTY.md](THIRD_PARTY.md) for opt-in GPLv3 visual SLAM isolation.

Swap **autodriver** for **autosim** and the same core runs in simulation. **autoviz** and **autoloop** attach on Autolink without changing algorithms. Build only the domains you need (`AUTONOMY_BUILD_`* / `BUILD_*`). Linux x86_64 and ARM64 are the primary targets.

---

## Highlights

- **No ROS.** Autolink + automsgs: Node · Channel · Service · Action · Parameter.
- **Swap the ends.** autodriver or AutoSim in; AutoViz / autoloop on the side.
- **SLAM in-tree.** Cartographer, Atlas, Argus (ESIKF).
- **Nav in AutoViz.** Plan, costmap, `cmd_vel` / odom.
- **BT tasks.** Navigate, recover, dock, follow, voice.
- **Ship it.** Docker + Ansible; Linux x86_64 and ARM64.

---

## Demo

|                                                                                                                                                                                                                                                                                                                                                                                |
| ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| [![Autolink vs DDS](docs/assets/autolink/autolink-cover.png)](https://www.bilibili.com/video/BV15XkzzbEw9?spm_id_from=333.788.player.switch&vd_source=493d217d2625b309ca438456365d4b6c)**[▶ Autolink](https://www.bilibili.com/video/BV15XkzzbEw9?spm_id_from=333.788.player.switch&vd_source=493d217d2625b309ca438456365d4b6c)** · GuideIPC · vs DDS · latency · throughput |

|                                                                                                                                                                                 |                                                                                                                                                                                                                                                                                                                               |
| ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [![Navigation · AutoViz](docs/assets/navigation/nav-1.png)](https://www.bilibili.com/video/BV1wnWe6cEDX/)**[▶ Navigation demo](https://www.bilibili.com/video/BV1wnWe6cEDX/)** | [![Navigation · RGB / semantic / depth / occupancy / costmap](docs/assets/navigation/nav-2.png)](https://www.bilibili.com/video/BV11bsA67EcP/?spm_id_from=333.1387.homepage.video_card.click)**[▶ Navigation (sensors + map)](https://www.bilibili.com/video/BV11bsA67EcP/?spm_id_from=333.1387.homepage.video_card.click)** |

Guide · AutoViz

|                                                                                                                                                                                                                                                                                                                                           |                                                                                                                                                                                                                                                                                                     |
| ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [![2D laser SLAM · Cartographer](docs/assets/localization/cartographer-2026-11-27_12-28.png)](https://www.bilibili.com/video/BV1hB1szpEV7/?spm_id_from=333.1387.upload.video_card.click)**[▶ 2D laser SLAM](https://www.bilibili.com/video/BV1hB1szpEV7/?spm_id_from=333.1387.upload.video_card.click)** · GuideCartographer · 2D lidar | [![SLAM & Nav](docs/assets/navigation/nav-3.png)](https://www.bilibili.com/video/BV1ct1hzsEk8/?spm_id_from=333.1387.upload.video_card.click)**[▶ SLAM & Nav](https://www.bilibili.com/video/BV1ct1hzsEk8/?spm_id_from=333.1387.upload.video_card.click)** · GuideCartographer · plan · FollowPath |

|                                                                                                                                                                                                                                                     |                                                                                                             |
| --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------- |
| [![Atlas-SLAM](docs/source/03_autonomy/localization/images/fig_atlas_flow.png)](https://www.bilibili.com/video/BV1qzxX62Ef2/)**[▶ Atlas-SLAM](https://www.bilibili.com/video/BV1qzxX62Ef2/)** · GuideCartographer · Atlas · Argus (ESIKF) | ![Isaac Sim + AutoViz](autosim/images/isaac.png)**▶ AutoSim** · AutoVizHabitat · Fake · Isaac Sim + PhysX |

|                                                                                                                                                                                                      |
| ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| ![Perception · AutoViz (YOLO, SAM, depth, occupancy, semantic)](docs/assets/perception/perception-all-models-autoviz.png)**Perception** · Guide · AutoVizYOLO · SAM · Depth · Occupancy · Semantic |

---

## Quick start

Linux x86_64 / ARM64. **Primary build system:** CMake (`CMakePresets.json`) and `autocmake` (`scripts/build_autonomy_autocmake.sh`); `colcon` is also supported via `package.xml`. Legacy Bazel files (`BUILD.bazel` / `MODULE.bazel`) are deprecated and not maintained for new features. Full install: [docs](https://autonomy.readthedocs.io/en/latest/index.html).

**0. Fast minimal C++ build & unit tests (no Docker required)**

```bash
cmake --preset autonomy-minimal \
  -DAUTONOMY_BUILD_MODULES="automsgs;autolink;autonomy/common;autonomy/transform;autonomy/vehicle"
cmake --build --preset autonomy-minimal -j"$(nproc)"
ctest --preset autonomy-minimal --output-on-failure
```

To opt in to the GPLv3 visual SLAM backends (Atlas & Argus ORB-SLAM3), add `-DAUTONOMY_ENABLE_GPL_SLAM=ON` (see [THIRD_PARTY.md](THIRD_PARTY.md)).

**1. Clone**

```bash
mkdir -p autonomy/src && cd autonomy/src
git clone --recurse-submodules https://github.com/quandy2020/autonomy.git
cd ..
export AUTONOMY_ENV="$PWD"   # …/autonomy  (workspace root)
```

**2. Pull the image**

```bash
docker pull quandy/autonomy.platform.x86_64.nvidia:latest
docker tag quandy/autonomy.platform.x86_64.nvidia:latest \
  autonomy.platform.x86_64.nvidia:latest
```

**3. Start the container**

```bash
python3 src/autonomy/docker/run_autonomy.py -p x86_64 -n yes
docker exec -it SpaceHero bash
cd /workspace/autonomy
```

**4. Build and run**

```bash
colcon build --packages-up-to autonomy
source src/autonomy/scripts/setup_environment.bash
autolink_launch autonomy.launch
```

**5. Download MP3D scenes into** `autonomy/src`

Habitat defaults to `${AUTOSIM_SCENE_ROOT:-/workspace/autonomy/src}/<id>/<id>.glb`. Put Matterport3D rooms next to the repo (not inside `src/autonomy/`):

```text
autonomy/src/
  autonomy/                 # this git tree
  17DRP5sb8fy/17DRP5sb8fy.glb
  17DRP5sb8fy/17DRP5sb8fy_semantic.ply   # optional, for /overall/map
```

Request the dataset from [Matterport3D](https://niessner.github.io/Matterport/), then copy a scene folder onto the host `autonomy/src/` (same path as `/workspace/autonomy/src` in the container).

```bash
# inside SpaceHero
SCENE=17DRP5sb8fy ROBOT=unitree_go2 SENSORS=basic \
  src/autonomy/autosim/scripts/run.sh sim
```

Registered scene ids: `17DRP5sb8fy`, `29hnd4uzFmX`, `2azQ1b91cZZ`, `S9hNv5qa7GM`, `jtcxE69GiFV`, `kEZ7cmS4wCh`, `mJXqzFtmKg4`, `q9vSo1VnCiC`, `vyrNrziPKCB`, `zsNo4HB9uLZ`. Empty studio (no GLB): `SCENE=empty`. Override the root with `AUTOSIM_SCENE_ROOT`.

## Standalone components

You do not need to adopt the full robot stack to use Autonomy's core infrastructure. Three packages are designed to be built and consumed independently:

| Component | What you get standalone | Entry point |
|-----------|-------------------------|-------------|
| **[autolink](autolink/README.md)** | Zero-ROS local-first IPC (INTRA / SHM / optional FastDDS), Pub/Sub, Service, Action, Parameter, C++/Python API & CLI | `cmake -S autolink -B build/autolink` |
| **[autoviz](autoviz/README.md)** | Cross-platform (Linux / macOS / Windows) Qt6 + Ogre 3D robot visualizer with remote WebSocket Bridge | `cmake -S autoviz -B build/autoviz` |
| **[autoloop](autoloop/README.md)** | Edge-to-cloud data closed loop (MCAP recorder, Fail-Closed safety latch, LeRobot v2.1 converter, Ed25519 OTA) | `cmake -S autoloop -B build/autoloop` |

See the [Standalone Components Guide](docs/STANDALONE_COMPONENTS.md) for minimal install and usage recipes.

## Guides

| Package | Guide |
|---------|--------|
| autolink | [README](autolink/README.md) · [IPC](docs/source/04_autolink/00_guide.md) |
| automsgs | [README](automsgs/README.md) |
| autodriver | [README](autodriver/README.md) |
| automanip | [README](automanip/README.md) |
| autosim | [README](autosim/README.md) |
| autoviz | [README](autoviz/README.md) |
| autoloop | [README](autoloop/README.md) |
| ansible | [README](ansible/README.md) |

| Core | Guide |
|------|--------|
| task | [README](autonomy/task/README.md) · [Navigator](docs/source/03_autonomy/task/00_guide.md) |
| localization | [README](autonomy/localization/README.md) |
| perception | [README](autonomy/perception/README.md) |
| map | [Map](docs/source/03_autonomy/map/00_guide.md) |
| planning | [Planning](docs/source/03_autonomy/planning/00_guide.md) |
| control | [Control](docs/source/03_autonomy/control/00_guide.md) |
| bridge | [README](autonomy/bridge/README.md) |
| system | [README](autonomy/system/README.md) |

[Install](docs/source/01_Build/00_guide.md) ·
[Run](docs/source/02_Run/00_guide.md) ·
[Architecture](docs/source/00_Start/02_architecture.md) ·
[Datasets](docs/source/07_autosim/10_dataset.md) ·
[FAQs](docs/source/12_FAQ/00_guide.md) ·
[CMake](cmake/README.md) ·
[Docs](https://autonomy.readthedocs.io/en/latest/index.html)

---

## License & Governance

- **License:** Autonomy core is licensed under [Apache-2.0](LICENSE). Optional ORB-SLAM3-derived visual SLAM components (`autonomy/localization/atlas` and Argus's visual frontend) retain upstream **GPLv3** and are **disabled by default** (`-DAUTONOMY_ENABLE_GPL_SLAM=OFF`). Full provenance and dependency details are documented in [THIRD_PARTY.md](THIRD_PARTY.md).
- **Contributing:** See [CONTRIBUTING.md](CONTRIBUTING.md) for build/test instructions, Conventional Commits rules, and the binary-asset policy (`scripts/manage_large_assets.py`).
- **Security:** See [SECURITY.md](SECURITY.md) for responsible vulnerability disclosure.

Inspired by Autoware · Cartographer · Navigation2 · ROS 2 · BehaviorTree.CPP · MoveIt · Apollo Cyber RT · Arena-Rosnav.

*Autonomy — modular, observable, deployable robot intelligence*
