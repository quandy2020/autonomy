<div align="center">

# Autonomy

**Open-Source, Modular C++20 Autonomy Stack**
*Zero ROS Runtime · Unified IPC & Protobuf Schemas · Sim-to-Real Ready*

[![CI](https://github.com/quandy2020/autonomy/actions/workflows/ci.yml/badge.svg)](https://github.com/quandy2020/autonomy/actions/workflows/ci.yml)
[![Companions & Stacks CI](https://github.com/quandy2020/autonomy/actions/workflows/companions.yml/badge.svg)](https://github.com/quandy2020/autonomy/actions/workflows/companions.yml)
[![Docs](https://github.com/quandy2020/autonomy/actions/workflows/docs.yml/badge.svg)](https://github.com/quandy2020/autonomy/actions/workflows/docs.yml)
[![Ansible Ops CI](https://github.com/quandy2020/autonomy/actions/workflows/ansible.yml/badge.svg)](https://github.com/quandy2020/autonomy/actions/workflows/ansible.yml)
[![Version](https://img.shields.io/badge/version-0.6.0-2563EB)](version.json)
[![License](https://img.shields.io/badge/license-Apache--2.0-0891B2)](LICENSE)

[Documentation](https://autonomy.readthedocs.io/en/latest/index.html) · [Quickstart](docs/QUICKSTART_EN.md) · [Architecture](docs/source/00_Start/02_architecture.md) · [Standalone Components](docs/STANDALONE_COMPONENTS.md) · [Roadmap](ROADMAP.md) · [Contributing](CONTRIBUTING.md)

![Autonomy](images/autonomy-cover-header.png)

</div>

---

## Design Principles

```mermaid
flowchart LR
  subgraph IO["Hardware & Simulation"]
    direction TB
    drv["autodriver (HAL)"]
    sim["AutoSim (Habitat / Isaac / MuJoCo)"]
  end

  bus(["Autolink IPC + automsgs"])

  subgraph CORE["autonomy/ Core Stack"]
    direction TB
    loc["Localization & Map"]
    nav["Planning & Control"]
    bt["BehaviorTree Task"]
    loc --> nav --> bt
  end

  subgraph OPS["Visualization & Data Loop"]
    direction TB
    viz["AutoViz (Qt6 + Ogre)"]
    loop["AutoLoop (MCAP / OTA)"]
  end

  IO <--> bus
  bus <--> CORE
  bus --> OPS
```

1. **Zero-ROS Runtime** — Native C++20 [autolink](autolink/README.md) transport (intra-process, SHM, optional RTPS) with [automsgs](automsgs/README.md) Protobuf contracts for pub/sub, services, actions, and parameters.
2. **Sim-to-Real Parity** — [autodriver](autodriver/README.md) and [autosim](autosim/README.md) publish identical topics and schemas; [autoviz](autoviz/README.md) and [autoloop](autoloop/README.md) attach non-intrusively to the same bus.
3. **Composable & Permissive** — Selective domain builds (`AUTONOMY_BUILD_MODULES`) and standalone infrastructure packages; default builds are strictly Apache-2.0 (`-DAUTONOMY_ENABLE_GPL_SLAM=OFF`).

---

## Showcase

[![Perception & Full-Stack Visualization in AutoViz](docs/assets/perception/perception-all-models-autoviz.png)](https://www.bilibili.com/video/BV11bsA67EcP/)
*Real-time perception, mapping, and navigation in AutoViz (YOLO · SAM · Depth · Occupancy · Semantic · Costmap).*

| Domain | Demos |
|--------|-------|
| **Navigation & SLAM** | [![Navigation](docs/assets/navigation/nav-1.png)](https://www.bilibili.com/video/BV1wnWe6cEDX/) **[▶ AutoViz Nav](https://www.bilibili.com/video/BV1wnWe6cEDX/)** · [![SLAM & Nav](docs/assets/navigation/nav-3.png)](https://www.bilibili.com/video/BV1ct1hzsEk8/) **[▶ SLAM + FollowPath](https://www.bilibili.com/video/BV1ct1hzsEk8/)** |
| **Mapping & Localization** | [![2D Laser SLAM](docs/assets/localization/cartographer-2026-11-27_12-28.png)](https://www.bilibili.com/video/BV1hB1szpEV7/) **[▶ Cartographer 2D](https://www.bilibili.com/video/BV1hB1szpEV7/)** · [![Atlas-SLAM](docs/source/03_autonomy/localization/images/fig_atlas_flow.png)](https://www.bilibili.com/video/BV1qzxX62Ef2/) **[▶ Atlas / Argus SLAM](https://www.bilibili.com/video/BV1qzxX62Ef2/)** |
| **IPC & Simulation** | [![Autolink vs DDS](docs/assets/autolink/autolink-cover.png)](https://www.bilibili.com/video/BV15XkzzbEw9/) **[▶ Autolink vs DDS](https://www.bilibili.com/video/BV15XkzzbEw9/)** · ![Isaac Sim + AutoViz](autosim/images/isaac.png) **AutoSim (Habitat · Fake · Isaac Sim)** |

---

## Architecture

![Autonomy stack: tasks, robot core, automsgs, autolink, and satellite packages](images/autonomy_stack.png)

### Core Domains (`autonomy/`)

| Domain | Scope |
|--------|-------|
| **[task](autonomy/task/README.md)** ([Guide](docs/source/03_autonomy/task/00_guide.md)) | BehaviorTree.CPP v4 orchestration: navigation, exploration, recovery, docking, following, voice, teleop |
| **[perception](autonomy/perception/README.md)** | Object detection, multi-object tracking, depth estimation, 3D occupancy, semantic room segmentation |
| **[localization](autonomy/localization/README.md)** | State estimation & SLAM (`map → odom → base_link`): Cartographer, EKF, Argus Voxel-SLAM; opt-in GPLv3 Atlas / Argus ORB |
| **[map](docs/source/03_autonomy/map/00_guide.md)** | 2D/3D occupancy grids, ESDF, layered costmaps |
| **[planning](docs/source/03_autonomy/planning/00_guide.md)** | Global, topological, and coverage planning: NavFn, Dijkstra, Theta\*, FAR, TARE, Fields2Cover |
| **[control](docs/source/03_autonomy/control/00_guide.md)** | Trajectory tracking (`cmd_vel`): MPPI, NMPC, Pure Pursuit, Graceful, Policy controllers |
| **[system](autonomy/system/README.md)** · **[bridge](autonomy/bridge/README.md)** | Process lifecycle, health/safety supervision, OTA, external gRPC gateway |
| **common · transform · sensor · vehicle** | TF tree, math, `fkYAML`, time-ordered sensor collator, vehicle/audio/prediction primitives |

### Standalone Infrastructure

Consumable independently of the full robot stack ([Guide](docs/STANDALONE_COMPONENTS.md)):

| Package | Capabilities | CMake Entry |
|---------|--------------|-------------|
| **[autolink](autolink/README.md)** ([IPC](docs/source/04_autolink/00_guide.md)) | Local-first IPC (INTRA / SHM / RTPS), C++/Python bindings & CLI | `cmake -S autolink -B build/autolink` |
| **[autoviz](autoviz/README.md)** | Cross-platform (Linux / macOS / Windows) Qt6 + Ogre 3D visualizer & WebSocket bridge | `cmake -S autoviz -B build/autoviz` |
| **[autoloop](autoloop/README.md)** | MCAP recording/replay, fail-closed safety latch, LeRobot v2.1 export, Ed25519 OTA | `cmake -S autoloop -B build/autoloop` |

### Ecosystem Packages

| Package | Scope | License |
|---------|-------|---------|
| **[automsgs](automsgs/README.md)** | Shared Protobuf message, service, and action definitions | Apache-2.0 |
| **[autodriver](autodriver/README.md)** | Sensor & chassis HAL (LiDAR, camera, IMU, `cmd_vel`) | Apache-2.0 |
| **[automanip](automanip/README.md)** | Manipulation kinematics, planning, and Bolza optimal control | Apache-2.0 / BSD |
| **[autosim](autosim/README.md)** | Multi-backend simulation (Habitat · Fake · MuJoCo · Gazebo · Isaac Sim) | Apache-2.0 |
| **[benchmark](benchmark/README.md)** | Navigation evaluation harness and analytics dashboard | Apache-2.0 |
| **[ansible](ansible/README.md)** | Fleet packaging, staged rollout, and Molecule-verified deployment | Apache-2.0 |

---

## License & Governance

- **Licensing:** Core packages are [Apache-2.0](LICENSE). Optional ORB-SLAM3-derived visual SLAM (`autonomy/localization/atlas` and Argus visual frontend) retains upstream **GPLv3** and is disabled by default (`-DAUTONOMY_ENABLE_GPL_SLAM=OFF`). See [THIRD_PARTY.md](THIRD_PARTY.md).
- **Branches & Releases:** `master` (default) · `develop` (integration) · `stable` (release). See [CONTRIBUTING.md](CONTRIBUTING.md) and [docs/RELEASING.md](docs/RELEASING.md).
- **Security:** Private vulnerability disclosure per [SECURITY.md](SECURITY.md).

Inspired by Autoware · Cartographer · Navigation2 · ROS 2 · BehaviorTree.CPP · MoveIt · Apollo Cyber RT · Arena-Rosnav.
