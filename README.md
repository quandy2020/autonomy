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

<p align="center">
  <a href="https://www.bilibili.com/video/BV11bsA67EcP/">
    <img src="docs/assets/perception/perception-all-models-autoviz.png" alt="Perception and Full-Stack Visualization in AutoViz" width="100%">
  </a>
  <br>
  <b>End-to-End Perception, Mapping &amp; Navigation in AutoViz</b><br>
  <sub>YOLO · SAM · Monocular/Stereo Depth · 3D Occupancy · Semantic Segmentation · Layered Costmap</sub>
</p>

<table>
  <tr>
    <td align="center" width="50%">
      <a href="https://www.bilibili.com/video/BV1wnWe6cEDX/">
        <img src="docs/assets/navigation/nav-1.png" alt="Navigation in AutoViz" width="100%">
      </a>
      <br>
      <b><a href="https://www.bilibili.com/video/BV1wnWe6cEDX/">▶ Autonomous Navigation</a></b><br>
      <sub>Global planning, layered costmap, and closed-loop <code>cmd_vel</code> control</sub>
    </td>
    <td align="center" width="50%">
      <a href="https://www.bilibili.com/video/BV1ct1hzsEk8/">
        <img src="docs/assets/navigation/nav-3.png" alt="SLAM and Navigation" width="100%">
      </a>
      <br>
      <b><a href="https://www.bilibili.com/video/BV1ct1hzsEk8/">▶ Online SLAM + FollowPath</a></b><br>
      <sub>Concurrent Cartographer mapping and trajectory tracking</sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <a href="https://www.bilibili.com/video/BV1hB1szpEV7/">
        <img src="docs/assets/localization/cartographer-2026-11-27_12-28.png" alt="2D Laser SLAM" width="100%">
      </a>
      <br>
      <b><a href="https://www.bilibili.com/video/BV1hB1szpEV7/">▶ 2D LiDAR SLAM (Cartographer)</a></b><br>
      <sub>Submap scan matching, loop closure, and occupancy grid export</sub>
    </td>
    <td align="center" width="50%">
      <a href="https://www.bilibili.com/video/BV1qzxX62Ef2/">
        <img src="docs/source/03_autonomy/localization/images/fig_atlas_flow.png" alt="Atlas and Argus SLAM" width="100%">
      </a>
      <br>
      <b><a href="https://www.bilibili.com/video/BV1qzxX62Ef2/">▶ Multi-Backend SLAM (Atlas &amp; Argus)</a></b><br>
      <sub>ESIKF LiDAR-inertial odometry, voxel mapping, and opt-in visual SLAM</sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <a href="https://www.bilibili.com/video/BV15XkzzbEw9/">
        <img src="docs/assets/autolink/autolink-cover.png" alt="Autolink IPC vs DDS" width="100%">
      </a>
      <br>
      <b><a href="https://www.bilibili.com/video/BV15XkzzbEw9/">▶ Autolink IPC Benchmark</a></b><br>
      <sub>Zero-copy SHM &amp; intra-process latency/throughput vs DDS</sub>
    </td>
    <td align="center" width="50%">
      <img src="autosim/images/isaac.png" alt="AutoSim with Isaac Sim and AutoViz" width="100%">
      <br>
      <b>AutoSim · Sim-to-Real Parity</b><br>
      <sub>Habitat, Fake, MuJoCo, Gazebo &amp; Isaac Sim on production topics</sub>
    </td>
  </tr>
</table>

---

## Core Capabilities (`autonomy/`)

<p align="center">
  <img src="images/autonomy_stack.png" alt="Autonomy stack architecture" width="96%">
</p>

`autonomy/` is the on-robot intelligence core—structured into five decoupled functional layers that communicate exclusively over `autolink` and `automsgs`:

### 1. Task & Behavior Orchestration — [task](autonomy/task/README.md) · [Guide](docs/source/03_autonomy/task/00_guide.md)
- **BehaviorTree.CPP v4 execution engine** driving mission-level state transitions with typed actions, cancellation, and recovery policies.
- Built-in autonomous workflows: point-to-point navigation, frontier/coverage exploration, automatic docking & charging, person following, voice command dispatch, and operator teleoperation.

### 2. Perception & Scene Understanding — [perception](autonomy/perception/README.md)
- Real-time multi-modal inference pipelines: 2D/3D object detection (YOLO), instance segmentation (SAM), monocular/stereo depth estimation, and multi-object tracking.
- Fuses geometric and semantic observations into 3D occupancy grids and room-level semantic maps for downstream planning and exploration.

### 3. Localization & Mapping — [localization](autonomy/localization/README.md) · [map](docs/source/03_autonomy/map/00_guide.md)
- Multi-backend state estimation maintaining the `map → odom → base_link` transform chain: **Cartographer** (2D/3D LiDAR), **EKF** sensor fusion, and **Argus Voxel-SLAM** (ESIKF); optional **GPLv3** visual SLAM (**Atlas** / **Argus ORB**) is isolated behind `-DAUTONOMY_ENABLE_GPL_SLAM=ON`.
- Unified map representations: 2D/3D occupancy grids, Euclidean Signed Distance Fields (**ESDF**), and layered 2D/3D costmaps.

### 4. Planning & Trajectory Control — [planning](docs/source/03_autonomy/planning/00_guide.md) · [control](docs/source/03_autonomy/control/00_guide.md)
- **Global, topological & coverage planners:** NavFn, Dijkstra, Theta\*, **FAR** (visibility-graph dynamic replanning), **TARE** (hierarchical 3D exploration), and **Fields2Cover** (coverage path generation).
- **Closed-loop trajectory controllers (`cmd_vel`):** **MPPI**, **NMPC**, **Pure Pursuit**, **Graceful**, and **Policy** trackers with feedback staleness guards and kinematic constraints.

### 5. System Runtime & Connectivity — [system](autonomy/system/README.md) · [bridge](autonomy/bridge/README.md)
- **Runtime supervision:** process launcher, health/watchdog monitoring, safety interlocks, and OTA lifecycle hooks.
- **External connectivity & primitives:** gRPC gateway (`bridge`) for mobile/cloud apps, lock-free TF buffer (`transform`), time-ordered multi-sensor collator (`sensor`), `fkYAML` config, and vehicle/audio/prediction abstractions (`common`, `vehicle`, `audio`, `prediction`).

---

## Standalone Infrastructure & Ecosystem

### Standalone Infrastructure

Adopt core infrastructure independently without pulling in the full robot stack ([Standalone Guide](docs/STANDALONE_COMPONENTS.md)):

| Package | Capabilities | CMake Entry |
|---------|--------------|-------------|
| **[autolink](autolink/README.md)** ([IPC](docs/source/04_autolink/00_guide.md)) | Zero-ROS local-first IPC (INTRA / SHM / optional RTPS), C++/Python bindings & CLI | `cmake -S autolink -B build/autolink` |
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
