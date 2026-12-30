# Standalone Components Guide

Autonomy is organized as a modular monorepo, but you do **not** need to build or adopt the entire 1M+ LOC robot stack to benefit from its infrastructure. Three flagship packages can be built and adopted independently with **zero ROS 2 runtime dependencies** under Apache-2.0.

---

## 1. `autolink` — Lightweight Local-First Robotics IPC

**Best for:** Teams that want ROS 2-style Pub/Sub, Service, Action, Parameter, record/replay, and CLI tooling without pulling in the full ROS 2 / DDS stack.

- **Transports:** Zero-copy intra-process (`INTRA`), shared memory (`SHM`), optional FastDDS (`RTPS`) for multi-host topics.
- **Languages:** C++20 and Python bindings, plus unified `autolink` CLI (`autolink doctor`, `autolink channel echo`, `autolink param list`).

### Build & Try Standalone

```bash
git clone --depth 1 https://github.com/quandy2020/autolink.git
cd autolink
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"
ctest --test-dir build --output-on-failure
```

Consume from your own CMake project:

```cmake
find_package(Autolink REQUIRED)
target_link_libraries(my_robot_node PRIVATE Autolink::Autolink)
```

More details: [autolink/README.md](../autolink/README.md).

---

## 2. `autoviz` — Cross-Platform Native 3D Robot Visualizer

**Best for:** Engineers who want an RViz2-like native desktop 3D visualizer on **Linux, macOS, and Windows** with remote WebSocket streaming (no ROS 2 installation on the operator laptop).

- **Stack:** Qt 6 + Ogre 1.x (auto-vendored), direct Autolink or remote `autolink_bridge` (`ws://` / `wss://`).
- **Highlights:** Remote URDF/mesh download (`asset://` / `package://`), live channel graph, rate-limited topic diagnostics, remote parameter editor, and service invocation.

### Build Standalone (Linux / macOS)

```bash
# Requires Autolink + AutoMsgs installed (or built via root CMake)
# On macOS: pass -DCMAKE_PREFIX_PATH="$(brew --prefix qt@6)"
cmake -S autoviz -B build/autoviz -DCMAKE_BUILD_TYPE=Release
cmake --build build/autoviz --target autoviz_app -j"$(nproc)"

# Connect to a remote robot running autolink_bridge:
./build/autoviz/bin/autoviz --bridge-url wss://robot.example:8765/ --bridge-token-file /path/to/token
```

More details: [autoviz/README.md](../autoviz/README.md).

---

## 3. `autoloop` — Edge-to-Cloud Robot Data Closed Loop

**Best for:** Teams building autonomous navigation or embodied AI / policy-learning fleets that need non-intrusive data capture, deterministic replay, LeRobot datasets, and safe OTA rollout.

- **Edge (`libautoloop_robot.so`, `autoloop.recorder`):** Lock-free SPSC bypass recording, P0–P3 triggers, Zstd MCAP, disk guard, and an **isolated Fail-Closed `SafetyMonitor` process** (`SafetyLatch` + SHA-256 hash chain + `/dev/watchdog`).
- **Cloud (`libautoloop_cloud.so`, `autoloop.convert`):** Privacy gate, causal alignment to **LeRobot v2.1 + MP4**, SQLite WAL governance, closed-loop regression gating, and **Ed25519-signed** canary OTA.

### Build & Test Standalone

```bash
cmake -S autoloop -B build/autoloop -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON
cmake --build build/autoloop -j"$(nproc)"
ctest --test-dir build/autoloop --output-on-failure -j"$(nproc)"
```

More details: [autoloop/README.md](../autoloop/README.md).
