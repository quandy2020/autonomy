# Autonomy Quickstart (English)

A concise, self-contained guide to cloning, building, testing, and consuming **Autonomy** on Ubuntu 24.04 (Linux x86_64 / ARM64) or macOS (Apple Silicon).

> For full Chinese documentation, see [Read the Docs](https://autonomy.readthedocs.io/en/latest/index.html). For standalone sub-package build instructions, see [docs/STANDALONE_COMPONENTS.md](STANDALONE_COMPONENTS.md).

---

## 1. Clone the Repository

```bash
git clone https://github.com/quandy2020/autonomy.git
cd autonomy
git submodule update --init --recursive autolink
```

If you also want to build `autoloop`:

```bash
GIT_LFS_SKIP_SMUDGE=1 git submodule update --init \
  autoloop/thirdparty/civetweb autoloop/thirdparty/mcap
```

---

## 2. Build the Permissive Core (Apache-2.0, C++20)

Default builds keep GPLv3 visual SLAM backends disabled (`-DAUTONOMY_ENABLE_GPL_SLAM=OFF`; see [THIRD_PARTY.md](../THIRD_PARTY.md)).

### Ubuntu 24.04 dependencies

```bash
sudo apt-get update && sudo apt-get install -y --no-install-recommends \
  build-essential ccache cmake ninja-build pkg-config \
  libbz2-dev libceres-dev libeigen3-dev libgflags-dev \
  libgmock-dev libgoogle-glog-dev libgtest-dev liblz4-dev \
  libopencv-dev libprotobuf-dev libprotoc-dev libssl-dev \
  nlohmann-json3-dev protobuf-compiler uuid-dev
```

### Configure, build, and test

```bash
cmake --preset autonomy-minimal \
  -DAUTONOMY_ENABLE_GPL_SLAM=OFF \
  -DAUTONOMY_BUILD_MODULES="automsgs;autolink;autonomy/common;autonomy/transform;autonomy/vehicle"
cmake --build --preset autonomy-minimal -j"$(nproc)"
ctest --preset autonomy-minimal --output-on-failure
```

To run the same suite under **AddressSanitizer + UndefinedBehaviorSanitizer**:

```bash
cmake --preset autonomy-minimal -B build/autonomy-sanitizers \
  -DAUTOCMAKE_SANITIZER=ON \
  -DAUTONOMY_ENABLE_GPL_SLAM=OFF \
  -DAUTONOMY_BUILD_MODULES="automsgs;autolink;autonomy/common;autonomy/transform;autonomy/vehicle"
cmake --build build/autonomy-sanitizers -j"$(nproc)"
ASAN_OPTIONS=detect_leaks=0:halt_on_error=1 \
UBSAN_OPTIONS=print_stacktrace=1:halt_on_error=1 \
  ctest --test-dir build/autonomy-sanitizers --output-on-failure
```

---

## 3. Install and Consume via `find_package`

```bash
cmake --install build/autonomy-minimal --prefix /opt/autonomy
```

In an external CMake project:

```cmake
cmake_minimum_required(VERSION 3.20)
project(my_robot_app LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)

find_package(automsgs CONFIG REQUIRED)
find_package(Autolink CONFIG REQUIRED)

add_executable(my_app main.cpp)
target_link_libraries(my_app PRIVATE automsgs::automsgs Autolink::Autolink)
```

Configure with `-DCMAKE_PREFIX_PATH=/opt/autonomy`.

---

## 4. Python Simulation & Evaluation Suites (`autosim` & `benchmark`)

### `autosim`

```bash
pip install -e "autosim[dev]"
# Generate automsgs Python protobuf stubs (requires protoc)
pytest -q autosim
```

### `benchmark`

```bash
pip install -e "benchmark[dev,dashboard]"
pytest -q benchmark
```

---

## 5. Architecture at a Glance

```text
autodriver (Hardware HAL) ──┐
                            ├──▶ autolink (SHM / RTPS IPC) ◀──▶ autonomy (SLAM, Map, Plan, Control, Task BT)
autosim   (Sim Backends)  ──┘              ▲
                                           │
                      autoviz (Qt6/Ogre 3D) · autoloop (Record/OTA) · benchmark (Eval UI)
```

- **Shared messages**: `automsgs` (Protobuf 3)
- **Middleware**: `autolink` (Node, Channel, Service, Action, Parameter; Linux `epoll` + macOS `kqueue`)
- **Deployment**: `ansible` (verified via Molecule on Ubuntu 22.04 and 24.04)

See [ROADMAP.md](../ROADMAP.md) and [CONTRIBUTING.md](../CONTRIBUTING.md) to get involved.
