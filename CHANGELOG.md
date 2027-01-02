# Changelog

All notable changes to **Autonomy** are documented in this file.
Format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and [Semantic Versioning](https://semver.org/). Historical ROS-style entries remain in [CHANGELOG.rst](CHANGELOG.rst).

---

## [Unreleased]

---

## [0.6.0] - 2026-12-31

### Added
- **Full-stack CI coverage:** all 13 Apache-2.0 core `autonomy/` domains and all companion projects (`autoloop`, `autodriver`, `automanip`, `autoviz`) are now built and tested in CI.
  - `CI`: new `Navigation Stack (Map / Planning / Control / Perception)` job.
  - `Companions CI`: new `Localization Stack (Apache-2.0, No GPL)` and `Task, BehaviorTree & System Stack` (BehaviorTree.CPP 4.7.2, 39 CTests) jobs.
- [scripts/run_ctest_annotated.py](scripts/run_ctest_annotated.py): runs CTest with JUnit output, emits GitHub Actions error annotations and captures `gdb` backtraces on crashes.

### Fixed
- `autonomy/sensor`: argument-order use-after-move UB in `SensorCollator` and `Make*Data()` helpers (crash on GCC 13); idempotent `Flush()`; signed overflow in `TimeFromHeader`.
- `autonomy/control`: restored stale-feedback rejection in `NativeSplineTracker::ValidateFeedback`.
- `autonomy/planning` (FAR planner): null `odometry_node_` dereference, missing traversability update in `Scheduler::UpdateGraph`, empty-cloud PCL 1.14 KdTree crashes, `RouteEncoder::Encode` `attempted`/zero-length route handling, synthetic border ring overwriting valid cells, narrow-door grid fallback.
- `autonomy/task` tests: float tolerance in `route_lookahead_selector`, `motion_dispatch` cancellation contract, input-prefix poll window on slow runners.
- Build hygiene: out-of-source builds no longer rewrite `version.json` in the source tree; removed 19 unused protobuf imports (0 `protoc` warnings).
- CI robustness: bounded, retried, non-interactive `apt-get` in `Companions CI`.

### Changed
- Project version aligned to `0.6.0` (`CMakeLists.txt`, `version.json`).

## [0.5.0] - earlier

### Added
- **GPLv3 visual SLAM isolation (`AUTONOMY_ENABLE_GPL_SLAM=OFF` by default):**
  - Default CMake builds exclude ORB-SLAM3-derived `autonomy/localization/atlas` and `argus` visual SLAM (`ARGUS_BUILD_VISUAL_SLAM=OFF`), keeping compiled core artifacts Apache-2.0 clean and removing the hard `FBow` dependency from default builds.
  - Added [THIRD_PARTY.md](THIRD_PARTY.md) documenting all third-party origins, licenses, and build-time isolation boundaries.
- **CI/CD & Release automation:**
  - [.github/workflows/ci.yml](.github/workflows/ci.yml): repository hygiene & GPLv3 boundary gate, Python `autosim` & `benchmark` (3.10/3.12 + wheel `twine check`), `autonomy-minimal` C++20 build & 36+ CTest suites + external downstream `find_package(automsgs)`/`find_package(Autolink)` consumer verification, C++20 ASan+UBSan sanitizer regression, standalone `autoloop` C++20 build & `ctest`, and PR-diff `cppcheck` + incremental `clang-tidy` static analysis.
  - [.github/workflows/companions.yml](.github/workflows/companions.yml): optional C++20/17 companion CI matrix covering `autodriver` (21 HAL unit tests including dynamic plugin loading), `automanip` (planning stack tests), and headless `autoviz` (Ogre 1.12.10 + 15 core tests + 12 Qt6 widget QtTest suites).
  - [.github/workflows/ansible.yml](.github/workflows/ansible.yml): green Ansible lint + 4-way Ubuntu 22.04/24.04 × `build`/`services` Molecule container matrix.
  - [.github/workflows/docker-fullstack.yml](.github/workflows/docker-fullstack.yml): full-stack Apache-2.0 Docker build/test and headless `autosim` + `benchmark` end-to-end smoke checks.
  - [.github/workflows/release.yml](.github/workflows/release.yml): automated Python wheels (`autosim`, `autonomy-benchmark`), cross-platform `autoviz` macOS/Linux bundles with `SHA256SUMS.txt`, and opt-in PyPI Trusted Publishing.
  - [.github/workflows/community-sync.yml](.github/workflows/community-sync.yml) & [.github/labels.yml](.github/labels.yml): one-click idempotent sync for 18 community labels and release milestones.
- **Open-source governance & developer experience:**
  - Added [CONTRIBUTING.md](CONTRIBUTING.md), [SECURITY.md](SECURITY.md), [CODE_OF_CONDUCT.md](CODE_OF_CONDUCT.md), [ROADMAP.md](ROADMAP.md), [docs/QUICKSTART_EN.md](docs/QUICKSTART_EN.md), [docs/RELEASING.md](docs/RELEASING.md), [.mailmap](.mailmap), [.clang-tidy](.clang-tidy), [.editorconfig](.editorconfig), [.github/dependabot.yml](.github/dependabot.yml), PR/Issue templates, and [docs/STANDALONE_COMPONENTS.md](docs/STANDALONE_COMPONENTS.md).
  - Added [scripts/check_repo_hygiene.py](scripts/check_repo_hygiene.py), [scripts/check_commit_msg.py](scripts/check_commit_msg.py), [scripts/run_clang_tidy.sh](scripts/run_clang_tidy.sh), [scripts/manage_large_assets.py](scripts/manage_large_assets.py), and [scripts/large_assets_manifest.json](scripts/large_assets_manifest.json).
- **Expanded C++20 unit test coverage:**
  - Wired 36+ core CTest suites across `autonomy/common`, `autonomy/transform`, `autonomy/vehicle`, `autonomy/audio`, and `autonomy/prediction`, plus `OrderedMultiQueue` regression tests in `autonomy/sensor`.

### Changed
- Standardized **CMake / `autocmake`** (`CMakePresets.json` & `scripts/build_autonomy_autocmake.sh`) as the primary build system and marked legacy Bazel files (`BUILD.bazel`, `MODULE.bazel`) deprecated.
- Updated root and sub-package `package.xml` manifests to `https://github.com/quandy2020/autonomy`.
- Marked large perception test fixtures/models as `OPTIONAL` in CMake install rules and added `manage_large_assets.py fetch` instructions to `GTEST_SKIP()` messages.

### Fixed
- Replaced C++20-removed `std::result_of` with `std::invoke_result_t` across `autonomy/bridge`, `automanip/bolza`, and `autolink` headers, plus glog 0.7+ `google::LogSeverity` cast and header compiler warnings in `autolink`.
- Fixed broken links in `README.md` and `autocmake/README.md`, and resolved remaining `docs/tools/doc_lint.py` issues in `03_autonomy/planning/` (253/253 clean).

### Removed
- Untracked `.superpowers/` runtime state files (`.pid`, `.last-token`, `.last-port`).
- Removed **131.5 MB** of unreferenced/duplicate binary assets (`matterport_pointcloud.ply`, duplicate `conf/atlas/orb_vocab.fbow`, `argus_mid25.mp4`) and 19 duplicate nested Franka mesh files (`franka/meshes/meshes/`).

---

---

## [0.4.0] - 2026-11-13

- Refreshed top-level README, architecture docs, and lightweight media assets.
- Bumped umbrella version to `0.4.0` and added ignore rules for large control policy checkpoints.
- See [CHANGELOG.rst](CHANGELOG.rst) for earlier releases (`0.3.0`, `0.2.0`, `0.1.1`).
