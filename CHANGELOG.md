# Changelog

All notable changes to **Autonomy** are documented in this file.
Format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and [Semantic Versioning](https://semver.org/). Historical ROS-style entries remain in [CHANGELOG.rst](CHANGELOG.rst).

---

## [Unreleased]

### Added
- **GPLv3 visual SLAM isolation (`AUTONOMY_ENABLE_GPL_SLAM=OFF` by default):**
  - Default CMake builds exclude ORB-SLAM3-derived `autonomy/localization/atlas` and `argus` visual SLAM (`ARGUS_BUILD_VISUAL_SLAM=OFF`), keeping compiled core artifacts Apache-2.0 clean and removing the hard `FBow` dependency from default builds.
  - Added [THIRD_PARTY.md](THIRD_PARTY.md) documenting all third-party origins, licenses, and build-time isolation boundaries.
- **CI/CD & Release automation:**
  - [.github/workflows/ci.yml](.github/workflows/ci.yml): repository hygiene & GPLv3 boundary gate, Python `autosim` & `benchmark` test matrices, `autonomy-minimal` C++20 build & `ctest`, standalone `autoloop` C++20 build & `ctest`, and PR-diff `cppcheck` static analysis.
  - [.github/workflows/fullstack-docker.yml](.github/workflows/fullstack-docker.yml): full-stack Apache-2.0 Docker build/test and headless `autosim` + `benchmark` end-to-end smoke checks.
  - [.github/workflows/release.yml](.github/workflows/release.yml): automated Python wheels (`autosim`, `autonomy-benchmark`), cross-platform `autoviz` macOS/Linux bundles with `SHA256SUMS.txt`, and opt-in PyPI Trusted Publishing.
- **Open-source governance & developer experience:**
  - Added [CONTRIBUTING.md](CONTRIBUTING.md), [SECURITY.md](SECURITY.md), [CODE_OF_CONDUCT.md](CODE_OF_CONDUCT.md), [.mailmap](.mailmap), [.clang-tidy](.clang-tidy), [.editorconfig](.editorconfig), [.github/dependabot.yml](.github/dependabot.yml), PR/Issue templates, and [docs/STANDALONE_COMPONENTS.md](docs/STANDALONE_COMPONENTS.md).
  - Added [scripts/check_repo_hygiene.py](scripts/check_repo_hygiene.py), [scripts/check_commit_msg.py](scripts/check_commit_msg.py), [scripts/manage_large_assets.py](scripts/manage_large_assets.py), and [scripts/large_assets_manifest.json](scripts/large_assets_manifest.json).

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

## [0.4.0] - 2026-11-13

- Refreshed top-level README, architecture docs, and lightweight media assets.
- Bumped umbrella version to `0.4.0` and added ignore rules for large control policy checkpoints.
- See [CHANGELOG.rst](CHANGELOG.rst) for earlier releases (`0.3.0`, `0.2.0`, `0.1.1`).
