# Autonomy Roadmap

This document tracks the public engineering milestones for **Autonomy** (`automsgs`, `autolink`, `autonomy`, `autodriver`, `automanip`, `autosim`, `autoviz`, `autoloop`, `benchmark`, and `ansible`).

> Want to contribute? Check [CONTRIBUTING.md](CONTRIBUTING.md) and look for issues labeled `good first issue` or `help wanted`.

---

## v0.4.0 — Open-Source Readiness & Modular Core (Current)

- [x] **Permissive Apache-2.0 default build**: GPLv3 visual SLAM backends (`atlas` / `argus` ORB-SLAM3) isolated behind `-DAUTONOMY_ENABLE_GPL_SLAM=OFF` with automated CI license boundary gate ([THIRD_PARTY.md](THIRD_PARTY.md)).
- [x] **Green GitHub Actions CI**: `CI` (Hygiene, Python `autosim` + `benchmark` 3.10/3.12, C++20 Core Minimal, C++20 Autoloop Standalone), `docs` (Sphinx 0-warning build + lint), and `Ansible` (lint + 4-way Ubuntu 22.04/24.04 Molecule matrix).
- [x] **Cross-platform C++20**: Verified on Linux GCC 13 (`ubuntu-24.04`) and macOS Apple Clang (`arm64`, `kqueue` poller).
- [x] **Exported CMake packages**: Downstream `find_package(automsgs)` and `find_package(Autolink)` consumer verification in CI.
- [ ] **First tagged release (`v0.4.0`)**: Publish release notes, source archive, and external binary asset checksums ([scripts/large_assets_manifest.json](scripts/large_assets_manifest.json)).

---

## v0.5.0 — Quality, Packaging & Simulation Parity

- [x] **Sanitizer & static analysis gates**: Run C++20 ASan/UBSan sanitizer regression and incremental `cppcheck` + `clang-tidy` on core domains (`common`, `transform`, `vehicle`, `audio`, `autolink`, `autoloop`).
- [ ] **Thin-domain maturation**: Complete implementations and unit tests for `autonomy/prediction`, `autonomy/sensor`, and `autonomy/audio`.
- [ ] **Python & container distribution**: Publish `autosim` and `autonomy-benchmark` wheels to PyPI (via Trusted Publishing) and full-stack runtime images to GHCR.
- [ ] **Git history slimming**: Clean legacy large blobs from repository history in a scheduled maintenance window (`git filter-repo`).

---

## v1.0.0 — Production Fleet Stability

- [ ] **ABI & schema stability guarantees**: Versioned `automsgs` Protobuf compatibility checks and semantic versioning policy across all core libraries.
- [x] **Expanded companion CI**: Optional CI matrix ([`.github/workflows/companions.yml`](.github/workflows/companions.yml)) for `autodriver`, `automanip`, and headless `autoviz` core + widget QtTest suites.
- [ ] **Bilingual documentation**: English Quickstart, architecture, and API guides alongside the existing Chinese developer documentation.

---

## Good First Issue Areas

If you are new to the codebase, these self-contained areas are great starting points:

1. **Unit tests**: Expand GTest coverage in `autonomy/common`, `autonomy/transform`, `autonomy/vehicle`, and `autoloop`.
2. **Compiler warning cleanup**: Eliminate remaining `-Wunused-parameter`, `-Wignored-qualifiers`, and `-Wextra-semi` warnings under `-Wall -Wextra -Wpedantic`.
3. **Python simulators & benchmarks**: Add scenario fixtures and unit tests in `autosim/tests` and `benchmark/tests`.
4. **Documentation**: Translate high-traffic `docs/` guides into English and improve standalone component examples in [docs/STANDALONE_COMPONENTS.md](docs/STANDALONE_COMPONENTS.md).
