# Third-Party Licenses & Provenance

Autonomy itself is licensed under the **Apache License 2.0** ([LICENSE](LICENSE)).
Because this monorepo integrates and adapts multiple robotics libraries, this document records the upstream origins, licenses, and build-time isolation boundaries for third-party and derived components.

---

## 1. Opt-In GPLv3 Components (Disabled by Default)

The default CMake build (`-DAUTONOMY_ENABLE_GPL_SLAM=OFF`) **excludes all GPLv3 source code** so that compiled artifacts remain under Apache-2.0 / BSD / MIT / MPL-2.0 permissive terms.

| Component | Path | Upstream Origin | License | CMake Flag (Default) |
| :--- | :--- | :--- | :--- | :--- |
| **Atlas Visual SLAM** | `autonomy/localization/atlas/` | Derived from [ORB-SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3) | **GPLv3** | `AUTONOMY_BUILD_ATLAS` (`OFF`, follows `AUTONOMY_ENABLE_GPL_SLAM`) |
| **Argus Visual ORB Frontend** | `autonomy/localization/argus/argus/frontend/visual/` & `autonomy/localization/argus/thirdparty/orb_slam3/` | Derived from [ORB-SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3) | **GPLv3** | `ARGUS_BUILD_VISUAL_SLAM` (`OFF`, follows `AUTONOMY_ENABLE_GPL_SLAM`) |

> **Important:** If you configure CMake with `-DAUTONOMY_ENABLE_GPL_SLAM=ON` (or enable `AUTONOMY_BUILD_ATLAS=ON` / `ARGUS_BUILD_VISUAL_SLAM=ON`), the resulting `autonomy_localization` library and `autonomy.localization` binary link GPLv3 code and must be distributed in accordance with the terms of the **GNU General Public License v3.0**.

---

## 2. Permissive Integrated & Adapted Components

| Component / Submodule | Path | Upstream / Inspiration | License |
| :--- | :--- | :--- | :--- |
| **Autolink** | `autolink/` (submodule) | Inspired by / adapted from Apollo Cyber RT | Apache-2.0 |
| **Cartographer** | `autonomy/localization/cartographer/` | [cartographer-project/cartographer](https://github.com/cartographer-project/cartographer) | Apache-2.0 |
| **Navigation Stack** | `autonomy/planning/`, `autonomy/control/`, `autonomy/map/`, `autonomy/task/` | Architecture inspired by Navigation2, Fields2Cover, FAR/TARE Planner, BehaviorTree.CPP | Apache-2.0 / BSD-3-Clause |
| **Autoviz** | `autoviz/` | ROS-free Qt6 + Ogre visualization inspired by RViz2 | Apache-2.0 / BSD-3-Clause |
| **Automanip & Bolza** | `automanip/`, `automanip/bolza/` | Planning architecture inspired by MoveIt; OCP solvers retain upstream BSD headers (`automanip/bolza/solver_license.txt`) | Apache-2.0 / BSD-3-Clause |
| **Benchmark** | `benchmark/` | Task & evaluation taxonomy inspired by Arena-Rosnav; bundles local BicMap frontend | Apache-2.0 / MIT |
| **fkYAML** | `autolink/thirdparty/fkYAML/` | [fktn-k/fkYAML](https://github.com/fktn-k/fkYAML) | MIT |
| **CLI11** | `autolink/thirdparty/CLI11/` | [CLIUtils/CLI11](https://github.com/CLIUtils/CLI11) | BSD-3-Clause |
| **GTSAM** | `autonomy/localization/argus/thirdparty/gtsam` (submodule) | [borglab/gtsam](https://github.com/borglab/gtsam) | BSD-3-Clause |
| **3d_bbs** | `autonomy/localization/argus/thirdparty/3d_bbs` (submodule) | [KOKIAOKI/3d_bbs](https://github.com/KOKIAOKI/3d_bbs) | BSD-2-Clause |
| **Coal** | `automanip/bolza/thirdparty/coal` (submodule) | [coal-library/coal](https://github.com/coal-library/coal) | BSD-3-Clause |
| **HPIPM** | `automanip/bolza/thirdparty/hpipm` (submodule) | [giaf/hpipm](https://github.com/giaf/hpipm) | BSD-2-Clause |
| **MCAP** | `autoloop/thirdparty/mcap` (submodule) | [foxglove/mcap](https://github.com/foxglove/mcap) | MIT |
| **CivetWeb** | `autoloop/thirdparty/civetweb` (submodule) | [civetweb/civetweb](https://github.com/civetweb/civetweb) | MIT |

---

## 3. Compliance Verification

Repository CI enforces the GPLv3 isolation boundary on every pull request via:

```bash
python3 scripts/check_repo_hygiene.py
```

This verifies that:
1. `AUTONOMY_ENABLE_GPL_SLAM` and `ARGUS_BUILD_VISUAL_SLAM` default to `OFF`.
2. No GPL/LGPL/AGPL source files exist outside the designated opt-in visual SLAM directories.
