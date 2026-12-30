# Contributing to Autonomy

Thank you for your interest in contributing to **Autonomy**! This guide documents the build workflow, commit conventions, license rules, and PR checklist.

---

## 1. Build System Policy

- **Primary build system:** CMake (`CMakePresets.json`) and `autocmake` (`scripts/build_autonomy_autocmake.sh`).
- **Python packages:** Standard `pyproject.toml` editable installs (`pip install -e ".[dev]"` in `autosim/` and `benchmark/`).
- **Legacy Bazel files** (`BUILD.bazel`, `MODULE.bazel`, `autonomy.sh`) are deprecated and not maintained for new features.

### Fast local verification

```bash
# 1. Repository hygiene & GPLv3 boundary gate
python3 scripts/check_repo_hygiene.py

# 2. Core C++ minimal build + CTest (Apache-2.0 clean)
cmake --preset autonomy-minimal \
  -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DAUTONOMY_ENABLE_GPL_SLAM=OFF \
  -DAUTONOMY_BUILD_MODULES="automsgs;autolink;autonomy/common;autonomy/transform;autonomy/vehicle;autonomy/audio"
cmake --build --preset autonomy-minimal -j"$(nproc)"
ctest --preset autonomy-minimal --output-on-failure

# 2b. Optional incremental clang-tidy on modified C++ files
./scripts/run_clang_tidy.sh build/autonomy-minimal

# 3. Python tests
(cd autosim && pytest -q)
(cd benchmark && ruff check src tests && pytest -q)

# 4. Docs gate (if you touched docs/)
python3 docs/tools/doc_numbering_check.py docs/source
python3 docs/tools/doc_lint.py docs/source
python3 -m sphinx -W -b html docs/source docs/_build/html
```

---

## 2. Commit Message Convention

We follow **Conventional Commits** so git history stays readable, bisectable, and changelog-ready:

```text
<type>(<optional-scope>): <concise summary>
```

- **Allowed types:** `feat`, `fix`, `docs`, `style`, `refactor`, `perf`, `test`, `build`, `ci`, `chore`, `revert`
- **Examples:**
  - `feat(localization): gate GPLv3 visual SLAM behind AUTONOMY_ENABLE_GPL_SLAM`
  - `fix(autoviz): handle WebSocket reconnect when bridge drops heartbeat`
  - `ci: add core minimal C++ and Python pytest workflows`
- **Avoid vague messages** like `[feat] update` or `wip`.

### Install local pre-commit hooks

```bash
pip install pre-commit
pre-commit install
pre-commit install --hook-type commit-msg
```

This runs `scripts/check_repo_hygiene.py --staged`, `scripts/check_commit_msg.py`, and Ansible lint checks automatically.

---

## 3. License & Third-Party Policy

- All new code contributed to default targets **must be Apache-2.0 compatible** (Apache-2.0, MIT, BSD-2/3-Clause, Zlib, Boost).
- **Do not add GPL, LGPL, or AGPL code** into default-enabled targets. Any copyleft integration must be isolated behind an opt-in CMake flag defaulting to `OFF` and documented in [THIRD_PARTY.md](THIRD_PARTY.md).
- Retain upstream copyright headers when adapting third-party algorithms.

---

## 4. Binary & Large Asset Policy

- Do **not** commit binary files **≥ 5 MiB** (models, point clouds, datasets, bags, videos, `.tar.gz` archives) directly to Git. CI rejects any new ≥ 5 MiB file not registered in `scripts/large_assets_manifest.json`.
- Host large artifacts in GitHub Releases or external storage and wire them through `scripts/manage_large_assets.py`.
- Never commit OS or editor/agent runtime state (`.DS_Store`, `.superpowers/`, `*.pid`, `*.INFO` glog dumps).

---

## 5. Code Style

- **C++20:** Formatted with `.clang-format` (Google style derivatives); prefer explicit headers, RAII, and no ROS runtime dependencies.
- **Python:** Formatted/linted with `ruff` (see `benchmark/pyproject.toml`).
- **Docs:** Follow `docs/source/STYLE.md`; zero Sphinx warnings (`sphinx -W`).
