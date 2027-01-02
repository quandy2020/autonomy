# Autonomy Release Runbook

This runbook covers cutting a tagged release (`vX.Y.Z`), publishing Python packages and container images, hosting external binary assets, and running the one-time repository history slimming maintenance window.

---

## 1. Pre-Release Checklist

Verify all gates are green on the target release branch (`master`, `develop`, or `stable`):

1. **GitHub Actions**
   - `CI` — Hygiene + GPLv3 gate, `autosim` & `benchmark` (Python 3.10/3.12 + wheel check), `C++20 Core Minimal` (`find_package` consumer check), `C++20 Core Sanitizers (ASan+UBSan)`, `C++20 Autoloop Standalone`.
   - `docs` — 0 Sphinx warnings, numbering & doc lint clean.
   - `Ansible` — `lint` + Ubuntu 22.04/24.04 Molecule matrix clean.
   - `Companions CI` — `autodriver`, `automanip`, and headless `autoviz` clean.
2. **Version alignment**
   - Root `CMakeLists.txt` (`project(autonomy VERSION X.Y.Z)`)
   - `autosim/pyproject.toml` and `benchmark/pyproject.toml`
   - `CHANGELOG.md` updated with release date and highlights.
3. **Community labels & milestone (one-time per milestone)**
   - In GitHub Actions, trigger **Community · Sync Labels & Milestones** (`.github/workflows/community-sync.yml`) with `milestone_title=v0.6.0`.

---

## 2. Configure PyPI Trusted Publishing (One-Time Setup)

Before pushing a release tag if you want `.github/workflows/release.yml` to publish wheels automatically:

1. In PyPI → **Account Settings → Publishing → Add a new pending publisher**:
   - **PyPI Project Name**: `autosim` (and a second entry for `autonomy-benchmark`)
   - **Owner**: `quandy2020`
   - **Repository name**: `autonomy`
   - **Workflow name**: `release.yml`
   - **Environment name**: *(leave empty unless you bind a GitHub Environment in `release.yml`)*
2. In GitHub → **Settings → Actions → General → Workflow permissions**, confirm `GITHUB_TOKEN` has read/write permissions for releases and packages (GHCR).

---

## 3. Cut & Push the Release Tag

```bash
# 1. Local final hygiene check
python3 scripts/check_repo_hygiene.py

# 2. Create annotated tag and push
git tag -a v0.6.0 -m "Release v0.6.0 — Open-Source Readiness & Modular Core"
git push origin v0.6.0
```

Pushing `v*` automatically triggers `.github/workflows/release.yml`, which:
- Verifies repository hygiene & GPLv3 isolation,
- Builds and validates `autosim` and `autonomy-benchmark` sdist/wheel artifacts (`twine check`),
- Builds Linux `autoviz` release bundle & Debian package,
- Publishes a GitHub Release with SHA-256 checksums and generated release notes.

---

## 4. Publish Full-Stack Docker Image to GHCR

Trigger `.github/workflows/docker-fullstack.yml` via GitHub Actions **Run workflow** (with `push_image=true`) to build and push `ghcr.io/quandy2020/autonomy-fullstack:<tag>`.

---

## 5. Externalize Large Binary Assets & Slim Git History (Maintenance Window)

The 13 legacy ≥ 5 MiB binary files are cataloged with verified SHA-256 digests in `scripts/large_assets_manifest.json`.

### Step A — Bundle & Upload to GitHub Release `assets-v0.6.0`

**Option 1 (Recommended — One Click in GitHub Actions):**
In GitHub Actions, run **Assets · Publish Large Binaries** (`.github/workflows/assets-publish.yml`) with the default tag `assets-v0.6.0`. It verifies all 13 SHA-256 digests, bundles the assets + `SHA256SUMS.txt`, and publishes the release using `GITHUB_TOKEN`.

**Option 2 (Local CLI):**

```bash
# 1. Verify current working tree assets against manifest SHA-256 digests
python3 scripts/manage_large_assets.py verify

# 2. Package assets into dist/assets-v0.6.0/
python3 scripts/manage_large_assets.py export-bundle --out dist/assets-v0.6.0

# 3. Create GitHub Release and upload all bundled files (requires gh auth login)
gh release create assets-v0.6.0 dist/assets-v0.6.0/* \
  --title "Autonomy Large Binary Assets (v0.6.0)" \
  --notes "External binary weights, SLAM vocabularies, and fixtures indexed by scripts/large_assets_manifest.json."
```

Downstream users and CI can then fetch assets on demand via:

```bash
python3 scripts/manage_large_assets.py fetch
```

### Step B — Rewrite History with `git filter-repo` (Coordinated Force-Push)

> **Warning:** Rewriting git history changes commit SHAs and requires all contributors to re-clone or rebase onto the rewritten branches. Announce a maintenance window first.

```bash
# Work on a fresh mirror clone
git clone --mirror https://github.com/quandy2020/autonomy.git autonomy-slim.git
cd autonomy-slim.git

# Strip blobs >= 5 MiB from history (preserving recent tips if needed)
git filter-repo --strip-blobs-bigger-than 5M

# Inspect new repository size before force-pushing
du -sh .
git push --force --all
git push --force --tags
```
