"""Workspace discovery for the recommended run.py entry point."""

import importlib.util
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def _run_module():
    path = ROOT / "scripts" / "run.py"
    spec = importlib.util.spec_from_file_location("autosim_run_script", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_workspace_root_finds_legacy_colcon_install(tmp_path, monkeypatch):
    ws = tmp_path / "ws"
    package = ws / "src" / "autonomy"
    (package / "autosim").mkdir(parents=True)
    (ws / "install" / "autonomy" / "python" / "autolink").mkdir(parents=True)
    module = _run_module()
    monkeypatch.setattr(module, "AUTONOMY", package)
    monkeypatch.delenv("AUTONOMY_ROOT", raising=False)
    assert module._workspace_root() == ws


def test_workspace_root_keeps_flat_tree(tmp_path, monkeypatch):
    repo = tmp_path / "repo"
    (repo / "autosim").mkdir(parents=True)
    (repo / "install" / "autonomy" / "python" / "autolink").mkdir(parents=True)
    module = _run_module()
    monkeypatch.setattr(module, "AUTONOMY", repo)
    monkeypatch.delenv("AUTONOMY_ROOT", raising=False)
    assert module._workspace_root() == repo
