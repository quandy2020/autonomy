# Copyright 2026 The Openbot Authors (duyongquan)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Robot provenance manifests match the files on disk."""

from __future__ import annotations

import importlib.util
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]


def _asset_module():
    path = ROOT / "scripts" / "check_robot_assets.py"
    spec = importlib.util.spec_from_file_location("autosim_check_robot_assets", path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def _manifest(folder: Path, **overrides) -> None:
    data = {
        "repository": "https://example.com/robot.git",
        "revision": "0123456789abcdef0123456789abcdef01234567",
        "files": {},
    }
    data.update(overrides)
    (folder / "source.json").write_text(json.dumps(data), encoding="utf-8")


def test_shipped_assets_audit_without_errors():
    """Committed robots hash to their manifest and draw all meshes."""
    if not any((ROOT / "robot").glob("*/source.json")):
        pytest.skip("robot assets are not part of this checkout")
    findings = _asset_module().audit(ROOT)
    errors = [f"{finding.profile}: {finding.message}" for finding in findings if finding.level == "error"]
    assert errors == []


def test_missing_asset_file_is_an_error(tmp_path):
    """A manifest entry without a file leaves an invisible link."""
    folder = tmp_path / "robot" / "demo"
    folder.mkdir(parents=True)
    _manifest(folder, files={"meshes/demo.stl": {"sha256": "0" * 64, "format": "stl"}})
    messages = [
        finding.message for finding in _asset_module().audit_robot(folder)
    ]
    assert "missing file: meshes/demo.stl" in messages


def test_hash_mismatch_is_an_error(tmp_path):
    """Editing a downloaded mesh without updating the manifest is caught."""
    folder = tmp_path / "robot" / "demo"
    (folder / "meshes").mkdir(parents=True)
    (folder / "meshes" / "demo.stl").write_bytes(b"solid demo\n")
    _manifest(folder, files={"meshes/demo.stl": {"sha256": "0" * 64, "format": "stl"}})
    messages = [
        finding.message for finding in _asset_module().audit_robot(folder)
    ]
    assert "meshes/demo.stl: sha256 mismatch" in messages


def test_matching_hash_is_accepted(tmp_path):
    """A faithful manifest produces no hash finding."""
    folder = tmp_path / "robot" / "demo"
    (folder / "meshes").mkdir(parents=True)
    mesh = folder / "meshes" / "demo.stl"
    mesh.write_bytes(b"solid demo\n")
    module = _asset_module()
    _manifest(folder, files={"meshes/demo.stl": {"sha256": module.sha256(mesh), "format": "stl"}})
    messages = [
        finding.message for finding in module.audit_robot(folder)
    ]
    assert not [message for message in messages if "sha256" in message]


def test_urdf_mesh_missing_from_manifest_is_an_error(tmp_path):
    """A mesh referenced by the URDF must be traceable to upstream."""
    folder = tmp_path / "robot" / "demo"
    (folder / "meshes").mkdir(parents=True)
    (folder / "meshes" / "demo.stl").write_bytes(b"solid demo\n")
    (folder / "demo.urdf").write_text(
        "<robot name=\"demo\"><link name=\"base\"><visual><geometry>"
        "<mesh filename=\"meshes/demo.stl\"/></geometry></visual></link></robot>\n",
        encoding="utf-8",
    )
    _manifest(folder, files={})
    messages = [
        finding.message for finding in _asset_module().audit_robot(folder)
    ]
    assert "URDF mesh not in manifest: meshes/demo.stl" in messages
