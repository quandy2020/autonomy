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

"""Docs linting: links, fences, and index coverage."""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]


def _docs_module():
    path = ROOT / "scripts" / "check_docs.py"
    spec = importlib.util.spec_from_file_location("autosim_check_docs", path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def test_shipped_docs_are_clean():
    """The committed tree lints clean, images and USD assets included."""
    if not (ROOT / "docs" / "README.md").is_file():
        pytest.skip("autosim/docs migrated into docs/source/07_autosim")
    if not (ROOT / "images").is_dir() or not (ROOT / "usd").is_dir():
        pytest.skip("asset folders are not part of this checkout")
    problems = _docs_module().lint(ROOT)
    assert [problem.render(ROOT) for problem in problems] == []


def test_missing_link_is_reported(tmp_path):
    """A stale relative link fails the lint with its line number."""
    page = tmp_path / "page.md"
    page.write_text("See [other](other.md).\n", encoding="utf-8")
    problems = _docs_module().check_links(page)
    assert [(problem.line, problem.message) for problem in problems] == [
        (1, "missing link target: other.md")
    ]


def test_links_inside_fences_are_ignored(tmp_path):
    """Example links in code blocks are text, not links."""
    page = tmp_path / "page.md"
    page.write_text("```markdown\n[other](other.md)\n```\n", encoding="utf-8")
    assert list(_docs_module().check_links(page)) == []


def test_fence_without_language_is_reported(tmp_path):
    """Fences declare a language so highlighting stays consistent."""
    page = tmp_path / "page.md"
    page.write_text("Text\n\n```\ncode\n```\n", encoding="utf-8")
    messages = [problem.message for problem in _docs_module().check_fences(page)]
    assert "code fence needs a language" in messages


def test_fence_needs_blank_line_before(tmp_path):
    """Prose glued to a fence renders as one block on some sites."""
    page = tmp_path / "page.md"
    page.write_text("Text\n```yaml\na: 1\n```\n", encoding="utf-8")
    messages = [problem.message for problem in _docs_module().check_fences(page)]
    assert "blank line required before code fence" in messages


def test_unclosed_fence_is_reported(tmp_path):
    """An unclosed fence swallows the rest of the page."""
    page = tmp_path / "page.md"
    page.write_text("Text\n\n```yaml\na: 1\n", encoding="utf-8")
    messages = [problem.message for problem in _docs_module().check_fences(page)]
    assert "unclosed code fence" in messages


def test_page_missing_from_index_is_reported(tmp_path):
    """New pages must be listed in docs/README.md."""
    docs = tmp_path / "docs"
    docs.mkdir()
    (docs / "README.md").write_text("# Docs\n", encoding="utf-8")
    (docs / "01_new.md").write_text("# New\n", encoding="utf-8")
    problems = _docs_module().lint(tmp_path)
    assert any(
        problem.path.name == "01_new.md"
        and problem.message == "not listed in docs/README.md"
        for problem in problems
    )


def test_appledouble_stubs_are_ignored(tmp_path):
    """macOS copies leave ``._page.md`` stubs that are not UTF-8 pages."""
    docs = tmp_path / "docs"
    docs.mkdir()
    (docs / "README.md").write_text("# Docs\n", encoding="utf-8")
    (docs / "._01_a.md").write_bytes(b"\x00\x05\x16\x07binary")
    assert [path.name for path in _docs_module().markdown_files(tmp_path)] == [
        "README.md"
    ]


def test_clean_tree_has_no_problems(tmp_path):
    """A tidy tree lints silent."""
    docs = tmp_path / "docs"
    docs.mkdir()
    (docs / "README.md").write_text("# Docs\n\n[01](01_a.md)\n", encoding="utf-8")
    (docs / "01_a.md").write_text(
        "# A\n\nText.\n\n```yaml\na: 1\n```\n\nMore.\n", encoding="utf-8"
    )
    assert _docs_module().lint(tmp_path) == []
