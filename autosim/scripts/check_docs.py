#!/usr/bin/env python3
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

"""Lint the Markdown docs: links, fences, and index coverage.

Checks that every relative link resolves, code fences are closed and carry a
language, fences are separated from surrounding prose, and every page appears
in ``docs/README.md``.  Run with ``python3 scripts/check_docs.py``; exit code
1 lists every problem with ``file:line``.
"""

from __future__ import annotations

import argparse
import re
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Iterator


_LINK = re.compile(r"!?\[[^\]]*\]\(([^)]+)\)")
_SKIP = ("http://", "https://", "mailto:", "#", "data:")


@dataclass(frozen=True)
class Problem:
    """One lint finding."""

    path: Path
    line: int
    message: str

    def render(self, root: Path) -> str:
        """``file:line: message`` with a path relative to ``root``."""
        try:
            shown = self.path.relative_to(root)
        except ValueError:
            shown = self.path
        return f"{shown}:{self.line}: {self.message}"


def markdown_files(root: Path) -> list[Path]:
    """Every page the docs checker owns."""
    pages = [root / "README.md"] if (root / "README.md").is_file() else []
    # ``._name.md`` are macOS AppleDouble stubs, not pages.
    pages += sorted(
        path
        for path in (root / "docs").rglob("*.md")
        if not path.name.startswith("._")
    )
    return pages


def _link_target(raw: str) -> str:
    """Strip an optional title and anchor from a Markdown link target."""
    target = raw.strip()
    if target.startswith("<") and target.endswith(">"):
        target = target[1:-1].strip()
    if " " in target:
        target = target.split(" ", 1)[0]
    return target.split("#", 1)[0]


def check_links(path: Path) -> Iterator[Problem]:
    """Relative links and images must resolve on disk."""
    text = path.read_text(encoding="utf-8")
    in_fence = False
    for number, line in enumerate(text.splitlines(), start=1):
        if line.lstrip().startswith("```"):
            in_fence = not in_fence
            continue
        if in_fence:
            continue
        for match in _LINK.finditer(line):
            target = _link_target(match.group(1))
            if not target or target.startswith(_SKIP):
                continue
            resolved = (path.parent / target).resolve()
            if not resolved.exists():
                yield Problem(path, number, f"missing link target: {target}")


def check_fences(path: Path) -> Iterator[Problem]:
    """Fences close, declare a language, and stand apart from prose."""
    lines = path.read_text(encoding="utf-8").splitlines()
    opener: tuple[int, str] | None = None
    for number, line in enumerate(lines, start=1):
        stripped = line.lstrip()
        if not stripped.startswith("```"):
            continue
        if opener is None:
            language = stripped[3:].strip()
            if not language:
                yield Problem(path, number, "code fence needs a language")
            previous = lines[number - 2] if number >= 2 else ""
            if previous.strip():
                yield Problem(path, number, "blank line required before code fence")
            opener = (number, language)
        else:
            following = lines[number] if number < len(lines) else ""
            if following.strip() and not following.lstrip().startswith("```"):
                yield Problem(path, number, "blank line required after code fence")
            opener = None
    if opener is not None:
        yield Problem(path, opener[0], "unclosed code fence")


def check_index(root: Path, pages: Iterable[Path]) -> Iterator[Problem]:
    """Every docs page is linked from ``docs/README.md``."""
    index = root / "docs" / "README.md"
    if not index.is_file():
        yield Problem(index, 1, "docs index missing")
        return
    text = index.read_text(encoding="utf-8")
    for page in sorted((root / "docs").glob("*.md")):
        if page.name in ("README.md",) or page == index:
            continue
        if page.name not in text:
            yield Problem(page, 1, "not listed in docs/README.md")


def lint(root: Path) -> list[Problem]:
    """Collect every finding under ``root``."""
    problems: list[Problem] = []
    pages = markdown_files(root)
    for path in pages:
        problems.extend(check_links(path))
        problems.extend(check_fences(path))
    problems.extend(check_index(root, pages))
    return problems


def main(argv: list[str] | None = None) -> int:
    """Entry point; prints one line per problem."""
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=root)
    args = parser.parse_args(argv)
    problems = lint(args.root.resolve())
    for problem in problems:
        print(problem.render(args.root.resolve()))
    print(f"{len(markdown_files(args.root.resolve()))} pages, {len(problems)} problems")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
