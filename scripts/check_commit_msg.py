#!/usr/bin/env python3
"""Validate commit messages against Conventional Commits.

Usage (git commit-msg hook / pre-commit):
  python3 scripts/check_commit_msg.py <path-to-commit-msg-file>
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

ALLOWED_TYPES = (
    "feat",
    "fix",
    "docs",
    "style",
    "refactor",
    "perf",
    "test",
    "build",
    "ci",
    "chore",
    "revert",
)

CONVENTIONAL_RE = re.compile(
    rf"^({'|'.join(ALLOWED_TYPES)})(\([a-z0-9._/-]+\))?!?: [^\s].{{3,}}$"
)

VAGUE_SUBJECTS = {
    "update",
    "updates",
    "wip",
    "fix",
    "misc",
    "changes",
    "tmp",
    "test",
}


def validate_subject(subject: str) -> str | None:
    if subject.startswith(("Merge ", "Revert ", "fixup! ", "squash! ")):
        return None
    if not CONVENTIONAL_RE.match(subject):
        return (
            "Commit subject must follow Conventional Commits: "
            "<type>(<optional-scope>): <meaningful summary>\n"
            f"Allowed types: {', '.join(ALLOWED_TYPES)}\n"
            "Example: feat(localization): gate GPLv3 visual SLAM behind AUTONOMY_ENABLE_GPL_SLAM"
        )
    summary = subject.split(": ", 1)[1].strip().lower()
    if summary in VAGUE_SUBJECTS:
        return (
            f"Commit summary '{summary}' is too vague. "
            "Describe what changed and why."
        )
    if len(subject) > 100:
        return f"Commit subject is {len(subject)} chars (max 100)."
    return None


def main() -> int:
    if len(sys.argv) != 2:
        print("Usage: check_commit_msg.py <commit-msg-file>", file=sys.stderr)
        return 2
    msg_file = Path(sys.argv[1])
    lines = [
        line.strip()
        for line in msg_file.read_text(encoding="utf-8", errors="replace").splitlines()
        if line.strip() and not line.lstrip().startswith("#")
    ]
    if not lines:
        print("Empty commit message.", file=sys.stderr)
        return 1
    error = validate_subject(lines[0])
    if error:
        print(f"Invalid commit message: {lines[0]!r}\n{error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
