#!/usr/bin/env python3
"""Check page layout: does the page scan, or does it read as a wall.

Paragraph length is already pinned by `doc_lint.py` L26 (200 CJK chars), so the
three rules here cover what that rule cannot see:

P1 prose runs     one uninterrupted prose run stays within 550 CJK characters
P2 table cells    a table cell stays within 120 characters
P3 fence language every code fence names a language

A prose run is several paragraphs in a row with no list, table, code block or
heading between them: each paragraph may be fine on its own while the page
still reads as a wall. Generated pages build their tables from source files,
so they are exempt from P2: `05_automsgs/11_reference/*` (proto field tables)
and `12_FAQ/08_param_index.md` (key lookup).

Usage:
    python3 docs/tools/audit_layout.py docs/source
    python3 docs/tools/audit_layout.py docs/source --quiet
"""

from __future__ import annotations

import argparse
import pathlib
import re
import sys

CJK = re.compile(r'[\u4e00-\u9fff]')
FENCE = re.compile(r'^(\s*)```(\S*)')
SKIP_FILES = ('STYLE.md',)
CELL_EXEMPT = ('05_automsgs/11_reference/', '12_FAQ/08_param_index.md')
MAX_RUN = 550  # cumulative CJK chars in one uninterrupted prose run
MAX_CELL = 120
DIRECTIVES = ('{toctree}', '{figure}', '{mermaid}', '{note}', '{warning}', '{code-block}')


def cjk_len(text: str) -> int:
    return len(CJK.findall(text))


def is_prose(line: str) -> bool:
    s = line.strip()
    if not s or CJK.search(s) is None:
        return False
    if s.startswith(('|', '#', '-', '*', '>', '!', '..', '```', ':::', '$')):
        return False
    return re.match(r'\d+\.\s', s) is None


def scan(path: pathlib.Path):
    """Return (run violations, cell violations, fences without a language)."""
    rel = path.as_posix()
    lines = path.read_text(encoding='utf-8', errors='ignore').splitlines()
    runs, cells, fences = [], [], []
    in_fence = False
    block: list[str] = []
    run = 0
    run_start = 0

    def flush():
        nonlocal run
        if block:
            # A blank line does not end a run: keep accumulating across paragraphs.
            run += cjk_len(' '.join(block))
            if run > MAX_RUN:
                runs.append((run_start, run))
        else:
            run = 0

    for index, line in enumerate(lines):
        m = FENCE.match(line)
        if m:
            if not in_fence:
                lang = m.group(2)
                if not lang or (lang.startswith('{') and lang not in DIRECTIVES):
                    fences.append((index + 1, line.strip()))
                in_fence = True
                flush()
                block = []
            else:
                in_fence = False
            continue
        if in_fence:
            continue
        s = line.strip()
        if not s:
            flush()
            block = []
            continue
        if is_prose(line):
            if not block:
                run_start = index + 1
            block.append(s)
        else:
            flush()
            block = []
            run = 0
        if s.startswith('|') and s.endswith('|') and not any(g in rel for g in CELL_EXEMPT):
            for cell in s.strip('|').split('|'):
                cell = cell.strip()
                if len(cell) > MAX_CELL:
                    cells.append((index + 1, len(cell), cell[:40]))
    flush()
    return runs, cells, fences


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('root')
    parser.add_argument('--quiet', action='store_true')
    args = parser.parse_args()

    root = pathlib.Path(args.root)
    total = 0
    bad_files = 0
    for path in sorted(root.rglob('*.md')):
        if path.name in SKIP_FILES:
            continue
        rel = path.relative_to(root).as_posix()
        runs, cells, fences = scan(path)
        hits = len(runs) + len(cells) + len(fences)
        if not hits:
            continue
        total += hits
        bad_files += 1
        if args.quiet:
            continue
        print(f'{rel}')
        for line, count in runs:
            print(f'  L{line}: P1 {count} CJK chars of prose in one run > {MAX_RUN}')
        for line, length, text in cells:
            print(f'  L{line}: P2 table cell {length} chars > {MAX_CELL} — {text}…')
        for line, text in fences:
            print(f'  L{line}: P3 fence without language — {text}')

    print(f'layout: {bad_files} file(s), {total} violation(s)')
    return 1 if total else 0


if __name__ == '__main__':
    sys.exit(main())
