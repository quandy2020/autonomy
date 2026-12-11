#!/usr/bin/env python3
"""Check that one concept is spelled one way across the handbook.

Readers hit the same object under two names, or the same product in two
capitalisations, and have to decide whether the two are the same thing. This
script enforces two short lists: synonym pairs (成本地图 -> 代价地图) and the
package names, which are written the way they appear on disk (autoviz).

Inline code, fenced blocks, the style guide and the glossary (which names the
variants on purpose) are skipped. Identifiers such as ``AutolinkTfListener`` are
left alone: the word boundary keeps them out of the case check.

Usage:
    python3 docs/tools/audit_terms.py [--strict]
    python3 docs/tools/audit_terms.py --list
"""

from __future__ import annotations

import argparse
import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
SRC = os.path.join(ROOT, 'docs', 'source')

# variant -> canonical. Keep this list short: a pair belongs here only when both
# spellings mean the same object and one of them is used far more often.
PAIRS = [
    ('成本地图', '代价地图'),
    ('代价图', '代价地图'),
    ('遥操作', '遥操'),
]

# Package names follow the directory and the command line: all lowercase.
CASE = ['Autoviz', 'Autolink', 'AutoSim', 'AutoMsgs', 'Autonomy']

# Titles and verbatim output may keep a capital.
# A line that quotes a wrong spelling on purpose, to explain the rule, marks
# itself with this comment. The marker stays invisible in the rendered page.
MARK_OK = 'terms-ok'

CASE_OK = (
    'Autonomy Docs Handbook',
    'OK: Autolink initialized',
    'Autolink channel default',  # verbatim sentence from the automsgs proto comment
)

SKIP_FILES = {
    'STYLE.md',
    os.path.join('20_Other', '03_glossary.md'),
}

FENCE = re.compile(r'^```.*?^```', re.S | re.M)
INLINE = re.compile(r'`[^`\n]*`')


def prose(text: str) -> str:
    """Blank out code, keeping newlines so line numbers survive."""
    def blank(m):
        return '\n' * m.group(0).count('\n') + ' ' * (len(m.group(0)) - m.group(0).count('\n'))
    text = FENCE.sub(blank, text)
    return INLINE.sub(blank, text)


def line_of(body: str, pos: int) -> int:
    return body.count('\n', 0, pos) + 1


def line_text(body: str, pos: int) -> str:
    start = body.rfind('\n', 0, pos) + 1
    end = body.find('\n', pos)
    return body[start:] if end < 0 else body[start:end]


def scan():
    hits = []
    for base, _dirs, names in os.walk(SRC):
        for name in sorted(names):
            if not name.endswith('.md'):
                continue
            path = os.path.join(base, name)
            rel = os.path.relpath(path, SRC)
            if rel in SKIP_FILES:
                continue
            with open(path, encoding='utf-8') as fh:
                body = prose(fh.read())
            for name in CASE:
                pat = re.compile(r'(?<![A-Za-z0-9_])' + name + r'(?![A-Za-z0-9_])')
                for m in pat.finditer(body):
                    line = line_text(body, m.start())
                    if MARK_OK in line or any(keep in line for keep in CASE_OK):
                        continue
                    hits.append((rel, line_of(body, m.start()), name, name.lower()))
            for variant, canonical in PAIRS:
                start = 0
                while True:
                    i = body.find(variant, start)
                    if i < 0:
                        break
                    if MARK_OK not in line_text(body, i):
                        hits.append((rel, line_of(body, i), variant, canonical))
                    start = i + len(variant)
    return hits


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--list', action='store_true', help='print the canonical pairs')
    ap.add_argument('--strict', action='store_true', default=True,
                    help='exit 1 on any hit (default)')
    args = ap.parse_args(argv)

    if args.list:
        for variant, canonical in PAIRS:
            print(f'{variant} -> {canonical}')
        for name in CASE:
            print(f'{name} -> {name.lower()}  (prose only; identifiers keep capitals)')
        return 0

    hits = scan()
    by_file = {}
    for rel, line, variant, canonical in hits:
        by_file.setdefault(rel, []).append((line, variant, canonical))
    for rel in sorted(by_file):
        print(rel)
        for line, variant, canonical in sorted(by_file[rel]):
            print(f'    L{line}: {variant} -> {canonical}')
    print('terms: %d pair(s) + %d case rule(s), %d violation(s) in %d file(s)'
          % (len(PAIRS), len(CASE), len(hits), len(by_file)))
    return 1 if hits and args.strict else 0


if __name__ == '__main__':
    sys.exit(main())
