#!/usr/bin/env python3
"""Check that every parameter and channel name in the tables exists in the source tree.

A parameter table is the one place readers copy names from. A name that does not
appear anywhere in the code cannot be looked up, so it is either a typo or an
invention. This audit indexes identifiers, CLI flags and YAML keys once, then
resolves each table's first-column backticked names against that index.

Names are matched whole, by last dotted segment, by every slash-separated
segment (for nested YAML paths such as `voxel/voxel_size`), or by flag. Entries
that are explicit placeholders (`<...>`, `...`, `*`, `…`) are skipped.

Usage:
    python3 docs/tools/audit_param_names.py
    python3 docs/tools/audit_param_names.py --list
"""

from __future__ import annotations

import argparse
import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
SRC = os.path.join(ROOT, 'docs', 'source')
ROOTS = ('autonomy', 'autolink', 'automsgs', 'autosim', 'autoviz', 'automanip',
         'autodriver', 'autoloop', 'ansible', 'docker', 'scripts')
TOP_FILES = ('CMakeLists.txt', 'CMakePresets.json')
EXTS = {'.hpp', '.h', '.cpp', '.cc', '.c', '.proto', '.yaml', '.yml', '.txt', '.py',
        '.rst', '.md', '.sh', '.bash', '.json', '.lua', '.cmake', '.toml', '.xml',
        '.launch', '.cfg', '.conf', '.in', '.j2', '.service'}
IDENT = re.compile(r'[A-Za-z_][A-Za-z0-9_.]+')
FLAG = re.compile(r'(?<![\w-])(-{1,2}[A-Za-z][A-Za-z0-9_-]*)')
# Kebab-case names declared as plain strings, e.g. Qt's QStringLiteral("ws-port").
OPTION_NAME = re.compile(r'"([a-z][a-z0-9]*(?:-[a-z0-9]+)+)"')
PLACEHOLDER = re.compile(r'[<…]|\*|\.\.\.')


def source_files():
    for name in TOP_FILES:
        path = os.path.join(ROOT, name)
        if os.path.isfile(path):
            yield path
    for sub in ROOTS:
        base = os.path.join(ROOT, sub)
        if not os.path.isdir(base):
            continue
        for dirpath, _dirs, files in os.walk(base):
            for name in files:
                path = os.path.join(dirpath, name)
                if os.path.splitext(name)[1].lower() in EXTS:
                    yield path


def build_index():
    words = set()
    for path in source_files():
        try:
            if os.path.getsize(path) > 2_000_000:
                continue
            text = open(path, encoding='utf-8', errors='ignore').read()
        except OSError:
            continue
        words.update(IDENT.findall(text))
        words.update(FLAG.findall(text))
        words.update(OPTION_NAME.findall(text))
    return words


# Generated index pages only restate names defined on other pages; those pages
# are audited at the source, so the index is skipped to avoid double reporting.
INDEX_PAGES = ('08_param_index.md',)


def param_names():
    """Yield (page, name) for every backticked cell in a parameter table."""
    tick = chr(96)
    pattern = re.compile(tick + '([^' + tick + ']+)' + tick)
    sep = re.compile(r'^\s*\|?[\s:|-]+\|?\s*$')
    for dirpath, _dirs, files in os.walk(SRC):
        for name in sorted(files):
            if not name.endswith('.md') or name in INDEX_PAGES:
                continue
            path = os.path.join(dirpath, name)
            lines = open(path, encoding='utf-8', errors='ignore').read().splitlines()
            i = 0
            while i + 1 < len(lines):
                line = lines[i]
                if line.lstrip().startswith('|') and sep.match(lines[i + 1]):
                    header = line.strip().strip('|').split('|')[0].strip()
                    if '参数' in header:
                        j = i + 2
                        while j < len(lines) and lines[j].lstrip().startswith('|'):
                            cell = lines[j].strip().strip('|').split('|')[0]
                            for token in pattern.findall(cell):
                                yield os.path.relpath(path, SRC), token
                            j += 1
                        i = j
                        continue
                i += 1


def resolves(token, words):
    if PLACEHOLDER.search(token):
        return True
    if token in words:
        return True
    for part in re.split(r'[/.]', token):
        part = part.strip().rstrip('*')
        if len(part) >= 3 and part in words:
            return True
    for part in re.split(r'[\s,，]+', token):
        if not part.startswith('-'):
            continue
        if part in words:
            return True
        # Qt defines options as bare names ("ws-port"); the dashes are added by
        # the parser, so the bare kebab-case name is the real source evidence.
        if part.lstrip('-') in words:
            return True
    return False


CHANNEL_IDENT = re.compile(r'`(/[a-z0-9_/]+)`')


def channel_names():
    """Yield (page, channel) from tables under a 通道 / 话题 / 数据流 heading."""
    for dirpath, _dirs, files in os.walk(SRC):
        for name in sorted(files):
            if not name.endswith('.md'):
                continue
            path = os.path.join(dirpath, name)
            lines = open(path, encoding='utf-8', errors='ignore').read().splitlines()
            in_section = False
            for line in lines:
                if line.startswith('## '):
                    in_section = any(k in line for k in ('通道', '话题', '数据流'))
                if in_section and line.lstrip().startswith('|'):
                    for token in CHANNEL_IDENT.findall(line):
                        yield os.path.relpath(path, SRC), token



def channel_literals():
    """String literals that look like channel paths, across the source tree."""
    literal = re.compile(r'"(/[A-Za-z0-9_/{}.-]+)"')
    found = set()
    for path in source_files():
        try:
            if os.path.getsize(path) > 2_000_000:
                continue
            text = open(path, encoding='utf-8', errors='ignore').read()
        except OSError:
            continue
        found.update(literal.findall(text))
    return found



def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--list', action='store_true', help='print every name checked')
    args = ap.parse_args()
    words = build_index()
    bad, total = [], 0
    for page, token in param_names():
        total += 1
        if args.list:
            print('%-16s %s' % ('ok' if resolves(token, words) else 'MISSING', token))
        elif not resolves(token, words):
            bad.append((page, token))
    if args.list:
        return 0
    for page, token in bad:
        print('%s: %s not found in source' % (page, token))
    print('params: %d names checked, %d unresolved' % (total, len(bad)))

    channels = channel_literals()
    bad_channels = [(page, token) for page, token in channel_names() if token not in channels]
    for page, token in bad_channels:
        print('%s: channel %s not found in source' % (page, token))
    print('channels: %d names checked, %d unresolved'
          % (len({t for _p, t in channel_names()}), len(bad_channels)))
    return 1 if (bad or bad_channels) else 0


if __name__ == '__main__':
    sys.exit(main())
