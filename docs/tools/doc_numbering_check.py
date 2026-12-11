#!/usr/bin/env python3
"""CI gate for the numbering contract.

Two regexes, exactly as specified by the documentation standard:
  N1  a heading must not start with a handwritten counter
  N2  body text must not hard-code a section number in a reference

Plus three structural checks that keep the numbering space well formed:
  N3  exactly one H1 per file
  N4  heading levels never skip one: H1 -> H3 leaves a gap in the numbering
  N5  a table column named 编号 must not hold a bare section number

Exit code 1 on any violation.
"""
import argparse
import os
import re
import sys

HEADING = re.compile(r'^(#{1,6})\s+(.*\S)\s*$')

# N1: 1.  1.1  1、  1)  §1  第 3 章  一、  （一）
LEADING_COUNTER = re.compile(
    r'^(?:§\s*)?(?:\d+(?:[.．]\d+)*\s*[.．、)）:：]\s*|\d+\s+'
    r'|第[一二三四五六七八九十百零〇0-9]+[章节篇]'
    r'|[（(][一二三四五六七八九十百零〇0-9]+[)）]'
    r'|[一二三四五六七八九十]+[、.．])'
)

# N2: 「见 2.1 节」「参见第 3 章」「详见 §4.2」
HARDCODED_REF = re.compile(
    r'(?:见|参见|详见|参考|对照)[^。；\n]{0,6}?(?:§\s*\d|\d+(?:[.．]\d+)+\s*(?:节|小节|章)|第\s*\d+\s*[章节])'
)

FENCE = re.compile(r'^\s*(```|~~~)')


def scan(path):
    problems = []
    h1_seen = False
    in_fence = False
    prev_level = 0
    with open(path, encoding='utf-8') as f:
        for no, raw in enumerate(f, 1):
            line = raw.rstrip('\n')
            if FENCE.match(line):
                in_fence = not in_fence
                continue
            if in_fence:
                continue
            m = HEADING.match(line)
            if m:
                level, body = len(m.group(1)), m.group(2)
                if LEADING_COUNTER.match(body):
                    problems.append('N1 line %d: heading carries a number: %s' % (no, body))
                if prev_level and level > prev_level + 1:
                    problems.append('N4 line %d: heading level jumps H%d -> H%d'
                                    % (no, prev_level, level))
                prev_level = level
                if level == 1:
                    if h1_seen:
                        problems.append('N3 line %d: second H1 in file' % no)
                    h1_seen = True
                continue
            hit = HARDCODED_REF.search(line)
            if hit:
                problems.append('N2 line %d: hard-coded section reference: %s'
                                % (no, hit.group(0)))
    if not h1_seen:
        problems.append('N3: no H1')
    return problems



TABLE_SEP = re.compile(r'^\s*\|?[\s:|-]+\|[\s:|-]*$')
ONLY_NUM = re.compile(r'^\d+(?:[.．]\d+)+$')


def scan_tables(path):
    """N5: a table column named 编号 must not contain bare section numbers.

    A cell holding only "4.3" is a hand-written section number: reordering
    the toctree silently breaks it. Tables should link the page instead.
    """
    problems = []
    lines = open(path, encoding='utf-8').read().splitlines()
    in_fence = False
    i = 0
    while i < len(lines):
        if FENCE.match(lines[i]):
            in_fence = not in_fence
            i += 1
            continue
        if in_fence or not lines[i].lstrip().startswith('|'):
            i += 1
            continue
        start = i
        while i < len(lines) and lines[i].lstrip().startswith('|'):
            i += 1
        block = lines[start:i]
        if len(block) < 2 or not TABLE_SEP.match(block[1]):
            continue
        header = [c.strip() for c in block[0].strip().strip('|').split('|')]
        cols = [k for k, h in enumerate(header) if h in ('编号', '章节号', '序号')]
        if not cols:
            continue
        for off, row in enumerate(block[2:], start + 3):
            cells = [c.strip() for c in row.strip().strip('|').split('|')]
            for k in cols:
                if k < len(cells) and ONLY_NUM.match(cells[k]):
                    problems.append('N5 line %d: table hard-codes section number %r'
                                    % (off, cells[k]))
    return problems


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('root', nargs='?', default='docs/source')
    args = ap.parse_args()

    total, failing = 0, []
    for dirpath, dirnames, files in os.walk(args.root):
        dirnames[:] = [d for d in dirnames if d not in ('_build', '.git')]
        for name in sorted(files):
            if not name.endswith('.md'):
                continue
            path = os.path.join(dirpath, name)
            total += 1
            problems = scan(path)
            problems += scan_tables(path)
            if problems:
                failing.append((path, problems))

    for path, problems in failing:
        print(os.path.relpath(path, args.root))
        for p in problems:
            print('   ', p)
    print('checked %d files, %d clean, %d failing' % (total, total - len(failing), len(failing)))
    sys.exit(1 if failing else 0)


if __name__ == '__main__':
    main()
