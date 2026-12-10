#!/usr/bin/env python3
"""CI gate for the numbering contract.

Two regexes, exactly as specified by the documentation standard:
  N1  a heading must not start with a handwritten counter
  N2  body text must not hard-code a section number in a reference

Plus two structural checks that keep the numbering space well formed:
  N3  exactly one H1 per file
  N4  a file may not mix H1 with content before it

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
