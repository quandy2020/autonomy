#!/usr/bin/env python3
"""Check that every page hands the reader to the next one.

A handbook is read in order. If page 03 never mentions page 04, the reader has
to go back to the sidebar and guess where they were. This script enforces the
chain: every numbered content page links to the next page in its chapter, and
the last page of a chapter links to the next chapter's guide.

Chapter guides (00_guide.md) are exempt: their reading order is checked by the
lint rule L25.

Usage:
    python3 docs/tools/audit_flow.py [--list]
"""

from __future__ import annotations

import argparse
import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
SRC = os.path.join(ROOT, 'docs', 'source')

NUMBERED = re.compile(r'^\d\d_.*\.md$')
CHAPTER = re.compile(r'^\d\d_')


def chapters():
    names = [n for n in os.listdir(SRC)
             if CHAPTER.match(n) and os.path.isdir(os.path.join(SRC, n))]
    return sorted(names)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--list', action='store_true')
    args = ap.parse_args(argv)

    broken = []
    checked = 0
    order = chapters()

    for index, chapter in enumerate(order):
        folder = os.path.join(SRC, chapter)
        pages = sorted(n for n in os.listdir(folder) if NUMBERED.match(n))
        for position, page in enumerate(pages):
            text = open(os.path.join(folder, page), encoding='utf-8').read()
            if position + 1 < len(pages):
                target = pages[position + 1]
                checked += 1
                if target not in text:
                    broken.append('%s/%s does not link to %s'
                                  % (chapter, page, target))
            elif index + 1 < len(order):
                target = order[index + 1]
                checked += 1
                if target not in text:
                    broken.append('%s/%s does not link to chapter %s'
                                  % (chapter, page, target))

    if args.list:
        print('checked %d hand-off(s)' % checked)
        return 0

    for item in broken:
        print('BROKEN ' + item)
    print('flow: %d hand-off(s) checked, %d missing' % (checked, len(broken)))
    return 1 if broken else 0


if __name__ == '__main__':
    sys.exit(main())

