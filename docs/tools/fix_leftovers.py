#!/usr/bin/env python3
"""Repair two artefacts of the numbering migration.

1. Headings that lost their counter but kept the separator (`### . Title`).
2. One chapter page that grouped everything under a single wrapper heading, which
   left it with fewer than three sections.
"""
import io
import os
import re

ROOT = 'docs/source'
DOT_HEAD = re.compile(r'^(#{1,6})\s+[.．、)）:：]\s*(\S.*)$')


def strip_dots(path):
    text = io.open(path, encoding='utf-8').read()
    out, hits = [], 0
    for line in text.splitlines(True):
        m = DOT_HEAD.match(line.rstrip('\n'))
        if m:
            line = '%s %s\n' % (m.group(1), m.group(2))
            hits += 1
        out.append(line)
    if hits:
        io.open(path, 'w', encoding='utf-8').write(''.join(out))
    return hits


def promote(path, wrapper='## 步骤'):
    """Turn `### x` under a wrapper heading into `## x`, and drop the wrapper."""
    lines = io.open(path, encoding='utf-8').read().splitlines(True)
    if not any(l.strip() == wrapper for l in lines):
        return 0
    out, hits, skipped = [], 0, False
    for line in lines:
        if line.strip() == wrapper:
            skipped = True
            continue
        if skipped and line.startswith('### '):
            line = '## ' + line[4:]
            hits += 1
        elif skipped and line.startswith('## '):
            skipped = False
        out.append(line)
    if hits:
        io.open(path, 'w', encoding='utf-8').write(''.join(out))
    return hits


def main():
    total = 0
    for dirpath, dirnames, names in os.walk(ROOT):
        dirnames[:] = [d for d in dirnames if d != '_build']
        for name in names:
            if name.endswith('.md'):
                total += strip_dots(os.path.join(dirpath, name))
    print('headings de-dotted:', total)

    target = os.path.join(ROOT, '03_autonomy/localization/07_cartographer/guide.md')
    print('promoted sections:', promote(target))


if __name__ == '__main__':
    main()
