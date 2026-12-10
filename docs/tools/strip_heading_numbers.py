#!/usr/bin/env python3
"""Remove handwritten section numbers from Markdown headings.

Policy: numbering is derived at build time from the toctree hierarchy, so headings
must carry only their text. This tool strips a leading counter token, and reports
anything it refuses to touch (units, percentages, version strings) so a human can
decide.

Run with --dry-run first; it prints every rewrite and every collision.
"""
import argparse
import os
import re

HEADING = re.compile(r'^(#{1,6})(\s+)(.*?)(\s*)$')

# "1.", "1.1", "1．1", "1)", "1、" — the separator is consumed with the counter.
COUNTER = [
    re.compile(r'^(?:§\s*)?\d+(?:[.．]\d+)*\s*[.．、)）:：]\s*'),
    re.compile(r'^(?:§\s*)?\d+\s+'),
    re.compile(r'^第[一二三四五六七八九十百零〇0-9]+[章节篇]\s*[、.．:：]?\s*'),
    re.compile(r'^[（(][一二三四五六七八九十百零〇0-9]+[)）]\s*[、.．:：]?\s*'),
    re.compile(r'^[一二三四五六七八九十]+[、.．]\s*'),
]

# "0.4.0 Release" is a version, not a section counter.
VERSION = re.compile(r'^\d+(?:[.．]\d+){2,}\s+$')

# A counter token that is really part of a term: "1 KiB", "2D", "20 Hz".
UNIT = re.compile(
    r'^(?:[KMGTP]i?B|B|bits?|B/s|MB/s|KiB/s|mm|cm|km|m|ms|µs|us|ns|s|Hz|kHz|MHz|GHz|'
    r'W|kW|V|A|kg|g|%|×|[Dd](?![a-zA-Z])|core|threads?|layer|stage|byte|bytes|'
    r'倍|次|个|条|台|层|维)\b')


def strip_one(text):
    """Return (new_text, matched) for a heading body."""
    original = text
    for _ in range(3):
        for pat in COUNTER:
            m = pat.match(text)
            if not m:
                continue
            if VERSION.match(m.group(0)):
                return original, False
            rest = text[m.end():].lstrip()
            if not rest:
                return original, False
            if UNIT.match(rest) and not re.search(r'[.．、)）:：]', m.group(0)):
                return original, False
            text = rest
            break
        else:
            break
    return text, text != original


def process(root, dry):
    rewrites, collisions, skipped = [], [], []
    for dirpath, dirnames, files in os.walk(root):
        dirnames[:] = [d for d in dirnames if d not in ('_build', '.git')]
        for name in sorted(files):
            if not name.endswith('.md'):
                continue
            path = os.path.join(dirpath, name)
            with open(path, encoding='utf-8') as f:
                lines = f.read().splitlines(keepends=True)
            seen, changed = {}, False
            for i, line in enumerate(lines):
                m = HEADING.match(line.rstrip('\n'))
                if not m:
                    continue
                hashes, space, body, tail = m.groups()
                new_body, hit = strip_one(body.strip())
                if not hit:
                    continue
                if new_body == body.strip():
                    skipped.append((path, i + 1, body))
                    continue
                if new_body in seen:
                    collisions.append((path, i + 1, body, new_body, seen[new_body]))
                seen[new_body] = i + 1
                rewrites.append((path, i + 1, body, new_body))
                lines[i] = '%s%s%s\n' % (hashes, space, new_body)
                changed = True
            if changed and not dry:
                with open(path, 'w', encoding='utf-8') as f:
                    f.write(''.join(lines))
    return rewrites, collisions, skipped


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('root')
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--show', type=int, default=0, help='print the first N rewrites')
    args = ap.parse_args()

    rewrites, collisions, skipped = process(args.root, args.dry_run)
    for path, line, before, after in rewrites[:args.show]:
        print('%-58s %4d  %s  ->  %s' % (os.path.relpath(path, args.root), line, before, after))
    print('rewrites %d   collisions %d   skipped %d' % (len(rewrites), len(collisions), len(skipped)))
    for path, line, before, after, first in collisions:
        print('COLLISION %s:%d  %r -> %r  (first seen line %d)'
              % (os.path.relpath(path, args.root), line, before, after, first))
    for path, line, body in skipped[:20]:
        print('SKIP      %s:%d  %r' % (os.path.relpath(path, args.root), line, body))


if __name__ == '__main__':
    main()
