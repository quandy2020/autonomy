#!/usr/bin/env python3
"""Structural linter for the Sphinx Markdown sources.

Rules (see docs/source/STYLE.md):
  L1  first non-empty line is an H1, and the file contains exactly one H1
  L2  at least three H2 sections
  L3  at least --min-bytes and --min-lines of content
  L4  no placeholder markers (TODO, TBD, 待补充, 待完善, 占位, xxx)
  L5  fenced code blocks are balanced and carry a language tag
  L6  relative links resolve to an existing file or anchor target
  L7  Markdown tables declare a separator row
  L8  MyST ::: admonition fences are balanced and not nested

Usage:
  python3 docs/tools/doc_lint.py docs/source
  python3 docs/tools/doc_lint.py docs/source/06_Localization --strict

Exit status is 0 when every file passes, 1 when any rule fails (with --strict),
otherwise 0 and a summary is printed.
"""
import argparse
import os
import re
import sys

PLACEHOLDERS = ('TODO', 'TBD', 'FIXME', '待补充', '待完善', '占位', 'xxx')

LINK = re.compile(r'(?<!!)\[[^\]]*\]\(([^)\s]+)(?:\s+"[^"]*")?\)')
FENCE = re.compile(r'^\s*(```+|~~~+)\s*(\S*)')
H1 = re.compile(r'^#\s+\S')
H2 = re.compile(r'^##\s+\S')
TABLE_SEP = re.compile(r'^\s*\|?[\s:|-]+\|[\s:|-]*$')
LABEL_LINE = re.compile(r'^\([\w.-]+\)=\s*$')


def read(path):
    with open(path, encoding='utf-8') as f:
        return f.read()


def strip_code(text):
    """Return text with fenced blocks removed, so tables/links inside code are ignored."""
    out, fence = [], None
    for line in text.splitlines():
        m = FENCE.match(line)
        if m:
            if fence is None:
                fence = m.group(1)[:3]
            elif line.strip().startswith(fence):
                fence = None
            continue
        if fence is None:
            out.append(line)
    return '\n'.join(out)


def check_links(text, path, root):
    bad = []
    for target in LINK.findall(strip_code(text)):
        if target.startswith(('http://', 'https://', 'mailto:', '#')):
            continue
        target = target.split('#', 1)[0]
        if not target:
            continue
        if target.startswith('/'):
            continue
        base = os.path.dirname(path)
        cand = os.path.normpath(os.path.join(base, target))
        if os.path.isdir(cand):
            if not any(os.path.isfile(os.path.join(cand, n))
                       for n in ('index.rst', 'index.md', '00_guide.md')):
                bad.append(target)
            continue
        if not os.path.exists(cand):
            # Sphinx also accepts the target without the .md extension
            if not any(os.path.exists(cand + ext) for ext in ('.md', '.rst')):
                bad.append(target)
    return bad


def check_fences(text):
    open_lang, bad = None, []
    for no, line in enumerate(text.splitlines(), 1):
        m = FENCE.match(line)
        if not m:
            continue
        mark = m.group(1)[:3]
        if open_lang is None:
            if not m.group(2):
                bad.append('line %d: code fence without language' % no)
            open_lang = mark
        elif line.strip().startswith(open_lang):
            open_lang = None
    if open_lang is not None:
        bad.append('unclosed code fence')
    return bad


def check_tables(text):
    lines = strip_code(text).splitlines()
    bad = []
    i = 0
    while i < len(lines):
        line = lines[i].rstrip()
        if line.lstrip().startswith('|') and line.count('|') >= 3:
            start = i
            while i < len(lines) and lines[i].lstrip().startswith('|'):
                i += 1
            block = lines[start:i]
            if len(block) < 2 or not TABLE_SEP.match(block[1]):
                bad.append('line %d: table without separator row' % (start + 1))
        else:
            i += 1
    return bad



def check_admonitions(text):
    """MyST colon fences must be balanced and must not nest."""
    depth, bad = 0, []
    for no, line in enumerate(text.splitlines(), 1):
        s = line.strip()
        if not s.startswith(':::'):
            continue
        if s == ':::':
            if depth == 0:
                bad.append('line %d: closing colon fence without opener' % no)
            else:
                depth -= 1
            continue
        body = s[3:]
        if not body.startswith('{'):
            continue
        if depth > 0:
            bad.append('line %d: nested colon fence' % no)
        depth += 1
        name = body[1:].split('}')[0]
        if name not in ('note', 'tip', 'warning', 'admonition'):
            bad.append('line %d: unknown admonition %r' % (no, name))
    if depth:
        bad.append('unbalanced colon fence')
    return bad


def lint(path, root, min_bytes, min_lines):
    text = read(path)
    issues = []
    lines = text.splitlines()
    body = strip_code(text)

    # Only structured text counts: `# comment` inside a fenced block is not a heading.
    prose = body.splitlines()

    # A leading MyST label (`(some-label)=`) is metadata, not content: skip it when
    # looking for the title, in the same way Sphinx does.
    body_lines = [ln for ln in prose if ln.strip()]
    while body_lines and LABEL_LINE.match(body_lines[0].strip()):
        body_lines.pop(0)
    if not body_lines or not H1.match(body_lines[0]):
        issues.append('L1: first non-empty line is not an H1')
    if sum(1 for ln in prose if H1.match(ln)) != 1:
        issues.append('L1: expected exactly one H1')
    if sum(1 for ln in prose if H2.match(ln)) < 3:
        issues.append('L2: fewer than 3 H2 sections')
    if len(text.encode('utf-8')) < min_bytes:
        issues.append('L3: under %d bytes' % min_bytes)
    if len(lines) < min_lines:
        issues.append('L3: under %d lines' % min_lines)

    for token in PLACEHOLDERS:
        if token.lower() in text.lower():
            issues.append('L4: placeholder %r' % token)

    issues += ['L5: ' + m for m in check_fences(text)]
    issues += ['L6: unresolved link %r' % m for m in check_links(text, path, root)]
    issues += ['L7: ' + m for m in check_tables(body)]
    issues += ['L8: ' + m for m in check_admonitions(body)]
    return issues


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('root')
    ap.add_argument('--min-bytes', type=int, default=2000)
    ap.add_argument('--min-lines', type=int, default=60)
    ap.add_argument('--strict', action='store_true',
                    help='exit 1 when any file fails')
    ap.add_argument('--quiet', action='store_true')
    args = ap.parse_args()

    targets = []
    for dirpath, _, files in os.walk(args.root):
        for name in sorted(files):
            if name.endswith('.md') and name != 'STYLE.md':
                targets.append(os.path.join(dirpath, name))
    targets.sort()

    failing, total = [], 0
    for path in targets:
        issues = lint(path, args.root, args.min_bytes, args.min_lines)
        total += 1
        if issues:
            failing.append((path, issues))

    if not args.quiet:
        for path, issues in failing:
            print(os.path.relpath(path, args.root))
            for item in issues:
                print('   ', item)

    passed = total - len(failing)
    print('files %d  passed %d  failed %d' % (total, passed, len(failing)))
    if failing:
        worst = sorted(failing, key=lambda kv: -len(kv[1]))[:5]
        print('worst:')
        for path, issues in worst:
            print('  %-52s %d issues' % (os.path.relpath(path, args.root), len(issues)))
    sys.exit(1 if (args.strict and failing) else 0)


if __name__ == '__main__':
    main()
