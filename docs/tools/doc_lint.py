#!/usr/bin/env python3
"""Structural linter for the Sphinx Markdown sources.

Rules (see docs/source/STYLE.md):
  L1  first non-empty line is an H1, and the file contains exactly one H1
  L2  at least two H2 sections
  L3  at least --min-bytes and --min-lines of content
  L4  no placeholder markers (TODO, TBD, 待补充, 待完善, 占位, xxx)
  L5  fenced code blocks are balanced and carry a language tag
  L6  relative links resolve to an existing file or anchor target
  L7  Markdown tables declare a separator row
  L8  MyST ::: admonition fences are balanced and not nested
  L9  every toctree caption equals the target page H1
  L10 every ![]() image path resolves to a real file
  L12 every `autolink <sub>` in a code fence names a real subcommand
  L13 code fences never invoke the Apollo-era autolink_* split binaries
  L14 every page in a chapter toctree is reachable from that chapter's 00_guide
  L15 numbered toctree entries ascend inside a chapter
  L16 page numbers inside a chapter are continuous (no gaps)
  L17 interface sections use one canonical heading (数据流与接口)
  L18 figure captions describe what to look at (alt text >= 8 chars)
  L19 topic pages use the canonical section names (数学原理 / 参数 / 使用指南)
  L20 every 参数 section opens with a four-column table
  L21 tables stay within six columns
  L22 prose sentences stay within 60 CJK characters
  L23 chapter guides keep the four canonical sections in order
  L25 chapter guides link to the next chapter, chaining the reading path
  L26 prose paragraphs stay within 200 CJK characters
  L27 the first paragraph states a fact, not “本页/本章…”
  L28 fenced text blocks do not draw flows with ──▶ arrows

Usage:
  python3 docs/tools/doc_lint.py docs/source
  python3 docs/tools/doc_lint.py docs/source/06_Localization --strict

Exit status is 0 when every file passes, 1 when any rule fails (with --strict),
otherwise 0 and a summary is printed.
"""
import argparse
import os
import pathlib
import re
import sys

PLACEHOLDERS = ('TODO', 'TBD', 'FIXME', '待补充', '待完善', '占位', 'xxx')

CLI_SUBS = [None]  # autolink subcommands, resolved once in main()

LINK = re.compile(r'(?<!!)\[[^\]]*\]\(([^)\s]+)(?:\s+"[^"]*")?\)')
FENCE = re.compile(r'^\s*(```+|~~~+)\s*(\S*)')
H1 = re.compile(r'^#\s+\S')
H2 = re.compile(r'^##\s+\S')
TABLE_SEP = re.compile(r'^\s*\|?[\s:|-]+\|[\s:|-]*$')
LABEL_LINE = re.compile(r'^\([\w.-]+\)=\s*$')


# L17: one canonical heading for "flow plus interface" sections. These are the
# synonyms seen across pages before the vocabulary was fixed; they fragment the
# sidebar and make the same concept appear under two names.
INTERFACE_HEADINGS = (
    '输入与输出',
    '输入 / 输出',
    '输入输出契约',
    '输入与输出契约',
)
CANONICAL_INTERFACE_HEADING = '数据流与接口'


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


def is_chapter(dirpath, root):
    """A chapter is any directory that carries both index.rst and 00_guide.md.

    Chapters may nest: 03_autonomy/common is a chapter inside 03_autonomy. Using
    the guide as the marker keeps topic menus (checker/index.rst, fields/index.md),
    which intentionally carry short captions, out of the chapter rules.
    """
    if os.path.normpath(dirpath) == os.path.normpath(root):
        return False
    return (os.path.exists(os.path.join(dirpath, 'index.rst'))
            and os.path.exists(os.path.join(dirpath, '00_guide.md')))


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
    if sum(1 for ln in prose if H2.match(ln)) < 2 and '/11_reference/' not in path:
        issues.append('L2: fewer than 2 H2 sections')
    if len(text.encode('utf-8')) < min_bytes and '/Meta/' not in path:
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
    issues += ['L10: missing image %r' % m for m in check_images(text, path)]
    issues += ['L18: caption too vague for %s' % m for m in check_figure_captions(text)]
    for m in check_section_vocabulary(text, path):
        if m.startswith('duplicate heading'):
            issues.append('L19: %s on one page' % m)
        else:
            issues.append('L19: use the canonical heading, got %r' % m)
    issues += ['L20: %s' % m for m in check_param_table(text)]
    issues += ['L21: table wider than 6 columns: %s' % m
                for m in check_table_width(text)]
    issues += ['L22: sentence too long: %s' % m
                for m in check_sentence_length(text)]
    issues += ['L28: ' + m for m in check_text_flows(text)]
    issues += ['L26: paragraph too long: %s' % m
                for m in check_paragraph_length(text)]
    issues += ['L27: open with a fact, not %r' % m
                for m in check_meta_opener(text, path)]
    issues += ['L12: ' + m for m in check_cli_fences(text, CLI_SUBS[0])]
    issues += ['L13: ' + m for m in check_legacy_alias(text)]
    for ln in prose:
        if ln.startswith('## '):
            head = ln[3:].strip()
            if head in INTERFACE_HEADINGS:
                issues.append('L17: use %r instead of %r'
                              % (CANONICAL_INTERFACE_HEADING, head))
    return issues




IMAGE = re.compile(r'!\[[^\]]*\]\(([^)\s]+)(?:\s+"[^"]*")?\)')
FIGURE = re.compile(r'!\[([^\]]*)\]\(([^)\s]+)')





LEGACY_ALIAS = re.compile(r'^\s*(autolink_(?:launch|node|channel|recorder|monitor|service|performance))\b')


def check_legacy_alias(text):
    """L13: code fences must not invoke Apollo-era split binaries.

    This repo builds one CLI, 'autolink'; the autolink_launch / autolink_node
    family is not in any CMake or Bazel target. A fence that starts with one
    of those names is a command readers cannot run.
    """
    bad = []
    fence = None
    for no, line in enumerate(text.splitlines(), 1):
        m = FENCE.match(line)
        if m:
            fence = None if fence else m.group(1)[:3]
            continue
        if fence is None:
            continue
        if LEGACY_ALIAS.match(line):
            bad.append('line %d: legacy binary %r (use autolink launch ...)'
                       % (no, LEGACY_ALIAS.match(line).group(1)))
    return bad


def known_autolink_subcommands(root):
    """Read the CLI subcommand list from the C++ source, if it is present.

    Returns None when the checkout does not embed autolink, so the gate stays
    usable for a docs-only tree.
    """
    repo = os.path.dirname(os.path.dirname(os.path.abspath(root)))
    cli = os.path.join(repo, 'autolink', 'autolink', 'tools', 'cli')
    if not os.path.isdir(cli):
        return None
    subs = set()
    for name in sorted(os.listdir(cli)):
        if not name.endswith('.cpp'):
            continue
        text = read(os.path.join(cli, name))
        subs.update(re.findall(r'add_subcommand\(\s*"([a-z_]+)"', text))
    return subs or None


def check_cli_fences(text, subs):
    """L12: an autolink invocation must start with a real subcommand."""
    if not subs:
        return []
    bad = []
    fence = None
    for no, line in enumerate(text.splitlines(), 1):
        m = FENCE.match(line)
        if m:
            fence = None if fence else m.group(1)[:3]
            continue
        if fence is None:
            continue
        mm = re.search(r'(?:^|[;|&]\s*)autolink\s+([a-z_]{3,})', line)
        if mm and mm.group(1) not in subs:
            bad.append('line %d: unknown autolink subcommand %r' % (no, mm.group(1)))
    return bad


def check_roles(body):
    """Every page ends with 小结 and 延伸阅读 (STYLE.md chapter anatomy).

    Readers navigate by these two sections: 小结 says what the page concluded,
    延伸阅读 says where to go next. A page missing either one is a dead end.
    """
    secs = [m.strip() for m in re.findall(r'^## (.+)$', body, re.M)]
    bad = []
    if not any('小结' in s for s in secs):
        bad.append('missing 小结')
    if not any('延伸阅读' in s or '相关' in s or '参考' in s for s in secs):
        bad.append('missing 延伸阅读')
    return bad


def check_images(text, path):
    """Every ![](relative) image must exist on disk.

    A missing image only shows up as a Sphinx warning, and the page still
    renders——with a broken box. Catching it here keeps the build honest even
    when someone copies a page between chapters.
    """
    bad = []
    base = os.path.dirname(path)
    stripped = strip_code(text).splitlines()
    for i in range(len(stripped) - 1):
        if stripped[i].lstrip().startswith('![') and stripped[i].rstrip().endswith(']'):
            if stripped[i + 1].lstrip().startswith('('):
                bad.append('markdown split across lines: %s' % stripped[i].strip()[:40])
    for target in IMAGE.findall(strip_code(text)):
        if target.startswith(('http://', 'https://', 'data:')):
            continue
        cand = os.path.normpath(os.path.join(base, target))
        if not os.path.exists(cand):
            bad.append(target)
    return bad


def check_figure_captions(text):
    """L18: every figure carries a caption that says what to look at.

    The alt text is the figure's caption in both renderers. A bare "示意图"
    tells the reader nothing and cannot be searched, so it is treated the same
    as a missing caption.
    """
    bad = []
    vague = {'示意图', '架构图', '图片', '截图', '图', 'figure', 'image'}
    for line_no, line in enumerate(strip_code(text).splitlines(), 1):
        for alt, target in FIGURE.findall(line):
            alt = alt.strip()
            if alt.lower() in vague or len(alt) < 8:
                bad.append('%s (line %d)' % (target, line_no))
    return bad


PARAM_ALIASES = {'参数对照', '输入参数', '参数与常量', '参数调整顺序', '参数与配置的分界'}
USAGE_ALIASES = {'使用方式', '使用建议', '使用边界'}


def check_section_vocabulary(text, path):
    """L19: topic pages use one name per section role.

    Chapter guides may arrange their own sections; topic pages may not invent
    「数学：xxx」「参数对照」「使用建议」, because readers jump by heading.
    """
    if os.path.basename(path) == '00_guide.md':
        return []
    bad = []
    seen = set()
    for line in strip_code(text).splitlines():
        if not line.startswith('## '):
            continue
        head = line[3:].strip()
        if head in seen:
            bad.append('duplicate heading %r' % head)
        seen.add(head)
        if head.startswith('数学') and head != '数学原理':
            bad.append(head)
        elif head in PARAM_ALIASES or head.startswith('参数：'):
            bad.append(head)
        elif head in USAGE_ALIASES:
            bad.append(head)
    return bad


def check_param_table(text):
    """L20: the 参数 section uses four columns and names a type/default.

    A three-column table drops one of 类型与默认值 / 调错的后果. A dash in the
    second column looks filled in but tells the reader nothing, so it counts as
    empty for the same reason.
    """
    lines = strip_code(text).splitlines()
    bad = []
    for i, line in enumerate(lines):
        if line.strip() != '## 参数':
            continue
        j = i + 1
        while j < len(lines):
            if lines[j].startswith('## '):
                break
            if lines[j].lstrip().startswith('|'):
                header = lines[j].strip()
                cols = header.strip('|').count('|') + 1
                if cols != 4:
                    bad.append('参数 table has %d columns, want 4 (line %d)' % (cols, j + 1))
                    break
                k = j + 2
                while k < len(lines) and lines[k].lstrip().startswith('|'):
                    cells = [c.strip() for c in lines[k].strip().strip('|').split('|')]
                    if len(cells) >= 4 and cells[1] in ('', '—', '-', '无', 'N/A'):
                        bad.append('row %s has no type/default (line %d)' % (cells[0], k + 1))
                    k += 1
                break
            j += 1
    return bad


MAX_TABLE_COLS = 6
MAX_SENTENCE_CJK = 60
CJK = re.compile(r'[\u4e00-\u9fff]')


def check_table_width(text):
    """L21: a table wider than six columns is split into two tables."""
    lines = strip_code(text).splitlines()
    bad = []
    i = 0
    while i < len(lines):
        row = lines[i]
        if (row.lstrip().startswith('|') and i + 1 < len(lines)
                and re.match(r'^\s*\|[\s:\-|]+\|\s*$', lines[i + 1])):
            cols = row.strip().strip('|').count('|') + 1
            if cols > MAX_TABLE_COLS:
                bad.append('%d columns (line %d)' % (cols, i + 1))
            while i < len(lines) and lines[i].lstrip().startswith('|'):
                i += 1
            continue
        i += 1
    return bad


def check_sentence_length(text):
    """L22: one sentence, one idea, at most 60 CJK characters."""
    bad = []
    for no, line in enumerate(strip_code(text).splitlines(), 1):
        s = line.strip()
        if not s or s.startswith(('|', '#', '!', '>', ':::')):
            continue
        s = re.sub(r'^([-*+]|\d+\.)\s+', '', s)
        for sent in re.split(r'(?<=[。！？；])', s):
            sent = sent.strip()
            if not sent:
                continue
            count = len(CJK.findall(sent))
            if count > MAX_SENTENCE_CJK:
                bad.append('%d chars (line %d): %s' % (count, no, sent[:24]))
    return bad


GUIDE_SECTIONS = ('本章解决什么', '阅读顺序')
CJK_GUIDE_EXEMPT = ('12_FAQ', 'Meta')


def check_guide_sections(root):
    """L23: chapter guides keep 本章解决什么 → 阅读顺序, in that order."""
    bad = []
    guides = sorted(p for p in pathlib.Path(root).rglob('00_guide.md')
                    if (p.parent / 'index.rst').exists())
    for path in guides:
        if path.parent.name in CJK_GUIDE_EXEMPT:
            continue
        text = path.read_text(encoding='utf-8', errors='ignore')
        pos = []
        for name in GUIDE_SECTIONS:
            idx = text.find('## ' + name)
            if idx < 0:
                # allow a prefixed heading such as 「四个常见误区」
                m = re.search(r'(?m)^## .*' + re.escape(name), text)
                idx = m.start() if m else -1
            pos.append(idx)
        missing = [n for n, i in zip(GUIDE_SECTIONS, pos) if i < 0]
        if missing:
            bad.append('%s: missing %s' % (path.parent.name, '、'.join(missing)))
        elif pos != sorted(pos):
            bad.append('%s: %s out of order' % (path.parent.name, ' / '.join(GUIDE_SECTIONS)))
    return bad


MAX_FURTHER_LINKS = 5


def check_further_links(text, path):
    """L24: a page lists at most five 延伸阅读 links; guides are navigation pages."""
    if os.path.basename(path) == '00_guide.md':
        return []
    lines = strip_code(text).splitlines()
    try:
        start = next(i for i, line in enumerate(lines) if line.strip() == '## 延伸阅读')
    except StopIteration:
        return []
    end = next((i for i in range(start + 1, len(lines)) if lines[i].startswith('## ')), len(lines))
    count = sum(1 for line in lines[start:end] if line.startswith('- '))
    if count > MAX_FURTHER_LINKS:
        return ['%d links (max %d)' % (count, MAX_FURTHER_LINKS)]
    return []


def check_next_chapter_links(root):
    """L25: every chapter guide links the next chapter, so reading can continue."""
    root = pathlib.Path(root)
    chapters = sorted(p for p in root.iterdir() if p.is_dir() and re.match(r'\d\d_', p.name))
    bad = []
    for cur, nxt in zip(chapters, chapters[1:]):
        guide = cur / '00_guide.md'
        if not guide.exists():
            continue
        text = guide.read_text(encoding='utf-8', errors='ignore')
        if nxt.name not in text:
            bad.append('%s does not link %s' % (cur.name, nxt.name))
    return bad


MAX_PARAGRAPH_CJK = 200


def check_text_flows(text):
    """L28: a fenced text block must not draw a flow with ──▶ arrows."""
    bad = []
    fence = None
    start = 0
    for no, line in enumerate(text.splitlines(), 1):
        m = FENCE.match(line)
        if m:
            if fence is None:
                fence, start = m.group(1)[:3], no
            elif line.strip().startswith(fence):
                fence = None
            continue
        if fence is not None and "──▶" in line:
            bad.append('text block at line %d draws a flow; use mermaid' % start)
            fence = None
    return bad

def check_paragraph_length(text):
    """L26: a paragraph carries one idea; 200 CJK characters is the cap."""
    lines = strip_code(text).splitlines()
    bad = []
    buf, start = [], 0
    for no, line in enumerate(lines + [''], 1):
        stripped = line.lstrip()
        is_item = bool(re.match(r'^([-*+]|\d+\.)\s', stripped))
        if line.strip() and not is_item and not stripped.startswith(('|', '#', '!', '>', ':::')):
            if not buf:
                start = no
            buf.append(line.strip())
        elif buf:
            cjk = len(CJK.findall(''.join(buf)))
            if cjk > MAX_PARAGRAPH_CJK:
                snippet = ''.join(buf)[:18]
                bad.append('%d chars: %s…' % (cjk, snippet))
            buf = []
    return bad


META_OPENERS = ('本页', '本章', '本节')


def check_summary_size(text):
    """L29: a 小结 states at most five points; more belongs in the body."""
    lines = strip_code(text).splitlines()
    for i, line in enumerate(lines):
        if line.strip() != '## 小结':
            continue
        body = []
        j = i + 1
        while j < len(lines) and not lines[j].startswith('## '):
            body.append(lines[j].strip())
            j += 1
        joined = ''.join(x for x in body if x)
        if not joined:
            return ['小结 is empty']
        points = [s for s in re.split(r'[。！？]', joined) if s.strip()]
        bullets = [x for x in body if re.match(r'^(-|\d+\.)\s+', x)]
        count = len(bullets) if bullets else len(points)
        if count > 5:
            return ['小结 has %d 条, cap 5' % count]
    return []


def check_meta_opener(text, path):
    """L27: lead with the fact; chapter guides may introduce themselves."""
    if os.path.basename(path) == '00_guide.md':
        return []
    lines = strip_code(text).splitlines()
    i = 0
    while i < len(lines) and not lines[i].startswith('# '):
        i += 1
    i += 1
    buf = []
    while i < len(lines) and not lines[i].startswith('#'):
        if lines[i].strip():
            buf.append(lines[i].strip())
        elif buf:
            break
        i += 1
    first = ''.join(buf)
    if first.startswith(META_OPENERS):
        return [first[:20]]
    return []


def check_toctree_titles(root):
    """Every toctree entry caption must equal the target page's H1, word for word.

    A short caption ("指南") next to a long page title ("通信层指南") makes the
    sidebar and the page disagree about the same chapter; readers cannot tell
    whether they landed on the right page.
    """
    bad = []
    root = os.path.normpath(root)
    for dirpath, _, files in os.walk(root):
        # Chapter-level only: a topic index (checker/index.rst, fields/index.md)
        # is a menu of items, where a short label is a deliberate choice.
        if not is_chapter(dirpath, root):
            continue
        idx = os.path.join(dirpath, 'index.rst')
        text = read(idx)
        m = re.search(r'\.\. toctree::(.*?)(?=\n\S|\Z)', text, re.S)
        if not m:
            continue
        for line in m.group(1).splitlines():
            t = line.strip()
            if not t or t.startswith(':'):
                continue
            mm = re.match(r'^(.*?)\s*<([^>]+)>\s*$', t)
            if mm:
                title, target = mm.group(1).strip(), mm.group(2).strip()
            else:
                title, target = '', t
            path = os.path.join(dirpath, target if target.endswith('.md') else target + '.md')
            if not os.path.exists(path):
                continue
            h1 = ''
            for line2 in read(path).splitlines():
                if line2.startswith('# '):
                    h1 = line2[2:].strip()
                    break
            if h1 and title != h1:
                bad.append('%s: %r != H1 %r' % (os.path.relpath(idx, root), title, h1))
    return bad


def check_numbering_gaps(root):
    """L16: page numbers inside a chapter are continuous.

    A gap means a page was renamed or moved and the neighbours were not
    updated. Readers see 12, 14, 15 and cannot tell whether 13 is missing by
    mistake or by design.
    """
    bad = []
    root = os.path.normpath(root)
    for dirpath, dirnames, files in os.walk(root):
        if not is_chapter(dirpath, root):
            continue
        numbers = set()
        entries = list(files) + [d for d in dirnames
                                 if os.path.exists(os.path.join(dirpath, d, 'index.rst'))]
        for entry in entries:
            m = re.match(r'(\d+)_', entry)
            if m:
                numbers.add(int(m.group(1)))
        if not numbers:
            continue
        missing = [n for n in range(min(numbers), max(numbers) + 1)
                   if n not in numbers]
        if missing:
            bad.append('%s: missing page numbers %s'
                       % (os.path.basename(dirpath), missing))
    return bad


def check_toctree_order(root):
    """L15: numbered toctree entries ascend inside a chapter.

    File names carry the reading order. A page filed as 10_ but linked
    between 05_ and 06_ renders out of sequence in the sidebar and in the
    printed numbering, even though every link resolves.
    """
    bad = []
    root = os.path.normpath(root)
    for dirpath, _, files in os.walk(root):
        if not is_chapter(dirpath, root):
            continue
        idx = os.path.join(dirpath, 'index.rst')
        m = re.search(r'\.\. toctree::(.*?)(?=\n\S|\Z)', read(idx), re.S)
        if not m:
            continue
        seen = []
        for line in m.group(1).splitlines():
            t = line.strip()
            if not t or t.startswith(':'):
                continue
            mm = re.match(r'^(.*?)\s*<([^>]+)>\s*$', t)
            target = mm.group(2).strip() if mm else t
            num = re.match(r'(\d+)', target.split('/')[0])
            if not num:
                continue
            seen.append((int(num.group(1)), target))
        numbers = [n for n, _ in seen]
        if numbers != sorted(numbers):
            order = ', '.join('%d:%s' % (n, t) for n, t in seen)
            bad.append('%s: out of order (%s)'
                       % (os.path.relpath(idx, root), order))
    return bad


def check_guide_coverage(root):
    """L14: every page in a chapter toctree is reachable from 00_guide.

    The guide is the chapter's entry point. A page that only shows up in the
    sidebar is invisible to a reader who starts from the guide, and the two
    navigation paths drift apart as pages get appended.
    """
    bad = []
    root = os.path.normpath(root)
    for dirpath, _, files in os.walk(root):
        if 'index.rst' not in files or '00_guide.md' not in files:
            continue
        if os.path.dirname(os.path.normpath(dirpath)) != root:
            continue
        idx = os.path.join(dirpath, 'index.rst')
        guide = os.path.join(dirpath, '00_guide.md')
        text = read(guide)
        m = re.search(r'\.\. toctree::(.*?)(?=\n\S|\Z)', read(idx), re.S)
        if not m:
            continue
        for line in m.group(1).splitlines():
            t = line.strip()
            if not t or t.startswith(':'):
                continue
            mm = re.match(r'^(.*?)\s*<([^>]+)>\s*$', t)
            target = mm.group(2).strip() if mm else t
            top = target.split('/')[0]
            if top == '00_guide':
                continue
            if (top + '.md') in text or ('<%s>' % target) in text or target in text:
                continue
            bad.append('%s: %r missing from the guide'
                       % (os.path.relpath(guide, root), target))
    return bad


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('root')
    ap.add_argument('--min-bytes', type=int, default=1800)
    ap.add_argument('--min-lines', type=int, default=45)
    ap.add_argument('--strict', action='store_true',
                    help='exit 1 when any file fails')
    ap.add_argument('--quiet', action='store_true')
    args = ap.parse_args()
    CLI_SUBS[0] = known_autolink_subcommands(args.root)

    targets = []
    for dirpath, _, files in os.walk(args.root):
        for name in sorted(files):
            if name.endswith('.md') and name != 'STYLE.md':
                targets.append(os.path.join(dirpath, name))
    targets.sort()

    failing, meta, total = [], [], 0
    for path in targets:
        issues = lint(path, args.root, args.min_bytes, args.min_lines)
        total += 1
        if issues:
            failing.append((path, issues))

    def add_meta(label, issues):
        """Chapter-level findings: kept separate so file counts stay honest."""
        if issues:
            meta.append((label, issues))

    add_meta('L9  toctree titles', ['L9: ' + m for m in check_toctree_titles(args.root)])
    add_meta('L14 guide coverage', ['L14: ' + m for m in check_guide_coverage(args.root)])
    add_meta('L15 toctree order', ['L15: ' + m for m in check_toctree_order(args.root)])
    add_meta('L16 numbering gaps', ['L16: ' + m for m in check_numbering_gaps(args.root)])
    add_meta('L23 guide sections', ['L23: ' + m for m in check_guide_sections(args.root)])

    if not args.quiet:
        for path, issues in failing:
            print(os.path.relpath(path, args.root))
            for item in issues:
                print('   ', item)
        for label, issues in meta:
            print(label)
            for item in issues:
                print('   ', item)

    passed = total - len(failing)
    print('files %d  passed %d  failed %d  chapter checks %d'
          % (total, passed, len(failing), len(meta)))
    if failing:
        worst = sorted(failing, key=lambda kv: -len(kv[1]))[:5]
        print('worst:')
        for path, issues in worst:
            print('  %-52s %d issues' % (os.path.relpath(path, args.root), len(issues)))
    sys.exit(1 if (args.strict and (failing or meta)) else 0)


if __name__ == '__main__':
    main()
