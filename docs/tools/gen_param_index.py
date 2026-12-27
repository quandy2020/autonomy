#!/usr/bin/env python3
"""Render the parameter lookup page from the parameter tables themselves.

A usage manual has to answer "which page defines this key, and what is its
default" without full-text search. The table is generated from the pages so it
cannot drift from them. It is an index, not a definition: values are read from
the pages that define them, and editing happens there.

Usage:
    python3 docs/tools/gen_param_index.py
    python3 docs/tools/gen_param_index.py --check
"""

from __future__ import annotations

import argparse
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
SRC = ROOT / 'docs' / 'source'
PAGE = SRC / '12_FAQ' / '08_param_index.md'

CHAPTERS = [
    ('00_Start', '入门'),
    ('01_Build', '构建'),
    ('02_Run', '运行'),
    ('03_autonomy', '算法域'),
    ('04_autolink', '通信'),
    ('05_automsgs', '消息'),
    ('06_autodriver', '驱动'),
    ('07_autosim', '仿真'),
    ('08_autoviz', '可视化'),
    ('09_automanip', '机械臂'),
    ('10_autoloop', '自动闭环'),
    ('11_benchmark', '评测'),
    ('12_FAQ', '常见问题'),
]

NAME = re.compile(r'`([a-z][a-z0-9_]*(?:\.[a-z0-9_]+)*)`')
SKIP_HEAD = ('参数', '配置', '键', '字段', '选项')
# File names share the dotted-lowercase shape of nested keys; drop them.
FILE_EXT = {
    'lua', 'py', 'cpp', 'hpp', 'h', 'c', 'cc', 'md', 'yaml', 'yml', 'json',
    'txt', 'sh', 'pb', 'proto', 'xml', 'csv', 'bag', 'rviz', 'launch', 'so',
}
MAX_LINKS = 3


def cells(line: str) -> list[str]:
    return [c.strip() for c in line.strip().strip('|').split('|')]


def is_table_row(line: str) -> bool:
    s = line.strip()
    return s.startswith('|') and s.endswith('|') and len(s) > 2


def is_divider(row: list[str]) -> bool:
    return bool(row) and all(set(c) <= set('-: ') for c in row)


def looks_like_file(name: str) -> bool:
    return name.rsplit('.', 1)[-1] in FILE_EXT


def param_rows(path: pathlib.Path):
    """Yield (name, default) for every parameter named in a table cell."""
    lines = path.read_text(encoding='utf-8', errors='ignore').splitlines()
    section = ''
    for line in lines:
        if line.startswith('## '):
            section = line[3:].strip()
            continue
        if not any(word in section for word in SKIP_HEAD):
            continue
        if not is_table_row(line):
            continue
        row = cells(line)
        if not row or is_divider(row):
            continue
        default = row[1] if len(row) > 1 else ''
        for name in NAME.findall(row[0]):
            if looks_like_file(name):
                continue
            yield name, default


def collect():
    """Map chapter → name → ordered [(default, page link)]."""
    index: dict[str, dict[str, list[tuple[str, str]]]] = {c: {} for c, _ in CHAPTERS}
    for path in sorted(SRC.rglob('*.md')):
        if path.name == 'STYLE.md':
            continue
        rel = path.relative_to(SRC).as_posix()
        chapter = rel.split('/')[0]
        if chapter not in index:
            continue
        for name, default in param_rows(path):
            entry = index[chapter].setdefault(name, [])
            pair = (default, rel)
            if pair not in entry:
                entry.append(pair)
    return index


def titles() -> dict[str, str]:
    mapping = {}
    for path in SRC.rglob('*.md'):
        rel = path.relative_to(SRC).as_posix()
        for line in path.read_text(encoding='utf-8', errors='ignore').splitlines():
            if line.startswith('# '):
                mapping[rel] = line[2:].strip()
                break
    return mapping


def render(index, heads) -> str:
    total = sum(len(v) for v in index.values())
    out = [
        '# 参数速查',
        '',
        f'按参数名找定义页：文档参数表里出现过的键共 {total} 个，第二列是页面写明的默认值，',
        '第三列是定义它的页。键名大小写敏感，嵌套键用点号分隔。',
        '',
        '## 怎么用这一页',
        '',
        '- 只记得键名：在本页搜索键名，第三列就是该看的页。',
        '- 一个键出现在多页：先看第一页的默认值，其余页多是用到它的地方。',
        '- 默认值写出两个：说明不同模块同名不同值，按第三列的两页分别看。',
        '- 要改配置：改第三列的页里那段配置块，不要照本页手写一遍。',
        '',
    ]
    for chapter, label in CHAPTERS:
        rows = index.get(chapter) or {}
        if not rows:
            continue
        out += [f'## {label}（{chapter}）', '', '| 参数 | 默认值 | 定义页 |', '|---|---|---|']
        for name in sorted(rows):
            pairs = rows[name]
            defaults = []
            for default, _ in pairs:
                if default and default not in defaults:
                    defaults.append(default)
            links, seen = [], set()
            for _, link in pairs:
                if link not in seen:
                    seen.add(link)
                    links.append(link)
            shown = ' · '.join(
                f'[{heads.get(link) or pathlib.Path(link).stem}](../{link})'
                for link in links[:MAX_LINKS]
            )
            out.append(f'| `{name}` | {" / ".join(defaults) or "—"} | {shown} |')
        out.append('')
    return '\n'.join(out)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()

    text = render(collect(), titles())
    if args.check:
        current = PAGE.read_text(encoding='utf-8') if PAGE.exists() else ''
        if current != text:
            print(f'{PAGE.relative_to(ROOT)} is stale; run gen_param_index.py', file=sys.stderr)
            return 1
        print('param index: up to date')
        return 0
    PAGE.write_text(text, encoding='utf-8')
    print(f'wrote {PAGE.relative_to(ROOT)}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
