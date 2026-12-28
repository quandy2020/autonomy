#!/usr/bin/env python3
"""Render the reading-path figure as SVG from the chapter list itself.

The old figure was a hand-drawn PNG of the twenty-chapter layout; after the
restructure to thirteen chapters it showed chapters that no longer exist while
the page text described the new ones. This generator draws the map from
`docs/source/*/index.rst` so the numbers cannot drift again, and it asserts that
every page it points at exists.

Usage:
    python3 docs/tools/gen_reading_path_svg.py
    python3 docs/tools/gen_reading_path_svg.py --check
"""

from __future__ import annotations

import argparse
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
SRC = ROOT / 'docs' / 'source'
OUT = SRC / '00_Start' / 'images' / 'fig_reading_path.svg'

# 章名短标签：键是 index.rst 的 H1，值印在图上的两字标签。H1 改了这里会断言失败。
SHORT = {
    '入门': '上手',
    '安装构建': '构建',
    '运行部署': '运行',
    'Autonomy 核心栈': '核心栈',
    'Autolink 通信层': '通信',
    'Automsgs 消息体系': '消息',
    'Autodriver 驱动与底盘': '驱动',
    'Autosim 仿真': '仿真',
    'Autoviz 可视化': '可视化',
    'Automanip 机械臂': '机械臂',
    'Autoloop 数据闭环': '闭环',
    'Benchmark 评测': '评测',
    '常见问题': '常见问题',
}

SEGMENTS = [
    ('地基', '#dfe9f7', '#1a4d6e', ['00_Start', '01_Build', '02_Run']),
    ('能力', '#d9efe9', '#1d6b5c', ['03_autonomy', '04_autolink', '05_automsgs', '06_autodriver']),
    ('支撑', '#fbe3e7', '#9a3545', ['07_autosim', '08_autoviz', '09_automanip', '10_autoloop', '11_benchmark']),
    ('检索', '#efe6f7', '#5b3f7a', ['12_FAQ']),
]

# 三条路线：每站是 (章目录, 页文件, 停靠名)。页文件必须存在，按名取标题。
ROUTES = [
    ('A 先跑起来', '半天 · 只验证工具链', '#1a4d6e', [
        ('00_Start', '02_architecture.md', '系统架构'),
        ('01_Build', '01_quickstart.md', '快速安装'),
        ('02_Run', '02_quickstart.md', '快速运行'),
        ('08_autoviz', '02_quickstart.md', '可视化'),
    ]),
    ('B 改算法', '两天 · 需要一条能跑的核心栈', '#1d6b5c', [
        ('03_autonomy/localization', '04_usage.md', '定位'),
        ('03_autonomy/map', '03_costmap2d.md', '地图'),
        ('03_autonomy/planning', '02_planner_algorithms.md', '规划'),
        ('03_autonomy/control', '04_controller_algorithms.md', '控制'),
        ('03_autonomy/perception', '04_usage.md', '感知'),
    ]),
    ('C 接业务', '一天 · 从目标到 gRPC', '#9a3545', [
        ('03_autonomy/task/navigator', '04_navigate_to_pose.md', '导航编排'),
        ('03_autonomy/bridge', '04_grpc.md', '桥接'),
        ('05_automsgs', '01_overview.md', '消息契约'),
    ]),
]

# 右栏：不属任何单一阶段、随时可回查的页。
ALWAYS = [
    ('04', '通信', 'channel / service / action 的语义'),
    ('05', '消息', 'protobuf 契约与字段在哪定义'),
    ('11', '评测', '固定场景跑指标，判断改好还是改坏'),
    ('12', '常见问题', '按症状查，不按顺序读'),
]

W, H = 1600, 840
FONT = "-apple-system, 'PingFang SC', 'Microsoft YaHei', 'Noto Sans SC', sans-serif"


def chapter_titles() -> dict[str, str]:
    titles = {}
    for index in sorted(SRC.glob('*/index.rst')):
        if index.parent.name == 'Meta':
            continue  # 隐藏的维护区，不进阅读地图
        for line in index.read_text(encoding='utf-8').splitlines():
            if line.strip() and not line.startswith('..'):
                titles[index.parent.name] = line.strip()
                break
    return titles


def page_title(rel: str) -> str:
    path = SRC / rel
    assert path.exists(), f'missing page: {rel}'
    for line in path.read_text(encoding='utf-8').splitlines():
        if line.startswith('# '):
            return line[2:].strip()
    raise SystemExit(f'no H1 in {rel}')


def chip(x, y, w, h, fill, stroke, label, sub='', fg='#22303c', small=17, radius=10):
    out = [
        f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{radius}" ry="{radius}" '
        f'fill="{fill}" stroke="{stroke}" stroke-width="1.4"/>'
    ]
    cx = x + w / 2
    if sub:
        out.append(f'<text x="{cx}" y="{y + h / 2 - 6}" text-anchor="middle" font-size="{small}" '
                   f'font-weight="700" fill="{fg}">{label}</text>')
        out.append(f'<text x="{cx}" y="{y + h / 2 + 14}" text-anchor="middle" font-size="14" '
                   f'fill="{fg}" fill-opacity="0.75">{sub}</text>')
    else:
        out.append(f'<text x="{cx}" y="{y + h / 2 + 6}" text-anchor="middle" font-size="{small}" '
                   f'font-weight="600" fill="{fg}">{label}</text>')
    return out


def arrow(x1, y, x2, color):
    return (f'<line x1="{x1}" y1="{y}" x2="{x2 - 8}" y2="{y}" stroke="{color}" stroke-width="2" '
            f'stroke-opacity="0.55"/>'
            f'<path d="M{x2 - 9} {y - 5} L{x2} {y} L{x2 - 9} {y + 5} Z" fill="{color}" fill-opacity="0.75"/>')


def render() -> str:
    titles = chapter_titles()
    order = [d for _, _, _, dirs in SEGMENTS for d in dirs]
    assert set(order) == set(titles), (set(order) ^ set(titles))
    labels = {}
    for name in order:
        title = titles[name]
        assert title in SHORT, f'add a short label for chapter title: {title}'
        labels[name] = (name[:2], SHORT[title])

    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
        f'font-family="{FONT}">',
        f'<rect width="{W}" height="{H}" fill="#ffffff"/>',
        '<text x="64" y="72" font-size="33" font-weight="700" fill="#1c2b33">'
        f'三条阅读路线，共用一张 13 章的地图</text>',
        '<text x="64" y="106" font-size="17" fill="#5c6b73">'
        '先按目标选路线，再按箭头读；站点上的编号就是章号</text>',
    ]

    # 章带：四段分色，每章一个编号块
    band_y = 138
    x = 64
    for seg_name, fill, fg, dirs in SEGMENTS:
        seg_w = 96 * len(dirs) + 24
        parts.append(f'<text x="{x}" y="{band_y - 10}" font-size="15" font-weight="700" fill="{fg}">'
                     f'{seg_name} {labels[dirs[0]][0]}–{labels[dirs[-1]][0]}</text>')
        parts.append(f'<line x1="{x}" y1="{band_y}" x2="{x + seg_w - 24}" y2="{band_y}" '
                     f'stroke="{fg}" stroke-width="2" stroke-opacity="0.45"/>')
        for name in dirs:
            num, short = labels[name]
            parts += chip(x, band_y + 12, 92, 54, fill, fill, num, short, fg, small=18)
            x += 96
        x += 24

    # 三条路线
    row_y = 262
    for title, subtitle, color, stops in ROUTES:
        parts.append(f'<text x="64" y="{row_y + 18}" font-size="20" font-weight="700" fill="{color}">'
                     f'{title}</text>')
        parts.append(f'<text x="64" y="{row_y + 42}" font-size="14.5" fill="#6b7a82">{subtitle}</text>')
        cx = 300
        for chapter, page, stop in stops:
            if chapter in labels:
                num = labels[chapter][0]
                rel = f'{chapter}/{page}'
            else:
                num = labels[chapter.split("/")[0]][0]
                rel = f'{chapter}/{page}'
            page_title(rel)  # 断言页面存在，标题不必印在图上
            parts += chip(cx, row_y, 168, 52, '#ffffff', color, f'{num} {stop}', fg='#22303c', small=17)
            cx += 168
            if stop is not stops[-1][2]:
                parts.append(arrow(cx, row_y + 26, cx + 34, color))
                cx += 34
        row_y += 104

    # 右栏：贯穿全程的四页
    panel_x, panel_y, panel_w, panel_h = 1180, 246, 356, 474
    parts.append(f'<rect x="{panel_x}" y="{panel_y}" width="{panel_w}" height="{panel_h}" rx="14" '
                 f'fill="#f7f4f6" stroke="#e8dfe3"/>')
    parts.append(f'<text x="{panel_x + 26}" y="{panel_y + 44}" font-size="19" font-weight="700" '
                 f'fill="#3d3438">四页贯穿全程，随时回查</text>')
    ty = panel_y + 90
    for num, name, note in ALWAYS:
        parts.append(f'<text x="{panel_x + 26}" y="{ty}" font-size="17" font-weight="700" '
                     f'fill="#7aa88d">{num}</text>')
        parts.append(f'<text x="{panel_x + 66}" y="{ty}" font-size="17" font-weight="600" '
                     f'fill="#3d3438">{name}</text>')
        parts.append(f'<text x="{panel_x + 26}" y="{ty + 22}" font-size="14" fill="#6d5f66">{note}</text>')
        ty += 96

    # 页脚
    parts.append('<line x1="64" y1="786" x2="1536" y2="786" stroke="#e8dfe3" stroke-width="1.2"/>')
    parts.append('<text x="64" y="812" font-size="15" fill="#6b7a82">'
                 '路线之间没有先后依赖：A 只验证工具链，B 需要一条能跑的核心栈，C 需要外部接口。</text>')
    parts.append('<text x="64" y="836" font-size="15" fill="#6b7a82">'
                 '每一站的第一页都是「本章解决什么」，读完再决定要不要往下翻。</text>')
    parts.append('</svg>')
    return '\n'.join(parts) + '\n'


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()
    text = render()
    if args.check:
        current = OUT.read_text(encoding='utf-8') if OUT.exists() else ''
        if current != text:
            print(f'{OUT.relative_to(ROOT)} is stale; run gen_reading_path_svg.py', file=sys.stderr)
            return 1
        print('reading path figure: up to date')
        return 0
    OUT.write_text(text, encoding='utf-8')
    print(f'wrote {OUT.relative_to(ROOT)}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
