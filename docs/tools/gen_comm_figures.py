#!/usr/bin/env python3
"""Draw the autolink data-flow figures as plain SVG.

The prose in this chapter is about code paths: `CreateWriter<T>(name)`,
`AcquireMessage()`, `Write()`, `ReaderConfig{pending_queue_size, read_fifo}`,
`OptionalMode::INTRA / SHM / RTPS`. Figures have to say the same thing with the
same names, so they are drawn here from one place instead of being hand-made
illustrations that drift.

Style is deliberately schematic: white background, one-pixel rules, monospace
identifiers, no gradients or soft cards.

Usage:
    python3 docs/tools/gen_comm_figures.py
    python3 docs/tools/gen_comm_figures.py --check
"""

from __future__ import annotations

import argparse
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
SRC = ROOT / 'docs' / 'source'
OUT = SRC / '04_autolink' / 'images'

SANS = "'PingFang SC', 'Noto Sans SC', 'Microsoft YaHei', sans-serif"
MONO = "ui-monospace, 'SFMono-Regular', Menlo, Consolas, monospace"
INK = '#22292f'
MUTED = '#6b7680'
RULE = '#9aa4ad'
THIN = '#c9d0d6'


def esc(text: str) -> str:
    return text.replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')


def text(x, y, s, size=18, fill=INK, family=SANS, anchor='start', weight='400', opacity=1.0):
    return (f'<text x="{x}" y="{y}" font-family="{family}" font-size="{size}" fill="{fill}" '
            f'fill-opacity="{opacity}" text-anchor="{anchor}" font-weight="{weight}">{esc(s)}</text>')


def line(x1, y1, x2, y2, color=RULE, width=1.2, dash=None):
    extra = f' stroke-dasharray="{dash}"' if dash else ''
    return (f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{color}" '
            f'stroke-width="{width}"{extra}/>')


def box(x, y, w, h, color=INK, width=1.2, fill='none', dash=None):
    extra = f' stroke-dasharray="{dash}"' if dash else ''
    return (f'<rect x="{x}" y="{y}" width="{w}" height="{h}" fill="{fill}" stroke="{color}" '
            f'stroke-width="{width}"{extra}/>')


def arrow(x1, y1, x2, y2, color=INK, width=1.4):
    import math
    angle = math.atan2(y2 - y1, x2 - x1)
    size = 9
    ax1 = x2 - size * math.cos(angle - math.pi / 7)
    ay1 = y2 - size * math.sin(angle - math.pi / 7)
    ax2 = x2 - size * math.cos(angle + math.pi / 7)
    ay2 = y2 - size * math.sin(angle + math.pi / 7)
    return (line(x1, y1, x2, y2, color, width) +
            f'<path d="M{x2} {y2} L{ax1:.1f} {ay1:.1f} L{ax2:.1f} {ay2:.1f} Z" fill="{color}"/>')


def fig_flow() -> str:
    w, h = 1460, 700
    p = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}">',
         f'<rect width="{w}" height="{h}" fill="#ffffff"/>']

    # writer process
    p.append(box(40, 70, 470, 330))
    p.append(text(60, 100, '进程 A　autonomy.planning', 19, INK, weight='600'))
    p.append(box(70, 120, 410, 250, THIN))
    p.append(text(86, 148, 'Node', 17, MUTED, MONO))
    p.append(box(90, 170, 370, 78, INK))
    p.append(text(106, 196, 'Writer<T>', 18, INK, MONO, weight='600'))
    p.append(text(106, 222, 'CreateWriter<T>("/planning/trajectory")', 15, MUTED, MONO))
    p.append(box(90, 268, 370, 78, INK))
    p.append(text(106, 294, 'msg = AcquireMessage()', 16, INK, MONO))
    p.append(text(106, 320, 'Write(msg)', 16, INK, MONO))

    # channel
    p.append(box(600, 150, 300, 130, INK, 1.6))
    p.append(text(750, 184, 'Channel', 19, INK, SANS, 'middle', '600'))
    p.append(text(750, 212, '/planning/trajectory', 15, INK, MONO, 'middle'))
    p.append(text(750, 240, '名字定身份，类型仅声明', 14, MUTED, SANS, 'middle'))
    p.append(text(750, 264, '序号 + 通知', 14, MUTED, SANS, 'middle'))

    # reader process
    p.append(box(990, 70, 430, 330))
    p.append(text(1010, 100, '进程 B　autonomy.control', 19, INK, weight='600'))
    p.append(box(1010, 130, 390, 106, INK))
    p.append(text(1026, 158, 'Reader 回调', 17, INK, weight='600'))
    p.append(text(1026, 184, 'CreateReader<T>(name, cb)', 15, MUTED, MONO))
    p.append(text(1026, 210, '只保留最新一帧', 15, MUTED))
    p.append(box(1010, 256, 390, 106, INK))
    p.append(text(1026, 284, 'Reader 队列', 17, INK, weight='600'))
    p.append(text(1026, 310, 'ReaderConfig{pending_queue_size, read_fifo}', 14, MUTED, MONO))
    p.append(text(1026, 336, '按深度排队，逐帧取', 15, MUTED))

    # arrows with step numbers
    p.append(arrow(460, 307, 596, 260))
    p.append(arrow(900, 215, 986, 183))
    p.append(arrow(900, 232, 986, 306))
    for cx, cy, n in ((520, 300, '1'), (938, 196, '3'), (938, 292, '4')):
        p.append(f'<circle cx="{cx}" cy="{cy}" r="12" fill="#ffffff" stroke="{INK}" stroke-width="1.2"/>')
        p.append(text(cx, cy + 5, n, 13, INK, SANS, 'middle', '600'))
    p.append(text(470, 250, 'Write()', 14, MUTED, MONO))

    # transport lane
    p.append(line(40, 448, 1420, 448, THIN))
    p.append(text(40, 484, '同一段代码，三种传输：谁拷贝、谁序列化', 17, INK, weight='600'))
    rows = [('INTRA', '同进程', '传对象句柄，无拷贝', '回调与队列都直接拿 shared_ptr'),
            ('SHM', '同机跨进程', '一次拷贝进共享块', '读者按引用映射同一块'),
            ('RTPS', '跨主机', 'protobuf 序列化', '需编 AUTOLINK_ENABLE_FASTDDS 并设 rtps')]
    for i, (mode, where, what, note) in enumerate(rows):
        y = 512 + i * 58
        p.append(text(40, y + 22, mode, 17, INK, MONO, weight='600'))
        p.append(text(130, y + 22, where, 15, MUTED))
        p.append(text(300, y + 22, what, 15, INK))
        p.append(text(620, y + 22, note, 14, MUTED))
        if i < 2:
            p.append(line(40, y + 40, 700, y + 40, THIN))
    p.append(line(40, 512, 40, 660, THIN))
    p.append('</svg>')
    return '\n'.join(p) + '\n'


def fig_modes() -> str:
    w, h = 1460, 560
    p = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}">',
         f'<rect width="{w}" height="{h}" fill="#ffffff"/>']

    def frames(x0, y, labels, dropped=(), highlight=()):
        out = []
        for i, name in enumerate(labels):
            x = x0 + i * 96
            out.append(box(x, y, 76, 46, INK if name in highlight else THIN, 1.4 if name in highlight else 1.0))
            out.append(text(x + 38, y + 30, name, 15, INK if name in highlight else MUTED, MONO, 'middle'))
            if name in dropped:
                out.append(line(x + 6, y + 40, x + 70, y + 6, MUTED, 1.2))
        return out

    p.append(text(40, 58, '回调读者：只留最新一帧', 18, INK, weight='600'))
    p.append(text(40, 84, 'CreateReader<T>(name, cb)', 15, MUTED, MONO))
    p += frames(40, 104, ['f1', 'f2', 'f3', 'f4', 'f5'], dropped=('f1', 'f2', 'f3', 'f4'), highlight=('f5',))
    p.append(arrow(530, 127, 700, 127))
    p.append(text(560, 112, '积压时丢中间帧', 14, MUTED))
    p.append(box(710, 104, 160, 46, INK, 1.4))
    p.append(text(790, 133, '处理 f5', 15, INK, MONO, 'middle'))
    p.append(text(900, 133, '延迟不随积压增长', 15, MUTED))

    p.append(line(40, 196, 1420, 196, THIN))

    p.append(text(40, 240, '队列读者：按深度排队', 18, INK, weight='600'))
    p.append(text(40, 266, 'ReaderConfig{pending_queue_size = 3, read_fifo}', 15, MUTED, MONO))
    p += frames(40, 286, ['f1', 'f2', 'f3', 'f4', 'f5'])
    p.append(arrow(530, 309, 640, 309))
    p.append(box(650, 286, 300, 46, INK, 1.4))
    p.append(text(800, 315, 'f3 · f4 · f5', 15, INK, MONO, 'middle'))
    p.append(text(970, 300, 'read_fifo = true：按写入顺序逐帧取', 15, MUTED))
    p.append(text(970, 326, 'read_fifo = false：优先取最新，跳过旧的', 15, MUTED))

    p.append(line(40, 372, 1420, 372, THIN))
    p.append(text(40, 412, '选哪种只看一件事：这帧丢了，事后能不能接受', 17, INK, weight='600'))
    p.append(text(40, 446, '控制、感知、状态用回调；录制、离线回放用队列。', 15, MUTED))
    p.append(text(40, 474, '深度调大只增加内存与延迟，不会降低端到端延迟。', 15, MUTED))
    p.append('</svg>')
    return '\n'.join(p) + '\n'


def fig_pages() -> str:
    index = (SRC / '04_autolink' / 'index.rst').read_text(encoding='utf-8')
    entries = []
    for raw in index.splitlines():
        raw = raw.strip()
        if not raw or raw.startswith(('..', ':', 'Autolink', '=')) or ' <' not in raw:
            continue
        label, target = raw.rsplit(' <', 1)
        name = target.rstrip('>')
        digits = name.split('_')[0]
        if not digits.isdigit():
            continue
        page = SRC / '04_autolink' / f'{name}.md'
        assert page.exists(), f'missing page for toctree entry: {name}'
        entries.append((digits, label))
    assert len(entries) == 9, f'expected 9 pages, got {len(entries)}'

    groups = [('会用', entries[2:4]), ('会跑', entries[4:6]), ('装配与工具', entries[6:9])]
    w, h = 1460, 460
    p = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}">',
         f'<rect width="{w}" height="{h}" fill="#ffffff"/>']
    p.append(text(40, 56, '一页一件事，九页读完通信层', 18, INK, weight='600'))
    p.append(text(40, 84, '左起两页定架构，中间四页讲原语与运行，右侧三页是装配与工具', 15, MUTED))
    for gi, (title, items) in enumerate(groups):
        x = 40 + gi * 476
        p.append(text(x, 138, title, 17, INK, weight='600'))
        p.append(line(x, 150, x + 400, 150, RULE))
        for i, (digits, label) in enumerate(items):
            y = 168 + i * 82
            p.append(box(x, y, 400, 62, THIN))
            p.append(text(x + 16, y + 38, digits, 17, MUTED, MONO))
            p.append(text(x + 62, y + 38, label, 17, INK))
    p.append(text(40, 420, '顺序即依赖：先看数据怎么走，再看谁按什么节奏跑，最后看怎么被拉起。', 15, MUTED))
    p.append('</svg>')
    return '\n'.join(p) + '\n'


FIGURES = {
    'fig_pub_steps.svg': fig_flow,
    'fig_channel_modes.svg': fig_modes,
    'fig_comm_pages.svg': fig_pages,
}


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()
    stale = []
    for name, draw in FIGURES.items():
        svg = draw()
        path = OUT / name
        if args.check:
            current = path.read_text(encoding='utf-8') if path.exists() else ''
            if current != svg:
                stale.append(name)
            continue
        path.write_text(svg, encoding='utf-8')
        print(f'wrote {path.relative_to(ROOT)} ({len(svg)} bytes)')
    if args.check:
        for name in stale:
            print(f'stale figure: {name}')
        print('comm figures: up to date' if not stale else f'comm figures: {len(stale)} stale')
        return 1 if stale else 0
    return 0


if __name__ == '__main__':
    sys.exit(main())
