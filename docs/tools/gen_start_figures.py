#!/usr/bin/env python3
"""绘制 `00_Start` 用的分层图。

分层顺序与 `00_Start/02_architecture.md` 的「分层」表一致，文字全部来自本文件，
所以正文改了一层，只要同步改 `LAYERS` 再重跑即可；`--check` 用来在门禁里防止图与正文脱节。

Usage:
    python3 docs/tools/gen_start_figures.py
    python3 docs/tools/gen_start_figures.py --check
"""

from __future__ import annotations

import argparse
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
IMAGES = ROOT / 'docs' / 'source' / '00_Start' / 'images'
OUT = IMAGES / 'fig_layers.svg'
OUT_PATH = IMAGES / 'fig_reading_order.svg'

SANS = "-apple-system, 'PingFang SC', 'Microsoft YaHei', 'Noto Sans SC', sans-serif"
MONO = "ui-monospace, SFMono-Regular, Menlo, Consolas, monospace"

INK = '#1c2b33'
SUB = '#5c6b73'
BG = '#ffffff'

# (行名, 行注, 底色, 标题色, 卡片)
# 顺序即表的顺序：硬件在最下，生态在最上。
LAYERS = [
    ('生态', '换运行环境', '#f4f1ea', '#8a6d3b',
     ['仿真', '数据', '训练', '容器', '部署']),
    ('应用', '换业务流程', '#e0f2f2', '#2d9294',
     ['任务编排', 'gRPC', '可视化', '工具']),
    ('核心能力', '换后端或插件', '#eef1f4', '#4a6278',
     ['定位', '地图', '规划', '控制', '感知', '预测']),
    ('平台', '换通信或驱动接口', '#e8eef4', '#1a4d6e',
     ['autolink', 'automsgs', 'autodriver']),
    ('硬件', '换设备', '#f3e6e8', '#9a3545',
     ['底盘', '激光', '相机', 'IMU']),
]

STEPS = [('术语', '名字先对齐'), ('系统架构', '分层与链路'),
         ('安装构建', 'colcon 编起来'), ('运行部署', '起进程并验证')]

W = 760
PAD = 24
LABEL_W = 122
ROW_H = 58
GAP = 10
CHIP_H = 30
CHIP_PAD = 13


def text_w(s: str, size: int) -> float:
    """粗略测宽：中文按 size，西文按 0.56×size。"""
    w = 0.0
    for ch in s:
        w += size if ord(ch) > 0x2E80 else size * 0.56
    return w


def chips(items, x0, y0, fill, ink):
    out = []
    x = x0
    for it in items:
        size = 14 if it.isascii() else 15
        w = text_w(it, size) + CHIP_PAD * 2
        if x + w > W - PAD:
            raise SystemExit('chip overflow: %s' % it)
        mono = ' font-family="%s"' % MONO if it.isascii() else ''
        out.append(
            '<rect x="%.1f" y="%.1f" width="%.1f" height="%d" rx="6" '
            'fill="%s" fill-opacity="0.55" stroke="%s" stroke-opacity="0.35"/>'
            % (x, y0, w, CHIP_H, BG, ink))
        out.append(
            '<text x="%.1f" y="%.1f" font-size="%d" fill="%s"%s>%s</text>'
            % (x + CHIP_PAD, y0 + CHIP_H / 2 + 5, size, INK, mono, it))
        x += w + 8
    return out


def render() -> str:
    top = 46
    h = top + len(LAYERS) * (ROW_H + GAP) + 8
    s = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 %d %d" '
         'width="%d" height="%d" font-family="%s">' % (W, h, W, h, SANS),
         '<rect width="%d" height="%d" fill="%s"/>' % (W, h, BG)]
    for i, (name, note, bg, ink, items) in enumerate(LAYERS):
        y = top + i * (ROW_H + GAP)
        s.append('<rect x="%d" y="%.1f" width="%d" height="%d" rx="8" fill="%s"/>'
                 % (PAD, y, W - PAD * 2, ROW_H, bg))
        s.append('<rect x="%d" y="%.1f" width="4" height="%d" rx="2" fill="%s"/>'
                 % (PAD + 10, y + 12, ROW_H - 24, ink))
        s.append('<text x="%d" y="%.1f" font-size="17" font-weight="700" fill="%s">%s</text>'
                 % (PAD + 24, y + ROW_H / 2 - 5, ink, name))
        s.append('<text x="%d" y="%.1f" font-size="12" fill="%s">%s</text>'
                 % (PAD + 24, y + ROW_H / 2 + 14, SUB, note))
        s += chips(items, PAD + LABEL_W + 30, y + (ROW_H - CHIP_H) / 2, bg, ink)
    # 硬件行右侧挂一对进出通道，说明硬件层与外部的接口。
    y_last = top + (len(LAYERS) - 1) * (ROW_H + GAP)
    s.append('<text x="%d" y="%.1f" font-size="13" fill="%s" text-anchor="end">'
             '进出：传感器通道 / /cmd_vel / /odom</text>'
             % (W - PAD - 8, y_last + ROW_H - 10, SUB))
    s.append('</svg>')
    return '\n'.join(s) + '\n'


def render_reading_order() -> str:
    """四步阅读路径：一页一步，箭头连着读下去。"""
    n = len(STEPS)
    box_w = 150
    gap = (W - PAD * 2 - n * box_w) / (n - 1)
    h = 120
    s = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 %d %d" width="%d" '
         'height="%d" font-family="%s">' % (W, h, W, h, SANS),
         '<rect width="%d" height="%d" fill="%s"/>' % (W, h, BG)]
    for i, (name, note) in enumerate(STEPS):
        x = PAD + i * (box_w + gap)
        s.append('<rect x="%.1f" y="34" width="%d" height="58" rx="8" fill="#eef1f4" '
                 'stroke="#4a6278" stroke-opacity="0.35"/>' % (x, box_w))
        s.append('<text x="%.1f" y="60" font-size="15" font-weight="700" fill="%s" '
                 'text-anchor="middle">%s</text>' % (x + box_w / 2, INK, name))
        s.append('<text x="%.1f" y="80" font-size="12" fill="%s" '
                 'text-anchor="middle">%s</text>' % (x + box_w / 2, SUB, note))
        if i < n - 1:
            x0 = x + box_w + 4
            x1 = x + box_w + gap - 4
            s.append('<line x1="%.1f" y1="63" x2="%.1f" y2="63" stroke="%s" '
                     'stroke-width="1.4"/>' % (x0, x1, SUB))
            s.append('<path d="M%.1f 59 l6 4 l-6 4z" fill="%s"/>' % (x1 - 1, SUB))
    s.append('</svg>')
    return '\n'.join(s) + '\n'


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--check', action='store_true')
    a = ap.parse_args()
    pairs = [(OUT, render()), (OUT_PATH, render_reading_order())]
    if a.check:
        for path, svg in pairs:
            if not path.exists():
                print('missing %s' % path.relative_to(ROOT))
                return 1
            if path.read_text(encoding='utf-8') != svg:
                print('stale %s; rerun without --check' % path.relative_to(ROOT))
                return 1
        print('start figures: up to date')
        return 0
    for path, svg in pairs:
        path.write_text(svg, encoding='utf-8')
        print('wrote %s' % path.relative_to(ROOT))
    return 0


if __name__ == '__main__':
    sys.exit(main())
