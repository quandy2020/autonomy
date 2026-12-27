#!/usr/bin/env python3
"""Render the two preset figures as SVG.

The old PNGs printed a board preset name that the manual does not document; the
figures are drawn here instead so the labels come from this file and can be
checked (`--check`).

Usage:
    python3 docs/tools/gen_build_figures.py
    python3 docs/tools/gen_build_figures.py --check
"""

from __future__ import annotations

import argparse
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
SRC = ROOT / 'docs' / 'source'

SANS = "-apple-system, 'PingFang SC', 'Microsoft YaHei', 'Noto Sans SC', sans-serif"
MONO = "ui-monospace, SFMono-Regular, Menlo, Consolas, monospace"

INK = '#1c2b33'
SUB = '#5c6b73'
LINE = '#d7dee3'

# 三个预设：两个决定编什么，一个决定怎么编。
CARDS = [
    ('autonomy-minimal', 'build/autonomy-minimal', 'Debug · Ninja',
     '开 COMMON / TRANSFORM / VEHICLE，其余 11 个域 OFF；BUILD_TEST=ON',
     '#1a4d6e', '#dfe9f7'),
    ('release', 'build/release', 'Release · Ninja',
     '域开关全开，BUILD_AUTOVIZ=OFF',
     '#1d6b5c', '#d9efe9'),
    ('板端交叉', 'build/board', 'Release · Ninja',
     'CMAKE_TOOLCHAIN_FILE=/opt/cross/toolchain.cmake，关测试与 GUI',
     '#9a3545', '#fbe3e7'),
]

ON_DOMAINS = ['COMMON', 'TRANSFORM', 'VEHICLE']
OFF_DOMAINS = ['MAP', 'LOCALIZATION', 'PLANNING', 'CONTROL', 'TASK', 'SYSTEM',
               'SENSOR', 'PERCEPTION', 'PREDICTION', 'BRIDGE', 'AUDIO']

# FAQ 图：三列开关清单。
COLUMNS = [
    ('autonomy-minimal', 'Debug · 只编四个域 + 单测', '#2563eb', [
        'CMAKE_BUILD_TYPE=Debug',
        'BUILD_TEST=ON',
        'BUILD_TOOLS=OFF',
        'BUILD_GRPC=OFF',
        'BUILD_AUTOVIZ=OFF',
        'COMMON / TRANSFORM / VEHICLE = ON',
        '其余域 = OFF',
    ]),
    ('板端交叉', 'Release · 交叉编译到板端', '#1d6b5c', [
        'CMAKE_BUILD_TYPE=Release',
        'CMAKE_TOOLCHAIN_FILE',
        '  =/opt/cross/toolchain.cmake',
        'BUILD_TOOLS=ON',
        'BUILD_GRPC=ON',
        'BUILD_TEST=OFF',
        'BUILD_AUTOVIZ=OFF',
    ]),
    ('release', 'Release · 桌面发布', '#9a6218', [
        'CMAKE_BUILD_TYPE=Release',
        'BUILD_AUTOVIZ=OFF',
        'BUILD_DOCS=OFF',
        '其余取缺省',
        '（域开关全 ON）',
    ]),
]


def esc(text: str) -> str:
    return (text.replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;'))


def text(x, y, s, size=16, fill=INK, weight='400', anchor='start', mono=False):
    fam = f' font-family="{MONO}"' if mono else ''
    return (f'<text x="{x}" y="{y}" font-size="{size}" fill="{fill}" font-weight="{weight}" '
            f'text-anchor="{anchor}"{fam}>{esc(s)}</text>')


def presets_svg() -> str:
    W, H = 1500, 640
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" '
           f'viewBox="0 0 {W} {H}" font-family="{SANS}">',
           f'<rect width="{W}" height="{H}" fill="#ffffff"/>',
           text(56, 64, '三个预设：两个决定「编什么」，一个决定「怎么编」', 30, INK, '700'),
           text(56, 96, 'minimal 只留三个基础域用于验工具链；release 全开域只关可视化；板端换交叉工具链',
                17, SUB),
           f'<line x1="56" y1="116" x2="{W - 56}" y2="116" stroke="{LINE}" stroke-width="1"/>']

    # 左侧三张卡片
    card_x, card_w, card_h, gap, top = 56, 860, 128, 22, 148
    for i, (name, build_dir, kind, detail, ink, fill) in enumerate(CARDS):
        y = top + i * (card_h + gap)
        out.append(f'<rect x="{card_x}" y="{y}" width="{card_w}" height="{card_h}" rx="10" '
                   f'fill="{fill}" stroke="{ink}" stroke-opacity="0.35" stroke-width="1.2"/>')
        out.append(text(card_x + 24, y + 36, name, 22, ink, '700', mono=True))
        out.append(text(card_x + 24, y + 64, build_dir, 15, INK, '400', mono=True))
        out.append(text(card_x + 330, y + 64, kind, 15, SUB))
        out.append(text(card_x + 24, y + 100, detail, 15, INK))

    # 右侧：minimal 的 14 个域开关
    px = card_x + card_w + 44
    out.append(text(px, top + 20, 'minimal 的 14 个域开关', 18, INK, '700'))
    out.append(text(px, top + 52, 'ON', 14, '#1d6b5c', '700'))
    cx = px + 44
    for d in ON_DOMAINS:
        w = 16 + len(d) * 9.4
        out.append(f'<rect x="{cx}" y="{top + 38}" width="{w}" height="26" rx="4" fill="#e8f3ef" '
                   f'stroke="#1d6b5c" stroke-opacity="0.4" stroke-width="1"/>')
        out.append(text(cx + 8, top + 56, d, 12.5, '#1d6b5c', mono=True))
        cx += w + 8
    out.append(text(px, top + 96, 'OFF', 14, SUB, '700'))
    cy = top + 108
    cx = px
    for d in OFF_DOMAINS:
        w = 16 + len(d) * 9.4
        if cx + w > W - 56:
            cx = px
            cy += 34
        out.append(f'<rect x="{cx}" y="{cy}" width="{w}" height="26" rx="4" fill="#ffffff" '
                   f'stroke="{LINE}" stroke-width="1"/>')
        out.append(text(cx + 8, cy + 18, d, 12.5, SUB, mono=True))
        cx += w + 8
    out.append(text(px, cy + 62, '另有 7 个 AUTOLINK_ / AUTOMSGS_ 子包开关同步 OFF，', 13.5, SUB))
    out.append(text(px, cy + 84, 'BUILD_TEST=ON、FORCE_DEBUG_BUILD=ON。', 13.5, SUB))
    out.append('</svg>')
    return '\n'.join(out) + '\n'


def faq_svg() -> str:
    W, H = 1500, 560
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" '
           f'viewBox="0 0 {W} {H}" font-family="{SANS}">',
           f'<rect width="{W}" height="{H}" fill="#ffffff"/>',
           text(56, 60, 'CMakePresets.json 只有三个预设', 30, INK, '700'),
           text(56, 92, '三个都关掉了 BUILD_AUTOVIZ；域开关默认全 ON，所以「没写」等于「编」', 17, SUB),
           f'<line x1="56" y1="112" x2="{W - 56}" y2="112" stroke="{LINE}" stroke-width="1"/>']

    col_w, gap, top = 440, 32, 140
    for i, (name, subtitle, ink, rows) in enumerate(COLUMNS):
        x = 56 + i * (col_w + gap)
        out.append(f'<rect x="{x}" y="{top}" width="{col_w}" height="44" rx="6" fill="{ink}"/>')
        out.append(text(x + 18, top + 29, name, 19, '#ffffff', '700', mono=True))
        body_h = 52 + len(rows) * 24
        out.append(f'<rect x="{x}" y="{top + 44}" width="{col_w}" height="{body_h}" rx="6" '
                   f'fill="#ffffff" stroke="{LINE}" stroke-width="1"/>')
        out.append(text(x + 18, top + 44 + 30, subtitle, 14.5, SUB))
        for j, row in enumerate(rows):
            out.append(text(x + 18, top + 44 + 62 + j * 24, row, 14, INK, mono=True))

    foot_y = top + 44 + 52 + max(len(c[3]) for c in COLUMNS) * 24 + 34
    out.append(f'<rect x="56" y="{foot_y}" width="{W - 112}" height="42" rx="6" fill="#f5f7f8"/>')
    out.append(text(76, foot_y + 27, 'cmake --preset autonomy-minimal && cmake --build --preset autonomy-minimal',
                    14.5, INK, mono=True))
    out.append(text(W - 76, foot_y + 27, '三个预设名在 configurePresets 与 buildPresets 里同名。',
                    14, SUB, anchor='end'))
    out.append(text(56, H - 46, 'autonomy_modules() 扫描 autonomy/*/CMakeLists.txt，为每个域声明 '
                                'AUTONOMY_BUILD_<MOD> 且缺省 ON。', 14, SUB))
    out.append(text(56, H - 24, '要裁剪就显式置 OFF 或用 AUTONOMY_BUILD_MODULES 选子集；'
                                '这就是只留接口的 prediction 也会被编译的原因。', 14, SUB))
    out.append('</svg>')
    return '\n'.join(out) + '\n'


TARGETS = [
    ('01_Build/images/fig_build_presets.svg', presets_svg),
    ('12_FAQ/images/fig_build_presets_faq.svg', faq_svg),
]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--check', action='store_true')
    args = ap.parse_args()
    stale = []
    for rel, fn in TARGETS:
        path = SRC / rel
        body = fn()
        if args.check:
            if not path.exists() or path.read_text(encoding='utf-8') != body:
                stale.append(rel)
        else:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(body, encoding='utf-8')
            print(f'wrote {path.relative_to(ROOT)}')
    if args.check and stale:
        print('stale figures: ' + ', '.join(stale))
        return 1
    if args.check:
        print('build figures: up to date')
    return 0


if __name__ == '__main__':
    sys.exit(main())
