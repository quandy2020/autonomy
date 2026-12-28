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

# 01_Build：colcon 工作区 + SpaceHero + colcon build。
CARDS = [
    ('colcon', 'build/autonomy', 'SpaceHero · colcon',
     'colcon build --packages-up-to autonomy',
     '#1d6b5c', '#d9efe9'),
    ('jdr-board', 'build/jdr-board', 'nvidia + cross · Release',
     'SYSROOT_DIR 指向板端 rootfs，关测试与 GUI',
     '#9a3545', '#fbe3e7'),
]

INSTALL_STEPS = [
    ('01', '克隆工作区', 'mkdir -p autonomy/src && git clone --recurse-submodules', '视网络而定'),
    ('02', '设工作区根', 'export AUTONOMY_ENV=$PWD', '1 分钟'),
    ('03', '拉取镜像', 'docker pull && docker tag autonomy.platform.x86_64.nvidia', '视网络而定'),
    ('04', '启动容器', 'python3 src/autonomy/docker/run_autonomy.py -p x86_64 -n yes', '1 分钟'),
    ('05', '进入容器', 'docker exec -it SpaceHero bash', '1 分钟'),
    ('06', 'colcon 编译', 'colcon build --packages-up-to autonomy', '10–20 分钟'),
]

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
    # 正文栏约 690–760 px，按 1:1 绘制，避免 1500 px 画布被缩小后字号减半。
    W, H = 740, 392
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" '
           f'viewBox="0 0 {W} {H}" font-family="{SANS}">',
           f'<rect width="{W}" height="{H}" fill="#ffffff"/>',
           text(24, 36, '全量编译都在 SpaceHero 里', 20, INK, '700'),
           text(24, 60, '工作区挂到 /workspace/autonomy；宿主机不装依赖、不跑 colcon',
                13, SUB),
           f'<line x1="24" y1="76" x2="{W - 24}" y2="76" stroke="{LINE}" stroke-width="1"/>']

    card_x, card_w, card_h, gap, top = 24, 692, 136, 16, 96
    for i, (name, build_dir, kind, detail, ink, fill) in enumerate(CARDS):
        y = top + i * (card_h + gap)
        out.append(f'<rect x="{card_x}" y="{y}" width="{card_w}" height="{card_h}" rx="8" '
                   f'fill="{fill}" stroke="{ink}" stroke-opacity="0.35" stroke-width="1.2"/>')
        out.append(text(card_x + 20, y + 32, name, 18, ink, '700', mono=True))
        out.append(text(card_x + 20, y + 60, build_dir, 13, INK, '400', mono=True))
        out.append(text(card_x + 220, y + 60, kind, 13, SUB))
        out.append(text(card_x + 20, y + 92, detail, 13, INK))
        where = '日常开发' if name == 'colcon' else '板端交叉'
        out.append(text(card_x + 20, y + 116, where, 12, SUB))

    out.append('</svg>')
    return '\n'.join(out) + '\n'


def install_steps_svg() -> str:
    W, H = 740, 628
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" '
           f'viewBox="0 0 {W} {H}" font-family="{SANS}">',
           f'<rect width="{W}" height="{H}" fill="#ffffff"/>',
           text(24, 34, '六步装完，中途不换机器、不跳步', 20, INK, '700'),
           text(24, 56, '首次执行包含第三方源码编译。每一步都有产物，可单独确认。', 13, SUB),
           f'<line x1="24" y1="72" x2="{W - 24}" y2="72" stroke="{LINE}" stroke-width="1"/>']
    top, row_h, gap = 88, 82, 8
    for i, (num, title, cmd, cost) in enumerate(INSTALL_STEPS):
        y = top + i * (row_h + gap)
        out.append(f'<rect x="24" y="{y}" width="692" height="{row_h}" rx="8" '
                   f'fill="#f8fafc" stroke="{LINE}" stroke-width="1"/>')
        out.append(text(40, y + 30, num, 16, '#1a4d6e', '700', mono=True))
        out.append(text(84, y + 30, title, 15, INK, '700'))
        out.append(text(700, y + 30, cost, 12, SUB, anchor='end'))
        out.append(text(84, y + 58, cmd, 12, INK, mono=True))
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
    ('01_Build/images/fig_install_steps.svg', install_steps_svg),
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
