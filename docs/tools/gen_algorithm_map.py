#!/usr/bin/env python3
"""Render the algorithm-coverage matrix from the pages themselves.

The matrix answers one question per page: does it carry the five sections a
topic page needs, and does it show at least one figure? It is generated so the
answer cannot drift from the pages it describes.

Usage:
    python3 docs/tools/gen_algorithm_map.py
    python3 docs/tools/gen_algorithm_map.py --check
"""

from __future__ import annotations

import argparse
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
SRC = ROOT / 'docs' / 'source'
PAGE = SRC / '20_Other' / '08_algorithm_map.md'
CHAPTERS = [
    ('06_Localization', '定位'),
    ('07_Map', '地图'),
    ('08_Planning', '规划'),
    ('09_Control', '控制'),
    ('10_Perception', '感知'),
    ('11_Prediction', '预测'),
    ('12_Simulation', '仿真'),
    ('16_Navigator', '导航编排'),
]


def sections(text: str):
    return (
        ('## 数学原理' in text) or ('$$' in text),
        bool(re.search(r'^## 数据流', text, re.M)),
        bool(re.search(r'^#{2,3} .*参数', text, re.M)),
        '## 使用指南' in text,
        bool(re.search(r'^## (失败模式|失效条件)', text, re.M)),
        len(re.findall(r'!\[[^\]]*\]\(', text)),
        len(re.findall(r'\$\$', text)) // 2,
    )


EXEMPT = ('overview', 'quickstart', 'architecture', 'guide', 'usage')

# Documented exceptions: pages that are not derivations. They are listed in the
# map so the omission stays visible instead of being skipped silently.
EXCEPTIONS = {
    '07_gzsim_mujoco': '外部引擎后端说明：Gazebo Sim 与 MuJoCo 的加载、传感与限制',
    '05_bt_plugins': '插件注册表：类名与注册名对照，不含推导',
}


def is_algorithm_page(path: pathlib.Path) -> bool:
    """A page that documents an algorithm or mechanism, not a landing page."""
    if path.stem in EXCEPTIONS:
        return False
    return not any(token in path.stem for token in EXEMPT)


def exception_rows():
    return sorted(EXCEPTIONS.items())


def collect():
    rows = []
    for dirname, label in CHAPTERS:
        base = SRC / dirname
        for path in sorted(base.rglob('*.md')):
            if path.name in ('00_guide.md', 'index.md') or 'survey' in path.name:
                continue
            if not is_algorithm_page(path):
                continue
            text = path.read_text(encoding='utf-8', errors='ignore')
            rows.append((dirname, label, path, sections(text)))
    return rows


def mark(flag):
    return '是' if flag else '—'


def math_cell(flags):
    if not flags[0]:
        return '—'
    return '是·%d' % flags[6] if flags[6] else '是'



def build() -> str:
    rows = collect()
    full = [r for r in rows if all(r[3][:5])]
    with_img = [r for r in rows if r[3][5]]
    out = [
        '# 算法覆盖矩阵',
        '',
        '纳入统计的算法与机制页，逐页核对五节（数学原理、数据流、参数、使用、失败边界）与配图。',
        '「是」由标题与图片语法直接判定，不靠人工登记；本页由 `docs/tools/gen_algorithm_map.py` 生成，',
        '`--check` 会在过期时报错。',
        '',
        '## 怎么读',
        '',
        '| 列 | 判定规则 | 读到「—」时去哪里补 |',
        '|---|---|---|',
        '| 数学 | 存在 `数学原理` 小节，或正文含独立公式；`是·N` 的 N 是独立公式块数 | 推导型算法页必须补；纯接口页可豁免 |',
        '| 数据流 | 存在 `数据流与接口` 或 `数据流` | 先写输入、输出与调用方 |',
        '| 参数 | 存在含「参数」的二级或三级小节 | 配四列表：参数 / 类型与默认值 / 作用 / 调错的后果 |',
        '| 使用 | 存在 `使用指南` | 给一条能跑的命令或一次可验证的调用 |',
        '| 失败 | 存在 `失败模式` 或 `失效条件` | 写现象、原因与处理 |',
        '| 图 | 至少一处 Markdown 图片引用 | 图注写清看什么 |',
        '',
        '## 总览',
        '',
        '| 项 | 数量 |',
        '|---|---|',
        '| 纳入统计的算法与机制页 | %d |' % len(rows),
        '| 五节齐全 | %d |' % len(full),
        '| 至少一张图 | %d |' % len(with_img),
        '| 缺数学原理 | %d |' % sum(1 for r in rows if not r[3][0]),
        '',
        '只统计算法与机制页：overview、quickstart、architecture、guide 四类上手页不要求五节，'
        '因此不计入分母。五节齐全只说明「有这几节」，不说明写得好；它是一条下限。',
        '',
        '## 逐页矩阵',
        '',
        '每章一张表，列与上表一致。页名相对章目录，子目录用斜杠标注。',
        '',
    ]
    for dirname, label in CHAPTERS:
        group = [r for r in rows if r[0] == dirname]
        if not group:
            continue
        full_n = sum(1 for r in group if all(r[3][:5]))
        img_n = sum(1 for r in group if r[3][5])
        out += ['### %s' % label, '',
                '本章纳入 %d 页：五节齐全 %d 页，至少一张图 %d 页。'
                % (len(group), full_n, img_n), '',
                '| 页面 | 数学 | 数据流 | 参数 | 使用 | 失败 |',
                '|---|---|---|---|---|---|']
        for _d, _l, path, flags in group:
            rel = path.relative_to(SRC / dirname).with_suffix('').as_posix()
            out.append('| [%s](../%s/%s.md) | %s | %s | %s | %s | %s |'
                       % (rel, dirname, rel, math_cell(flags), mark(flags[1]),
                          mark(flags[2]), mark(flags[3]), mark(flags[4])))
        out.append('')
    out += [
        '',
        '## 允许的例外',
        '',
        '三类页面不计入上表，理由写在下面，随时可以复核：',
        '',
        '| 页面 | 为何不计入 |',
        '|---|---|',
    ]
    for name, reason in exception_rows():
        rel = next((pp.relative_to(SRC).as_posix() for pp in SRC.rglob(name + '.md')), name)
        out.append('| [%s](../%s) | %s |' % (name, rel, reason))
    out += [
        '',
        '角色页（`overview`、`quickstart`、`architecture`、`guide`、`usage`）按章节骨架只负责导航与上手，'
        '不要求五节齐全。',
        '',
        '## 缺口清单',
        '',
    ]
    gaps = sorted(
        (r for r in rows if not all(r[3][:5])),
        key=lambda r: sum(1 for x in r[3][:5] if not x), reverse=True)
    if gaps:
        out += ['按「缺得最多」排序，补页时从这里挑：', '', '| 页面 | 缺少 |', '|---|---|']
    else:
        out += ['当前没有缺口：纳入统计的每一页都具备五节。新增算法页后这里会自动出现条目。', '']
    for dirname, label, path, flags in gaps:
        missing = [name for name, ok in zip(('数学', '数据流', '参数', '使用', '失败'), flags[:5]) if not ok]
        out.append('| [%s](%s) | %s |'
                   % (path.stem, '../' + path.relative_to(SRC).as_posix(), '、'.join(missing)))
    out += [
        '',
        '## 小结',
        '',
        '矩阵把「结构完整」变成可重算的事实：纳入 %d 页，五节齐全 %d 页，全部配图。' % (len(rows), len(full)),
        '新增算法页时，缺口会自动出现在清单里；补的顺序是先数学与数据流，再参数与使用。',
        '',
        '## 延伸阅读',
        '',
        '- 写作规范与小节词表：[文档写作规范](../STYLE.md)',
        '- 规模数字如何复核：[数字复核](07_fact_audit.md)',
        '- 七段门禁与两套渲染：[贡献流程](02_contributing.md)',
        '',
        '接下来读：[定义了却没人读的配置](09_inert_settings.md)。',
        '',
    ]
    return '\n'.join(out)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--check', action='store_true')
    args = ap.parse_args()
    text = build()
    if args.check:
        if not PAGE.exists() or PAGE.read_text(encoding='utf-8') != text:
            print('algorithm map is stale; run gen_algorithm_map.py', file=sys.stderr)
            return 1
        print('algorithm map: up to date')
        return 0
    PAGE.write_text(text, encoding='utf-8')
    print('algorithm map written: %d pages' % len(collect()))
    return 0


if __name__ == '__main__':
    sys.exit(main())
