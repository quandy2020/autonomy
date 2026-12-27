#!/usr/bin/env python3
"""Usage-manual audit: every page must help the reader decide or act.

Four rules, all derived from the manual's only job: carry a reader from
"I want to do X" to "X is done and I can tell it worked".

U1 公式须挂钩   每个 >=4 行的 `$$` 块，前后各 8 行内要有一句把公式落到参数、判据、
                后果或数值上的话。纯推导不留。
U2 原理不越界   `## 数学原理` 一节不得超过全页 60% 行数。原理是支撑，不是页面主体。
U3 命令须判据   给了 bash 命令的页，全页至少出现一个可观测信号词（退出码、日志、
                返回码、判据、预期……），否则读者不知道跑完该看什么。
U4 不写版本史   正文不写按版本铺开的时间线（v2.38–v2.43 这类），历史进 git 与 changelog。

Usage:
    python3 docs/tools/audit_usage.py [source-dir] [--quiet]

Exit: 0 clean, 1 violations.
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

TIE_WORDS = (
    '参数', '默认', '阈值', '判据', '配置', '导致', '超过', '低于', '决定', '代价',
    '耗时', '单位', '范围', '含义', '后果', '适合', '用于', '解释', '建议', '成立',
    '误差', '影响', '触发', '因此', '选', '结果',
)
SIGNAL_WORDS = (
    '退出码', '日志', '输出', '返回码', '判据', '确认', '预期', '打印', '状态码', '出现',
)
MATH_HEAD = '## 数学原理'
MATH_SHARE_LIMIT = 0.6
VERSION_LINE = re.compile(r'v?2\.\d{2,3}\s*[–-]\s*v?2\.\d{2,3}')


def display_blocks(lines: list[str]):
    """Yield (start_index, end_index) of each $$...$$ block."""
    i = 0
    while i < len(lines):
        if lines[i].strip() == '$$':
            j = i + 1
            while j < len(lines) and lines[j].strip() != '$$':
                j += 1
            yield i, j
            i = j + 1
        else:
            i += 1


def check_page(path: Path, rel: str) -> list[str]:
    text = path.read_text(encoding='utf-8', errors='ignore')
    lines = text.splitlines()
    issues: list[str] = []

    for start, end in display_blocks(lines):
        if end - start - 1 < 4:
            continue
        window = ' '.join(lines[max(0, start - 8):start] + lines[end + 1:end + 9])
        if not any(word in window for word in TIE_WORDS):
            issues.append(f'{rel}:{start + 1} U1 公式块没有落到参数或判据上')

    if MATH_HEAD in lines:
        begin = lines.index(MATH_HEAD)
        stop = len(lines)
        for k in range(begin + 1, len(lines)):
            if lines[k].startswith('## '):
                stop = k
                break
        if (stop - begin) > len(lines) * MATH_SHARE_LIMIT:
            issues.append(
                f'{rel} U2 数学原理占本页 {stop - begin}/{len(lines)} 行，超过 '
                f'{int(MATH_SHARE_LIMIT * 100)}%'
            )

    if re.search(r'```(?:bash|sh|shell|console)', text):
        if not any(word in text for word in SIGNAL_WORDS):
            issues.append(f'{rel} U3 给了命令，但没写跑完看什么')

    for number, line in enumerate(lines, 1):
        if VERSION_LINE.search(line):
            issues.append(f'{rel}:{number} U4 正文写了版本时间线')
            break

    return issues


def main(argv: list[str]) -> int:
    args = [a for a in argv[1:] if not a.startswith('-')]
    quiet = '--quiet' in argv
    root = Path(args[0]) if args else Path('docs/source')
    pages = sorted(p for p in root.rglob('*.md') if p.name != 'STYLE.md')

    issues: list[str] = []
    for page in pages:
        issues.extend(check_page(page, str(page.relative_to(root))))

    if not quiet:
        for issue in issues:
            print(issue)
    print(f'usage: {len(pages)} page(s), {len(issues)} violation(s)')
    return 1 if issues else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
