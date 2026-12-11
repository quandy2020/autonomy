#!/usr/bin/env python3
"""Render the fact-audit page from `audit_counts.py`.

The page lists every registered fact, so it must never be edited by hand: the
counts and the tables come straight from `FACTS`. Run after changing
`audit_counts.py`; `--check` re-renders in memory and fails when the page is
stale, which is what CI should use.
"""

from __future__ import annotations

import argparse
import pathlib
import re
import sys

TOOLS = pathlib.Path(__file__).resolve().parent
ROOT = TOOLS.parent.parent
sys.path.insert(0, str(TOOLS))

import audit_counts as A  # noqa: E402

PAGE = ROOT / 'docs' / 'source' / '20_Other' / '07_fact_audit.md'

REPO_NOTES = {
    'domains.dirs': '`autonomy/` 下的域目录（不含 `docs`）',
    'proto.files.total': '`automsgs/proto` 下全部 `.proto`',
    'proto.actions.files': '`actions/` 只有一个文件',
    'common.subdirs': '`autonomy/common` 的子目录',
    'autoviz.displays': '`plugins/displays/` 的目录数',
    'autoviz.tools': '`plugins/tools/` 的目录数',
    'autoviz.view_controllers': '`plugins/view_controllers/` 的目录数',
    'control.controller_dirs': '`control/controller/` 的目录数',
    'control.checkers': '`control/checker/` 的 `*_checker.hpp`',
    'planning.plugins': '`planner.pb.txt` 的 `planner_plugins` 行数',
    'task.plugins': '排除基础设施目录后的任务插件数',
    'bridge.handlers': '`server.cpp` 里 `RegisterHandlers<…>` 的处理器个数',
    'rpc.bidi': '请求与响应都带 `stream` 的那一条',
    'motion_model.models': '`*_motion_model.hpp` 的个数',
    'prediction.stages': '`pipeline`/`predictor`/`evaluator`/`container`',
}


def build() -> str:
    rows_num = []
    rows_pres = []
    rows_repo = []
    for key, expected, _derive, page, pattern in A.FACTS:
        if page and pattern and re.compile(pattern).groups:
            rows_num.append((key, expected, page))
        elif page and pattern:
            rows_pres.append((key, page))
        else:
            rows_repo.append((key, expected))

    total = len(A.FACTS)
    out = []

    def add(line=''):
        out.append(line)

    add('# 数字复核')
    add()
    add('文档里到处是「295 个文件」「8 个任务」「9 个模块」这类数字。它们最容易悄悄过时：代码加了一个')
    add('目录，正文里的数字还停在上个月。`docs/tools/audit_counts.py` 把这类数字登记成「事实」，每次运行')
    tail = ('%d 条仅核对仓库。' % len(rows_repo)) if rows_repo else '没有只核仓库的条目。'
    add('都从源码重算一遍，并回到引用它的页面核对字面值。当前登记 **%d 条**：%d 条比对页面上的数字，'
        '%d 条只验证页面措辞（事实本身不是计数），%s'
        % (total, len(rows_num), len(rows_pres), tail))
    add()
    add('本页由 `docs/tools/gen_fact_audit.py` 从 `FACTS` 渲染，改登记表后重跑生成脚本；')
    add('`--check` 在页面过期时返回非零。下面每一行都来自那份清单，不是手抄。')
    add()
    add('![%d 条事实分布在哪些章，以及核对到哪一层](images/fig_fact_audit.png)' % total)
    add()
    add('青色是按章分布、仓库与页面都对上的条目；底部那条蓝色是只核仓库的合计——它们的页面把数字')
    add('写成中文，匹配式盯不住中文数字。两类混在一起看会以为覆盖率更高，所以要分开画。')
    add()
    add('## 问题与适用场景')
    add()
    add('| 什么时候需要跑 | 为什么 |')
    add('|---|---|')
    add('| 改了 `automsgs/proto`、配置或 launch | 文件数、消息数、模块数都可能变 |')
    add('| 评审别人 PR 里的「N 个…」 | 先确认这个 N 现在还算得出来 |')
    add('| 新页面要引用一个计数 | 先登记，再写正文，避免写一个没人核的数字 |')
    add('| 发版前 | 数字漂移与链接失效一样，属于交付质量 |')
    add()
    add('第四行是这张表存在的主要理由：数字错了不会让构建失败，只会让读者按错的前提做判断。')
    add()
    add('## 怎么跑')
    add()
    add('```bash')
    add('python3 docs/tools/audit_counts.py           # 核对，失败返回 1')
    add('python3 docs/tools/audit_counts.py --list    # 逐条打印键、期望值与引用页')
    add('```')
    add()
    add('通过时输出一行：')
    add()
    add('```text')
    add('counts: %d fact(s) verified' % total)
    add('```')
    add()
    add('失败时每条一行，形如：')
    add()
    add('```text')
    add('FAIL launch.modules: page 04_Running/03_autonomy_process.md says 8, repo has 9')
    add('1 fact(s) drifted')
    add('```')
    add()
    add('这不是构造出来的示例：把 9 改成 8 做负向验证时，报的就是这一行。')
    add()
    add('## 登记了什么')
    add()
    add('比对页面数字的 %d 条：' % len(rows_num))
    add()
    add('| 事实 | 值 | 引用页 |')
    add('|---|---|---|')
    for key, expected, page in rows_num:
        add('| `%s` | %s | `%s` |' % (key, expected, page))
    add()
    add('只验证措辞的 %d 条（不是计数，页面只要还写着这句话就算过）：' % len(rows_pres))
    add()
    add('| 事实 | 引用页 |')
    add('|---|---|')
    for key, page in rows_pres:
        add('| `%s` | `%s` |' % (key, page))
    add()
    if rows_repo:
        add('只核仓库的 %d 条：' % len(rows_repo))
        add()
        add('| 事实 | 值 | 说明 |')
        add('|---|---|---|')
        for key, expected in rows_repo:
            add('| `%s` | %s | %s |' % (key, expected, REPO_NOTES.get(key, '仓库内计数')))
        add()
    else:
        add('当前没有「只核仓库」的条目：每一条都在页面上找到了可比的字面值。')
        add()
    covered = sorted(A.chapters_covered())
    add('章覆盖：%d 个编号章每个至少 1 条事实（%s），缺章时脚本直接失败；19 常见问题与 20 参考页按检索使用，豁免。'
        % (len(covered), '、'.join(c.split('_')[0] for c in covered)))
    add()
    add('键名用 `<域>.<对象>` 的形式，便于失败信息里直接定位；新增一条时，先在 `FACTS` 里加一行，')
    add('再写引用它的正文。反过来做的话，正文先出现，脚本就管不到它。')
    add()
    add('## 三类失败怎么处理')
    add()
    add('| 失败信息 | 含义 | 处理 |')
    add('|---|---|---|')
    add('| `repo has X, docs assume Y` | 仓库变了，期望值过时 | 确认新值合理，改 `FACTS` 里的常量，再改正文 |')
    add('| `pattern not found on <page>` | 页面措辞改了，匹配式失效 | 补匹配式；不要为了通过而删掉匹配 |')
    add('| `derive failed: …` | 推导逻辑与仓库结构脱节（文件被挪走、被改名） | 重写 `derive` 函数 |')
    add()
    add('第二行最容易被误处理：把匹配式删掉确实能让脚本变绿，但那条事实从此只核仓库、不核页面。')
    add()
    add('## 它不覆盖什么')
    add()
    add('| 不覆盖 | 原因 |')
    add('|---|---|')
    add('| 未登记的新数字 | 脚本只跑清单里的事实 |')
    add('| 数值本身是否合理 | 只比「页面与仓库是否一致」，不比「0.25 是不是好参数」 |')
    add('| 中文数字与「约」「多」 | 需要人判；写成阿拉伯数字才能被盯住 |')
    add('| 语义一致性 | 两处都说 8，但说的不是同一件事，脚本看不出来 |')
    add()
    add('第三行是最常踩的：正文写「二十余个」时，脚本无从核对；改成「19 个」之后才进入可核范围。')
    add()
    add('## 小结')
    add()
    add('规模数字要么可被重算，要么就不写。这套脚本把「可重算」落成 %d 条登记：仓库侧给推导方法，' % total)
    add('页面侧给匹配式，两侧都要一致才算通过。数字写中文、写成约数、或只在一个页面出现却不登记，')
    add('都会掉出保护范围。')
    add()
    add('## 延伸阅读')
    add()
    add('- 门禁全表与自查命令：[写作规范](../STYLE.md)')
    add('- 源码路径与证据引用审计：[相关链接](06_links.md)')
    add('- 字段参考的自动生成：[字段参考](../14_Commsgs/fields/index.md)')
    add()
    return '\n'.join(out)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--check', action='store_true')
    args = ap.parse_args()
    text = build()
    if args.check:
        if not PAGE.exists() or PAGE.read_text(encoding='utf-8') != text:
            print('fact audit page is stale: %s' % PAGE, file=sys.stderr)
            return 1
        print('fact audit page: up to date')
        return 0
    PAGE.write_text(text, encoding='utf-8')
    print('fact audit page written: %d facts' % len(A.FACTS))
    return 0


if __name__ == '__main__':
    sys.exit(main())
