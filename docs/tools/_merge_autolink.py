#!/usr/bin/env python3
"""One-shot merge for chapter 04_autolink: 16 pages -> 8 pages."""
import pathlib
import re

D = pathlib.Path('/Users/quandy/Workspace/github/autonomy/docs/source/04_autolink')
DROP = ('## 小结', '## 延伸阅读', '接下来读：', '章末向下：')


def body(name: str) -> str:
    text = (D / name).read_text(encoding='utf-8')
    lines = text.splitlines()
    assert lines[0].startswith('# '), name
    lines = lines[1:]
    out, skipping = [], False
    for line in lines:
        if line.startswith('## '):
            skipping = line.strip() in DROP
        if skipping:
            continue
        out.append(line)
    return '\n'.join(out).strip('\n')


GROUPS = [
    ('02_node_channel.md', '节点与通道', [
        '在同一个进程里，节点是容器，通道是数据流动的唯一形式。两者合起来就是最小可用的一套通信。',
    ], ['02_node.md', '03_channel.md']),
    ('03_service_action.md', '服务与动作', [
        '一次问答用服务，可取消的长任务用动作。两者都建立在节点之上，区别在应答模型。',
    ], ['04_service.md', '05_action.md']),
    ('04_runtime_log.md', '参数与日志', [
        '参数管运行期可调的值，日志管事后追查。两者都不改变数据流，却决定了现场能不能调、坏了能不能查。',
    ], ['06_parameter.md', '08_log.md']),
    ('05_timer_scheduler.md', '定时器与调度', [
        '定时器提供节奏，调度器决定谁先跑。控制回路的稳定性由这两件事决定。',
    ], ['11_timer.md', '12_scheduler.md']),
    ('06_launch_component.md', '启动、组件与插件', [
        '启动编排拉起进程，组件把原语收进一个类，插件让实现可以替换。三者同属装配面。',
    ], ['09_launch.md', '10_component.md', '07_plugin.md']),
]

for new, title, intro, sources in GROUPS:
    parts = [f'# {title}', '', *intro, '']
    for src in sources:
        parts += [body(src), '']
    (D / new).write_text('\n'.join(parts).rstrip() + '\n', encoding='utf-8')
    print('wrote', new, sum(1 for _ in (D / new).open()))
