#!/usr/bin/env python3
"""Re-derive the counted facts the documentation quotes, and fail on drift.

The docs state many counts (proto files, message fields, plugin directories,
monitor collectors, ...). Those numbers were written by hand and will drift as
the repository changes. This script re-computes each one from source and
compares it with the literal that appears on the page that quotes it.

Usage:
    python3 docs/tools/audit_counts.py            # check, exit 1 on drift
    python3 docs/tools/audit_counts.py --list     # print every fact

Each fact is (key, expected, derive, page, pattern). `derive` returns the value
computed from the repository; `pattern` must match the same number on `page`
(first capture group). A fact with an empty pattern is only checked against the
repository value.
"""

from __future__ import annotations

import argparse
import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
SRC = os.path.join(ROOT, 'docs', 'source')
PROTO = os.path.join(ROOT, 'automsgs', 'proto')



def derive_ansible_modes():
    txt = open(os.path.join(ROOT, 'ansible', 'deploy.sh'), encoding='utf-8').read()
    m = re.search(r'^Modes:\n(.*?)\n\n', txt, re.S | re.M)
    return len(re.findall(r'^  ([a-z][a-z-]+)\s+\S', m.group(1), re.M)) if m else -1


def derive_ansible_roles():
    base = os.path.join(ROOT, 'ansible', 'roles')
    return sum(1 for d in os.listdir(base) if os.path.isdir(os.path.join(base, d)))


def derive_ansible_playbooks():
    base = os.path.join(ROOT, 'ansible', 'playbooks')
    return sum(1 for f in os.listdir(base) if f.endswith('.yml'))


def derive_autoloop_cloud_modules():
    base = os.path.join(ROOT, 'autoloop', 'autoloop', 'cloud')
    return sum(1 for d in os.listdir(base) if os.path.isdir(os.path.join(base, d)))


def _proto_files(sub, recursive=True):
    base = os.path.join(PROTO, sub)
    out = []
    for dirpath, _dirs, files in os.walk(base):
        if not recursive and os.path.dirname(dirpath) != base:
            continue
        out.extend(os.path.join(dirpath, f) for f in files if f.endswith('.proto'))
    return out


def _texts(sub):
    return [open(p, encoding='utf-8', errors='ignore').read() for p in _proto_files(sub)]


def _count(sub, pattern):
    rx = re.compile(pattern, re.M)
    return sum(len(rx.findall(t)) for t in _texts(sub))


ALGO_CHAPTERS = ('03_autonomy/localization', '03_autonomy/map', '03_autonomy/planning',
                 '03_autonomy/control', '03_autonomy/perception', '03_autonomy/prediction',
                 '07_autosim', '03_autonomy/task/navigator')


def _algo_pages():
    base = os.path.join(ROOT, 'docs', 'source')
    out = []
    for chapter in ALGO_CHAPTERS:
        for dirpath, _dirs, files in os.walk(os.path.join(base, chapter)):
            for name in sorted(files):
                if not name.endswith('.md') or name in ('00_guide.md', 'index.md'):
                    continue
                if 'survey' in name:
                    continue
                if any(tok in name[:-3] for tok in ('overview', 'quickstart', 'architecture', 'guide', 'usage')):
                    continue
                if name in ('07_gzsim_mujoco.md', '05_bt_plugins.md'):
                    continue
                out.append(os.path.join(dirpath, name))
    return out


def _algo_flags(path):
    text = open(path, encoding='utf-8', errors='ignore').read()
    return (
        ('## 数学原理' in text) or ('$$' in text),
        bool(re.search(r'^## 数据流', text, re.M)),
        bool(re.search(r'^#{2,3} .*参数', text, re.M)),
        '## 使用指南' in text,
        bool(re.search(r'^## (失败模式|失效条件)', text, re.M)),
        len(re.findall(r'!\[[^\]]*\]\(', text)),
    )


def derive_algo_pages():
    return len(_algo_pages())


def derive_algo_full():
    return sum(1 for path in _algo_pages() if all(_algo_flags(path)[:5]))


def derive_algo_with_image():
    return sum(1 for path in _algo_pages() if _algo_flags(path)[5])


STATUS_PROTO = os.path.join(PROTO, 'msgs', 'status_msgs', 'status_msgs.proto')


def status_bands():
    """Split StatusCode by the banner in the proto, not by number alone.

    Control codes sit at 1000-1099 but belong to the fine section, so a cut on
    the value alone is wrong. The proto marks the boundary with the FINE CODES
    banner; everything before it is the thin section.
    """
    text = open(STATUS_PROTO, encoding='utf-8').read()
    cut = text.index('(2) FINE CODES')
    value = re.compile(r'^\s{2}([A-Z][A-Z0-9_]*)\s*=\s*(\d+)\s*;', re.M)
    head = [(m.group(1), int(m.group(2))) for m in value.finditer(text[:cut])]
    tail = [(m.group(1), int(m.group(2))) for m in value.finditer(text[cut:])]
    thin = [n for n, v in head if v >= 2]
    return len(thin), len(tail)


def derive_status_thin():
    return status_bands()[0]


def derive_status_fine():
    return status_bands()[1]


MPPI_CONF = os.path.join(ROOT, 'autonomy', 'control', 'conf', 'controller.pb.txt')


def mppi_critics():
    """Count critic blocks, the critics list, and how many of those are enabled."""
    text = open(MPPI_CONF, encoding='utf-8').read()
    blocks = re.findall(r'^  ([a-z_]+_critic) \{(.*?)^  \}', text, re.M | re.S)
    listed = re.findall(r'critics: "(\w+)"', text)
    by_name = {}
    for name, body in blocks:
        flag = re.search(r'enabled:\s*(true|false)', body)
        by_name[name] = (flag.group(1) if flag else 'true') == 'true'
    inactive = 0
    for full in listed:
        snake = re.sub(r'(?<!^)(?=[A-Z])', '_', full).lower()
        if snake in by_name and not by_name[snake]:
            inactive += 1
    return len(blocks), len(listed), len(listed) - inactive


def derive_mppi_blocks():
    return mppi_critics()[0]


def derive_mppi_listed():
    return mppi_critics()[1]


def derive_mppi_active():
    return mppi_critics()[2]


BT_DIR = os.path.join(ROOT, 'autonomy', 'task', 'conf', 'behavior_tree',
                    'navigation')
BT_ACTION = os.path.join(ROOT, 'autonomy', 'task', 'navigation', 'plugins', 'action')
PLANNER_SERVER = os.path.join(ROOT, 'autonomy', 'planning', 'planner_server.cpp')


def _grab(path, pattern):
    text = open(path, encoding='utf-8').read()
    hit = re.search(pattern, text)
    return hit.group(1) if hit else None


def bt_backup_default():
    return float(_grab(os.path.join(BT_ACTION, 'back_up_action.cpp'),
                       r'"backup_dist",\s*([0-9.]+)'))


def bt_backup_tree():
    return float(_grab(os.path.join(BT_DIR, 'navigate_to_pose.xml'),
                       r'backup_dist="([0-9.]+)"'))


def bt_spin_default():
    return float(_grab(os.path.join(BT_ACTION, 'spin_action.cpp'),
                       r'"spin_dist",\s*([0-9.]+)'))


def bt_spin_tree():
    return float(_grab(os.path.join(BT_DIR, 'navigate_to_pose.xml'),
                       r'spin_dist="([0-9.]+)"'))


def pathvalid_skip_radius():
    return float(_grab(PLANNER_SERVER, r'dist_from_robot < ([0-9.]+)f'))


NAV_TREE = os.path.join(BT_DIR, 'navigate_to_pose.xml')


def nav_tree_nodes():
    """Instance count and distinct tag count of the default navigation tree."""
    import xml.etree.ElementTree as ET
    root = ET.fromstring(open(NAV_TREE, encoding='utf-8').read())
    tags = [el.tag for el in root.iter()
            if el.tag not in ('root', 'BehaviorTree')]
    return len(tags), len(set(tags))


def derive_tree_instances():
    return nav_tree_nodes()[0]


def derive_tree_distinct():
    return nav_tree_nodes()[1]


YOLO_CONF = os.path.join(ROOT, 'autonomy', 'perception', 'yolo_detector',
                      'conf', 'yolo_detector.pb.txt')


def yolo_tasks():
    text = open(YOLO_CONF, encoding='utf-8').read()
    return (len(re.findall(r'kind: TASK_', text)),
            len(re.findall(r'preview_topic:', text)))


def derive_yolo_tasks():
    return yolo_tasks()[0]


def derive_yolo_previews():
    return yolo_tasks()[1]


CHANNEL_ARGS = os.path.join(ROOT, 'autonomy', 'bridge', 'tools', 'transport',
                           'channel_args_builder.hpp')
BRIDGE_CONF = os.path.join(ROOT, 'autonomy', 'bridge', 'conf', 'bridge.pb.txt')


def derive_bridge_max_mib():
    text = open(CHANNEL_ARGS, encoding='utf-8').read()
    hit = re.search(r'kDefaultMaxMessageBytes\s*=\s*(\d+)\s*\*\s*1024\s*\*\s*1024', text)
    return int(hit.group(1)) if hit else None


def bridge_health_default():
    text = open(BRIDGE_CONF, encoding='utf-8').read()
    hit = re.search(r'enable_health_check:\s*(true|false)', text)
    return hit.group(1) if hit else None


DOCK_ENGINE = os.path.join(ROOT, 'autonomy', 'task', 'charging', 'dock',
                      'docking_engine.cpp')
AUTO_RECHARGE = os.path.join(ROOT, 'autonomy', 'task', 'charging',
                             'auto_recharge.hpp')


def dock_float(accessor):
    text = open(DOCK_ENGINE, encoding="utf-8").read()
    hit = re.search(accessor + r"\(\)\s*>\s*0\.?0?\s*\?[^:]*:\s*([0-9.]+)", text)
    return float(hit.group(1)) if hit else None


def derive_dock_approach():
    return dock_float(r"options\.dock_approach_timeout")


def derive_undock_lin():
    return dock_float(r"options\.undock_linear_tolerance")


def derive_max_retries():
    text = open(DOCK_ENGINE, encoding="utf-8").read()
    hit = re.search(r"max_retries_\s*=\s*options\.max_retries\(\)\s*>\s*0\s*\?\s*options\.max_retries\(\)\s*:\s*(\d+)", text)
    return int(hit.group(1)) if hit else None


def derive_return_percent():
    text = open(AUTO_RECHARGE, encoding="utf-8").read()
    hit = re.search(r"return_percent_\{([0-9.]+)f?\}", text)
    return float(hit.group(1)) if hit else None


VALIDATE_RGBD = os.path.join(ROOT, 'scripts', 'validate_rgbd_localization.py')


def derive_rgbd_support_timeout():
    text = open(VALIDATE_RGBD, encoding="utf-8").read()
    hit = re.search(r"support_timeout':\s*([0-9.]+)", text)
    return int(float(hit.group(1))) if hit else None


def derive_rgbd_time_allowance_floor():
    text = open(VALIDATE_RGBD, encoding="utf-8").read()
    hit = re.search(r"time_allowance':\s*max\(([0-9.]+)\.", text)
    return int(float(hit.group(1))) if hit else None


NAVIGATION_CPP = os.path.join(ROOT, 'autonomy', 'task', 'navigation', 'navigation.cpp')


def derive_nav_survival_timeout():
    text = open(NAVIGATION_CPP, encoding="utf-8").read()
    hit = re.search(r"local_survival_timeout\W+([0-9.]+)", text)
    return int(float(hit.group(1))) if hit else None


# Generated lookup pages restate names already defined elsewhere; counting them
# would double every entry. They are indexes, not definitions.
PARAM_INDEX_PAGES = ('08_param_index.md',)


def derive_param_names():
    """Count backticked names in every table whose first header is 参数."""
    total = 0
    tick = chr(96)
    pattern = re.compile(tick + '([^' + tick + ']+)' + tick)
    sep = re.compile(r'^\s*\|?[\s:|-]+\|?\s*$')
    for dirpath, _dirs, files in os.walk(SRC):
        for name in sorted(files):
            if not name.endswith('.md') or name in PARAM_INDEX_PAGES:
                continue
            lines = open(os.path.join(dirpath, name), encoding='utf-8', errors='ignore').read().splitlines()
            i = 0
            while i + 1 < len(lines):
                line = lines[i]
                if line.lstrip().startswith('|') and sep.match(lines[i + 1]):
                    header = line.strip().strip('|').split('|')[0].strip()
                    if '参数' in header:
                        j = i + 2
                        while j < len(lines) and lines[j].lstrip().startswith('|'):
                            cell = lines[j].strip().strip('|').split('|')[0]
                            total += len(pattern.findall(cell))
                            j += 1
                        i = j
                        continue
                i += 1
    return total


def derive_autoviz_displays(preset):
    path = os.path.join(ROOT, 'autoviz', 'config', preset + '.autoviz')
    lines = open(path, encoding='utf-8', errors='ignore').read().splitlines()
    count = 0
    inside = False
    for line in lines:
        if not inside:
            if line.strip() == 'Displays:':
                inside = True
            continue
        if line.startswith(tuple('ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz')):
            break  # next top-level key
        if line.lstrip().startswith('- '):
            count += 1
    return count


def _autoviz_main():
    path = os.path.join(ROOT, 'autoviz', 'autoviz', 'main.cpp')
    return open(path, encoding='utf-8', errors='ignore').read()


def derive_autoviz_ws_port():
    m = re.search(r'QStringLiteral\s*\(\s*"port"\s*\)\s*,\s*QStringLiteral\s*\(\s*"(\d+)"', _autoviz_main())
    return int(m.group(1)) if m else -1


def derive_autoviz_ws_host():
    m = re.search(r'QStringLiteral\s*\(\s*"host"\s*\)\s*,\s*QStringLiteral\s*\(\s*"([0-9.]+)"', _autoviz_main())
    return m.group(1) if m else ''



def derive_domain_dirs():
    base = os.path.join(ROOT, 'autonomy')
    return sum(1 for d in os.listdir(base)
               if os.path.isdir(os.path.join(base, d)) and d != 'docs')


def derive_module_switches():
    # 一个域有开关 <=> 它有 CMakeLists.txt（tools 是 Python 包，没有）
    base = os.path.join(ROOT, 'autonomy')
    return sum(1 for d in os.listdir(base)
               if os.path.isfile(os.path.join(base, d, 'CMakeLists.txt')))


def derive_common_subdirs():
    base = os.path.join(ROOT, 'autonomy', 'common')
    return sum(1 for d in os.listdir(base) if os.path.isdir(os.path.join(base, d)))


def derive_math_tests():
    base = os.path.join(ROOT, 'autonomy', 'common', 'math')
    n = 0
    for dirpath, _dirs, files in os.walk(base):
        n += sum(1 for f in files if f.endswith('_test.cpp'))
    return n


def derive_monitor():
    path = os.path.join(ROOT, 'autonomy', 'system', 'proto', 'monitor_options.proto')
    txt = open(path, encoding='utf-8').read()
    return len(set(re.findall(r'enable_(\w+)_monitor\s*=', txt)))


def derive_monitor_enabled():
    path = os.path.join(ROOT, 'autonomy', 'system', 'conf', 'monitor.pb.txt')
    txt = open(path, encoding='utf-8').read()
    return sum(1 for m in re.finditer(r'^(enable_\w+)\s*:\s*(true|false)', txt, re.M)
               if m.group(2) == 'true' and m.group(1) != 'enable_prometheus')


def derive_controller_plugins():
    path = os.path.join(ROOT, 'autonomy', 'control', 'conf', 'controller.pb.txt')
    txt = open(path, encoding='utf-8').read()
    return len(re.findall(r'^controller_plugins\s*:', txt, re.M))


def derive_launch_modules():
    path = os.path.join(ROOT, 'autonomy', 'system', 'launch', 'autonomy.launch')
    txt = open(path, encoding='utf-8').read()
    return len(re.findall(r'<module\b', txt))


def derive_bridge_tests():
    base = os.path.join(ROOT, 'autonomy', 'bridge', 'test')
    n = 0
    for dirpath, _dirs, files in os.walk(base):
        n += sum(1 for f in files if f.endswith('_test.cpp'))
    return n


def derive_scripts_top_level():
    base = os.path.join(ROOT, 'scripts')
    return sum(1 for f in os.listdir(base)
               if os.path.isfile(os.path.join(base, f))
               and not f.startswith('._')
               and f.endswith(('.py', '.sh', '.bash')))


def _plugin_dirs(sub):
    base = os.path.join(ROOT, 'autoviz', 'autoviz', 'plugins', sub)
    return sum(1 for d in os.listdir(base) if os.path.isdir(os.path.join(base, d)))


def derive_autosim_backends():
    path = os.path.join(ROOT, 'autosim', 'autosim', 'runtime', 'presets.py')
    txt = open(path, encoding='utf-8').read()
    m = re.search(r'^BACKENDS\s*=\s*\(([^)]*)\)', txt, re.M)
    return len(re.findall(r'"[a-z]+"', m.group(1))) if m else -1


def derive_goal_issues():
    path = os.path.join(ROOT, 'autonomy', 'common', 'navigation', 'types.hpp')
    txt = open(path, encoding='utf-8').read()
    m = re.search(r'enum class GoalIssue\s*\{(.*?)\};', txt, re.S)
    return len(re.findall(r'\bk[A-Z][A-Za-z]*', m.group(1))) if m else -1


def derive_status_codes():
    path = os.path.join(ROOT, 'automsgs', 'proto', 'msgs', 'status_msgs', 'status_msgs.proto')
    txt = open(path, encoding='utf-8').read()
    return len(re.findall(r'^\s*[A-Z][A-Z0-9_]*\s*=\s*-?\d+\s*;', txt, re.M))


def derive_rpc_streams():
    """Return (server_stream, bidi); unary is the remainder."""
    server = bidi = 0
    for text in _texts('rpcs'):
        for m in re.finditer(r'^\s*rpc\s+\w+\s*\(([^)]*)\)\s*returns\s*\(\s*stream', text, re.M):
            if m.group(1).strip().startswith('stream'):
                bidi += 1
            else:
                server += 1
    return server, bidi


def derive_launch_respawn():
    """Respawn limit value (the N in respawn/N), not the number of modules."""
    path = os.path.join(ROOT, 'autonomy', 'system', 'launch', 'autonomy.launch')
    txt = open(path, encoding='utf-8').read()
    vals = set(re.findall(r'<respawn_limit>(\d+)</respawn_limit>', txt))
    return int(vals.pop()) if len(vals) == 1 else -1


def derive_sim_exit():
    path = os.path.join(ROOT, 'autonomy', 'system', 'launch', 'sim_fullstack.launch')
    txt = open(path, encoding='utf-8').read()
    return len(re.findall(r'<exception_handler>exit</exception_handler>', txt))


def derive_controller_dirs():
    base = os.path.join(ROOT, 'autonomy', 'control', 'controller')
    return sum(1 for d in os.listdir(base) if os.path.isdir(os.path.join(base, d)))


def derive_checkers():
    base = os.path.join(ROOT, 'autonomy', 'control', 'checker')
    return sum(1 for f in os.listdir(base) if f.endswith('_checker.hpp'))


def derive_bt():
    """Return (xml files, trees, node models) under task/conf/behavior_tree."""
    base = os.path.join(ROOT, 'autonomy', 'task', 'conf', 'behavior_tree')
    xml = []
    for dirpath, _dirs, files in os.walk(base):
        xml.extend(os.path.join(dirpath, f) for f in files if f.endswith('.xml'))
    models = [p for p in xml if 'tree_nodes' in os.path.basename(p)]
    return len(xml), len(xml) - len(models), len(models)


def derive_planner_plugins():
    path = os.path.join(ROOT, 'autonomy', 'planning', 'conf', 'planner.pb.txt')
    txt = open(path, encoding='utf-8').read()
    return len(re.findall(r'^planner_plugins\s*:', txt, re.M))


def derive_task_plugins():
    """Task plugins are the domain dirs that carry a TaskInterface implementation."""
    base = os.path.join(ROOT, 'autonomy', 'task')
    infra = {'common', 'conf', 'docs', 'launch', 'scheduler', 'tools', 'behavior_tree'}
    return sum(1 for d in os.listdir(base)
               if os.path.isdir(os.path.join(base, d)) and d not in infra)


def _bridge_handler_facts():
    """Registered gRPC handlers: literal MethodPath strings + macro expansion.

    `BRIDGE_LIFECYCLE` emits Cancel / Pause / Resume for one ServicePath, so a
    domain that uses it contributes three handlers with no literal path in the
    header. Scanning literals alone under-counts by four services times three.
    """
    base = os.path.join(ROOT, 'autonomy', 'bridge', 'grpc', 'handlers')
    literal = 0
    lifecycle = 0
    per_domain = {}
    for name in sorted(os.listdir(base)):
        if not (name.startswith('rpc_') and name.endswith('_handlers.hpp')):
            continue
        txt = open(os.path.join(base, name), encoding='utf-8').read()
        for m in re.finditer(r'"(/automsgs\.rpcs\.(\w+)\.[\w.]+/[A-Za-z0-9]+)"', txt):
            literal += 1
            per_domain[m.group(2)] = per_domain.get(m.group(2), 0) + 1
        for m in re.finditer(
                r'BRIDGE_LIFECYCLE\(\s*\w+\s*,\s*[^,]+,\s*"(/automsgs\.rpcs\.(\w+)\.)', txt):
            lifecycle += 3
            per_domain[m.group(2)] = per_domain.get(m.group(2), 0) + 3
    return literal, lifecycle, per_domain


def _bridge_macro_usage():
    """Count BRIDGE_* macro calls in the domain handler headers."""
    base = os.path.join(ROOT, 'autonomy', 'bridge', 'grpc', 'handlers')
    usage = {}
    for name in sorted(os.listdir(base)):
        if not (name.startswith('rpc_') and name.endswith('_handlers.hpp')):
            continue
        txt = open(os.path.join(base, name), encoding='utf-8').read()
        for m in re.finditer(r'^\s*(BRIDGE_[A-Z]+)\(', txt, re.M):
            usage[m.group(1)] = usage.get(m.group(1), 0) + 1
    return usage


def derive_bridge_handlers():
    path = os.path.join(ROOT, 'autonomy', 'bridge', 'grpc', 'server.cpp')
    txt = open(path, encoding='utf-8').read()
    m = re.search(r'handlers::RegisterHandlers<(.*?)>\(builder\);', txt, re.S)
    return len(re.findall(r'handlers::Rpc\w+Handler', m.group(1))) if m else -1


def derive_perception_task_kinds():
    path = os.path.join(ROOT, 'autonomy', 'perception', 'yolo_detector', 'proto', 'perception.proto')
    txt = open(path, encoding='utf-8').read()
    kinds = set(re.findall(r'\b(TASK_[A-Z_]+)\s*=\s*\d+', txt))
    return len(kinds - {'TASK_UNSPECIFIED'})


def derive_perception_models():
    path = os.path.join(ROOT, 'autonomy', 'perception', 'yolo_detector', 'conf', 'yolo_detector.pb.txt')
    txt = open(path, encoding='utf-8').read()
    return len(re.findall(r'^\s*models\s*\{', txt, re.M))


def derive_perception_task_topics():
    path = os.path.join(ROOT, 'autonomy', 'perception', 'yolo_detector', 'conf', 'yolo_detector.pb.txt')
    txt = open(path, encoding='utf-8').read()
    topics = [t for t in re.findall(r'^\s*topic:\s*"([^"]+)"', txt, re.M)]
    return len([t for t in topics if not t.endswith('/preview')])


def derive_localization_backends():
    path = os.path.join(ROOT, 'autonomy', 'localization', 'localization_server.hpp')
    txt = open(path, encoding='utf-8').read()
    m = re.search(r'enum class LocalizationBackend\s*{(.*?)};', txt, re.S)
    return len(re.findall(r'\bkCartographer|\bkAtlas|\bkArgus', m.group(1))) if m else -1


def derive_motion_models():
    base = os.path.join(ROOT, 'autonomy', 'common', 'motion_model')
    files = [f for f in os.listdir(base) if f.endswith('_motion_model.hpp')]
    return len(files)


def derive_prediction_stages():
    base = os.path.join(ROOT, 'autonomy', 'prediction')
    stages = {'pipeline', 'predictor', 'evaluator', 'container'}
    return sum(1 for d in os.listdir(base)
               if os.path.isdir(os.path.join(base, d)) and d in stages)


def _cli_dir():
    return os.path.join(ROOT, 'autolink', 'autolink', 'tools', 'cli')


def derive_autolink_subcommands():
    """Top-level subcommands: one per cmd_*.cpp file."""
    base = _cli_dir()
    return sum(
        1 for f in os.listdir(base)
        if f.startswith('cmd_') and f.endswith('.cpp')
        and re.search(r'app\.add_subcommand\s*\(\s*"[a-z_-]+"',
                      open(os.path.join(base, f), encoding='utf-8').read())
    )


def _nested_subcommands(name):
    path = os.path.join(_cli_dir(), name)
    txt = open(path, encoding='utf-8').read()
    return len(re.findall(r'->\s*add_subcommand\s*\(\s*"[a-z_-]+"', txt))


def derive_channel_subcommands():
    return _nested_subcommands('cmd_channel.cpp')


def derive_param_subcommands():
    return _nested_subcommands('cmd_param.cpp')


def _bt_plugin(sub):
    base = os.path.join(ROOT, 'autonomy', 'task', 'navigation', 'plugins', sub)
    files = [f for f in os.listdir(base) if f.endswith('.cpp')]
    names = set()
    for f in files:
        txt = open(os.path.join(base, f), encoding='utf-8').read()
        names.update(re.findall(
            r'registerNodeType<[^>]+>\s*\(\s*"([A-Za-z0-9_]+)"\s*\)', txt, re.S))
    return len(files), len(names)


def _conf_loader():
    return open(os.path.join(ROOT, 'autonomy', 'common', 'conf_loader.hpp'),
                encoding='utf-8').read()


def derive_conf_gates():
    """Gates are the numbered steps of the search-order comment in conf_loader.hpp."""
    txt = _conf_loader()
    m = re.search(r'Search order:(.*?)\*/', txt, re.S)
    return len(re.findall(r'^ \*  (\d)\.', m.group(1), re.M)) if m else -1


def derive_conf_roots():
    txt = _conf_loader()
    m = re.search(r'roots\s*=\s*\{(.*?)\};', txt, re.S)
    return len(re.findall(r'AutonomyWorkRoot\(\)|std::string\(k', m.group(1))) if m else -1


def derive_conf_layouts():
    txt = _conf_loader()
    m = re.search(r'for \(const auto& root : roots\) \{(.*?)\n  \}', txt, re.S)
    return len(re.findall(r'root \+ "', m.group(1))) if m else -1


def derive_localization_modes():
    """Names accepted by ParseLocalizationBackend (case variants collapse)."""
    path = os.path.join(ROOT, 'autonomy', 'localization', 'localization_server.cpp')
    txt = open(path, encoding='utf-8').read()
    m = re.search(r'LocalizationBackend ParseLocalizationBackend\(.*?\n\}', txt, re.S)
    names = set(n.lower() for n in re.findall(r'name\s*[!=]=\s*"([A-Za-z]+)"', m.group(0)))
    return len(names) if m else -1


def derive_cmake_presets():
    import json
    path = os.path.join(ROOT, 'CMakePresets.json')
    return len(json.load(open(path, encoding='utf-8')).get('configurePresets', []))


def derive_map_layers():
    path = os.path.join(ROOT, 'autonomy', 'map', 'proto', 'map_2d_option.proto')
    txt = open(path, encoding='utf-8').read()
    return len(re.findall(r'^message \w+Layer', txt, re.M))


def derive_map_filters():
    base = os.path.join(ROOT, 'autonomy', 'map', 'costmap_2d', 'filters')
    return sum(1 for f in os.listdir(base)
               if f.endswith('.cpp') and not f.endswith('_test.cpp')
               and f != 'costmap_filter.cpp')


def derive_transport_modes():
    """Concrete paths: OptionalMode values minus the HYBRID auto selector."""
    path = os.path.join(ROOT, 'autolink', 'autolink', 'proto', 'transport_conf.proto')
    txt = open(path, encoding='utf-8').read()
    m = re.search(r'enum OptionalMode\s*{(.*?)}', txt, re.S)
    if not m:
        return -1
    names = set(re.findall(r'^\s*([A-Z_]+)\s*=', m.group(1), re.M))
    return len(names - {'HYBRID', 'UNKNOWN'})


def derive_nav_tree_nodes():
    """Node instances inside <BehaviorTree> of navigate_to_pose.xml."""
    path = os.path.join(ROOT, 'autonomy', 'task', 'conf', 'behavior_tree',
                        'navigation', 'navigate_to_pose.xml')
    txt = open(path, encoding='utf-8').read()
    body = txt[txt.index('<BehaviorTree'):]
    tags = re.findall(r'<(?!\?|!|/)([A-Za-z_][\w]*)', body)
    return len([t for t in tags if t != 'BehaviorTree'])


def derive_autosim_scenes():
    base = os.path.join(ROOT, 'autosim', 'config', 'scenes')
    return sum(1 for f in os.listdir(base) if f.endswith(('.yaml', '.yml')))


def derive_autosim_robot_profiles():
    """Literal PROFILES entries plus the _ARTICULATED loop that appends to them."""
    import ast
    path = os.path.join(ROOT, 'autosim', 'autosim', 'robot', 'profiles.py')
    mod = ast.parse(open(path, encoding='utf-8').read())
    literal = 0
    articulated = 0
    for node in mod.body:
        target = None
        if isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name):
            target = node.target.id
            value = node.value
        elif isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name):
            target = node.targets[0].id
            value = node.value
        else:
            continue
        if isinstance(value, ast.Dict):
            n = len([k for k in value.keys if isinstance(k, ast.Constant)])
            if target == 'PROFILES':
                literal = n
            elif target == '_ARTICULATED':
                articulated = n
    return literal + articulated


def derive_autodriver_config_sections():
    path = os.path.join(ROOT, 'autodriver', 'config', 'autodriver_hardware.yaml')
    keys = re.findall(r'^([a-z_]+):', open(path, encoding='utf-8').read(), re.M)
    return len(keys)


BOLZA_SUPPORT_DIRS = ('core', 'tools', 'switched_model', 'pinocchio')


def derive_bolza_solvers():
    """Solver directories only: shared support and model libraries are not solvers."""
    base = os.path.join(ROOT, 'automanip', 'bolza', 'bolza')
    return sum(1 for d in os.listdir(base)
               if os.path.isdir(os.path.join(base, d)) and d not in BOLZA_SUPPORT_DIRS)


def derive_benchmark_modes():
    path = os.path.join(ROOT, 'benchmark', 'src', 'benchmark', 'tasks', 'modes', '__init__.py')
    text = open(path, encoding='utf-8').read()
    m = re.search(r'^_MODES = \{(.*?)^\}', text, re.S | re.M)
    return len(re.findall(r'^\s{4}"(\w+)":', m.group(1), re.M)) if m else -1


FACTS = [
    # key, expected, derive, page, pattern (first group is the number)
    ('domains.dirs', 15, derive_domain_dirs,
     '00_Start/02_architecture.md', r'（(\d+) 个域目录）'),
    ('domains.switches', 14, derive_module_switches,
     '00_Start/00_guide.md', r'(\d+) 个域各有一个开关'),
    ('proto.files.total', 338, lambda: len(_proto_files('')),
     '05_automsgs/03_schema.md', r'共 (\d+) 个 proto 文件'),
    ('proto.msgs.files', 295, lambda: len(_proto_files('msgs')),
     '05_automsgs/05_architecture.md', r'msgs/\s+(\d+) 个文件'),
    ('proto.msgs.messages', 320, lambda: _count('msgs', r'^\s*message\s+\w+'),
     '05_automsgs/05_architecture.md', r'(\d+) message'),
    ('proto.msgs.enums', 50, lambda: _count('msgs', r'^\s*enum\s+\w+'),
     '05_automsgs/05_architecture.md', r'320 message · (\d+) enum'),
    ('proto.actions.files', 1, lambda: len(_proto_files('actions')),
     '05_automsgs/05_architecture.md', r'actions/\s+(\d+) 个文件'),
    ('proto.actions.actions', 13, lambda: _count('actions', r'^message \w+Action\b'),
     '05_automsgs/05_architecture.md', r'actions/\s+1 个文件 · (\d+) action'),
    ('proto.actions.messages', 53, lambda: _count('actions', r'^\s*message\s+\w+'),
     '05_automsgs/05_architecture.md', r'action · (\d+) message'),
    ('proto.task.messages', 48, lambda: _count('task', r'^\s*message\s+\w+'),
     '05_automsgs/05_architecture.md', r'task/\s+13 个文件 · (\d+) message'),
    ('proto.task.enums', 23, lambda: _count('task', r'^\s*enum\s+\w+'),
     '05_automsgs/05_architecture.md', r'48 message · (\d+) enum'),
    ('proto.rpcs.services', 10, lambda: _count('rpcs', r'^\s*service\s+\w+'),
     '05_automsgs/05_architecture.md', r'(\d+) service · 74 rpc'),
    ('bridge.handlers', 71, derive_bridge_handlers,
     '03_autonomy/bridge/grpc/01_overview.md', r'只展开 (\d+) 个处理器'),
    ('bridge.handlers.explicit', 59, lambda: _bridge_handler_facts()[0],
     '03_autonomy/bridge/rpcs/02_service_overview.md', r'(\d+) 条是 handler'),
    ('bridge.handlers.lifecycle', 12, lambda: _bridge_handler_facts()[1],
     '03_autonomy/bridge/rpcs/02_service_overview.md', r'另外 (\d+) 条由'),
    ('bridge.handlers.charge', 6,
     lambda: _bridge_handler_facts()[2].get('charge', -1),
     '03_autonomy/bridge/rpcs/02_service_overview.md',
     r'`ChargeService` \| `charge\.proto` \| 6 \| (\d+)'),
    ('bridge.handlers.navigation', 5,
     lambda: _bridge_handler_facts()[2].get('navigation', -1),
     '03_autonomy/bridge/rpcs/02_service_overview.md',
     r'`NavigationService` \| `navigation\.proto` \| 6 \| (\d+)'),
    ('bridge.handlers.voice', 1,
     lambda: _bridge_handler_facts()[2].get('voice', -1),
     '03_autonomy/bridge/rpcs/02_service_overview.md',
     r'`VoiceService` \| `voice\.proto` \| 3 \| (\d+)'),
    ('bridge.handlers.macro_calls', 62, lambda: sum(_bridge_macro_usage().values()),
     '03_autonomy/bridge/grpc/04_handler_api.md', r'宏调用 (\d+) 次'),
    ('bridge.handlers.templated', 48,
     lambda: sum(v for k, v in _bridge_macro_usage().items()
                 if k != 'BRIDGE_DECL' and k != 'BRIDGE_GOAL')
     + 2 * _bridge_macro_usage().get('BRIDGE_LIFECYCLE', 0),
     '03_autonomy/bridge/grpc/04_handler_api.md', r'(\d+) 个是模板展开'),
    ('bridge.handlers.handwritten', 23,
     lambda: sum(_bridge_handler_facts()[0:2]) - (
         sum(v for k, v in _bridge_macro_usage().items()
             if k != 'BRIDGE_DECL' and k != 'BRIDGE_GOAL')
         + 2 * _bridge_macro_usage().get('BRIDGE_LIFECYCLE', 0)),
     '03_autonomy/bridge/grpc/04_handler_api.md', r'(\d+) 个是手写'),
    ('proto.rpcs.rpcs', 74, lambda: _count('rpcs', r'^\s*rpc\s'),
     '05_automsgs/05_architecture.md', r'10 service · (\d+) rpc'),
    ('rpc.unary', 63, lambda: _count('rpcs', r'^\s*rpc\s') - derive_rpc_streams()[0] - derive_rpc_streams()[1],
     '03_autonomy/bridge/rpcs/02_service_overview.md', r'(\d+) 个一元'),
    ('rpc.server_stream', 10, lambda: derive_rpc_streams()[0],
     '03_autonomy/bridge/rpcs/02_service_overview.md', r'(\d+) 个服务端流'),
    ('rpc.bidi', 1, lambda: derive_rpc_streams()[1],
     '03_autonomy/bridge/rpcs/02_service_overview.md', r'(\d+) 个双向流'),
    ('status.codes', 191, derive_status_codes,
     '03_autonomy/bridge/rpcs/03_common_types.md', r'(\d+) 个码'),
    ('autolink.transport_modes', 3, derive_transport_modes,
     '04_autolink/02_node_channel.md', r'共有 (\d+) 条'),
    ('map.layers', 6, derive_map_layers,
     '03_autonomy/map/03_costmap2d.md', r'(\d+) 个层'),
    ('map.filters', 3, derive_map_filters,
     '03_autonomy/map/03_costmap2d.md', r'(\d+) 个过滤器'),
    ('common.subdirs', 16, derive_common_subdirs,
     '03_autonomy/common/13_shared_inventory.md', r'(\d+) 个子目录'),
    ('math.tests', 19, derive_math_tests,
     '03_autonomy/common/09_shared_math.md', r'(\d+) 个 `\*_test\.cpp`'),
    ('monitor.collectors', 11, derive_monitor,
     '03_autonomy/system/01_system_domain.md', r'装配 (\d+) 个采集器'),
    ('monitor.enabled', 8, derive_monitor_enabled,
     '03_autonomy/system/01_system_domain.md', r'只打开了其中 (\d+) 个'),
    ('controller.plugins', 5, derive_controller_plugins,
     '03_autonomy/common/06_plugin_system.md', r'已登记 (\d+) 个'),
    ('launch.modules', 9, derive_launch_modules,
     '02_Run/03_process_docker.md', r'(\d+) 个 `<module>` 平铺写出'),
    ('launch.respawn', 3, derive_launch_respawn,
     '02_Run/03_process_docker.md', r'全部是 `exception_handler=respawn`、`respawn_limit=(\d+)`'),
    ('launch.sim_exit', 1, derive_sim_exit,
     '02_Run/03_process_docker.md', r'`sim_fullstack.launch` 里的 `autosim` 模块：`exception_handler=exit`'),
    ('bridge.tests', 22, derive_bridge_tests,
     '03_autonomy/bridge/rpcs/12_integration_tests.md', r'下 (\d+) 个测试文件'),
    ('scripts.top_level', 12, derive_scripts_top_level,
     '03_autonomy/tools/03_dev_scripts.md', r'顶层有 (\d+) 个脚本'),
    ('autoviz.displays', 46, lambda: _plugin_dirs('displays'),
     '08_autoviz/03_data_types.md', r'`displays/` (\d+)'),
    ('autoviz.tools', 15, lambda: _plugin_dirs('tools'),
     '08_autoviz/03_data_types.md', r'`tools/` (\d+)'),
    ('autoviz.view_controllers', 7, lambda: _plugin_dirs('view_controllers'),
     '08_autoviz/03_data_types.md', r'`view_controllers/` (\d+)'),
    ('autosim.backends', 5, derive_autosim_backends,
     '07_autosim/07_gzsim_mujoco.md', r'合计 (\d+) 个后端'),
    ('planning.plugins', 5, derive_planner_plugins,
     '03_autonomy/planning/09_survey.md', r'(\d+) 个规划器对应'),
    ('task.plugins', 9, derive_task_plugins,
     '03_autonomy/task/03_task_types.md', r'暴露 (\d+) 个任务类型'),
    ('localization.modes', 3, derive_localization_modes,
     '03_autonomy/localization/02_quickstart.md', r'选后端（(\d+) 个取值）'),
    ('build.presets', 3, derive_cmake_presets,
     '01_Build/04_build.md', r'固定成 (\d+) 个预设'),
    ('config.gates', 5, derive_conf_gates,
     '03_autonomy/common/04_configuration.md', r'给出 (\d+) 道闸'),
    ('config.roots', 3, derive_conf_roots,
     '03_autonomy/common/04_configuration.md', r'遍历 (\d+) 个根'),
    ('config.layouts', 2, derive_conf_layouts,
     '03_autonomy/common/04_configuration.md', r'每个根下试 (\d+) 种布局'),
    ('autolink.subcommands', 12, derive_autolink_subcommands,
     '04_autolink/08_tools.md', r'带 (\d+) 个子命令'),
    ('autolink.channel_subcommands', 7, derive_channel_subcommands,
     '04_autolink/08_tools.md', r'channel` 是使用频率最高的一组，(\d+) 个子命令'),
    ('autolink.param_subcommands', 3, derive_param_subcommands,
     '04_autolink/08_tools.md', r'参数是运行期可改的状态，(\d+) 个子命令'),
    ('autosim.scene_files', 10, derive_autosim_scenes,
     '07_autosim/04_usage.md', r'（当前 (\d+) 个）'),
    ('autosim.robot_profiles', 7, derive_autosim_robot_profiles,
     '07_autosim/08_vehicle_stage.md', r'真实注册的 (\d+) 个机器人'),
    ('bt.navigate_nodes', 19, derive_nav_tree_nodes,
     '03_autonomy/task/navigator/04_navigate_to_pose.md', r'一共 (\d+) 个节点实例'),
    ('bt.action_files', 13, lambda: _bt_plugin('action')[0],
     '03_autonomy/task/navigator/05_bt_plugins.md', r'提供 (\d+) 个动作类与'),
    ('bt.condition_files', 6, lambda: _bt_plugin('condition')[0],
     '03_autonomy/task/navigator/05_bt_plugins.md', r'个动作类与 (\d+) 个条件类'),
    ('bt.action_names', 18, lambda: _bt_plugin('action')[1],
     '03_autonomy/task/navigator/05_bt_plugins.md', r'注册成 (\d+) 个动作名'),
    ('bt.condition_names', 9, lambda: _bt_plugin('condition')[1],
     '03_autonomy/task/navigator/05_bt_plugins.md', r'个动作名与 (\d+) 个条件名'),
    ('motion_model.models', 3, derive_motion_models,
     '03_autonomy/prediction/02_quickstart.md', r'(\d+) 个模型都在'),
    ('prediction.stages', 4, derive_prediction_stages,
     '03_autonomy/prediction/04_usage.md', r'分成 (\d+) 段，每段一个目录'),
    ('perception.task_kinds', 8, derive_perception_task_kinds,
     '03_autonomy/perception/01_overview.md', r'挂 (\d+) 个任务头'),
    ('perception.models', 7, derive_perception_models,
     '03_autonomy/perception/04_usage.md', r'引擎参数与 (\d+) 个模型 id'),
    ('perception.task_topics', 8, derive_perception_task_topics,
     '03_autonomy/perception/04_usage.md', r'右边是 (\d+) 个任务各自'),
    ('localization.backends', 3, derive_localization_backends,
     '03_autonomy/localization/01_overview.md', r'(\d+) 种后端共享'),
    ('control.controllers', 7, derive_controller_dirs,
     '03_autonomy/control/04_controller_algorithms.md', r'工厂里认识 (\d+) 个控制器类'),
    ('control.mounted', 5, derive_controller_plugins,
     '03_autonomy/control/04_controller_algorithms.md', r'仓库默认挂载 (\d+) 个'),
    ('control.checkers', 5, derive_checkers,
     '03_autonomy/control/02_checkers.md', r'一共 (\d+) 个类'),
    ('bt.xml', 15, lambda: derive_bt()[0],
     '03_autonomy/task/navigator/03_bt_engine.md', r'共 (\d+) 个 XML'),
    ('bt.trees', 13, lambda: derive_bt()[1],
     '03_autonomy/task/navigator/03_bt_engine.md', r'其中 (\d+) 个是树'),
    ('bt.node_models', 2, lambda: derive_bt()[2],
     '03_autonomy/task/navigator/03_bt_engine.md', r'(\d+) 个是节点模型'),
    ('goal_issue.codes', 11, derive_goal_issues,
     '03_autonomy/common/11_geometry_safety.md', r'(\d+) 种，含感知不可靠'),
    ('algo.pages', 55, derive_algo_pages,
     'Meta/validation/08_algorithm_map.md', r'纳入统计的算法与机制页 \| (\d+)'),
    ('algo.full_sections', 54, derive_algo_full,
     'Meta/validation/08_algorithm_map.md', r'五节齐全 \| (\d+)'),
    ('algo.with_image', 54, derive_algo_with_image,
     'Meta/validation/08_algorithm_map.md', r'至少一张图 \| (\d+)'),
    ('bridge.tls_fallback_note', None, lambda: None,
     '03_autonomy/bridge/grpc/01_overview.md', r'falling back to insecure'),
    ('bridge.max_message_mib', 100, derive_bridge_max_mib,
     '03_autonomy/bridge/grpc/01_overview.md', r'0 取 (\d+) MiB'),
    ('bridge.health_config', 'true', bridge_health_default,
     '03_autonomy/bridge/grpc/01_overview.md', r'配置 true（proto 未设时 false）'),
    ('dock.approach_timeout', 30.0, derive_dock_approach,
     '03_autonomy/task/09_charging.md', r'`dock_approach_timeout` \| double，([0-9.]+) s'),
    ('dock.undock_lin', 0.05, derive_undock_lin,
     '03_autonomy/task/09_charging.md', r'`undock_linear_tolerance` \| double，([0-9.]+) m'),
    ('dock.max_retries', 3, derive_max_retries,
     '03_autonomy/task/09_charging.md', r'`max_retries` \| int32，([0-9]+)'),
    ('recharge.return_percent', 20.0, derive_return_percent,
     '03_autonomy/task/09_charging.md', r'`return_percent` \| (\d+) \|'),
    ('rgbd.support_timeout', 3600, derive_rgbd_support_timeout,
     'Meta/validation/17_native_rgbd_platform.md', r'  support_timeout: (\d+)\.0'),
    ('rgbd.time_allowance_floor', 20, derive_rgbd_time_allowance_floor,
     'Meta/validation/17_native_rgbd_platform.md', r'  time_allowance: (\d+)\.0'),
    ('nav.survival_timeout', 120, derive_nav_survival_timeout,
     '03_autonomy/task/04_configuration.md', r'`local_survival_timeout` \| (\d+) s'),
    ('yolo.tasks', 8, derive_yolo_tasks,
     '03_autonomy/perception/07_vision_detection.md', r'共 (\d+) 个任务'),
    ('yolo.previews', 8, derive_yolo_previews,
     '03_autonomy/perception/07_vision_detection.md', r'就是 (\d+) 条 preview'),
    ('bt.tree_instances', 19, derive_tree_instances,
     '03_autonomy/task/navigator/04_navigate_to_pose.md', r'一共 (\d+) 个节点实例'),
    ('bt.tree_distinct', 18, derive_tree_distinct,
     '03_autonomy/task/navigator/04_navigate_to_pose.md', r'XML 里的 (\d+) 个不同节点名'),
    ('bt.backup_default', 0.30, bt_backup_default,
     '03_autonomy/task/navigator/05_bt_plugins.md', r'BackUp\.backup_dist. \| ([0-9.]+) m'),
    ('bt.backup_tree', 0.55, bt_backup_tree,
     '03_autonomy/task/navigator/05_bt_plugins.md', r'BackUp\.backup_dist. \| [0-9.]+ m \| ([0-9.]+) m'),
    ('bt.spin_default', 1.57, bt_spin_default,
     '03_autonomy/task/navigator/05_bt_plugins.md', r'Spin\.spin_dist. \| ([0-9.]+) rad'),
    ('bt.spin_tree', 0.60, bt_spin_tree,
     '03_autonomy/task/navigator/05_bt_plugins.md', r'Spin\.spin_dist. \| [0-9.]+ rad \| ([0-9.]+) rad'),
    ('pathvalid.skip_radius', 1.0, pathvalid_skip_radius,
     '03_autonomy/task/navigator/05_bt_plugins.md', r'小于 ([0-9.]+) m'),
    ('mppi.blocks', 12, derive_mppi_blocks,
     '03_autonomy/control/controller/02_mppi_controller.md', r'配置里 (\d+) 个 critic 块'),
    ('mppi.listed', 9, derive_mppi_listed,
     '03_autonomy/control/controller/02_mppi_controller.md', r'`critics` 列表 (\d+) 个'),
    ('mppi.active', 8, derive_mppi_active,
     '03_autonomy/control/controller/02_mppi_controller.md', r'实际打分 (\d+) 个'),
    ('status.thin', 79, derive_status_thin,
     '03_autonomy/bridge/rpcs/03_common_types.md', r'上排 (\d+) 个薄码'),
    ('status.fine', 110, derive_status_fine,
     '03_autonomy/bridge/rpcs/03_common_types.md', r'下排 (\d+) 个细码'),
    ('params.names', 1094, derive_param_names,
     'Meta/02_contributing.md', r'(\d+) 个名字'),
    ('autoviz.displays_default', 14, lambda p='default': derive_autoviz_displays(p),
     '08_autoviz/04_configuration.md', r'\| `default\.autoviz` \| 通用 \| (\d+) \|'),
    ('autoviz.displays_navigation', 22, lambda p='navigation': derive_autoviz_displays(p),
     '08_autoviz/04_configuration.md', r'\| `navigation\.autoviz` \| 导航调车 \| (\d+) \|'),
    ('autoviz.displays_atlas', 11, lambda p='atlas': derive_autoviz_displays(p),
     '08_autoviz/04_configuration.md', r'\| `atlas\.autoviz` \| 视觉 SLAM \| (\d+) \|'),
    ('autoviz.displays_argus', 10, lambda p='argus': derive_autoviz_displays(p),
     '08_autoviz/04_configuration.md', r'\| `argus\.autoviz` \| 激光惯性 \| (\d+) \|'),
    ('autoviz.displays_cartographer', 6, lambda p='cartographer': derive_autoviz_displays(p),
     '08_autoviz/04_configuration.md', r'\| `cartographer\.autoviz` \| 建图 \| (\d+) \|'),
    ('autoviz.displays_argus_traj', 3, lambda p='argus_traj': derive_autoviz_displays(p),
     '08_autoviz/04_configuration.md', r'\| `argus_traj\.autoviz` \| Argus 轨迹对照 \| (\d+) \|'),
    ('autoviz.displays_far_planner', 7, lambda p='far_planner': derive_autoviz_displays(p),
     '08_autoviz/04_configuration.md', r'\| `far_planner\.autoviz` \| 探索 \| (\d+) \|'),
    ('autoviz.displays_radar', 6, lambda p='radar': derive_autoviz_displays(p),
     '08_autoviz/04_configuration.md', r'\| `radar\.autoviz` \| 雷达 \| (\d+) \|'),
    ('autoviz.ws_port', 8765, derive_autoviz_ws_port,
     '08_autoviz/04_configuration.md', r'端口，`(\d+)`'),
    ('ansible.modes', 12, derive_ansible_modes,
     '01_Build/06_embedded_ops.md', r'入口与 (\d+) 种模式'),
    ('ansible.roles', 10, derive_ansible_roles,
     '01_Build/06_embedded_ops.md', r'运行引导等 \| (\d+) 个'),
    ('ansible.playbooks', 6, derive_ansible_playbooks,
     '01_Build/06_embedded_ops.md', r'`version_lock` 等 \| (\d+) 个'),
    ('autoloop.cloud_modules', 9, derive_autoloop_cloud_modules,
     '10_autoloop/01_autoloop.md', r'云端 (\d+) 个模块'),
    ('autodriver.config_sections', 3, derive_autodriver_config_sections,
     '06_autodriver/02_overview.md', r'顶层的 (\d+) 个段'),
    ('bolza.solvers', 11, derive_bolza_solvers,
     '09_automanip/02_bolza.md', r'拆成 (\d+) 个求解器目录'),
    ('benchmark.modes', 9, derive_benchmark_modes,
     '11_benchmark/02_modes.md', r'的 (\d+) 种任务模式'),
]


def chapter_coverage():
    """Numbered chapters that carry no audited fact.

    19 (FAQs) and 20 (reference pages) are reference material: they are read by
    lookup, not cover to cover, so they are exempt.
    """
    chapters = sorted(d for d in os.listdir(SRC)
                      if os.path.isdir(os.path.join(SRC, d)) and d[:2].isdigit())
    covered = {page.split('/')[0] for _k, _e, _d, page, _p in FACTS if page}
    return [c for c in chapters if c not in covered and not c.startswith(('12_', '19_', '20_'))]


def chapters_covered():
    return {page.split('/')[0] for _k, _e, _d, page, _p in FACTS if page}


PRESETS = ('default', 'navigation', 'atlas', 'argus', 'cartographer',
           'argus_traj', 'far_planner', 'radar')



def verify_presets():
    """Cross-check the line counter against a real YAML parse.

    The documented counts come from `derive_autoviz_displays`, which is a line
    scan. A line scan and its own expectation can agree while both are wrong, so
    this re-parses each preset with PyYAML when it is available.
    """
    try:
        import yaml
    except ImportError:
        print('presets: PyYAML not installed, cross-check skipped')
        return []
    bad = []
    for preset in PRESETS:
        path = os.path.join(ROOT, 'autoviz', 'config', preset + '.autoviz')
        data = yaml.safe_load(open(path, encoding='utf-8', errors='ignore'))
        parsed = len((data or {}).get('Displays') or [])
        scanned = derive_autoviz_displays(preset)
        if parsed != scanned:
            bad.append('%s: line scan %d vs YAML %d' % (preset, scanned, parsed))
    print('presets: %d checked, %d mismatched' % (len(PRESETS), len(bad)))
    return bad



def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--list', action='store_true', help='print every fact')
    ap.add_argument('--verify-presets', action='store_true',
                    help='cross-check preset counts with a YAML parse')
    args = ap.parse_args()

    if args.verify_presets:
        bad = verify_presets()
        for item in bad:
            print('MISMATCH %s' % item)
        return 1 if bad else 0

    failures = []
    for key, expected, derive, page, pattern in FACTS:
        try:
            actual = derive()
        except Exception as exc:  # noqa: BLE001 - report, do not crash the gate
            failures.append('%s: derive failed: %s' % (key, exc))
            continue
        if actual != expected:
            failures.append('%s: repo has %s, docs assume %s' % (key, actual, expected))
            continue
        if page and pattern:
            path = os.path.join(SRC, page)
            try:
                text = open(path, encoding='utf-8').read()
            except OSError:
                failures.append('%s: page missing: %s' % (key, page))
                continue
            m = re.search(pattern, text)
            if not m:
                failures.append('%s: pattern not found on %s' % (key, page))
                continue
            if m.groups():
                shown = m.group(1)
                try:
                    shown_value = int(shown)
                except ValueError:
                    shown_value = float(shown)
                if isinstance(expected, float) or isinstance(shown_value, float):
                    same = abs(float(shown_value) - float(expected)) < 1e-9
                else:
                    same = shown_value == expected
                if not same:
                    failures.append('%s: page %s says %s, repo has %s'
                                    % (key, page, shown, actual))
        if args.list:
            print('%-24s %6s  %s' % (key, expected, page or '(repo only)'))

    missing = chapter_coverage()
    if missing:
        failures.append('chapters without an audited fact: %s' % ', '.join(missing))

    if failures:
        for f in failures:
            print('FAIL ' + f, file=sys.stderr)
        print('%d fact(s) drifted' % len(failures), file=sys.stderr)
        return 1
    numeric = sum(1 for _k, _e, _d, page, pat in FACTS if page and pat and re.compile(pat).groups)
    presence = sum(1 for _k, _e, _d, page, pat in FACTS if page and pat and not re.compile(pat).groups)
    repo_only = len(FACTS) - numeric - presence
    print('counts: %d fact(s) verified (%d numeric, %d presence, %d repo-only), %d chapters covered'
          % (len(FACTS), numeric, presence, repo_only, len(chapters_covered())))
    return 0


if __name__ == '__main__':
    sys.exit(main())
