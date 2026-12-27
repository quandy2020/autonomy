#!/usr/bin/env python3
"""Check that parameters the docs call inert really are never read.

Some pages state that a field is a declaration only: it exists in the proto and
in the config, but the code never reads it, so changing it does nothing. Those
claims rot in the opposite direction from most documentation bugs. The code gets
wired up, and the page keeps telling readers the knob is dead.

Each claim names the field, the directory that would read it, the page making
the claim, and the phrase it uses. The check fails when either side drifts:

  * the page no longer says it (the sentence was edited away), or
  * a reader appears inside the scope (the claim became false).

Usage:
    python3 docs/tools/audit_inert_claims.py [--list]
"""

from __future__ import annotations

import argparse
import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
SRC = os.path.join(ROOT, 'docs', 'source')

CLAIMS = [
    {
        'field': 'default_task_timeout_sec',
        'scope': ('autonomy/task',),
        'exclude': (),
        'page': '03_autonomy/task/03_task_types.md',
        'phrase': '\u8c03\u5ea6\u5668\u4e0d\u8bfb',
        'reader': r'\.default_task_timeout_sec\(\)',
    },
    {
        'field': 'local_survival_timeout',
        'scope': ('autonomy/task/navigation',),
        'exclude': (),
        'page': '03_autonomy/task/04_configuration.md',
        'phrase': '\u4ee3\u7801\u5199\u6b7b',
        'reader': r'\.local_survival_timeout\(\)',
    },
    {
        # The coverage task does read this one and enforces a deadline, so the
        # claim only covers point-to-point navigation.
        'field': 'timeout_sec',
        'scope': ('autonomy/task/navigation',),
        'exclude': ('coverage/',),
        'page': '03_autonomy/task/07_api_reference.md',
        'phrase': '\u70b9\u5230\u70b9\u5bfc\u822a\u4e0d\u8bfb',
        'reader': r'goal\.timeout_sec\(\)',
    },
    {
        # controller_server has its own field of the same name; the claim is
        # scoped to the smoother implementation, where nothing reads it.
        'field': 'use_realtime_priority',
        'scope': ('autonomy/control/utils',),
        'exclude': (),
        'page': '03_autonomy/control/smoother/01_velocity_smoother_impl.md',
        'phrase': '没有读取点',
        'reader': r'use_realtime_priority',
    },
    {
        # Read into the options struct and never consulted again: the gate is a
        # single snapshot check, so this value has no effect on timing. One
        # occurrence is the assignment itself; a second one means someone wired
        # it up and the page is now wrong.
        'field': 'health_gate_sec',
        'scope': ('autonomy/system/ota/ota_agent.cpp',),
        'exclude': (),
        'page': '03_autonomy/system/01_system_domain.md',
        'phrase': '没有用它等待',
        'reader': r'opts\.health_gate_sec\b',
        'allowed': 1,
    },
    {
        # The checker is constructed as SimpleGoalChecker in code; this string
        # never selects anything, so any other value silently gives the default.
        'field': 'goal_checker.plugin',
        'scope': ('autonomy/control/controller_server.cpp',),
        'exclude': (),
        'page': '03_autonomy/control/02_checkers.md',
        'phrase': '不参与选类',
        'reader': r'goal_checker\(\)\.plugin\(\)',
    },
    {
        # Written three times (default, config, bit-mask shift) and never read.
        'field': 'unknown_threshold',
        'scope': ('autonomy/map/costmap_2d/layers/voxel_layer.cpp',),
        'exclude': (),
        'page': '03_autonomy/map/03_costmap2d.md',
        'phrase': '只被赋值，没有读取点',
        'reader': r'unknown_threshold_',
        'allowed': 3,
    },
    {
        # Written into audio.pb.txt and never read: the event topic is never
        # published, so changing it cannot affect any output.
        'field': 'audio_event_topic',
        'scope': ('autonomy/audio',),
        'exclude': (),
        'page': 'Meta/validation/09_inert_settings.md',
        'phrase': '没有读取点',
        'reader': r'audio_event_topic\(\)',
    },
    {
        'field': 'perception_topic',
        'scope': ('autonomy/audio',),
        'exclude': (),
        'page': 'Meta/validation/09_inert_settings.md',
        'phrase': '没有读取点',
        'reader': r'perception_topic\(\)',
    },
    {
        # Read twice in options.cpp for the absolute-topic check only; after
        # validation nothing consumes the value, so it cannot affect output.
        'field': 'localization_topic',
        'scope': ('autonomy/audio',),
        'exclude': (),
        'page': 'Meta/validation/09_inert_settings.md',
        'phrase': '只做绝对路径校验',
        'reader': r'localization_topic\(\)',
        'allowed': 2,
    },
    {
        # Parsed from navigator.pb.txt, never queried by NavigationTask.
        'field': 'bt_loop_duration',
        'scope': ('autonomy/task/navigation',),
        'exclude': (),
        'page': 'Meta/validation/09_inert_settings.md',
        'phrase': '周期由',
        'reader': r'\.bt_loop_duration\(\)',
    },

    {
        # Parsed from navigator.pb.txt, never queried by NavigationTask.
        'field': 'default_server_timeout',
        'scope': ('autonomy/task/navigation',),
        'exclude': (),
        'page': 'Meta/validation/09_inert_settings.md',
        'phrase': '固定 20000',
        'reader': r'\.default_server_timeout\(\)',
    },

    {
        # Parsed from navigator.pb.txt, never queried by NavigationTask.
        'field': 'default_goal_checker_id',
        'scope': ('autonomy/task/navigation',),
        'exclude': (),
        'page': 'Meta/validation/09_inert_settings.md',
        'phrase': '硬编码',
        'reader': r'\.default_goal_checker_id\(\)',
    },

    {
        # Parsed from navigator.pb.txt, never queried by NavigationTask.
        'field': 'goal_reached_tolerance',
        'scope': ('autonomy/task/navigation',),
        'exclude': (),
        'page': 'Meta/validation/09_inert_settings.md',
        'phrase': '真正生效的是控制器',
        'reader': r'\.goal_reached_tolerance\(\)',
    },

    {
        # Parsed from navigator.pb.txt, never queried by NavigationTask.
        'field': 'enable_autolink_action_servers',
        'scope': ('autonomy/task/navigation',),
        'exclude': (),
        'page': 'Meta/validation/09_inert_settings.md',
        'phrase': '始终注册',
        'reader': r'\.enable_autolink_action_servers\(\)',
    },
    {
        # Present in planning_options.proto, never queried by PlannerServer.
        'field': 'auto_smooth_after_plan',
        'scope': ('autonomy/planning',),
        'exclude': (),
        'page': 'Meta/validation/09_inert_settings.md',
        'phrase': '没有读取点',
        'reader': r'\.auto_smooth_after_plan\(\)',
    },

    {
        # Present in planning_options.proto, never queried by PlannerServer.
        'field': 'auto_smooth_duration',
        'scope': ('autonomy/planning',),
        'exclude': (),
        'page': 'Meta/validation/09_inert_settings.md',
        'phrase': '没有读取点',
        'reader': r'\.auto_smooth_duration\(\)',
    },

    {
        # Present in planning_options.proto, never queried by PlannerServer.
        'field': 'path_simplify_epsilon',
        'scope': ('autonomy/planning',),
        'exclude': (),
        'page': 'Meta/validation/09_inert_settings.md',
        'phrase': '路径不会被简化',
        'reader': r'\.path_simplify_epsilon\(\)',
    },

    {
        # Present in planning_options.proto, never queried by PlannerServer.
        'field': 'smoother_plugins',
        'scope': ('autonomy/planning',),
        'exclude': (),
        'page': 'Meta/validation/09_inert_settings.md',
        'phrase': '固定为 SimpleSmoother',
        'reader': r'\.smoother_plugins\(\)',
    },
    {
        # OTA option promises package signing but no code reads it.
        'field': 'require_signature',
        'scope': ('autonomy/system/ota',),
        'exclude': (),
        'page': 'Meta/validation/09_inert_settings.md',
        'phrase': '没有读取点',
        'reader': r'\.require_signature\(\)',
    },
    {
        # Nested BT file names in navigator.pb.txt; the runtime tree comes from BtDefaults.
        'field': 'behavior_tree_file',
        'scope': ('autonomy/task/navigation',),
        'exclude': (),
        'page': 'Meta/validation/09_inert_settings.md',
        'phrase': '树名由',
        'reader': r'\.behavior_tree_file\(\)',
    },
]

SUFFIX = ('.cpp', '.hpp', '.h', '.cc')


def readers(claim):
    pattern = re.compile(claim['reader'])
    hits = []
    for base_dir in claim['scope']:
        root = os.path.join(ROOT, base_dir)
        if os.path.isfile(root):
            with open(root, encoding='utf-8', errors='ignore') as fh:
                for line_no, line in enumerate(fh, 1):
                    if pattern.search(line):
                        hits.append('%s:%d' % (base_dir, line_no))
            continue
        if not os.path.isdir(root):
            continue
        for base, _dirs, files in os.walk(root):
            for name in sorted(files):
                if not name.endswith(SUFFIX):
                    continue
                path = os.path.join(base, name)
                rel = os.path.relpath(path, ROOT)
                if any(skip in rel for skip in claim['exclude']):
                    continue
                with open(path, encoding='utf-8', errors='ignore') as fh:
                    for line_no, line in enumerate(fh, 1):
                        if pattern.search(line):
                            hits.append('%s:%d' % (rel, line_no))
    return hits


def states_claim(claim):
    path = os.path.join(SRC, claim['page'])
    with open(path, encoding='utf-8') as fh:
        for line in fh:
            if claim['field'] in line and claim['phrase'] in line:
                return True
    return False


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--list', action='store_true')
    args = ap.parse_args(argv)

    if args.list:
        for claim in CLAIMS:
            print('%-26s %-40s %s' % (claim['field'], claim['page'], claim['phrase']))
        return 0

    bad = []
    for claim in CLAIMS:
        if not states_claim(claim):
            bad.append('%s: %s no longer says "%s"'
                       % (claim['field'], claim['page'], claim['phrase']))
            continue
        hits = readers(claim)
        allowed = claim.get('allowed', 0)
        if len(hits) > allowed:
            bad.append('%s: %s now reads it %d time(s) (%s), the page still calls it inert'
                       % (claim['field'], claim['scope'], len(hits), ', '.join(hits[:3])))

    for item in bad:
        print('STALE ' + item)
    print('inert claims: %d checked, %d stale' % (len(CLAIMS), len(bad)))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())

