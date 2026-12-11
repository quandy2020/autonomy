#!/usr/bin/env python3
"""Check that names quoted in the docs exist in the sources.

Two shapes are checked: Class::member and bare name(). A renamed or invented
symbol is worse than a wrong number: the reader greps for it, finds nothing,
and stops trusting the page.

Skipped: third-party namespaces (std, grpc, Eigen ...), internal namespaces that
merely look like X::y (autonomy::map), and blocks containing angle brackets or
asterisks.

Usage:
    python3 docs/tools/audit_symbols.py [--list]
"""

from __future__ import annotations

import argparse
import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
SRC = os.path.join(ROOT, 'docs', 'source')
# '.' covers the top-level cmake/ directory, where the helper macros live.
PACKAGES = ('.', 'autonomy', 'autolink', 'autoviz', 'automsgs', 'autosim',
            'automanip', 'autoloop', 'autodriver')

TICK = chr(96)
CODE = re.compile(TICK + '([^' + TICK + '\\n]+)' + TICK)
SYM = re.compile(r'([A-Za-z_][A-Za-z0-9_]*)::([A-Za-z_][A-Za-z0-9_]*)')
FUNC = re.compile(r'([A-Za-z_][A-Za-z0-9_]{3,})\(\)')

EXTERNAL = {
    'std', 'absl', 'google', 'grpc', 'grpc_impl', 'Eigen', 'cv', 'pcl', 'tf2',
    'rclcpp', 'yaml', 'boost', 'nlohmann', 'md', 'bt', 'fmt', 'spdlog', 'glog',
    'ceres', 'DAQPResult', 'daqp', 'mppi', 'f2c', 'qpOASES', 'osqp', 'tinyxml2',
    'gazebo', 'ignition', 'gz', 'ogre', 'Qt', 'Ogre',
}

INTERNAL_NS = {
    'autonomy', 'common', 'transform', 'planning', 'perception', 'prediction',
    'vehicle', 'map', 'localization', 'control', 'task', 'audio', 'system',
    'bridge', 'autolink', 'automsgs', 'msgs', 'nav_msgs', 'sensor_msgs',
    'geometry_msgs', 'vision_msgs', 'task_msgs', 'std_msgs', 'rpcs', 'conf',
    'proto', 'costmap_2d', 'esdf', 'navfn', 'esdf_map',
}

SOURCE_SUFFIX = ('.h', '.hpp', '.cc', '.cpp', '.cxx', '.py', '.cmake', '.txt')


def source_identifiers():
    names = set()
    word = re.compile(r'[A-Za-z_][A-Za-z0-9_]*')
    for package in PACKAGES:
        root = os.path.join(ROOT, package)
        if not os.path.isdir(root):
            continue
        for base, _dirs, files in os.walk(root):
            for name in files:
                if not name.endswith(SOURCE_SUFFIX):
                    continue
                if name.endswith('.txt') and name != 'CMakeLists.txt':
                    continue
                path = os.path.join(base, name)
                try:
                    text = open(path, encoding='utf-8', errors='ignore').read()
                except OSError:
                    continue
                names.update(word.findall(text))
    return names


def markdown_lines():
    for base, _dirs, files in os.walk(SRC):
        for name in sorted(files):
            if not name.endswith('.md'):
                continue
            path = os.path.join(base, name)
            rel = os.path.relpath(path, SRC)
            with open(path, encoding='utf-8') as fh:
                for line_no, line in enumerate(fh, 1):
                    yield rel, line_no, line


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--list', action='store_true')
    args = ap.parse_args(argv)

    ident = source_identifiers()
    missing = []
    checked = 0
    seen = set()

    for rel, line_no, line in markdown_lines():
        for block in CODE.findall(line):
            if '<' in block or '*' in block:
                continue
            for m in SYM.finditer(block):
                owner, member = m.group(1), m.group(2)
                if owner in EXTERNAL or member in INTERNAL_NS:
                    continue
                checked += 1
                if member in ident:
                    continue
                key = (rel, line_no, owner + '::' + member)
                if key in seen:
                    continue
                seen.add(key)
                missing.append('%s:%d  %s::%s' % (rel, line_no, owner, member))
            for m in FUNC.finditer(block):
                name = m.group(1)
                checked += 1
                if name in ident:
                    continue
                key = (rel, line_no, name + '()')
                if key in seen:
                    continue
                seen.add(key)
                missing.append('%s:%d  %s()' % (rel, line_no, name))

    if args.list:
        print('checked %d reference(s)' % checked)
        return 0
    for item in missing:
        print('MISSING ' + item)
    print('symbols: %d reference(s) checked, %d with no source match'
          % (checked, len(missing)))
    return 1 if missing else 0


if __name__ == '__main__':
    sys.exit(main())

