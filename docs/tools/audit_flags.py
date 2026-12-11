#!/usr/bin/env python3
"""Check that every --flag in the docs is a real option somewhere in the repo.

A flag is typed by hand. A typo such as --confg or --save_state_filenames is
silent at best: the program prints its usage text and exits, and the reader
assumes the feature is missing.

Known flags come from source, scripts and configs (never from other Markdown,
so a mistake cannot vouch for itself). Third-party command-line options
(docker, colcon, git) are allowlisted. Wildcard notations such as --load_* are
skipped because they stand for a family.

Usage:
    python3 docs/tools/audit_flags.py [--list]
"""

from __future__ import annotations

import argparse
import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
SRC = os.path.join(ROOT, 'docs', 'source')
PACKAGES = ('.', 'autonomy', 'autolink', 'autoviz', 'automsgs', 'autosim',
            'automanip', 'autoloop', 'autodriver', 'scripts', 'ansible')

SUFFIX = ('.cpp', '.hpp', '.h', '.cc', '.py', '.sh', '.bash', '.yaml', '.yml',
          '.pb.txt', '.lua', '.json', '.xml', '.cmake', '.txt', '.cfg', '.ini',
          '.toml', '.dag', '.launch')

FLAG = re.compile(r'(?<![\w-])(--[a-z][a-z0-9_\-]*)')

# Qt declares options without the leading dashes and adds them itself, so
# QCommandLineOption("ws-port") shows up in the docs as --ws-port.
QT_OPTION = re.compile(
    r'QCommandLineOption\s*\w*\s*\(\s*(?:QStringLiteral\(\s*)?"([a-z][a-z0-9\-]*)"')

# Options of tools that are not part of this repository.
EXTERNAL = {
    '--shm-size', '--ipc', '--rm', '--publish', '--platform', '--privileged',
    '--network', '--name', '--env', '--volume', '--gpus', '--device', '--user',
    '--detach', '--tty', '--interactive', '--entrypoint', '--workdir',
    '--packages-up-to', '--packages-select', '--cmake-args', '--event-handlers',
    '--build-base', '--install-base', '--merge-install', '--symlink-install',
    '--parallel-workers', '--allow-overriding', '--no-deps', '--only-package',
    '--origin', '--recurse-submodules', '--depth', '--single-branch',
}


def known_flags():
    found = set()
    for package in PACKAGES:
        root = os.path.join(ROOT, package)
        if not os.path.isdir(root):
            continue
        for base, _dirs, files in os.walk(root):
            for name in files:
                if not name.endswith(SUFFIX):
                    continue
                path = os.path.join(base, name)
                try:
                    text = open(path, encoding='utf-8', errors='ignore').read()
                except OSError:
                    continue
                found.update(FLAG.findall(text))
                for name in QT_OPTION.findall(text):
                    found.add('--' + name)
    return found


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--list', action='store_true')
    args = ap.parse_args(argv)

    known = known_flags()
    missing = []
    checked = 0
    seen = set()

    for base, _dirs, files in os.walk(SRC):
        for name in sorted(files):
            if not name.endswith('.md'):
                continue
            path = os.path.join(base, name)
            rel = os.path.relpath(path, SRC)
            with open(path, encoding='utf-8') as fh:
                for line_no, line in enumerate(fh, 1):
                    for match in FLAG.finditer(line):
                        flag = match.group(1)
                        # --load_* names a family of options, not one option.
                        if line[match.end():match.end() + 1] == '*':
                            continue
                        if flag in EXTERNAL:
                            continue
                        checked += 1
                        if flag in known:
                            continue
                        key = (rel, line_no, flag)
                        if key in seen:
                            continue
                        seen.add(key)
                        missing.append('%s:%d  %s' % (rel, line_no, flag))

    if args.list:
        print('checked %d flag reference(s)' % checked)
        return 0
    for item in missing:
        print('UNKNOWN ' + item)
    print('flags: %d reference(s) checked, %d unknown' % (checked, len(missing)))
    return 1 if missing else 0


if __name__ == '__main__':
    sys.exit(main())

