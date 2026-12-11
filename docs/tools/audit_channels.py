#!/usr/bin/env python3
"""Check that channel names quoted in the docs exist as literals in the repo.

A channel name is one of the few strings a reader copies verbatim into a
command. One wrong character and the subscriber silently receives nothing, so
a fabricated name is worse than a wrong number.

Candidate: a backticked token of the form /seg/seg (at least two segments,
lowercase, no extension). Single-segment suffixes such as /mask are skipped
because pages use them relative to a prefix. Filesystem prefixes (/tmp, /usr
...) are skipped.

Usage:
    python3 docs/tools/audit_channels.py [--list]
"""

from __future__ import annotations

import argparse
import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
SRC = os.path.join(ROOT, 'docs', 'source')
PACKAGES = ('.', 'autonomy', 'autolink', 'autoviz', 'automsgs', 'autosim',
            'automanip', 'autoloop', 'autodriver')
SUFFIX = ('.cpp', '.hpp', '.h', '.cc', '.py', '.yaml', '.yml', '.pb.txt',
          '.lua', '.json', '.xml', '.dag', '.launch')

TICK = chr(96)
CODE = re.compile(TICK + '([^' + TICK + '\\n]+)' + TICK)
NAME = re.compile(r'^/[a-z0-9_]+(?:/[a-z0-9_]+)+$')

FILESYSTEM = {
    '/tmp', '/usr', '/opt', '/etc', '/var', '/dev', '/proc', '/sys',
    '/workspace', '/data', '/validation', '/lib', '/home', '/mnt', '/media',
    '/srv', '/run', '/bin', '/sbin', '/root', '/validation',
}

# Illustrative names used to explain a naming rule; they are not channels.
# The example_msgs snippet in 14_Commsgs/02_quickstart.md uses this name on
# purpose: the type it demonstrates is ExampleStatus, not a shipped message.
ALLOW = {
    '/example/status',
    '/map/query',    # 03_Communication/04_service.md: naming convention example
    '/mode/switch',  # same table
}


def literals():
    found = set()
    quote = re.compile(r'["\'](/[A-Za-z0-9_\-/{}]+)["\']')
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
                found.update(quote.findall(text))
    return found


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--list', action='store_true')
    args = ap.parse_args(argv)

    known = literals()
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
                    for block in CODE.findall(line):
                        token = block.strip()
                        if not NAME.match(token):
                            continue
                        if '/' + token.strip('/').split('/')[0] in FILESYSTEM:
                            continue
                        checked += 1
                        if token in known or token in ALLOW:
                            continue
                        key = (rel, line_no, token)
                        if key in seen:
                            continue
                        seen.add(key)
                        missing.append('%s:%d  %s' % (rel, line_no, token))

    quoted = re.compile(r'"(/[a-z0-9_]+(?:/[a-z0-9_]+)+)"')
    for base, _dirs, files in os.walk(SRC):
        for name in sorted(files):
            if not name.endswith('.md'):
                continue
            path = os.path.join(base, name)
            rel = os.path.relpath(path, SRC)
            with open(path, encoding='utf-8') as fh:
                for line_no, line in enumerate(fh, 1):
                    for token in quoted.findall(line):
                        if '/' + token.strip('/').split('/')[0] in FILESYSTEM:
                            continue
                        checked += 1
                        if token in known or token in ALLOW:
                            continue
                        key = (rel, line_no, token)
                        if key in seen:
                            continue
                        seen.add(key)
                        missing.append('%s:%d  %s (quoted)' % (rel, line_no, token))

    if args.list:
        print('checked %d channel reference(s)' % checked)
        return 0
    for item in missing:
        print('UNKNOWN ' + item)
    print('channel names: %d reference(s) checked, %d not found in sources'
          % (checked, len(missing)))
    return 1 if missing else 0


if __name__ == '__main__':
    sys.exit(main())

