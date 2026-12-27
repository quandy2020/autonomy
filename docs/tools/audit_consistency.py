#!/usr/bin/env python3
"""Check that one config key keeps one value across every page that quotes it.

The fact audit pins a value on one page. When the same key also appears in
another page's parameter table, a second number can drift without anyone
noticing -- max_receive_message_bytes was documented as 100 MiB on one page
and 10 MiB on another for exactly this reason.

Each entry names a key, the value it must show, and the shape of that value so
that rows writing "0 取默认" without a number are skipped rather than failed.

The second kind of drift is structural: two pages document the same class,
and one grows a field the other never hears about. SAME_SET pins the pairs
that must agree; --discover prints every pair whose parameter keys overlap
enough to be worth a look, so a newly split page shows up on its own.

Usage:
    python3 docs/tools/audit_consistency.py [--list] [--discover]
"""

from __future__ import annotations

import argparse
import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
SRC = os.path.join(ROOT, 'docs', 'source')

TICK = chr(96)
ROW = re.compile(r'^\|\s*' + TICK + r'([\w.]+)' + TICK + r'\s*\|(.*)\|\s*$')

# (key, regex the row must contain once it states a value, description)
CHECKS = [
    ('max_receive_message_bytes', r'100\s*MiB', 'bridge 单条接收上限'),
    ('max_send_message_bytes', r'100\s*MiB', 'bridge 单条发送上限'),
    ('enable_health_check', r'true|proto 未设时 false', 'bridge 健康检查默认开'),
]

# Pages that document the same class must list the same option set.
SAME_SET = [
    ('03_autonomy/control/03_velocity_smoother.md',
     '03_autonomy/control/smoother/01_velocity_smoother_impl.md',
     'VelocitySmoother'),
]


def rows():
    for base, _dirs, files in os.walk(SRC):
        for name in sorted(files):
            if not name.endswith('.md'):
                continue
            path = os.path.join(base, name)
            rel = os.path.relpath(path, SRC)
            with open(path, encoding='utf-8') as fh:
                for line_no, line in enumerate(fh, 1):
                    m = ROW.match(line)
                    if m:
                        yield rel, line_no, m.group(1).split('.')[-1], m.group(2)


def states_value(text):
    # "int32，0" only says "unset"; a stated limit carries a unit.
    return bool(re.search(r'(?:MiB|KiB|GiB|MB)', text)) or 'true' in text or 'false' in text


def param_keys(rel):
    """Backticked first-column keys under a param heading."""
    path = os.path.join(SRC, rel)
    keys = []
    inside = False
    with open(path, encoding="utf-8") as fh:
        for line in fh:
            if line.startswith("## "):
                inside = line.strip() == "## \u53c2\u6570"
                continue
            if not inside:
                continue
            m = ROW.match(line.rstrip(chr(10)))
            if m:
                keys.append(m.group(1).split(".")[-1])
    return keys




def all_param_tables():
    """rel -> set of parameter keys, for every page with a real table."""
    tables = {}
    for base, _dirs, files in os.walk(SRC):
        for name in sorted(files):
            if not name.endswith(".md"):
                continue
            rel = os.path.relpath(os.path.join(base, name), SRC)
            keys = param_keys(rel)
            if len(keys) >= 4:
                tables[rel] = set(keys)
    return tables


def discover(min_overlap=4, min_jaccard=0.5):
    """Pairs whose parameter tables overlap enough to document one thing."""
    import itertools
    tables = all_param_tables()
    known = {(a, b) for a, b, _l in SAME_SET}
    out = []
    for a, b in itertools.combinations(sorted(tables), 2):
        inter = tables[a] & tables[b]
        union = tables[a] | tables[b]
        if len(inter) < min_overlap or not union:
            continue
        score = len(inter) / len(union)
        if score < min_jaccard:
            continue
        out.append((score, len(inter), len(union), a, b,
                    sorted(tables[a] - tables[b]),
                    sorted(tables[b] - tables[a]),
                    (a, b) in known))
    out.sort(reverse=True)
    return out
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--list', action='store_true')
    ap.add_argument('--discover', action='store_true',
                    help='print candidate same-class page pairs')
    args = ap.parse_args(argv)

    if args.list:
        for key, _pat, desc in CHECKS:
            print('%-30s %s' % (key, desc))
        return 0

    if args.discover:
        for score, inter, union, a, b, only_a, only_b, pinned in discover():
            mark = 'pinned' if pinned else 'candidate'
            print('%s  jaccard=%.2f  inter=%d/%d' % (mark, score, inter, union))
            print('    %s' % a)
            print('    %s' % b)
            if only_a:
                print('      A-only: %s' % ', '.join(only_a))
            if only_b:
                print('      B-only: %s' % ', '.join(only_b))
        return 0

    bad = []
    checked = 0
    for rel, line_no, key, rest in rows():
        for want_key, pattern, _desc in CHECKS:
            if key != want_key:
                continue
            if not states_value(rest):
                continue
            checked += 1
            if not re.search(pattern, rest):
                bad.append('%s:%d  %s  %s' % (rel, line_no, key, rest.strip()[:60]))

    for left, right, label in SAME_SET:
        a, b = param_keys(left), param_keys(right)
        if not a or not b:
            bad.append("%s pair: 参数 table missing on one side" % label)
            continue
        only_left = sorted(set(a) - set(b))
        only_right = sorted(set(b) - set(a))
        if only_left or only_right:
            bad.append("%s: %s only=[%s] %s only=[%s]"
                       % (label, left.split("/")[-1], ", ".join(only_left),
                          right.split("/")[-1], ", ".join(only_right)))

    for item in bad:
        print('MISMATCH ' + item)
    print('consistency: %d value(s) checked, %d disagree' % (checked, len(bad)))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())

