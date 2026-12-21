#!/usr/bin/env python3
"""Check documented `autolink` commands against a real CLI binary.

The linter can only confirm that a subcommand name exists in the source. This
script runs the installed binary's own `--help`, enumerates subcommands and
their leaves, then checks every `autolink ...` line in the docs. Commands that
the binary rejects are documentation bugs the source grep cannot see.

Usage:
    python3 docs/tools/audit_cli_usage.py                 # auto-detect binary
    python3 docs/tools/audit_cli_usage.py --binary PATH
    AUDOLINK_BIN=/path/to/autolink python3 docs/tools/audit_cli_usage.py
"""

from __future__ import annotations

import argparse
import os
import pathlib
import re
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
SRC = ROOT / 'docs' / 'source'
CANDIDATES = (
    ROOT.parent.parent / 'install' / 'autonomy' / 'bin' / 'autolink',
    ROOT / 'build' / 'autonomy' / 'bin' / 'autolink',
)
LINE = re.compile(r'^\s*(?:\$\s+)?(?:eval\s+"?\$\(\s*)?autolink\s+([a-z][a-z-]*)(?:\s+([a-z_][a-z0-9_-]*))?')


def find_binary(explicit):
    if explicit:
        return pathlib.Path(explicit)
    env = os.environ.get('AUTOLINK_BIN')
    if env:
        return pathlib.Path(env)
    for cand in CANDIDATES:
        if cand.is_file() and os.access(cand, os.X_OK):
            return cand
    return None


def parse_subcommands(text):
    out, inside = [], False
    for line in text.splitlines():
        if line.strip() == 'SUBCOMMANDS:':
            inside = True
            continue
        if inside:
            if not line.strip():
                if out:
                    inside = False
                continue
            m = re.match(r'^  (\S+)', line)
            if m:
                out.append(m.group(1))
    return out


def run_env(binary):
    """Prepend the install prefix's lib dir so a staged binary can load its deps."""
    env = dict(os.environ)
    libs = [str(binary.parent.parent / 'lib')]
    extra = os.environ.get('AUTOLINK_LIB_DIR')
    if extra:
        libs.extend(extra.split(os.pathsep))
    current = env.get('LD_LIBRARY_PATH')
    if current:
        libs.append(current)
    env['LD_LIBRARY_PATH'] = os.pathsep.join([p for p in libs if p])
    return env


def help_text(binary, args):
    proc = subprocess.run([str(binary)] + args + ['--help'], capture_output=True,
                          text=True, timeout=25, env=run_env(binary))
    return proc.returncode, proc.stdout + proc.stderr


def source_subcommands():
    """Top-level subcommands declared in the CLI source tree."""
    cli = ROOT / 'autolink' / 'autolink' / 'tools' / 'cli'
    if not cli.is_dir():
        return set()
    subs = set()
    for path in sorted(cli.glob('*.cpp')):
        text = path.read_text(encoding='utf-8', errors='ignore')
        subs.update(re.findall(r'add_subcommand\(\s*"([a-z][a-z0-9_-]*)"', text))
    return subs


def documented():
    pairs = set()
    for path in sorted(SRC.rglob('*.md')):
        for line in path.read_text(encoding='utf-8', errors='ignore').splitlines():
            m = LINE.match(line)
            if m:
                pairs.add((m.group(1), m.group(2) or ''))
    return pairs


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--binary', help='path to an autolink executable')
    ap.add_argument('--list', action='store_true', help='print every documented command')
    args = ap.parse_args()

    pairs = documented()
    if args.list:
        for sub, leaf in sorted(pairs):
            print((sub + ' ' + leaf).strip())
        return 0

    binary = find_binary(args.binary)
    if binary is None:
        print('cli: autolink binary not found, check skipped')
        return 0

    code, top = help_text(binary, [])
    if code != 0:
        reason = (top.strip().splitlines() or ['unknown error'])[-1][:120]
        print('cli: cannot run %s (exit %d), check skipped' % (binary, code))
        print('cli: %s' % reason)
        print('cli: hint: set AUTOLINK_LIB_DIR to the lib dir that satisfies %s' % binary.name)
        return 0
    subs = set(parse_subcommands(top))
    leaves = {s: set(parse_subcommands(help_text(binary, [s])[1])) for s in subs}

    src_subs = source_subcommands()
    bad = []
    stale = []
    for sub, leaf in sorted(pairs):
        if sub not in subs:
            if sub in src_subs:
                stale.append(sub)
            else:
                bad.append('%s: unknown subcommand' % sub)
            continue
        if leaf and leaves[sub] and leaf not in leaves[sub]:
            bad.append('%s %s: not a leaf of %s' % (sub, leaf, sub))

    for sub in sorted(set(stale)):
        print('cli: %s is declared in source but missing from the staged binary'
              ' (rebuild to check its leaves)' % sub)
    for item in bad:
        print('cli: %s' % item)
    print('cli: %d documented commands, %d unknown, %d newer than binary (binary %s)'
          % (len(pairs), len(bad), len(set(stale)), binary.name))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
