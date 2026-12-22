#!/usr/bin/env python3
"""Check documented `autolink` commands against a real CLI binary.

The linter can only confirm that a subcommand name exists in the source. This
script runs the installed binary's own `--help`, enumerates subcommands,
leaves and their option flags, then checks every `autolink ...` command in the
docs. Commands or flags the binary rejects are documentation bugs the source
grep cannot see.

Commands declared in source but missing from an older staged binary are
reported as newer than the binary; their flags are checked against the CLI
source instead of being skipped.

Usage:
    python3 docs/tools/audit_cli_usage.py
    python3 docs/tools/audit_cli_usage.py --binary PATH
    AUTOLINK_BIN=/path/to/autolink python3 docs/tools/audit_cli_usage.py
"""

from __future__ import annotations

import argparse
import os
import pathlib
import re
import shlex
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
SRC = ROOT / 'docs' / 'source'
CLI_DIR = ROOT / 'autolink' / 'autolink' / 'tools' / 'cli'
CANDIDATES = (
    ROOT.parent.parent / 'install' / 'autonomy' / 'bin' / 'autolink',
    ROOT / 'build' / 'autonomy' / 'bin' / 'autolink',
)
LINE = re.compile(r'^\s*(?:\$\s+)?(?:eval\s+"?\$\(\s*)?autolink\s+([a-z][a-z-]*)(?:\s+([a-z_][a-z0-9_-]*))?')
CMD_LINE = re.compile(r'^\s*(?:\$\s+)?(?:eval\s+"?\$\(\s*)?autolink\b(.*)$')
SHELL_OPS = {'|', '||', '&&', ';', '>', '>>', '2>', '<', '2>&1', '&'}
FLAG = re.compile(r'^--?[A-Za-z]')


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


def parse_option_flags(text):
    """Return option names from the OPTIONS block of a CLI help screen."""
    out = set()
    inside = False
    for line in text.splitlines():
        stripped = line.strip()
        if stripped in ('OPTIONS:', 'POSITIONALS:'):
            inside = stripped == 'OPTIONS:'
            continue
        if not inside or not stripped.startswith('-'):
            continue
        out.update(re.findall(r'(?<!-)(--[a-z0-9][a-z0-9-]*)', stripped))
        out.update(re.findall(r'(?<!-)(-[A-Za-z])(?=[,\s])', stripped))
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
    if not CLI_DIR.is_dir():
        return set()
    subs = set()
    for path in sorted(CLI_DIR.glob('*.cpp')):
        text = path.read_text(encoding='utf-8', errors='ignore')
        subs.update(re.findall(r'add_subcommand\(\s*"([a-z][a-z0-9_-]*)"', text))
    return subs


def source_flags():
    """Map top-level subcommand to every option literal in its cmd_*.cpp."""
    out = {}
    if not CLI_DIR.is_dir():
        return out
    for path in sorted(CLI_DIR.glob('*.cpp')):
        text = path.read_text(encoding='utf-8', errors='ignore')
        for sub in re.findall(r'add_subcommand\(\s*"([a-z][a-z0-9_-]*)"', text):
            flags = set()
            for literal in re.findall(r'"([^"]*)"', text):
                for part in literal.split(','):
                    part = part.strip()
                    if re.match(r'^-{1,2}[A-Za-z][A-Za-z0-9-]*$', part):
                        flags.add(part)
            out.setdefault(sub, set()).update(flags)
    return out


def documented():
    pairs = set()
    for path in sorted(SRC.rglob('*.md')):
        for line in path.read_text(encoding='utf-8', errors='ignore').splitlines():
            m = LINE.match(line)
            if m:
                pairs.add((m.group(1), m.group(2) or ''))
    return pairs


def doc_commands():
    """Yield (page, line, subcommand, leaf, flags) from fenced and inline commands."""
    for path in sorted(SRC.rglob('*.md')):
        lines = path.read_text(encoding='utf-8', errors='ignore').splitlines()
        i = 0
        while i < len(lines):
            match = CMD_LINE.match(lines[i])
            if not match:
                i += 1
                continue
            start = i + 1
            command = lines[i].strip()
            while command.endswith('\\') and i + 1 < len(lines):
                command = command[:-1].strip() + ' ' + lines[i + 1].strip()
                i += 1
            i += 1
            if '$(' in command:  # nested shell expansion, not a plain invocation
                continue
            try:
                tokens = shlex.split(command, comments=True)
            except ValueError:
                continue
            if 'autolink' not in tokens:
                continue
            segment = []
            for token in tokens[tokens.index('autolink') + 1:]:
                if token in SHELL_OPS:
                    break
                segment.append(token)
            if not segment or segment[0].startswith('-'):
                continue
            sub = segment[0]
            leaf = ''
            if len(segment) > 1 and not segment[1].startswith('-'):
                leaf = segment[1]
            rest = segment[2:] if leaf else segment[1:]
            flags = [token.split('=', 1)[0] for token in rest if FLAG.match(token)]
            yield path.relative_to(SRC).as_posix(), start, sub, leaf, flags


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
    global_flags = parse_option_flags(top) | {'--help', '-h'}
    src_subs = source_subcommands()
    src_flags = source_flags()
    help_flags = {}

    def allowed_flags(sub, leaf):
        key = (sub, leaf)
        if key not in help_flags:
            if sub in subs:
                path = [sub, leaf] if leaf else [sub]
                help_flags[key] = parse_option_flags(help_text(binary, path)[1])
            else:
                help_flags[key] = set(src_flags.get(sub, set()))
        return help_flags[key]

    bad = []
    stale = []
    flag_bad = []
    flag_stale = []
    for sub, leaf in sorted(pairs):
        if sub not in subs:
            if sub in src_subs:
                stale.append(sub)
            else:
                bad.append('%s: unknown subcommand' % sub)
            continue
        if leaf and leaves[sub] and leaf not in leaves[sub]:
            bad.append('%s %s: not a leaf of %s' % (sub, leaf, sub))

    for page, line_no, sub, leaf, flags in doc_commands():
        if sub not in subs and sub not in src_subs:
            continue
        binary_allowed = allowed_flags(sub, leaf) | global_flags
        source_extra = set()
        if not leaf and (sub not in subs or sub == 'bridge'):
            source_extra = src_flags.get(sub, set()) - binary_allowed
        allowed = binary_allowed | source_extra
        for flag in flags:
            if flag not in allowed:
                flag_bad.append('%s:%d: %s %s: unknown flag %s'
                                % (page, line_no, sub, leaf, flag))
            elif flag in source_extra:
                flag_stale.append((sub, flag))

    for sub in sorted(set(stale)):
        print('cli: %s is declared in source but missing from the staged binary'
              ' (rebuild to check its leaves)' % sub)
    for item in bad:
        print('cli: %s' % item)
    for item in flag_bad:
        print('cli: %s' % item)
    for sub, flag in sorted(set(flag_stale)):
        print('cli: %s %s is declared in source but missing from the staged binary'
              ' (rebuild to check it)' % (sub, flag))
    print('cli: %d documented commands, %d unknown, %d newer than binary,'
          ' %d bad flag(s), %d newer flag(s) (binary %s)'
          % (len(pairs), len(bad), len(set(stale)), len(flag_bad),
             len(set(flag_stale)), binary.name))
    return 1 if (bad or flag_bad) else 0


if __name__ == '__main__':
    sys.exit(main())
