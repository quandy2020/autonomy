#!/usr/bin/env python3
"""Advisory audit: do the paths and evidence the docs cite actually exist?

The doc set quotes many concrete artifacts: source files, config files, and
docs/validation evidence. A citation that points at nothing is the most
expensive kind of documentation bug - the reader trusts it and loses an hour.

Two classes are reported:

  R1  a backticked path containing a slash that resolves neither as-is, nor
      under a package root, nor by basename anywhere in the repository
  R2  a docs/validation artifact reference that does not exist

Asset roots (labels/, include/, models/, processed/, ...) are skipped: those
are paths inside a model or dataset directory, not repository files.

Exit status is 0 unless --strict is passed, so it can run in editors without
blocking the build.

Usage:
  python3 docs/tools/audit_references.py docs/source
  python3 docs/tools/audit_references.py docs/source --strict
"""
import argparse
import os
import re
import sys

EXT = ('py', 'cpp', 'hpp', 'h', 'proto', 'launch', 'dag', 'yaml', 'yml',
       'lua', 'xml', 'txt', 'json', 'sh', 'bash')
ROOTS = ('autonomy', 'autolink', 'automsgs', 'autosim', 'autoviz', 'automanip',
         'autoloop', 'autodriver', 'docker', 'scripts', 'docs', 'benchmark',
         'tools', 'data')
ASSET_ROOTS = ('labels/', 'models/', 'include/', 'processed/', 'thirdparty/',
               'assets/', 'bin/', 'lib/')

# Artifacts that exist on the robot at run time, never in the checkout.
# They are quoted so the reader knows where to look, so they are not broken
# links. Add a line only together with the reason it cannot be in the repo.
RUNTIME = {
    'gate/latest.json',  # autoloop gate snapshot written on the robot
}

TICK = chr(96)
FENCE3 = TICK * 3
PATH_TOK = re.compile(TICK + r'([A-Za-z0-9_][A-Za-z0-9_./-]*\.(?:' +
                      '|'.join(EXT) + r'))' + TICK)
VALIDATION = re.compile(r'docs/validation/([A-Za-z0-9_./-]+)')
FENCE = re.compile(r'^\s*(' + FENCE3 + r'+|~~~+)')


def strip_code(text):
    out, fence = [], None
    for line in text.splitlines():
        if FENCE.match(line):
            fence = None if fence else True
            continue
        if fence is None:
            out.append(line)
    return '\n'.join(out)


def repo_root(source_root):
    return os.path.dirname(os.path.dirname(os.path.abspath(source_root)))


def index_names(root):
    names = set()
    for dirpath, dirnames, files in os.walk(root):
        dirnames[:] = [d for d in dirnames if d not in ('.git', 'build', '_build')]
        names.update(files)
    return names


def is_pair(tok):
    """foo.hpp/.cpp is shorthand for two files of the same base name."""
    return '/.' in tok


def pair_base(tok):
    return tok.split('/.')[0].split('/')[-1]


def resolves(tok, root, names):
    if any(tok.startswith(p) for p in ASSET_ROOTS):
        return True
    cands = [os.path.join(root, tok)]
    cands += [os.path.join(root, r, tok) for r in ROOTS]
    if any(os.path.exists(c) for c in cands):
        return True
    return tok.split('/')[-1] in names


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('root', nargs='?', default='docs/source')
    ap.add_argument('--strict', action='store_true',
                    help='exit 1 when anything is unresolved')
    args = ap.parse_args()

    root = repo_root(args.root)
    names = index_names(root)
    vbase = os.path.join(root, 'docs', 'validation')

    r1, r2 = {}, {}
    for dirpath, _, files in os.walk(args.root):
        for name in sorted(files):
            if not name.endswith('.md') or name == 'STYLE.md':
                continue
            path = os.path.join(dirpath, name)
            rel = os.path.relpath(path, args.root)
            prose = strip_code(open(path, encoding='utf-8').read())

            for no, line in enumerate(prose.splitlines(), 1):
                for tok in PATH_TOK.findall(line):
                    if '/' not in tok or '<' in tok or '{' in tok or '*' in tok:
                        continue
                    if tok in RUNTIME:
                        continue
                    if 'docs/validation/' in tok:
                        continue  # reported by R2
                    if is_pair(tok):
                        if pair_base(tok) in names:
                            continue
                    elif resolves(tok, root, names):
                        continue
                    r1.setdefault(tok, []).append('%s:%d' % (rel, no))

                for art in VALIDATION.findall(line):
                    art = art.rstrip('.,;:)')
                    if art.endswith('-'):
                        continue  # prefix notation, e.g. v2.39-shared-bspline-
                    if os.path.exists(os.path.join(vbase, art)):
                        continue
                    r2.setdefault(art, []).append('%s:%d' % (rel, no))

    nfiles = len(os.listdir(vbase)) if os.path.isdir(vbase) else 0
    print('repo root       : %s' % root)
    print('validation files: %d' % nfiles)

    for tag, title, table in (
            ('R1', 'backticked paths that resolve nowhere', r1),
            ('R2', 'docs/validation artifacts that do not exist', r2)):
        print('\n%s  %s: %d' % (tag, title, len(table)))
        for key in sorted(table):
            print('   %-58s %s' % (key, ', '.join(table[key][:3])))

    total = len(r1) + len(r2)
    print('\nunresolved total: %d' % total)
    if args.strict and total:
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
