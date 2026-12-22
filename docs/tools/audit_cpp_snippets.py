#!/usr/bin/env python3
"""Syntax-check standalone C++ examples in the documentation.

Only blocks that can be compiled on their own are checked: blocks containing
`int main(`, plus blocks whose first line carries `// docs:compile`. Narrative
fragments and API signatures are skipped by design.

The check prefers a running development container because the host may not
carry protobuf/Qt headers. If no usable compiler environment is found the
script prints a skip line and exits zero, so a docs-only checkout still works.

Environment:
    DOCS_CXX_CONTAINER   docker container name (default: SpaceHero)
    AUTONOMY_PREFIX      install prefix for host compilation
    DOCS_CXX_INCLUDE     extra include dirs for host compilation (colon list)

Usage:
    python3 docs/tools/audit_cpp_snippets.py
    python3 docs/tools/audit_cpp_snippets.py --list
"""

from __future__ import annotations

import argparse
import os
import pathlib
import re
import shutil
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
SRC = ROOT / 'docs' / 'source'
BLOCK = re.compile(r'^[ \t]*```cpp[ \t]*\n(.*?)^[ \t]*```[ \t]*$', re.M | re.S)
MARKER = '// docs:compile'
CONTAINER = os.environ.get('DOCS_CXX_CONTAINER', 'SpaceHero')
CONTAINER_PREFIX = '/workspace/autonomy/install/autonomy'


def snippets():
    for path in sorted(SRC.rglob('*.md')):
        text = path.read_text(encoding='utf-8', errors='ignore')
        for match in BLOCK.finditer(text):
            code = match.group(1)
            head = code.lstrip().splitlines()[:1]
            if 'int main(' not in code and not (head and MARKER in head[0]):
                continue
            line = text.count('\n', 0, match.start()) + 1
            yield path.relative_to(SRC).as_posix(), line, code


def docker_ready():
    if shutil.which('docker') is None:
        return False
    try:
        proc = subprocess.run(
            ['docker', 'exec', CONTAINER, 'bash', '-lc',
             'test -d %s/include && command -v g++ >/dev/null' % CONTAINER_PREFIX],
            capture_output=True, text=True, timeout=20)
    except (OSError, subprocess.SubprocessError):
        return False
    return proc.returncode == 0


def host_prefix():
    env = os.environ.get('AUTONOMY_PREFIX')
    if env:
        return pathlib.Path(env)
    for cand in (ROOT.parent.parent / 'install' / 'autonomy',
                 pathlib.Path('/workspace/autonomy/install/autonomy')):
        if (cand / 'include').is_dir():
            return cand
    return None


def host_ready(prefix):
    """Return True only if the host prefix can resolve project + protobuf headers."""
    if prefix is None or shutil.which('g++') is None:
        return False
    probe = pathlib.Path('/tmp/docs_cpp_probe.cpp')
    probe.write_text("""#include <automsgs/msgs/std_msgs/header.pb.h>
int main() { return 0; }
""", encoding='utf-8')
    command = ['g++', '-std=c++17', '-fPIC', '-fsyntax-only', '-I', str(prefix / 'include')]
    extra = os.environ.get('DOCS_CXX_INCLUDE')
    if extra:
        for item in extra.split(os.pathsep):
            command.extend(['-I', item])
    command.append(str(probe))
    try:
        return subprocess.run(command, capture_output=True, text=True, timeout=60).returncode == 0
    except (OSError, subprocess.SubprocessError):
        return False


def compile_docker(code):
    command = ('cat > /tmp/docs_cpp_snippet.cpp && '
               'g++ -std=c++17 -fPIC -fsyntax-only '
               '-I%s/include -I/usr/include/eigen3 '
               '/tmp/docs_cpp_snippet.cpp' % CONTAINER_PREFIX)
    return subprocess.run(['docker', 'exec', '-i', CONTAINER, 'bash', '-lc', command],
                          input=code, capture_output=True, text=True, timeout=120)


def compile_host(code, prefix):
    includes = [str(prefix / 'include'), '/usr/include/eigen3']
    extra = os.environ.get('DOCS_CXX_INCLUDE')
    if extra:
        includes.extend(extra.split(os.pathsep))
    path = pathlib.Path('/tmp/docs_cpp_snippet.cpp')
    path.write_text(code, encoding='utf-8')
    command = ['g++', '-std=c++17', '-fPIC', '-fsyntax-only']
    for item in includes:
        command.extend(['-I', item])
    command.append(str(path))
    if shutil.which('g++') is None:
        return None
    return subprocess.run(command, capture_output=True, text=True, timeout=120)


def first_error(text):
    for line in text.splitlines():
        if 'error:' in line:
            return line.strip()[:160]
    return (text.strip().splitlines() or ['unknown error'])[-1][:160]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--list', action='store_true', help='print every checked block')
    args = ap.parse_args()

    items = list(snippets())
    if args.list:
        for page, line, _code in items:
            print('%s:%d' % (page, line))
        return 0

    use_docker = docker_ready()
    prefix = host_prefix()
    use_host = not use_docker and host_ready(prefix)
    if not use_docker and not use_host:
        print('cpp: no compiler environment (container %s / host prefix), check skipped'
              % CONTAINER)
        return 0

    bad = 0
    for page, line, code in items:
        proc = compile_docker(code) if use_docker else compile_host(code, prefix)
        if proc is None:
            print('cpp: no compiler, check skipped')
            return 0
        if proc.returncode == 0:
            print('cpp: %s:%d ok' % (page, line))
        else:
            bad += 1
            print('cpp: %s:%d FAIL: %s' % (page, line, first_error(proc.stderr)))
    print('cpp: %d standalone example(s), %d failure(s), runner=%s'
          % (len(items), bad, 'docker:' + CONTAINER if use_docker else 'host'))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
