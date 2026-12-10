#!/usr/bin/env python3
"""Drop handwritten numbers from toctree entry captions.

``0 指南 <00_guide>`` becomes ``指南 <00_guide>``. Sphinx prepends the real number
when the toctree carries ``:numbered:``; a textual prefix would be printed twice.
"""
import os
import sys

ENTRY = __import__('re').compile(r'^(\s+)(\d+(?:\.\d+)*)\s+(\S.*?)(\s*<[^>]+>\s*)$')


def main(root):
    total, files = 0, []
    for dirpath, dirnames, names in os.walk(root):
        dirnames[:] = [d for d in dirnames if d != '_build']
        for name in names:
            if not name.endswith('.rst'):
                continue
            path = os.path.join(dirpath, name)
            with open(path, encoding='utf-8') as f:
                lines = f.read().splitlines(keepends=True)
            out, changed = [], 0
            for line in lines:
                stripped = line.rstrip('\n')
                m = ENTRY.match(stripped)
                if m:
                    line = '%s%s%s\n' % (m.group(1), m.group(3), m.group(4))
                    changed += 1
                out.append(line)
            if changed:
                with open(path, 'w', encoding='utf-8') as f:
                    f.write(''.join(out))
                total += changed
                files.append((path, changed))
    print('captions cleaned: %d in %d files' % (total, len(files)))
    for path, n in files:
        print('   %-56s %d' % (os.path.relpath(path, root), n))


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else 'docs/source')
