#!/usr/bin/env python3
"""Render the Sphinx/MyST sources with Material for MkDocs.

The handbooks are written in MyST so that Sphinx can number chapters and
resolve cross-references. Material for MkDocs reads plain Markdown, so this
script converts the small MyST surface the pages actually use -- admonitions,
explicit target labels, ``{ref}`` roles, ``.rst`` links -- and generates the
navigation from the existing ``index.rst`` toctrees. The Markdown stays the
single source of truth: nothing is edited in place.

Usage:
    PYTHONPATH=/tmp/mkdeps python3 docs/tools/mkdocs_build.py
    PYTHONPATH=/tmp/mkdeps python3 docs/tools/mkdocs_build.py --check
"""

from __future__ import annotations

import argparse
import os
import posixpath
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / 'docs' / 'source'
ASSETS = ROOT / 'docs' / 'assets'
ADMONITIONS = ('note', 'tip', 'warning', 'danger', 'important', 'caution', 'info')
ADC_TITLE = {'note': '注意', 'tip': '提示', 'warning': '警告', 'danger': '危险',
             'important': '重要', 'caution': '小心', 'info': '说明'}

# One-line blurbs for the landing page, keyed by chapter directory.
CHAPTER_BLURBS = {
    '01_Instructions': '系统分层、仓库地图与最短阅读路线，第一次进仓库从这里开始。',
    '02_Installation': '依赖、Docker、编译开关、板端交叉编译与批量部署运维。',
    '03_Communication': 'autolink 的节点、通道、服务、动作、参数与调度模型。',
    '04_Running': '九个进程怎么拉起、谁依赖谁、真机底盘与环境变量。',
    '05_Framework': '配置、插件、变换、几何安全与公共库的共用契约。',
    '06_Localization': '2D 激光、3D 激光与视觉 SLAM 三条后端及统一输出。',
    '07_Map': '代价地图、2.5D 栅格、ESDF 与语义地图的分工。',
    '08_Planning': '全局规划器插件、路径平滑与覆盖作业规划。',
    '09_Control': '七个控制器、检查器、速度平滑与机械臂操作栈。',
    '10_Perception': '检测、分割、深度与跟踪，八个任务头共用一套引擎。',
    '11_Prediction': '运动模型、外推误差与评估口径。',
    '12_Simulation': '五个后端（Habitat / Isaac / MuJoCo / Gazebo Sim / fake）、场景与机器人舞台。',
    '13_Visualization': 'autoviz 的插件体系、数据面板与 ROS 可视化对照。',
    '14_Commsgs': 'protobuf 契约与逐字段参考，2122 个字段全部成表。',
    '15_Bridge': 'gRPC 入口、十个服务、准入闸门与处理器模板。',
    '16_Navigator': '行为树、导航树、插件与故障恢复。',
    '17_Tasks': '导航任务、探索、跟随便携与执行模式。',
    '18_Tools': '脚本、录制回放、监控、数据闭环与评测平台。',
    '19_FAQs': '按现象检索的排障问答。',
    '20_Other': '术语、代码规范、变更记录与数字复核。',
}


def read(path: Path) -> str:
    return path.read_text(encoding='utf-8', errors='ignore')


def parse_toctree(rst: str) -> list[tuple[str, str]]:
    """Return (label, target) pairs from every toctree in an rst file."""
    lines = rst.splitlines()
    out: list[tuple[str, str]] = []
    in_tree = False
    base_indent = 0
    block_start = 0
    for line in lines:
        if line.startswith('.. toctree::'):
            in_tree = True
            base_indent = 0
            block_start = len(out)
            continue
        if not in_tree:
            continue
        if not line.strip():
            if len(out) > block_start:
                in_tree = False
            continue
        indent = len(line) - len(line.lstrip())
        if base_indent == 0:
            base_indent = indent
        if indent < base_indent:
            break
        text = line.strip()
        if text.startswith(':'):
            continue
        m = re.match(r'^(.*?)\s*<([^>]+)>\s*$', text)
        if m:
            out.append((m.group(1).strip(), m.group(2).strip()))
        else:
            out.append((text, text))
    return out


def parse_myst_toctree(text: str) -> list[tuple[str, str]]:
    """Return (label, target) pairs from ```{toctree} blocks in Markdown."""
    out: list[tuple[str, str]] = []
    for block in re.finditer(r'^```\{toctree\}\s*\n(.*?)^```\s*$', text, re.M | re.S):
        for line in block.group(1).splitlines():
            item = line.strip()
            if not item or item.startswith(':'):
                continue
            m = re.match(r'^(.*?)\s*<([^>]+)>\s*$', item)
            out.append((m.group(1).strip(), m.group(2).strip()) if m else (item, item))
    return out


def myst_link_label(text: str, target: str) -> str:
    """Find the visible link text for <target>.md in a Markdown index."""
    m = re.search(r'\[([^\]]+)\]\(%s\.md\)' % re.escape(target), text)
    return m.group(1) if m else ''


def rst_title(rst: str) -> str:
    m = re.search(r'^\s*(\S.*)\n=+\s*$', rst, re.M)
    return m.group(1).strip() if m else ''


def protect_math(text: str) -> str:
    """Keep LaTeX row breaks alive through Python-Markdown's escaping.

    Python-Markdown turns ``\\`` into a single backslash, which collapses
    ``cases`` and ``aligned`` rows. Row breaks are doubled before parsing so the
    rendered text is identical to the source; other escapes are left alone.
    """

    def fix(block: str) -> str:
        return block.replace('\\\\', '\\\\\\\\')

    text = re.sub(r'\$\$.*?\$\$', lambda m: fix(m.group(0)), text, flags=re.S)
    text = re.sub(r'(?<!\$)\$(?!\$)[^$\n]*?\$(?!\$)', lambda m: fix(m.group(0)), text)
    return text


def collect_label_pages(src: Path) -> dict[str, str]:
    """Map explicit MyST label -> page path relative to the source root."""
    pages: dict[str, str] = {}
    for path in sorted(src.rglob('*.md')):
        rel = path.relative_to(src).as_posix()
        for line in read(path).splitlines():
            m = re.match(r'^\(([A-Za-z0-9_.:-]+)\)=\s*$', line)
            if m:
                pages.setdefault(m.group(1), rel)
    return pages


def convert(text: str, anchors: set[str], label_pages: dict[str, str] | None = None,
            current_rel: str | None = None) -> str:
    text = protect_math(text)
    # MyST toctree directives are consumed by Sphinx; Material would render them
    # as a code block, so they are stripped from the Material copy only.
    text = re.sub(r'^```\{toctree\}.*?^```\s*$', '', text, flags=re.S | re.M)
    # MyST targets: (label)= before a heading -> attr_list on that heading.
    lines = text.splitlines()
    out: list[str] = []
    i = 0
    while i < len(lines):
        line = lines[i]
        m = re.match(r'^\(([A-Za-z0-9_.:-]+)\)=\s*$', line)
        if m:
            label = m.group(1)
            anchors.add(label)
            j = i + 1
            while j < len(lines) and not lines[j].strip():
                j += 1
            if j < len(lines) and lines[j].lstrip().startswith('#'):
                heading = lines[j].rstrip()
                out.extend(lines[i + 1:j])
                out.append('%s {#%s}' % (heading, label))
                i = j + 1
                continue
            out.append('<a id="%s"></a>' % label)
            i += 1
            continue
        out.append(line)
        i += 1
    text = '\n'.join(out)

    # MyST admonitions -> Python-Markdown admonition blocks.
    converted: list[str] = []
    inside = False
    body: list[str] = []
    kind = ''
    for line in text.splitlines():
        m = re.match(r'^:::+(?:\{(\w+)\}|(\w*))\s*$', line)
        if m and not inside:
            kind = m.group(1) or m.group(2) or 'note'
            inside = True
            body = []
            continue
        if inside and re.match(r'^:::\s*$', line):
            label = kind if kind in ADMONITIONS else 'note'
            head = '!!! %s "%s"' % (label, ADC_TITLE[label])
            converted.append(head)
            for row in body:
                converted.append(('    ' + row) if row.strip() else '')
            converted.append('')
            inside = False
            continue
        if inside:
            body.append(line)
        else:
            converted.append(line)
    if inside:  # unbalanced; keep the body verbatim
        converted.extend(body)
    text = '\n'.join(converted)

    # MyST roles -> plain Markdown. Explicit labels may live on another page.
    def ref_href(label: str) -> str:
        if label_pages and current_rel and label in label_pages:
            page = label_pages[label]
            if page != current_rel:
                base = posixpath.dirname(current_rel) or '.'
                return '%s#%s' % (posixpath.relpath(page, base), label)
        return '#' + label

    text = re.sub(r'\{ref\}`([^`<]*?)\s*<([^>]+)>`',
                  lambda m: '[%s](%s)' % (m.group(1).strip(), ref_href(m.group(2).strip())), text)
    text = re.sub(r'\{ref\}`([^`<>]+)`',
                  lambda m: '[%s](%s)' % (m.group(1), ref_href(m.group(1).strip())), text)

    # Links to rst indexes now point at generated Markdown indexes.
    text = re.sub(r'\]\(([^)]*?)\.rst([)#]*)', r'](\1.md\2', text)
    text = text.replace('](../assets/', '](assets/')
    return text


def section_index(rst_path: Path, out_path: Path, rel: str) -> None:
    rst = read(rst_path)
    title = rst_title(rst) or rst_path.parent.name
    entries = parse_toctree(rst)
    rows = []
    for label, target in entries:
        if target.endswith('/index') or target == 'index':
            continue
        page = (rst_path.parent / (target + '.md'))
        href = target + '.md'
        if not page.exists():
            continue
        rows.append('- [:octicons-arrow-right-24: %s](%s)' % (label, href))
    body = ['# %s' % title, '', read(rst_path.with_name('00_guide.md')).split('\n')[0] if (rst_path.parent / '00_guide.md').exists() else '', '']
    body = ['# %s' % title, '']
    if rows:
        body += ['<div class="grid cards" markdown>', ''] + rows + ['', '</div>', '']
    body += ['## 小结', '', '本页是把该组的页面集中到一处，方便按顺序进入。', '', '## 延伸阅读', '',
             '- [文档首页](../index.md)', '' ]
    out_path.write_text('\n'.join(body), encoding='utf-8')


def landing_page(chapters: list[tuple[str, str, str]]) -> str:
    cards = []
    for title, dirname, _target in chapters:
        blurb = CHAPTER_BLURBS.get(dirname, '')
        cards.append('- **%s**\n\n    %s\n\n    [:octicons-arrow-right-24: 进入](%s/index.md)' % (title, blurb, dirname))
    return '\n'.join([
        '---',
        'hide:',
        '  - navigation',
        '  - toc',
        '---',
        '',
        '# Autonomy 文档',
        '',
        '面向移动机器人的 C++ 整机栈：通信、定位、建图、规划、控制、感知、仿真与部署。',
        '核心不依赖 ROS，也可集成进 ROS；同一套代码在仿真、真机与量产板上运行。',
        '',
        '![系统分层：云服务 → 应用 → 软件核心 → 硬件](assets/autonomy_architecture.png)',
        '',
        '[快速安装](02_Installation/02_quickstart.md){ .md-button .md-button--primary }',
        '[运行验证](04_Running/07_verification.md){ .md-button }',
        '[消息字段参考](14_Commsgs/fields/index.md){ .md-button }',
        '',
        '## 二十章，按问题进入',
        '',
        '<div class="grid cards" markdown>',
        '',
    ] + ['\n\n'.join(cards)] + ['', '</div>', '',
        '## 三条阅读路线', '',
        '| 目标 | 路线 | 读完能做到 |', '|---|---|---|',
        '| 先把系统跑起来 | 快速安装 → 快速运行 → 运行验证 | 在本机或容器里跑通整套栈 |',
        '| 摸清数据走向 | 通信架构 → 通道 → 框架架构 | 说清一条传感器数据经过哪几层 |',
        '| 上板交付 | 嵌入式板端 → 多进程栈 → 批量部署 | 交叉编译、发布、现场定位故障 |',
        '',
        '## 约定', '',
        '- 每章第一页是导航页：本章解决什么、阅读顺序、常见误区、自检清单。',
        '- 每页结尾有「小结」与「延伸阅读」。',
        '- 专题页按「问题 → 数学原理 → 数据流与接口 → 参数 → 使用指南 → 失败模式」组织。',
        '',
    ])


def build_nav(chapter_order: list[tuple[str, str, str]], md_files: set[Path],
              single_files: list[tuple[str, str]] | None = None) -> list:
    nav = [{'首页': 'index.md'}]
    used = {'index.md'}
    children_by_dir: dict[str, list] = {}
    for label, rel in (single_files or []):
        if (SRC / rel).exists():
            nav.append({label: rel})
            used.add(rel)
    for index, (title, dirname, _) in enumerate(chapter_order, 1):
        chapter_dir = SRC / dirname
        idx = chapter_dir / 'index.rst'
        entries = parse_toctree(read(idx)) if idx.exists() else []
        children: list = [{'本章导读': '%s/index.md' % dirname}]
        used.add('%s/index.md' % dirname)
        for label, target in entries:
            if target.endswith('/index') or target == 'index':
                sub = target.rsplit('/', 1)[0] if '/' in target else ''
                if not sub:
                    continue
                sub_idx = chapter_dir / sub / 'index.rst'
                sub_children = [{'目录': '%s/%s/index.md' % (dirname, sub)}]
                used.add('%s/%s/index.md' % (dirname, sub))
                if sub_idx.exists():
                    sub_entries = parse_toctree(read(sub_idx))
                else:
                    sub_md = chapter_dir / sub / 'index.md'
                    if sub_md.exists():
                        sub_text = read(sub_md)
                        sub_entries = [
                            (myst_link_label(sub_text, s_target) or s_label
                             if s_label == s_target else s_label, s_target)
                            for s_label, s_target in parse_myst_toctree(sub_text)]
                    else:
                        sub_entries = []
                for s_label, s_target in sub_entries:
                    path = posixpath.normpath('%s/%s/%s.md' % (dirname, sub, s_target))
                    if (SRC / path).exists() and path not in used:
                        sub_children.append({s_label: path})
                        used.add(path)
                children.append({label: sub_children})
                continue
            path = posixpath.normpath('%s/%s.md' % (dirname, target))
            if (SRC / path).exists() and path not in used:
                children.append({label: path})
                used.add(path)
        nav.append({'%02d %s' % (index, title): children})
        children_by_dir[dirname] = children
    leftovers = []
    for path in sorted(md_files):
        rel = path.relative_to(SRC).as_posix()
        if rel in used:
            continue
        top = rel.split('/', 1)[0]
        if top in children_by_dir:
            children_by_dir[top].append({rel.rsplit('/', 1)[-1][:-3]: rel})
        else:
            leftovers.append({rel: rel})
    if leftovers:
        nav.append({'其他': leftovers})
    return nav


MKDOCS_YML = '''site_name: Autonomy 文档
site_description: 面向移动机器人的 C++ 整机栈文档
theme:
  name: material
  language: zh
  logo: assets/logo.svg
  favicon: assets/logo.svg
  features:
    - navigation.instant
    - navigation.tracking
    - navigation.indexes
    - navigation.prune
    - navigation.top
    - navigation.footer
    - toc.follow
    - search.suggest
    - search.highlight
    - content.code.copy
    - content.code.annotate
    - content.tabs.link
  palette:
    scheme: default
    primary: indigo
    accent: teal
  font:
    text: Noto Sans SC
    code: JetBrains Mono
  icon:
    repo: fontawesome/brands/github
    edit: material/pencil
    view: material/eye
repo_url: https://github.com/quandy2020/autonomy
repo_name: quandy2020/autonomy
edit_uri: ''
extra_css:
  - assets/brand.css
markdown_extensions:
  - admonition
  - attr_list
  - def_list
  - footnotes
  - md_in_html
  - tables
  - toc:
      permalink: true
      toc_depth: 3
  - pymdownx.emoji:
      emoji_index: !!python/name:material.extensions.emoji.twemoji
      emoji_generator: !!python/name:material.extensions.emoji.to_svg
  - pymdownx.details
  - pymdownx.highlight:
      anchor_linenums: true
  - pymdownx.inlinehilite
  - pymdownx.snippets
  - pymdownx.tabbed:
      alternate_style: true
  - pymdownx.superfences:
      custom_fences:
        - name: mermaid
          class: mermaid
          format: !!python/name:pymdownx.superfences.fence_div_format
plugins:
  - search:
      separator: '[\\s\\-.,]+'
  - glightbox:
      touchNavigation: true
      effect: zoom
      width: 96%
extra_javascript:
  - assets/mathjax.js
  - assets/mathjax/tex-mml-chtml.js
  - assets/mermaid/mermaid.min.js
  - assets/mermaid-loader.js
docs_dir: src
site_dir: site
nav:
'''


def write_assets(stage: Path) -> None:
    out = stage / 'assets'
    out.mkdir(parents=True, exist_ok=True)
    if ASSETS.exists():
        for item in ASSETS.iterdir():
            target = out / item.name
            if item.is_dir():
                shutil.copytree(item, target, dirs_exist_ok=True)
            else:
                shutil.copy2(item, target)
    (out / 'brand.css').write_text('''
:root {
  --md-primary-fg-color: #2b68e2;
  --md-primary-fg-color--light: #5c8bf0;
  --md-primary-fg-color--dark: #1d4fb8;
  --md-accent-fg-color: #108a80;
}
.md-typeset h1 { font-weight: 700; letter-spacing: -0.01em; }
.md-typeset h2 { font-weight: 650; margin-top: 2.2em; }
.md-typeset .grid.cards > ul > li {
  border-radius: 12px;
  border: 1px solid var(--md-default-fg-color--lightest);
}
.md-typeset .grid.cards > ul > li:hover {
  border-color: var(--md-primary-fg-color);
  box-shadow: 0 6px 24px rgba(43, 104, 226, 0.12);
}
.md-typeset { line-height: 1.8; }
.md-typeset p, .md-typeset ul, .md-typeset ol { margin-bottom: 1.15em; }
.md-typeset li { margin-bottom: 0.42em; }
.md-typeset table:not([class]) {
  font-size: 0.76rem;
  display: block;
  overflow-x: auto;
  border-radius: 8px;
}
.md-typeset table:not([class]) th,
.md-typeset table:not([class]) td { padding: 0.62em 0.95em; }
.md-typeset table:not([class]) tbody tr:nth-child(even) {
  background: #fafbfe;
}
.md-typeset table:not([class]) td:first-child { white-space: nowrap; }
.md-typeset img { border-radius: 8px; margin: 1.2em auto; }
.md-typeset .mermaid {
  background: #fafbfe;
  border: 1px solid #e6e9f2;
  border-radius: 10px;
  padding: 16px 12px;
  margin: 1.6em 0;
  text-align: center;
}
.md-typeset .mermaid svg { max-width: 100%; height: auto; }
.md-typeset mjx-container {
  display: inline-block;
  max-width: 100%;
  overflow-x: auto;
  overflow-y: hidden;
  vertical-align: middle;
}
.md-typeset mjx-container[display="true"] { display: block; }
.md-grid { max-width: 82rem; }
.md-typeset { max-width: 58rem; margin: 0 auto; }
.md-header { box-shadow: 0 1px 0 rgba(0, 0, 0, 0.06); }
''', encoding='utf-8')
    (out / 'logo.svg').write_text('''<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 32 32">
  <rect width="32" height="32" rx="8" fill="#2b68e2"/>
  <circle cx="16" cy="16" r="6.4" fill="none" stroke="white" stroke-width="2"/>
  <circle cx="16" cy="16" r="2.2" fill="white"/>
  <path d="M16 4.4v4M16 23.6v4M4.4 16h4M23.6 16h4" stroke="white" stroke-width="2" stroke-linecap="round"/>
</svg>
''', encoding='utf-8')
    (out / 'mathjax.js').write_text('''window.MathJax = {
  tex: { inlineMath: [["$", "$"], ["\\\\(", "\\\\)"]], displayMath: [["$$", "$$"], ["\\[", "\\]"]] },
  options: { skipHtmlTags: ["script", "noscript", "style", "textarea", "pre", "code"], ignoreHtmlClass: "mermaid" }
};
''', encoding='utf-8')
    (out / 'mermaid-loader.js').write_text('''(function () {
  function render() {
    if (!window.mermaid) return;
    var nodes = Array.from(document.querySelectorAll(".mermaid:not([data-processed])"));
    window.mermaid.initialize({ startOnLoad: false, theme: "neutral", securityLevel: "loose" });
    Promise.resolve(window.mermaid.run({ nodes: nodes })).catch(function (error) {
      var detail = (error && (error.str || error.message)) || String(error);
      console.error("mermaid render failed:", detail);
      nodes.forEach(function (node) { node.setAttribute("data-error", String(detail).slice(0, 300)); });
    });
  }
  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", render);
  } else {
    setTimeout(render, 0);
  }
  if (window.document$ && typeof window.document$.subscribe === "function") {
    window.document$.subscribe(render);
  }
})();
''', encoding='utf-8')


def stage_site(stage: Path) -> list:
    if stage.exists():
        shutil.rmtree(stage)
    stage.mkdir(parents=True)
    md_files: set[Path] = set()
    anchors: set[str] = set()
    label_pages = collect_label_pages(SRC)
    for path in sorted(SRC.rglob('*')):
        if not path.is_file() or path.suffix in ('.md', '.rst'):
            continue
        target = stage / path.relative_to(SRC)
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(path, target)
    for path in sorted(SRC.rglob('*.md')):
        rel = path.relative_to(SRC)
        target = stage / rel
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(convert(read(path), anchors, label_pages, rel.as_posix()), encoding='utf-8')
        md_files.add(path)

    # Section indexes: an rst toctree becomes a Material card grid page.
    for path in sorted(SRC.rglob('index.rst')):
        rel_dir = path.parent.relative_to(SRC)
        if rel_dir == Path('.'):
            continue
        out = stage / rel_dir / 'index.md'
        section_index(path, out, rel_dir.as_posix())

    root_rst = read(SRC / 'index.rst')
    chapter_entries = []
    single_files = []
    for label, target in parse_toctree(root_rst):
        if target.endswith('/index'):
            chapter_entries.append((label, target.rsplit('/', 1)[0], target))
        else:
            single_files.append((label, target + '.md'))
    (stage / 'index.md').write_text(landing_page(chapter_entries), encoding='utf-8')
    write_assets(stage)

    for required in ('assets/mathjax/tex-mml-chtml.js', 'assets/mermaid/mermaid.min.js'):
        if not (stage / required).exists():
            raise SystemExit('missing offline asset: %s (see docs/assets/)' % required)
    nav = build_nav(chapter_entries, md_files, single_files)
    import yaml
    body = yaml.safe_dump(nav, allow_unicode=True, sort_keys=False, width=2000)
    cfg_text = MKDOCS_YML
    try:
        import mkdocs_glightbox  # noqa: F401
    except ImportError:
        cfg_text = re.sub(r'  - glightbox:\n(      .*\n)+', '', cfg_text)
    (stage.parent / 'mkdocs.yml').write_text(cfg_text + body, encoding='utf-8')
    return nav


def run(stage: Path, check: bool) -> int:
    cfg = stage.parent / 'mkdocs.yml'
    args = [sys.executable, '-m', 'mkdocs', 'build', '-f', str(cfg), '--strict']
    proc = subprocess.run(args, capture_output=True, text=True)
    tail = (proc.stdout + proc.stderr).strip().splitlines()
    for line in tail[-12:]:
        print(line)
    return proc.returncode


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--stage', default=os.path.join(tempfile.gettempdir(), 'mkdocs_autonomy'))
    ap.add_argument('--check', action='store_true', help='fail on any MkDocs warning')
    ap.add_argument('--keep', action='store_true')
    args = ap.parse_args()
    stage = Path(args.stage) / 'src'
    nav = stage_site(stage)
    pages = sum(1 for _ in stage.rglob('*.md'))
    print('staged %d pages, %d nav roots' % (pages, len(nav)))
    rc = run(stage, args.check)
    print('mkdocs build --strict: %s' % ('ok' if rc == 0 else 'FAILED'))
    return rc


if __name__ == '__main__':
    sys.exit(main())
