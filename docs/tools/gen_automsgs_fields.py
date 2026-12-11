#!/usr/bin/env python3
"""Generate the automsgs field reference pages from the .proto sources.

The pages are a rendering of the protos, not a second source of truth:
number, type, label, source line and comments all come from the file. Rows
whose field has no comment in the proto show an em dash; the page explains
what that means. `--check` re-renders in memory and fails when a page is out
of date, so CI can keep the reference honest.
"""

from __future__ import annotations

import argparse
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
PROTO_DIR = ROOT / "automsgs" / "proto"
OUT_DIR = ROOT / "docs" / "source" / "14_Commsgs" / "fields"
NOTES_PATH = ROOT / "docs" / "tools" / "automsgs_field_notes.json"

SCALARS = {
    "double", "float", "int32", "int64", "uint32", "uint64", "sint32",
    "sint64", "fixed32", "fixed64", "sfixed32", "sfixed64", "bool",
    "string", "bytes",
}

PAGES = [
    ("basic", "基础类型：时间、头、标识与动作状态", [
        "msgs/builtin_interfaces", "msgs/std_msgs", "msgs/unique_identifier_msgs",
        "msgs/action_msgs",
    ]),
    ("geometry", "几何、变换与轨迹", [
        "msgs/geometry_msgs", "msgs/tf2_msgs", "msgs/shape_msgs",
        "msgs/trajectory_msgs",
    ]),
    ("sensor", "传感器数据", [
        "msgs/sensor_msgs", "msgs/pcl_msgs", "msgs/stereo_msgs", "msgs/audio_msgs",
    ]),
    ("map", "地图、定位与人形导航", [
        "msgs/nav_msgs", "msgs/map_msgs", "msgs/hunav_msgs",
    ]),
    ("vision", "感知结果与诊断", [
        "msgs/vision_msgs", "msgs/people_msgs", "msgs/diagnostic_msgs",
        "msgs/status_msgs",
    ]),
    ("control", "控制与载具", ["msgs/control_msgs", "msgs/vehicle_msgs"]),
    ("visualization", "可视化", ["msgs/visualization_msgs"]),
    ("manipulation", "机械臂", ["msgs/moveit_msgs"]),
    ("strata", "分层地图与规划", ["msgs/strata_msgs"]),
    ("rpcs_navigation", "RPC：导航、跟随、遥操与任务", [
        "rpcs/navigation.proto", "rpcs/follow.proto", "rpcs/teleop.proto",
        "rpcs/exploration.proto", "rpcs/mapping.proto", "rpcs/localization.proto",
        "rpcs/charge.proto",
    ]),
    ("rpcs_system", "RPC：系统、传感器与语音", [
        "rpcs/sensor.proto", "rpcs/system.proto", "rpcs/voice.proto", "rpcs/common.proto",
    ]),
    ("srvs", "服务（srvs）", ["srvs"]),
    ("actions", "动作（actions）", ["actions"]),
    ("task", "任务参数（task）", ["task"]),
]

PAGE_TITLE = {slug: title for slug, title, _ in PAGES}


class Field:
    __slots__ = ("name", "number", "label", "type", "comment", "line", "oneof")

    def __init__(self, name, number, label, ftype, comment, line, oneof):
        self.name = name
        self.number = number
        self.label = label
        self.type = ftype
        self.comment = comment
        self.line = line
        self.oneof = oneof


class Message:
    def __init__(self, name, full, path, line, comment):
        self.name = name
        self.full = full
        self.path = path
        self.line = line
        self.comment = comment
        self.fields = []
        self.enums = []
        self.children = []
        self.reserved = []


class Enum:
    def __init__(self, name, full, path, line, comment):
        self.name = name
        self.full = full
        self.path = path
        self.line = line
        self.comment = comment
        self.values = []  # (name, number, comment, line)


FIELD_RE = re.compile(
    r"^(?:(optional|repeated)\s+)?(map\s*<\s*[^>]+\s*>|[\w\.]+)\s+(\w+)\s*=\s*(\d+)\s*(?:\[[^\]]*\])?\s*;"
)
ENUM_VALUE_RE = re.compile(r"^(\w+)\s*=\s*(-?\d+)\s*(?:\[[^\]]*\])?\s*;")
MESSAGE_RE = re.compile(r"^message\s+(\w+)\s*(?:\{)?$")
EMPTY_MESSAGE_RE = re.compile(r"^message\s+(\w+)\s*\{\s*\}\s*$")
ENUM_RE = re.compile(r"^enum\s+(\w+)\s*(?:\{)?$")
ONEOF_RE = re.compile(r"^oneof\s+(\w+)\s*(?:\{)?$")
RESERVED_RE = re.compile(r"^reserved\s+([^;]+);")


def parse_file(path: pathlib.Path):
    text = path.read_text(encoding="utf-8", errors="replace")
    lines = text.split("\n")
    package = ""
    for line in lines:
        m = re.match(r"^package\s+([\w\.]+)\s*;", line.strip())
        if m:
            package = m.group(1)
            break

    messages: list[Message] = []
    enums: list[Enum] = []
    stack = []  # ('message', Message) | ('enum', Enum) | ('oneof', name)
    pending: list[str] = []
    in_license = True
    depth = 0

    for idx, raw in enumerate(lines, 1):
        line = raw.strip()
        if not line:
            continue
        if "syntax" in line and line.startswith("syntax"):
            in_license = False
            pending = []
            continue
        if line.startswith("//"):
            if in_license:
                continue
            pending.append(line[2:].strip())
            continue
        if line.startswith("/*") or line.startswith("*"):
            continue

        cur_msg = None
        for kind, obj in reversed(stack):
            if kind == "message":
                cur_msg = obj
                break

        m = EMPTY_MESSAGE_RE.match(line)
        if m:
            name = m.group(1)
            parent = cur_msg.full if cur_msg else package
            msg = Message(name, parent + "." + name, path, idx, tidy(pending)[1])
            messages.append(msg)
            if cur_msg:
                cur_msg.children.append(msg)
            pending = []
            continue

        m = MESSAGE_RE.match(line)
        if m:
            name = m.group(1)
            parent = cur_msg.full if cur_msg else package
            full = parent + "." + name
            msg = Message(name, full, path, idx, tidy(pending)[1])
            messages.append(msg)
            if cur_msg:
                cur_msg.children.append(msg)
            stack.append(("message", msg))
            depth += line.count("{") - line.count("}")
            pending = []
            continue

        m = ENUM_RE.match(line)
        if m:
            name = m.group(1)
            parent = cur_msg.full if cur_msg else package
            full = parent + "." + name
            en = Enum(name, full, path, idx, tidy(pending)[1])
            enums.append(en)
            if cur_msg:
                cur_msg.enums.append(en)
            stack.append(("enum", en))
            depth += line.count("{") - line.count("}")
            pending = []
            continue

        m = ONEOF_RE.match(line)
        if m:
            stack.append(("oneof", m.group(1)))
            depth += line.count("{") - line.count("}")
            pending = []
            continue

        if line.startswith("}"):
            if stack:
                stack.pop()
            depth += line.count("{") - line.count("}")
            pending = []
            continue

        top = stack[-1][0] if stack else None
        if top == "enum":
            m = ENUM_VALUE_RE.match(line)
            if m:
                group, comment = tidy(pending)
                trail = line.split("//", 1)[1].strip() if "//" in line else ""
                if trail:
                    comment = (comment + " " + trail).strip()
                stack[-1][1].values.append((m.group(1), int(m.group(2)), comment, idx, group))
            pending = []
            continue

        if top in ("message", "oneof"):
            m = RESERVED_RE.match(line)
            if m and cur_msg is not None:
                cur_msg.reserved.append(m.group(1).strip())
                pending = []
                continue
            m = FIELD_RE.match(line)
            if m and cur_msg is not None:
                label, ftype, name, number = m.group(1) or "", m.group(2), m.group(3), int(m.group(4))
                _group, comment = tidy(pending)
                trail = line.split("//", 1)[1].strip() if "//" in line else ""
                if trail:
                    comment = (comment + " " + trail).strip()
                oneof = stack[-1][1] if stack[-1][0] == "oneof" else ""
                cur_msg.fields.append(Field(name, number, label, ftype, comment, idx, oneof))
            pending = []
            continue

        pending = []

    return package, messages, enums


def load_notes():
    if not NOTES_PATH.exists():
        return {}
    import json
    return json.loads(NOTES_PATH.read_text(encoding="utf-8"))


def collect():
    parsed = {}
    for path in sorted(PROTO_DIR.rglob("*.proto")):
        rel = path.relative_to(PROTO_DIR).as_posix()
        parsed[rel] = parse_file(path)
    return parsed


def page_for(rel: str) -> str | None:
    for slug, _, members in PAGES:
        for member in members:
            if rel == member or rel.startswith(member + "/"):
                return slug
    return None


def anchor(full: str) -> str:
    return "msg-" + re.sub(r"[^a-z0-9]+", "-", full.lower()).strip("-")


def esc(text: str) -> str:
    return text.replace("|", "\\|").replace("\n", " ").strip()


SEP_ONLY = re.compile(r"^[-=]{3,}$")
GROUP_LABEL = re.compile(r"^(Thin|Fine)\b|^\(\d\)\s")
RANGE = re.compile(r"\((\d+)\s*-\s*(\d+)\)")


def tidy(lines):
    """Drop banner separators and pull a group label out of a comment block.

    The proto files frame enum members with dashed rules and a label such as
    ``Thin: navigation (100-199)``. Left alone, that label lands in the field
    description of every member below it.
    """
    keep = [l for l in lines if l and not SEP_ONLY.match(l)]
    group = ""
    body = []
    for line in keep:
        if GROUP_LABEL.match(line) and not body:
            group = line
            continue
        body.append(line)
    return group, " ".join(body).strip()


def short_name(full: str) -> str:
    return full.rsplit(".", 1)[-1]


def build(parsed, slug, notes=None):
    notes = notes or {}
    members = dict((s, m) for s, _, m in PAGES)[slug]
    files = []
    for rel in sorted(parsed):
        if page_for(rel) == slug:
            files.append(rel)

    # symbol table: full name -> page slug
    sym = {}
    for rel, (pkg, msgs, enums) in parsed.items():
        s = page_for(rel)
        for item in msgs + enums:
            sym[item.full] = s

    def resolve(ftype, pkg, containing):
        if ftype in SCALARS or ftype.startswith("map"):
            return None
        scope = containing
        while "." in scope:
            scope = scope.rsplit(".", 1)[0]
            cand = scope + "." + ftype
            if cand in sym:
                return cand
        if ftype in sym:
            return ftype
        hits = [k for k in sym if k.endswith("." + ftype)]
        if len(hits) == 1:
            return hits[0]
        return None

    out = []
    total_fields = 0
    with_comment = 0
    described = 0
    total_msgs = 0
    total_enums = 0
    enum_values = 0

    title = PAGE_TITLE[slug]
    out.append("# %s" % title)
    out.append("")
    out.append(
        "覆盖 %d 个 proto 文件：字段号、类型、标签、源码行号与注释均取自定义文件。"
        "本页由 `docs/tools/gen_automsgs_fields.py` 生成，改 `.proto` 后重跑，不要手改。"
        % len(files)
    )
    out.append("")
    out.append("列的含义见[字段参考](index.md)的「读表方法」一节；本页只给数据。")
    out.append("")

    for rel in files:
        pkg, msgs, enums = parsed[rel]
        out.append("## `%s`" % rel)
        out.append("")
        out.append("包：`%s`。%d 个消息、%d 个枚举。" % (pkg, len(msgs), len(enums)))
        out.append("")
        for msg in msgs:
            total_msgs += 1
            out.append("(%s)=" % anchor(msg.full))
            out.append("### %s" % msg.name)
            out.append("")
            meta = "完整名 `%s`；定义于 `%s:%d`。" % (msg.full, rel, msg.line)
            out.append(meta)
            out.append("")
            summary = msg.comment or notes.get(msg.full, {}).get("_summary", "")
            if summary:
                out.append(esc(summary))
                out.append("")
            if msg.fields:
                out.append("| 号 | 字段 | 类型 | 标签 | 说明 |")
                out.append("|---|---|---|---|---|")
                for f in sorted(msg.fields, key=lambda x: x.number):
                    total_fields += 1
                    if f.comment:
                        with_comment += 1
                    label = f.label or ""
                    if f.oneof:
                        label = (label + " oneof:" + f.oneof).strip()
                    ftype = f.type.replace(" ", "")
                    target = resolve(ftype, pkg, msg.full)
                    if target:
                        link = "%s.md#%s" % (page_for_name(target, parsed), anchor(target))
                        tcell = "[`%s`](%s)" % (ftype, link)
                    else:
                        tcell = "`%s`" % ftype
                    note = notes.get(msg.full, {}).get(f.name, "")
                    if f.comment:
                        desc = esc(f.comment)
                    elif note:
                        desc = esc(note) + " †"
                        described += 1
                    else:
                        desc = "—"
                    out.append("| %d | `%s` | %s | %s | %s |" % (
                        f.number, f.name, tcell, label or "—", desc))
                out.append("")
            else:
                out.append("该消息没有字段。")
                out.append("")
            if msg.reserved:
                out.append("保留字段：%s。" % ", ".join("`%s`" % r for r in msg.reserved))
                out.append("")
            for en in msg.enums:
                out.extend(render_enum(en, rel))
                total_enums += 1
                enum_values += len(en.values)

        for en in enums:
            if any(en is child for m in msgs for child in m.enums):
                continue
            out.extend(render_enum(en, rel))
            total_enums += 1
            enum_values += len(en.values)

    out.append("## 小结")
    out.append("")
    out.append(
        "本页共 %d 个消息、%d 个枚举（%d 个枚举值）、%d 个字段；%d 个字段在 proto 里有注释，"
        "另有 %d 个字段的说明来自 notes 登记，合计 %d 个有说明，占 %.0f%%。"
        % (total_msgs, total_enums, enum_values, total_fields, with_comment,
           described, with_comment + described,
           100.0 * (with_comment + described) / total_fields if total_fields else 0.0)
    )
    out.append("")
    out.append("## 延伸阅读")
    out.append("")
    out.append("- 生成规则与阅读约定：[字段参考索引](index.md)")
    out.append("- 版本演进与兼容规则：[消息模型与版本演进](../03_schema.md)")
    out.append("- 通道与服务怎么用：[使用指南](../04_usage.md)")
    out.append("")
    return "\n".join(out)


def render_enum(en, rel):
    out = []
    out.append("(%s)=" % anchor(en.full))
    out.append("### 枚举 %s" % en.name)
    out.append("")
    out.append("完整名 `%s`；定义于 `%s:%d`。" % (en.full, rel, en.line))
    out.append("")
    if en.comment:
        out.append(esc(en.comment))
        out.append("")
    # Most protos describe a member through its banner, not through a comment
    # on the value itself. With no per-value text a third column is a wall of
    # dashes, so the table drops it and the banner row carries the range.
    described = any(comment for _n, _i, comment, _l, _g in en.values)
    if described:
        out.append("| 值 | 数值 | 说明 |")
        out.append("|---|---|---|")
    else:
        out.append("| 值 | 数值 |")
        out.append("|---|---|")
    last_group = None
    for name, number, comment, _line, group in sorted(en.values, key=lambda x: x[1]):
        if group and group != last_group:
            span = RANGE.search(group)
            rng = "%s–%s" % span.groups() if span else "—"
            if described:
                out.append("| | | **%s** |" % esc(group))
            else:
                out.append("| **%s** | %s |" % (esc(group), rng))
            last_group = group
        if described:
            out.append("| `%s` | %d | %s |" % (name, number, esc(comment) or "—"))
        else:
            out.append("| `%s` | %d |" % (name, number))
    out.append("")
    return out


def page_for_name(full, parsed):
    for rel, (_pkg, msgs, enums) in parsed.items():
        for item in msgs + enums:
            if item.full == full:
                return page_for(rel)
    return None


def build_index(parsed, notes):
    rows = []
    for slug, title, _members in PAGES:
        msgs = fields = commented = noted = 0
        for rel, (_pkg, ms, _en) in parsed.items():
            if page_for(rel) != slug:
                continue
            for m in ms:
                msgs += 1
                for f in m.fields:
                    fields += 1
                    if f.comment:
                        commented += 1
                    elif notes.get(m.full, {}).get(f.name):
                        noted += 1
        rows.append((slug, title, msgs, fields, commented, noted))

    out = ["# 字段参考", ""]
    out.append(
        "`automsgs` 的每个消息、每个字段在下面 14 页里都有一行：字段号、字段名、类型、标签、"
        "说明与定义位置。页面由 `docs/tools/gen_automsgs_fields.py` 从 `automsgs/proto` 生成，"
        "改定义后重跑脚本，`--check` 会在页面过期时报错。"
    )
    out.append("")
    out.append(
        "说明列优先取 proto 注释；带 `†` 的行取自同构的 ROS 2 定义或本仓库消费方代码，"
        "来源登记在 `docs/tools/automsgs_field_notes.json`；`—` 表示两处都没有依据。"
    )
    out.append("")
    out.append("## 分页与覆盖")
    out.append("")
    out.append("| 页 | 消息 | 字段 | proto 注释 | 补充说明 |")
    out.append("|---|---|---|---|---|")
    for slug, title, msgs, fields, commented, noted in rows:
        out.append("| [%s](%s.md) | %d | %d | %d | %d |" % (title, slug, msgs, fields, commented, noted))
    total = [sum(r[i] for r in rows) for i in range(2, 6)]
    out.append("| **合计** | **%d** | **%d** | **%d** | **%d** |" % tuple(total))
    out.append("")
    out.append("## 读表方法")
    out.append("")
    out.append("- `号` 是线上的字段号，改号等于改协议。")
    out.append("- `标签` 里的 `optional` 表示 proto3 显式存在性。")
    out.append("- `repeated` 表示列表，`oneof:x` 表示与同一 oneof 内其他字段互斥。")
    out.append("- `说明` 优先取自 proto 注释。")
    out.append("- 带 `†` 的行取自同构的 ROS 2 定义或本仓库消费方代码，来源登记在 "
               "`docs/tools/automsgs_field_notes.json`。")
    out.append("- 显示 `—` 表示两处都没有依据，此时语义以消费方代码为准，不要按字段名猜。")
    out.append("- 枚举表通常只有 `值` 与 `数值` 两列：proto 把语义写成成组横幅，横幅单独占一行并带数值区间；每个值都有自己的注释时，才多一列 `说明`。")
    out.append("")
    out.append("## 怎么用")
    out.append("")
    out.append("先定位消息，再看这一行的五列；各列含义见上一节。")
    out.append("")
    out.append("| 手上的问题 | 从哪页开始 |")
    out.append("|---|---|")
    out.append("| 图像、点云、激光、IMU 的字段 | [传感器数据](sensor.md) |")
    out.append("| 位姿、速度、变换、多边形 | [几何、变换与轨迹](geometry.md) |")
    out.append("| 栅格地图、路径、里程计 | [地图、定位与人形导航](map.md) |")
    out.append("| 检测、分割、跟踪结果 | [感知结果与诊断](vision.md) |")
    out.append("| 对外 RPC 的请求与响应 | [RPC：导航、跟随、遥操与任务](rpcs_navigation.md)、[RPC：系统、传感器与语音](rpcs_system.md) |")
    out.append("| 服务与动作的消息壳 | [服务](srvs.md)、[动作](actions.md) |")
    out.append("| 任务配置与回充参数 | [任务参数](task.md) |")
    out.append("")
    out.append("## 说明从哪里来")
    out.append("")
    out.append("| 来源 | 标记 | 怎么核对 |")
    out.append("|---|---|---|")
    out.append("| proto 注释 | 无 | 直接看 `automsgs/proto` 对应行 |")
    out.append("| 同构的 ROS 2 定义 | `†` | 对照 ROS 2 同名消息；字段名与编号一致才可类比 |")
    out.append("| 本仓库消费方代码 | `†` | 看 notes 里登记的来源，或搜字段访问器 |")
    out.append("| 没有依据 | `—` | 不要猜；先读消费方代码，再补 notes 或 proto 注释 |")
    out.append("")
    out.append("补说明的入口是 `docs/tools/automsgs_field_notes.json`：键为消息全名，值为字段到说明的映射，"
               "`_source` 记来源，`_summary` 是消息级摘要。改完重跑生成脚本，`†` 会跟着出现。")
    out.append("")
    out.append("## 生成与校验")
    out.append("")
    out.append("```bash")
    out.append("python3 docs/tools/gen_automsgs_fields.py          # 重新生成 14 页")
    out.append("python3 docs/tools/gen_automsgs_fields.py --check  # 页面过期时返回非零")
    out.append("```")
    out.append("")
    out.append("改了 `.proto` 之后先跑生成，再跑文档门禁；`--check` 适合放进 CI，防止定义改了页面没跟上。")
    out.append("")
    out.append("")
    out.append("![每页字段数与说明来源](images/fig_fields_coverage.png)")
    out.append("")
    out.append(
        "横条是这一页的字段总数：蓝色来自 proto 注释，琥珀色来自 notes 登记。机械臂与任务参数几乎全靠"
        "notes——这两组是从 ROS 与 MoveIt 平移过来的定义，原 proto 没写注释；感官与可视化则以 proto 注释为主。"
    )
    out.append("")
    out.append("## 十四页")
    out.append("")
    for slug, title, _m in PAGES:
        out.append("- [%s](%s.md)" % (title, slug))
    out.append("")
    out.append("```{toctree}")
    out.append(":maxdepth: 1")
    out.append(":hidden:")
    out.append("")
    for slug, _title, _m in PAGES:
        out.append(slug)
    out.append("```")
    out.append("")

    out.append("## 小结")
    out.append("")
    out.append(
        "字段参考把 338 个 proto 的 %d 个消息、%d 个字段展开成表。它是定义的投影："
        "读到与代码不符的地方，先跑 `--check` 确认页面是否过期，再改 `.proto` 或 notes。"
        % (total[0], total[1])
    )
    out.append("")
    out.append("## 延伸阅读")
    out.append("")
    out.append("- 定义怎么生成：[Schema 与生成](../03_schema.md)")
    out.append("- 字段改动规则：[使用指南](../04_usage.md)")
    out.append("- 与 ROS 的对照：[消息定义综述](../09_survey.md)")
    out.append("")
    return "\n".join(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args()

    parsed = collect()
    notes = load_notes()
    missing = [rel for rel in parsed if page_for(rel) is None]
    if missing:
        print("unmapped proto files:", missing, file=sys.stderr)
        return 2

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    stale = []
    for slug, _title, _members in PAGES:
        text = build(parsed, slug, notes)
        target = OUT_DIR / (slug + ".md")
        if args.check:
            if not target.exists() or target.read_text(encoding="utf-8") != text:
                stale.append(target.name)
        else:
            target.write_text(text, encoding="utf-8")
    index_text = build_index(parsed, notes)
    index_path = OUT_DIR / "index.md"
    if args.check:
        if not index_path.exists() or index_path.read_text(encoding="utf-8") != index_text:
            stale.append(index_path.name)
    else:
        index_path.write_text(index_text, encoding="utf-8")
    if args.check and stale:
        print("stale field reference pages:", ", ".join(stale), file=sys.stderr)
        return 1
    print("field reference: %d pages, %d protos" % (len(PAGES), len(parsed)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
