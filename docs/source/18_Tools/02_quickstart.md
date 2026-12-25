# 快速开始

目标：用五条命令覆盖「构建、验证、观察、录制、回放」，形成日常最小工作流。

## 前置条件

| 条件 | 为什么需要 |
|---|---|
| 源码树已用 CMake 构建过至少一次 | 第一条命令就是构建，没构建过也无从验证 |
| `build/release/bin` 在 `PATH` 里，或直接调 `./autonomy.sh` | 五条命令里后四条都依赖这个目录 |
| 有可写的临时目录 | 录制默认写 `/tmp/run.record` |

![五条命令与各自的验收判据，按顺序执行](images/fig_tools_quickstart.png)

## 五条命令

```bash
./autonomy.sh build --cmake -m planning,control
./autonomy.sh status
autolink channel list | head
autolink recorder record -o /tmp/run.record -a
autolink recorder play -f /tmp/run.record
```

五条分别解决：构建、环境检查、观察、录制、回放。

## 构建

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `-m, --module` | 逗号分隔的域名，空 | 指定要构建的域 | 写错域名时该域被跳过，构建「成功」但没有产物 |
| `--cmake` | flag | 走 autocmake + `AUTONOMY_BUILD_*`，而不是 Bazel | 不加时走 Bazel，产物路径与文档里的 `build/<preset>/bin` 不同 |
| `-j, --jobs` | int，取 `JOBS` 默认 | 并行度 | 过高在内存小的机器上会 OOM |

域列表会自动补齐依赖，不需要手工列出上游域。

## 状态检查

状态命令输出工作区与工具链摘要，用于确认「当前用的是哪套环境」。

| 项 | 判据 |
|---|---|
| 工作区 | 路径正确 |
| 工具链 | 版本符合要求 |
| 前缀 | 指向预期目录 |

三项与预期不符时，先修环境再构建。

## 录制与回放

| 步骤 | 命令 | 说明 |
|---|---|---|
| 录制 | `recorder record` | 按通道记录 |
| 查看 | `recorder info` | 通道与时长 |
| 回放 | `recorder play` | 按速率重放 |

回放的价值是「把一次故障变成可重复的输入」。没有录制，问题只能靠描述复现。

## 典型工作流

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["改代码"] --> B["构建"]
  B --> C["起栈"]
  C --> D["录制"]
  D --> E["分析"]
  E --> F["回放验证"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,B,C process
  class D,E,F data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

第五步常被跳过：改完之后用同一段录制回放，能确认修复是否真的生效。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 构建报缺域 | 域列表未含依赖 | 让工具补全 |
| 状态异常 | 环境变量残留 | 新开终端重设 |
| 录制为空 | 未指定通道 | 检查参数 |
| 回放无输出 | 文件损坏或版本不符 | 重新录制 |

## 小结

日常五条命令覆盖构建到回放的闭环。录制与回放是其中最容易被忽略、收益最高的一环。

## 延伸阅读

- 脚本：[开发脚本](03_dev_scripts.md)
- 命令行：[autolink 工具](06_autolink_tools.md)
- 数据：[数据集发布](08_datasets.md)
