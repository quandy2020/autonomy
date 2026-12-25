# 批量部署与运维

默认行为：在 `ansible/` 目录执行 `./deploy.sh <模式> <环境> -l <主机或组>`。省略模式即 `full`，
省略环境时发布类默认 `robots`、其余默认本机。制品发布、配置推送与服务重启共用目标机上的同一把锁。

本页范围：入口与 12 种模式、目录分工、滚动发布的锁与回滚、验证命令。交叉编译参数与板端环境见
[嵌入式板端](09_embedded_board.md)，镜像构建见 [Docker 安装](05_docker.md)。

## 一个入口，十二种模式

![12 种模式按阶段归位；底部一行是逐台推进与回滚的三条约束](images/fig_ansible_modes.png)

| 模式 | 做什么 | 是否改动目标机 |
|---|---|---|
| `style` | 用 clang-format 检查第一方 C/C++ | 否 |
| `check` | 查系统、架构、根分区空间 | 否 |
| `plan` | 只读预检，加 `-R` 核对构建 ABI 或交叉 Profile | 否 |
| `build` | 在目标机上编译并安装 | 是 |
| `full` | 按 inventory 选源码构建或制品部署，再配服务（默认） | 是 |
| `release` | 用已有构建容器编译、打包、部署 | 是 |
| `cross-build` | 控制机交叉编译并打包 | 否（只出制品） |
| `cross-release` | 预检、交叉编译一次，再发布给同 Profile 的目标 | 是 |
| `deploy` | 分发已有归档并激活 | 是 |
| `push` | 只同步配置，有变更才重启 | 是 |
| `restart` | 重启已安装的 systemd 服务 | 是 |
| `verify` | 只读核对版本、服务与健康探针 | 否 |

只读的三个（`style`、`check`、`plan`）可以放心跑在量产机上；`verify` 虽然只读，但会真的发起健康
检查请求，探针配置错时会报失败而不改状态。

## 目录分工

| 目录 | 内容 | 数量 |
|---|---|---|
| `inventory/` | `robots`、`staging`、`production`、`sim`、`demo` 五套环境 | 5 组 |
| `vars/` | 原生构建、交叉构建、版本锁定 | — |
| `playbooks/` | `site`、`application`、`production`、`sim`、`staging`、`version_lock` 等 | 6 个 |
| `roles/` | 预检、构建、制品、配置、服务、运行引导等 | 10 个 |
| `scripts/` | 控制机初始化、制品校验、差分分发、审计、Vault | — |
| `tests/` `molecule/` | 语法、lint 与隔离回归场景 | — |

`roles/` 以 `openbot.autonomy_ops` Collection 的形式被引用，playbook 只做编排，具体步骤在角色里；
`playbooks/includes/` 放多个 playbook 共用的片段，不单独执行。

## 一次发布经过什么

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["plan / check"] --> B["build 或 cross-build"]
  B --> C["制品：含 SHA-256"]
  C --> D["deploy 分发：可差分"]
  D --> E["激活版本"]
  E --> F["配置快照"]
  F --> G["重启服务"]
  G --> H["verify"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,C,D,E,G,H process
  class F data
  class B external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

每一步都能单独执行：`plan` 验证目标、`cross-build` 只出制品、`deploy` 只发归档、`verify` 只核对。
把整条链拆开跑，是排查「发布失败」的第一步——先确认制品本身好，再确认分发与激活。

## 滚动发布、锁与回滚

发布按主机逐台激活（默认一批一台）。制品发布、正式配置推送与服务重启共用目标机的
`.deployment-lock`，锁目录里的 `owner.json` 记录操作类型与 UTC 开始时间。

| 机制 | 位置 | 行为 |
|---|---|---|
| 主机锁 | `.deployment-lock/` | 同一台机同时只允许一个变更操作 |
| 配置快照 | 配置目录同级的 `.autonomy-config-*` | 推送前保存，无变更则删除 |
| 失败留存 | 快照下的 `failed-config/` | 保留导致健康检查失败的配置 |
| 版本链接 | `/opt/autonomy` 与 `/opt/autonomy.previous` | 激活时切换，旧版保留供回滚 |

健康检查失败会停止后续批次。若该机有上一版健康记录，且服务集合与 systemd 单元内容能保持一致，
控制机会恢复旧制品链接与配置快照并复检；条件不足时停在那里等人工处理，不会盲目继续。

只手工切 `/opt/autonomy.previous` **不够**：它不会恢复 `/etc/autonomy`。人工恢复的顺序是先用
`roles/artifact/files/restore_config.py <配置目录> <快照路径>` 还原配置，再 `restart`、`verify`。

## 增量与模块发布

| 场景 | 参数 | 前提 |
|---|---|---|
| 复用构建目录 | `build --incremental` | 原生构建默认就复用 |
| 差分传输 | `deploy --incremental` | 目标上摘要一致的文件跳过，无收益时自动发完整包 |
| 只编某个模块 | `build -m autonomy/control` | CMake 自动纳入依赖 |
| 模块增量发布 | `cross-release --module … --base-artifact …` | 活动版本与基线匹配，且配了健康探针 |

模块发布只替换运行文件并合入基线，保留现场配置与 systemd 单元；服务集合变化时不适用，必须走完整
部署——`push` 与 `restart` 都不修改服务集合。

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `-l PATTERN` | 字符串，无默认 | 选主机或组 | `cross-release` 实际发布时必填，漏填会拒绝发布 |
| `-K` | 开关，缺省关 | 提示输入 sudo 密码 | 无密码提权时任务中断 |
| `-R FILE` | 路径，按构建类型取默认 | 指定构建配置 | 默认原生 `vars/release.yml`、交叉 `vars/release-cross.yml` |
| `-I` | 开关，缺省关 | 增量构建或差分传输 | 基线不一致时仍回落完整包 |
| `-m NAME` | 字符串，可重复，缺省全量 | 选模块 | 与 `-B` 搭配不当会拒绝发布 |
| `-C` / `-D` | 开关，缺省关 | 检查模式与差异预览 | 仅对支持检查模式的任务生效 |

## 使用指南

```bash
cd ansible
./deploy.sh --list-hosts robots            # 先确认目标范围
./deploy.sh plan robots -l robot01 -R vars/release-cross.yml
./deploy.sh cross-release robots -l robot01 -K --incremental
./deploy.sh verify robots -l robot01       # 只读核对
```

`plan` 通过再发布，是这套流程最省时间的一条习惯：它会把架构、系统版本、磁盘与构建 ABI 一次对齐。
`verify` 的输出应包含安装版本、服务状态与已配置探针的结果；三项缺一，说明 inventory 里对应的
配置没写。

CI 侧另有 ansible-lint、语法检查与 Molecule 场景；生产晋级复用 staging 验收过的同一制品，按提交、
Profile 与 SHA-256 校验并保留审计记录。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 提示已有部署在进行 | 遗留 `.deployment-lock` | 看 `owner.json`，确认无任务后清理 |
| 健康检查失败后停住 | 后续批次被主动停止 | 查 `failed-config/`，修复后重发 |
| 回滚没有发生 | 缺上一版健康记录或服务集合变了 | 人工恢复，必要时完整部署 |
| 只切了版本链接仍异常 | `/etc/autonomy` 没恢复 | 跑 `restore_config.py` 再重启 |
| 模块发布被拒 | 活动版本与基线不匹配 | 换匹配的 `--base-artifact` |
| 差分没有变快 | 文件摘要差异大 | 属正常，工具会回落到完整包 |

## 当前边界

隔离回归已覆盖模块编译、差分分发、错误基线拒绝与探针失败恢复；真实 ARM 构建、板端 systemd 与
GitHub Actions 生产发布仍待验收。涉及这三项的操作按「待确认」处理，不要把隔离环境的结论外推到
量产线。

## 小结

部署是一个入口、12 种模式、5 个环境。只读三步（`style`、`check`、`plan`）先跑；发布按主机逐台推进，
锁、快照与健康检查共同决定能否继续；回滚要同时恢复版本链接与配置，缺一不可。

## 延伸阅读

- 交叉编译与板端环境：[嵌入式板端](09_embedded_board.md)
- 镜像与容器：[Docker 安装](05_docker.md)
- 编译开关：[编译与模块化](06_build.md)

章末向下：[通信层指南](../03_Communication/00_guide.md)。
