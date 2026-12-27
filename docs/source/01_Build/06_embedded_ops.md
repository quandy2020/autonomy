# 板端与批量部署

板端是另一套工具链与另一套资源上限；机器多了还要能重复部署。这一页讲顺序：先交叉编译出包，再批量推上去。

板端与桌面的差别不在命令，而在三件事：ABI 由谁决定、在哪台机器编、运行期依赖怎么带过去。三条
任一出错，产物都能编出来，但板上一跑就缺符号或缺库。本页讲两条路径：板上原生构建，与控制机
交叉发布。

## 板端

### 问题与适用场景

板卡算力弱，全量编译往往要几十分钟到小时级；板上磁盘与内存也紧张，交叉编译中间产物会把它压满。
因此量产与联调普遍采用「控制机编译、目标机只运行」。但纯原生构建在调试时仍然有用——省掉一次
产物传输，且能用板上的真实编译器复现问题。

| 场景 | 路径 | 理由 |
|---|---|---|
| 首次点亮、验工具链 | 板上原生构建 | 只需一个编译器，链路最短 |
| 日常联调、改一个模块 | 控制机交叉 + 增量部署 | 编译在 x86 上快数倍 |
| 批量出货 | 交叉发布 + 制品分发 | 一次编译，多台复用 |
| 现场排障 | `deploy.sh verify` | 只读核对，不重启 |

### 路径一：板上原生构建

板端构建的配置固定为下表：

| 配置项 | 取值 | 原因 |
|---|---|---|
| `CMAKE_BUILD_TYPE` | `Release` | 板端算力有限，关断言与调试符号 |
| `CMAKE_TOOLCHAIN_FILE` | `/opt/cross/toolchain.cmake` | 交叉入口；板上原生时可用空实现 |
| `BUILD_AUTOVIZ` | OFF | 无显示器，图形依赖体积大 |
| `BUILD_GRPC` | ON | 板端仍需与上位机通信 |
| `BUILD_TEST` | OFF | 省下测试目标的编译与体积 |
| 构建目录 | `build/board` | 与桌面构建隔离 |

```bash
cmake -S . -B build/board -GNinja -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_TOOLCHAIN_FILE=/opt/cross/toolchain.cmake
cmake --build build/board -j"$(nproc)"
```

改开关时在预设之外追加参数，不要改预设本身——预设是团队对「一套完整构建」的定义，改它会让所有
人的构建范围分叉。

### 路径二：控制机交叉发布

![板端交付六阶段：前四段在控制机，后两段打到目标机](images/fig_cross_pipeline.png)

六个阶段里，前四个在控制机，后两个打到目标机：

| 阶段 | 做什么 | 关键输入 |
|---|---|---|
| 1 采集 sysroot | 从参考板拉 rootfs，或复用预置目录 | `sysroot.host` / `sysroot.user` |
| 2 plan 预检 | 查 inventory、SSH、目标 OS、ABI、磁盘 | `--release-config vars/release-cross.yml` |
| 3 cross-build | 增量编译，按 profile 隔离缓存 | `cross_profile` |
| 4 制品 | 打包 + 校验值，安装前缀 `/opt/autonomy` | `artifact_dir` |
| 5 cross-release | 增量传输，逐台或按批次激活 | inventory 分组 |
| 6 verify / 回滚 | 健康探针失败即还原并复检 | `autonomy_health_probe_argv` |

`vars/release-cross.yml` 的内容就是一份构建契约：

```yaml
cross_profile: rockchip-rk3588-ubuntu2204
artifact_dir: ~/.autonomy/artifacts
install_prefix: /opt/autonomy
build_args:
  - -DBUILD_AUTOVIZ=OFF
  - -DBUILD_GRPC=ON
  - -DAUTONOMY_BUILD_BRIDGE=ON
  - '-DCMAKE_INSTALL_RPATH=$ORIGIN;$ORIGIN/../lib'
```

`CMAKE_INSTALL_RPATH` 这一项是板端能跑起来的前提之一：可执行文件按 `$ORIGIN` 找同目录与
`../lib` 的库，部署到 `/opt/autonomy` 后不必设置 `LD_LIBRARY_PATH`。

### 工具链文件的四道隔离

![工具链隔离的四行 CMake：只允许从 sysroot 取目标产物](images/fig_toolchain_guards.png)

`docker/cross/toolchain.cmake` 把「只能从 sysroot 取目标产物」写成四行：

| 变量 | 值 | 作用 |
|---|---|---|
| `CMAKE_FIND_ROOT_PATH_MODE_LIBRARY` | `ONLY` | 库只在 sysroot 里找 |
| `CMAKE_FIND_ROOT_PATH_MODE_INCLUDE` | `ONLY` | 头文件只在 sysroot 里找 |
| `CMAKE_FIND_ROOT_PATH_MODE_PACKAGE` | `ONLY` | Config 包只在 sysroot 里找 |
| `CMAKE_FIND_ROOT_PATH_MODE_PROGRAM` | `NEVER` | 代码生成工具仍用宿主程序 |

第四行是 `NEVER` 而不是 `ONLY`，理由很实际：`protoc`、`grpc_cpp_plugin` 必须能在控制机上执行，
目标架构的二进制跑不起来。这也意味着镜像里要有与 sysroot 目标库匹配的宿主 `protoc`。

另有三条配套：

```cmake
set(CMAKE_IGNORE_PATH "/usr/lib/x86_64-linux-gnu" "/usr/lib" "/usr/local/lib")
set(ENV{PKG_CONFIG_SYSROOT_DIR} "${TARGET_SYSROOT}")
set(RPATH_LINK_FLAGS "-Wl,-rpath-link,${TARGET_SYSROOT}/usr/lib/aarch64-linux-gnu:...")
```

`IGNORE_PATH` 屏蔽宿主的同名目录，`PKG_CONFIG_SYSROOT_DIR` 让 pkg-config 也只在 sysroot 里解析，
`-rpath-link` 让链接器能找到间接依赖。缺任意一条，configure 都可能悄悄用上宿主 x86 的头文件，
症状是「链接通过、目标机加载失败」。

### 交叉编译的三条硬约束

| 约束 | 违反后的现象 | 做法 |
|---|---|---|
| 工具链 glibc 不高于板端 | 板上启动报缺符号 | 用与板端镜像同源的 SDK / sysroot |
| 构建目录在本地盘 | 构建随机失败、文件锁报错 | 用 `/tmp` 或本地 SSD |
| 运行期依赖随包带入 | 板上 `ldd` 显示 `not found` | 打进制品，或预装同版本前缀 |

第一条最难发现：交叉工具链比板端新时，桌面链接成功、板上加载失败，报错只提某个符号缺失，
不提版本。

### 不要在 NFS 上构建

构建过程依赖文件锁、`rename` 原子性与高并发小文件写入，这三点在 NFS 上都不可靠。把构建目录
指向本地：

```bash
cmake -S . -B /tmp/build-board -GNinja -DCMAKE_TOOLCHAIN_FILE=/opt/cross/toolchain.cmake
cmake --build /tmp/build-board -j"$(nproc)"
```

源码可以放 NFS，构建目录不能。这条区分能避免大部分「板端构建玄学失败」。

### 交叉构建的增量缓存

`cross-build` 的缓存按 profile 隔离，位于 `tools/cross-build/work/incremental/<profile>/`（首次交叉构建时生成，
构建前不存在），同一源码目录可跨提交复用。触发新缓存的条件是：镜像、sysroot 内容、工具链或 CMake 参数变化。

```bash
./deploy.sh plan robots -l robot01 --release-config vars/release-cross.yml
./deploy.sh cross-build --incremental
./deploy.sh cross-release robots -l robot01 -K --incremental
./deploy.sh verify robots -l robot01
```

只发布某个模块需要一条已验收的完整基线：

```bash
base=/absolute/path/to/current-autonomy.tar.gz
./deploy.sh cross-release robots -l robot01 -K \\
  --base-artifact "$base" --module automsgs --module autonomy/control
```

约束是基线与模块构建的 profile、sysroot、镜像必须一致；不一致时只能走完整发布。增量包会保留现场
配置与 systemd 单元，只替换运行文件。

### 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[参考板 rootfs] --> B[sysroot]
  B --> C[toolchain.cmake]
  C --> D[cross-build]
  D --> E[tar.gz + SHA-256]
  E --> F[deploy / cross-release]
  F --> G["/opt/autonomy"]
  G --> H[systemd 单元 + 健康探针]
  H -->|失败| I[回滚快照]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B,E,G,H process
  class A,I data
  class C,D,F external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

### 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `cross_profile` | YAML 字符串，`rockchip-rk3588-ubuntu2204` | 目标平台 | 与 sysroot 不匹配时 ABI 错 |
| `install_prefix` | YAML 路径，`/opt/autonomy` | 安装位置 | 与 systemd 单元里的路径不一致 |
| `artifact_dir` | YAML 路径，`~/.autonomy/artifacts` | 制品目录 | 空间不足时打包失败 |
| `sysroot.host` / `sysroot.user` | YAML 字符串，未设置 | 从哪台板采 rootfs | 首次无预置 sysroot 时必需 |
| `sysroot.refresh` | YAML bool，false | 是否强制重采 sysroot | 永久开着会让每次构建都拉一遍 |
| `SYSROOT_DIR` | 环境变量，路径，未设置 | 工具链读的 sysroot 路径 | 缺失时报 `SYSROOT_DIR is not set` |
| `AUTONOMY_CROSS` | 环境变量，`cross` profile 下为 `1` | 标记交叉构建 | 缺省时部分脚本按宿主处理 |

### 使用指南

板上自测：

```bash
cmake -S . -B /tmp/build-board -GNinja -DCMAKE_TOOLCHAIN_FILE=/opt/cross/toolchain.cmake
cmake --build /tmp/build-board -j4
cmake --install /tmp/build-board --prefix /opt/autonomy
```

交叉发布前先预检，它会检查目标 OS、ABI、磁盘和必要命令：

```bash
./deploy.sh plan robots -l robot01 --release-config vars/release-cross.yml
```

发布后核对版本与服务，不重启：

```bash
./deploy.sh verify robots -l robot01
```

判断「产物是否真的能跑」，在板上做两件事：`ldd` 看有没有 `not found`，以及启动一个最小模块看
日志里有没有 `load conf:`。前一条查动态库，后一条查配置路径——两者都过，剩下的才是功能问题。

### 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 板上报缺符号 | 交叉工具链 glibc 比板端新 | 换同源 SDK / 重新采 sysroot |
| `SYSROOT_DIR is not set` 后 fatal | 未挂载 rootfs | 挂 `<rootfs>:/sysroot:ro` 并导出变量 |
| 链接到宿主 x86 库 | 少了 `FIND_ROOT_PATH_MODE_*` 或 `IGNORE_PATH` | 用仓库的 toolchain 文件 |
| `protoc` 找不到 | 镜像里缺宿主 protoc | 装与 sysroot 匹配的宿主版本 |
| 板上找不到 `.so` | RPATH 未设或装错前缀 | 加 `$ORIGIN` RPATH，或对齐 `install_prefix` |
| 构建随机失败 | 构建目录在 NFS | 改用本地盘 |
| 每次构建都重采 sysroot | `refresh: true` 未复位 | 改回 `false` |
| 模块发布被拒 | 基线与当前 profile 不一致 | 重新做完整发布 |

默认行为：在 `ansible/` 目录执行 `./deploy.sh <模式> <环境> -l <主机或组>`。省略模式即 `full`，
省略环境时发布类默认 `robots`、其余默认本机。制品发布、配置推送与服务重启共用目标机上的同一把锁。

本页范围：入口与 12 种模式、目录分工、滚动发布的锁与回滚、验证命令。交叉编译参数与板端环境见
[嵌入式板端](06_embedded_ops.md)，镜像构建见 [Docker 安装](05_environment_docker.md)。

## 批量部署

### 一个入口，十二种模式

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

### 目录分工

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

### 一次发布经过什么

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

### 滚动发布、锁与回滚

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

### 增量与模块发布

| 场景 | 参数 | 前提 |
|---|---|---|
| 复用构建目录 | `build --incremental` | 原生构建默认就复用 |
| 差分传输 | `deploy --incremental` | 目标上摘要一致的文件跳过，无收益时自动发完整包 |
| 只编某个模块 | `build -m autonomy/control` | CMake 自动纳入依赖 |
| 模块增量发布 | `cross-release --module … --base-artifact …` | 活动版本与基线匹配，且配了健康探针 |

模块发布只替换运行文件并合入基线，保留现场配置与 systemd 单元；服务集合变化时不适用，必须走完整
部署——`push` 与 `restart` 都不修改服务集合。

### 发布脚本参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `-l PATTERN` | 字符串，无默认 | 选主机或组 | `cross-release` 实际发布时必填，漏填会拒绝发布 |
| `-K` | 开关，缺省关 | 提示输入 sudo 密码 | 无密码提权时任务中断 |
| `-R FILE` | 路径，按构建类型取默认 | 指定构建配置 | 默认原生 `vars/release.yml`、交叉 `vars/release-cross.yml` |
| `-I` | 开关，缺省关 | 增量构建或差分传输 | 基线不一致时仍回落完整包 |
| `-m NAME` | 字符串，可重复，缺省全量 | 选模块 | 与 `-B` 搭配不当会拒绝发布 |
| `-C` / `-D` | 开关，缺省关 | 检查模式与差异预览 | 仅对支持检查模式的任务生效 |

### 一次发布的步骤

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

### 发布卡住时

| 现象 | 原因 | 处理 |
|---|---|---|
| 提示已有部署在进行 | 遗留 `.deployment-lock` | 看 `owner.json`，确认无任务后清理 |
| 健康检查失败后停住 | 后续批次被主动停止 | 查 `failed-config/`，修复后重发 |
| 回滚没有发生 | 缺上一版健康记录或服务集合变了 | 人工恢复，必要时完整部署 |
| 只切了版本链接仍异常 | `/etc/autonomy` 没恢复 | 跑 `restore_config.py` 再重启 |
| 模块发布被拒 | 活动版本与基线不匹配 | 换匹配的 `--base-artifact` |
| 差分没有变快 | 文件摘要差异大 | 属正常，工具会回落到完整包 |

### 当前边界

隔离回归已覆盖模块编译、差分分发、错误基线拒绝与探针失败恢复；真实 ARM 构建、板端 systemd 与
GitHub Actions 生产发布仍待验收。涉及这三项的操作按「待确认」处理，不要把隔离环境的结论外推到
量产线。
