# 运行验证

「进程起来了」不等于「系统在工作」。本页给一套分层验证：进程 → 通道 → 频率 → 闭环，每层有明确
判据与命令。跳层验证是常见错误——直接下发目标，失败后无法判断卡在哪一层。

## 问题与适用场景

一次导航要经过六个进程、十几条通道和两棵行为树。任何一处断了，客户端看到的都是「目标没反应」这
同一个现象。把验证拆成四层，就能把「不知道哪里坏了」变成「第 N 层不过」，再去查该层。

| 场景 | 需要的层数 | 说明 |
|---|---|---|
| 刚起进程，确认没崩 | 1–2 层 | 进程与通道 |
| 联调某域 | 1–3 层 | 加频率 |
| 验收整机 | 4 层 | 闭环必须做 |
| 现场故障定位 | 从下往上逐层 | 不要跳层 |

## 四层验证

| 层 | 判据 | 命令 | 通过含义 |
|---|---|---|---|
| 1 进程 | 预期进程都在，无重复 | `autolink node list` | 启动期无致命失败 |
| 2 通道 | 有写者、读者符合设计 | `autolink channel info <ch>` | 发布与订阅都建立了 |
| 3 频率 | 不低于配置的八成 | `autolink channel hz <ch>` | 回调没被拖慢、无重复发布 |
| 4 闭环 | 目标被接受并产生运动 | 发目标 + 看状态 | 数据链路真的通了 |

### 第 1 层：进程

```bash
autolink node list
autolink doctor
```

`node list` 看预期进程是否都在；`doctor` 打印三段——`Environment`（`AUTOLINK_DOMAIN_ID`、
`AUTOLINK_IP`）、`Topology`（`channels=` / `nodes=` 计数）、`Summary`（含一条提示：用共享内存时
`AUTOLINK_IP` 应为真实网卡地址）。`nodes=0` 而进程在跑，说明两者不在同一拓扑域。

两个判据：**缺失**说明该进程启动期就失败（配置或插件）；**重复**说明同一域被启动两次——通常是
同时起了 `autonomy.launch` 与 `task.launch`（两者都含 planning/control）。

### 第 2 层：通道

```bash
autolink channel list -v
autolink channel info /cmd_vel
```

判据是写者与读者数量：写者为 0 说明发布方没建通道；读者为 0 说明消费方没订阅。两者都会让数据
断在通道上，但现象完全不同——前者是「没人发」，后者是「没人收」。

输出分两段：`Publishers` 与 `Subscribers`，每段列出节点名与消息类型。脚本里按这两个字面量
做判断，不要按中文「写者/读者」找——命令输出是英文。

### 第 3 层：频率

![频率判据是区间：低于下限没在跑，高于上限是重复发布](images/fig_freq_threshold.png)

判据写成区间而不是下限：

$$
0.8\cdot f_{\text{cfg}}\ \le\ f_{\text{meas}}\ \le\ 1.2\cdot f_{\text{cfg}}
$$

低于八成：发布端被计算拖慢，或线程被饿死；明显高于配置：有重复发布或多实例。后者容易被当成
「性能好」，实际是故障。

| 周期 | 期望 | 八成下限 |
|---|---|---|
| 10 ms | 100 Hz | 80 Hz |
| 20 ms | 50 Hz | 40 Hz |
| 50 ms | 20 Hz | 16 Hz |
| 100 ms | 10 Hz | 8 Hz |

### 第 4 层：闭环

闭环要看到三件事按顺序出现：

| 步骤 | 观察点 | 失败含义 |
|---|---|---|
| 目标被接受 | 任务状态 / 反馈帧 | 任务层拒绝，多为前置未就绪 |
| 轨迹生成 | `/plan` 有输出 | 规划失败：地图为空或目标不可达 |
| 速度输出 | `/cmd_vel` 有输出 | 控制未跟随：轨迹为空或控制器未加载 |

下发单点导航最直接的方式是给任务层发目标：

```bash
autolink channel pub /goal_pose \\
  '{"header": {"frame_id": "map"}, "pose": {"position": {"x": 2.0, "y": 0.0}}}'
autolink channel hz /plan
autolink channel echo /cmd_vel
```

第一条通过 `/goal_pose` 通道提交目标（任务层订阅它），后两条验证轨迹与速度是否出现。三条都过，
说明从任务到控制的链路是通的。

## 健康快照与指标

`autonomy.monitor` 会把健康状态落成一份快照，桥接的 `GetHealth` 读的就是它：

| 项 | 默认 |
|---|---|
| 快照路径 | `$XDG_RUNTIME_DIR/autonomy/health_snapshot.pb`；无 `XDG_RUNTIME_DIR` 时 `~/.autonomy/runtime/health_snapshot.pb` |
| 覆盖变量 | `AUTONOMY_HEALTH_SNAPSHOT_PATH` |
| 判据 | `hazard_level` 为 `OK`(1)，无 `ERROR`(3) |

两个监视阈值与运行验证直接相关（来自 `monitor.pb.txt`）：`/cmd_vel` 的通道超时 1.0 秒、消息年龄
上限 0.5 秒。也就是说控制频率低于 2 Hz 时，健康检查会先于主观感受报出问题。

Prometheus 指标需要构建开关配合：`monitor.pb.txt` 里 `enable_prometheus: true` 且地址
`0.0.0.0:9090`，但 `BUILD_PROMETHEUS` 默认 OFF——没编进去时端口不会出现。

## 位姿质量

闭环通过后还要看位姿本身是否可用：

| 指标 | 健康范围 | 异常含义 |
|---|---|---|
| 静止抖动 | 厘米级、零点几度 | 越大说明定位不稳或传感器噪声高 |
| 跳变 | 无 | 出现即重定位或坐标系错位 |
| 漂移 | 短时小、长时缓慢 | 快速漂移说明里程计与观测不匹配 |

验证方法很朴素：把车停在已知位置，读位姿并与地图坐标比。若静止抖动超过十厘米，先查传感器时间
戳是否单调、外参是否缺失，再查算法。

## 可脚本化的部分

前三层可以放进一次自检，第四层需要业务动作，不适合自动化：

```bash
set -e
autolink doctor || { echo 'runtime not ready'; exit 1; }
autolink node list | grep -q autonomy || { echo 'no nodes'; exit 1; }
autolink channel info /cmd_vel | grep -q 'Publishers' || { echo 'no cmd_vel publisher'; exit 1; }
autolink channel hz /cmd_vel >/dev/null || { echo 'no data'; exit 1; }
echo 'runtime ok'
```

仓库里另有三个专项校验脚本，各自的覆盖面写得很清楚：

| 脚本 | 验证什么 | 明确不验证什么 |
|---|---|---|
| `scripts/validate_native_applications.py` | 三个应用入口能真实构建、`--help` 可用 | 不启动任务、不认证仿真运行 |
| `scripts/validate_autosim_environment.py` | 仿真后端真实发布传感器数据（拒绝 fake 后端） | 不发运动指令、不判探索完成 |
| `scripts/validate_native_exploration.py` | 探索链路的原生检查并留存证据 | 不替代算法地图评估 |

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["autolink doctor"] --> B["层 1 进程：node list 无缺失、无重复"]
  B -->|通过| C["层 2 通道：channel info<br/>写者与读者齐全"]
  C -->|通过| D["层 3 频率：hz 落在 0.8–1.2 倍配置"]
  D -->|通过| E["层 4 闭环<br/>/goal_pose → /plan → /cmd_vel → hazard_level = OK"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class D entry
  class B process
  class C,E data
  class A external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

## 判据

| 判据 | 阈值 | 依据 |
|---|---|---|
| 频率下限 | 配置的 80% | 见上表 |
| 频率上限 | 配置的 120% | 超出即疑重复发布 |
| `/cmd_vel` 通道超时 | 1.0 s | `monitor.pb.txt` |
| `/cmd_vel` 年龄上限 | 0.5 s | `latency_watches` |
| 静止位置抖动 | 厘米级 | 经验值 |

## 使用指南

按层推进，每层不过就停下：

```text
1  autolink doctor                  → 环境与运行时是否就绪
2  autolink node list               → 进程是否齐
3  autolink channel info /cmd_vel   → 有没有写者
4  autolink channel hz /cmd_vel     → 频率是否达标
5  发 /goal_pose → 看 /plan → 看 /cmd_vel
```

第 3 步之后仍无速度，直接看 `/plan`：没有轨迹就是规划问题（查 `/global_costmap` 是否为空），有轨迹
而 `/cmd_vel` 为 0 就是控制器问题（查插件是否加载）。

## 失败模式

| 现象 | 层 | 处理 |
|---|---|---|
| 进程齐但无数据 | 2 | 查该通道写者数量 |
| 频率只有一半 | 3 | 查是否两份实例同时在发 |
| 频率高于配置 | 3 | 有重复发布，检查 launch 是否重复 |
| 目标被拒 | 4 | 任务层前置未就绪（定位/地图） |
| 有轨迹无速度 | 4 | 控制器插件未加载 |
| 无轨迹 | 4 | `/global_costmap` 为空，看 `/map` 上游 |
| `hazard_level=ERROR` | — | 看 `health.detail` 与 `channels[]` |
| Prometheus 端口不存在 | — | 未编 `BUILD_PROMETHEUS=ON` |

## 小结

四层验证各有判据：进程齐、通道有写者有读者、频率落在配置的 80%–120%、闭环三步按序出现。前三层
可脚本化，第四层需要业务动作。健康快照与两个监视阈值（1.0 s 超时、0.5 s 年龄）能在主观感受之前
报出问题。

## 延伸阅读

- 多进程与互斥：[多进程栈](03_autonomy_process.md)
- 环境变量与路径：[环境变量](04_environment.md)
- 健康模型与监视器：[系统控制](../15_Bridge/rpcs/06_system_api.md)
- 失败对照表：[故障排查](08_troubleshooting.md)
