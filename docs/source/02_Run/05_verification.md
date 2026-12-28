# 运行验证

进程起来了不等于系统在工作。按进程 → 通道 → 频率 → 闭环四层验证，跳层后无法判断卡在哪一层。

## 四层验证

| 层 | 判据 | 命令 | 通过含义 |
|---|---|---|---|
| 1 进程 | 预期进程都在，无重复 | `autolink node list` | 启动期无致命失败 |
| 2 通道 | 有写者、读者符合设计 | `autolink channel info <ch>` | 发布与订阅都建立了 |
| 3 频率 | 落在配置的 0.8–1.2 倍 | `autolink channel hz <ch>` | 回调没被拖慢、无重复发布 |
| 4 闭环 | 目标被接受并产生运动 | 发目标 + 看状态 | 数据链路真的通了 |

### 进程

```bash
autolink node list
autolink doctor
```

`doctor` 打印 `Environment`、`Topology`、`Summary`。`nodes=0` 而进程在跑，说明两者不在同一拓扑域。缺失说明该进程启动期失败；重复说明同一域被启动两次。

### 通道

```bash
autolink channel list -v
autolink channel info /cmd_vel
```

写者为 0 说明发布方没建通道；读者为 0 说明消费方没订阅。输出里的字面量是 `Publishers` 与 `Subscribers`。

### 频率

![频率判据是区间：低于下限没在跑，高于上限是重复发布](images/fig_freq_threshold.png)

$$
0.8\cdot f_{\text{cfg}}\ \le\ f_{\text{meas}}\ \le\ 1.2\cdot f_{\text{cfg}}
$$

低于八成：发布端被拖慢。明显高于配置：有重复发布或多实例。

| 周期 | 期望 | 八成下限 |
|---|---|---|
| 10 ms | 100 Hz | 80 Hz |
| 20 ms | 50 Hz | 40 Hz |
| 50 ms | 20 Hz | 16 Hz |
| 100 ms | 10 Hz | 8 Hz |

### 闭环

| 步骤 | 观察点 | 失败含义 |
|---|---|---|
| 目标被接受 | 任务状态 | 任务层拒绝，多为前置未就绪 |
| 轨迹生成 | `/plan` 有输出 | 地图为空或目标不可达 |
| 速度输出 | `/cmd_vel` 有输出 | 轨迹为空或控制器未加载 |

```bash
autolink channel pub /goal_pose \
  '{"header": {"frame_id": "map"}, "pose": {"position": {"x": 2.0, "y": 0.0}}}'
autolink channel hz /plan
autolink channel echo /cmd_vel
```

三条都过，说明从任务到控制的链路是通的。

## 健康与位姿

`autonomy.monitor` 把健康状态落成快照，桥接的 `GetHealth` 读的就是它。默认路径是 `$XDG_RUNTIME_DIR/autonomy/health_snapshot.pb`，可用 `AUTONOMY_HEALTH_SNAPSHOT_PATH` 覆盖。判据是 `hazard_level` 为 `OK`。

`/cmd_vel` 通道超时 1.0 秒、消息年龄上限 0.5 秒。Prometheus 需要 `-DBUILD_PROMETHEUS=ON`，否则 9090 不会出现。

| 指标 | 健康范围 | 异常含义 |
|---|---|---|
| 静止抖动 | 厘米级、零点几度 | 定位不稳或传感器噪声高 |
| 跳变 | 无 | 重定位或坐标系错位 |
| 漂移 | 短时小、长时缓慢 | 里程计与观测不匹配 |

## 使用指南

```text
1  autolink doctor
2  autolink node list
3  autolink channel info /cmd_vel
4  autolink channel hz /cmd_vel
5  发 /goal_pose → 看 /plan → 看 /cmd_vel
```

第 3 步之后仍无速度，直接看 `/plan`：没有轨迹是规划问题，有轨迹而 `/cmd_vel` 为 0 是控制器问题。

前三层可以脚本化：

```bash
set -e
autolink doctor || { echo 'runtime not ready'; exit 1; }
autolink node list | grep -q autonomy || { echo 'no nodes'; exit 1; }
autolink channel info /cmd_vel | grep -q 'Publishers' || { echo 'no cmd_vel publisher'; exit 1; }
autolink channel hz /cmd_vel >/dev/null || { echo 'no data'; exit 1; }
echo 'runtime ok'
```

| 脚本 | 验证什么 |
|---|---|
| `scripts/validate_native_applications.py` | 三个应用入口能构建、`--help` 可用 |
| `scripts/validate_autosim_environment.py` | 仿真后端真实发布传感器数据 |
| `scripts/validate_native_exploration.py` | 探索链路的原生检查 |

## 失败模式

| 现象 | 层 | 处理 |
|---|---|---|
| 进程齐但无数据 | 2 | 查该通道写者数量 |
| 频率只有一半 | 3 | 查是否两份实例同时在发 |
| 频率高于配置 | 3 | 检查 launch 是否重复 |
| 目标被拒 | 4 | 任务层前置未就绪 |
| 有轨迹无速度 | 4 | 控制器插件未加载 |
| 无轨迹 | 4 | `/global_costmap` 为空 |
| `hazard_level=ERROR` | — | 看 `health.detail` |
| Prometheus 端口不存在 | — | 未编 `BUILD_PROMETHEUS=ON` |

下一步：[运行故障排查](06_troubleshooting.md)。
