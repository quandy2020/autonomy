# 进程与环境变量

运行只看两件事：谁在跑、它从哪读配置。前者是多进程栈，后者是环境变量与配置文件的分工。

## 九个进程

| 进程 | 职责 | 关键输出 |
|---|---|---|
| `autonomy.monitor` | 健康检查、看门狗 | 健康快照 |
| `autoloop.recorder` | 证据录制 | `.record` 文件 |
| `autonomy.localization` | SLAM 与位姿 | `map → odom` |
| `audio` | 语音 | 音频事件 |
| perception（DAG） | 检测、障碍 | 检测结果 |
| `autonomy.control` | 轨迹跟随 | `/cmd_vel` |
| `autonomy.planning` | 全局与局部规划 | `/plan` |
| `autonomy.task` | 任务编排 | 任务状态 |
| `autonomy.bridge` | 对外接口 | gRPC `:5005` |

启动顺序就是上表自上而下：监控先起，定位先于规划。控制排在规划之前不影响正确性：没有轨迹时输出零速。

## 三条主链

![三条主链在规划处汇合](images/fig_three_chains.png)

| 链 | 路径 | 断了会怎样 |
|---|---|---|
| 位姿链 | localization → planning → control | 有目标但无轨迹 |
| 障碍链 | perception → 代价地图 → planning | 路径穿过障碍 |
| 任务链 | task → planning → 状态回写 | 目标到不了规划 |

三条链在规划处汇合，排障先看 `/plan`。

| 你在看 | 属于哪条链 | 上游 |
|---|---|---|
| `/plan` 空 | 位姿链 + 障碍链 | 定位 + 代价地图 |
| `/cmd_vel` 零速 | 控制环 | `/plan` |
| 目标被拒 | 任务链 | 定位就绪、地图可用 |
| 障碍通道空 | 障碍链 | 感知与相机/激光 |

## 观测与排障

| 观测点 | 命令 | 看什么 |
|---|---|---|
| 进程 | `autolink node list` | 哪些进程已加入拓扑 |
| 通道 | `autolink channel list -v` | 谁在发谁在收 |
| 频率 | `autolink channel hz <ch>` | 是否按时到达 |
| 自检 | `autolink doctor` | 环境变量、通道数、节点数 |

```bash
autolink node list
autolink doctor
autolink channel info /plan
autolink channel hz /plan
```

`/plan` 有条目但没频率，说明规划被请求过却失败。完全没有条目，说明没有任何规划请求到达。

| 现象 | 原因 | 处理 |
|---|---|---|
| 九个进程只出现七个 | 缺的域在启动期失败 | 看该域的启动日志 |
| 同名节点两个 | 重复的启动文件同时在跑 | 停掉其中一个 |
| `/plan` 无条目 | 任务层没有订阅目标 | 检查任务层目标输入 |
| `/plan` 有条目无频率 | 定位或代价地图没供上 | 查 `/global_costmap` 与定位 |
| `/cmd_vel` 零速 | 控制器插件或路径失效 | 查插件配置与 `/plan` |
| `conf not found` | `AUTONOMY_PATH` 没命中 | 用绝对路径 `--conf=` 定位 |
| launch 找不到文件 | `AUTOLINK_LAUNCH_PATH` 少了某个包 | 追加该包的 `launch` 目录 |
| 设了变量没效果 | 该变量不被运行期读取 | 按下面参数表核对读取方 |
| 推理后端切换失败 | `AUTONOMY_PERCEPTION_ONNX_EP` 非法值 | 只用 `cpu` 或 `cuda` |
| 大包通道写入失败 | 消息上限或 `/dev/shm` 不足 | 提高上限并核对容量 |

## 环境变量

![环境变量按用途分组，每组决定一类可见性](images/fig_env_groups.png)

| 场景 | 关键变量 |
|---|---|
| 源码树开发 | `PATH`、`AUTOLINK_LAUNCH_PATH`、`AUTONOMY_PATH` |
| 安装后部署 | 由 `setup.bash` 导出 |
| 现场换配置 | `AUTONOMY_CONFIG_DIR` 或 `AUTONOMY_CONF_PATH` |
| 无 GPU 板端 | `AUTONOMY_PERCEPTION_ONNX_EP=cpu` |
| 大包通道 | `AUTOLINK_SHM_MAX_MSG_SIZE` |

源码树最小设置：

```bash
export PATH="$PWD/build/release/bin:$PATH"
export AUTOLINK_LAUNCH_PATH="$PWD/autonomy/system/launch"
export AUTONOMY_PATH="$PWD"
```

安装后只需 `source /opt/autonomy/share/autonomy/setup.bash`。`AUTONOMY_SETUP_ROS` 与
`AUTONOMY_SETUP_QUIET` 只在 source 脚本那一刻被读一次，不是运行期开关。

## 参数

| 参数 | 类型与默认值 | 作用（读取方） | 调错的后果 |
|---|---|---|---|
| `AUTONOMY_PATH` | 路径，安装前缀 | 配置查找根（`conf_loader`） | `conf not found` |
| `AUTONOMY_CONFIG_DIR` | 路径，`~/.autonomy/config` | 用户配置根（`conf_loader`） | 与 `CONF_PATH` 混用会少一层 |
| `AUTOLINK_LAUNCH_PATH` | 冒号分隔路径，无 | launch 搜索根（`autolink launch`） | `launch file not found` |
| `AUTOLINK_SHM_MAX_MSG_SIZE` | 字节数，64 MiB | 单条消息上限（共享内存分配器） | 设小后大点云写不进去 |
| `AUTONOMY_PERCEPTION_ONNX_EP` | `cpu` / `cuda`，构建默认 | 推理后端（ONNX 会话） | 传其它值直接失败 |
| `AUTONOMY_HEALTH_SNAPSHOT_PATH` | 路径，运行时根 | 健康快照（`autonomy.bridge`） | 桥接读不到快照 |

下一步：[快速运行](02_quickstart.md)。
