# 多进程栈与容器运行时

多进程栈把故障隔离开，容器再把环境隔离开。数据依赖要在启动文件里显式满足，挂载与共享内存要在容器里显式给出。

## 启动文件

| 场景 | 用哪个文件 | 进程数 |
|---|---|---|
| 完整栈 | `system/launch/autonomy.launch` | 9 |
| 只联调导航链 | `task/launch/task.launch` | 3 |
| 单域、专项 | `planning/launch/`、`control/launch/` 等 | 1 |
| 场景验证 | `system/launch/examples/*.launch` | 4–7 |
| 仿真全栈 | `system/launch/sim_fullstack.launch` | 5–6 |

![启动文件的四种粒度](images/fig_launch_layers.png)

`autonomy.launch` 里没有 `<include>`，9 个 `<module>` 平铺写出：

| 顺序 | 模块 | 启动的命令 |
|---|---|---|
| 1 | `monitor` | `autonomy.monitor --conf=monitor.pb.txt` |
| 2 | `recorder` | `autoloop.recorder --conf=recorder.pb.txt` |
| 3 | `localization` | `autonomy.localization`，参数见下方 |
| 4 | `audio` | `audio/dag/audio.dag` |
| 5 | `perception` | `autonomy.perception --conf=autonomy.pb.txt` |
| 6 | `control` | `autonomy.control --conf=autonomy.pb.txt` |
| 7 | `planning` | `autonomy.planning --conf=autonomy.pb.txt` |
| 8 | `task` | `autonomy.task`（无 `--conf`） |
| 9 | `bridge` | `autonomy.bridge --conf=bridge.pb.txt` |

```bash
autonomy.localization --localization_mode=cartographer \
  --configuration_basename=autosim_2d.lua \
  --save_state_filename=data/maps/cartographer.pbstream
```

`task` 按 `task/conf/` 目录约定加载。换定位后端要改启动文件里的 `process_name`。

`task.launch` 一次拉起 planning、control、task 三个进程。只起 `task` 会卡在 `ComputePathToPose`。

## 互斥与重启

| 文件 | 互斥对象 | 冲突表现 |
|---|---|---|
| `autonomy.launch` | `task.launch`、`examples/*.launch` | 同域被启动两次 |
| `task.launch` | `autonomy.launch` | planning/control 重复 |
| `replay.launch` | `sim_fullstack.launch` | 两者都占据 L0 数据源 |

`/cmd_vel` 有两个写者时，用 `autolink channel info /cmd_vel` 看写者数量。

![respawn 与 exit](images/fig_respawn_policy.png)

九个模块全部是 `exception_handler=respawn`、`respawn_limit=3`。唯一例外是 `sim_fullstack.launch` 里的 `autosim` 模块：`exception_handler=exit`。某域被重启 3 次后不再出现，说明它在启动阶段就失败。

依赖是数据依赖，不是启动依赖：control 可以先起，没有 `/plan` 时它只是不输出。

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `exception_handler` | launch 属性，`respawn` 或 `exit` | 异常退出后的处置 | 数据源用 `respawn` 会掩盖状态不同步 |
| `respawn_limit` | launch 属性，整数，系统栈为 3 | 重启次数上限 | 过大时反复重启刷日志 |
| `process_name` | launch 属性，字符串 | 要启动的命令行 | 改错则整段起不来 |
| `dag_conf` | launch 属性，路径 | DAG 文件 | 与 `type=binary` 二选一 |
| `AUTOLINK_LAUNCH_PATH` | 环境变量，路径，无 | launch 搜索根 | 缺包路径时报找不到文件 |

## 使用指南

```bash
export PATH=$PWD/build/release/bin:$PATH
export AUTOLINK_LAUNCH_PATH=$PWD/autonomy/system/launch
mkdir -p data/maps
autolink launch start autonomy.launch
```

只跑导航链：

```bash
export AUTOLINK_LAUNCH_PATH=$PWD/autonomy/task/launch
autolink launch start task.launch
```

```bash
autolink node list
autolink launch list
```

两者数量不一致时，通常是某个模块 spawn 后立即退出并用掉了 respawn 次数。

## 容器运行时

镜像构建见[编译与部署](../01_Build/02_build_deploy.md)。本页只讲运行。

```bash
python3 docker/run_autonomy.py --platform x86_64 --as-host-user
```

等价裸命令：

```bash
docker run --rm -it \
  --ipc=private --shm-size=8g \
  -v "$PWD":/workspace/autonomy \
  -w /workspace/autonomy \
  <image> bash
```

![容器的四条边界与对应参数，越界时的症状写在右侧](images/fig_runtime_bounds.png)

进容器后：

```bash
df -h /dev/shm | tail -1
export PATH="/workspace/autonomy/build/release/bin:$PATH"
export AUTOLINK_LAUNCH_PATH="/workspace/autonomy/autonomy/system/launch"
cd /workspace/autonomy && mkdir -p data/maps
autolink launch start autonomy.launch
```

`--publish 5005:5005` 只解决端口映射。容器内 `grpc.host` 仍是 `127.0.0.1` 时，外面连不上。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `--shm-size` | docker 参数，默认 64 MB | 共享内存 | 大包通道失败 |
| `--ipc` | docker 参数，默认共享 | IPC 命名空间 | 多容器串扰 |
| `-w` | docker 参数，默认 `/` | 工作目录 | 相对路径找不到配置 |
| `-v` | docker flag，宿主路径:容器路径 | 容器看到宿主源码 | 不挂载时编译的是镜像内旧代码 |
| `--as-host-user` | flag，关 | 以宿主 UID 运行 | 产物归 root |
| `--publish` | docker 参数（可重复），无 | 端口映射 | 平台连不上 |

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| `launch file not found` | 路径没含对应包 | 补路径再启动 |
| 某域反复重启后消失 | 启动期失败 | 看该域退出日志 |
| `/cmd_vel` 有两个写者 | 同时起了两份控制 | 只保留一份 |
| 任务卡在计算路径 | 只起了 `task` | 用 `task.launch` |
| 点云通道失败、小消息正常 | `/dev/shm` 不足 | `--shm-size=8g --ipc=private` |
| 平台连不上 5005 | 只做了端口映射 | 同时改 `grpc.host` |
| 产物归 root | 未加 `--as-host-user` | 加上并重建容器 |

下一步：[ROS 2 集成](04_ros2_integration.md)。
