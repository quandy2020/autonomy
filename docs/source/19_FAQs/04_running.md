# 运行问题

运行阶段的问题分三类：起不来、起来了没数据、有数据但行为不对。三类对应五个固定的台阶，
顺序不能跳——前一题没答完就查下一题，会把两个原因混成一个现象。

![五级台阶与每级能排掉的原因](images/fig_faq_ladder.png)

左侧是五个问题与对应命令，右侧是每级能排掉的那一类原因。看这张图只需要记住一点：
**命令只查状态，不猜原因**；每一级的输出要么通过，要么指向下一步该看哪。

## 开跑前先自检

```bash
autolink doctor
```

它打印三块：`AUTOLINK_DOMAIN_ID` 与 `AUTOLINK_IP` 的实际值、初始化是否成功、以及等待发现
之后的 `channels=` 与 `nodes=` 计数。三块各有含义：

| 输出 | 判读 |
|---|---|
| `AUTOLINK_DOMAIN_ID=<unset>` | 用了默认域；多机同网段时要显式指定，否则互相看到对方 |
| `AUTOLINK_IP=<unset>` 或非真实网卡 | 共享内存路径选错网卡，跨进程会退化成更慢的路径 |
| `FAIL: autolink::Init failed` | 运行时没起来，后面的通道与节点都不必查 |
| `channels=0` / `nodes=1` | 只有 doctor 自己，说明目标进程没起 |

这一步能一次排掉「域 ID 不对」「网卡不对」「运行时没初始化」三类问题，比逐条敲 `channel`
子命令快。

## 起不来

| 现象 | 先跑什么 | 判据 |
|---|---|---|
| `autolink: command not found` | `echo $PATH` | 输出里没有 `build/autonomy/bin` |
| 找不到 launch 文件 | `autolink launch list` | 列表为空说明 `AUTOLINK_LAUNCH_PATH` 没设 |
| 进程起了又消失 | `autolink launch list` | 列表里没有该名字 |
| 重启几次后彻底不动 | 看首条日志 | `respawn_limit` 耗尽后不再拉起 |

四个环境变量决定能不能找到东西：`AUTOLINK_LAUNCH_PATH`（launch 文件）、`AUTOLINK_DAG_PATH`
（DAG）、`AUTOLINK_CONF_PATH`（配置）、`AUTOLINK_LIB_PATH`（组件动态库）。少设一个，现象都是
「找不到」，但缺的不是同一个东西。

日志级别不要指望 `--verbose`：该选项在 `common/cli_options.cpp` 里只做了声明与绑定，全仓库
没有读取方。要用 Glog 的环境变量：

```bash
GLOG_v=3 GLOG_logtostderr=1 autolink launch start perception.launch
GLOG_minloglevel=2 autolink launch start perception.launch
```

第二行只看 warning 以上。

## 起来了没数据

```bash
autolink channel list -v
```

`-v` 让列表带上消息类型。逐级往下是 `type`、`info`、`hz`、`bw`、`echo`：

| 现象 | 命令输出 | 原因 |
|---|---|---|
| 通道根本不在列表里 | `list` 无该名字 | 写端没建 Writer，或进程没起来 |
| 通道在但读者数为 0 | `info` 显示 reader=0 | 订阅端名字拼错，或订阅端没起 |
| 通道在、有读者、`hz` 为 0 | `hz` 迟迟不打印 | 写端逻辑分支没走到 |
| `hz` 正常但 `echo` 是空消息 | 字段全为默认值 | 写端只发了壳，字段没填 |

第三条最容易误判：通道存在只说明 Writer 被创建过，不说明 `Write()` 被调用过。

## 行为不对

| 现象 | 先看 | 判据 |
|---|---|---|
| 位姿抖动 | `echo` 里的 `header.stamp` 与 `frame_id` | 时间戳是否为采集时刻、坐标系是否一致 |
| 路径穿墙 | 代价地图障碍层 | `clearing` 是否为 true |
| 到点不停 | 检查器配置 | `PositionGoalChecker` 只判位置，不判朝向 |
| 任务卡住 | 上游通道 | 前置条件节点依赖的输入是否有数据 |

第一、二类属「数据看起来对但几何错」，必须对照已知尺寸或地图判断，不能只看有没有输出。

## 拓扑与取证

`autolink monitor` 是交互式拓扑，回答「谁在发、谁在收」；`autolink recorder` 解决「能不能复现」：

```bash
autolink recorder record -c /odom -o run.record
autolink recorder record -a -o all.record
autolink recorder info run.record
autolink recorder play run.record
```

回放不改代码就能重现，比反复重启进程可靠得多。

:::{note}
**下划线名字是 Apollo 遗留别名，不产出可执行文件。** `autolink_channel`、`autolink_node` 在 CMake 与 Bazel 目标表里
都没有，构建不产出。可执行文件只有一个 `autolink`，其余都是它的子命令。
:::

## 常见误判

| 误判 | 事实 |
|---|---|
| 重启能解决一切 | 配置错误重启也一样 |
| 有日志就是正常 | 日志也可能只报旧状态 |
| 画面卡等于程序卡 | 常是渲染负载，`hz` 仍在正常打印 |
| 通道在就是通的 | `hz` 为 0 时通道只是个名字 |

## 一次只改一处

排查时同时改配置与代码，会让结果无法归因。每轮只改一个变量，记录命令与输出，再继续。

## 小结

运行问题按「进程、通道、频率、内容、行为」五级排查，每级一条命令、一个判据。前两级靠
`launch list` 与 `channel` 子命令，中间两级靠 `hz` 与 `echo` 看一帧，最后一级靠 `monitor`
与 `recorder`。日志级别用 Glog 环境变量，不用 `--verbose`。

## 延伸阅读

- 运行章节： [运行部署](../04_Running/00_guide.md)
- 通信：[通信问题](06_autolink.md)
- 导航：[导航问题](07_navigation.md)

接下来读：[容器问题](05_docker.md)。
