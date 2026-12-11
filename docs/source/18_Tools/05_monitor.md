# 系统监控

监控回答三个问题：能不能跑、有没有东西在动、出了问题能不能复现。三者用的工具不同，顺序也不能
反——先确认能跑，再看拓扑，最后才落盘。

![一次监控会话的六步](images/fig_monitor_session.png)

前三条命令都是秒级返回、看一眼就够；`monitor` 与 `hz` 需要保持会话；`recorder` 会产生文件。
按从左到右走一遍，比直接开全屏界面更容易定位问题。

## 第 1 步：`autolink doctor`

```bash
autolink doctor
```

它打印环境变量、初始化结果与拓扑计数：

| 输出 | 判读 |
|---|---|
| `AUTOLINK_DOMAIN_ID=<unset>` | 用默认域；多机同网段会互相看到 |
| `AUTOLINK_IP=<unset>` | 共享内存路径选网卡失败，跨进程退化 |
| `FAIL: autolink::Init failed` | 运行时没起来，后面都不用查 |
| `channels=0` / `nodes=1` | 只有 doctor 自己，目标进程没起 |

这一步能一次排掉「域 ID 不对」「网卡不对」「运行时没初始化」三类问题。

## 第 2–3 步：拓扑与通道

```bash
autolink node list
autolink channel list -v
```

`node list` 给出节点名与 pid；`channel list -v` 在名字后附带声明的消息类型。两条合起来回答
「谁在跑、在发什么」。

节点在而通道空，说明发布方未初始化；通道在而无频率，说明没人写——这两种在
[通信问题](../19_FAQs/06_autolink.md)里有对应的处理。

## 第 4 步：`autolink monitor`

终端全屏界面，不是网页。实现上订阅拓扑消息（`node_change_broadcast`、
`channel_change_broadcast`、`service_change_broadcast`），在终端里画读写者关系：

| 行为 | 说明 |
|---|---|
| 启动 | 进入独立屏幕，接管终端 |
| 退出 | `Ctrl-C`（内部处理 SIGINT） |
| 窗口缩放 | 由 SIGWINCH 重绘 |
| 只看一条 | `autolink monitor -c /odom` |

它适合长时间观察「谁在跟谁说话」，不适合精确测量。要看某个通道的准确频率用下一步。

## 第 5 步：定点测量

```bash
autolink channel hz /odom
autolink channel bw /odom
autolink channel hz /odom -w 50
```

`hz` 与 `bw` 都在滑动窗口上统计，`-w/--window` 改窗口大小（缺省值由 CLI 常量给出）。窗口越小
对突变越敏感，越大越平稳。抖动分析要给固定窗口，否则两次结果不可比。

## 第 6 步：`autolink recorder`

```bash
autolink recorder record -c /odom -o run.record
autolink recorder record -a -o all.record
autolink recorder info run.record
autolink recorder play run.record
```

默认只录指定的通道，`-a` 录全部。落盘之后可以反复回放，比截图或重跑强——重跑时现场条件已经变了。

## 三种手段的取舍

| 手段 | 粒度 | 保留时间 | 适用 |
|---|---|---|---|
| `doctor` / 列表 | 拓扑快照 | 无 | 启动自检 |
| `monitor` | 持续拓扑 | 会话期间 | 观察「谁在动」 |
| `hz` / `bw` | 单通道数值 | 窗口内 | 判断够不够快 |
| `recorder` | 完整数据 | 落盘 | 复现与回归 |

粒度越细成本越高：`monitor` 会持续吃终端，`recorder` 会持续吃磁盘。按需选，不要默认全开。

## 失效条件

| 条件 | 现象 |
|---|---|
| 直接开 `monitor`，`doctor` 没过 | 屏幕里空无一物，无法区分「没数据」与「没连上」 |
| `hz` 窗口过小 | 读数剧烈跳动，误判为抖动 |
| 用 `monitor` 估频率 | 它画拓扑，不做精确统计 |
| 只截图不录制 | 问题无法复现 |

## 小结

监控按「doctor → 列表 → monitor → hz/bw → recorder」的顺序走，每条只回答一个问题。全屏界面
看拓扑，定点测量看数值，录制解决复现。

## 延伸阅读

- 通道排查：[通信问题](../19_FAQs/06_autolink.md)
- 命令行全景： [autolink 工具](06_autolink_tools.md)
- 运行阶段：[运行问题](../19_FAQs/04_running.md)
- 监控怎么聚合、急停怎么上锁：[系统域：监控、安全与 OTA](../05_Framework/15_system_domain.md)
