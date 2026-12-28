# 参数与日志

参数管运行期可调的值，日志管事后追查。运行期要改的放参数，改完必须重启的放配置。

## 参数与配置

| 项 | 参数 | 配置 |
|---|---|---|
| 作用域 | 节点内，可远程读写 | 进程启动时加载 |
| 变更时机 | 运行期可改 | 重启生效 |
| 存储 | 节点内存 | `conf/*.pb.txt` |

同一项不要两处都写。运行期写入不回写配置文件，重启后丢失。

## 读写

参数按名字注册。节点本身不持有参数表，没有 `Node::SetParameter`。读写走 `ParameterClient`，服务名由节点名拼出，见 `parameter_service_names.hpp`。

```cpp
autolink::Parameter p("control.max_vel", 1.0);
autolink::ParameterClient client(node, "controller");
client.SetParameter(p);
```

![参数三层来源与远程读写路径](images/fig_parameter_layers.svg)

覆盖顺序：代码默认 → 配置文件 → 运行期写入。

```bash
autolink param list planner
autolink param get planner control.max_vel
autolink param set planner control.max_vel 0.8
```

写入前先读取，确认类型。布尔写 `true` / `false`，不要写 `1` / `0`。写入不做范围校验。

## 参数失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 写入成功但行为不变 | 使用方缓存了旧值 | 每周期读取，或监听变更 |
| 重启后值丢失 | 运行期写入不持久 | 改配置文件 |
| 读到默认值 | 名字拼错 | `param list` 对照 |
| 两个模块读到不同值 | 参数不跨节点共享 | 改配置，或用通道同步 |

## 日志

同步日志用于启动、致命错误、断言，立即写 stderr 与文件。异步日志用于高频运行期信息，入队后由后台线程落盘。

![两路日志的分工与打印纪律](images/fig_log_paths.svg)

```cpp
autolink::Init("autonomy.planning");
autolink::InitLogging("autolink_tool");
```

`Init` 同时初始化 glog 与异步日志。只需要日志的小工具用 `InitLogging`，它是幂等的。

| 项 | 默认 | 覆盖 |
|---|---|---|
| 日志目录 | `$HOME/.autonomy/log` | `GLOG_log_dir` |
| 文件命名 | 含进程名与主机 | glog 生成 |
| 轮转 | 按大小 | glog 参数 |

容器与板端把日志目录改到挂载卷。只改环境变量，不改代码。

| 级别 | 用途 |
|---|---|
| INFO | 状态与关键事件 |
| WARNING | 可恢复异常 |
| ERROR | 功能失败 |
| FATAL | 不可继续，触发退出 |

不要在控制周期内逐帧打印，不要在回调里同步写文件。打印状态变化，不要打印每一帧状态。错误日志带通道名、目标、耗时。

周期性数值走指标，离散事件走日志。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 没有日志文件 | 目录不存在或不可写 | 建目录，检查 `GLOG_log_dir` |
| 日志暴涨 | 周期打印 | 改为状态变化打印 |
| 崩溃前无输出 | 只用了异步日志 | 崩溃路径加同步打印 |
| 容器内看不到日志 | 写到容器内路径 | 挂载日志目录 |

下一步：[定时器与调度](05_timer_scheduler.md)。
