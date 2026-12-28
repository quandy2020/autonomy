# 启动、组件与插件

启动编排拉起进程，组件把原语收进一个类，插件让实现可以替换。

## 启动文件

根节点固定为 `<autolink>`，每项是一个 `<module>`。`type=binary` 执行 `process_name`；不写 `type` 则按 library 处理，由 mainboard 加载 `dag_conf`。

```xml
<autolink>
  <module>
    <name>planning</name>
    <type>binary</type>
    <process_name>autonomy.planning --conf=autonomy.pb.txt</process_name>
    <exception_handler>respawn</exception_handler>
    <respawn_limit>3</respawn_limit>
  </module>
  <module>
    <name>chassis_l1w</name>
    <dag_conf>chassis_l1w.dag</dag_conf>
  </module>
</autolink>
```

![模块的两种写法与可写字段](images/fig_launch_anatomy.svg)

启动器按 XML 顺序 `fork/exec`，不等前一个就绪。模块启动时不能假设上游已经在跑。

短名 `autonomy.launch` 会在 `AUTOLINK_LAUNCH_PATH` 里查找。相对路径以工作目录为基准，启动前要在仓库根。

```bash
export AUTONOMY_BUILD_DIR="$PWD/build/release"
source scripts/setup_environment.bash
autolink launch start autonomy.launch
autolink launch list
autolink node list
autolink launch stop
```

`launch list` 应列出刚启动的主进程。`node list` 应出现 `autonomy.monitor`、`autonomy.planning`。只出现前者而节点为空，是子进程秒退：把 `process_name` 单独跑一次，看第一条错误日志。

![子进程退出后的四种分支](images/fig_launch_guard.svg)

`respawn_limit` 用完后只记账不重启。`handler=exit` 会停掉整组。停止时子进程先收 SIGTERM，3 秒内没退出再 SIGKILL。不要直接 `kill`。

系统级 `autonomy.launch` 已包含单域进程，再单独起单域会重复。

## 启动失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 进程立刻退出 | 配置缺失 | 检查 `--conf` 与 `AUTONOMY_CONFIG_DIR` |
| 同一域起两份 | 同时起了系统级与单域文件 | 只留一个入口 |
| 命令找不到 | 未 source | 重新 source |
| already running，退出码 75 | 同一启动文件已在跑 | `launch list` 后 `launch stop` |
| 反复 respawn | 子进程秒退 | 单独跑 `autonomy.<domain> --conf=...` |
| 起了一半就停 | 某模块写了 `handler=exit` | 改成 `respawn`，或修该模块 |

## 组件

组件是带生命周期与配置的节点。一次性脚本用节点，业务域用组件。

| 阶段 | 回调 | 该做什么 |
|---|---|---|
| 构造 | 无 | 只初始化成员 |
| 注入 | `Initialize(config)` | 框架按 `readers` 建读者 |
| 初始化 | `Init()` | 读 `.pb.txt`，建服务与定时器 |
| 关闭 | `Shutdown()` | 停定时器、释放资源 |

![组件的四个阶段与配置字段](images/fig_component_life.svg)

模板参数个数必须等于 `readers` 条数。`Init()` 返回假时进程退出。不要抛异常。

| 字段 | 作用 |
|---|---|
| `name` | 组件名 |
| `config_file_path` | 该组件的 protobuf 配置 |
| `flag_file_path` | gflags 文件，可空 |
| `readers` | 每条含 `channel`、`qos_profile`、`pending_queue_size` |

```bash
autolink node info planner -a
```

初始化失败时，先对配置键名，再查依赖通道。

## 插件

```cpp
AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(NavfnPlanner, PlannerPlugin);
```

配置里的实现名必须与派生类名逐字一致。改名等于破坏配置兼容。

![插件四阶段与两条硬约束](images/fig_plugin_life.svg)

```text
planner_plugin: "navfn"
controller_plugin: "mppi"
```

换算法改配置并重启。插件与主程序必须同一编译器、同一标准库、同一第三方库版本。

加载失败三类原因：库不在搜索路径、名字与注册名不一致、ABI 不匹配。前两类有报错，第三类表现为加载即崩溃。

下一步：[可选 FastDDS（跨机 RTPS）](07_fastdds.md)。
