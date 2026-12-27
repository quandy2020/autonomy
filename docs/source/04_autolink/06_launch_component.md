# 启动、组件与插件

启动编排拉起进程，组件把原语收进一个类，插件让实现可以替换。三者同属装配面。

单个进程能跑起来，不代表一套系统能跑起来。启动编排负责三件事：起哪些进程、按什么顺序、
共享哪些配置。本页说明启动文件的结构与运行方式。

## 启动编排

### 启动文件

启动文件是声明式清单，根节点固定为 `<autolink>`，每项是一个 `<module>`。文件不含逻辑，
启动器按顺序读、按顺序拉起。

```xml
<autolink>
  <environment>
    <AUTOLINK_DAG_PATH>/opt/autodriver/dag</AUTOLINK_DAG_PATH>
  </environment>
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

两个 `module` 演示了两种写法：`type=binary` 直接执行 `process_name` 这条命令行（按空白
切成 argv，可换行）；不写 `type` 则按 `library` 处理，由 mainboard 加载 `dag_conf` 指定的
DAG，`plugin` 追加 `--plugin`、`sched_name` 追加 `-s`。`<environment>` 下的每个子节点是
一个环境变量，在拉起任何模块之前写入本进程环境。

![模块的两种写法与可写字段](images/fig_launch_anatomy.svg)

看右下两张卡：同一份 XML 里可以混用两种写法。binary 适合已经能独立启动的域进程，
library 适合「一个进程装多个组件」的场合，底盘驱动就是用 DAG 把传感器与底盘组件装进
同一个 mainboard。

### 运行方式

```bash
autolink launch start autonomy/system/launch/autonomy.launch
autolink launch start autonomy/system/launch/task.launch
autolink launch stop  autonomy/system/launch/task.launch
```

三种动作同属一个入口：`start` 前台起、`list` 看当前在跑哪几个、`stop` 让它们按序退出。
调试时前台看输出，交付时交给 systemd 或容器 entrypoint 托管。

### 分层组织

仓库的启动文件按层组织，与架构一致：

| 层 | 启动文件 | 包含 |
|---|---|---|
| 系统 | `system/launch/autonomy.launch` | 监控、定位、感知、控制、规划、任务、桥接 |
| 单域 | `planning/launch/planning.launch` | 只起规划进程 |
| 场景 | `examples/*.launch` | 导航、跟随、遥操、建图 |

层之间是包含关系，不是并列关系。系统级文件已经包含单域进程，再单独起单域会重复。
启动器按文件名解析，找不到时依次在 `AUTOLINK_LAUNCH_PATH`（冒号分隔）里查，所以短名
`autonomy.launch` 与带路径的写法都能用。

### 启动顺序

顺序就是 XML 里 `module` 的出现顺序。启动器逐个 `fork/exec`，不等前一个就绪，也没有
`after` 之类的依赖声明。`autonomy.launch` 把 monitor 写在最前，只是为了让监控先看到
后面的进程，不构成任何等待。

这对模块提出一个要求：**启动时不能假设上游已经在跑**。定位、规划在通道没有数据时应
停在等待状态，而不是退出；任务收到目标后要能容忍「位姿还没到」，否则会在开机头几秒
报出一串看不懂的失败。

### 配置与环境

进程的配置由 `process_name` 里的 `--conf=<文件>` 指定，文件相对运行时工作目录解析，
因此启动前要在仓库根，或显式给出绝对路径。启动文件只指定文件路径，不内联参数值——
内联会让同一份配置出现两份来源。

工作目录与环境变量必须在启动前就绪：

```bash
export AUTONOMY_BUILD_DIR="$PWD/build/release"
export AUTONOMY_CONFIG_DIR="$HOME/.autonomy/config"
source scripts/setup_environment.bash
```

启动文件里的相对路径以工作目录为基准，因此必须在仓库根执行，或显式给出绝对路径。

### 验证

```bash
autolink launch list
autolink node list
```

第一条应列出刚启动的那份 launch 主进程；第二条应出现 `autonomy.monitor`、
`autonomy.planning`、`autonomy.control` 这类节点名。两条都对，说明启动器与子进程都进了
拓扑。

只出现第一条而 `node list` 为空，是子进程秒退：把该模块的 `process_name` 单独复制出来
跑一次（补上 `--conf`），看它打的第一条错误。这一步能在十秒内区分「配置错」与「启动器
错」。

### 进程退出之后

每个 `module` 可以声明退出后的处理方式，启动器的判断顺序是固定的：

![子进程退出后的四种分支](images/fig_launch_guard.svg)

四支里只有第二支会重启。`respawn_limit` 是累计次数，用完就落到最后一支：只记账不重启；
等全部子进程都退出，启动器自己退出。`handler=exit` 是唯一会主动停掉整组的方式，适合
「一个模块死了就不该继续跑」的场景。

### 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 进程立刻退出 | 配置文件缺失 | 检查 `conf` 路径与 `AUTONOMY_CONFIG_DIR` |
| 同一域起两份 | 同时起了系统级与单域文件 | 只保留一个入口 |
| 命令找不到 | 未 source 或 `PATH` 不含产物 | 重新 source |
| 提示 already running，退出码 75 | 同一启动文件已有一份在跑 | `autolink launch list` 查主进程，或换另一个启动文件 |
| 起来后立刻又消失，反复刷 respawn | 缺 `conf` 或 DAG，子进程秒退 | 单独跑 `autonomy.<domain> --conf=...` 看第一条错误 |
| 起了一半就停 | 某个模块写了 `handler=exit` | 改成 `respawn`，或修掉那个模块 |

### 部署时的差异

启动器只有一个：`autolink launch`。CMake 与 Bazel 两种构建产出同一个 `autolink`，
子命令列表也相同，不存在按构建体系切换命令的情形。

| 场景 | 入口 | 日志 |
|---|---|---|
| 开发调试 | autolink launch start | 启动器日志打 stderr，子进程各自落盘 |
| 交付运行 | 同上，交给 systemd 或容器 entrypoint | 同上，另加日志轮转 |
| 仿真联调 | `sim_fullstack.launch` | 终端与文件并用 |

停止用 autolink launch stop：不给文件时按进程名清理，给了只停匹配的那一份。子进程
先收 SIGTERM，3 秒内没退出再 SIGKILL。仿真与真机使用同一套启动结构，差异只在定位
后端与驱动进程，见仿真章节。

组件是「带生命周期与配置的节点」：它把通道、服务、定时器的创建收进一个类，由框架按配置
实例化。业务域的主对象通常是组件，而不是裸节点。

## 组件

### 与节点的关系

| 项 | 节点 | 组件 |
|---|---|---|
| 职责 | 持有原语，分发回调 | 读配置、建原语、组织业务 |
| 生命周期 | 手动创建与销毁 | 框架按配置加载 |
| 配置 | 由代码传入 | 由配置文件注入 |
| 复用 | 进程内 | 可被多个进程加载 |

判断标准：一次性脚本用节点，业务域用组件。组件多出来的是「配置驱动」与「统一生命周期」。

### 组件的生命周期

| 阶段 | 回调 | 该做什么 |
|---|---|---|
| 构造 | 无 | 只初始化成员，不访问外部 |
| 注入 | `Initialize(config)` | 框架调用；按 `readers` 建读者，把 `Process` 挂到回调上 |
| 初始化 | `Init()` | 业务实现；读自己的 `.pb.txt`，建服务与定时器 |
| 运行 | 回调与定时器 | 处理数据 |
| 关闭 | `Shutdown()` | 停止定时器、释放资源 |

构造里访问外部资源是常见错误：此时配置尚未注入，日志可能也未初始化。`Initialize` 与
`Init` 的分工是固定的——前者是框架搭骨架，后者是业务补内容；把建服务写到 `Initialize`
里会在骨架阶段就依赖业务配置文件，容易拿到空指针。

![组件的四个阶段与配置字段](images/fig_component_life.svg)

右侧上半是框架传进来的东西：`name`、`config_file_path`、`flag_file_path`、`readers`。
读者不是组件自己建的，是框架按 `readers` 的顺序建好、再把 `Process` 挂上去的——所以
模板参数个数必须等于 `readers` 的条数。

### 配置注入

`ComponentConfig` 只有四个字段，全部是字符串或字符串列表：

| 字段 | 类型 | 作用 |
|---|---|---|
| `name` | string | 组件名，日志与进程标识里用 |
| `config_file_path` | string | 该组件自己的 protobuf 配置 |
| `flag_file_path` | string | gflags 文件，可空 |
| `readers` | repeated ReaderOption | 每条含 `channel`、`qos_profile`、`pending_queue_size` |

真正的业务参数在 `config_file_path` 指向的 `.pb.txt` 里，由组件在 `Init()` 里读。
这样拆成两层的好处是：通道拓扑由 DAG 描述，参数由配置文件描述，两者可以独立改。
配置缺失时的行为应当是「启动失败并打印缺哪个键」，而不是静默使用默认值。静默降级会让
配置错误延迟到运行时才暴露。

### 初始化失败的语义

`Init()` 返回布尔值，框架据此决定是否继续：

| 返回值 | 含义 | 框架行为 |
|---|---|---|
| 真 | 初始化完成 | 注册到拓扑 |
| 假 | 缺依赖或缺配置 | 记录错误并退出该进程 |

不要让 `Init()` 抛异常：异常会绕过清理路径，留下未释放的通道。返回失败让框架按统一
顺序回收。

### 组件的边界

| 应该做 | 不应该做 |
|---|---|
| 组织本域的通道与服务 | 直接调用其他域的私有函数 |
| 读取本域配置 | 修改全局单例 |
| 暴露少量查询接口 | 承担多个域的职责 |

第二条是架构约束的落点：域间只能通过通道交互，组件不持有其他域的对象。违反时会得到
「单域可替换」能力的丧失，而这一能力是回放与故障隔离的前提。

### 组件的调试

```bash
autolink node info planner -a     # 组件注册的通道、服务与定时器
```

组件初始化失败时，先看配置键名是否与代码一致，再看依赖的通道是否已就绪。两者都不是，
再怀疑实现本身。

插件让算法可以在不改主程序的前提下替换：规划器、控制器、代价地图层、检测后端都以插件
形式接入。理解插件要抓住三点——注册、选择、生命周期。

## 插件

### 注册

插件由一个名字标识，编译进共享库并在加载时注册。注册信息包括名称、类型与工厂函数。

```cpp
// 注册键就是派生类名（宏内部对 #Derived 取字符串），基类是接口
AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(NavfnPlanner, PlannerPlugin);
```

配置里写的实现名必须与派生类名逐字一致：宏把 `#Derived` 与 `#Base` 一起登记进注册表，
查表时按这两个字符串匹配。改名等于破坏配置兼容性，语义变化时新增类，而不是复用旧名字。

![插件四阶段与两条硬约束](images/fig_plugin_life.svg)

四阶段的分界线在「初始化」：注册与选择只决定谁来干活，初始化才拿到配置。资源分配放进
构造函数会拿不到配置——构造发生在加载期，配置是在初始化时才传进来的。

### 选择

选择发生在配置层，代码里不写 `if` 分支：

```text
planner_plugin: "navfn"
controller_plugin: "mppi"
```

| 层 | 决定什么 | 变更成本 |
|---|---|---|
| 配置 | 用哪个插件 | 改一行，重启进程 |
| 代码 | 插件接口 | 重新编译 |

这条分离让「换算法」成为部署决策。同一份二进制可以在不同机器人上加载不同插件，只要
插件库随包分发。

### 插件的生命周期

| 阶段 | 时机 | 责任 |
|---|---|---|
| 加载 | 进程启动或按需 | 框架负责 |
| 初始化 | 传入配置后 | 插件读取参数、分配资源 |
| 运行 | 每次调用 | 插件完成计算，不修改全局状态 |
| 销毁 | 进程退出或卸载 | 插件释放资源 |

初始化失败必须返回失败而不是抛异常：框架据此决定是否降级或退出。抛异常会让进程在
加载阶段无日志终止。

### 接口约定

| 约定 | 说明 |
|---|---|
| 不持有框架对象 | 只依赖传入的参数与数据 |
| 无全局可变状态 | 同一插件可能被多个实例加载 |
| 输入只读 | 修改输入会导致上游数据被污染 |
| 输出显式 | 返回结构而不是写入共享变量 |

第二条尤其重要：插件库是单例的，实例可能不止一个。用静态变量缓存状态会在多实例场景
下互相覆盖。

### ABI 与分发

插件是共享库，ABI 由编译器与标准库决定：

| 约束 | 违反后果 |
|---|---|
| 插件与主程序同一编译器版本 | 符号解析失败 |
| 同一 C++ 标准库 | 字符串与容器布局不一致导致崩溃 |
| 同一第三方库版本 | 跨库传递对象时析构错位 |

因此插件必须与主程序一起构建、一起分发，不能混用不同批次编译的插件。

### 插件的调试

```bash
autolink node info planner -a      # 查看已加载插件
```

插件加载失败通常有三类原因：库不在搜索路径、名字与注册名不一致、ABI 不匹配。前两类
有明确报错，第三类表现为加载即崩溃。
