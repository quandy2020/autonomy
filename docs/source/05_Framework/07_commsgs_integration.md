# 消息集成

框架与消息定义的接缝只有三处：模块自己的配置 proto、通道上的消息类型、以及两者之间的转换。
本页说明这三处的约定，并把「时间戳」这条最容易出错的链路单独拆开——它在框架内要换三次表示。

## 问题与适用场景

同一份数据在三个地方出现：配置里（描述进程如何运行）、通道上（描述数据长什么样）、算法内部
（高效可算的结构）。三者用同一套 proto 会导致配置里出现运行时数据、升级时无法区分；用三套互不
相通的结构又会写三份转换。仓库的做法是：配置与消息各自独立定义，转换函数就近放在消费方。

| 接缝 | 位置 | 定义方 |
|---|---|---|
| 配置 proto | `autonomy/<模块>/proto` | 模块自己 |
| 通道消息 | `automsgs/proto/msgs` | 消息仓库统一 |
| 转换函数 | 消费方模块内，如 `control/utils/conversions.hpp` | 消费方 |

第三处「就近放」是刻意的：`twist2Dto3D` 与 `twist3Dto2D` 放在 control 里，因为只有控制器需要在这
两种表示之间来回换。放进 automsgs 会让消息仓库依赖具体模块的语义。

## 时间戳的三次表示

![时间基的三次换算](images/fig_time_bases.png)

这是跨模块协作里最隐蔽的一处，值得单独记住：

| 层 | 类型 | 单位与纪元 |
|---|---|---|
| proto | `builtin_interfaces/Time` | `int32 sec` + `uint32 nanosec`，Unix 纪元 |
| 传感器层 | `common::Time` | 100 ns 一个 tick，UTS 纪元（0001-01-01） |
| 算法 | `common::Duration` | 同一时钟的时长，可直接相减 |

换算分两步，顺序不能反：

$$
t_{\text{ns}}=\text{sec}\times10^{9}+\text{nanosec}\qquad
\text{（uint64）}
$$

$$
t_{\text{ticks}}=\frac{t_{\text{ns}}+D_{\text{uts}}\times86400\times10^{9}}{100}\qquad
D_{\text{uts}}=719162\ \text{天}
$$

$D_{\text{uts}}$ 就是 `kUtsEpochOffsetFromUnixEpochInSeconds`，等于 0001-01-01 到 1970-01-01 的
天数。`sensor::TimeFromHeader()` 正是按这个顺序做的：先 `TimeToNanoseconds()`，再
`duration_cast<common::Duration>` 加偏移。

反过来（内部 → 消息）必须减掉偏移再拆秒与纳秒。少做这一步的表现很典型：时间戳落到公元 1 年，
所有「消息年龄」计算变成 $1.9\times10^{12}$ 秒量级，超时判断全部触发。

## 配置 proto 的写法

三条约定：

| 约定 | 原因 |
|---|---|
| 字段只增不删 | 旧配置必须仍能解析 |
| 删除时 `reserved` 编号 | 避免复用导致错位 |
| 默认值即安全值 | 缺字段时不产生危险行为 |

第三条在配置类消息里尤其重要，仓库用 `optional` 实现：`SchedulerOptions.allow_preemption` 未设置
时按「允许抢占」处理，显式 false 才关闭；`NavigateOptions` 的五个字段全 `optional`，未设表示
「用实现默认」。若用普通标量，`0` 会同时表示「设为零」与「没填」。

## 通道消息的写法

通道上的负载是序列化的 protobuf。写者借出内存直接填，读者解码成 `ProtoT`：

```cpp
// 写侧：借出 → 填充 → 提交
auto msg = writer->AcquireMessage();
msg->mutable_header()->set_frame_id("map");
writer->Publish(std::move(msg));

// 读侧：模板化订阅，收到即已解码
node->CreateReader<nav_msgs::Path>("/plan", [](const std::shared_ptr<nav_msgs::Path>& path) {
  // path 已经是 ProtoT
});
```

| 规则 | 说明 |
|---|---|
| 复用而不是新建 | 同义数据用同一消息，避免客户端写多套转换 |
| 几何数据必带 `header` | 没有时间戳无法对齐，没有 `frame_id` 无法变换 |
| 单位固定在字段名或注释 | 避免米与毫米混用 |

## 二进制与字节序

地图文件、离线数据这类裸二进制走 `common/endian.hpp`：

| 函数 | 用途 |
|---|---|
| `IsLittleEndian()` | 运行时判定主机字节序 |
| `LittleEndianToNative<T>` / `NativeToLittleEndian<T>` | 单值转换 |
| `ReadBinaryLittleEndian` / `WriteBinaryLittleEndian` | 流式读写，含 `vector<T>` 重载 |

约定是「文件一律小端」。跨架构（x86 采集、ARM 板端读取）时如果漏了转换，表现不是崩溃而是数值
离谱——浮点字节序颠倒会得到 $10^{-38}$ 量级的数，整型则是完全不同的值。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[模块配置 pb.txt] -->|LoadModuleConf| B[ProtoOptions]
  B --> C[Server 构造]
  C -->|Writer<ProtoT>| D[autolink 通道]
  D -->|Reader<ProtoT>| E[下游模块]
  E -->|TimeFromHeader| F[common::Time]
  F --> G[算法]
  G -->|ToNanoseconds| H[回写消息]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class C,E,F,G process
  class A,B,H data
  class D external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

配置这条路只在启动时走一次；通道这条路每帧都走，因此每次都要付「序列化 + 时间换算」的代价——
这也是为什么大负载通道更依赖共享内存路径。

## 常量

这一层没有可调参数，但有三处常量会影响正确性：

| 常量 | 值 | 位置 |
|---|---|---|
| `kUtsEpochOffsetFromUnixEpochInSeconds` | 719162 天 | `common/time.hpp` |
| tick 周期 | 100 ns | `UniversalTimeScaleClock` |
| 文件字节序 | 小端 | `endian.hpp` 全体函数 |

## 使用指南

收到带 `header` 的消息，先统一换成内部时间再比较：

```cpp
const auto t = sensor::TimeFromHeader(msg.header());   // proto → common::Time
if (now - t > common::FromSeconds(0.5)) { /* 过期 */ }
```

写回消息时走反向路径，不要手写 `sec/nanosec`：

```cpp
const auto ns = automsgs::msgs::builtin_interfaces::TimeToNanoseconds(t);
// 或直接用 msgs/time_utils.hpp 的 MakeTime / TimeFromNanoseconds
```

验证时间是否正确，看「消息年龄」而不是看绝对值：`now - t` 应该落在毫秒到秒之间。若出现十亿秒
量级的数，基本可以断定少减了 UTS 偏移，或把纳秒当成了微秒。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 消息年龄 $10^{12}$ 秒 | 内部 → proto 时没减 UTS 偏移 | 用 `TimeToNanoseconds` 而非手算 |
| 时间戳倒退 | 用了采集后的处理时刻 | 一律用采集时刻 |
| 时间戳重复 | 浮点秒转纳秒丢精度 | 全程整数 |
| 地图在 ARM 上数值离谱 | 字节序未转换 | 用 `ReadBinaryLittleEndian` |
| 配置里写 0 变成「关闭」 | 用普通标量而非 `optional` | 改 `optional`，或改用 `reserved` 语义 |
| `Twist2D` 与 `Twist` 混用 | 两者字段不同（`theta` vs `angular.z`） | 用 `twist2Dto3D` 显式转换 |

最后一行值得展开：`geometry_msgs/Twist2D` 是 `float x/y/theta`，`Twist` 是两条 `Vector3`（`double`）。
直接把一个塞进另一个字段不会报错，只会得到零值——控制端看到「指令恒为 0」。

## 小结

三处接缝：配置 proto、通道消息、就近转换。时间戳是这条链上最容易错的一环——proto 用 sec+nanosec，
内部用 100 ns tick 的 UTS 时钟，换向时必须加/减 719162 天。二进制文件一律小端。配置用 `optional`
区分「零」与「未设置」。

## 延伸阅读

- 消息与版本的编码规则：[消息模型](../14_Commsgs/03_schema.md)
- 通道的三种传输路径：[通道](../03_Communication/03_channel.md)
- 插件如何消费配置：[插件系统](06_plugin_system.md)
- 模块装配顺序：[模块 Server](05_module_servers.md)

接下来读：[传感器、载具与语音](08_sensor_vehicle_audio.md)。
