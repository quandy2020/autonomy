# 通信架构

**两个进程之间，一条消息要走三层。** 节点层负责声明，通道层负责排队与通知，传输层负责把字节
放进对方能读到的内存。

## 三层结构

![一次发布的数据流：借出、填充、提交，然后按传输路径落到读者](images/fig_pub_steps.svg)

看图的两条线：横向是三层各自的职责边界，纵向是写端四步。四步里只有第三步会碰线程同步，
前两步在写者独占的内存上完成，所以写大包不会因为加锁而线性变慢。

三层各自只做一件事：节点层不关心字节，通道层不关心协议，传输层不关心业务。分层的好处
是替换其中一层不影响另外两层，例如打开 RTPS 不改变任何上层代码。

## 数据流：一次发布

写端的路径固定为四步：

1. `AcquireMessage()` 借出一个消息对象；同进程借到对象指针，共享内存借到块内偏移。
   要连这一次拷贝也省掉时，改用 `Loan()` 借 `LoanedMessage`。
2. 写者填充字段。此阶段没有锁，也没有拷贝。
3. `Write(shared_ptr)` 提交，或零拷贝路径 `Publish(std::move(loan))`：更新序列号，
   只通知正在等待的读者。
4. 读者 `Observe()` 把最新帧搬进 `ObserveQueue`，再用 `GetLatestObserved()` 取出；
   回调模式下由分发线程直接调用回调。最后一个引用释放后，块归还池。

这套顺序解释了两个现象：为什么大包不线性变慢（写入即提交，无序列化），为什么没有订阅者
时几乎零成本（`HasReader()` 为假，提交时无人等待）。

## 传输模式的选择

模式由部署形态决定，不由代码决定：

| 模式 | 触发条件 | 内存语义 | 16 B 单向（RTT/2） | 1 MiB 单向 |
|---|---|---|---|---|
| INTRA | 同一进程 | 传对象句柄，不拷贝 | 约 3 微秒 | 约 17 微秒 |
| SHM | 同机、不同进程 | 写一次，读持引用 | 约 8 微秒 | 约 200 微秒 |
| RTPS | 跨主机，需显式编译开启 | 线上序列化 | 高于前两者 | 更高 |

数字来自仓库基准，条件为单机、三次重复取中位。选型含义：**把进程边界当作部署边界，
把模式选择交给部署**，而不是在每个调用点做判断。

## 拓扑与发现

没有中心服务器，也没有周期广播。节点启动时加入拓扑，退出时离开：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["节点 A 启动"] -->|JoinTheTopology| R["记录角色：读者 / 写者 / 服务"]
  B["节点 B 启动"] -->|订阅拓扑变化| K["得知 A 的存在"]
  R --> K
  A -->|发布| Q{"有订阅者？"}
  Q -->|有| N["只通知当前订阅者"]
  Q -->|无| Z["不做任何写操作"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,B,N entry
  class K,Z process
  class R data
  class Q decision
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

这与 DDS 的发现机制不同：DDS 需要周期性宣告与匹配，规模上去后发现流量本身成为负担。
本实现把「谁知道谁」压到一次加入与一次查询，代价是跨主机场景必须显式开启 RTPS，
不能像 DDS 那样自动发现。

## 线程与执行

节点的回调由执行器分发，模型固定：

| 线程 | 职责 | 注意 |
|---|---|---|
| 执行器线程 | 分发回调 | 回调阻塞会推迟同节点其他回调 |
| 定时器线程 | 触发周期任务 | 周期任务不应等待通道 |
| 通道通知路径 | 唤醒等待者 | 只唤醒已订阅且正在等待的读者 |

回调里做重活是性能问题的主要来源。判定方法：如果控制周期出现抖动，先看是否有回调在
做磁盘写入或大范围内存分配。

## 组件与任务

两层封装把通信细节收进框架：

| 概念 | 作用 | 何时使用 |
|---|---|---|
| 组件 | 带生命周期与配置的节点封装 | 一个域内的主对象 |
| 任务 | 周期性协程式执行单元 | 控制回路、监控循环 |

组件负责「读配置、建通道、起定时器」，任务负责「按周期做一件事」。业务代码通常写在
组件的方法里，由任务或回调触发。

## 初始化与关闭

进程入口的固定顺序：

```cpp
autolink::Init("autonomy.planning");   // 日志 + 运行时
auto node = autolink::CreateNode("planner");
// ... 建通道、注册回调 ...
node->Observe();                        // 进入分发
autolink::Clear();                      // 退出前清理
```

`Init` 可以重复调用而不产生副作用；`Clear` 负责释放在途消息与线程。跳过 `Clear` 的进程
在退出时可能遗留共享内存引用，后续进程启动会看到「块被占用」。

## 源码地图

| 想看 | 路径 |
|---|---|
| 节点与通道实现 | `autolink/autolink/node/` |
| 缓冲区与队列 | `autolink/autolink/data/` |
| 传输实现 | `autolink/autolink/transport/` |
| 拓扑与服务发现 | `autolink/autolink/service_discovery/` |
| 定时器与调度 | `autolink/autolink/timer/`、`scheduler/` |
| 日志 | `autolink/autolink/logger/` |

## 用在哪里，不用在哪里

判断只需一句：通道两端是否在同一台机器上。同机是本栈的主场，跨机与生态对接是它的边界。

| 场景 | 结论 | 原因 |
|---|---|---|
| 单机多进程机器人 | 直接采用 | 共享内存路径短，延迟可预测 |
| 量产裁剪 | 直接采用 | 域级开关，无外部依赖 |
| 传感器高频小包 | 直接采用 | 唤醒路径短，吞吐稳定 |
| 大点云与图像 | 直接采用 | 零拷贝路径与负载解耦 |
| 跨主机传通道 | 开 RTPS 后端 | 见[可选 FastDDS](07_fastdds.md) |
| 多厂商设备即插即用 | 走 ROS 桥接 | 需要标准发现与 IDL |
| 强 QoS 语义、广域网松耦合 | 换其他中间件 | 本栈不实现完整 QoS |
