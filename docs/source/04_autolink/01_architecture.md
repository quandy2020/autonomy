# 通信架构

两个进程之间，一条消息走三层：节点声明身份，通道排队与通知，传输层把字节放到对方能读的内存。

## 一次发布

![一次发布的数据流：借出、填充、提交，然后按传输路径落到读者](images/fig_pub_steps.svg)

写端固定四步：

1. `AcquireMessage()` 借出消息。同进程拿到对象指针，共享内存拿到块内偏移。零拷贝改用 `Loan()`。
2. 写者填字段。这一步无锁、无拷贝。
3. `Write(shared_ptr)` 或 `Publish(std::move(loan))` 提交，更新序列号，只通知正在等待的读者。
4. 读者 `Observe()` 取最新帧。最后一个引用释放后，块归还池。

没有订阅者时 `HasReader()` 为假，提交几乎零成本。大包不线性变慢，因为写入即提交，不做序列化。

## 三种传输

模式由部署决定，不由调用点决定：

| 模式 | 条件 | 16 B 单向（RTT/2） | 1 MiB 单向 |
|---|---|---|---|
| INTRA | 同一进程 | 约 3 微秒 | 约 17 微秒 |
| SHM | 同机、不同进程 | 约 8 微秒 | 约 200 微秒 |
| RTPS | 跨主机，需显式编译 | 高于前两者 | 更高 |

数字来自仓库基准：单机、三次取中位。能同进程就同进程；要隔离就跨进程；两条都不满足才开 RTPS，见 [可选 FastDDS（跨机 RTPS）](07_fastdds.md)。

## 发现

没有中心服务器，也没有周期广播。节点启动时加入拓扑，退出时离开。同机节点通过共享事件文件互相看见。

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["节点启动"] --> B["加入拓扑"]
  B --> C["发布"]
  C --> D{"有订阅者？"}
  D -->|是| E["通知订阅者"]
  D -->|否| F["不写"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  class A,C entry
  class B,F process
  class E data
  class D decision
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

跨主机必须显式开 RTPS，不能像 DDS 那样自动发现。

## 线程

| 线程 | 职责 | 注意 |
|---|---|---|
| 执行器 | 分发回调 | 回调阻塞会推迟同节点其他回调 |
| 定时器 | 触发周期任务 | 周期任务不应等待通道 |
| 通道通知 | 唤醒等待者 | 只唤醒已订阅且正在等待的读者 |

控制周期抖动时，先查回调里有没有磁盘写入或大块分配。

## 进程入口

```cpp
autolink::Init("autonomy.planning");
auto node = autolink::CreateNode("planner");
node->Observe();
autolink::Clear();
```

`Init` 幂等。跳过 `Clear` 可能留下共享内存引用，下次启动会看到块被占用。

## 源码位置

| 想看 | 路径 |
|---|---|
| 节点与通道 | `autolink/autolink/node/` |
| 缓冲区与队列 | `autolink/autolink/data/` |
| 传输 | `autolink/autolink/transport/` |
| 拓扑发现 | `autolink/autolink/service_discovery/` |
| 定时器与调度 | `autolink/autolink/timer/`、`scheduler/` |

## 适用边界

| 场景 | 结论 |
|---|---|
| 单机多进程机器人 | 直接用 |
| 大点云与图像 | 走零拷贝路径 |
| 跨主机传通道 | 开 RTPS |
| 多厂商即插即用 | 走 ROS 桥接 |
| 完整 QoS、广域网 | 本栈不覆盖 |

下一步：[节点与通道](02_node_channel.md)。
