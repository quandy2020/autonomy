# 节点与通道

节点是容器，通道是数据流动的唯一形式。一个进程通常只有一个主节点。

## 生命周期

| 阶段 | 调用 | 作用 |
|---|---|---|
| 初始化 | `autolink::Init(name)` | 日志、调度器、拓扑 |
| 创建节点 | `autolink::CreateNode(name, ns)` | 进入拓扑 |
| 观察 | `node->Observe()` | 回调开始触发 |
| 清理 | `autolink::Clear()` | 释放通道与线程 |

`Init` 幂等。`Observe` 阻塞，返回即表示节点已停止。

![节点生命周期与它持有的对象](images/fig_node_life.svg)

定时器不在节点里创建，由 `autolink::Timer` 单独构造、`Start()` 启动。

## 最小节点

```cpp
#include "autolink/autolink.hpp"
#include <automsgs/msgs/geometry_msgs/twist_stamped.pb.h>

int main(int argc, char** argv) {
  autolink::Init("demo");
  auto node = autolink::CreateNode("demo_node");
  auto writer = node->CreateWriter<automsgs::msgs::geometry_msgs::TwistStamped>("/cmd_vel");
  auto reader = node->CreateReader<automsgs::msgs::geometry_msgs::TwistStamped>(
      "/cmd_vel",
      [](const std::shared_ptr<automsgs::msgs::geometry_msgs::TwistStamped>& msg) {});
  node->Observe();
  autolink::Clear();
  return 0;
}
```

`/cmd_vel` 的类型是 `TwistStamped`。控制域与底盘按同一类型收发。

## 命名

| 对象 | 规则 | 例子 |
|---|---|---|
| 节点名 | 小写、可含下划线，进程内唯一 | `planner` |
| 命名空间 | 小写 | `/autonomy` |
| 通道名 | 斜杠分层的名词短语 | `/localization/odom` |

通道名被录制、远端订阅或监控引用后不能改。改名等于断开既有订阅者。

## 回调纪律

回调只做校验、拷贝必要字段、投递。不要在回调里写盘、发网络、等另一个通道，也不要抛异常。

| 违反 | 症状 |
|---|---|
| 回调里做重活 | 控制周期抖动 |
| 回调里等通道 | 启动顺序依赖 |
| 回调抛异常 | 进程无日志退出 |

## 两种消费模式

| 模式 | 写法 | 语义 | 适用 |
|---|---|---|---|
| 回调 | `CreateReader<T>(name, callback)` | 只留最新一帧 | 控制、感知 |
| 队列 | 读者持有缓冲区，显式取 | 先进先出 | 录制、离线 |

![两种消费模式：回调只留最新一帧，队列按深度排队](images/fig_channel_modes.svg)

## 借出与发布

```cpp
auto msg = writer->AcquireMessage();
msg->set_linear(...);
writer->Write(msg);
```

零拷贝走 `Loan()` / `Publish()`。`Publish()` 只接受 `Loan()` 借出的消息。

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `pending_queue_size` | uint32（`ReaderOption`），1 | 回调读者缓存上限 | 调大只增加内存与延迟 |
| `read_fifo` | bool，false | true 按写入顺序读 | 录制用 false 会跳过中间帧 |

控制回路用默认值。录制、离线分析要提高深度并设 `read_fifo=true`。

## 三种传输

同一段代码，部署形态决定实际路径，共有 3 条：

| 路径 | 条件 | 16 B 单向 |
|---|---|---|
| INTRA | 同进程 | 约 3 微秒 |
| SHM | 同机跨进程 | 约 8 微秒 |
| RTPS | 跨主机 | 取决于网络 |

## 使用指南

```bash
autolink node list
autolink node info planner -a
autolink channel list -v
autolink channel info /localization/odom
autolink channel echo /localization/odom
autolink channel hz /localization/odom
```

`channel list` 首行是 `The number of channels is: NN`。节点列表为空时，先看进程是否在，再看 `Init` 是否成功。

写者可用 `HasReader()` 判断有没有订阅者。可视化未连接时，感知可以跳过渲染后处理。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 有通道但无数据 | 写者未发布 | 查写者分支与 `HasReader` |
| `hz` 明显偏低 | 发布端被计算拖慢 | 把重活移出回调 |
| 订阅端偶发丢帧 | 队列深度不足 | 提高 `pending_queue_size` |
| 跨进程收不到 | 共享内存配置不一致 | 统一运行时配置，检查 `/dev/shm` |
| 改名后订阅断链 | 通道名变更 | 同步更新订阅方 |

下一步：[服务与动作](03_service_action.md)。
