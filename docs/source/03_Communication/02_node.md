# 节点

节点是通信层的容器：它持有读者、写者、服务、客户端与定时器，并负责把回调分发到执行器。
一个进程通常只有一个主节点；需要隔离时再建第二个，而不是在一个节点里堆满回调。

## 生命周期

节点的四个阶段固定，顺序不能换：

| 阶段 | 调用 | 作用 |
|---|---|---|
| 初始化运行时 | `autolink::Init(name)` | 日志、调度器、拓扑 |
| 创建节点 | `autolink::CreateNode(name, ns)` | 成为拓扑中的一员 |
| 观察数据 | `node->Observe()` | 进入分发，回调开始触发 |
| 清理 | `autolink::Clear()` | 释放通道与线程 |

`Init` 幂等，重复调用不会创建第二套运行时；`Observe` 是阻塞式入口，返回即表示节点已停止。

![节点生命周期与它持有的对象](images/fig_node_life.png)

左侧五步是顺序，右侧五类对象是「声明」这一步展开后的结果。定时器不在节点里创建，
它由 `autolink::Timer` 单独构造、`Start()` 启动，因此不随节点的读者一起被清理。

## 最小可运行节点

```cpp
#include "autolink/autolink.hpp"
#include "automsgs/proto/msgs/geometry_msgs/twist_stamped.pb.h"

int main(int argc, char** argv) {
  autolink::Init("demo");
  auto node = autolink::CreateNode("demo_node");

  auto writer = node->CreateWriter<automsgs::msgs::geometry_msgs::TwistStamped>("/cmd_vel");
  auto reader = node->CreateReader<automsgs::msgs::geometry_msgs::TwistStamped>(
      "/cmd_vel",
      [](const std::shared_ptr<automsgs::msgs::geometry_msgs::TwistStamped>& msg) {
        // 回调在分发线程上运行，保持短小
      });

  node->Observe();
  autolink::Clear();
  return 0;
}
```

编译时需要链接 `autolink` 与 `automsgs`，并让生成的头文件目录在包含路径中。

`/cmd_vel` 的契约是 `TwistStamped`，带采集时间戳与坐标系；控制域与底盘按同一个类型收发。

## 命名

节点名与通道名是拓扑里的唯一标识，规范如下：

| 对象 | 规则 | 例子 |
|---|---|---|
| 节点名 | 小写、可含下划线，进程内唯一 | `planner`、`controller` |
| 命名空间 | 小写，用于分组 | `/autonomy` |
| 通道名 | 以斜杠分层的名词短语 | `/localization/odom` |

通道名一旦被录制、被远端订阅、被监控面板引用，就不能改名。改名等于断开所有既有订阅者，
属于破坏性变更。

## 节点持有什么

| 成员 | 创建方式 | 删除方式 |
|---|---|---|
| 写者 | `CreateWriter<T>(name)` | 随节点销毁 |
| 读者 | `CreateReader<T>(name[, callback])` | `DeleteReader` |
| 服务 | `CreateService<Req, Res>(name, handler)` | 随节点销毁 |
| 客户端 | `CreateClient<Req, Res>(name)` | 随节点销毁 |
| 定时器 | 独立对象，绑定到调度器 | `Stop()` |

读者可以显式删除，因为高频创建与销毁读者是常见模式（例如按需订阅某路传感器）。
其余原语生命周期与节点相同。

## 回调与分发

回调只应做三件事：校验、拷贝必要字段、投递到处理路径。三条约束：

1. 不在回调里做磁盘写入、网络请求或大块内存分配。
2. 不在回调里等待另一个通道，会形成隐式依赖与死锁风险。
3. 不在回调里抛出异常，异常会终止分发线程。

违反第一条的典型症状是控制周期抖动；违反第二条的症状是启动顺序依赖；违反第三条的症状
是进程无日志退出。

## 多节点与多进程

| 场景 | 做法 | 代价 |
|---|---|---|
| 同进程多职责 | 一个节点 + 多个原语 | 回调互相影响 |
| 故障隔离 | 每个域一个进程 | 跨进程走共享内存 |
| 高频小数据 | 同进程 INTRA | 无法独立重启 |

默认部署选择第二种：每个域一个进程、进程内一个主节点。这条规则让「重启控制」不影响
「定位」，代价是一次跨进程的内存语义切换。

## 调试

```bash
autolink node list              # 当前拓扑里的节点
autolink node info planner -a   # 该节点的通道、服务、定时器
```

节点列表为空通常意味着：进程未启动、`Init` 失败、或两个进程使用了不同的运行时配置。
先看进程是否在，再看 `Init` 的返回值。

## 小结

节点的价值是「一处声明、统一分发」：所有原语挂在节点上，回调由执行器统一调度。写法上
遵守三条回调约束，部署上遵守「一域一进程」，其余问题都能在这一层之外解决。

## 延伸阅读

- 运行时结构：[通信架构](01_architecture.md)
- 通道读写：[通道](03_channel.md)
- 命令行：[开发工具章节](../18_Tools/00_guide.md)
