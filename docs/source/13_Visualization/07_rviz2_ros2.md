# RViz2 与 ROS 2

RViz2 是 ROS 2 生态的可视化工具。本栈不依赖 ROS，所以只有在「已经引入 ROS」时才考虑它。
这一页要回答一个具体问题：**能不能让 RViz2 直接订阅 autolink 的通道？**

![四条可视化路径与各自的门槛](images/fig_viz_paths.png)

第四行是这一页的主题。前三行是栈内自带的路径，最右一列写的是每条路真正的门槛——RViz2 那条
是「再转一层」，不是「改个名字」。

## 为什么不能直接订阅

autolink 确实有 RTPS 通道（跨主机时启用），但它发的不是 ROS IDL 消息：

| 层 | 实际内容 |
|---|---|
| 传输 | Fast DDS，topic 名等于通道名 |
| 线上类型 | `UnderlayMessage`（FastCDR 可序列化的包装类） |
| 业务字节 | 包装里的 `data()`，即 protobuf 序列化结果 |

`UnderlayMessage` 是 autolink 自己的类型，字段只有时间戳、序号与一段字节。RViz2 的显示插件
按 ROS 类型名（`sensor_msgs/msg/LaserScan` 之类）匹配 topic，两者对不上：即使 topic 同名，
RViz2 也不会把它当成 `LaserScan` 来画。

要接 RViz2，必须有一个转换器：反序列化 protobuf、填进对应的 ROS 消息、再以 ROS 类型发布。
本仓库里与 ROS 2 相关的可执行目标只有 `autolink/benchmark/ros2/ros2_bench`，它是基准测试程序，
不是通用话题桥。

## 前置条件

| 条件 | 说明 | 有没有现成实现 |
|---|---|---|
| ROS 2 环境 | 已安装并 source | 本栈不含 |
| 转换器 | protobuf → ROS IDL 并重新发布 | 需自行编写 |
| 消息映射 | 字段级对应，含时间戳与坐标系 | 需自行维护 |
| TF 对齐 | `map`/`odom`/`base_link` 与 ROS TF2 树一致 | 需自行发布 |

四者缺一，RViz2 打开也看不到数据。「装好 RViz2 就能看」不成立。

## 转换器要处理的三件事

| 项 | 本栈 | ROS 2 | 转换要点 |
|---|---|---|---|
| 传输 | autolink 通道 | DDS 话题 | 名字可以照抄，类型必须换 |
| 消息 | protobuf | ROS IDL | 字段逐一映射，队列与数组要重建 |
| 坐标系 | 自有变换树 | TF2 | `frame_id` 字符串要与 TF2 树严格一致 |

第三项最容易被忽略：转换器把点云发到 ROS 了、`frame_id` 写的是 `map`，但 TF2 树里没有
`map → base_link`，RViz2 就把点云丢在原点。看起来像「数据错」，实际是「变换缺」。

## 何时值得

| 场景 | 结论 | 理由 |
|---|---|---|
| 复用 ROS 生态里的专用插件 | 值得 | 那些插件没有替代品 |
| 与 ROS 团队协作 | 值得 | 对方熟悉 RViz2 的操作 |
| 纯本栈开发调试 | 不值得 | 多一层转换，多一处误差来源 |
| 性能验证 | 不值得 | 转换开销会污染测量 |

## 建议流程

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["autoviz 确认真值"] --> B["转换器"]
  B --> C["RViz2 对照"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B process
  class A,C external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

先用 autoviz 看一遍：数据本身对不对。再看 RViz2：转换对不对。两边一致说明链路可信；不一致时
问题一定在转换器或 TF，不在感知与规划。这比直接在 RViz2 里猜要快得多。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 话题列表里有，显示不出来 | 类型不匹配 | 确认发布时用的是 ROS 类型 |
| 点云堆在原点 | `frame_id` 不在 TF2 树里 | 补变换或改 `frame_id` |
| 整体偏移一个安装位移 | 外参没带过去 | 转换时应用相机/雷达外参 |
| 时间戳导致显示闪烁 | 用了处理时刻 | 用采集时刻 |
| 数据延迟越来越大 | 转换器无界队列 | 只保留最新一帧 |

第五条与 autoviz 的队列深度是同一个道理：可视化只需要最新样本，积压只会变成延迟。

## 小结

RViz2 不能直接订阅 autolink：RTPS 上跑的是 `UnderlayMessage`，不是 ROS IDL。要接就得写转换器，
并同时解决消息映射与 TF 对齐。先用 autoviz 确认真值，再用 RViz2 对照，是区分「数据错」与
「转换错」最快的办法。

## 延伸阅读

- 栈内可视化： [autoviz](08_autoviz.md)
- 远程查看：[Foxglove 远程可视化](06_foxglove.md)
- 通道与传输：[通信架构](../03_Communication/01_architecture.md)
