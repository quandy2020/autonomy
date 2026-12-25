# 坐标变换（transform 域）

机器人的每个观测都要回答两个问题：**这是几点的**、**在哪个坐标系**。`transform` 域管第二件事——
维护坐标树、提供查询、把静态外参写进树里。它约 4200 行，是十四个域里唯一没有独立章节的一个，
本页补上。

![坐标链与 lookupTransform 的四个分支](images/fig_transform_tree.png)

左图是一条典型的链：前两段（`map → odom → base_footprint`）由定位与里程计每帧写，后几段由静态表
一次写死。右侧是查询的四个分支——**同一份代码要处理四种时间语义**，这是它比「查个矩阵」复杂的地方。

## 两条通道

| 通道 | 内容 | 谁发 |
|---|---|---|
| `/tf` | 动态变换，每帧追加 | 定位（`map→odom`）、里程计（`odom→base`）、仿真 |
| `/tf_static` | 静态外参 | `static_transform_publisher` |

两条通道名写在 `transform_topics.hpp` 里（`kTfTopic` / `kTfStaticTopic`），消费方按常量引用，不写字面量。
`Buffer` 收到任一条后，按 `child_frame_id` 建边——同一个 `child` 再写一次就是更新。

:::{warning}
**静态表里同一个 `child` 写两次不会报错。** 后写的覆盖前者；手工改外参时保留旧条目，会得到一个
「看起来改了但没生效」的树。
:::

## 配置只有一项

`TransformOptions` 的字段只有 `extrinsic_file`：

| 取值 | 行为 |
|---|---|
| 空（缺省） | 用 `autonomy/transform/conf/static_transform.yaml` |
| 绝对路径 / `conf/` 下的文件名 | 用指定文件 |

外参表本身是 YAML，每条含 `name`、`enabled`、`frame_id`、`child_frame_id`、`translation`（x/y/z）、
`rotation`（四元数 x/y/z/w）。默认表里有五项：

| name | 含义 |
|---|---|
| `base_footprint_to_base_link` | 单位变换（两者重合） |
| `realsense435i` | 前视 D435i，`0.3, 0, 0.1` |
| `realsense455` | 另一颗 RealSense |
| `imu` | IMU 安装位姿 |
| `laser` | 雷达安装位姿 |

`enabled: false` 的条目会被跳过，这是关掉某个传感器的快捷方式，不必删条目。

## 查询的四个分支

`Buffer::lookupTransform` 不是简单转发给 `tf2::BufferCore`：

| 分支 | 行为 |
|---|---|
| `target == source` | 直接返回单位变换，不查树 |
| `canTransform` 在超时内为假 | 抛 `tf2::TimeoutException` |
| 时间戳在未来（外推失败） | 把 stamp 归零，改用最新可用变换 |
| 其余 | 按给定 stamp 精确查询 |

第三个分支最需要记住：**查不到未来时会退到最新**，而不是报错。好处是不会因为差几毫秒就整帧丢弃，
代价是拿到的是一个「略旧」的变换——调用方如果不检查时间戳，就无法察觉。

`canTransform` 有两个重载（单时间戳、双时间戳加 `fixed_frame`），都接受 `timeout`。超时值不是全局的，
由每个调用方自己给。

## 两种「容差」，别混用

| 使用者 | 值 | 含义 |
|---|---|---|
| 代价地图障碍层 | 0.3 s（`transform_tolerance_`） | 查变换时**愿意等多久** |
| Atlas 定位 | 100 ms（`kMaximumTransformAgeNanoseconds`） | 两个时间戳**算不算同一时刻** |

前者是等待预算，后者是一致性判据。把等待时间当成一致性阈值，会得到「等到了，但用的是旧变换」——
位姿看起来在动，点云却对不上。

## 谁在写，谁在读

| 角色 | 典型实现 |
|---|---|
| 写 | 定位发 `map→odom`；里程计融合或仿真发 `odom→base_footprint`；`static_transform_publisher` 发静态段 |
| 读 | 障碍层（雷达 → 地图）、感知（光心 → 机体）、可视化（任意帧 → `fixed_frame`）、Atlas（校验 `odom` 与变换的时间戳是否一致） |

读侧从不假设树是完整的：查不到就按自己的策略处理——跳过本帧、等待、或用最新值。

## 最小代码示例

`Buffer` 是进程级单例（`DECLARE_SINGLETON(Buffer)`），构造函数私有；通过 `Instance()` 取指针，
不依赖节点：

```cpp
#include "autonomy/transform/buffer.hpp"
#include <automsgs/msgs/builtin_interfaces/time.pb.h>

int main() {
  auto* buffer = autonomy::transform::Buffer::Instance();
  buffer->Init();

  automsgs::msgs::builtin_interfaces::Time stamp;   // 0 表示取最新
  std::string err;
  if (!buffer->canTransform("map", "base_footprint", stamp, 0.1f, &err)) {
    // 链断裂或超时：err 里是原因
  }

  auto tf = buffer->lookupTransform("map", "base_footprint", stamp, 0.1f);
  return 0;
}
```

`timeout_second` 是等待预算，不是一致性阈值；调用方按需传，默认 0.01 s。
拿到的 `TransformStamped` 里的时间戳要自己核，未来时间会被回退到最新。
单例意味着同进程所有消费者共享同一棵树：`clear()` 会同时清掉别人正在用的变换。

## 失效条件

| 条件 | 现象 |
|---|---|
| 静态表里重复 `child` | 后写的覆盖，改动看似无效 |
| 忘了 `enabled: true` | 该段不存在，下游查不到 |
| 只发 `/tf` 不发 `map→odom` | 所有观测堆在原点 |
| 时间戳在未来且未检查 | 用的是最新变换，几何对不上 |
| 把 0.3 s 当一致性阈值 | 位姿与点云错位，肉眼可见但无报错 |

## 小结

`transform` 域只做一件事：把「谁相对谁」维护成一张图，并提供带超时、带时间语义的查询。两条通道
（动态 / 静态）、一份 YAML 外参表、四种查询分支。两种容差（等多久 / 是否同一时刻）必须分开看。

## 延伸阅读

- 装配顺序：[框架架构](03_architecture.md)
- 变换消息字段：[核心消息类型](../14_Commsgs/06_core_msgs.md)
- 仿真里的坐标链：[车辆抽象与舞台](../12_Simulation/08_vehicle_stage.md)

接下来读：[共享数学与估计库](10_shared_math.md)。
