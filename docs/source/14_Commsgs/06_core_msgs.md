# 核心消息类型

核心分组覆盖几何、基础、可视化三类，是几乎所有其他消息的构成单元。三组共 96 个 proto 文件：
`geometry_msgs` 32 个、`std_msgs` 30 个、`visualization_msgs` 34 个。

![Point、Quaternion、Vector3 如何长成 Pose、Transform、Twist](images/fig_core_msgs.png)

三列是同一种做法：底层类型只描述数，加一层 `Header` 才带上时间与坐标系，再加 `repeated` 才
变成数组。看箭头方向就能判断某个字段是在哪一层引进来的。

## 几何分组

| 消息 | 内容 | 用途 |
|---|---|---|
| `Point` / `Vector3` | 三个 double | 位置与方向 |
| `Quaternion` | `x, y, z, w` | 旋转 |
| `Pose` | `Point` + `Quaternion` | 位姿 |
| `PoseStamped` | `Header` + `Pose` | 带时间与坐标系的位姿 |
| `Transform` | `Vector3` + `Quaternion` | 平移加旋转 |
| `TransformStamped` | `Header` + `child_frame_id` + `Transform` | 一次坐标变换 |
| `Twist` | `Vector3 linear` + `Vector3 angular` | 三维速度 |
| `Twist2D` | `x, y, theta` | 二维速度 |

`Twist.angular` 是三维向量，差速底盘只用 `z` 分量；二维场合用 `Twist2D` 的 `theta`。把欧拉角
三个数塞进 `angular` 是最常见的错，下游会把它当成绕三个轴的角速度。

## 基础分组

| 消息 | 内容 | 注意 |
|---|---|---|
| `Header` | `builtin_interfaces.Time stamp` + `string frame_id` | 几何数据必备 |
| `Time`（`builtin_interfaces`，`Header` 依赖） | `int32 sec` + `uint32 nanosec` | 用两个整数存，不要用浮点秒 |
| `Bool` / `Int32` / `String` 等 | 单一字段包装 | 用于可选语义 |

`Header` 只有两个字段，却决定了三件事：这个数是什么时刻的、在哪个坐标系下、能否与别的数据
对齐。少一个 `frame_id`，下游就只能猜。

## 可视化分组

| 消息 | 内容 | 用途 |
|---|---|---|
| `Marker` | 形状、颜色、位姿 | 自定义绘制 |
| `MarkerArray` | 批量标记 | 高效绘制 |
| `InteractiveMarker` | 可拖拽元素 | 人工干预 |

`Marker` 是最灵活的输出：任何无法用标准消息表达的几何，都可以用它描述。代价是下游只能画，
不能理解语义。

## 组合方式

| 组合 | 定义文件 | 组成 |
|---|---|---|
| `Pose` | `geometry_msgs/pose.proto` | `Point` + `Quaternion` |
| `PoseStamped` | `geometry_msgs/pose_stamped.proto` | `Header` + `Pose` |
| `PoseStampedArray` | 同上 | `Header` + `repeated Pose` |
| `Path` | `nav_msgs/path.proto` | `Header` + `repeated PoseStamped` |
| `Transform` | `geometry_msgs/transform.proto` | `Vector3` + `Quaternion` |
| `TransformStamped` | `geometry_msgs/transform_stamped.proto` | `Header` + `child_frame_id` + `Transform` |
| `TransformStampeds` | 同上 | `Header` + `repeated TransformStamped` |

组合而非继承是 protobuf 的惯例：消息通过嵌套字段复用，不通过类型继承。`child_frame_id` 只出现
在 `TransformStamped` 这一层，因为只有变换才需要说明「变到哪个坐标系」。

## 常见误用

| 误用 | 后果 |
|---|---|
| 位姿不带头 | 无法与轨迹对齐 |
| 四元数未归一化 | 旋转计算出现缩放 |
| 用标记替代标准消息 | 下游无法解析语义 |
| 时间用浮点秒 | 丢精度 |
| 把欧拉角塞进 `Twist.angular` | 下游当成三轴角速度 |

四元数必须归一化，否则由它构造的旋转矩阵不正交。二维偏航要填
$(0,0,\sin(\theta/2),\cos(\theta/2))$；写成 `z = sin(θ)`、`w = 1` 是常见错法，模长不为 1。

## 小结

核心分组是构成单元：几何给空间关系，基础给时间与坐标系，可视化给自由绘制。组合而非继承是
复用的方式，`Header` 与 `repeated` 是两条最常用的扩展轴。

## 延伸阅读

- 传感与地图：[传感器与地图消息](07_sensor_map_msgs.md)
- 导航与规划：[导航与规划消息](08_nav_planning_msgs.md)
- 字段规则：[消息模型与版本演进](03_schema.md)
- 全量字段表：[基础类型](fields/basic.md)、[几何与变换](fields/geometry.md)
