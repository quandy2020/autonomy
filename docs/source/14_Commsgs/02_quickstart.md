# 快速开始

目标：十分钟内新增一条消息、重新生成代码、并让它出现在通道上。

## 三步

| 步骤 | 操作 |
|---|---|
| 1 | 在对应分组的 proto 目录新增文件 |
| 2 | 在构建时重新生成代码 |
| 3 | 在代码里引用并发布 |

第一条决定归属，第二条决定能否编译，第三条决定能否使用。

## 第一步：定归属

| 数据 | 分组 |
|---|---|
| 位姿与变换 | `geometry_msgs` |
| 相机、激光、点云 | `sensor_msgs` |
| 路径与地图 | `nav_msgs`、`map_msgs` |
| 控制器状态 | `control_msgs` |

拿不准时先搜索同名语义是否已存在。重复定义比归属错误代价更高。

## 第二步：写定义

```text
message ExampleStatus {
  // 时间戳，纳秒
  uint64 stamp_ns = 1;
  // 坐标系名
  string frame_id = 2;
  // 状态码
  uint32 code = 3;
}
```

三条约定：时间戳用纳秒整数、坐标系用字符串、字段编号从 1 开始且不复用。

## 第三步：生成与引用

重新构建会生成对应语言的代码。C++ 侧的命名空间来自 proto 的 package 声明：

```text
package automsgs.msgs.example_msgs;
```

对应 C++ 命名空间为 `automsgs::msgs::example_msgs`。命名空间与目录必须一致，否则编译期
能找到文件但链接不到符号。

## 发布与订阅

```cpp
auto writer = node->CreateWriter<automsgs::msgs::example_msgs::ExampleStatus>("/example/status");
auto msg = writer->AcquireMessage();
msg->set_stamp_ns(now_ns());
writer->Publish(std::move(msg));
```

与普通消息完全一致：新增消息不需要改通信层。

## 验证

| 检查 | 命令 | 判据 |
|---|---|---|
| 类型注册 | `autolink channel list` | 出现新通道与类型 |
| 有数据 | `autolink channel hz <通道>` | 频率正常 |
| 内容 | `autolink channel echo <通道>` | 字段与预期一致 |

## 失败对照

| 现象 | 原因 | 处理 |
|---|---|---|
| 编译找不到头文件 | 未重新生成 | 清理并重建 |
| 链接报未定义符号 | 命名空间与目录不一致 | 对齐 package |
| 通道类型显示为空 | 消息未注册 | 检查生成物是否包含 |
| 字段值全为默认 | 未调用 setter | 检查填充逻辑 |

## 小结

新增消息只需三步：定归属、写定义、生成并引用。约定是纳秒时间戳、字符串坐标系、编号不
复用。

## 延伸阅读

- 演进规则：使用指南
- 架构：架构设计
- 已有类型：核心消息
