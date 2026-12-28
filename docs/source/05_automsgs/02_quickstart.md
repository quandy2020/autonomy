# 快速开始

新增一条消息、重新生成代码、让它在通道上跑起来。前两步只动 proto，第三步才写业务代码。

![三步、三条发布 API、三问验证](images/fig_new_message.png)

## 前置条件

| 条件 | 为什么需要 |
|---|---|
| 知道数据归哪个分组 | 分组决定目录与包名 |
| 构建能跑通一次 | `protoc` 由构建提供 |
| 有一个能重新编译的最小目标 | 只改 proto 不重编，通道上仍是旧结构 |

## 定归属

| 数据 | 分组 |
|---|---|
| 位姿与变换 | `geometry_msgs` |
| 相机、激光、点云、IMU | `sensor_msgs` |
| 路径与里程计 | `nav_msgs` |
| 占据栅格、栅格地图、八叉树 | `map_msgs` |
| 控制状态 | `control_msgs` |
| 动作与服务定义 | `automsgs/proto/rpcs/` 或 `proto/actions/` |

拿不准时先搜同名语义是否已存在。

## 写定义

```protobuf
syntax = "proto3";
package automsgs.msgs.example_msgs;

import "automsgs/msgs/std_msgs/header.proto";

message ExampleStatus {
  automsgs.msgs.std_msgs.Header header = 1;
  uint32 code = 2;
}
```

| 约定 | 原因 |
|---|---|
| 需要时间或坐标系就用 `Header` | 下游不认自造的 `stamp_ns` |
| 编号从 1 开始且不复用 | 复用会让老数据解成新含义 |
| 单位写进注释 | `float` 没有单位 |

## 生成与引用

重新构建会生成 C++ 头文件。`package automsgs.msgs.example_msgs` 对应命名空间 `automsgs::msgs::example_msgs`。`package` 与目录不一致时，编译能找到文件但链接不到符号。

## 发布

| API | 参数 | 语义 |
|---|---|---|
| `Write(const MessageT&)` | 消息引用 | 拷贝一次 |
| `Write(const std::shared_ptr<MessageT>&)` | 共享指针 | 不复制对象 |
| `Publish(transport::LoanedMessage<MessageT>&&)` | 借出的缓冲 | 零拷贝 |

```cpp
auto writer = node->CreateWriter<automsgs::msgs::example_msgs::ExampleStatus>(
    "/example/status");
automsgs::msgs::example_msgs::ExampleStatus msg;
msg.mutable_header()->set_frame_id("map");
msg.set_code(0);
writer->Write(msg);
```

`AcquireMessage()` 返回 `shared_ptr<MessageT>`，`Publish()` 要的是 `LoanedMessage`。把 `shared_ptr` 传给 `Publish` 编译不过。零拷贝走 `Loan()` / `Publish()`。

## 验证

| 顺序 | 命令 | 问什么 |
|---|---|---|
| 1 | `autolink channel list -v` | 名字与类型是否都在 |
| 2 | `autolink channel hz /example/status` | 有没有人在写 |
| 3 | `autolink channel echo /example/status --once` | 字段值对不对 |

`channel list` 的输出里应出现 `/example/status` 及其类型。`hz` 为 0 说明写端没在发。

## 失败模式

| 现象 | 原因 | 判据 |
|---|---|---|
| 编译找不到头文件 | 没重建 | 生成目录里有没有 `*.pb.h` |
| 链接报未定义符号 | `package` 与目录不一致 | 生成的命名空间对不对 |
| `channel list` 里没有 | 写端没建成功 | 看 `CreateWriter` 的返回值 |
| 有通道但 `hz` 为 0 | `Write` 没被调用 | 看日志 |
| 字段全为默认 | 忘了 setter | `echo` 一看便知 |
| `Publish` 编译报错 | 传了 `shared_ptr` | 改用 `Write` 或先 `Loan` |

下一步：[消息模型与版本演进](03_schema.md)。
