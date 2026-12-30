# Autoloop Launch & Config Guide (`autolink` Native)

`autoloop` 使用 `autolink` 原生启动器（`autolink launch start/stop`）与 Protobuf 文本参数加载机制（`autolink::common::GetFilePathWithEnv` + `GetProtoFromFile`）。

## 1. 环境变量

```bash
# 从 autonomy 仓库根目录执行（或在 Docker SpaceHero 的 /workspace/autonomy 下）
export PATH=$PWD/autoloop/build/bin:$PWD/build/bin:$PATH
export AUTOLINK_PATH=$PWD/autoloop
export AUTOLINK_CONF_PATH=$PWD/autoloop/conf
export AUTOLOOP_CONF_PATH=$PWD/autoloop/conf
export AUTOLINK_LAUNCH_PATH=$PWD/autoloop/launch
```

配置文件查找优先级（`common/base/conf_loader.hpp`）：
1. 绝对路径或相对当前工作目录存在的路径
2. `AUTOLOOP_CONF_PATH`（冒号分隔目录列表）
3. `AUTOLINK_CONF_PATH`（`autolink` 标准配置搜索路径）
4. `AUTONOMY_CONF_PATH`（与主栈联动回退）
5. `$AUTOLOOP_PATH/conf/` 与 `~/.autoloop/conf/`
6. 源码默认 `autoloop/conf/`（编译期 `AUTOLOOP_DEFAULT_CONF_DIR`）

## 2. 常用启动命令

| Launch 文件 | 用途 | 对应配置 |
| :--- | :--- | :--- |
| `autoloop.launch` | 端侧完整闭环（L1 旁路录包 + L4 独立安全监控双进程） | `conf/recorder.pb.txt`、`conf/recorder_safety.pb.txt` |
| `recorder.launch` | 仅启动 L1 旁路证据录包 | `conf/recorder.pb.txt` |
| `recorder_full.launch` | 测试全量录包模式（1s 周期落盘，保留 P2/P3） | `conf/recorder_full.pb.txt` |
| `safety.launch` | 仅启动 L4 独立安全闩锁监控（绝不发布 `/cmd_vel`） | `conf/recorder_safety.pb.txt` |
| `replay.launch` | 离线 SIL 回放（通过 `AUTOLOOP_REPLAY_MCAP` 指定 MCAP） | `conf/autolink.pb.conf` |
| `cloud_convert.launch` | 云端 MCAP → LeRobot v2.1 转换（支持 `AUTOLOOP_CONVERT_IN`/`OUT`） | `conf/cloud_convert.pb.txt` |
| `cloud_pipeline.launch` | 云端 L2–L6 闭环常驻服务（HTTP/HTTPS/mTLS、断点续传、并发 L2、`/review` 复核台、`/metrics`） | `conf/cloud_pipeline.pb.txt` |

```bash
# 启动端侧双进程（L1 录包 + L4 安全监控）
autolink launch start autoloop.launch

# 启动云端 L2–L6 闭环服务（含 /review 人工复核台、/metrics 与 /models OTA 服务）
autolink launch start cloud_pipeline.launch

# 端侧断点续传 + 带宽限速 + mTLS 上传至云端
autoloop.recorder upload -s /tmp/autoloop/episodes -d https://cloud:8088/episodes \
  --chunk-bytes=262144 --max-rate=4194304 --ca=ca.crt --cert=robot.crt --key=robot.key

# 优雅停止（发送 SIGINT，触发 Recorder/SafetyMonitor 刷盘封口）
autolink launch stop autoloop.launch

# 启动云端转换
AUTOLOOP_CONVERT_IN=/path/to/ep_dir AUTOLOOP_CONVERT_OUT=/path/to/lerobot_out \
  autolink launch start cloud_convert.launch
```
