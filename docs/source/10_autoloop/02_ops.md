# 运行、回放与诊断

采集进程、回放器与转换工具在同一个包里，入口都是 `autoloop.recorder` 的子命令。这一页给的是命令、
环境变量与产物路径，机制见[数据闭环](01_autoloop.md)。

## 构建与启动

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
cmake --install build --prefix /opt/autoloop
```

从仓库根联编时，`automsgs` 与 `autolink` 走 `cmake/WorkspaceDeps.cmake`，产物统一合并为两库两程序（`libautoloop_robot.so`、`libautoloop_cloud.so`、`autoloop.recorder`、`autoloop.convert`）。

启动用 `autolink launch start/stop`，不用手拼参数：

| 目标 | 作用 |
|---|---|
| `autoloop.launch` | 端侧双进程（L1 旁路采集 + 独立安全监控） |
| `recorder.launch` | 仅旁路采集（`conf/recorder.pb.txt`） |
| `recorder_full.launch` | 测试全量录包（`conf/recorder_full.pb.txt`） |
| `safety.launch` | 仅独立安全层（`conf/recorder_safety.pb.txt`） |
| `replay.launch` | 离线 SIL 回放（`AUTOLOOP_REPLAY_MCAP`） |
| `cloud_convert.launch` | 云端 MCAP → LeRobot v2.1 二进制 Parquet/MP4 转换 |
| `cloud_pipeline.launch` | 云端 L2–L6 常驻闭环服务（HTTP/mTLS、`/review` 复核台、`/metrics`、`/models` OTA） |

## 环境变量

| 变量 | 作用 |
|---|---|
| `AUTOLOOP_POLICY_VERSION` | 策略版本四元组之一 |
| `AUTOLOOP_ENV_VERSION` | 环境版本 |
| `AUTOLOOP_SEED` | 随机种子 |
| `AUTOLOOP_RECORD_ROOT` | 记录根目录 |
| `AUTOLOOP_SAFETY_LATCH_PATH` | 急停闩文件 |
| `HIL_ARMED` | 允许往隔离台架灌回放 |

四元组必须填满，缺字段的 episode 直接进 `diagnostics/`，不进数据集。未设记录根且无 `HOME` 时，
recorder 回退 `/tmp/autoloop/records`；闩锁默认 `~/.autonomy/runtime/safety_latch`。

配置有三档预设：`conservative.yaml`（窗口 2 秒、2048 样本）、`aggressive.yaml`（4 秒、8192）、
`minimal.yaml`（1 秒、512）。档位决定旁路采样的内存占用与留存量。

## 回放剖面

| 剖面 | 输入 | 跳过 |
|---|---|---|
| `open_loop` | 记录的 `/cmd_vel` | 无，仅离线 |
| `mid_stack` | 感知与定位输出 | `cmd_vel`，默认 SIL |
| `sensor_in` | 激光、相机、IMU | 再加规划、行为树、任务、感知 |

优先级是 `--hil` > `--sensors-only` > `--profile`。HIL 遇到安全闩锁直接非零退出；未隔离实机轮子
时禁止灌回放指令，除非显式设 `HIL_ARMED=1`。

```bash
autoloop.recorder replay -i ep.mcap --profile mid_stack
autoloop.recorder verdict -a rec.mcap -b replay.mcap -o overlay.json
autoloop.recorder gate -d ~/.autonomy/records
autoloop.recorder upload -s ~/.autonomy/records/episodes -d https://cloud:8088/episodes \
  --chunk-bytes=262144 --max-rate=4194304 --ca=ca.crt --cert=robot.crt --key=robot.key
autoloop.convert check <episode_dir>
autoloop.convert convert <episode_dir> /tmp/lerobot
autoloop.convert serve --conf=cloud_pipeline.pb.txt
```

`verdict`、`pipeline`、`gate` 在 `valid=false` 或 `publish_allowed=false` 时返回非零，可以直接进 CI。
`convert check` 校验哈希与四元组，缺一项就失败。

## 产物与准入

```text
~/.autonomy/records/
  episodes/<id>.mcap          # 原始数据
  episodes/<id>.sidecar.json  # 元信息
  diagnostics/                # 未准入，供排障
  gate/latest.json            # 准入判定
  safety/chain.bin            # 安全事件链
```

训练与正式回放只读 `admitted=true` 的 episode。`diagnostics/` 是排障池，不当数据集用。LeRobot 的每一行
都要能反查 `robot_id`、`episode_id`、`content_sha256`，反查不到说明转换环节丢了字段。

## 五条最小检查

1. 导出四元组后启动，日志出现 `admitted=1`。
2. 触发一次任务或急停，对应目录出现同 stem 的文件。
3. `verify-chain` 对 `safety/chain.bin` 返回 ok。
4. `autoloop.convert check` 通过；人为删字段则应失败。
5. 清空 `AUTOLOOP_POLICY_VERSION`，新 episode 进 `diagnostics/` 且接收端拒收。

第 5 条最容易被跳过，但它验证的是准入链路真的在拦，而不是摆设。

下一章：[Benchmark 指南](../11_benchmark/00_guide.md)。
