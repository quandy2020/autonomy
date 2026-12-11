# 可选 FastDDS（跨机 RTPS）

默认同机 INTRA + SHM 就够。只有**跨主机**传 channel 时才编 `AUTOLINK_ENABLE_FASTDDS` 并配 RTPS 环境变量。

同机 channel 走 INTRA/SHM 即可，不必编 Fast DDS。只有跨主机 RTPS 才开 `AUTOLINK_ENABLE_FASTDDS` 并配置 FastRTPS 环境；连通与 QoS 验证通过后再上车，latency 与运维成本都会上升。

![一条判断决定要不要编 Fast DDS](images/fig_fastdds_gate.png)

图的左上是唯一的判断点：通道两端是否在同一台机器上。是，就什么都不用做；否，才需要
同时改构建开关与运行时环境变量，两者缺一不可。

## 编译

```bash
bash docker/install/install_fastdds.sh
cmake -S autolink -B autolink/build-fastdds \
-DAUTOLINK_BUILD_TEST=ON -DAUTOLINK_ENABLE_FASTDDS=ON
cmake --build autolink/build-fastdds -j
```

| 项 | 说明 |
|----|------|
| 开关 | `AUTOLINK_ENABLE_FASTDDS`（默认 OFF） |
| 基线 | Fast DDS **3.x**（pin **v3.6.2**）；不支持 2.x |
| 链接 | `fastdds` + `fastcdr`；FetchContent 时需 OpenSSL |

```bash
ctest --test-dir autolink/build-fastdds \
-R 'rtps_transceiver|topology_backend_factory|rtps_topology_backend' -V
```

## 环境变量

| 变量 | 默认 | 含义 |
|------|------|------|
| `AUTOLINK_TOPOLOGY_BACKEND` | `local` | `rtps` → 跨机 ChangeMsg |
| `AUTOLINK_IP` | 本机探测 | Participant 宣告地址 |
| `AUTOLINK_DOMAIN_ID` | `80` | DDS Domain |
| `AUTOLINK_DISCOVERY_SERVER` | 空（SIMPLE） | `ip:port` → CLIENT |
| `AUTOLINK_RTPS_MAX_PAYLOAD_BYTES` | 4 MiB | payload 软限 |
| `AUTOLINK_RTPS_SECURITY` | 关 | `1` → DDS Security |
| `AUTOLINK_RTPS_SECURITY_DIR` | 空 | 证书目录（Security 时必填） |

## 验证

```bash
autolink doctor
```

输出分三段。第一段 `=== Environment ===` 打印 `AUTOLINK_DOMAIN_ID` 与 `AUTOLINK_IP`；
第二段 `=== Topology ===` 打印本机 `channels=` 与 `nodes=` 的条数；第三段 `=== Summary ===`
最后一行提示 `AUTOLINK_IP should be a real NIC when using SHM`。

判据只有一条：`AUTOLINK_IP` 必须是真实网卡地址。打印成回环地址时，共享内存与 RTPS 都
走不通，而 `nodes=` 仍然可能是正数——它统计的是本机拓扑。跨机连通性以
`rtps_transceiver` 测例结果为准，不要拿 `nodes=` 推断。

## 双机清单

两端均 `AUTOLINK_ENABLE_FASTDDS=ON`，且：

| 项 | 要求 |
|----|------|
| `diff_host` | conf 中 `RTPS` |
| `AUTOLINK_TOPOLOGY_BACKEND` | `rtps` |
| `AUTOLINK_IP` | 对端可达（非仅回环） |
| `AUTOLINK_DOMAIN_ID` | 两端相同 |
| 网络 | 同 LAN；SIMPLE 需多播；禁多播用 Discovery Server |

失败回退：`BACKEND=rtps` 且 Start 失败 → 回退 `local`（仅同机）。

Security（可选）：`AUTOLINK_RTPS_SECURITY=1` + 六文件证书目录（identity/permissions CA、cert/key、governance/permissions.smime）。一侧 ON 一侧 OFF 不应明文互通。

## Discovery Server

```bash
fast-discovery-server -i 0.0.0.0 -p 11811
export AUTOLINK_DISCOVERY_SERVER=192.168.1.10:11811
```

## 构建注意

| 项 | 说明 |
|----|------|
| 系统仅 2.x | CMake FATAL |
| 首次 ON | wipe 旧 `build-fastdds` |
| 明文测例 | `unset AUTOLINK_RTPS_SECURITY AUTOLINK_RTPS_SECURITY_DIR` |

## 小结

Fast DDS 只服务一个场景：通道两端不在同一台机器上。同机继续用 INTRA 与共享内存，不开这个
开关。要开就得同时改构建与运行时：`AUTOLINK_ENABLE_FASTDDS=ON` 加
`AUTOLINK_TOPOLOGY_BACKEND=rtps`，再用 `autolink doctor` 确认 `AUTOLINK_IP` 是真实网卡。

## 延伸阅读

- 同机的两档传输：[通信架构](01_architecture.md)
- 与 DDS 的整体取舍：[通信层综述](14_survey.md)
- 构建开关怎么选：[编译与模块化](../02_Installation/06_build.md)
