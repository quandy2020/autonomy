# 可选 FastDDS（跨机 RTPS）

同机通道走 INTRA 与 SHM。只有跨主机传通道时，才编 `AUTOLINK_ENABLE_FASTDDS` 并配 RTPS 环境变量。

![一条判断决定要不要编 Fast DDS](images/fig_fastdds_gate.svg)

通道两端在同一台机器上，什么都不用做。跨主机时，构建开关与运行时环境变量缺一不可。

## 编译

```bash
bash docker/install/install_fastdds.sh
cmake -S autolink -B autolink/build-fastdds \
  -DAUTOLINK_BUILD_TEST=ON -DAUTOLINK_ENABLE_FASTDDS=ON
cmake --build autolink/build-fastdds -j
```

| 项 | 说明 |
|---|---|
| 开关 | `AUTOLINK_ENABLE_FASTDDS`，默认 OFF |
| 基线 | Fast DDS 3.x，pin v3.6.2；不支持 2.x |
| 链接 | `fastdds` + `fastcdr`；FetchContent 时需 OpenSSL |

```bash
ctest --test-dir autolink/build-fastdds \
  -R 'rtps_transceiver|topology_backend_factory|rtps_topology_backend' -V
```

测例通过才说明跨机收发可用。系统只有 Fast DDS 2.x 时 CMake 报 FATAL。首次打开开关要清掉旧的 `build-fastdds`。

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `AUTOLINK_TOPOLOGY_BACKEND` | `local` / `rtps`，默认 `local` | 发现后端 | 跨机仍用 `local` 时对端看不见 |
| `AUTOLINK_IP` | 地址，本机探测 | Participant 宣告地址 | 回环地址时共享内存与 RTPS 都走不通 |
| `AUTOLINK_DOMAIN_ID` | 整数，`80` | DDS Domain | 两端不同则互相看不见 |
| `AUTOLINK_DISCOVERY_SERVER` | `ip:port`，空 | 禁多播时走 CLIENT | 空则用 SIMPLE，需要多播 |
| `AUTOLINK_RTPS_MAX_PAYLOAD_BYTES` | 字节，4 MiB | payload 软限 | 大包被截断或丢弃 |
| `AUTOLINK_RTPS_SECURITY` | `0` / `1`，默认关 | DDS Security | 一侧开一侧关不应明文互通 |
| `AUTOLINK_RTPS_SECURITY_DIR` | 路径，空 | 证书目录 | Security 打开但目录空时启动失败 |

## 验证

```bash
autolink doctor
```

输出分三段。`=== Environment ===` 打印 `AUTOLINK_DOMAIN_ID` 与 `AUTOLINK_IP`。`=== Topology ===` 打印本机 `channels=` 与 `nodes=`。`=== Summary ===` 可能提示 `AUTOLINK_IP should be a real NIC when using SHM`。

判据：`AUTOLINK_IP` 必须是真实网卡地址。`nodes=` 只统计本机拓扑，不能用来判断跨机连通。跨机以 `rtps_transceiver` 测例结果为准。

## 双机清单

两端都要 `AUTOLINK_ENABLE_FASTDDS=ON`：

| 项 | 要求 |
|---|---|
| conf 中 `diff_host` | `RTPS` |
| `AUTOLINK_TOPOLOGY_BACKEND` | `rtps` |
| `AUTOLINK_IP` | 对端可达，非仅回环 |
| `AUTOLINK_DOMAIN_ID` | 两端相同 |
| 网络 | 同 LAN；SIMPLE 需多播 |

`BACKEND=rtps` 且 Start 失败时，回退 `local`，只剩同机通信。日志会出现 `AERROR`。

禁多播时启动 Discovery Server：

```bash
fast-discovery-server -i 0.0.0.0 -p 11811
export AUTOLINK_DISCOVERY_SERVER=192.168.1.10:11811
```

Security 打开时准备六文件证书目录。明文测例前执行 `unset AUTOLINK_RTPS_SECURITY AUTOLINK_RTPS_SECURITY_DIR`。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| CMake FATAL | 系统只有 Fast DDS 2.x | 改装 3.x |
| 对端看不见节点 | Domain 或 IP 不一致 | 对齐两端环境变量 |
| 退回 local | RTPS Start 失败 | 看 `AERROR`，查网卡与多播 |
| 大包失败 | payload 超过软限 | 提高 `AUTOLINK_RTPS_MAX_PAYLOAD_BYTES` |

下一步：[autolink 工具](08_tools.md)。
