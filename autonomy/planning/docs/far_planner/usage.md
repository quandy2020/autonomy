# 使用手册

## 启用插件

1. 在 [planner.pb.txt](../../conf/planner.pb.txt) 中保留 `planner_plugins: "far_planner"`。当前配置的默认插件为 `navfn_planner`。按请求选用 FAR 时填写 `planner_id: "far_planner"`；如果所有未指定插件的请求都应使用 FAR，再把 `default_planner_id` 改成 `"far_planner"`。
2. 启动定位与地图链路，确认 Costmap 已经有覆盖起终点的有效几何。先用默认二维模式验证可达路线，再按需启用点云或实验拓扑模式。
3. 在运行环境中启动现成的 `autonomy.planning`。它默认解析 `planner.pb.txt`，也可传入 `--conf=/absolute/path/to/planner.pb.txt`。由工作区统一启动时可使用 [planning.launch](../../launch/planning.launch)。
4. 在 Autoviz 订阅 `/far_planner/visibility_graph`，消息类型为 `automsgs::msgs::visualization_msgs::MarkerArray`。使用与 Costmap 相同的固定坐标系。参考 [Autoviz 配置](../../../../autoviz/config/far_planner.autoviz)。

## 调用原生 GetPlan

向 Autolink 服务 `/get_plan` 发送 `automsgs::srvs::GetPlan::Request`。下面是 Protobuf TextFormat 字段示例。坐标与朝向需替换为地图中的实际目标。

```protobuf
planner_id: "far_planner"
request_id: "far-query-001"
timeout_ms: 1000
require_graph_evidence: true
start {
  header { frame_id: "map" }
  pose { position { x: 1.0 y: 1.0 } orientation { w: 1.0 } }
}
goal {
  header { frame_id: "map" }
  pose { position { x: 5.0 y: 1.0 } orientation { w: 1.0 } }
}
```

- 检查 `status`、回复的 `request_id`、插件 id 和 frame。要求图证据或只读证据的请求必须带非空 id，且容差为零。
- `SUCCESS` 返回 `plan`、`length`、`used_grid_fallback` 及有效图证据。普通非认证请求允许显式设置正容差；若重投影在容差内，路径保留实际调整后的终点。
- `NO_ROUTE` 对应当前查询未得到满足要求的路径。目标发生重投影且请求容差为零或不足时，响应也为 `NO_ROUTE`。有可用同源证据时随回复返回。
- `evidence_only: true` 仅刷新并读取图证据，可省略起终点。查询不会覆盖导航的 `LastRoute()`。
- `UNAVAILABLE`、`UNSUPPORTED`、`INVALID_REQUEST`、`CANCELED`、`INTERNAL_ERROR` 应按初始化、配置、输入或通信故障分别处理。服务超时默认 1000 ms，最大 5000 ms；检查点式取消受外部调用耗时影响。

完整消息见 [GetPlan.proto](../../../../automsgs/proto/srvs/get_plan.proto)。同进程集成入口见 [FarRoutePlanner](../../planner/far_planner/route_planner.hpp)。

## 离线复现

如果已具备 `autonomy_native_far_planner_test` 二进制，可用它读取 `VISTA2D 1` 文本地图。头两行依次是格式版本、宽高和分辨率及平面原点，随后每行必须包含恰好 width 个格子，行号从栅格原点沿正 Y 递增。`#` 是占用，`.` 是自由，`?` 是未知。

```bash
./bin/autonomy_native_far_planner_test --far-map /path/to/site.map \
  --start 1.0 1.0 --goal 5.0 1.0 \
  --json /tmp/far-result.json --route /tmp/far-route.txt --graph /tmp/far-graph.txt
```

- 默认一次装载整图。`--stream-frames N` 分批加入占用单元，观察增量维护。它是合成地图序列，缺少实机传感器时序、定位延迟和障碍运动。
- `--topology-filter`、`--image-contours`、`--near-distance` 可用于对比。每次只改变一个选项，并保存相同的地图、起终点和输出。
- JSON 包含成功、部分路线、目标调整、回退、节点/边规模和耗时。`elapsed_ms` 计量末次 `CreateRoute()`，与建图耗时分开。成功退出码为 0，无完整路线为 3。
- 现有 CTest 入口包括 `autonomy.native.far_planner`、`autonomy.planning.far_incremental_graph`、`autonomy.planning.far_server`、`autonomy.planning.native_route_service`。测试定义见 [ExplorationTests.cmake](../../../../cmake/ExplorationTests.cmake)。
