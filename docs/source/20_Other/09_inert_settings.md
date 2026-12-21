# 定义了却没人读的配置

字段在 proto 里有、配置文件里能写、编译也通过，但源码里没有任何一处读它。改这类参数的
唯一效果是让人以为行为变了。这一页把它们集中列出，每条都标注了定义位置与「谁没读」。

三类情况要分清：字段根本不存在；字段存在但没人读；字段被读了但结果没被使用。前者是拼写问题，
中间那类是本页的对象，后者要看读到的值流向了哪里。

## 十九个已确认的死参数

| 字段 | 定义位置 | 谁不读 | 改它会怎样 | 替代做法 |
|---|---|---|---|---|
| `default_task_timeout_sec` | `task/task_options.proto:42` | `TaskScheduler` | 任务不会到期，改成正数也一样 | 上层自己计时，或按需取消 |
| `local_survival_timeout` | `navigation/navigator_options.proto:31` | `NavigationTask` | 无变化：黑板上被写死成 120.0 | 改 `navigation.cpp` 的常量 |
| `NavigateOptions.timeout_seconds` | `rpcs/navigation.proto:67` | 点到点导航 | 无变化；只有覆盖任务读它并计时 | 上层计时，或改派覆盖任务 |
| `use_realtime_priority` | `smoother_options.proto:37` | `VelocitySmoother` | 无变化 | 在控制进程层设置线程优先级 |
| `goal_checker.plugin` | `control/proto/checker_options.proto:21` | `ControllerServer` | 填什么都用 `SimpleGoalChecker` | 改 `controller_server.cpp` 的构造 |
| `unknown_threshold` | `map_2d_option.proto:81` | `VoxelLayer` | 无变化：写入三次，无读取 | 改代码 |
| `audio_event_topic` | `audio/proto/audio.proto:13` | `AudioComponent` | 没有读取点：事件话题不会发布 | 删字段或补接线 |
| `perception_topic` | `audio/proto/audio.proto:14` | `AudioComponent` | 没有读取点：与感知无联动 | 同上 |
| `bt_loop_duration` | `navigation/proto/navigator_options.proto:29` | `NavigationTask` | 无变化：周期由 `BtDefaults` 按树写死 | 改 `bt_defaults.cpp` |
| `default_server_timeout` | `navigator_options.proto:30` | `NavigationTask` | 无变化：`BtDefaults` 固定 20000 ms | 改 `bt_defaults.cpp` |
| `default_goal_checker_id` | `navigator_options.proto:38` | `ControllerServer` | 无变化：硬编码 `goal_checker` | 改 `controller_server.cpp` |
| `goal_reached_tolerance` | `navigator_options.proto:40` | `NavigationTask` | 无变化：真正生效的是控制器 `xy_goal_tolerance` | 改控制器配置 |
| `enable_autolink_action_servers` | `navigator_options.proto:45` | `NavigationTask` | 无变化：两个入口始终注册 | 改 `navigator.cpp` |
| `auto_smooth_after_plan` | `planning_options.proto:83` | `PlannerServer` | 无变化：没有读取点，自动平滑不会触发 | 显式调 `/smooth_path` |
| `auto_smooth_duration` | `planning_options.proto:84` | `PlannerServer` | 无变化：没有读取点 | 同上 |
| `path_simplify_epsilon` | `planning_options.proto:82` | `PlannerServer` | 无变化：路径不会被简化 | 在下游减点，或补后处理 |
| `smoother_plugins` | `planning_options.proto:77` | `PlannerServer` | 无变化：平滑器固定为 SimpleSmoother | 改实现要动代码 |
| `require_signature` | `ota_options.proto:27` | `OtaAgent` | 无变化：没有读取点，不会校验签名 | 补签名校验代码 |
| `behavior_tree_file` | `navigator_options.proto:22` | `NavigationTask` | 无变化：树名由 `BtDefaults` 固定 | 改 `bt_defaults.cpp` |

表中十九条与下一节的两条共二十一条，都由 `docs/tools/audit_inert_claims.py` 反向核对：脚本记下字段名、作用域与页面措辞，
源码里一旦出现 getter 调用就报错。这样代码补上接线时，页面会先于读者被指出过期。

整块失效的还有 `PerceptionOptions` 的探索字段：除 `engine` 外的 23 个字段
（`enable_rgbd_exploration`、`depth_topic`、`planner_hz`、`waypoint_topic` 等）
在源码里都没有 getter，`exploration.pb.txt` 里的值改变不了行为。原生 RGB-D 探索从 YAML 与
`exploration_options_json` 取配置，见[探索的感知侧](../10_Perception/12_exploration.md)。

## 第二类：读到了但没用

比第一类更难发现：字段确实被读了一次，grep getter 会命中，看起来像已经接线。
判据是赋值目标的出现次数——只有「赋值」一处，说明没人消费它。

| 字段 | 读到哪 | 之后怎么用 | 实际效果 |
|---|---|---|---|
| `health_gate_sec` | `OtaOptions`（`ota_agent.cpp:87`） | 没有第二处引用，只进状态快照 | 门控仍是瞬时判断，设大不会更稳 |
| `localization_topic` | `AudioOptions`（`options.cpp:46`） | 只做绝对路径校验 | 没有消费者，填对也不改变输出 |

`OtaOptions::health_gate_sec` 在头文件里缺省 45，配置里也写 45，读进结构体之后就只有
状态回显。所以「等 45 秒看它自己回滚」永远等不到，验收要在切换后立刻读状态。
页面对这条的写法是「只被读进 `OtaOptions` 并在状态里记录」，脚本给这条声明留了 1 次配额，
正好是那行赋值；出现第二处引用就报错。`localization_topic` 留 2 次配额，对应 `options.cpp` 里
那两行校验；多出一次调用就说明有人开始消费它了。

## 三步判断一个字段是不是死的

1. **找定义。** `grep -rn "timeout_sec = " automsgs/proto` 确认字段号与类型，确认它不是别名。
2. **找写入。** `grep -rn "set_task_timeout\|mutable_" autonomy` 看谁往字段里写值。
3. **找读取。** `grep -rn "\.timeout_sec()" autonomy`；只有写入、没有读取，就是死参数。

```bash
# 第三步最容易被漏掉：setter 出现不代表有人在用
grep -rn "\.default_task_timeout_sec()" autonomy || echo "no reader"
```

第二步的命中会给出错误印象。`task_server.cpp:42` 确实调了 `set_default_task_timeout_sec(0.f)`，
但那只是构造默认值；之后没有任何一处取用它。

## 死参数为什么会长出来

| 来源 | 表现 | 例 |
|---|---|---|
| 翻译上游 IDL | 字段整块搬过来，本地没有对应实现 | 预留的超时字段 |
| 先占号 | 接口先定型，读取逻辑排在后面 | 会话类超时 |
| 重构删读取点 | 调用被迁走，字段留在原地 | 局部存活时限 |

第二种最容易被误当成已实现：proto 注释写了语义，配置里也有值，只有代码是空的。
`local_survival_timeout` 属于第三种，而且配置值与写死的常量恰好都是 120，改小了也看不出来。

## 遇到死参数怎么办

| 选择 | 适合 | 代价 |
|---|---|---|
| 接线 | 语义已经定清、调用方就在手边 | 要改代码并补测试 |
| 换成上层计时 | 只需一个截止时间 | 每个调用方各写一遍 |
| 保留但标注 | 字段要留给兼容或后续版本 | 文档必须写明不生效 |

第三条是当前的取舍：四个字段都保留下来，页面逐条标注，门禁保证标注不会和代码脱节。

## 小结

死参数有两副面孔：「有定义、有配置、没有 getter」，以及「读了一次、没人消费」。`audit_inert_claims.py` 把四条这样的
声明变成可校验的断言：源码补上读取，或页面删掉说明，都会让门禁失败。

## 延伸阅读

- 超时与调度语义：[执行模式](../17_Tasks/06_execution_modes.md)
- 导航请求字段：[API 参考](../17_Tasks/07_api_reference.md)
- 校验脚本清单：[文档写作规范](../STYLE.md)
