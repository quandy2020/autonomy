# 定时器与调度

定时器提供节奏，调度器决定谁先跑。控制回路默认 20 Hz，与 `model_dt` 的 `0.05` 秒对应。

## 定时器

```cpp
autolink::Timer timer(20, []() { /* 每 20 毫秒执行 */ }, false);
timer.Start();
```

第二个参数是回调，第三个参数标记是否单次。周期单位为毫秒。

![两级时间轮与偏差补偿](images/fig_timer_wheel.svg)

所有 `Timer` 共用单例 `TimingWheel`：512 槽 work wheel（每槽 2 ms）加 64 槽 assistant wheel，由一个 Tick 线程推动。可注册周期是 1 到 65535 ms。`period = 0` 或大于等于 65536 时，`InitTimerTask()` 返回 `false` 并打错误日志。

实现按「period − 本次执行时间 − 累计误差」重排下一拍。执行时间达到或超过周期时不再补偿，下一拍压到 2 ms，表现为连续丢拍。

| 周期 | 频率 | 每拍预算 |
|---|---|---|
| 10 毫秒 | 100 Hz | 10 毫秒 |
| 20 毫秒 | 50 Hz | 20 毫秒 |
| 50 毫秒 | 20 Hz | 50 毫秒 |

回调里不要等通道、不要大块分配、不要做磁盘与网络 I/O。通道回调只更新最新状态，定时器按固定频率消费该状态。关闭前先 `Stop()`。改周期要先停再启。

## 定时器失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 频率低于设定 | 回调耗时接近周期 | 缩短回调，或提高周期 |
| 周期不均匀 | 回调内有阻塞 | 移到独立线程 |
| 关闭时崩溃 | 定时器未停止 | 关闭前 `Stop()` |
| 改参数无效 | 未重建定时器 | 停后重启 |
| 注册失败，日志报 interval | 周期越界 | 改到 1–65535 |
| 多个定时器同时迟到 | 某个回调阻塞了共用 Tick 线程 | 找出那个回调 |

## 调度器

策略写在 `conf/${ProcessGroup}.conf` 的 `scheduler_conf.policy`，取值 `classic` 或 `choreography`。文件缺失回落 classic；取值非法打 WARN 再回落。调度器是单例，改完必须重启进程。

![两套调度策略与各自的配置字段](images/fig_scheduler_policies.svg)

`classic`：组是 CPU 划分单位。`control_sched_classic.conf` 里 `control` 组有 8 个处理器，`cpuset: 8-15`，`affinity: range`。`1to1` 让每个处理器固定绑一个任务。

`choreography`：`control_sched_choreography.conf` 是 2 个固定处理器加 2 个池化处理器。任务写 `processor: 0` 表示钉到 0 号。任务名必须与注册时一致，例如 `control_/autolink/planning`。写错不报错，任务落到池里跑。

`threads[]` 可给 `async_log`、`shm` 单独定核。`process_level_cpuset` 是整进程兜底。两层都配时，`threads[]` 优先。

调度是协作式的：任务必须主动返回。低优先级任务持锁、高优先级等待，表现为周期性停顿。

## 使用指南

```bash
autolink monitor
autolink doctor
```

`doctor` 输出分三段：环境变量、拓扑计数、结论。频率异常的判据：设定周期的两倍以内属正常抖动，超过两倍说明有任务超出预算。

| 形态 | 现象 | 处理 |
|---|---|---|
| 饿死 | 低优先级长时间不执行 | 拆分高优先级任务 |
| 抖动 | 周期忽快忽慢 | 缩短单次执行 |
| 反转 | 高优先级等待低优先级 | 缩小临界区 |

下一步：[启动、组件与插件](06_launch_component.md)。
