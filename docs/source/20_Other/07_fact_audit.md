# 数字复核

文档里到处是「295 个文件」「8 个任务」「9 个模块」这类数字。它们最容易悄悄过时：代码加了一个
目录，正文里的数字还停在上个月。`docs/tools/audit_counts.py` 把这类数字登记成「事实」，每次运行
都从源码重算一遍，并回到引用它的页面核对字面值。当前登记 **114 条**：111 条比对页面上的数字，3 条只验证页面措辞（事实本身不是计数），没有只核仓库的条目。

本页由 `docs/tools/gen_fact_audit.py` 从 `FACTS` 渲染，改登记表后重跑生成脚本；
`--check` 在页面过期时返回非零。下面每一行都来自那份清单，不是手抄。

![114 条事实分布在哪些章，以及核对到哪一层](images/fig_fact_audit.png)

青色是按章分布、仓库与页面都对上的条目；底部那条蓝色是只核仓库的合计——它们的页面把数字
写成中文，匹配式盯不住中文数字。两类混在一起看会以为覆盖率更高，所以要分开画。

## 问题与适用场景

| 什么时候需要跑 | 为什么 |
|---|---|
| 改了 `automsgs/proto`、配置或 launch | 文件数、消息数、模块数都可能变 |
| 评审别人 PR 里的「N 个…」 | 先确认这个 N 现在还算得出来 |
| 新页面要引用一个计数 | 先登记，再写正文，避免写一个没人核的数字 |
| 发版前 | 数字漂移与链接失效一样，属于交付质量 |

第四行是这张表存在的主要理由：数字错了不会让构建失败，只会让读者按错的前提做判断。

## 怎么跑

```bash
python3 docs/tools/audit_counts.py           # 核对，失败返回 1
python3 docs/tools/audit_counts.py --list    # 逐条打印键、期望值与引用页
```

通过时输出一行：

```text
counts: 114 fact(s) verified
```

失败时每条一行，形如：

```text
FAIL launch.modules: page 04_Running/03_autonomy_process.md says 8, repo has 9
1 fact(s) drifted
```

这不是构造出来的示例：把 9 改成 8 做负向验证时，报的就是这一行。

## 登记了什么

比对页面数字的 111 条：

| 事实 | 值 | 引用页 |
|---|---|---|
| `domains.dirs` | 15 | `01_Instructions/04_repository.md` |
| `domains.switches` | 14 | `01_Instructions/01_overview.md` |
| `proto.files.total` | 338 | `14_Commsgs/03_schema.md` |
| `proto.msgs.files` | 295 | `14_Commsgs/05_architecture.md` |
| `proto.msgs.messages` | 320 | `14_Commsgs/05_architecture.md` |
| `proto.msgs.enums` | 50 | `14_Commsgs/05_architecture.md` |
| `proto.actions.files` | 1 | `14_Commsgs/05_architecture.md` |
| `proto.actions.actions` | 13 | `14_Commsgs/05_architecture.md` |
| `proto.actions.messages` | 53 | `14_Commsgs/05_architecture.md` |
| `proto.task.messages` | 48 | `14_Commsgs/05_architecture.md` |
| `proto.task.enums` | 23 | `14_Commsgs/05_architecture.md` |
| `proto.rpcs.services` | 10 | `14_Commsgs/05_architecture.md` |
| `bridge.handlers` | 71 | `15_Bridge/grpc/01_overview.md` |
| `bridge.handlers.explicit` | 59 | `15_Bridge/rpcs/02_service_overview.md` |
| `bridge.handlers.lifecycle` | 12 | `15_Bridge/rpcs/02_service_overview.md` |
| `bridge.handlers.charge` | 6 | `15_Bridge/rpcs/02_service_overview.md` |
| `bridge.handlers.navigation` | 5 | `15_Bridge/rpcs/02_service_overview.md` |
| `bridge.handlers.voice` | 1 | `15_Bridge/rpcs/02_service_overview.md` |
| `bridge.handlers.macro_calls` | 62 | `15_Bridge/grpc/04_handler_api.md` |
| `bridge.handlers.templated` | 48 | `15_Bridge/grpc/04_handler_api.md` |
| `bridge.handlers.handwritten` | 23 | `15_Bridge/grpc/04_handler_api.md` |
| `proto.rpcs.rpcs` | 74 | `14_Commsgs/05_architecture.md` |
| `rpc.unary` | 63 | `15_Bridge/rpcs/02_service_overview.md` |
| `rpc.server_stream` | 10 | `15_Bridge/rpcs/02_service_overview.md` |
| `rpc.bidi` | 1 | `15_Bridge/rpcs/02_service_overview.md` |
| `status.codes` | 191 | `15_Bridge/rpcs/03_common_types.md` |
| `autolink.transport_modes` | 3 | `03_Communication/03_channel.md` |
| `map.layers` | 6 | `07_Map/03_costmap2d.md` |
| `map.filters` | 3 | `07_Map/03_costmap2d.md` |
| `common.subdirs` | 16 | `05_Framework/14_shared_inventory.md` |
| `math.tests` | 19 | `05_Framework/10_shared_math.md` |
| `monitor.collectors` | 11 | `05_Framework/15_system_domain.md` |
| `monitor.enabled` | 8 | `05_Framework/15_system_domain.md` |
| `controller.plugins` | 5 | `05_Framework/06_plugin_system.md` |
| `launch.modules` | 9 | `04_Running/03_autonomy_process.md` |
| `launch.respawn` | 3 | `04_Running/03_autonomy_process.md` |
| `bridge.tests` | 22 | `15_Bridge/rpcs/12_integration_tests.md` |
| `scripts.top_level` | 12 | `18_Tools/03_dev_scripts.md` |
| `autoviz.displays` | 46 | `13_Visualization/03_data_types.md` |
| `autoviz.tools` | 15 | `13_Visualization/03_data_types.md` |
| `autoviz.view_controllers` | 7 | `13_Visualization/03_data_types.md` |
| `autosim.backends` | 5 | `12_Simulation/07_gzsim_mujoco.md` |
| `planning.plugins` | 5 | `08_Planning/09_survey.md` |
| `task.plugins` | 9 | `17_Tasks/03_task_types.md` |
| `localization.modes` | 3 | `06_Localization/02_quickstart.md` |
| `build.presets` | 3 | `02_Installation/06_build.md` |
| `config.gates` | 5 | `05_Framework/04_configuration.md` |
| `config.roots` | 3 | `05_Framework/04_configuration.md` |
| `config.layouts` | 2 | `05_Framework/04_configuration.md` |
| `autolink.subcommands` | 12 | `18_Tools/06_autolink_tools.md` |
| `autolink.channel_subcommands` | 7 | `18_Tools/06_autolink_tools.md` |
| `autolink.param_subcommands` | 3 | `18_Tools/06_autolink_tools.md` |
| `autosim.scene_files` | 10 | `12_Simulation/04_usage.md` |
| `autosim.robot_profiles` | 7 | `12_Simulation/08_vehicle_stage.md` |
| `bt.navigate_nodes` | 19 | `16_Navigator/04_navigate_to_pose.md` |
| `bt.action_files` | 13 | `16_Navigator/05_bt_plugins.md` |
| `bt.condition_files` | 6 | `16_Navigator/05_bt_plugins.md` |
| `bt.action_names` | 18 | `16_Navigator/05_bt_plugins.md` |
| `bt.condition_names` | 9 | `16_Navigator/05_bt_plugins.md` |
| `motion_model.models` | 3 | `11_Prediction/02_quickstart.md` |
| `prediction.stages` | 4 | `11_Prediction/04_usage.md` |
| `perception.task_kinds` | 8 | `10_Perception/01_overview.md` |
| `perception.models` | 7 | `10_Perception/04_usage.md` |
| `perception.task_topics` | 8 | `10_Perception/04_usage.md` |
| `localization.backends` | 3 | `06_Localization/01_overview.md` |
| `control.controllers` | 7 | `09_Control/04_controller_algorithms.md` |
| `control.mounted` | 5 | `09_Control/04_controller_algorithms.md` |
| `control.checkers` | 5 | `09_Control/02_checkers.md` |
| `bt.xml` | 15 | `16_Navigator/03_bt_engine.md` |
| `bt.trees` | 13 | `16_Navigator/03_bt_engine.md` |
| `bt.node_models` | 2 | `16_Navigator/03_bt_engine.md` |
| `goal_issue.codes` | 11 | `05_Framework/12_geometry_safety.md` |
| `algo.pages` | 55 | `20_Other/08_algorithm_map.md` |
| `algo.full_sections` | 55 | `20_Other/08_algorithm_map.md` |
| `algo.with_image` | 55 | `20_Other/08_algorithm_map.md` |
| `bridge.max_message_mib` | 100 | `15_Bridge/grpc/01_overview.md` |
| `dock.approach_timeout` | 30.0 | `17_Tasks/18_charging.md` |
| `dock.undock_lin` | 0.05 | `17_Tasks/18_charging.md` |
| `dock.max_retries` | 3 | `17_Tasks/18_charging.md` |
| `recharge.return_percent` | 20.0 | `17_Tasks/18_charging.md` |
| `rgbd.support_timeout` | 3600 | `17_Tasks/17_native_rgbd_platform.md` |
| `rgbd.time_allowance_floor` | 20 | `17_Tasks/17_native_rgbd_platform.md` |
| `nav.survival_timeout` | 120 | `17_Tasks/04_configuration.md` |
| `yolo.tasks` | 8 | `10_Perception/07_vision_detection.md` |
| `yolo.previews` | 8 | `10_Perception/07_vision_detection.md` |
| `bt.tree_instances` | 19 | `16_Navigator/04_navigate_to_pose.md` |
| `bt.tree_distinct` | 18 | `16_Navigator/04_navigate_to_pose.md` |
| `bt.backup_default` | 0.3 | `16_Navigator/05_bt_plugins.md` |
| `bt.backup_tree` | 0.55 | `16_Navigator/05_bt_plugins.md` |
| `bt.spin_default` | 1.57 | `16_Navigator/05_bt_plugins.md` |
| `bt.spin_tree` | 0.6 | `16_Navigator/05_bt_plugins.md` |
| `pathvalid.skip_radius` | 1.0 | `16_Navigator/05_bt_plugins.md` |
| `mppi.blocks` | 12 | `09_Control/controller/02_mppi_controller.md` |
| `mppi.listed` | 9 | `09_Control/controller/02_mppi_controller.md` |
| `mppi.active` | 8 | `09_Control/controller/02_mppi_controller.md` |
| `status.thin` | 79 | `15_Bridge/rpcs/03_common_types.md` |
| `status.fine` | 110 | `15_Bridge/rpcs/03_common_types.md` |
| `params.names` | 1094 | `20_Other/02_contributing.md` |
| `autoviz.displays_default` | 14 | `13_Visualization/04_configuration.md` |
| `autoviz.displays_navigation` | 22 | `13_Visualization/04_configuration.md` |
| `autoviz.displays_atlas` | 11 | `13_Visualization/04_configuration.md` |
| `autoviz.displays_argus` | 10 | `13_Visualization/04_configuration.md` |
| `autoviz.displays_cartographer` | 6 | `13_Visualization/04_configuration.md` |
| `autoviz.displays_argus_traj` | 3 | `13_Visualization/04_configuration.md` |
| `autoviz.displays_far_planner` | 7 | `13_Visualization/04_configuration.md` |
| `autoviz.displays_radar` | 6 | `13_Visualization/04_configuration.md` |
| `autoviz.ws_port` | 8765 | `13_Visualization/04_configuration.md` |
| `ansible.modes` | 12 | `02_Installation/10_ansible_ops.md` |
| `ansible.roles` | 10 | `02_Installation/10_ansible_ops.md` |
| `ansible.playbooks` | 6 | `02_Installation/10_ansible_ops.md` |
| `autoloop.cloud_modules` | 9 | `18_Tools/10_autoloop.md` |

只验证措辞的 3 条（不是计数，页面只要还写着这句话就算过）：

| 事实 | 引用页 |
|---|---|
| `launch.sim_exit` | `04_Running/03_autonomy_process.md` |
| `bridge.tls_fallback_note` | `15_Bridge/grpc/01_overview.md` |
| `bridge.health_config` | `15_Bridge/grpc/01_overview.md` |

当前没有「只核仓库」的条目：每一条都在页面上找到了可比的字面值。

章覆盖：19 个编号章每个至少 1 条事实（01、02、03、04、05、06、07、08、09、10、11、12、13、14、15、16、17、18、20），缺章时脚本直接失败；19 常见问题与 20 参考页按检索使用，豁免。

键名用 `<域>.<对象>` 的形式，便于失败信息里直接定位；新增一条时，先在 `FACTS` 里加一行，
再写引用它的正文。反过来做的话，正文先出现，脚本就管不到它。

## 三类失败怎么处理

| 失败信息 | 含义 | 处理 |
|---|---|---|
| `repo has X, docs assume Y` | 仓库变了，期望值过时 | 确认新值合理，改 `FACTS` 里的常量，再改正文 |
| `pattern not found on <page>` | 页面措辞改了，匹配式失效 | 补匹配式；不要为了通过而删掉匹配 |
| `derive failed: …` | 推导逻辑与仓库结构脱节（文件被挪走、被改名） | 重写 `derive` 函数 |

第二行最容易被误处理：把匹配式删掉确实能让脚本变绿，但那条事实从此只核仓库、不核页面。

## 它不覆盖什么

| 不覆盖 | 原因 |
|---|---|
| 未登记的新数字 | 脚本只跑清单里的事实 |
| 数值本身是否合理 | 只比「页面与仓库是否一致」，不比「0.25 是不是好参数」 |
| 中文数字与「约」「多」 | 需要人判；写成阿拉伯数字才能被盯住 |
| 语义一致性 | 两处都说 8，但说的不是同一件事，脚本看不出来 |

第三行是最常踩的：正文写「二十余个」时，脚本无从核对；改成「19 个」之后才进入可核范围。

## 小结

规模数字要么可被重算，要么就不写。这套脚本把「可重算」落成 114 条登记：仓库侧给推导方法，
页面侧给匹配式，两侧都要一致才算通过。数字写中文、写成约数、或只在一个页面出现却不登记，
都会掉出保护范围。

## 延伸阅读

- 门禁全表与自查命令：[写作规范](../STYLE.md)
- 源码路径与证据引用审计：[相关链接](06_links.md)
- 字段参考的自动生成：[字段参考](../14_Commsgs/fields/index.md)
