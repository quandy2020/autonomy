.. Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)

.. Licensed under the Apache License, Version 2.0 (the "License");
   you may not use this file except in compliance with the License.
   You may obtain a copy of the License at

..      http://www.apache.org/licenses/LICENSE-2.0

.. Unless required by applicable law or agreed to in writing, software
   distributed under the License is distributed on an "AS IS" BASIS,
   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
   See the License for the specific language governing permissions and
   limitations under the License.

========
Autonomy
========

`Autonomy <https://github.com/quandy2020/autonomy>`_ 是面向移动机器人的 C++ 整机栈：通信、定位、建图、规划、控制、感知与仿真。

.. figure:: ../assets/autonomy_architecture.png
   :align: center
   :width: 85%

   系统分层（云服务 → 应用 → 软件核心 → 硬件）

文档按**代码模块**组织：一个顶层目录对应一个章，章名就是目录名。章内骨架页位置固定
（指南 → 概览 → 快速开始 → 使用 → 接口 → 架构 → 运维），实现册排在 20 号之后按需增补。
章节编号由 toctree 自动派生；标题不写数字，交叉引用用标题链接。规则见 :doc:`STYLE`。

按角色找入口
------------

先确认要改哪个目录，再进对应章。与本职无关的章可以整章跳过。

.. list-table::
   :header-rows: 1
   :widths: 20 44 36

   * - 你要做的事
     - 从哪进
     - 读完能做到
   * - 新人上手、跑通最小闭环
     - :doc:`快速指南 <00_Start/01_quickstart>` → :doc:`快速安装 <01_Build/02_quickstart>` → :doc:`快速运行 <02_Run/02_quickstart>`
     - 在本机或容器里跑通整套栈，并判断它是否健康
   * - 改定位与地图
     - :doc:`定位选型 <03_autonomy/localization/00_guide>` → :doc:`定位使用指南 <03_autonomy/localization/04_usage>` → :doc:`代价地图 <03_autonomy/map/03_costmap2d>`
     - 选对后端、改对参数，分清「不输出位姿」与「输出位姿但漂」
   * - 改规划与控制
     - :doc:`规划器总览 <03_autonomy/planning/02_planner_algorithms>` → :doc:`控制器总览 <03_autonomy/control/04_controller_algorithms>` → :doc:`单点导航树 <03_autonomy/task/navigator/04_navigate_to_pose>`
     - 换算法只改插件与配置，不动上层；参数与失败面先看各页的参数节
   * - 改任务编排
     - :doc:`任务概览 <03_autonomy/task/01_overview>` → :doc:`行为树引擎 <03_autonomy/task/navigator/03_bt_engine>`
     - 新增任务类型、改执行模式不动其它域
   * - 接驱动与底盘
     - :doc:`底盘驱动与安全门控 <06_autodriver/01_chassis_hal>`
     - 说清传感采集到执行指令的链路与门控条件
   * - 接业务与云端
     - :doc:`桥接架构 <03_autonomy/bridge/02_architecture>` → :doc:`服务总览 <03_autonomy/bridge/rpcs/02_service_overview>` → :doc:`消息概览 <05_automsgs/01_overview>`
     - 把导航、回充、巡检包装成外部接口
   * - 做机械臂
     - :doc:`机械臂操作栈 <09_automanip/01_manipulation>`
     - 跑通规划、执行与 OCP 示例
   * - 仿真与评测
     - :doc:`autosim <07_autosim/06_autosim>` → :doc:`benchmark <11_benchmark/01_benchmark>`
     - 无实车复现任务并产出对比指标
   * - 上板与交付
     - :doc:`板端与批量部署 <01_Build/06_embedded_ops>` → :doc:`多进程栈与容器运行时 <02_Run/03_process_docker>` → :doc:`安装故障排查 <12_FAQ/02_installation>`
     - 交叉编译、部署、现场定位故障

三条阅读约定
~~~~~~~~~~~~

- 每章第一页是导航页：本章解决什么、阅读顺序、常见误区、自检清单，先读它再跳章内页面。
- 每页结尾都有「小结」与「延伸阅读」；顺着延伸阅读走，可以只读需要的那一支。
- 专题页按「问题、数学、数据流与接口、参数、使用指南、失败模式」的顺序组织，查参数翻「参数」一节；只记得键名就查参数速查。

随手查
~~~~~~

- autolink 命令行：:doc:`autolink 工具 <04_autolink/08_tools>`
- 消息字段：:doc:`字段参考 <05_automsgs/11_reference/index>`
- 参数定义页：:doc:`参数速查 <12_FAQ/08_param_index>`
- 常见故障：:doc:`安装故障排查 <12_FAQ/02_installation>`
- 写作规范：:doc:`文档写作规范 <STYLE>`

本地预览文档
------------

.. code-block:: bash

   git clone --recurse-submodules https://github.com/quandy2020/autonomy.git
   cd autonomy/docs && python3 -m sphinx -b html source build

章节
----

.. toctree::
  :maxdepth: 1
  :numbered:

  入门 <00_Start/index>
  安装构建 <01_Build/index>
  运行部署 <02_Run/index>
  Autonomy 核心栈 <03_autonomy/index>
  Autolink 通信层 <04_autolink/index>
  Automsgs 消息体系 <05_automsgs/index>
  Autodriver 驱动与底盘 <06_autodriver/index>
  Autosim 仿真 <07_autosim/index>
  Autoviz 可视化 <08_autoviz/index>
  Automanip 机械臂 <09_automanip/index>
  Autoloop 数据闭环 <10_autoloop/index>
  Benchmark 评测 <11_benchmark/index>
  常见问题 <12_FAQ/index>

参考与规约
----------

下列文档不进入主编号序列：它们是按需查阅的规约与归档，放在隐藏 toctree 中，
不授予编号，避免打断「第 N 章」的连续性。

.. toctree::
   :hidden:

   规约与归档 <Meta/index>
   文档写作规范 <STYLE>
