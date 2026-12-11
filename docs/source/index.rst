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

============
Autonomy
============

`Autonomy <https://github.com/quandy2020/autonomy>`_ 是面向移动机器人的 C++ 整机栈：通信、定位、建图、规划、控制、感知与仿真。

.. figure:: ../assets/autonomy_architecture.png
   :align: center
   :width: 85%

   系统分层（云服务 → 应用 → 软件核心 → 硬件）

章节编号由 toctree 自动派生；标题不写数字，交叉引用用标题链接。规则见 :doc:`STYLE`。

从哪读起
--------

文档按「章」组织，每章第一页是导航页。下面按目标给最短路线，与本职无关的章节可以跳过。

.. list-table::
   :header-rows: 1
   :widths: 18 50 32

   * - 目标
     - 路线
     - 读完能做到
   * - 先把系统跑起来
     - :doc:`安装：快速安装 <02_Installation/02_quickstart>` → :doc:`运行：快速运行 <04_Running/02_quickstart>` → :doc:`运行验证 <04_Running/07_verification>`
     - 在本机或容器里跑通一整套栈，并判断它是否健康
   * - 摸清数据的走向
     - :doc:`通信架构 <03_Communication/01_architecture>` → :doc:`通道 <03_Communication/03_channel>` → :doc:`框架架构 <05_Framework/03_architecture>`
     - 说清一条传感器数据从驱动到算法经过哪几层
   * - 调定位与地图
     - :doc:`定位概览 <06_Localization/01_overview>` → :doc:`定位数学原理 <06_Localization/03_math>` → :doc:`代价地图 <07_Map/03_costmap2d>`
     - 选对后端，分清「不输出位姿」与「输出位姿但漂」
   * - 改规划与控制
     - :doc:`规划器总览 <08_Planning/02_planner_algorithms>` → :doc:`控制器总览 <09_Control/04_controller_algorithms>` → :doc:`单点导航树 <16_Navigator/04_navigate_to_pose>`
     - 换算法只改插件与配置，不动上层
   * - 接业务与云端
     - :doc:`桥接架构 <15_Bridge/02_architecture>` → :doc:`服务总览 <15_Bridge/rpcs/02_service_overview>` → :doc:`消息体系 <14_Commsgs/01_overview>`
     - 把导航、回充、巡检包装成外部接口
   * - 上板与交付
     - :doc:`嵌入式板端 <02_Installation/09_embedded_board>` → :doc:`多进程栈 <04_Running/03_autonomy_process>` → :doc:`安装故障排查 <19_FAQs/02_installation>`
     - 交叉编译、部署、现场定位故障

三条阅读约定
~~~~~~~~~~~~

- 每章第一页是导航页：本章解决什么、阅读顺序、常见误区、自检清单，先读它再跳章内页面。
- 每页结尾都有「小结」与「延伸阅读」；顺着延伸阅读走，可以只读需要的那一支。
- 专题页按「问题、数学、数据流与接口、参数、使用指南、失败模式」的顺序组织，查参数直接翻「参数」一节。

随手查
~~~~~~

- autolink 命令行：:doc:`autolink 命令行参考 <18_Tools/06_autolink_tools>`
- 常见故障：:doc:`安装故障排查 <19_FAQs/02_installation>`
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

  入门指引 <01_Instructions/index>
  安装构建 <02_Installation/index>
  通信层 <03_Communication/index>
  运行部署 <04_Running/index>
  框架核心 <05_Framework/index>
  定位 <06_Localization/index>
  地图 <07_Map/index>
  规划 <08_Planning/index>
  控制 <09_Control/index>
  感知 <10_Perception/index>
  预测 <11_Prediction/index>
  仿真 <12_Simulation/index>
  可视化 <13_Visualization/index>
  消息定义 <14_Commsgs/index>
  通信桥接 <15_Bridge/index>
  导航编排 <16_Navigator/index>
  导航任务 <17_Tasks/index>
  开发工具 <18_Tools/index>
  常见问题 <19_FAQs/index>

参考与规约
----------

下列文档不进入主编号序列：它们是按需查阅的规约与索引，放在隐藏 toctree 中，
不授予编号，避免打断「第 N 章」的连续性。

.. toctree::
   :hidden:

   其他 <20_Other/index>
   文档写作规范 <STYLE>

