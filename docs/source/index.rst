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

`Autonomy <https://github.com/quandy2020/autonomy>`_ 是面向移动机器人的 C++ 整机栈：通信、定位、建图、规划、控制、感知与仿真等。推荐从下方「入门指引」读起。`源码 <https://github.com/quandy2020/autonomy>`_

.. figure:: ../assets/autonomy_architecture.png
   :align: center
   :width: 85%

   系统分层（云服务 → 应用 → 软件核心 → 硬件）

章节编号由下面的 toctree 在构建时派生：标题文本不写数字，编号顺序等于 toctree
与标题的书写顺序，重排章节后编号自动重排。正文引用章节请用 ``:numref:``，
不要手写「见 x.y 节」。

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

