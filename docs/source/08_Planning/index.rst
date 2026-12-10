Planning 路径规划
=================

``autonomy/planning`` 是全局路径规划子系统，接口与主流实现对齐：代价地图输入、规划器
插件按 id 选择、平滑与简化作为后处理。

新手按「架构 → 规划器总览 → NavFn」阅读；要选算法或对比性能，直接看综述。

.. toctree::
   :maxdepth: 2

   指南 <00_guide>
   模块架构 <01_architecture>
   规划器总览 <02_planner_algorithms>
   NavFn 规划器 <03_navfn>
   Dijkstra 规划器 <04_dijkstra>
   Theta* 规划器 <05_theta_star>
   规划综述 <06_survey>
   FAR 增量可见性图 <07_far_planner>
