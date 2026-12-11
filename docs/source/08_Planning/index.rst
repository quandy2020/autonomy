Planning 路径规划
=================

``autonomy/planning`` 是全局路径规划子系统，接口与主流实现对齐：代价地图输入、规划器
插件按 id 选择、平滑与简化作为后处理。

新手按「架构 → 规划器总览 → NavFn」阅读；要选算法或对比性能，直接看综述。

.. toctree::
   :maxdepth: 2

   规划指南 <00_guide>
   规划架构 <01_architecture>
   规划器总览 <02_planner_algorithms>
   NavFn 规划器 <03_navfn>
   Dijkstra 规划器 <04_dijkstra>
   Theta* 规划器 <05_theta_star>
   FAR：增量可见性图规划器 <06_far_planner>
   TARE 探索规划 <07_tare_exploration>
   覆盖作业规划（Fields2Cover） <08_coverage_fields2cover>
   规划综述 <09_survey>
