Map 地图模块
============

``autonomy/map`` 是环境地图子系统：占据栅格给结构，代价地图给代价，多层栅格给地形，
语义层给规则。上层规划与控制都建立在这四者之上。

新手按「架构 → 组件总览 → 代价地图」阅读；要判断用哪种表示，直接看综述。

.. toctree::
   :maxdepth: 2

   指南 <00_guide>
   模块架构 <01_architecture>
   地图组件 <02_map_components>
   Costmap2D 代价地图 <03_costmap2d>
   GridMap 多层栅格 <04_grid_map>
   ESDF 距离场 <06_esdf>
   地图表示综述 <05_survey>
