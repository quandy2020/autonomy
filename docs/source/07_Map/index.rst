Map 地图模块
============

``autonomy/map`` 是环境地图子系统：占据栅格给结构，代价地图给代价，多层栅格给地形，
语义层给规则。上层规划与控制都建立在这四者之上。

新手按「架构 → 组件总览 → 代价地图」阅读；要判断用哪种表示，直接看综述。

.. toctree::
   :maxdepth: 2

   地图指南 <00_guide>
   地图架构 <01_architecture>
   地图组件总览 <02_map_components>
   代价地图 <03_costmap2d>
   多层栅格地图 <04_grid_map>
   ESDF 距离场 <05_esdf>
   地图表示综述 <06_survey>
