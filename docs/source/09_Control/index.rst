Control 运动控制
================

``autonomy/control`` 是局部运动控制子系统：输入全局路径，输出速度指令。接口与主流实现
对齐，检查器与平滑器是独立可组合的部件。

新手按「指南 → 架构 → 控制器总览」阅读；要判断到点与卡住，看检查器；要消除顿挫，看
平滑器。

.. toctree::
   :maxdepth: 2
   :titlesonly:

   指南 <00_guide>
   模块架构 <01_architecture>
   检查器总览 <02_checkers>
   检查器专题 <checker/index>
   速度平滑器 <03_velocity_smoother>
   平滑器实现 <smoother/index>
   控制器总览 <04_controller_algorithms>
   控制器专题 <controller/index>
   综述 <05_survey>
