# Planner Server 全局代价地图日志

[PlannerServer 构造函数](../src/planner_server.cpp#L468)在创建全局代价地图后，将 `global_costmap.global_costmap` 的日志级别从 WARN 调为 INFO。配置、插件加载、订阅地图和静态层调整尺寸等信息可见。保留 WARN 及更高级别的输出。局部代价地图和 `planner_server` 自身的 DEBUG 日志不变。无新增参数。

本工作区使用符号链接安装。执行 `cmake --build build/nav2_planner --target planner_server -j 2` 后，重启独立的 planner_server 或承载它的 Nav2 容器生效。切换到不同尺寸的地图时，在启动日志中搜索 `[global_costmap.global_costmap]: StaticLayer: Resizing costmap`。同尺寸地图未触发尺寸调整时，不能仅靠该日志判断切换是否成功。

2026-12-15 在默认命名空间下验证了组件化 Nav2。启动和三次切图的 INFO 尺寸记录均与 GetCostmap 一致。未验证带命名空间前缀的日志器和真机运行。见[测试报告](test_reports/20261215_global_costmap_info/report.md)。
