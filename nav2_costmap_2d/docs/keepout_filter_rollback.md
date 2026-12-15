# Keepout Filter 掩码更新回退

在 `cleaner` 的 `d28f2625` 上反向应用 `8620c9da` 的四个文件差异。两个头文件、插件实现和单测均恢复到合并 `399275c3` 的第一父提交 `6a40f015`。同一合并中的 Smac 日志修正 `39483270`，以及 `3e1b09a6` 中的 `nav2_map_server` 心跳隔离和 `nav2_util` 组件关停修复，仍为当前版本。

## 当前行为

- [KeepoutFilter::maskCallback](../plugins/costmap_filters/keepout_filter.cpp) 收到掩码后会替换本地栅格，包括内容相同的重复发布。
- [CostmapFilter::updateBounds](../plugins/costmap_filters/costmap_filter.cpp) 只记录机器人位姿。[`LayeredCostmap::updateMap`](../src/layered_costmap.cpp) 使用各层提供的更新边界，Keepout Filter 在当前窗口内计算掩码成本。新掩码本身不会触发整图重算，窗口外新增或移除的禁行格要等对应区域纳入更新窗口后才会反映在组合代价地图上。
- 回退同时移除了与整图刷新和重复掩码去重绑定的回归用例。既有的掩码重发、窗口交叠和坐标变换测试继续适用。
- 参数及默认值沿用 [CostmapFilter::onInitialize](../plugins/costmap_filters/costmap_filter.cpp)。`enabled` 默认为 `true`，`transform_tolerance` 默认为 `0.1 s`，`filter_info_topic` 由部署配置提供。运行环境加载新实现需要重新编译并重启承载代价地图的节点或组件容器。

## 诊断

先用 `ros2 topic info --verbose <mask_topic>` 核对掩码发布者和 QoS，再查看 costmap 日志中的 `Received filter mask` 或 `New filter mask arrived`，确认订阅已收到掩码。在 RViz 同时查看掩码和组合代价地图，结合当前更新窗口判断掩码变化何时进入组合图。窗口外变化可能延后，重复发布也可能再次出现 `Updating old filter mask` 日志。

## 实际验证

ROS 2 Humble 下编译了 `nav2_costmap_2d`、`nav2_map_server` 和 `nav2_util`。Keepout Filter 的 7 个既有用例通过，采样确认新掩码到达后 `updateBounds` 沿用传入的窗口。两项地图切换心跳测试通过。膨胀层的两处断言失败在回退前源码上同样复现，地图组件容器关停复测仍以 SIGSEGV 退出。构建、测试及复测详情见[测试报告](test_reports/keepout-rollback-2026-12-14/report.md)。完整部署与实机运行尚未验证。
