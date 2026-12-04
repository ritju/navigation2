# Nav2 组件容器的有序停止与析构

## 本次发现

2026-12-04 在用户已启动的整套 Nav2/Gazebo/Cartographer 环境中执行大地图切换。
原容器在 LoadMap 进行中直接收到 SIGINT 后，以 **-6（SIGABRT）** 退出。
日志显示生命周期节点的 preshutdown 清理与管理器的 bond/reset 同时发生，出现重复
transition、`CRITICAL FAILURE`，随后有线程在失效的 ROS context 上创建定时器并抛异常。
GDB 附加被当前环境拒绝；本结论来自退出码、日志时序与本地源码，不声称获得了崩溃栈。

原实现的主函数在 `rcl_shutdown` 后等待 150 ms 再 `_Exit(0)`；组件管理器析构也直接
`_Exit(0)`。前者给仍在运行的回调留下了访问失效 context 的窗口，后者跳过了组件析构，
因此“进程退出码 0”不能用作“析构正常”的证据。

## 最终顺序

入口：`src/component_container_isolated.cpp`；组件所有权与线程释放：
`include/nav2_util/component_manager_isolated.hpp`。

1. `rclcpp::init(..., SignalHandlerOptions::None)` 不安装默认的立即 shutdown 处理器。
   自定义 SIGINT/SIGTERM 处理器只设置 `volatile sig_atomic_t` 标志。
2. 容器主执行器每次最多等待 50 ms；发现停止标志后，在 ROS context **仍有效**时，
   调用同一命名空间的 `lifecycle_manager_navigation/manage_nodes` 的 SHUTDOWN。
3. 等待 `map_server/get_state` 服务响应，排空已经执行中的同步 LoadMap/响应发送。
   这是为了避免管理器内部较短的 GetState 超时：注入 4.5 秒发布延迟时，该超时也曾
   导致服务清理失败。随后调用 localization manager 的 SHUTDOWN。
4. 从主执行器移除组件管理器，cancel/join 全部组件执行线程，释放执行器，再释放
   组件实例。map_server、controller、planner、costmap 等析构均发生在有效 context 上。
5. 释放主执行器，最后调用 `rclcpp::shutdown()`，正常返回 0。

停止路径使用临时 ROS 节点 `<container名>_shutdown`，不继承容器的全局节点名重映射和
参数覆盖。管理器名字沿用本仓库标准 Nav2 名字，命名空间随容器。不存在的管理器等待
1 秒后跳过，以支持只装载部分组件的容器。nav manager 请求、地图服务排空和 loc manager
请求各最多等待 30 秒。上下文已被外部关闭，或上述请求失败/超时时，用 `_Exit(2)` 报告
非正常停止，不将这种失败兜底记作干净析构。

不在 Context 的 preshutdown 回调中销毁组件执行器；避免在 context 内部锁持有期间
cancel/join/释放节点。默认与 `--use_multi_threaded_executor` 共用同一释放顺序，实测为
默认单线程组件执行器。组件卸载服务继续单独停止并移除对应组件执行器。

## 构建、启用及日志

```bash
cmake --build build/nav2_util --target component_container_isolated -j 2
```

需要重启 Nav2 容器后生效。已运行进程不会因为重新编译自动替换其内存中的实现。
配套 launch 停止预算见
[nav2_bringup 停止预算](../../../nav2_bringup/docs/composed_shutdown.md)。

正确日志顺序：

```text
Stop requested; shutting down with ROS context still valid
Lifecycle shutdown complete: lifecycle_manager_navigation
Lifecycle shutdown complete: lifecycle_manager_localization
Stopping component executors before component destruction
[各组件]: Destroying
All components destroyed with context still valid
process has finished cleanly
```

如果出现 `Lifecycle shutdown failed`、`Timed out waiting for in-flight map service`、
非零退出码、SIGTERM/SIGKILL 升级或缺少最后的组件释放日志，需要作为失败继续诊断。
进程退出后还应检查旧子进程消失、重新启动的生命周期节点恢复 ACTIVE、辅助节点没有重复。

## 验证与边界

整套 Nav2 已在 4111×2815、6000×4000 地图切换进行中三次直接 SIGINT，修复后分别约
**3.349 秒、4.079 秒、5.567 秒**退出，无信号升级、无残留子进程，分别约
**11.176 秒、12.238 秒、15.495 秒**
重新就绪。日志记录 map_server、controller、planner、behavior、bt_navigator、smoother、
velocity_smoother、collision_monitor、waypoint_follower、local_costmap 及两个管理器的析构。

另有独立 domain 的自动回归：组件化装载 map_server + localization manager，在地图
`rcl_publish()` 中注入 4.5 秒阻塞，发 SIGINT，要求在途 LoadMap 成功、正常退出 0、
执行 map_server 析构、完整释放组件，且没有 transition 失败或 CRITICAL FAILURE。
测试位于 nav2_map_server 的 `test/stress/component_shutdown_regression.py`，注册为
`test_composed_map_switch_shutdown`。

完整现场测试与实际记录见
[大地图切换文档](../../nav2_map_server/docs/map_switch_reliability.md)。没有验证 Fast DDS、
SROS2、任意第三方插件、持续涌入新请求的对抗负载、永久卡死的用户回调、外部直接调用
context shutdown、启动尚未完成时停止或 SIGKILL 下的清理。默认顺序解决了本次已复现的
Nav2 停止竞争，不将它表述为所有插件和所有故障情况下均能完成析构。
