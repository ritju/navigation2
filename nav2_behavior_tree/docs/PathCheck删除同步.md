# 多点导航的 PathCheck 删除同步

同一批任务点共用时间戳。此前 PathCheck 删点只改了黑板，RemovePassedGoals 下一次执行会用内部旧队列把点写回来。现在由两个 BT 插件在同一黑板上交接本次删除项，保留原来的目标索引和规划窗口。

## 工作流程

1. [PathCheckAction](../plugins/action/path_check_action.cpp) 发请求时保存 `nav_mission_generation_id`，并保留请求数组。响应返回时核对任务 ID、末点时间戳和当前队列。允许机器人在检查期间已经走过一个前缀。任务抢占、垃圾插入刷新时间戳、重排或其他不兼容改写会使旧结果失效。没有任务 ID 的旧树使用 0，隔离能力依赖时间戳和队列校验。
2. [有序差集](../include/nav2_behavior_tree/path_check_update.hpp) 按完整 PoseStamped 匹配请求与返回值，按出现次数处理相同目标。扣除已走过的前缀，将删除位置和原位姿按批次存入黑板 `path_check_update`，并从当前黑板队列剔除对应项。不会写回异步请求里的历史前缀。
3. [RemovePassedGoals](../plugins/action/remove_passed_goals_action.cpp) 下次执行时取走并清空待处理批次。若本轮重载了任务，直接沿用已过滤的黑板队列。其余情况校验任务、时间戳、删除位置和位姿，再按批次顺序从内部队列删除。之后继续原有的经过点判定与 GPP 输出。删除操作本身不会加入经过索引、清空历史进度或请求重规划。

服务端约定是从请求中按顺序删除命中点，并原样返回未检查尾部。[全局地图过滤](../../../capella_path_check/docs/目标点过滤.md)在距离为负时遍历全部剩余点，差集仍校验顺序及位姿。非负距离下从上一保留点累计距离，检查完首个超过距离的点才停止。差集校验沿用该边界，发现其后的尾部被截断或改写则拒绝整批结果。服务端若更改遍历规则，应同步调整校验和测试。完全相同的无索引点可保留正确数量，单靠现有返回数组无法还原被删的是哪一次相同出现。

## 全部占用和垃圾插入点

同任务的有效删除结果可以覆盖全部剩余点。此时 PathCheckAction 将 `goals` 写为空，保留原有的任务一致性和检查范围校验。只有 Remove 管理运行中的 `gpp_goals`。它下次读取到空输入时消费待处理更新，清空内部任务队列和 GPP 窗口。两个插件都保留黑板 `path` 和路径所属的任务代次。全占用后没有额外的重试状态，也不会自动恢复已删除的点。

### 同任务插入时保留原进度

[多点导航器](../../nav2_bt_navigator/src/navigators/navigate_through_poses.cpp#L248)在接收任务时按原数组顺序将零基索引写入 Z，并更新任务代次。调用方无需标记 Z。即使普通点的 XY 和方向完全相同，也按原始出现位置区分。此约定仍占用导航内部的 Z 字段。

[InsertGarbagePose::emitOutputGoals](../plugins/action/insert_garbage_pose_action.cpp#L5471)统一处理批量插入与沿已有方向追加的输出。沿用普通目标的原始 Z 和插入点的负值标记，只统一刷新时间戳。插入点 G 和延伸点 E 的 Z 均为 -1。插件裁剪普通点时不会补报经过消息，也不会将剩余普通点重新编号。

[RemovePassedGoals::reloadMissionIfChanged](../plugins/action/remove_passed_goals_action.cpp#L536)按下表处理非空队列。进度归属由任务代次决定，尾部时间戳用于识别队列刷新。

| 输入变化 | 经过索引 | 队列和规划窗口 |
|---|---|---|
| 非零任务代次相同，尾部时间戳变化 | 保留累计历史 | 复制新队列，重置 GPP 窗口、终点锁定和 TEB 缓存，重新输出 |
| 任务代次变化，包括同时间戳抢占 | 清空 | 按新任务初始化 |
| 任务代次和尾部时间戳均相同 | 保留 | 继续经过判定，消费匹配的 PathCheck 删除批次 |
| 无有效任务代次 | 沿用旧的时间戳重置规则 | 无法保证跨时间戳保留进度 |

重载时黑板队列已经包含此前的删除结果，不重放旧批次。只有旧树仍通过队首时间戳跳变清空历史。[GlobalUpdatedGoal](../plugins/condition/globally_updated_goal_condition.cpp#L50)检测到 GPP 首点时间戳变化后触发重规划。仅当经过新的普通目标时才发布累计索引。若经过最后一个无索引点，Remove 在同一轮清空两路目标，普通任务终点的处理保持不变。

## 配置与诊断

`check_distance` 单位为米，BT 默认 8，[Capella 多点树](../../../capella_ros_launcher/behavior_trees/navigate_through_poses_w_replanning_and_recovery.xml#L38) 现配置 -1 进行全量检查。负值模式须同时更新服务端、PathCheckAction 插件和 XML。部署时需同时更新 InsertGarbagePose、RemovePassedGoals 与此前的 PathCheckAction，重启加载这些动态库的导航进程。默认多点树没有启用插入节点，验证插入时通过单次 Action 使用测试树。

- 插入后检查 `output_goals emit reason=batch_insert` 或 `open_ray_chain`、`queue refreshed` 日志中的任务 ID 和 passed 数量，以及后续规划目标。新任务应出现 `mission changed` 和 `passed=0`。
- 服务端 `PathCheck done` 的 `center_removed` 或 `line_removed` 非零时，查看 `RemovePassedGoals: PathCheck removed=... remaining=...`。检查后首次加载队列时已包含过滤结果，无需重复执行删除。
- `stale mission or garbage insertion` 表示旧任务或队列已改写。`incompatible queue or result` 表示队列或返回数据不符合删除约定。可对照 `checked_path`、`removed_plan` 和 `passed_pose_indexes` 排查，其中 `removed_plan` 可视化会把 Z 清零。
- 现有 XML 中 Remove 在 PathCheck 之前运行，GPP 在下一次有效 Remove 更新。TF 失败时沿用原来的提前返回逻辑。两次 tick 之间的旧窗口仍可能被规划使用。此次没有调整行为树调度、FollowPath 或恢复流程。
- 全占用时可核对服务端检查前后数量、Remove 的 `input_goals empty, reset and return SUCCESS` 和黑板两路输出。有订阅者时服务端会发布空 `checked_path`，Remove 不发布空 `removed_plan`，后者可能保留上次结果。

## 验证

[全局地图全量检查回归](../../../capella_path_check/docs/test_reports/20261228_global_filter_0747/report.md)覆盖远端目标删除、有限距离兼容、ROS 联合测试及大地图耗时。

[插入进度修复与全量回归](test_reports/20261228_progress_0715/report.md)覆盖 12 项单元测试、25 项 ROS 联合测试及 Gazebo 导航。插入前已上报 [0]，裁剪 1 至 3 并插入 G、E 后规划器收到 [G,E,4,5]，依次剔除 G、E 时没有额外进度，普通点上报 [0,4]、[0,4,5]。联合测试另覆盖删除批次尚未消费时插入、同时间戳抢占、旧树回退。未验证实车和多批连续追加。

[全占用与 GarbagePose 回归报告](test_reports/20261228_path_check_garbage_0638/report.md)包括真实插入插件、PathCheck 服务和 Remove 的联合测试。测试采用合成地图和位姿。覆盖已占用及经过剔除、同位置普通点、最后一个垃圾点以及普通点进度。该批测试未运行完整行为树。

[修复后的 Gazebo 回归报告](test_reports/20261228_nav_regression_0655/report.md)记录了 7 次导航。分散、连续及仅保留终点三组的规划与经过索引一致。起始全占用和途中持续全占用分别发出 14、13 次空规划请求后自行中止，未重发被剔除的目标。途中临时全占用时，障碍移除后原路径执行成功。单次指定插入测试树后，G、E 触发重规划并依次退出队列，未产生经过消息。普通点原索引 4、5 被改写为 2、3，且累计消息丢失先前的 0。这是本次原索引修复前的复现结果。

[测试报告及原始数据](test_reports/20261228_path_check_sync/report.md)记录了 9 项单测和 9 项 ROS 2 联合测试。三类占用均正确剔除，检查范围外的占用点均保留，延迟返回时上报从 `[0]` 推进至 `[0,3]`。该批测试未运行完整导航行为树。

[修复前的 Gazebo 多点导航与随机占用测试](test_reports/20261228_live_nav_0432/report.md)使用已启动的完整导航栈。9 个部分占用任务共保留 45 点，规划器目标和累计经过索引一致，最长连续剔除 125 点。两次全占用均保留旧队列。起点全占用时规划器仍收到全部 7 点，行驶途中剩余 8 点全部占用时仍输出原队列。测试端取消了两次任务，未验证自主恢复、实车和长期运行。
