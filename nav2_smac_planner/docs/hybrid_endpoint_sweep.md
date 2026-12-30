# Hybrid A* 起步、驶入与平滑路径检查

2026-12-29 · [验证报告](test_reports/20261229_endpoint/report.md) · [仿真地图叠图](test_reports/20261229_endpoint/endpoint.png) · [PlannerServer 末段策略](../../nav2_planner/docs/terminal_straight_and_final_segment_validation.md)

## 输出规则

SmacPlannerHybrid 优先采用平滑结果。平滑返回失败或平滑候选的待检查区域受阻时，插件使用同次搜索的原始路径，单独裁尾并重新验证。原始路径也受阻就返回空路径。未启用平滑时直接验证原始路径。所有分支都保留真实起点和第一个离散位姿间的连接检查。**Hybrid 失败后禁止改用直线连接。** FastPath 生成前的严格直线检查仍覆盖整段。

每次调用 Hybrid 插件都检查该次调用的两端。2026-12-30 起，如果回溯路径采用了[自适应运动基元](hybrid_adaptive_motion_primitives.md)，插件在裁尾后检查整段，包括平滑失败时的原始路径。多点拼接时，PlannerServer 对最终保留的末段按其来源复查，Hybrid 使用该段的实际起点及裁剪后的终点，严格直线仍查整段。之前已经通过的各段不会在提交时全部重扫。未采用补充动作的路径中间部分仍有搜索节点和原平滑器的代价检查，额外的连续车身复查只覆盖两端。允许局部规划器调整中间轨迹意味着中间段可能仍需重规划或停车。

## Hybrid 起点离散与真实位姿衔接

[插件入口](../src/smac_planner_hybrid.cpp)从本次搜索地图读取两轴原点和分辨率。启用降采样时，搜索坐标对应降采样地图。5 cm、10 cm 或其他分辨率都使用同一公式，无需切换参数。没有修改代价地图分辨率、转弯半径、运动模型选择、目标航向取整或直线检查策略。

- **起点航向**先归一到 [0, 2π)，再按 `std::lround(yaw / (2π / N)) % N` 选最近方向，跨过第 N 档时回到 0。N 来自 `angle_quantization_bins`，必须为正，现有配置为 72。最大离散误差为半档，即 2.5°。搜索首姿态仍使用离散航向。
- **起点 XY** 用 `worldToMap` 确定节点键，运动计算用 `(world - origin) / resolution - 0.5`。以 float 保存起点时，将舍入结果约束在原格的半开区间。启发式初始化从整数键取格号，同键目标不会覆盖起点位姿。节点键空间及基础原语数量保持不变，访问顺序与迭代次数可能改变。
- **栅格归属** 使用 [gridCell](../include/nav2_smac_planner/continuous_grid.hpp)。两轴分别验证 `[-0.5, size - 0.5)`，再取 `floor(value + 0.5)`。[普通扩展](../src/node_hybrid.cpp)、[解析扩展](../src/analytic_expansion.cpp)按实际保存的浮点位置生成 Hybrid 节点键。[中心与扫掠采样](../src/collision_checker.cpp)使用相同边界，避免靠近原点的半格被误拒或一轴出图后落入下一行。共享碰撞检查器的边界处理也作用于 Lattice，Lattice 自身的节点键规则保持原样。
- **衔接检查** 在搜索前用原始地图和带 padding 的轮廓，对真实起点到搜索首姿态做一次连续扫掠，包含同位置的小角度旋转。保留原有起点轮廓检查、普通节点碰撞检查、搜索期转弯加密、平滑与裁尾后的输出复查。即便关闭 `enable_endpoint_sweep`，入口与输出检查仍执行。无新增 YAML 参数，重新构建相应插件并重启规划进程后生效。

### 起步失败日志

- `[HybridSweep] stage=start_link` 表示搜索前的真实位姿衔接受阻。查看 `part`、`yaw_rad`、原始地图的 `cell` 和 `cost`。出图或几何无效时可能没有命中格，值为 −1。日志中的 `resolution` 为搜索地图的米/格。
- `[HybridStart] iterations=1` 仅在首轮实际扩展后失败时打印。包含模型、搜索分辨率、整数格、连续格、请求与搜索航向（弧度）和起点编号。按 forward、left、right 列出动作，允许倒车时另含三种 reverse 动作。原因包含 `outside`（中心越界）、`visited`（节点已访问）、`unavailable`（节点不可用）、`center`、`footprint`、`sweep` 和 `ok`。−1 表示该次未取得相应代价值。轮廓检查失败时没有执行该原语的转弯加密。

[起点回归报告](test_reports/20261229_hybrid_start/report.md) · [首步和路径对比图](test_reports/20261229_hybrid_start/start.png) · [路径回放](test_reports/20261229_hybrid_start/replay.gif)

## 端点检查实现

1. **保留中心的亚栅格位置。** [统一坐标转换](../include/nav2_smac_planner/continuous_grid.hpp)按 `origin + (coordinate + 0.5) × resolution` 计算世界坐标，两轴都保留小数。旧的 `mapToWorld(unsigned int, unsigned int, ...)` 在调用时先截断。现有[节点检查](../src/collision_checker.cpp)与路径生成共用转换，按连续格坐标定位中心代价格并拒绝中心出图。多边形绕同一中心旋转，圆形按中心代价检查。共用这套接口的 Lattice 连续坐标检查也随之更新。以采集地图中的节点 (385.88269, 486.15976, 62) 为例，原检查位置为 (5.475, −0.275) m，新位置约 (5.5191, −0.2670) m，轮廓代价从 253 变为 254。
2. **搜索中提前排除大转角碰撞。** 现有子节点检查通过后，[普通原语](../src/node_hybrid.cpp)用有符号半径沿实际转弯圆弧取样，支持前进、倒车及跨航向零点。[解析连接](../src/analytic_expansion.cpp)沿现有 OMPL 曲线对相邻采样间隔加密，使用归一化的航向差，包含第一段和最后一段。拒绝普通动作后继续考察其他动作，拒绝解析候选后搜索可继续，已通过的较短回溯候选可保留。检查器按请求重置，先以到起点或目标的平面距离筛选，窗口额外加该动作的弧长上界，覆盖从窗外进入的动作。转角超过阈值才取 `max(2, ceil(abs(Δθ) / step))` 等分区间的内部样本。直接使用连续航向及中心、轮廓检查，不把中间采样代价写回子节点。固定角度采样仍可能遗漏薄障碍，混合转向的解析小段按首尾净转角触发。
3. **平滑和裁尾后的车身复查。** [候选选择](../src/smac_planner_hybrid.cpp)在全局地图锁内执行。保留平滑器内部中心点快速检查，对其实际输出添加车身验证，覆盖起终点 Dubins 边界重建。两候选独立走原有的中心代价裁尾。共用的[连续扫掠](../include/nav2_smac_planner/footprint_sweep.hpp)在原始分辨率上按路径累计距离判断窗口，接触窗口边界的整条连接都查，重叠时只查一次。零位移转向也检查。中心按线段连续覆盖，朝向按最短角插值，每段转角上限 0.05 rad，使用端点足迹凸包和旋转弓高余量。车身按带 padding 的实际足迹填充，中心 253 或任何 254 都拒绝，仅车身覆盖 253 允许。255 遵循插件 `allow_unknown`，出图或无效几何拒绝。[服务端最终校验](../../nav2_planner/src/planner_server.cpp#L1559)在航向裁剪或截短后重新读取地图，使用相同窗口。其他插件沿用原复查策略。

## 参数与部署

[nav2_params.yaml](../../../nav2_bringup/params/nav2_params.yaml) 和 [outdoor_cleaner_2.yaml](../../../nav2_bringup/params/outdoor_cleaner_2.yaml) 中 `planner_server.ros__parameters.GridBased` 的新增配置与代码默认值一致。其他实例使用各自插件 ID 作为前缀。配置时读取，修改后重启规划节点。

| 名称 | 默认值 | 作用 |
|---|---:|---|
| `enable_endpoint_sweep` | true | 仅控制搜索期大转角加密。关闭仍对输出两端做完整验证 |
| `start_sweep_length` | 1.0 m | 正有限数，起步搜索范围与输出起始弧长 |
| `goal_sweep_length` | 1.5 m | 正有限数，驶入搜索范围与实际末端回溯弧长 |
| `sweep_angle_threshold` | 0.2617993877991494 rad | 15°，严格超过触发，范围 [0, π] |
| `sweep_angle_step` | 0.05235987755982989 rad | 3°，加密步长上限，范围 [0.001, π] |

保留两份配置的 `minimum_turning_radius: 0.1` m 和 72 个航向，未添加原地旋转原语。保留 `smooth_path: true`。搜索阶段如果降采样则在搜索地图上查，输出窗口仍在原始地图上查。需一起重建部署 `nav2_smac_planner` 的三个插件库及 `nav2_planner`，更新运行使用的参数并重启对应进程。新增共享头文件和检查器成员改变二进制布局，避免混用新头文件和旧库。构建测试需要 zlib。

## 定位问题

- DEBUG 的 `[HybridSweep]` 汇总搜索迭代、普通动作与解析连接加密数、插值样本数、总拒绝数及其中的解析拒绝数。高频搜索内部不逐点打印。
- WARN 的 `stage=smoothed/raw/final` 区分平滑结果、搜索原路径以及服务端最终窗口。插件输出 `part`、`cost` 和 `cell`，服务端结合相邻的 `[FinalSegment]` 查看。下标 `to_index=i` 从零开始，表示通往点 i 的连接，0 表示从请求起点到首点。`s_m` 是此连接两端距本段真实起点的累计米数，`yaw_rad` 是两个端点的航向。命中格和区间不表示精确首次接触时间。
- INFO 的 `fallback=raw` 表示原路径已通过验证。`smoother_success=1` 且回退说明平滑函数返回成功但候选验证失败。真正的平滑前路径由 `/unsmoothed_plan` 发布，需在规划前订阅。`/planning_debug/hybrid_raw_path` 是插件返回值，已经过平滑候选选择和插件裁尾。
- [实测结果](test_reports/20261229_endpoint/report.md)包含真实插件与采集地图回放。起点优化前，该地图上启用采样后起步通过，平滑候选尾部命中 254，返回经验证的 192 点原始路径。未在运行中的仿真或实车部署，尚未验证动态障碍、TEB 跟踪及多地图时延。


## 起点优化验证结果

独立构建后，模块 13 组 GTest 共 44 项通过。合成地图覆盖 5、7.5、10 cm 及 2.5 cm 二倍降采样，首点 XY 误差均小于 1 μm。对起点 (7.491885, −0.143747) m 的仿真快照离线回放，旧离散首姿态三个前进候选均命中 254，新首姿态直行通过，插件返回 207 点并通过端点检查。此快照比请求晚约 67 秒仿真时间。未验证在线部署、实车或实时性能。详见[实际输出与重试记录](test_reports/20261229_hybrid_start/report.md)。

## 本地回放数据

`nav2_smac_planner/test/data/`、`test/render_adaptive_replay.py` 和 `docs/test_reports/` 仅保存在本地。Git 保留 GTest 源码和构建入口。需要回放时将以下快照放入本包的 `test/data/`，无需因增减快照重新编译。

| 文件 | 使用快照的 GTest 用例 |
|---|---|
| `endpoint.raw.gz` | `Endpoint.PluginFallsBackToVerifiedRawPath` |
| `hybrid_start.raw.gz` | `HybridStart.RecordedFirstExpansion`、`HybridStart.RecordedPluginRequest` |
| `waypoints_24_25.raw.gz` | `AdaptiveReplay.Waypoints24To25` |

缺少快照时，对应用例通过 `GTEST_SKIP()` 输出 `Local replay snapshot missing` 和文件路径。文件存在时仍检查读取结果和字节数。合成地图测试不依赖这些文件。CTest 的目标通过数包含有跳过项的测试程序，核对回放是否执行请查看 GTest XML 中的 `skipped` 记录。

2026-12-30 在独立源码副本中构建上述三个测试目标，缺少快照时 10 项通过、4 项跳过，提供快照后 14 项全部通过。未验证文件损坏、完整导航或实车场景。详见[本地验证报告](test_reports/20261230_local_fixtures_0926/report.md)。
