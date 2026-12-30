# Hybrid A* 全程按碰撞原因补充运动基元

2026-12-30 · [本地测试报告](test_reports/20261230_adaptive_074419/report.md) · [第 24 到 25 点仿真动画](test_reports/20261230_adaptive_074419/waypoints.mp4) · [原有起终点检查](hybrid_endpoint_sweep.md) · [直线准入及末段复查](../../nav2_planner/docs/terminal_straight_and_final_segment_validation.md)

## 1. 决策与范围

每个普通 Hybrid A* 扩展节点都先尝试原有动作。**同一行驶方向的直行、左转、右转中，至少两个动作被碰撞检查明确拒绝，才在该方向补小角度弧线。** 即使直行还能通过，只要两侧转弯都受阻就允许提前调整。用新候选参与当前 A* 搜索，不重启搜索，不改变目标。

- 不按起点距离、路径进度、膨胀代价值偏高或剩余邻居数量触发。保留起终点扫掠窗口，它们只决定原有动作和解析连接的检查范围。
- DUBIN 只有前进组。REEDS_SHEPP 分前进、倒车两组独立判定。各组的左、右指转向侧，倒车时航向增量反号。选用哪种模型仍由现有插件决定。
- 保留实际搜索分辨率、连续 XY、航向离散数、最小转弯半径、节点键、解析连接、启发式以及时间和迭代上限。FastPath、PlannerServer、TEB、任务点顺序均不改。
- 能力边界为已检查出的局部受阻。仅一个转向碰撞、原动作中途擦碰但端点合法、提前转弯机会已经错过，都可能导致漏触发。增加可选动作也会改变搜索顺序，不能保证规划成功或耗时只增不减。

## 2. 现场依据及早期试验

现场使用 10 cm 栅格、0.10 m 最小转弯半径、72 档航向和 DUBIN。第 24 至 25 点间，原始动作是直行和左右各 90°。前八次扩展仅能直行，第九次在距起点约 1.13 m 处耗尽后继。首个节点的左转被轮廓检查拒绝，右转被扫掠拒绝，满足本方案的触发条件。

此前临时程序在任务结束后约 4 分钟取得的代价地图上回放，采用“两个转向均无可用后继就补 ±15°”。原失败段全程触发 1,680 次，热缓存耗时中位数约 72 ms，仅起点补充时约 24 ms。该旧条件包含已访问节点。两个测试起点都没有在距起点超过 1.2 m 且距目标超过 1.7 m 的区域观测到左右转同时明确碰撞。**以上数据仅用于解释设计动机，不能作为新规则的性能或中途脱困验证。** 当前版本的中段错位通道与现场回放结果见第 9 节。

## 3. 先区分拒绝原因

[GridCollisionChecker](../include/nav2_smac_planner/collision_checker.hpp) 的 `checkPose` 和 `checkTurn` 返回 `PrimitiveStatus`。布尔接口仍供原有调用方使用。结果对应具体动作，不能用邻居总数或最后一次读取的代价值替代。

| 结果 | 含义 | 计入碰撞 |
|---|---|---|
| `Valid` | 几何检查通过，可以参与后续松弛 | 否 |
| `Center` | 中心命中 253 或 254 | 是 |
| `Footprint` | 多边形轮廓命中 254 | 是 |
| `Sweep` | 弧线内部样本的中心或轮廓命中上述障碍 | 是 |
| `Unknown` | 255 且禁止经过未知区域 | 否 |
| `Outside`、`Invalid` | 越界、非有限位姿或无效索引 | 否 |
| `Unavailable`、`Visited` | 获取节点失败或已关闭 | 否 |
| 合法但重复或代价未改善 | 仍按几何合法计数，合并或丢弃，不触发下一档 | 否 |

内部样本的未知拒绝仍计为 `Unknown`。单独轮廓覆盖 253 保留 Hybrid 原规则。原有轮廓接口可能将越界与未知同时返回为 255，沿用已有通行判据。新增动作端点及内部样本额外检查多边形顶点越界。

[当前 A*](../src/a_star.cpp) 的邻居回调只判索引范围再取图节点。近距 ROI 用于预算判定，不假设存在逐节点 ROI 裁剪。跳过已访问节点时不额外补做碰撞检查来凑触发次数。每条原动作只计一次，多个命中样本不能重复计数。

## 4. 触发与分级展开

令 S、L、R 分别表示同一组直行、左转、右转的结果，C 表示上表明确计入碰撞的结果，其他结果记为 —。

| S | L | R | 动作 |
|---|---|---|---|
| — | C | C | 先尝试左右 ±15°，允许提前改向 |
| C | C | — | 先尝试左右 ±15°，保留原右转 |
| C | — | C | 先尝试左右 ±15°，保留原左转 |
| C | C | C | 先尝试左右 ±15° |
| 其余 | | | 仅保留原动作 |

首版采用**按侧回退**。已触发的一组先尝试两侧第一个有效角度。某侧新增弧线明确碰撞时，仅在该侧继续试下一档 ±10°。该侧成功、已访问、重复、越界或因未知策略被拒均停止该侧。原动作有效时始终保留。若预计算阶段某角度与基础角度重复或不可用，直接从剩余有效角度开始。

```text
base = evaluate_original_actions_in_existing_order(node)
for group in enabled_drive_directions:
    if count_explicit_collisions(base[group]) < 2:
        continue
    pending = {left, right}
    for angle in effective_angles:
        for side in pending in fixed left-right order:
            result = evaluate_extra_arc(node, group, side, angle)
            keep_valid_candidate(result)
            if not explicit_collision(result):
                remove side from next round
        if pending is empty:
            break
relax_all_valid_candidates_in_stable_order()
```

先枚举全部基础动作再追加候选。顺序固定为前进优先、角度按配置顺序、同档先左后右。两档时 DUBIN 最多 3 + 4 = 7 条，REEDS_SHEPP 最多 6 + 8 = 14 条。每个节点至多一次分级展开，补充动作不递归触发同一节点。近距与常规规划共用本次已有的搜索预算，不为补充动作追加预算。

## 5. 生成符合离散航向的弧线

使用当前搜索地图的米/格分辨率 `res`，包括降采样后的变化。设 N 为航向档数，β 为 2π/N，c 为当前基础直行基元的长度（格），Rmin 为以格计的最小转弯半径。配置角度先转弧度，按最近档量化。

```text
k = lround(requested_angle_rad / β)
α = k · β
R = c / (2 · sin(α / 2))
g = +1 前进，−1 倒车
s = +1 左转，−1 右转
Δbin = g · s · k
Δθ = Δbin · β
Δx = g · R · sin(α)
Δy = s · R · (1 − cos(α))
弧长 = R · α
```

- 只保留 `0 < k < 基础转向档数` 的去重角度。验证 R 有限且不小于 Rmin，检查基础弦长和投影有效性。使用原弦长使新动作保持相同的步进尺度。角度相同时保留基础动作。全部被过滤时只用基础动作并打印一次原因。
- 72 档时 15° 是 3 档，10° 是 2 档。10 cm 示例中 c 约为 1.414 格，两者半径约为 0.542 m 和 0.811 m。5 cm 地图或不同转弯半径重新计算，不照搬数值。
- [额外动作表](../include/nav2_smac_planner/adaptive_primitives.hpp) 编码档位增量、有符号半径和局部坐标。每个角度固定按前进左、前进右、倒车左、倒车右排列。基础动作编号 0 到 5 保留，补充编号从 6 开始，最多 8 个。按需使用原有航向正余弦表旋转局部偏移。沿用 [gridCell](../include/nav2_smac_planner/continuous_grid.hpp) 和连续位姿，跨零点按带符号档位归一。
- 额外表属于各插件的碰撞检查器。每次请求在选择模型和搜索地图之后按当前基础弦长重算，最多两档，不复制全套航向表。无额外投影向量分配，不改变 OMPL 距离表。原有基础运动表与启发式仍是共享静态对象，本次未验证同进程多 Hybrid 实例并发切换。

## 6. 代价、节点与检查

**运动代价。** [代价计算](../src/node_hybrid.cpp) 先用 HybridAction 将动作映射到基础方向和转向侧。保持原有首步代价、等弦长基础代价、地图代价、非直行和倒车惩罚。连续转弯用“行驶方向相同且转向侧相同”判断，15° 左转接 10° 左转不额外收取换向惩罚。首步无父基元的哨兵值先处理。保持原始基元之间的代价与当前版本一致。

**节点一致性。** 先在局部变量中检查连续位姿、代价和动作。启用额外基元时，已发现的节点仅在 g 改善时更新候选。同一扩展的重复键保留代价较小者，相等优先基础动作。A* 执行实际松弛并更新父指针，起点先设零代价再入队。队列快照带入队时的 g，启用分级搜索时先跳过过期项再恢复位姿。回溯统计最终采用的额外边数，解析连接的节点清除动作编号，保留普通前缀。

**新增基元沿真实圆弧检查。** 基础动作和解析连接保留现有检查。新弧线先查端点，再在任意路段检查内部样本，不受端点窗口、`sweep_angle_threshold` 或 `enable_endpoint_sweep` 控制。复用正的 `sweep_angle_step`。设初始航向为 θ，带符号半径 ρ = s · R。

```text
θ(t) = θ + t · Δθ
x(t) = x0 + ρ · (sin(θ(t)) − sin(θ))
y(t) = y0 + ρ · (cos(θ) − cos(θ(t)))
n = max(2, ceil(α / sweep_angle_step), ceil((R + r_body) · α / 0.5))
t = i / n，i = 1 … n−1
```

R 和带 padding 的车身外接半径 r_body 均以搜索格为单位，0.5 表示半格。该上界限制单步最外侧点位移。先校验采样数可表示，遇阻立即停止，采样不覆盖端点代价。离散采样仍可能漏掉薄障碍。

**输出复检。** 如果最终回溯链使用过新增动作，插件在原地图对裁尾后的整段执行 [Hybrid 连续车身复查](../include/nav2_smac_planner/footprint_sweep.hpp)。在回溯过程中累计标记，解析连接接上前缀时保留前缀标记，不用“本次搜索曾经尝试过新增动作”替代。检查函数使用 whole_path 全段模式，复用每条连接的 `Sweep::link` 和真实起点衔接。平滑候选失败回退独立裁尾的原路径，原路径也失败返回空。未用新增动作的路径维持端点复查。此加强策略可能增加耗时或拒绝原先能输出的路径，DEBUG 日志单独统计耗时。插件检查的是输出位姿间的插值，不能证明实车跟踪过程无碰撞。服务端多点拼接与最终末段策略保持原样。

## 7. 配置与改动位置

[主配置](../../../nav2_bringup/params/nav2_params.yaml) 位于 `planner_server.ros__parameters.GridBased`。插件缺省关闭自适应和标记，主配置开启两项。

```yaml
# Hybrid · 按实际碰撞补充小角度基元
enable_adaptive_motion_primitives: true
adaptive_turn_angles_deg: [15.0, 10.0]
hybrid_iteration_marker_limit: 2048
```

角度列表默认 [15.0, 10.0]，单位为度，限一或两个严格递减的有限正角度，均小于 180°。标记上限为 0 或 2 到 8192 的整数，0 禁用发布器。三个参数均在配置时读取，非法配置拒绝加载，运行中不可改。更改后重新配置节点，更换二进制后重启加载插件的进程。关闭功能只需设 `enable_adaptive_motion_primitives: false`，不影响原有输出检查与独立控制的迭代标记。

| 文件 | 实现职责 |
|---|---|
| [adaptive_primitives.hpp](../include/nav2_smac_planner/adaptive_primitives.hpp)、[smac_planner_hybrid.cpp](../src/smac_planner_hybrid.cpp) | 配置校验、模型切换、请求统计、回溯标记和输出复检 |
| [node_hybrid.hpp](../include/nav2_smac_planner/node_hybrid.hpp)、[node_hybrid.cpp](../src/node_hybrid.cpp) | 几何表、方向与代价、分级触发、候选去重 |
| [collision_checker.hpp](../include/nav2_smac_planner/collision_checker.hpp)、[collision_checker.cpp](../src/collision_checker.cpp) | 单次检查返回原因、圆弧采样、请求级统计 |
| [a_star.cpp](../src/a_star.cpp)、[node_basic.cpp](../src/node_basic.cpp)、[analytic_expansion.cpp](../src/analytic_expansion.cpp) | Hybrid 候选提交、队列一致性和解析连接回溯标记 |
| [footprint_sweep.hpp](../include/nav2_smac_planner/footprint_sweep.hpp) | 复用端点检查实现全段输出检查 |

## 8. 诊断和验证

基础动作保留六个首步诊断槽位，补充动作不访问旧数组。搜索完成后查看 DEBUG 日志 `[HybridAdaptive]`。expanded 是实际调用邻居扩展的次数，triggered 按行驶方向组统计，center、footprint、sweep 统计原有动作的明确碰撞。primary 和 secondary 给出几何合法数与尝试数，samples 只计新增动作内部采样，improved 为实际改善 g 的次数，used 为最终回溯采用数。使用了额外动作时输出 full_check 阶段、结果与耗时。

### RViz 迭代可视化

打开 [terminal_validation.rviz](../../nav2_planner/rviz/terminal_validation.rviz)，在请求前启用 Hybrid Iterations。默认话题 `/planning_debug/hybrid_iterations`，类型为 `visualization_msgs/msg/MarkerArray`，可靠、易失、深度 1。使用命名空间时按实际前缀调整。一次插件调用只发布一个批次，多点任务中显示最新的 Hybrid 段。直线分支不会产生新批次。

[发布器](../src/hybrid_iterations.cpp) 蓝到青的点代表较早到较晚的扩展，橙点表示触发补充，绿线为合法候选，红线为未通过的候选（也可能是已访问或越界），白线是最终插件输出。文字显示实际扩展数、抽样步长、触发组数和采用数。无订阅时不采样、不创建消息。达到上限时保留首点并将历史样本隔点压缩，新样本步长翻倍。统计覆盖所有扩展，标记只显示抽样节点。消息在释放地图锁后构造。相同命名空间和 ID 替换上一帧，空集合发送 DELETE。

### 验证清单与覆盖范围

| 用例 | 核心断言 |
|---|---|
| 原因组合穷举 | 每组至少两个明确碰撞才触发。访问过、未知拒绝、出图及代价未改善均不能代替碰撞 |
| 分级与方向 | 一侧 15° 合法、另一侧受阻，仅受阻侧试 10°。前进受阻不连带倒车，DUBIN 无倒车 |
| 现场第 24 至 25 点 | 基线复现 9 次扩展失败，新规则首轮触发，检查目标误差、实际采用动作和整段复检 |
| 中段狭窄错位通道 | 受阻点远离两端，例如距两端均大于 3 m。验证原转向端点明确碰撞、直行暂时合法，新增弧线提前调整并通过整段复检 |
| 几何和缓存 | 5、7.5、10 cm，跨 0°、倒车、角度重合。原有测试覆盖降采样，未单独验证新增基元下的动态模型切换及降采样 |
| 弧内薄障碍 | 关闭原端点加密后仍拦截内部障碍。独立验证全段模式检查中间连接 |
| 图节点与队列 | 覆盖无改善候选不改写图节点及回溯前缀动作计数。队列和解析连接由插件回放间接覆盖 |
| 平滑与多点 | 现场回放验证平滑首段受阻回退原路径。未运行完整多点导航及服务端末段重验 |
| 开关及性能 | 同版本开关对照，开阔区无额外采样。统计首次耗时、同目标 P50 和样本 P95，未测峰值内存或长期超时率 |

## 9. 验证结果及边界

[算法单测](../test/test_adaptive_primitives.cpp) 覆盖原因组合、几何、单侧回退、倒车、整段检查、候选代价与采样上限。[插件仿真](../test/test_adaptive_replay.cpp) 使用本地压缩快照 `test/data/waypoints_24_25.raw.gz`，按行存放 6178 × 5388 个原始 uint8 代价值，原点 (−324.28, −416.28) m。使用现场参数时关闭功能复现 9 次扩展失败，开启后 3,530 次扩展，返回 70 点。使用主配置时开启后 4,068 次扩展，返回 70 点。两组均拒绝平滑首段并回退到复检通过的原路径。独立合成的中段错位通道在关闭功能时无路径，开启后 256 次扩展、101 点。开阔区没有触发补充。

在构建目录执行 `ctest -R '^test_adaptive_' --output-on-failure`。未提供快照时仅跳过现场回放，合成地图用例仍执行。详见[本地回放数据说明](hybrid_endpoint_sweep.md#本地回放数据)。使用本地脚本 `test/render_adaptive_replay.py` 的两个参数指定 test_adaptive_replay 原始日志与输出目录。默认重放现场配置。环境变量 `ADAPTIVE_REPLAY_PARAMS` 可传入节点名 adaptive_replay、插件名 p 的 ROS 参数文件，回放分别覆盖开关进行对照，示例见本地报告。

共享头文件和类布局已变化，需要一起重建并部署 Smac 三个插件和相关使用方。上述为静态快照、合成地图与 ROS 话题收发验证。未验证动态障碍物、完整多点任务、RViz GUI 显示、实车跟踪或最坏规划时间。

## 10. 2026-12-30 容器部署与生效检查

`capella-ros-core-1` 的 `nav2_opt.launch.py` 按 `mk38` 选择 `/capella/share/capella_ros_launcher/param/s1_version_3.yaml`。在 `planner_server.ros__parameters.GridBased` 下按工作区 `install/share/nav2_bringup/params/nav2_params.yaml` 增加以下三项。保留车型原有的 DUBIN、端点扫掠和 TEB 配置。这里显式指定首档 20°，插件默认值见第 7 节。

```yaml
enable_adaptive_motion_primitives: true
adaptive_turn_angles_deg: [20.0, 10.0]
hybrid_iteration_marker_limit: 2048
```

替换了 Hybrid、2D、Lattice 三个插件、TEB 插件及三个 TEB 辅助程序。新 SMAC 链接 OMPL 1.6，容器原有 OMPL 1.7。将构建环境的 `libompl.so.17` 单独放入 `/capella/lib`，保留系统的 `libompl.so.18`。部署后 SHA-256 和 `ldd -r` 检查通过。按运行进程的库搜索路径分别加载两个主插件，确认 SMAC 使用 `/capella/lib/libompl.so.17`。独立 ROS 2 节点按车型配置、运行参数、代理覆盖的顺序读取文件，确认三个参数的值和类型。

本次只替换容器文件，原进程仍映射旧库。空闲时重新启动整套导航 launch，使其重新生成临时参数文件并重载插件。启动后检查 `/proc/<PID>/maps` 中对应的插件路径，并用 `ros2 param get /planner_server GridBased.adaptive_turn_angles_deg` 核对两档转角。尚未验证新进程的实际导航效果。

容器内备份目录为 `/capella/.deploy-backups/nav2-20261230T082837Z/`。`original/` 保留原相对路径，`manifest.json` 保存新旧校验值，`params.diff` 记录参数变化。回滚时停止导航，按清单将原文件恢复到 `/capella`，确认无其他依赖后移除本次新增的 `lib/libompl.so.17`，再启动导航。容器重建会丢失本次写入容器层的文件和备份。
