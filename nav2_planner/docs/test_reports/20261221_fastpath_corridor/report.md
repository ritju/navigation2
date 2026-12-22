# FastPath 直线走廊测试报告

2026-12-21 · ROS 2 Humble · nav2_planner

**最终两组共 13 项通过，失败 0，错误 0，跳过 0，选中但未执行 0。** 统计只读取第 06 轮的[走廊 11 项](raw/06-test_fast_path_corridor.xml)与[参数和 ROS 2 消息 2 项](raw/06-test_dynamic_parameters.xml)。[技术说明](../../../doc/through_poses_guidance_path_scheme.md)记录了参数和使用限制。

## 交错障碍对原直线的影响

![车长窗口与障碍间距的关系](window.png)

[原图](window.png)中的方块来自 [LengthSweep 实际输出](raw/06_all.log) 的 60 条 WINDOW_DATA 记录，绘制方法见[脚本](raw/render.py)。横轴为左右障碍截面沿行驶方向的间距（m），每格 0.10 m。竖线是车长加两倍延长量。红色表示拒绝原直线，绿色表示通过浅侵入检查。

[测试地图](../../../test/test_fast_path_corridor.cpp)分辨率 0.10 m，中心线从 (1.05, 3.05) 到 (9.05, 3.05) m。车长 1.85 m，宽 1.44 m，左右探测各扩展 0.30 m，侵入阈值 0.30 m。左侧 254 格位于栅格 (40, 35)，实测侵入 0.24 m。右侧 254 格位于 (40 + gap, 21)，在原轮廓之外，gap 从 1 到 30。该格只限制横移。

| 每端延长 | 总窗口 | 拒绝原直线 | 允许豁免 |
|---|---|---|---|
| 0 m | 1.85 m | 0.1～1.8 m | 1.9～3.0 m |
| 0.20 m | 2.25 m | 0.1～2.2 m | 2.3～3.0 m |

相距 2.0 m 时，默认窗口测得左正右负的横移区间为 [-0.30, -0.24] m。前后各多看 0.20 m 后，区间下限变为 -0.10 m，高于上限 -0.24 m，触发 WINDOW 拒绝。该结论限定于这组输入。

## 执行证据

所有步骤在工作区根目录执行。[环境和版本记录](raw/verify.log)含 Git 提交、相关工作区状态和源码散列。使用已有工作区依赖，CMake 在 /tmp 独立构建，未安装或重启导航。配置阶段有同名动态库路径次序警告，测试通过 LD_LIBRARY_PATH 优先加载本次构建，ldd 结果可见各轮日志。每行的命令脚本和日志分别保留执行参数、UTC 起止时间和退出码。

| 步骤 | 命令与证据 | 退出码 | 结果 |
|---|---|---:|---|
| 01 | [初次构建](raw/01_build.sh) · [日志](raw/01_build.log) | 0 | planner_server 与当时的动态参数测试完成构建 |
| 02 | [走廊首测](raw/02_corridor.sh) · [日志](raw/02_corridor.log) · [XML](raw/02-test_fast_path_corridor.xml) | 8 | 通过 8，失败 1，错误、跳过、未执行均 0 |
| 03 | [沙箱内 ROS 测试](raw/03_ros.sh) · [日志](raw/03_ros.log) · [XML](raw/03-test_dynamic_parameters.xml) | 8 | GTest 记录 2 项失败，0 通过、错误、跳过或未执行。两项均在初始化时遇到网络权限异常，业务断言未执行 |
| 04 | [本机 ROS 域重试](raw/04_ros_local.sh) · [日志](raw/04_ros_local.log) · [XML](raw/04-test_dynamic_parameters.xml) | 0 | 通过 2，其余为 0 |
| 05 | [修正和补充测试后构建](raw/05_rebuild.sh) · [日志](raw/05_rebuild.log) | 0 | 服务和两组测试均构建成功 |
| 06 | [本机完整回归](raw/06_all.sh) · [日志](raw/06_all.log) | 0 | 通过 13，其余为 0 |
| 核验 | [检查脚本](raw/verify.sh) · [输出](raw/verify.log) | 0 | 两份运行 YAML、示例 YAML、最终测试明细和 git diff --check 均通过 |

第 02 轮 45° 栅格 (37, 63) 位于两个纵向采样点之间，漏检。纵向步长改按路径单位方向在 x、y 上的绝对分量之和缩短。修复后原格最近命中偏移 0.38 m，侵入 0.34 m，应拒绝。测试保留该格，另用 (37, 64) 覆盖浅侵入豁免，另增转线复查和后续截面收紧横移区间两项。第 03 轮 Fast DDS 被沙箱拒绝访问本机接口。第 04、06 轮在仅限本机的 ROS 域 99 执行，第 06 轮还通过[实际订阅](../../../test/test_dynamic_parameters.cpp)检查 session 模式 MarkerArray 的放行、拒绝和下一会话清理。

在有相同依赖的工作区，可将 report 指向一个新的证据目录后运行以下命令。初次配置可直接构建最终源码，历史失败只对应当时的实现。

```bash
src=src/navigation2/nav2_planner/docs/test_reports/20261221_fastpath_corridor/raw
export report=$(mktemp -d)
mkdir -p "$report/raw"
bash "$src/01_build.sh"
bash "$src/05_rebuild.sh"
bash "$src/06_all.sh"
```

## 验证边界

走廊测试覆盖深浅侵入、同截面双侧、交错与远距、离散边界、动态车长、目标前悬、禁豁免、转线复查、斜向和标记几何。ROS 测试使用空插件代价地图，调用 PlannerServer 的选项构造和 FastPath 的 compute，验证热更新及非法参数批次。未运行完整导航 Action、Hybrid A* 搜索、TEB、Gazebo、实车、RViz 屏幕、性能基准或整仓测试。没有验证连续运动可行性或全部斜向单格障碍的覆盖率。
