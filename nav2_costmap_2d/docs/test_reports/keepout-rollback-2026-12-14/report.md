# Keepout Filter 回退编译与测试报告

2026-12-14 UTC。在 `navigation2` 的 `cleaner` 分支、`d28f2625` 上回退 `8620c9da` 的四个文件。测试期间保留 `nav2_map_server`、`nav2_util` 和 Smac 日志修正的当前版本。详见[实现记录](../../keepout_filter_rollback.md)。

## 环境与构建

ROS 2 Humble、GCC 11.4.0、CMake 3.22.1、Python 3.10.12。实际构建为 `Release`、`BUILD_TESTING=ON`，编译并安装到 [独立临时目录](raw/build-workspace.txt)。测试用 CycloneDDS 和本机回环，主测试 domain 为 187，地图压力脚本和复测使用各自的 domain。环境版本、基准提交和源码工作区差异记录于 [构建环境](raw/environment.txt) 和 [测试环境](raw/test-environment.txt)。

1. [首次 colcon 构建](raw/build.bash) 在 `nav2_util` 编译完成后停在 `cmake --install` 阶段，等待后中断，命令会话退出 130。[退出记录](raw/build.status) · [驱动日志](raw/colcon-driver.log) · [包日志](raw/colcon-nav2_util.log)
2. [CMake 逐包构建](raw/build-cmake.bash) 继续使用隔离目录，`nav2_util`、`nav2_costmap_2d`、`nav2_map_server` 均完成编译及安装，退出 0。[退出记录](raw/build-cmake.status) · [util](raw/build-cmake-nav2_util.log) · [costmap](raw/build-cmake-nav2_costmap_2d.log) · [map server](raw/build-cmake-nav2_map_server.log)

## 首次测试

执行 [测试脚本](raw/test.bash)，各包在独立构建目录用 `ctest --no-tests=error --output-on-failure --output-junit <结果文件> -LE '^linter$' -j1` 运行。每包的退出记录包含实际完整命令、UTC 起止时间和退出码。

| 包 | 通过 | 执行后失败 | 启动错误 | 跳过 | 未执行的 linter | CTest 退出码 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `nav2_util` | 12 | 0 | 0 | 0 | 6 | [0](raw/nav2_util.status) |
| `nav2_costmap_2d` | 18 | 1 | 0 | 0 | 6 | [8](raw/nav2_costmap_2d.status) |
| `nav2_map_server` | 5 | 1 | 2 | 0 | 7 | [8](raw/nav2_map_server.status) |
| 合计 | 35 | 2 | 2 | 0 | 19 | [8](raw/test.status) |

CTest 将两项启动错误也计为失败，首次 XML 共记录 39 项中的 35 项通过、4 项失败。对应结果和完整清单为 [util XML](raw/nav2_util-ctest.xml)、[costmap XML](raw/nav2_costmap_2d-ctest.xml)、[map server XML](raw/nav2_map_server-ctest.xml)，以及 [util 清单](raw/nav2_util-inventory.log)、[costmap 清单](raw/nav2_costmap_2d-inventory.log)、[map server 清单](raw/nav2_map_server-inventory.log)。在独立的 GTest 明细层级，`*.gtest.xml` 共记录 163 个用例全部通过（44、108、11），其中 [Keepout Filter 的 7 个用例](raw/gtest/nav2_costmap_2d/keepout_filter_test.gtest.xml) 全部通过。集成测试的 CTest 登记项与 GTest 明细使用各自统计口径。

## 失败定位与复测

- **膨胀层集成测试。** 首次 `inflation_tests` 执行 10 个用例，8 个通过、2 个失败。`testAdjacentToObstacleCanStillMove` 中栅格 `(2, 1)` 的成本未低于内切膨胀障碍阈值，`testInflation3` 中内切膨胀障碍格实测 8 个、预期 4 个。用 `git archive d28f2625 nav2_costmap_2d` 提取回退前源码，重新编译对应库和测试程序后仍复现同样两处失败，CTest 退出 8。[本次完整日志](raw/nav2_costmap_2d.log) · [基线构建命令与记录](raw/baseline/build.bash) · [基线 CTest 记录](raw/baseline/test.status) · [基线完整日志](raw/baseline/test.log) · [基线库链接](raw/baseline/linkage.txt)
- **组件测试启动错误。** `test_map_server_node` 和 `test_map_saver_node` 初次因对应 Python 脚本的 Git 模式为 `100644`，直接执行时收到 `Permission denied`。保留原文件权限，按 CTest 生成的参数、工作目录和超时显式用 `/usr/bin/python3` 调用原脚本，两项复测均退出 0。[首次完整日志](raw/nav2_map_server.log) · [复测入口和退出记录](raw/map-component-retry/run.status) · [map server 复测日志](raw/map-component-retry/test_map_server_node.log) · [map saver 复测日志](raw/map-component-retry/test_map_saver_node.log)
- **组件容器关停。** `test_composed_map_switch_shutdown` 加载地图服务和生命周期管理器，切图时注入 4.5 秒发布阻塞，再发 SIGINT。日志已输出组件析构完成，但首次和独立复测都在约 5 秒后以 `-11`（SIGSEGV）退出。复测脚本退出 1，崩溃发生位置尚未取得调用栈。该测试加载的组件不包含代价地图。[初次结构化结果](raw/map-switch-shutdown/report.json) · [初次容器日志](raw/map-switch-shutdown/container.log) · [复测命令与退出记录](raw/shutdown-retry/test.status) · [复测结构化结果](raw/shutdown-retry/report.json) · [复测容器日志](raw/shutdown-retry/container.log)

## 行为数据

![Keepout 掩码重发后的更新窗口和栅格成本](keepout-grid.png)

在临时目录复用 `TestNode.testMaskRePublish` 的输入和断言，额外采样更新边界及四个阶段的全部 400 个成本格。地图为 10 × 10，分辨率为 1 m/格，掩码占据区为 `[3, 6) × [3, 6)` m。更新边界调用的输入和输出均为 `[2, 2, 5, 5]` m，未扩展到整图。图中两个阶段分别有 4 个和 5 个成本为 254 的栅格，与预期一致。首次采样退出 0，但 ROS 日志和栅格输出交错。重跑分别采集 stdout/stderr，退出 0，并得到完整记录。[采样构建](raw/sample-build.status) · [首次采样日志](raw/initial-keepout-sample.log) · [重跑退出记录](raw/keepout-sample.status) · [栅格 CSV](raw/keepout-grid.csv) · [边界 JSON](raw/keepout-bounds.json) · [生成脚本](raw/render-behavior.py)

![地图切换响应时长与心跳最大间隔](map-switch-heartbeat.png)

地图发布和服务响应分别注入 4.5 秒阻塞，各执行两次切图，尺寸依次为 96 × 64、128 × 80。四次切图均保持 ACTIVE，响应耗时为 4.510–4.517 s，观测到的累计最大心跳间隔为 0.573 s，低于 4.0 s 的测试超时阈值。[发布阻塞数据](raw/map-switch-publish/report.json) · [响应阻塞数据](raw/map-switch-response/report.json)

## 验证边界

未运行 19 项 linter、其他 Nav2 包的独立测试、完整机器人部署和实机导航。Keepout 图仅覆盖所列静态窗口和掩码重发场景。地图时序数据来自本机小地图和故障注入。组件关停仍有可复现的异常退出。
