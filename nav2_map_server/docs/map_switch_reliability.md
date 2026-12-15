# 大地图切换可靠性测试与心跳隔离

[2026-12-15 切图回归报告](test_reports/20261215_map_switch/report.md)覆盖独立进程大图切换、发布与响应延迟，以及组件化 Nav2 的全局代价地图更新和无效路径处理。

## 问题与结论

现场日志中的 `CRITICAL FAILURE: SERVER map_server IS DOWN ... 4000 ms` 来自
lifecycle manager 的 bond 超时检测。日志显示 PNG 读取约 0.9 秒，不能据此认定读图
耗时超过 4 秒，也不能仅凭这条日志认定进程已经崩溃。

原实现使用 `rclcpp::spin()`，同步切图、地图发布、服务响应发送和 bond 定时器共享
执行线程。`LoadMap` 同时通过 topic 和 service response 传输完整 OccupancyGrid。
回调返回后，rclcpp 还会调用 `rcl_send_response()`；只测回调耗时会遗漏这一阶段。

测试分别在 `rcl_publish()`、`rcl_send_response()` 中阻塞调用线程 5.5 秒，旧版本均
复现相同的 4000 ms 心跳故障。这证明该实现存在执行器阻塞导致误报的路径；现场剩余
耗时究竟集中在发布、响应传输还是系统调度，仍需要在机器人上进一步测量。

## 最终实现

- `src/map_server/map_server.cpp::createMapBond()` 使用同一 ROS context、同一命名空间
  的辅助节点 `<map_server节点名>_bond`，由 `nav2_util::NodeThread` 独立执行。
- 辅助节点不继承全局 `__node` remap 和父节点参数覆盖；bond topic 从父节点解析，
  保留命名空间及 `bond:=health_bond` 等 remap。bond ID 仍是父节点名，管理器的
  `node_names` 不需要增加辅助节点。
- 地图服务与生命周期回调继续在原执行器中串行执行，不引入地图读写与 cleanup 的
  新并发关系；`main.cpp` 无需改为多线程。
- deactivate 时先 cancel/join 心跳线程，再销毁捕获 bond 对象地址的定时器和 bond。
  重新 activate 会创建新 bond 并重新启动线程。析构在派生成员有效时完成 cleanup。
- 不新增生产运行参数：心跳周期仍为 **0.10 秒**，服务端声明的 heartbeat timeout
  仍为 **4.0 秒**，管理器 `bond_timeout` 没有调整。重新编译并重启 map_server 后生效。
- 增加日志 `LoadMap prepared in ... publish took ... callback total ...`。prepared
  包括读图与地图复制，publish 单独计时；日志明确说明服务响应传输在回调之后发生。

ROS graph 中会多出辅助节点，例如 `/robot/map_server_bond`。它没有生命周期管理服务，
也不启用 rosout 或参数服务。现有 map topic、服务、返回码和地图 QoS 保持原有行为。

## 测试程序

入口：[`test/stress/map_switch_stress.py`](../test/stress/map_switch_stress.py)。
Linux 故障注入库：[`test/stress/transport_delay.cpp`](../test/stress/transport_delay.cpp)。
依赖 ROS 2 Humble 的 Python 环境、`rclpy`、`bond`、`lifecycle_msgs`、`nav2_msgs`、
`nav_msgs`、Pillow；测试库只在 `BUILD_TESTING=ON` 时构建，不安装到运行环境。

CTest 中还注册了 `test_map_switch_publish_heartbeat` 和
`test_map_switch_response_heartbeat`：使用小地图隔离数据大小的影响，分别注入 4.5 秒
发布/响应阻塞，各切换两次并做一次生命周期重启。运行方式：

```bash
ctest --test-dir build/nav2_map_server -R '^test_map_switch_' --output-on-failure
```

测试自动生成包含 free/occupied/unknown 三种值的 PNG/YAML，启动具有唯一命名空间的
map_server 和 lifecycle manager，逐次校验：

1. LoadMap 返回成功，响应地图尺寸、分辨率、坐标原点、frame、完整数据 SHA256 正确。
2. topic 收到与响应时间戳相同的新地图，并通过相同内容校验。
3. map_server 保持 ACTIVE；接收端观察到的服务端心跳最大间隔小于 bond_timeout。
4. 无效地图请求失败后，GetMap 仍返回上一次正确地图。
5. RESET/STARTUP 循环后，服务端心跳恢复。
6. 可选 SIGKILL 测试确认真正的进程退出仍被管理器检测到。

测试库仅在被测 server 进程中 preload：记录它的 bond `instance_id` 到原子替换的文件，
接收端据此排除管理器自身的心跳。这样兼容没有订阅消息 GID 回调的旧版 rclpy。
延迟只作用于指定 map topic / load_map service 的调用线程，不暂停整个进程。

### 构建与运行

在工作区根目录、ROS 环境已加载的终端执行。本次实际使用以下 CMake 命令构建：

```bash
cmake -S src/navigation2/nav2_map_server -B build/nav2_map_server -DBUILD_TESTING=ON
cmake --build build/nav2_map_server -j 4
```

正常压力测试：

```bash
/usr/bin/python3 src/navigation2/nav2_map_server/test/stress/map_switch_stress.py \
  --server-executable build/nav2_map_server/map_server \
  --delay-library build/nav2_map_server/libmap_switch_transport_delay.so \
  --iterations 30 --lifecycle-cycles 3 \
  --output /tmp/map-switch-results/normal
```

发布阻塞测试在上述命令中增加 `--publish-delay 5.5`；服务响应阻塞测试增加
`--response-delay 5.5`。建议故障注入时用 `--iterations 3` 和独立输出目录。
验证 remap 与真实故障检测可增加 `--bond-topic health_bond --verify-crash-detection`。
更大地图可使用 `--sizes 10000x8000 9000x7000 --iterations 2`。

默认参数：地图 `4111x2815`、`6000x4000` 像素；循环 10 次；生命周期循环 2 次；
`bond_timeout=4.0 s`；每次服务请求等待 `30.0 s`；注入延迟 `0.0 s`；
`ROS_DOMAIN_ID=173`；`ROS_LOCALHOST_ONLY=1`；管理器可执行文件默认为
`/opt/ros/humble/lib/nav2_lifecycle_manager/lifecycle_manager`。
用 `--manager-executable` 可换成工作区版本。测试进程退出时只清理自身启动的进程。

程序生成地图和 `server.log`、`manager.log`、`report.json`，成功退出 0，失败退出 1。
`max_heartbeat_gap_seconds` 为从初始激活至该次切图完成的累计最大接收间隔，并考虑最后
一次接收到当前时刻的断流时间；它包含接收端调度开销，不等于服务端定时器精度。
重激活后的心跳单独检查，不把主动停用的间隔计作切图故障。

并行运行时为每组使用不同的 `--domain-id`。本次曾在同一 domain 并发启动四组测试，
触发 CycloneDDS `Failed to find a free participant index`，属于测试环境参与者资源限制；
改为独立 domain 后重测通过，不能将这类启动失败判为地图切换失败。

## 实际验证（2026-12-04）

环境为本工作区 Linux / ROS 2 Humble / `rmw_cyclonedds_cpp`，构建为 RelWithDebInfo。
测试使用真实 map_server、ROS service/topic 和 `/opt/ros/humble` 的 lifecycle manager。
旧版本可执行文件和两个地图库在修改前快照到 `/tmp/map-switch-baseline/`，运行时将该目录
置于 LD_LIBRARY_PATH 前端，避免误用已修复的共享库。

| 用例 | 次数 | 结果 | 最大心跳接收间隔 |
|---|---:|---|---:|
| 旧版本，发布延迟 5.5 s | 1 | 复现 4000 ms CRITICAL FAILURE | 6.152 s |
| 旧版本，响应延迟 5.5 s | 1 | 复现 4000 ms CRITICAL FAILURE | 6.219 s |
| 旧版本，10000×8000，无注入延迟 | 1 | 复现掉线，节点进入 unconfigured | 4.261 s |
| 修复版本，4111×2815 / 6000×4000 交替 | 30 | 全部内容校验及 ACTIVE 检查通过 | 0.134 s |
| 修复版本，发布延迟 5.5 s | 3 | 全部通过 | 0.105 s |
| 修复版本，响应延迟 5.5 s，并 remap bond | 3 | 全部通过 | 0.127 s |
| 修复版本，10000×8000 / 9000×7000 | 2 | 全部通过 | 0.365 s |

最大地图有 8000 万个栅格，服务响应耗时 4.857 秒，节点保持 ACTIVE。
旧版本同尺寸地图的服务响应耗时 4.563 秒，在无人工延迟时同样触发管理器重置。
正常用例的服务响应耗时约 0.610–1.635 秒，延迟用例约 6.178–7.098 秒。
上述四组最终测试共完成 10 次 RESET/STARTUP 循环，并检查无效地图后原地图仍可读取。
响应延迟用例最后主动 SIGKILL server，管理器在 **3.722 秒** 后报告掉线（计时起点是
进程被杀，而超时计时从最后收到的心跳开始，因此可以小于 4 秒）。

原有 `test_map_io`、`test_costmap_filter_info_server`、`test_map_saver_cli` 的 CTest 通过。
`test_map_server_node`、`test_map_saver_node` 的 CTest 启动器因源脚本没有执行权限而失败；
保持原文件权限，用 `/usr/bin/python3` 启动相同 launch 脚本，两个组件测试均返回 0。
七项 CTest 静态检查（cppcheck、cpplint、flake8、lint_cmake、pep257、uncrustify、xmllint）
全部通过。新增的发布阻塞、响应阻塞两项 CTest 均通过，总计 31.11 秒。
完整数值记录见 [results/2026-12-04.json](results/2026-12-04.json)。

## 诊断与未验证边界

- `Read map` 只代表读图/栅格构造接近完成，不代表 topic 与 service response 都已发送。
  比较新增分段日志与测试端 `response_seconds`，定位回调以外的传输耗时。
- 地图处理线程卡住时，独立心跳仍可能正常。该改动保证进程心跳不被正常大地图操作
  拖住；服务是否完成仍必须由调用方请求超时判断，不构成线程死锁检测器。
- 前述独立进程测试没有覆盖真实机器人、真实地图存储、慢磁盘、跨主机网络、DDS 堵塞
  压力、Fast DDS 或 SROS2 安全策略。后续整套组件化 Nav2、costmap 订阅者及组件卸载的
  现场验证见下节；仍不能将仿真结论写成真机验证。辅助节点需要相应发现/安全权限。
- PNG 为可压缩的确定性图案；本次不是磁盘吞吐或真实地图解码性能基准。独立心跳也不能
  避免全进程被暂停、系统 CPU 耗尽、OOM、网络完全断开或管理器自身执行器阻塞。

## 已运行整套 Nav2 的现场压力测试

入口 `test/stress/live_map_switch_stress.py` 连接当前 ROS domain 中已经运行的服务，
不另起隔离 map_server，也不 preload 正在运行的容器。测试前将实际 GetMap 数据保存为
raw PNG/YAML；正常结束会恢复原地图并校验 SHA256。`--keep-test-map` 用于紧接着停止
容器的测试阶段，明确保留最后一张测试地图。测试地图原点固定为 `[-116.91, -151.45]`，
将仿真机器人保留在地图范围内。程序不发送导航目标或速度指令。

```bash
/usr/bin/python3 src/navigation2/nav2_map_server/test/stress/live_map_switch_stress.py \
  --iterations 20 --check-costmap --container-pid <当前容器PID> \
  --output /tmp/nav2-live-map-switch/check
```

每次校验地图响应和 topic 的完整内容、时间戳，以及九个导航节点的 ACTIVE 状态、两个
管理器的 is_active。按 `id + instance_id` 分别记录全部 18 个 bond 对端，避免把管理器
自己的心跳当成服务端心跳。`--check-costmap` 还通过 GetCostmap 确认全局 costmap 的
尺寸、分辨率、原点已跟随更新。记录 RSS、线程数、可用内存和内存最大的五个进程。

默认相邻切换间隔 0.1 秒，默认地图 4111×2815/6000×4000，默认请求上限 60 秒。
`--min-available-memory-mb` 默认 1024（MiB）：在下一次切图前低于此值则停止加压并
尝试恢复原地图。它是测试工具的停止条件，不是运行节点的 OOM 防护或内存泄漏修复。
本脚本受现有 ROS domain、RMW、namespace 和定位/仿真状态影响；不会设置隔离 domain。

停止/重启入口 `test/stress/nav2_restart_probe.py`：

```bash
/usr/bin/python3 src/navigation2/nav2_map_server/test/stress/nav2_restart_probe.py \
  --launch-pid <nav2_only.launch.py的PID> --mode managed-unload \
  --output /tmp/nav2-live-map-switch/restart
```

`managed-unload` 先 SHUTDOWN navigation/localization manager，再通过组件卸载服务销毁
map_server，确认析构日志和 map_server_bond 节点消失，然后停止该 launch 进程组。
`--mode signal --interrupt-map <测试YAML>` 在 LoadMap 已开始后直接发 SIGINT；
`--require-component-destructors` 要求从已重定向的 launch stdout 中确认完整组件析构。
脚本保留原 launch 命令、环境和工作目录，停止后重新执行，最多等待 90 秒恢复 ACTIVE。
停止检查无残留、无异常退出、无信号升级；失败时强杀残留的测试目标并记录，不能算通过。
测试针对本仓库的 `simulation_launcher nav2_only.launch.py`，不作为任意进程重启器。

### 发现的停止竞争及修复

旧容器使用 `_Exit(0)` 跳过析构，实际切图进行中 SIGINT 又复现了 **-6** 异常退出：
preshutdown、管理器 bond/reset 和失效 context 的定时器操作发生竞争。因此，原来的
“停止成功”与“析构成功”必须分开判断。

已修改 nav2_util 容器停止顺序，先在有效 context 上停止生命周期、排空在途地图服务、
停止组件线程并正常析构，最后 rclcpp shutdown；配套调整 launch 停止预算。
详见 [有序停止实现及参数](../../nav2_util/docs/composed_shutdown.md)。

### 资源中断必须单独记录

现场运行环境约 7.8 GiB RAM，并同时运行 Gazebo、GUI、Cartographer、RViz、Nav2 和 IDE。
前两轮共 24 次不同尺寸大地图切换通过。第三轮完成四次后，可用内存最低约 423 MiB，
后续一次切图日志达到约 45.7 秒，随后整个运行环境自动重启（用户确认）。测试进程和
其它仿真/定位进程也消失，报告未能正常收尾。没有找到明确的内核 OOM 杀进程记录，
因此记录为“资源压力伴随环境自动重启”，不归因成已证实的 map_server 内存泄漏或析构
崩溃，也不将该轮算作通过。已按原四条 launch 命令恢复仿真、定位和 Nav2。

之后使用内存下限继续测试；修复后 20 次 4111×2815 地图交替更新全部通过，内存可用量
约稳定在 1.8 GiB 以上。RSS 有分配器、DDS、costmap 缓存和 GUI 的影响，短期波动不能
作为没有泄漏的证明。最终逐轮数值、退出码、析构清单和未完成轮次保存在
[现场结果](results/2026-12-04-live-nav2.json)。

### 完成结果与保留的现场状态

| 完整测试轮次 | 地图尺寸 | 切换次数 | 服务响应范围 | 最大 bond 接收间隔 |
|---|---|---:|---|---:|
| 初始正在运行的 Nav2 | 4111×2815 / 6000×4000 | 12 | 1.271–3.245 s | 0.542 s |
| 第一次重启后，含全局 costmap 检查 | 同上 | 12 | 1.122–2.989 s | 0.459 s |
| 停止顺序修复后连续更新 | 两张不同内容的 4111×2815 | 20 | 1.049–1.435 s | 0.339 s |
| 最终混合尺寸测试，含全局 costmap 检查及恢复 | 4111×2815 / 6000×4000 | 12 | 1.199–2.852 s | 0.696 s |

上述完整轮次合计 **56 次**通过，另外四次属于随后被环境自动重启中断的轮次，单列保留。
显式受管停止并卸载 map_server 的测试观察到析构与辅助节点消失；修复后的三次在途
切图 SIGINT 均正常退出，停止约 3.35–5.57 秒，重启约 11.18–15.50 秒，无残留和信号升级。
日志确认全部导航组件、map_server 及两个管理器的实际析构。自动回归也验证发布阻塞
4.5 秒时发信号，服务完成后有序析构，三个相关 CTest 回归均通过；七项静态检查最终通过。

测试结束没有留下压力测试进程。仿真、定位、collision recovery 和 Nav2 四个原启动
角色仍在运行；Nav2 launch PID 为 **16180**（仅本次运行记录，后续操作需重新查询）。
已恢复原图 **1245×757、0.05 m/cell、原点 (-13.8, -24.6)**，GetMap 数据 SHA256 与测试前
一致，全局 costmap 同步恢复，九个导航节点及两个管理器就绪。map_server、map_server_bond
各一个，`map → base_link` TF 可用；最终可用内存约 2948 MiB。

本次没有发送导航目标，没有验证带运动任务时的规划/控制效果，也没有在 7.8 GiB 环境
继续扩大到 8000 万栅格整套导航测试。对资源耗尽时能否始终保持服务，仍保留未验证边界。
