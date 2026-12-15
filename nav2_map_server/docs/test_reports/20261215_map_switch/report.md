# Nav2 切图服务验证 · 2026-12-15

**结论**　在本机隔离 ROS 域中，`/map_server/load_map` 的 17 次有效请求全部成功，4 次无效请求均被拒绝且旧图可读。组件化 Nav2 切回初始地图后正常退出。未修改导航代码和运行配置。

## 组件化 Nav2

使用工作区 `nav2_bringup/bringup_launch.py`、默认参数、`use_composition:=True`、系统时间。启动图为 `carto_turtle`。用静态零位姿 TF 提供 `map → odom → base_footprint → base_link`。本次使用的[测试探针](raw/stack_with_actions.py)先检查域中没有其它节点，再启动所需的两个动作服务和导航进程。

| 请求顺序 | LoadMap 返回码 | 响应耗时 | 实测全局代价地图尺寸 | 原点 x, y（米） |
|---|---:|---:|---:|---|
| small_world | 0 | 242.5 ms | 1575 × 1581 | −33.659244, −43.853906 |
| big_map | 0 | 657.5 ms | 2580 × 2105 | −62.325476, −46.063837 |
| missing.yaml | 3 | 未计时 | 2580 × 2105 | −62.325476, −46.063837 |
| carto_turtle | 0 | 103.7 ms | 981 × 920 | −20.2, −24.7 |

- 按各自 YAML 阈值和 PGM 像素独立计算栅格 SHA-256。有效请求的响应、同时间戳的 `/map` 和 `/map_server/map` 读回值都与目标一致。全局代价地图通过 `/global_costmap/get_costmap` 检查尺寸、原点和分辨率（均为 0.05 m/格，浮点容差 1e-6）。九个生命周期节点在各检查点均为 ACTIVE，两个管理器均就绪。
- 缺失 YAML 时本版本返回 `RESULT_INVALID_MAP_METADATA`（3），日志中出现预期的文件读取错误。再次读取的时间戳、SHA-256 和代价地图几何参数与 big_map 相同。随后切回 carto_turtle 成功。详见[逐次结果](raw/stack_ready/report.json)和[容器日志](raw/stack_ready/bringup.log)。

## 独立地图服务

| 场景 | 有效请求 | 客户端响应耗时 | 最大心跳接收间隔 | RESET/STARTUP |
|---|---:|---:|---:|---:|
| [4111×2815 与 6000×4000 交替](raw/normal_local/report.json) | 10/10 | 1.105–2.772 s | 0.197 s | 2/2 |
| [发布延迟 4.5 s](raw/publish/report.json) | 2/2 | 4.516–4.516 s | 0.110 s | 1/1 |
| [响应延迟 4.5 s](raw/response/report.json) | 2/2 | 4.516–4.522 s | 0.111 s | 1/1 |

三组均使用工作区 map_server 和 lifecycle_manager。每组逐次校验响应及话题的地图元数据、栅格摘要、时间戳、ACTIVE 状态和服务端心跳，另做一次缺失 YAML 请求并校验旧图。注入延迟组交替使用 96×64 和 128×96 地图。服务等待上限 30 s，心跳超时阈值 4 s。各组管理器均无 `CRITICAL FAILURE`。

[查看原图](map_switch.png) · [绘图脚本](raw/chart.py)

![左侧为独立进程请求耗时和各组累计最大心跳间隔，右侧为组件模式响应耗时及全局代价地图尺寸](map_switch.png)

柱高取自各组 JSON 的 response_seconds，计时截止到客户端收到响应，未包括后续校验。左侧红线只适用于绿色心跳曲线。左图 1–10、11–12、13–14 和右图分别取自上面四组通过记录。

## 运行记录与复现

选定的 4 组集成测试最终通过 4、断言失败 0、错误 0、跳过 0、未执行 0。按全部 6 次启动尝试计，另有 2 次启动错误，均在发出切图请求前终止。以下各行链接包含实际命令、UTC 起止时间及退出码。

| 运行 | 域 | 退出码 | 观察 |
|---|---:|---:|---|
| [首次独立启动](raw/normal/run.txt) | 88 | 1 | [沙箱拦截 UDP 接口枚举](raw/normal/console.txt)，DDS 未能初始化 |
| [独立服务重试](raw/normal_local/run.txt) | 88 | 0 | 沙箱外仅本机回环，10 次切图通过 |
| [延迟发布](raw/publish/run.txt) | 89 | 0 | [发布注入日志](raw/publish/server.log) |
| [延迟响应](raw/response/run.txt) | 90 | 0 | [响应注入日志](raw/response/server.log) |
| [首次组件启动](raw/stack/run.txt) | 91 | 1 | [日志第 279 行](raw/stack/bringup.log#L279)显示 path_check 不可用，bt_navigator 激活失败，探针等待 50 s 后退出 |
| [组件复测](raw/stack_ready/run.txt) | 91 | 0 | 补启 path_check、collision_recover_node，3 次切图通过，launch 和两个辅助进程均以 0 退出 |

[环境、工作树状态与文件摘要](raw/environment.txt)记录 ROS 2 Humble、CycloneDDS、Navigation2 提交 d28f2625 及工作区已有改动。使用已有构建产物，未重新编译。复现时从工作区根目录加载 ROS 和工作区环境，将本报告目录复制到一个新目录，使用空闲域，避免覆盖证据。按对应 run.txt 第二行替换输出目录和探针路径，通过 [run.sh](raw/run.sh) 运行。例如复测组件场景可用以下命令，探针固定检查域 91。

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
out=$(mktemp -d /tmp/nav2-switch.XXXXXX)
cp src/navigation2/nav2_map_server/docs/test_reports/20261215_map_switch/raw/{run.sh,stack_with_actions.py} "$out/"
bash "$out/run.sh" stack_ready env ROS_DOMAIN_ID=91 /usr/bin/python3 -B "$out/stack_with_actions.py"
```

本次未接入真机、实时定位、激光或禁行区掩码，日志出现扫描数据和掩码缺失告警。未发送导航目标，未验证运动中切图、重定位、路径重规划、全局代价地图各栅格的代价值或跨主机性能。未运行包级单元测试。
