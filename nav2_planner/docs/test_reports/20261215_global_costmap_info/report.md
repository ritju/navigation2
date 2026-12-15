# 全局代价地图 INFO 日志验证 · 2026-12-15

[本次改动](../../global_costmap_logging.md)通过编译和组件化 Nav2 验证。初始加载及三次有效切图共 4 个检查点，**通过 4，失败 0，错误 0，跳过 0，未执行 0**。另外请求一次不存在的 YAML，返回 3，旧图保留，没有多余的尺寸调整日志。

[容器日志](raw/stack/bringup.log)第 224、352、377、404 行均有 `[INFO]` 级别的 `global_costmap.global_costmap` 静态层记录。对比[本次 GetCostmap 结果](raw/stack/report.json)，宽高逐项相等，分辨率为 0.05 米/格，误差小于 1e-6 米/格。九个生命周期节点在检查时均为 ACTIVE。容器和两个动作服务正常退出。

![横轴为启动与三次切图，纵轴为栅格数，橙线为 INFO 记录，柱高为服务读回的宽高](global_costmap.png)

[原图](global_costmap.png) · [逐项对照](raw/check.txt) · [环境、版本和文件摘要](raw/environment.txt)

## 执行记录

在已加载 ROS 2 Humble 和工作区环境的根目录运行。使用 CycloneDDS、本机独立域 91、静态 TF、系统时间，启动 path_check 和 collision_recover_node。[执行封装](raw/run.sh)设置回环网络和日志目录，[探针](raw/stack_with_actions.py)检查域为空再启动进程。以下三步退出码均为 0，复测时请把 raw 下的脚本复制到新目录保存新结果。

```bash
git -C src/navigation2 diff --check -- nav2_planner && cmake --build build/nav2_planner --target planner_server -j 2
d=src/navigation2/nav2_planner/docs/test_reports/20261215_global_costmap_info/raw
bash "$d/run.sh" stack env ROS_DOMAIN_ID=91 /usr/bin/python3 -B "$d/stack_with_actions.py"
MPLCONFIGDIR=/tmp/capella-map-switch-mpl /usr/bin/python3 "$d/check.py" > "$d/check.txt"
```

[构建输出](raw/build.txt) · [集成命令、起止时间和退出码](raw/stack/run.txt) · [校验及绘图脚本](raw/check.py)

未运行包级单元测试。未接入实机传感器或禁行区掩码，相关缺失告警见日志。未测试运动导航、非默认命名空间或日志量对性能的影响。
