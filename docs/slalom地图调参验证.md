# rmul_slalom 连续绕杆验证

2026-12-22，洞哨 normal 在当前场地连续完成四次仿真。使用真值里程计、YAstar、MinimumSnap 和规划层 MINCO，关闭 Gazebo GUI 与 RViz。保留原始 world.sdf、出生点以及 missions/rmul_slalom_waypoints.yaml 的 13 个航点和顺序。

| 记录 | 任务入口 | 仿真时间 | 墙钟时间 | 途中最低真值速度 | 最小车身余量 | 顺序通过 |
|---|---|---:|---:|---:|---:|---:|
| through108 | 独立动作客户端 | 14.425 s | 15.970 s | 0.755 m/s | 23.96 mm | 13/13 |
| through109 | 独立动作客户端 | 14.446 s | 15.908 s | 0.768 m/s | 25.48 mm | 13/13 |
| through110 | 独立动作客户端 | 14.525 s | 18.641 s | 0.654 m/s | 25.72 mm | 13/13 |
| through111 | 调试台使用的航点脚本 | 14.390 s | 16.111 s | 1.046 m/s | 24.57 mm | 13/13 |

前三轮从提交 NavigateThroughPoses 到收到成功结果计时。第四轮由旁路记录器从动作状态 EXECUTING 计到 SUCCEEDED，脚本自身打印 16.2 s。四轮均包含首次规划、起步和终点制动。每轮重新启动一套仿真。第四轮只有一个任务 ID，无取消、重发或恢复。未通过浏览器操作，也未做实车验证。

![第四轮的 MinimumSnap 路径、真实车心轨迹和速度曲线](records/2026-12-22-slalom.svg)

图中浅灰圆以杆为中心，半径为杆半径 0.030 m 加车心所需净空 0.453 m。四次最窄处均在第四杆。图下方给出各杆中心 0.90 m 范围内的最低真值速度。

## 速度和停车核对

五段直线均取 x 在 2.7 至 7.3 m 内、y 距对应直线中心小于 0.35 m 的区间。表内速度单位为 m/s，指令取速度合成后的 cmd_vel_sim，真值取仿真 odometry 的平面合速度。

| 直线 | 四轮指令峰值 | 四轮真值峰值范围 | 航点脚本这一轮的平均真值 |
|---|---:|---:|---:|
| 1 | 4.000 | 3.946–3.951 | 3.758 |
| 2 | 4.000 | 3.946–3.948 | 3.839 |
| 3 | 4.000 | 3.947–3.950 | 3.787 |
| 4 | 4.000 | 3.946–3.947 | 3.746 |
| 5 | 4.000 | 3.939–3.949 | 3.511 |

- 途中最低速度按首次达到 1 m/s 至最后一次达到 1 m/s 之间的全部真值样本统计，保留中间低速段。另从首次至末次达到 0.1 m/s 检查停车。四轮底盘指令和真值均无途中低于 0.1 m/s 的样本，终点最后一帧均为零。through110 上游 cmd_vel_controller 有一帧零指令，平滑后的底盘指令和车速仍连续。
- 真值按顺序检查每个航点 0.35 m 邻域，另核对最近时刻严格递增，四轮各点最近距离均在 0.272 m 内。末点受可达位置影响，规划终点约为 (7.86, 5.54) m，原航点为 (8.014, 5.542) m，终点容差 0.18 m 针对规划终点。
- 按相邻真值位置连线每隔不超过 5 mm 插值，对 world.sdf 的 81 个碰撞体计算最短平面距离，减去车身半径 0.433 m 得到车身余量。这个采样核查不构成连续时间保证。日志中偶有局部候选轨迹被拒绝和控制周期超时，开启 GUI 或负载变化可能影响复现。

## 调整及依据

- 对照本地 tdt-nav-kit/main.cpp 的走廊求解示例，保留原 MinimumSnap 求解器。之前 through95、through96 用时 16.036、16.006 s，碰撞迭代只允许 1 次，日志显示 bad=4/88，沿用 128 点 YAstar 原路径。现在先将原路径预处理为 64 点，最长输入段 1.2 m，走廊范围 0.085 m，开启严格碰撞检查，最多迭代 8 次。四轮都在第 6 次通过，输出 681 点，求解耗时 127.5 至 181.7 ms。日志已区分无可用解、未通过碰撞检查和成功采用平滑路径。
- maps/rmul_slalom/simulation/sim.yaml 使用全局、局部 8 mm 栅格，局部图扩大至 9 m × 9 m。全局和局部膨胀半径均为 0.30 m。车身半径加 20 mm 硬余量为 0.453 m，优化软余量为 0.055 m。可用 python3 scripts/mapping/rasterize_slalom_world.py 从当前 world.sdf 重建 navigation_8mm.yaml 和 PGM。
- 规划层 MincoPlanner 以 15 Hz 生成轨迹，规划视野从 2.8 m 增至 3.85 m，关闭本场地的热启动，转弯参考速度 2.06 m/s，转弯检测窗口 0.52 m。控制器通过 topic 接收 planning/minco_trajectory，执行复验和 MPC 跟踪。共享规划代码在轻微超限时先按实际比例修正轨迹时长，减少不必要的整段降速，保留后续复验。
- 平移上限 4 m/s、加速度上限 14 m/s² 与实车配置一致，未改变仿真动力学。MPC 前视 0.10 s，速度约束多边形由 16 边增至 24 边。仅本场地启用 0.065 m/s 巡航补偿，默认值为零，接近限速且未来参考方向一致时才补偿，之后仍执行限速和制动检查。动力学响应和接触使直线真值峰值约为 3.95 m/s。
- 本场地的 safety.project_braking_velocity 保留可行的切向速度，按反应和制动距离检查候选速度。没有强制最低速度，保留轨迹过期停车。navigate_through_poses_slalom.xml 按顺序移除已通过的航点，接受半径 0.30 m。全局重规划频率为 0.02 Hz，适于当前静态绕杆场地，遇到新路障时全局改道可能较慢。

## 复现

调试台选择 rmul_slalom、洞哨 normal、真值定位、YAstar 和 MinimumSnap。选择 rmul_slalom_waypoints.yaml，使用“途径点模式”，只在终点停车。命令行可在工作空间根目录打开两个终端，先启动仿真，待导航栈激活后再执行航点脚本。

```bash
OPEN_MODE=direct ./scripts/bringup/start_sim_nav.sh \
  -m rmul_slalom --ground-truth --yastar-planner --minisnap-smoother \
  --no-behavior --robot-model dongshao --dongshao-mode normal --no-gui --no-rviz
```

```bash
./scripts/bringup/start_waypoints.sh --file missions/rmul_slalom_waypoints.yaml --pass-through
```

本机记录位于 .diag_tmp/slalom_speed_20261222/through108 至 through111。各目录的 summary.json 为独立核查结果，trace.jsonl 为真值和诊断，commands.jsonl 为控制器与底盘指令，paths.jsonl 为路径，nodes.log 记录插件加载和求解结果。through111/waypoints.log 包含调试台对应的航点脚本输出。
