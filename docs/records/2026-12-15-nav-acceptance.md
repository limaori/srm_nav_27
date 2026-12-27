# 2026-12-15 控制器编译、Gazebo 闭环与整栈性能验收

基线 `c5fe8d4`，ROS 2 Humble，i7-1260P，15 GiB 内存。本记录补充[前一轮离线结果](2026-12-14-nav-upgrade.md)，按[方案](../design/SRM27导航能力升级与仿真验收方案.md)分开验收常规导航、实验保护和性能。此次只改测试与记录，未修改通道、动态障碍跟踪、动态速度场、公共行为树、速度仲裁、实车或默认参数。

**验收结论：** 编译与默认树静态闭环通过；整栈性能已测，不批准默认提频。实验定位保护配默认树的去程超时，只有隔离测试树通过短时断流试验。

## 1. 构建与场景

- 主工作空间 `install/` 有真实的 `srm27_passage`。预检 6 个消息、2 个 launch、4 套源/安装参数都通过；恢复范围为 5/12 m，`automatic_when_lost=false`。控制器第一次链接缺三参 `Esdf2D::build`，规划器第一次编译缺 YAstar 传递导出的头文件。分别重建地图核心和导航规划器，再构建下游，未用空接口或跳过依赖。控制器/规划器 `ldd -r` 无缺失，插件加载通过。
- Release、`BUILD_TESTING=ON`，每次只构建一个包，包内 `-j2`。`ctest -R '^test_' -j1`：pipeline 3/3、controller 6/6、planner 1/1。编译后实际启动安装的控制器、规划器，不是离线求解器。
- 无通道的 `rmul_slalom`，无地图定位先验，ZLIO + 后端，`map=odom` 起步。测试副本将静态场地、栅格原点、出生点与目标统一平移 (−2, −1.5) m，未事后配准真值。真值仅供评测，订阅者为 `grid_stress`。真实 Gazebo 物理、仿真雷达、地形、Nav2、平滑器、坐标变换、mux 和速度适配器；非组合、无 GUI、无 RViz、无行为决策或自转。不是全赛场、盲重定位或实车验收。
- 速度上限 3.5 m/s，机器人半径 0.388 m，额外余量 0.06 m，XY 到点容差 0.40 m。稳态沿用脚本判据：每段 action 成功，真值终点误差 ≤0.42 m，结果后观察 0.8 s、最后 0.4 s 峰值速度 <0.10 m/s，无底盘与场地接触。后端必须有状态、最终 NORMAL 且无 LOST；ZLIO 单 epoch、无故障、有雷达更新、最大帧间隔 <0.5 s、XY P95 ≤0.15 m。

## 2. 定位保护：默认树有阻塞，专用树的断流试验通过

### 现场验收：让车在运动中断流，观察自动停车和续行

先关掉已有 Gazebo、RViz、导航实例，**不要同时运行两套**。在项目根目录执行（一条命令，自动加载工作空间）：

```bash
./scripts/test/accept_localization_recovery.sh --gui --pause-seconds 0.8
```

无显示器时去掉 `--gui`；省略 `--pause-seconds` 默认 0.45 s。只支持 0.30–1.00 s 的短时断流。[脚本](../../scripts/test/accept_localization_recovery.sh)启动无通道场地与专用树，先核验参数，再向 (4.4, 0.8) 只发一个目标。无需点目标或手动恢复。控制器进入 `running` 且平移命令 ≥0.6 m/s 后，[注入器](../../tests/simulation/fault_recovery_acceptance.py)只暂停本次导航进程树中的唯一仿真定位后端，按墙钟恢复。不要在测试中暂停世界或关闭窗口。

观察车体启动、中途减速停住、重新起步直至目标。以终端 **PASS**、退出码 0 和新建 `.cache/nav-recovery-*/fault.json` 的 `passed: true` 为准。除了到点、停稳、无接触等常规检查，还要求故障前真值已运动、`projection_timeout`、命令归零、真值速度 ≤0.03 m/s 持续 ≥0.1 s、恢复可信、新路径及新版本请求/回复、控制器接受且执行代次增加、真值重新运动；不允许未放行重启。`sequence_ok` 单独为真不等于全部通过。失败看 `checks`、`fault.missing`、`fault.violations` 和 `run/trace.log`；`injection.json` 记录注入时刻，`run/telemetry.jsonl.gz` 保存原始遥测。

2026-12-15 新入口实测（各一次，秒数从注入起按仿真时钟计算）：

| 目录后缀 | 模式 / 断流墙钟 | 停车请求 | 命令归零 | 真值停稳 | 新代放行 | 真值续行 | 终点误差 | 结果 |
|---|---|---:|---:|---:|---:|---:|---:|---|
| `22v8r05o` | 无界面 / 0.45 s | .213 | .533 | .693 | .893 | .953 | .265 m | PASS |
| `w7dqx_6e` | Gazebo GUI / 0.80 s | .223 | .543 | .703 | 2.643 | 2.703 | .290 m | PASS |

GUI 组在注入前建轨阶段已有一次 `projection_timeout`，注入后的恢复窗口还出现两次 `not_stopped`，未在这些等待阶段提前运动。表中 PASS 仅指指定的运动中断流及后续闭环，不能视作全程没有其他状态抖动，更不是有先验 LOST 重定位通过。

### 现场验收：1 m 位置跳变与 55° 航向跳变

这两项是**控制器输入故障注入**，不是瞬移 Gazebo 车体，也不直接改 ZLIO/后端真实估计。测试进程将真实 `/red_standard_robot1/odometry` 中继到专用隔离话题 `acceptance/minco_odom`，仅让 MINCO 控制器与 topic 规划器订阅该话题；在车体移动且控制器 `running` 时，把连续 0.20 s 的输入位姿分别加上 `x +1.0 m` 或 `yaw +55°`，然后恢复原始消息。测试启动时核实两插件都订阅隔离话题、无其他发布者、阈值未改变，遥测记录扰动前后实际位姿差、帧数及撤扰时间。Gazebo 真值保持独立，用于判定保护停车，避免把“机器人被瞬移”误当作定位跳变。该实验模拟 MINCO 输入层异常，不代表已验证后端接受全局修正后的 map→odom 错位或前端定位算法本身。

执行（各命令每次单独运行；脚本会在自己的 ROS/Gazebo 隔离域启动并清理，不得并行开两套）：

```bash
./scripts/test/accept_localization_recovery.sh --fault position  # +1 m
./scripts/test/accept_localization_recovery.sh --fault yaw       # +55°
./scripts/test/accept_localization_recovery.sh --fault yaw75     # +75°阈值对照
```

`position` 和 `yaw75` 是期望触发保护的正例：要求撤扰之前出现 `odom_invalid`、普通速度命令归零、Gazebo 真值停稳，输入恢复后经过停稳/可信门槛、获取并接受新的路径和轨迹，再继续原目标且无接触。`yaw` 是边界行为探针：当前控制器 `max_yaw_jump=1.20 rad ≈68.75°`，故 55°（0.960 rad）小于阈值，预期不触发 Reset/`odom_invalid`。该组即使正常到点也会因缺少故障停车证据而 **FAIL**，这是正确的验收结果，不可算“异常恢复通过”。75°（1.309 rad）超过阈值，作为该阈值实现的阳性对照。不要为了让 55° 用例通过而提高门槛或改源代码；若产品需求规定 55° 也必须停车，应另行评审阈值与误停率后改实现并重跑回归。

本轮现场记录：`position` 注入实测相邻有效样本约 1.009 m，0.20 s 内 4 帧；0.019 s 后保护停车，最终命令归零 +0.119 s，真值停稳 +0.279 s，新执行代次 +0.859 s，真值续行 +0.899 s，到点误差 0.260 m，PASS。`yaw` 实测相邻样本航向差 54.99°，保护状态保持 `running`，真值速度约 0.557–1.500 m/s，撤扰前无停车；故障判分 FAIL（预期），只说明此阈值下 55° 未触发。`yaw75` 实测 75.03°，触发 `odom_invalid` 并停稳、重规划、续行，到点误差 0.279 m，PASS。每次完整报告为 `.cache/nav-recovery-<随机后缀>/fault.json`，实际注入证据在同目录 `injection.json`，逐帧事件在 `run/telemetry.jsonl.gz`。这只是单次确定性仿真验收，不替代随机种子/多次误停率统计、后端全局修正异常或实车测试。

### 初次冒烟与五组试验

首次冒烟 `smoke/first` **失败**：开启实验 `localization_guard` 配合[默认树](../../src/bringup/srm27_nav_bringup/nav2_bt/navigate_to_pose_w_replanning_and_recovery.xml)，首目标 (2.4, 0.4) 14 s 超时。后端持续 NORMAL，控制器进入 `await_new_path`。保护要求 NORMAL 连续 0.30 s 且停稳 0.10 s 后收到更新的路径；默认树校验旧路径有效便复用，不一定触发重算。原地返回成功不能抵消去程失败。

不放宽新路径门槛，不修改公共树。仅在无通道测试副本选用[隔离测试树](../../tests/simulation/localization_guard_route.xml)，以 1 Hz 重新请求全局路径，不执行清图/后退恢复。`smoke2/first` 两段成功。**没有修复默认树配合实验开关的阻塞，不能据此把保护升为默认。** 下节性能组全部使用默认树且实验开关关闭。

`smoke2/gap1…5`：`topic` 50 Hz，各次先独立返回原点，再发去程目标。首次 `cmd_vel_sim` 平移 ≥0.6 m/s 时记录 `/clock`，只暂停本次 launch 下唯一的仿真后端子进程 0.45 s 墙钟，随后恢复；其他节点、物理时钟继续运行。没有向定位或 TF 写入真值。表中为从注入开始的仿真秒，观测时刻按最新真值时钟量化，并非精确的进程内时间。

| 路线种子 | 超时停车请求 | 最终平移归零 | 真值停稳 | 重获可信 | 稳定 | 新代提交 | 真值续行 | 终点误差 m |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | .197 | .517 | .677 | .457 | .777 | .897 | .957 | .286 |
| 2 | .198 | .498 | .678 | .458 | .878 | 1.938 | 2.018 | .269 |
| 3 | .219 | .579 | .759 | .459 | .939 | 1.939 | 1.979 | .305 |
| 4 | .198 | .518 | .698 | .458 | .878 | .918 | .978 | .341 |
| 5 | .211 | .551 | .711 | .471 | .891 | 1.951 | 1.991 | .276 |

5/5 出现 `projection_timeout`，执行代次增加，归零后无提前运动，停稳后才提交新代并续行，均到点、无接触。停车请求到最终零速仍需 0.30–0.36 s，不是立即制动。`--automatic` 只让离线判分要求观察到续行，没有开启后端 LOST 自动恢复。各次后端 epoch 均为 0；未验证有先验误匹配、持续 LOST、重启、取消恢复或完整 P1-B 断边场景。

## 3. 默认树闭环与性能

**四组共 20/20 次往返、40/40 段到点停稳，0 次场地接触，0 次 Nav2 恢复。保留 `topic`，不把控制提到 100 Hz。** 每组先单独跑一次往返冒烟，不计入分母。第一次 `internal50` 冒烟后 DDS 参数发现失败，未进入正式采样；保留 `internal50-discovery`，加入有限重试，重启后重跑整组。每组同一进程连续跑 5 次，不重置位姿，初始离原点最多 0.324 m。种子只控制目标扰动，不是物理引擎种子。四组串行，未随机化顺序，不推断任务级 P99 或长期可靠性。

每格为 **两段导航耗时之和（仿真 s，不含停车观察） / 该轮控制耗时 P95（ms）**。目标为平移后的场地坐标，回程均为 (0,0)。

| 种子 / 去程目标 m | topic 50 | internal 50 | topic 100 | internal 100 |
|---|---:|---:|---:|---:|
| 1 (3.934, 1.155) | 4.06 / 3.289 | 4.10 / 6.584 | 4.04 / 3.208 | 4.18 / 2.800 |
| 2 (4.756, 1.250) | 4.60 / 3.305 | 4.66 / 3.412 | 4.52 / 2.787 | 4.72 / 2.946 |
| 3 (4.038, 0.867) | 3.98 / 3.715 | 4.18 / 3.218 | 4.06 / 2.770 | 4.14 / 2.719 |
| 4 (4.036, 0.448) | 4.04 / 3.721 | 4.20 / 3.058 | 4.08 / 2.827 | 4.12 / 2.689 |
| 5 (4.423, 1.055) | 4.34 / 3.349 | 4.46 / 3.803 | 4.40 / 2.719 | 4.46 / 3.029 |

### 周期与违约

四组都把控制器与 MINCO 规划器诊断周期设为 0（逐次），未改安全阈值。控制耗时是插件内部单调时钟 `total_control_time_ms`，不是全链延迟。仿真周期取同段相邻控制诊断的消息头；墙钟间隔取评测器收到诊断的单调时间，包含中间件和订阅调度。表中分位数均按**全部样本**计算，单位 ms。耗时以实际 20/10 ms 为预算；间隔超过 1.5 个目标周期仅作长间隔指标，不等于 DDS 丢包数。

| 组 | 控制 P50 / P95 / P99 / 最大 | 超预算 | 仿真周期 P50 / P95 / P99 / 最大 | 实测 Hz | 墙钟间隔 P50 / P95 / P99 / 最大 | 墙钟长间隔 |
|---|---|---:|---|---:|---|---:|
| topic 50 | 1.379 / 3.503 / 5.017 / 6.111 | 0/1010 | 20 / 22 / 24 / 26 | 50.06 | 19.958 / 23.005 / 24.503 / 26.289 | 0/1000 |
| internal 50 | 1.524 / 3.553 / 6.811 / 71.264 | 2/1046 (0.19%) | 20 / 22 / 23.65 / 29 | 50.52 | 19.962 / 23.009 / 24.620 / 74.472 | 4/1036 |
| topic 100 | 0.995 / 2.827 / 3.723 / 5.730 | 0/2016 | 10 / 12 / 13 / 14 | 100.19 | 9.961 / 12.433 / 13.770 / 15.947 | 2/2006 |
| internal 100 | 1.040 / 2.847 / 3.844 / 9.263 | 0/2063 | 10 / 12 / 13 / 19 | 100.09 | 10.002 / 12.078 / 13.238 / 20.716 | 3/2053 |

- `internal50/seed1` 连续两次 71.264 和 26.740 ms。最长这一帧快照 31.610 ms、ESDF 建场 18.500 ms、首轮 QP 9.642 ms，期间真值时钟停在 42.842 s。不能仅凭仿真周期或 QP 均值判通过，也不能从快照耗时断言是锁竞争。四组 Nav2 `Control loop missed` 日志数依次为 3、3、0、7（**含冒烟**）；不是插件超预算次数。
- 仿真时间长间隔只有 `internal100` 1/2053。`missed_deadline_count` 合计 1、5、0、8，包含工作线程繁忙或多次 QP 的计数，不能作调度违约率。首轮 QP >5 ms 分别为 1/862、5/900、0/1733、1/1788。

### 规划、地图和执行链

| 组 | 规划正耗时样本数，P50 / P95 / P99 / 最大 ms | 首轮 QP P95 ms | 控制快照 / 建场 P95 ms | 原始云 / 地形云年龄 P95 ms | 发目标至首条运动命令 P95 ms |
|---|---|---:|---|---|---:|
| topic 50 | 249，3.138 / 10.990 / 15.768 / 15.895 | 1.997 | .083 / 1.643 | 112 / 82 | 96.514 |
| internal 50 | 1034，2.247 / 7.163 / 12.069 / 22.853 | 1.997 | .095 / 1.683 | 102 / 82 | 75.771 |
| topic 100 | 250，2.662 / 8.868 / 14.744 / 16.185 | 1.309 | .090 / 1.649 | 122 / 92 | 87.402 |
| internal 100 | 2035，1.777 / 6.078 / 9.407 / 14.503 | 1.594 | .085 / 1.667 | 112 / 92 | 82.326 |

- `replan_frequency=10` 是配置，不是实测恒定求解频率。`internal` 取工作线程回收时的诊断，存在逐控制周期热启动；`topic` 取 planner_server 自身诊断，两者不能按次数一比一对齐。无 `planning_time_ms` 样本超过 100 ms。`internal` 两组各出现 1 次 `validation_failed` 诊断；`topic` 两组分别有 19、3 帧 `external_trajectory_rejected`，观察到前缀短于 MPC 窗口加停车时间；50 Hz 另有 2 帧过期。四组 `rejected_stale_result_count` 合计 0，不等于无轨迹拒绝。
- `topic` 50/100 的 planner_server 快照 P95 为 .511/.527 ms，建场 P95 为 11.916/11.879 ms。按 `(goal_epoch,path_version)` 首次请求到首个非空同版本回复墙钟 P95 为 21.707/25.698 ms（12/10 对，未配对 0）；按每段首请求到首个接受诊断为 41.436/32.932 ms。`internal` 首个 full 诊断至首次轨迹编号变化为 22.941/22.604 ms。均为订阅端观测，不是直接测得的队列等待或加锁时长。
- 点云取已收到且不晚于当前真值时间的最新非空源时间，不以 `map_age` 代替；不能证明具体哪帧已被图层消费。运动命令以 `cmd_vel_sim` 平移 >0.03 m/s 计。平滑后 `cmd_vel_nav_fake` 墙钟频率四组中位数都约 50 Hz，`cmd_vel_sim` 约 196 Hz（含重复输出），**控制提频未让平滑器产生 100 Hz 新命令**。

### 资源和定位

资源每约 0.5 s 对两条 launch 的子进程树采样，包含 Gazebo、桥与导航，不含 launch 父进程、评测器和桌面。取首次发目标至末次 action 结束的窗口，CPU 为相同 PID 集合两次 CPU 秒增量除墙钟增量，RSS 求和会重复计算共享页。RTF 用评测器 `/clock` 窗口，含预备和停稳。

| 组 | CPU 核 P50 / P95 | 控制器 / 规划器核 P50 | RSS 峰值 MiB / 线程峰值 | RTF 中位 / 最小 | XY RMSE mm | 1 s 相对误差 P95 最大 / 末点误差最大 mm | 时间配对覆盖率 | 真值到点误差最大 m |
|---|---|---|---|---|---:|---|---|---:|
| topic 50 | 6.08 / 6.55 | .266 / .267 | 1552 / 410 | .999 / .995 | 1.924 | 5.138 / 3.911 | 91.2–94.3% | .324 |
| internal 50 | 6.11 / 6.55 | .382 / .172 | 1532 / 410 | .997 / .973 | 1.922 | 4.220 / 2.663 | 94.2–95.6% | .284 |
| topic 100 | 6.23 / 6.50 | .307 / .252 | 1566 / 409 | .997 / .985 | 3.698 | 7.648 / 5.496 | 90.7–94.0% | .292 |
| internal 100 | 6.33 / 6.82 | .516 / .171 | 1551 / 409 | .998 / .997 | 1.665 | 4.973 / 1.828 | 89.0–94.9% | .281 |

定位按同一场地坐标系插值，跨越 >0.25 s 的空洞不配对，RMSE 按有效位置样本加权。短程、无先验、无自转，毫米级轨迹误差不是到点精度。100 减 50 Hz 的逐种子配对中位差：`topic` 导航总时长 +0.04 s、控制 P95 −0.631 ms、平均 CPU +0.072 核；`internal` 为 0.00 s、−0.498 ms、+0.189 核。无稳定任务收益，不能据此承诺硬实时。回退后使用与仓库参数逐字节相同的副本，运行值 `topic`、规划 10 Hz、控制及平滑 50 Hz、诊断周期 0.5 s、保护关闭；`rollback/smoke` 两段成功，误差 .255/.277 m，无接触。

## 4. 复现和证据

本机原始目录 `.cache/nav-accept/`（未入库）。`report.json` 为四组汇总，`<组名>/seed1…5/` 各含 `manifest.json`、`result.json`、`telemetry.jsonl.gz`，上层保存参数、进程采样、实际命令与日志；`smoke2/gap*/injection.json`、`recheck.json` 保存独立断流时间和复判。`smoke` 命名的冒烟、故障及回退均不混入性能分母。

在仓库根目录使用已安装配套依赖的工作空间。按 [AGENTS.md](../../AGENTS.md) 单包串行，构建期间监控内存，低于 1 GiB 立即停止。下列构建命令每次只替换一个 `pkg`，按需依次为 `srm27_map_core`、`srm27_nav_planner`、`srm27_minco_pipeline`、`srm27_minco_controller`、`srm27_minco_planner`。不做全栈重建。

```bash
source install/setup.bash
ps -C cc1plus,make,colcon,gmake -o pid,comm; free -h
pkg=srm27_minco_controller
JOBS=2 PKG_WORKERS=1 ./scripts/build/build_safe.sh --packages-select "$pkg" \
  --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
python3 -B tests/smoke/check_nav_baseline.py
for p in srm27_minco_pipeline srm27_minco_controller srm27_minco_planner; do
  ctest --test-dir "build/$p" -R '^test_' -j1 --output-on-failure || break
done
python3 -B tests/simulation/test_navigation_report.py -q
```

[串行运行器](../../tests/simulation/run_slalom_acceptance.py)从正式入口 dry-run 提取启动参数，使用独立 ROS 域 86、本地 DDS、独立 Gazebo partition；有旧实例或输出目录则拒绝启动。每条命令成功退出后再运行下一条。`--guard` 只用于专用树的无故障往返，**不会**自动暂停节点。断流复判需要另有实际注入的时间，不能用无故障日志代替。

```bash
export LD_LIBRARY_PATH="$(tr ':' '\n' <<<"$LD_LIBRARY_PATH" | grep -v '^/opt/MVS/' | paste -sd: -)"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
mkdir -p .cache
D=$(mktemp -d "$PWD/.cache/nav-rerun.XXXXXX")
T=tests/simulation
python3 "$T/run_slalom_acceptance.py" "$D/topic50" --source topic --hz 50
python3 "$T/run_slalom_acceptance.py" "$D/internal50" --source internal --hz 50
python3 "$T/run_slalom_acceptance.py" "$D/topic100" --source topic --hz 100
python3 "$T/run_slalom_acceptance.py" "$D/internal100" --source internal --hz 100
python3 "$T/slalom_report.py" "$D"/{topic50,internal50,topic100,internal100} > "$D/report.json"
python3 "$T/run_slalom_acceptance.py" "$D/rollback" --source topic --hz 50 --baseline
# 复判本机已记录的第一次断流（仿真时间，非墙钟）
python3 "$T/navigation_report.py" .cache/nav-accept/smoke2/gap1/telemetry.jsonl.gz \
  --hz 50 --require-backend --injected 124.645 --automatic
```

[汇总器](../../tests/simulation/slalom_report.py)指定目录缺种子、错配路线或关键数据缺失不算通过；返回码对应稳态功能及数据完整性，超预算数单列，不把功能通过等同于满足所有周期预算。离线脚本另修正两处测量偏差：世界运行中途接入时忽略首包真值前的零时间；略早于真值时钟到达的点云在时间赶上后再计入，不永久丢弃。
