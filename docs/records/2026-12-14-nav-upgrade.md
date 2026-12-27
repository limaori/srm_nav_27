# SRM27 导航 P0–P2：实施与离线验收记录

2026-12-14，基于 `121007c` 的工作树；[设计与验收条件](../design/SRM27导航能力升级与仿真验收方案.md)。本机运行目录 `.cache/nav-upgrade/`，下文记为 `$D`，不提交构建产物。

**结论：安装预检失败，不能启动整栈。** 下表只统计实际运行的检查。没有启动导航、Gazebo 或实车；未修改或重装 Passage，未改动态障碍跟踪、动态速度场、全局仲裁、地图或默认频率。

| 阶段 | 已验证 | 未通过或未验证 |
|---|---|---|
| P0 | 两个入口 dry-run；源码、安装各两组配置；定位 16 + 27 项测试 | 消息 2/6，主 launch 0/2；无节点运行参数或稳态实测 |
| P1-A | 执行许可 8 项；局部路径 16 项；规划工作线程 10 项；离线评测 6 项 | 控制器构建在编译前被缺包阻止，未验证 ROS 接线、BT、平滑器、mux 或真实取消与续行 |
| P1-B | STEP 3 项；60 组 970 帧离线回放，候选分类符合预期 | 原相对高度门槛未检出断边；未接代价图，无跨边、绕行和制动证据 |
| P2 | Release、5 种子、400 次规划与 4000 次 MPC 求解 | 没有完整控制周期或跨进程预算证据，不提频 |

## P0：安装状态与参数

```bash
# 仓库根目录、新终端。两份 dry-run 只解析命令。
source install/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
D=.cache/nav-upgrade; mkdir -p "$D"
DRY_RUN=1 PREKILL=0 ./scripts/bringup/start_real_nav.sh > "$D/real.dry"
DRY_RUN=1 PREKILL=0 ./scripts/bringup/start_sim_nav.sh > "$D/sim.dry"
python3 tests/smoke/check_nav_baseline.py > "$D/preflight.json"
```

本机退出码依次为 0、0、1。[预检](../../tests/smoke/check_nav_baseline.py)检查安装来源、消息类型支持、两种 MINCO 消息的 64 位版本号序列化往返、两个主入口导入、源码和安装目录真实加载值。缺少 `PassageCommand`、`PassageHeading`、`PassageHeadingFeedback`、`PassageState` 和 `srm27_passage`。`srm27_minco_controller` 单包隔离构建被 colcon 拦在缺少 `srm27_passage/share/srm27_passage/package.sh`，不是编译通过。不得拿旧插件、替代路径或屏蔽导入脚本继续。

合并 real 的重复 `recovery` 后，real / sim 都加载 **5 m、12 m、LOST 不自动恢复**；源旋转窗口 20°、单次修正 2.5 m / 20°。安装目录仅刷新后端安装资源，未重编其 C++。加载器拒绝单文件重复键并显示路径及行号，允许父子显式覆盖。不要回退到重复键版本。

```bash
A=src/localization/backend/srm27_localization_adapter/test
python3 "$A/test_zlocalization_backend_adapter.py"
python3 "$A/test_zlio_bridge_math.py"
python3 tests/simulation/test_navigation_report.py -v
```

[压测采集器](../../tests/simulation/stress_grid_navigation.py)的 `--check-zlio --require-backend` 用于稳态后端必选组，没有后端样本也失败。`--snapshot 文件` 可重复提供地图、车模及实际参数快照，`--run-metadata 文件.json` 提供种子、定位模式、初值、轨迹来源、速度、自转及渲染设置。与提交、安装前缀和 SHA-256 一并写入 `manifest.json`。未填元数据不算可复现基线。故障用例另评，不修改稳态结论。

## P1-A：执行许可与故障判分

[许可状态机](../../src/planner/backend/srm27_minco_pipeline/include/srm27_minco_pipeline/localization_gate.hpp)由[控制器](../../src/controller/srm27_minco_controller/src/minco_mpc_controller.cpp)在显式开启时创建。仿真入口 `localization_guard:=True` 要求启用后端、仿真时钟、无通道场景、同版控制器。**默认 `rmuc_2027` 带通道，不可作为此试验场景。** 自动恢复组额外指定 `localization_auto_recovery:=True`，仅覆盖生成的仿真 profile，不替换车模外参与出生提示，不接受自定义 profile。两个开关均默认关闭，回退时关闭并重启独立仿真实例，不支持运行时绕过。

- 失信立即锁存；可信零戳状态不刷新 TF。单调接收超时与 ROS 戳年龄各 0.25 s，连续 NORMAL 投影 0.30 s，里程计平移速度 ≤0.03 m/s 且不同时间样本持续 0.10 s，才等待更新的 `map` 路径。超过 30 s 锁住并报告 `recovery_timeout`；发布者变化或时钟回拨要求重新激活。数值只为离线用例设定，未标定。
- `goal_epoch` 不作定位代次。`execution_epoch` 是本地许可号，失信边沿递增，并同时推进内部 `VersionSet.path_version` 和外部不透明 `path_version`，不改消息 ABI。清工作线程、旧轨迹、热启动、脱困和终点状态。旧成功、失败、已到达结果不得改变新任务。新轨迹须通过本地复验；输出前再次核对许可。Humble 无控制器取消回调，仿真接线只读 `follow_path/_action/status`；动作重叠、同目标抢占、topic 请求回显、外部热启动和 BT 独立脱困仍需闭环核验。
- [离线报告](../../tests/simulation/navigation_report.py)读 `telemetry.jsonl.gz`，固定坐标系按戳插值，间隔超过 0.25 s 不插，计算 XY RMSE、1 s 相对位移误差、覆盖率、末点误差。用原始点云戳计算控制诊断时的年龄，空帧或地图刷新不能使旧观测变新。单测中地图年龄保持 0、点云年龄达到 0.5 s。控制器与规划器分别统计；诊断有节流，不能把采样统计当全周期统计。`request_to_topic_ms` 是首个同版本消息到达，不是提交时刻。

```bash
# 仅分析已有采集，不启动节点。故障时间是仿真秒；人工等待组去掉 --automatic。
python3 tests/simulation/navigation_report.py RUN/telemetry.jsonl.gz --require-backend --hz 50
python3 tests/simulation/navigation_report.py RUN/telemetry.jsonl.gz --injected 42.0 --automatic --require-backend
```

独立故障判分器检查一次注入窗口内的失信、停车请求、最终平移输出、真值停稳、可信、稳定、新代放行和实际续行；未续行时间为 `null`。缺事件、旧代放行、取消后运动或停住后异常重启判失败。`sequence_ok` 只表示事件顺序，不证明重定位到正确区域；误匹配、Reset 次数及完整动作链仍需实测。

## P1-B：静态断边证据

[回放脚本](../../tests/simulation/blind_edge_replay.py)用真实 STEP `reachable_surface` 检查 5 cm 网格、3.3 cm 阈值的先验，T0 有封边且可经坡面连通，T1 去掉边界，T2 保留 2 m 先验、将物理边移至 1.5 m。正负落差各 5 种子，加入斜向接近、2 mm 高度噪声与 6% 随机缺测。独立进程调用真实 `GroundLayers`，再按普通 0.10–0.50 m 高度带统计，不含整套感知、缓存、体素层或仿真雷达。候选只读当前扫描，不取先验、标签或真值；要求至少六行同方向高差、上下各有连续支撑。只输出分类，不写地图。

| 场景 | 组数 / 帧 | 原高度带检出组 | 候选结果 |
|---|---:|---:|---|
| T0 完整先验 | 10 / 170 | 0 | 10/10，先验另验 |
| T1 去先验 | 10 / 170 | 0 | 10/10 |
| T2 移位 | 10 / 120 | 0 | 10/10 |
| T3 坡、接缝、遮挡 | 30 / 510 | 0 | 0 误报，遮挡 100 帧 unknown |

按合成前伸和半宽各 0.30 m 计算，正例每方向每组按种子首次检出剩余距离为 `[0.752, 0.776, 0.800, 0.776, 0.752]` m。该值受 1.2 m 视野和 0.1 m 采样间隔限制；不是实际雷达检出距离。未标定制动、包络及延迟，停车余量与跨边结果均为 `null`。`edge.json` 按组记录，`scans/*.npz` 保存每帧点、高度、标记、分类和独立真值。

## P2：组件测量与提频决定

[基准](../../src/planner/backend/srm27_minco_pipeline/test/benchmark_navigation.cpp)使用 Release、240×240 空闲栅格、0.05 m 分辨率、3 m 视野、1.5 m/s、3 m/s²，MPC 预测 30×0.02 s。先冒烟和预热，种子 1–5 每组 40 条随机方向路径，每条 10 个配对参考点，交替两组顺序。**50/100 仅改变 MPC 首步间隔 20/10 ms；不是按该频率调度。** `ldd` 确认 core 与 pipeline 来自隔离安装，地图核心和 qpOASES 来自工作空间安装。

| 组件 / 间隔 | 样本 | P50 / P95 / P99 / 最大值（ms） | 求解失败 / 超预算 |
|---|---:|---|---|
| `PlanningWorker::runOnce` / 20 ms 组 | 200 | 6.226 / 7.049 / 8.912 / 11.048 | 0 / 0（规划 100 ms） |
| `PlanningWorker::runOnce` / 10 ms 组 | 200 | 6.283 / 7.908 / 10.337 / 17.123 | 0 / 0（规划 100 ms） |
| `MpcSolver::solve` / 20 ms | 2000 | 0.368 / 0.505 / 0.796 / 3.578 | 0 / 0 |
| `MpcSolver::solve` / 10 ms | 2000 | 0.369 / 0.531 / 0.745 / 3.799 | 0 / 0 |

ESDF 单独建场 P95 为 2.157 / 2.013 ms，规划内复验 P95 为 0.092 / 0.094 ms。MPC 配对差值（10 ms 减 20 ms）中位数 +0.00186 ms，两组 5 ms 求解器超期标志均为零。各种子 MPC P95 分别为 `[0.488, 0.505, 0.538, 0.532, 0.471]`、`[0.530, 0.586, 0.441, 0.508, 0.456]` ms。`perf.csv` 保存逐次结果，`perf.json` 给出各组、种子及配对分位数。不能从空图求解时间推出 100 Hz 整栈可行性；缺队列、锁、完整回调、最终命令、CPU/RSS 与实时因子配对实测。维持 10 Hz 规划、50 Hz 控制和现有复验策略。

## 离线复现

遵守 [AGENTS.md](../../AGENTS.md)，每包前确认无编译残留并检查 `free -h`；单包串行，另开终端监控内存，available 低于 1 GiB 立即停止。下列步骤只复现隔离组件，不安装到主工作空间。`SRM27_OFFLINE_PROBES` 默认关闭。

```bash
# 沿用上面的 D 和环境。每次仅运行一条构建命令，成功后再进入下一条。
ps -C cc1plus,make,colcon,gmake -o pid,comm; free -h
JOBS=2 PKG_WORKERS=1 ./scripts/build/build_safe.sh --packages-select srm27_minco_core \
  --build-base "$D/build" --install-base "$D/install" --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
source "$D/install/local_setup.bash"
ps -C cc1plus,make,colcon,gmake -o pid,comm; free -h
JOBS=2 PKG_WORKERS=1 ./scripts/build/build_safe.sh --packages-select srm27_minco_pipeline \
  --build-base "$D/build" --install-base "$D/install" --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTING=ON -DSRM27_OFFLINE_PROBES=ON
source "$D/install/local_setup.bash"
P=$D/build/srm27_minco_pipeline
"$P/test_local_path" && "$P/test_planning_worker" && "$P/test_localization_gate"
python3 -m pip install --only-binary=:all: --target "$D/step" --no-deps \
  cadquery-ocp-novtk==7.9.3.1.1 fast-simplification==0.2.0
PYTHONPATH="$D/step" python3 tests/simulation/test_step_field_navigation.py -v
PYTHONPATH="$D/step" python3 tests/simulation/blind_edge_replay.py "$P/probe_ground_layers" \
  --dump "$D/scans" > "$D/edge.json"
"$P/benchmark_navigation" "$D/perf.csv" > "$D/qp.log" && \
  python3 tests/simulation/navigation_report.py "$D/perf.csv" > "$D/perf.json"
```

继续整栈验收需要另行提供包含现有通道包与六个消息的匹配安装环境。在此之前不放行。恢复后先构建、验证同版 pipeline 与控制器，再从只加载目标工作空间的新终端重跑预检，不把离线 overlay 混入正式基线。
