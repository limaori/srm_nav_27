# SRM27 导航能力升级与仿真验收方案

> 状态：**已实施离线部分，整栈验收阻塞** ｜ 2026-12-14 ｜ 对照提交 `121007c`
>
> 参考：[北理工追梦战队《RoboMaster 哨兵导航 V2》](https://www.bilibili.com/video/BV1CBCizNEUz/)。视频用于选择场景，不是对方源码或我方验收报告。下文保留设计目标；具体实现、实测值、与设计的差异见[实施与验收记录](../records/2026-12-14-nav-upgrade.md)。

**本轮只做四件事：核对启动环境与定位配置、验证普通导航的定位恢复、盲测 5 cm 断边、测量规划与控制性能。** 保留 YAstar、MINCO、MPC 和多层地形架构。仅在离线回放和隔离仿真中验收，不改变实车默认定位模式。

> **范围限制：低净空通道（Passage）、动态障碍跟踪、动态速度场保持现状。** 不新增、修改或停用这三项功能，不调整其接口、配置、标定、控制权或验收标准。测试使用不经过低净空通道的静态场景。若共用接口、地图或控制链的改动无法与上述功能隔离，则暂停该项改动，只保留观测结果。

## 1. 哪些问题值得做

| 视频场景 | SRM27 已有基础 | 本方案需要回答的问题 |
|---|---|---|
| 00:23–01:15 巡航 | 两种轨迹来源、地形分析 | 选取普通路段组成固定路线，能否连续完成，失败发生在哪一层？ |
| 01:15–01:52 高地与坡道 | STEP 已知地形封边，在线多层支撑面 | 去掉先验中的边缘，但保留物理落差，是否仍能提前检出？ |
| 01:52–02:25 漂移恢复 | ZLIO 换代、后端定位状态、Reset 代理、轨迹验收 | 全局定位失信而局部里程计仍新鲜时，谁负责停、谁允许续行？ |
| 03:41–片尾 无头性能 | 控制器诊断、仿真遥测 | 时间花在观测、复制地图、建场、规划、控制还是调度？ |

片方的 1.916 s 恢复、整圈 XY ATE 15.4–23.1 mm、20 Hz 规划与 100 Hz 控制只作参照。画面中 01:59.094 已显示 `TRACKING`，规划仍为 `HOLDING`；01:59.160 才出现 `hold_replan_committed`。**定位重新可信、允许执行新轨迹、车体实际移动是三个不同事件。** 视频播放时间也不能替代仿真时间。

### 必须覆盖的两条链路

入口以[启动矩阵](../architecture/launch_matrix.md)为准，TF 与 Reset 所有权遵循[后端契约](../architecture/localization_backend.md)。下表是本次工作树的默认装配，不是节点运行结果。

| 项目 | 默认实车配置 | `rmuc_2027` 配套仿真配置 |
|---|---|---|
| 定位 | ZLIO + 静态 `map → odom`，不要求后端状态 | ZLIO + 持续先验后端；出生位姿提示须另列，不能算盲定位 |
| MINCO | `internal`：控制器在 `odom` 提交后台求解 | `topic`：MincoPlanner 在 `map` 求解，结果转 `odom` 后由控制器复验 |
| 地图 | 局部 10 Hz、全局 5 Hz | 局部 20 Hz、全局 5 Hz |
| 规划与控制 | 10 Hz / 50 Hz，视野 6 m | 10 Hz / 50 Hz，视野 3 m |

以上都是配置值。对比 `internal/topic` 时在同一仿真场景中切换，固定几何、速度、视野和观测参数；不能直接把两列结果相减归因于规划器。新增能力先在仿真显式开启；不增加第二个 TF 发布者、Reset 发起者或并行速度出口。

## 2. P0：先得到可复现的基线

### P0.1 安装与接口一致性

本次两份入口脚本 dry-run 均成功，但导入安装目录的两个主 launch 都报 `PackageNotFoundError: srm27_passage`。两者在模块加载时就查询该包，不会因当前场地没有通道而跳过。工作树已有源码；当时安装的 Python 接口只暴露两个 MINCO 消息，缺少四个 `Passage*` 消息。这是**本机安装状态**，不是已证明的源码编译错误。

1. 只读核对[接口定义](../../src/interfaces/srm27_minco_interfaces/CMakeLists.txt)、已安装消息和 launch 导入结果。若仍缺少现有依赖，记录为环境阻塞，先做离线检查；不在本方案内改动或重装通道包，不伪造包路径、不注释导入。
2. 后续若需构建本方案范围内的包，遵守 [AGENTS.md](../../AGENTS.md)：先检查残留进程和内存；仅用 `JOBS=2 PKG_WORKERS=1 ./scripts/build/build_safe.sh --packages-select <包名>` 逐包构建，重包单独处理；不做全栈构建。可用内存低于 1 GiB 立即停。
3. 新终端只加载目标工作空间。下面的只读检查在接口模块存在时收集消息与两份 launch 的结果，不启动节点；全部通过后，才进入仿真，另存节点实际参数。导入通过仍不代表节点能激活。

```bash
# 仓库根目录；检查当前 install，不从 src 替代缺失的包。
source install/setup.bash
python3 -B tests/smoke/check_nav_baseline.py  # 非零即停，不进入 ROS/Gazebo
```

**通过条件：** 当前六个消息全部可导入、来源前缀符合预期、两个已安装 launch 均可加载；分别保存 dry-run、导入结果和仿真运行参数，三者不互相替代。

### P0.2 消除 `recovery` 重复键，锁定最终值

[real 配置](../../src/localization/backend/srm27_zlocalization_backend/config/srm27_localization_real.yaml) 在修复前第 28、101 行重复声明顶层 `recovery`。[加载器](../../src/localization/backend/srm27_zlocalization_backend/launch/backend.launch.py) 先解析单文件再合并父级；第二段只保留 `source`，第一段其余值丢失。[sim](../../src/localization/backend/srm27_zlocalization_backend/config/srm27_localization_sim.yaml) 又继承 real。修复前后均用 `load_params()` 在源码和安装目录检查：

| 项目 | real 第一段意图 | 修复前 real / sim 加载值 | 修复后实测 |
|---|---:|---:|---:|
| `suspect_search_radius` | 5 m | 30 m | 5 m |
| `lost_search_radius` | 12 m | 35 m | 12 m |
| `automatic_when_lost` | `false` | `true` | `false` |

- 将 `source.max_rotation_deg: 20.0` 放回唯一的 `recovery` 下，保留原修正预算和累计锚点。默认 sim 先与 real 一致；自动恢复单列仿真测试配置，显式开启，禁止写回公共父配置。**等待人工确认与自动恢复是两项不同的验收。**
- 在单文件解析时拒绝重复键，报文件名、键路径及两处行号；父子文件之间的显式覆盖仍合法。保留继承循环检查。配置无效时阻止启动，不静默回退到宽松值。
- 扩充[现有配置测试](../../src/localization/backend/srm27_localization_adapter/test/test_zlocalization_backend_adapter.py)：断言三项具体值、`source` 仍存在、父子覆盖和重复键负例。仅断言 real 与 sim 一样会漏掉本次问题。用安装目录重复检查，避免只测工作树。

### P0.3 冻结基线与数据口径

复用 [stress_grid_navigation.py](../../tests/simulation/stress_grid_navigation.py) 的 `telemetry.jsonl.gz` 和 `result.json`。该脚本依赖上述已安装接口，P0.1 未通过时不运行。建议每次另存 `manifest.json`，记录提交、安装前缀、地图/车模哈希、参数快照、定位模式、是否给初值、轨迹来源、速度与自转、场景、种子、时钟及渲染设置。真值只给评测器，使用真值里程计的调试组不计入定位成绩。

保留原 `--check-zlio` 稳态验收：有后端状态时最终 `NORMAL` 且无 `LOST`，前端单 epoch、无 fault、有雷达更新、最大帧间隔小于 0.5 s、XY 误差 P95 不超过 0.15 m，并检查真值订阅者。后端必选组额外要求实际收到状态，不能因没有样本而通过。**故意失锁的试验另设判分器，不能放宽稳态门槛。**

## 3. P1-A：定位失信、停车与续行

### 状态与职责

不照搬片中状态名。后端已有 `INITIALIZING / NORMAL / OBS_DEGRADED / SUSPECT / LOST`；[状态机](../../src/localization/backend/srm27_zlocalization_backend/src/localization_state.cpp) 将前述 `NORMAL` 和 `OBS_DEGRADED` 视为可信。执行许可仅针对普通导航平移，在独立仿真配置中启用，不改变其他执行模式。

| 条件 | 拟议动作 | 放行要求 |
|---|---|---|
| 未配置后端 | 保留原里程计、TF、超时检查，不等待不存在的消息 | 不得把“已要求后端但断流”解释为本模式 |
| 后端启动中、状态过期、消息无法解析 | 禁止新运动，记录原因 | 收到当前会话的可信状态和有效 TF、里程计 |
| 运行中 `OBS_DEGRADED` | 仅在现有可信标志和全部数据时效仍有效时延续；单列统计 | 一旦已停车，不以此状态单独恢复 |
| `SUSPECT`、`LOST`、Reset 或坐标会话中断 | 第一版保守停车，撤销执行许可，清除旧任务和缓存；短暂可疑单独统计误停 | 保持期间禁止普通脱困或清图重试绕开停车；人工策略按策略等待 |
| 定位重新稳定 | 保持输出受限，允许为仍有效的目标重新规划 | 已实测停稳、连续可信、新坐标下新路径和轨迹通过本地复验、其他许可仍有效 |
| 目标取消、替换或恢复超时 | 丢弃原目标的待返回结果，返回明确取消或失败 | 不自动恢复已取消任务 |

**必须处理的实现细节：**

1. [后端状态发布](../../src/localization/backend/srm27_zlocalization_backend/apps/publisher_state.cpp) 的 `publishState()` 可能发 `stamp_ns=0, tf_published=false`；`publishProjection()` 才携带对应 TF 时间。失信事件立即生效；零时间状态不能刷新可信 TF 年龄，也不能单独放行。按接收单调时间监测断流，用同一 ROS 时钟核对样本和 TF。晚到旧会话、历史缓存、时钟回拨和发布者重启都要测试。连续可信时长、停稳阈值和超时须用 P0 数据确定并在试验前冻结。
2. `goal_epoch` 是目标会话，不是定位代次。拟引入独立 `execution_epoch`，在一次失信边沿或坐标会话失效时撤销旧代，重复状态不反复换代。后端 `epoch/generation/pose_revision` 保留作证据，不能把每次常规位姿更新都当作 Reset。会话重启不能复用旧许可。
3. `internal`：把执行代次随 [VersionSet](../../src/planner/backend/srm27_minco_core/include/srm27_minco_core/types.hpp) 和 [PlanningRequest](../../src/planner/backend/srm27_minco_pipeline/include/srm27_minco_pipeline/planning_worker.hpp) 传至工作线程，提交和取回时都检查，覆盖成功、失败和已到达分支。`topic`：请求与结果必须回显同一代次；若扩展 [MincoPathRequest](../../src/interfaces/srm27_minco_interfaces/msg/MincoPathRequest.msg) 与 [MincoTrajectory](../../src/interfaces/srm27_minco_interfaces/msg/MincoTrajectory.msg)，发布订阅双方同步升级，禁止混装。重新定位后重新取全局路径，不能只把旧多项式改时间戳。
4. 在[控制器](../../src/controller/srm27_minco_controller/src/minco_mpc_controller.cpp)停止提交旧轨迹，核对[两层脱困](../recovery.md)、平滑器缓存和[最终 mux](../../src/controller/srm27_chassis_control/src/cmd_mux_node.cpp)的实际输出。普通导航仅在定位和已有决策许可均有效时放行，不向 `decision/motion_permit` 增加第二个发布者。禁行期间清空普通导航的待执行命令，重新放行须等新输入。只读观测共享速度出口，不改全局仲裁和自转逻辑。

### 判分与失败注入

- 记录 `异常注入 → 首次失信 → 停车请求 → 最终输出归零 → 实测停稳`，独立记录 `首次可信 → 持续可信 → 新轨迹提交 → 实测续行`。允许定位先恢复而车还没停稳；续行必须同时满足停稳和恢复条件。无续行的用例不能把耗时记为零。
- 覆盖短暂可疑、持续失锁、旧异步结果延迟返回、重复/乱序事件、后端断流、恢复中换目标、相似开阔区域误匹配。分别测试前端里程计异常与全局修正异常，不能为了复现片方 `1.09 m / 55.4°` 而放宽现有修正预算。
- **硬性失败：** 错位接受、禁行后仍接受旧代运动请求、旧轨迹复活、取消后续行、普通脱困绕过禁行。人工模式应停住并等待；自动组另报正确恢复率、误定位率、Reset 次数、恢复时间和超时数。正确位置按固定场地真值和目标区域判断，不能对复位前后分别拟合坐标系。

## 4. P1-B：5 cm 断边盲测与地图新鲜度

[STEP 投影](../../scripts/mapping/step_field_navigation.py) 在 `rmuc_2027` 的 0.05 m 网格上按 0.033 m 邻格高差封边，能解释已知图上为何能避免直跨。在线链则经过[多层支撑面](../../src/planner/frontend/terrain_analysis/include/terrain_analysis/ground_layers.hpp)、[地形点云](../../src/planner/frontend/terrain_analysis/src/terrainAnalysis.cpp)和[体素层](../../src/planner/frontend/srm27_costmap_plugins/src/layers/intensity_voxel_layer.cpp)。普通路径中 `considerDrop: false`、`noDataObstacle: false`，相对高度 0.05 m 的普通回波还可能低于 0.10 m 的标记门槛。不能用离线封边证明在线检出，也不应直接全局下调阈值。

| 组别 | 固定与改变项 | 证明什么 |
|---|---|---|
| T0 完整先验 | 物理几何与规划先验一致 | 已知图封边与坡道绕行 |
| T1 去先验 | 保留物理落差，只将规划先验局部边界改为可通行；排查其他静态图层和缓存泄漏 | 是否由在线观测独立检出；不能简单改为 unknown 让规划器绕开 |
| T2 移位 | 先验不动，物理断边移到原自由区；固定定位条件并记录偏差 | 新边缘能否被识别；不要求自动擦除旧先验 |
| T3 负例 | 连续坡、平地接缝、遮挡无回波，改变接近方向 | 是否把可通行面或未知区域误判为确定断边 |

先在离线回放中保存支撑面、相邻高差、有效回波、`terrain_map`、致命格来源和轨迹。若 T1/T2 不通过，再做独立的断边证据输出：区分可靠上下支撑、连续坡和单纯未观测；先只记录分类，不直接改代价图。定位和地图坐标对齐后再验证接入。补齐 `OCP` 与 `fast_simplification` 后重跑 [STEP 回归](../../tests/simulation/test_step_field_navigation.py)；跳过不能算通过。

**新鲜度与距离一起验收。** [地图适配层](../../src/planner/map/srm27_map_adapter/src/costmap_adapter.cpp)复制并哈希栅格；`refreshMap(now_stamp)` 成功会更新 `map_stamp_`，所以 `map_age≈0` 不代表最新点云刚采到。在普通导航链上分别记录采集、地形输出、图层消费、快照、控制输出和运动响应。无新观测时不能靠重复读取地图刷新源时间。加一组只延迟点云但维持地图更新的回放，验证诊断能区分两者。

判据用车体前缘沿行进方向到断边的剩余距离，不能拿车心距离直接比较。若以采集时刻为起点，要求首次可靠观测距离大于 `v × 采集至制动延迟上界 + v²/(2 × 可保证减速度) + 误差余量`；若以图层首次标记为起点，只计算剩余延迟，防止重复计入。参数未标定时只报告距离分布，不签通过。T1/T2 各报漏检、跨边、可停车余量，T3 报误封与绕行；任何跨边均失败，原图成功不能抵消盲测失败。

## 5. P2：依据瓶颈决定是否提频

沿用[控制器诊断](../../src/controller/srm27_minco_controller/src/diagnostics.cpp)，不把 QP 时间当整个控制回调。特别注意：现有完整轨迹复验按 `max(0.2, 1/replan_frequency)` 秒节流，单纯提高控制频率不会让完整复验同比加快。

| 层次 | 首批采集项 | 决策依据 |
|---|---|---|
| 输入与地图 | 点云年龄、`costmap_snapshot_ms`、`esdf_build_ms`、`esdf_reused` | 区分观测滞后、锁与复制、距离场重建 |
| 求解与提交 | `planning_time_ms`、请求至提交、任务排队、拒收原因 | `topic` 额外记录 planner_server；不能漏掉跨进程延迟 |
| 控制与执行 | `mpc_solve_time_pass1_ms`、`total_control_time_ms`、`missed_deadline_count`、实测停稳时间 | 先验证 50 Hz 的 20 ms 周期，再单独试验 100 Hz 的 10 ms 周期 |
| 系统 | CPU 单核等效、RSS、线程数、丢帧、仿真实时因子 | 相同硬件和进程边界；组合节点、渲染、提频每次只改一项 |

每个可重复场景先跑 1 次冒烟，再固定至少 5 个种子做配对回归，单实例串行。报告逐次结果、失败分母及配对差值；回调按足够多的周期样本报告 P50/P95/P99、最大值和违约率，不能用 5 次任务估算可靠的任务级 P99。定位误差按共同时间和固定场地坐标系计算 `XY RMSE = sqrt(mean(dx² + dy²))`，另报 1 s 相对误差、覆盖率和末点误差。不能用到点容差或 P95 代替 RMSE。

## 6. 拆分提交与回退

| 顺序 | 建议独立交付 | 准入与回退 |
|---|---|---|
| 1 | P0 安装检查、重复键检查、配置修复与回归 | 两个入口可导入、接口齐全、合并值符合评审。失败阻止后续试验，不恢复有歧义的配置 |
| 2 | P0 遥测清单、稳态基线与独立异常判分器 | 同一场景可复现；缺真值或关键事件判数据无效，不算成功 |
| 3 | P1-A 执行许可和代次贯通 | 两条求解路径均通过取消、断流和旧结果拒收测试。异常时保持停车，禁止运行中切到无后端绕开失信 |
| 4 | P1-B 先交盲测，再按结果提交边缘识别改动 | 先验、盲测、负例分别判分；失败退回只记录，不宣称具备在线能力 |
| 5 | P2 单项性能优化和频率试验 | 回归不通过恢复原频率；不为跑分关闭复验或减少保护余量 |

每批结果另存 `docs/records/`，记录版本、参数、运行目录、失败样本、结论和回退验证。所有阶段都不以本方案代替[实车分段验收](../operations/实车分段验收-ZLIO与backend.md)。制动能力、车体包络与执行延迟尚未实测确认前，不把仿真结果外推到实车。
