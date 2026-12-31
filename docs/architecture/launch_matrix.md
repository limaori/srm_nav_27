# SRM27 启动入口矩阵（唯一入口表）

> 状态：当前有效
> 适用范围：本工作区 `src/bringup/srm27_nav_bringup`
> 最后核对：2027-01-01
>
> 本文件是 launch 入口的**唯一权威表**。新增/修改入口时先改这里，再改代码；
> 其他文档里的入口说明若与本表冲突，以本表为准。
>
> 定位后端的接口与所有权契约见
> [localization_backend.md](localization_backend.md)；它不改变本表的四个正式入口。

## 1. 四个正式入口

| # | 用途 | 推荐命令 | 入口 launch | 默认控制器 | 默认定位/前端 | 默认参数 | 速度出口 |
|---|---|---|---|---|---|---|---|
| 1 | 实车导航 | `./scripts/bringup/start_real_nav.sh` | `nav_srm_real_launch.py` | MINCO (`srm27_minco_controller::MincoMpcController`) | 默认 ZLIO + Z-Localization；`--lio` 纯里程计；`--lio-frontend point_lio --reloc` 使用 small_gicp | `config/real/current/nav2_params_srm_minco_fakeyaw.yaml` | `cmd_vel_nav_fake → fake_vel_transform → cmd_vel_nav_body → srm_cmd_mux → cmd_vel_chassis → srm27_nav_protocol` |
| 2 | 仿真导航 | `./scripts/bringup/start_sim_nav.sh` | `nav_srm_simulation_launch.py` | MINCO | 默认 ZLIO + Z-Localization；`--ground-truth` 跑真值对照；`--lio` 跑纯里程计；`--gicp --prior-pcd <pcd>` 跑旧先验点云链 | `config/simulation/current/nav2_params_srm_fakeyaw.yaml` | `cmd_vel_nav_fake → fake_vel_transform → cmd_vel_nav_body → srm_cmd_mux → cmd_vel_sim → 适配器 → Gazebo` |
| 3 | 实车建图 | `./scripts/bringup/start_real_slam.sh` | `real_mapping_launch.py` | 不涉及（建图链路） | `zlio`（`--lio-frontend point_lio` 回退） | `config/real/current/mapping_params.yaml` + `zlio_mid360.yaml` | 不涉及导航；底盘串口由 `srm27_nav_protocol` 单独启动 |
| 4 | 仿真建图 | `./scripts/bringup/start_sim_slam.sh` | `sim_slam_launch.py` | 不涉及（建图链路） | Point-LIO | `config/simulation/current/nav2_params_srm.yaml` + Point-LIO `mid360.yaml` | 不涉及导航；Gazebo 由脚本单独拉起 |

### 导航动态避障

仿真和实车的 MINCO 导航入口默认由 MINCO 规划绕行。调试台、启动脚本和直接 launch 使用相同配置，手动发点、测试树和比赛决策均适用。关闭 MinimumSnap 时，MINCO 检查 FollowPath 收到的原路径。

仿真脚本 `--dynamic-obstacles` 在配套的 RMUL 或 RMUC 2027 地图和世界加载五车，默认沿用 `classic`。指定 `--obstacle-profile patrol|wander|stop_go|classic` 或 `--obstacle-seed 2700` 也会开启五车。两档巡航仍为 1 和 3 m/s。直接调用 `srm_sim.launch.py` 时配合 `dynamic_obstacles:=true` 和 `obstacle_profile:=wander` 使用，首车种子读取环境变量 `SRM27_OBSTACLE_SEED`。不开车流时导航仍可避障。详见[调试台配置与回放](../../nav_debug/README.md#选择障碍车布局和运动方式)。

点云节点发布 `dynamic_velocity_field` 并在 `cmd_vel_before_avoidance → cloud_avoidance → cmd_vel_nav_fake` 上执行制动与紧急保护。可在 `planner_server` 查看 `GridBased.minco.adaptive_avoidance`，在 `cloud_avoidance` 查看 `minco_avoidance`，正常导航两项均为 `true`。建图不使用该链路。测试结果及局限见[动态避障优化方案](../design/避障优化方案.md)。

### 机器人模型和定位

四个入口和调试台共用 `--robot-model legacy|cos`，直接 launch 用 `robot_model:=legacy` 或 `robot_model:=cos`。
未选择时默认老哨兵。手动分开启动 Gazebo、实车 TF、导航时各进程要传同一个值。切换模型前先停止当前实例。
仿真默认开 Gazebo GUI，`--no-gui` 可关闭窗口；实车不启动 Gazebo。

| 车模 | 几何配置（`srm27_robot_description/config/`） | yaw 原点离地 | 雷达壳体离地 | 仿真 / 实车 roll | 仿真线数 |
|---|---|---:|---:|---|---:|
| 老哨兵 `legacy` | `srm27_sentry_geometry.yaml` | 0.26805 m | 0.346388 m | +30° / −30° | 32 |
| COS `cos` | `srm27_sentry_cos_geometry.yaml` | 0.07335 m | 0.208768 m | 0° / 0°（CAD） | 48 |

- 老哨兵沿用 `80f20a3` 的简化几何。COS 实车尚未标定，禁用老哨兵专属的 ZLIO 位姿补偿；可用 `--lidar-xyz` / `--lidar-rpy` 覆盖安装参数。实车后端按 `gimbal_yaw ← livox_imu` 求外参，仿真用 `gimbal_yaw ← front_mid360`。
- 导航默认启用前后端，**不默认启用先验、回环或 UWB**。无先验和 UWB 时，首次锚定计入场景出生点（实车可给 `--map-to-odom X Y YAW`），不等于全局重定位。显式 `--lio` 不启动后端。
- 当前 UC/UL 2027 仿真包按 COS 高度 0.208768 m 生成；老哨兵仿真需独立建包，不能直接复用。老哨兵实车的既有 219/227 包保留 0.2966 m 建包标定。默认 profile 会检查描述子高度；显式 `--zloc-config` 由使用者保证配套。
- 老哨兵高于现有低通道，仿真导航在临时栅格副本中封闭这些门洞，不覆盖原地图；COS 保留原场地通道配置。

### 入口细节与默认值

**1）实车导航**

- `start_real_nav.sh` 的 `CONTROLLER` 默认 `minco`；`--controller omni` 仍保留为**正式回退链**，
  参数文件 `config/real/current/nav2_params_srm.yaml`，但它与当前 fakeyaw/mux 链不是同一条，
  现场切换前先看脚本 `--help` 里的提示。
- `LIO_FRONTEND` 默认 `zlio`。未给 `--slam/--reloc/--lio/--static` 时，脚本按前端选择默认：
  `zlio → --lio --zloc-backend`，`point_lio → --reloc`（需要先验 PCD）。
- 地图未给 `-m` 时，从包内 `map/real|simulation/` 与工作区 `maps/` 里选**最近修改**的一份，
  并在终端打印实际选择；实车请优先显式 `-m <site>`。
- `--reloc` 需要 `maps/pcd/<site>_mapframe.pcd`；`point_lio` + `--reloc` 是实车 GICP 组合。
- 速度链由 `fake_vel_transform` 把 `gimbal_yaw_fake` 下的平移一次性转到 `base_link`；
  `srm_cmd_mux` 只透传平移并叠加决策层 `rotation_cmd` 的 `wz`。`yaw_mode` 默认 `xy_only`。
- 规划插件（2026-11-24 起）：平滑器默认就是
  `srm27_nav_smoother::MinimumSnapSmoother`（参数在 `config/real/current/` 里）；
  全局规划器（2026-11-26 起）**默认就是** `srm27_nav_planner::YAstarGlobalPlanner`
  （实车参数文件本身也已切到 YAstar），退回 ThetaStar 用 `--no-yastar-planner`；
  `--yastar-planner` / `--tdt-planner` 保留为显式声明与过渡别名。它只挂在
  MINCO/MPC 云台系链路上 —— 走 `--controller omni` 时默认值会自动退回 ThetaStar。

**2）仿真导航**

- 脚本默认场地 `rmuc_2027`，按 `simulation/sim.yaml` 加载世界和通行图；参数文件固定 `nav2_params_srm_fakeyaw.yaml`（MINCO + fakeyaw）。
- 默认由 ZLIO、IMU 饱和保护与 `zlio_bridge` 提供里程计，后端独占 `map→odom`。
  独立真值话题 `chassis_odometry_gt` 使用 `gazebo_world`。真值对照传 `--ground-truth`（别名 `--truth-odom`、`--no-lio`），
  直接 launch 用 `truth_odom:=True`。
- `simulation/sim.yaml` 的 `zloc_bundle` 选择先验地图包。两张官方图的重建命令见
  [先验地图包](../../maps/pcd/map_bundles/README.md)。
- 控制器输出平移。有通道配置的场地由 `passage_rotation` 仲裁通道对正与 `rotation_cmd`，再由 `srm_cmd_mux` 合成底盘角速度。
  默认云台门控在 LIO 稳定且后端提供 `map→odom` 后释放，`--no-gimbal-spin` 锁定云台。
- COS 车模 YAML 的 `control` 提供执行延迟、制动减速度、反应余量和 yaw 响应。
  `fake_vel_transform` 用同一个执行延迟外推云台方向，Gazebo 在物理步应用到期指令，
  Nav2 制动模型使用执行延迟加反应余量。
- 默认命名空间 `red_standard_robot1`；Gazebo 与导航分两个标签页启动。
- 规划插件：全局规划器**默认** `srm27_nav_planner::YAstarGlobalPlanner`
  （`--no-yastar-planner` 回 ThetaStar）；平滑器默认 `SimpleSmoother`，
  `--minisnap-smoother` 换成 `srm27_nav_smoother::MinimumSnapSmoother`。
  平滑器打开时 launch 会把两份行为树
  自动切到带 `SmoothPath` 的 `nav2_bt/navigate_to_pose_w_smoothing.xml` /
  `navigate_through_poses_w_smoothing.xml`，不需要另传 `--behavior`。

**3）实车建图**

- 一条 launch 起：雷达驱动（可关）、车体 TF、Point-LIO/ZLIO、`loam_interface`/`zlio_bridge`、
  `sensor_scan_generation`、`pointcloud_to_laserscan`、`slam_toolbox`、RViz。
- `--save <name>` 调 `slam_toolbox` 的 `save_map` + `serialize_map`，输出
  `maps/<name>/<name>.{yaml,pgm,posegraph,data}`。
- 累积点云落在外部数据目录：`~/srm_nav_27_data/generated_pcd/point_lio/scans.pcd`
  （`SRM27_PCD_DIR` 可覆盖），不再写源码包里的 `point_lio/PCD/`。
- `--record-bag` 录到 `~/srm_nav_27_data/bags/`，用于离线重建 PCD。

**4）仿真建图**

- `sim_slam_launch.py` 把 `nav_srm_simulation_launch.py` 固定为 `slam:=True`，
  另起 Gazebo、Point-LIO、slam_toolbox、`map_saver_server`。
- 退出时 Point-LIO 写 `~/srm_nav_27_data/generated_pcd/point_lio/scans.pcd`；
  `--collect` 收到 `maps/pcd/<name>.pcd`。
- 2D 栅格图用 `map_saver` 服务另存；脚本会打印现成命令。

## 1.1 `map -> odom` 的五个候选所有者（互斥）

| 模式 | 命令开关 | `map -> odom` 发布者 | 状态 |
|---|---|---|---|
| LIO + 静态 TF | 显式 `--lio` | `tf2_ros static_transform_publisher` | current |
| GICP 重定位 | `--reloc` / `--gicp` | `small_gicp_relocalization` | current |
| SLAM | `--slam` | `slam_toolbox` | current |
| 静态地图 | `--static` | `tf2_ros static_transform_publisher`（无里程计） | current |
| 定位后端 | `--zloc-backend --zloc-prior --zloc-map <绝对目录>`（回环/UWB 另加 `--zloc-loop` / `--zloc-uwb`） | `srm27_zlocalization_backend_node` | **ZLIO 导航默认开启，先验可选** |

约束（三层检查，任何一层不满足都在启动前失败，不会出现两个发布者抢 TF）：

1. `start_*_nav.sh`：开关互斥；backend 需要 ZLIO；只有启用先验时才需要配套地图包。
2. `nav2_stack_launch.py`：backend 与 `slam:=True` 互斥。
3. `localization_launch.py`：backend 与 `use_pcd_localization` 互斥，且静态 `map->odom`
   的 `IfCondition` 会同时排除 `use_pcd_localization` 与 `use_zlocalization_backend`。

backend 模式还改两处前端行为（详见 [localization_backend.md](localization_backend.md) §4）：

- `zlio.coordinated_reset` 从 `false` 翻成 `true`（等后端协调换代，而不是自己换代）；
- `zlio_bridge.backend_enabled=true`：同一节点额外发布 `frontend/frame|odometry|session`
  并代理 reset 事务（`T_off` 只有一个所有者，因此必须在同一节点内）。

## 2. launch 文件分类（16 个 canonical + 16 个前缀别名）

路径均相对 `src/bringup/srm27_nav_bringup/launch/`。

ROS 2 的 `ros2 launch <pkg> <file>` 会在 `share/launch` 下按 **basename 递归搜索**；
同一 basename 出现两次会直接报 `file ... was found more than once`。因此：

- **根目录 `<name>_launch.py` 是 canonical**，旧命令原样可用；
- 分组目录放**唯一前缀名**的别名（`real_*.py` / `sim_*.py` / `common_*.py` / `compat_*.py`），
  内部 `importlib` 加载根目录 canonical，逻辑只有一份。

| 根目录 canonical（旧命令） | 分组别名（新命令） | 状态 | 角色 | 说明 |
|---|---|---|---|---|
| `nav_srm_real_launch.py` | `real/real_nav_srm_real_launch.py` | **current** | 正式入口 1 | 实车导航唯一链路：fakeyaw + mux + MINCO |
| `nav_srm_simulation_launch.py` | `simulation/sim_nav_srm_simulation_launch.py` | **current** | 正式入口 2 | 仿真导航唯一链路 |
| `real_mapping_launch.py` | `real/real_mapping_entry_launch.py` | **current** | 正式入口 3 | 实车 MID360 建图 |
| `sim_slam_launch.py` | `simulation/sim_slam_entry_launch.py` | **current** | 正式入口 4 | 仿真 SLAM 建图（薄包装） |
| `nav2_stack_launch.py` | `common/common_nav2_stack_launch.py` | **current** | 内部 | Nav2 主栈，按 `slam` 二选一 |
| `navigation_launch.py` | `common/common_navigation_launch.py` | **current** | 内部 | 控制器/规划器/行为服务器，速度出口 |
| `localization_launch.py` | `common/common_localization_launch.py` | **current** | 内部 | Point-LIO / ZLIO + GICP + 静态 TF |
| `nav2_slam_launch.py` | `common/common_nav2_slam_launch.py` | **current** | 内部 | `slam:=True` 分支（SLAM + map_saver） |
| `rviz_launch.py` | `common/common_rviz_launch.py` | **current** | 内部 | RViz |
| `joy_teleop_launch.py` | `common/common_joy_teleop_launch.py` | **current** | 内部 | 手柄遥控 |
| `real_robot_state_publisher_launch.py` | `real/real_tf_entry_launch.py` | **current** | 工具 | 只发实车 TF，便于分步调试 |
| `srm_simulation_record_launch.py` | `simulation/sim_record_entry_launch.py` | **current** | 诊断 | 仿真回归录包 + metadata |
| `nav_multi_simulation_launch.py` | `simulation/sim_multi_robot_launch.py` | **experimental** | 多机 | 多机器人仿真，不在四个正式入口内 |
| `nav_real_launch.py` | `compat/compat_nav_real_launch.py` | **compat** | 旧实车入口 | 旧上游链路；参数默认 `config/real/legacy/nav2_params_upstream.yaml`，不要用于当前实车 |
| `nav_simulation_launch.py` | `compat/compat_nav_simulation_launch.py` | **deprecated** | 弃用壳 | 只转发到 `nav_srm_simulation_launch.py`，保留旧命令 |
| `standalone_robot_state_publisher_launch.py` | `compat/compat_standalone_tf_launch.py` | **compat** | 独立 TF 调试 | 与建图/导航共用同一份 URDF；不属于正式入口 |

状态含义：

- **current**：当前维护、可作为正式入口或正式内部依赖。
- **compat**：仍能跑，但只用于旧命令/旧链路兼容；新工作不要依赖。
- **deprecated**：明确弃用，只保留转发；下一轮清理可归档。
- **experimental**：实验入口，未纳入验收。

## 3. 入口依赖关系

```text
start_real_nav.sh
└── nav_srm_real_launch.py
    ├── real_robot_state_publisher_launch.py   (可选，脚本分步启动时)
    ├── nav2_stack_launch.py
    │   ├── localization_launch.py  (slam:=False)
    │   │   └── srm27_zlocalization_backend/backend.launch.py  (ZLIO 导航默认开启)
    │   └── nav2_slam_launch.py     (slam:=True)
    │       └── navigation_launch.py
    └── rviz_launch.py

start_sim_nav.sh
├── srm27_gazebo_simulator/srm_sim.launch.py   (标签页 1)
└── nav_srm_simulation_launch.py               (标签页 2)
    ├── nav2_stack_launch.py
    └── rviz_launch.py

start_real_slam.sh
└── real_mapping_launch.py
    ├── srm27_robot_description + gimbal_joint_state_relay
    ├── livox_ros_driver2 / point_lio / zlio_bridge
    ├── loam_interface + sensor_scan_generation
    ├── pointcloud_to_laserscan
    └── slam_toolbox + rviz

start_sim_slam.sh
├── srm27_gazebo_simulator/srm_sim.launch.py
└── sim_slam_launch.py
    └── nav_srm_simulation_launch.py (slam:=True)
        └── nav2_slam_launch.py (Point-LIO + slam_toolbox)
```

## 4. fake_vel_transform 的当前职责（重要）

`fake_vel_transform` **不是可删除的旧链路残留**。当前 MINCO/fakeyaw 实车与仿真链路都依赖它：

- 导航参考系是 `gimbal_yaw_fake`（与 `odom` 平行、朝向稳定），
  而底盘执行系是 `base_link`/云台系；
- `fake_vel_transform` 订阅 `cmd_vel_nav_fake`，按云台/底盘夹角把平移旋到
  `cmd_vel_nav_body`，并保持 `wz` 语义；
- 两个正式导航入口都要求 `use_fakeyaw_transform=True`、`command_frame=gimbal_yaw_fake`，
  launch 启动时会核对参数文件里的 `FollowPath.command_frame`，不一致直接报错。

只有旧步兵 `gimbal_yaw_fake`/`MecanumDrive2` 那套仿真执行器已删除；
**组件本身仍在当前链路中**，归档/删除必须另开改造，不能按“旧链路”处理。

## 5. 参数文件分类

路径相对 `src/bringup/srm27_nav_bringup/config/`。分组目录是 canonical，
原路径是兼容符号链接。

| 文件 | 状态 | 用途 |
|---|---|---|
| `real/current/nav2_params_srm_minco_fakeyaw.yaml` | **current** | 正式入口 1 默认（MINCO + fakeyaw） |
| `real/current/nav2_params_srm_minco.yaml` | **current** | MINCO 无 fakeyaw 的 A/B 对照 |
| `real/current/nav2_params_srm.yaml` | **current** | Omni 回退链（`--controller omni`） |
| `real/current/mapping_params.yaml` | **current** | 实车建图/slam_toolbox |
| `real/current/speed_limits.yaml` | **current** | 实车速度限幅唯一来源 |
| `real/current/zlio_mid360.yaml` | **current** | 实车 ZLIO 前端 |
| `real/legacy/nav2_params_upstream.yaml` | **legacy** | 上游基线，仅旧 `nav_real_launch.py` |
| `simulation/current/nav2_params_srm_fakeyaw.yaml` | **current** | 正式入口 2 默认（MINCO + fakeyaw） |
| `simulation/current/nav2_params_srm.yaml` | **current** | 仿真基线 / 内部 launch 默认 |
| `simulation/current/nav2_params_srm_minco.yaml` | **current** | MINCO A/B 对照 |
| `simulation/current/speed_limits.yaml` | **current** | 仿真速度限幅唯一来源 |
| `simulation/current/zlio_mid360.yaml` | **current** | 仿真 ZLIO 前端 |
| `simulation/legacy/nav2_params.yaml` | **legacy** | 上游基线，仅内部 launch 兜底默认 |

参数文件里若出现“旧链路/历史实验”注释，先对照本表；不要仅凭文件名判断 current。

## 6. 兼容策略与后续

- launch：根目录 `<name>_launch.py` 是 canonical；分组目录是唯一前缀名的别名。
  旧命令 `ros2 launch ... <name>` 保持可用，新命令可用 `real_nav_srm_real_launch.py` 等前缀名。
- config：根目录文件是指向 `current/` / `legacy/` 的兼容符号链接；参数内容只有一份。
- 新增代码请引用 `config/real/current/...` 这类分组路径；launch 新命令用前缀别名
  （`real_*` / `sim_*` / `common_*` / `compat_*`），逻辑仍以根目录 canonical 为准。
- 下一轮若确认现场脚本与文档全部切换，可把 canonical 改名为前缀名并删除旧根文件，
  同时更新 `test_cli_parity.py`、`test_fakeyaw_*_wiring.py`、`test_lio_frontend_wiring.py`
  里的路径常量。
- 删除任何 launch 前先跑：

```bash
ros2 launch srm27_nav_bringup <name> --show-args
colcon test --packages-select srm27_nav_bringup
```
