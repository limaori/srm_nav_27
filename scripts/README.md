# scripts

现场脚本按用途分组：

| 目录 | 内容 |
|---|---|
| `bringup/` | `start_real_nav.sh`、`start_sim_nav.sh`、`start_real_slam.sh`、`start_sim_slam.sh`、`start_waypoints.sh`、`kill_*.sh` |
| `mapping/` | 录包、离线重建 PCD、点云转地图系、查看 PCD |
| `modeling/` | 从 STEP 装配体提取哨兵外观网格 |
| `manual/` | 键盘遥控、自转控制、自转正弦、航点任务 |
| `test/` | 需要人工接串口/底盘的测试 |
| `lib/` | 公共 shell 函数（`srm_lib_path_guard.sh`） |

> 诊断探针（`check_*`、`capture_minco_run`、`analyze_minco_bag`、`pose_watch`、
> `stuck_*`、`inject_recovery_stuck`）已按维护要求删除；需要复现时从 Git 历史取。

## 路径

旧的 `script/` 兼容链接和 `scripts/<name>` 快捷链接已删除，脚本只保留一种路径：

```bash
./scripts/bringup/start_real_nav.sh
./scripts/bringup/start_real_slam.sh
./scripts/mapping/build_pcd_from_bag.sh
```

新脚本/新文档统一使用 `scripts/<group>/<name>`。

## 2027 地图仿真与 CAD 外观

`start_sim_nav.sh` 会随 `-m rmuc_2027` 或 `-m rmul_2027` 加载同目录的
`simulation/sim.yaml`。Gazebo 使用 STEP 生成的碰撞和可视网格，Nav2 加载配套的
`simulation/navigation.yaml`，出生点与真值里程计的 `map → odom` 对齐。默认 YAstar 入口
使用外部 MINCO 轨迹。编译后可在隔离的 ROS 环境
运行以下命令，并在另一个终端发送验收目标。

```bash
OPEN_MODE=direct PREKILL=0 ./scripts/bringup/start_sim_nav.sh -m rmuc_2027 --no-gui --no-rviz --no-behavior
# 另一个终端，使用同一工作区和 ROS_DOMAIN_ID
source install/setup.bash
python3 tests/simulation/check_grid_navigation.py maps/rmuc_2027/simulation --check-lidar
```

两条命令的 `rmuc_2027` 可同时换成 `rmul_2027`。测试从场景读取目标并检查实际
Action 结果、外部轨迹版本、MPC 预测、Gazebo 真值停稳和起点雷达回波。

场地的生成命令和依赖见 [2027 UC／UL STEP 场地仿真](../docs/records/2026-11-30-2027-official-step-fields.md)。

CAD 导出需要 Python 3.12、`cadquery-ocp-novtk==7.9.3.1.1`、
`fast-simplification==0.2.0`、NumPy 与 PyYAML。

```bash
python scripts/modeling/export_sentry_meshes.py '/path/to/完整版v1（cos哨.STEP'
```

`scripts/modeling/sentry_mesh_parts.yaml` 选择装配树的外壳、支架与滚动件。
默认导出到机器人描述包的 `meshes/sentry/cos/`，其中的 `manifest.json` 记录
STEP 哈希、网格面数、字节数与包围盒。
网格单位为米，直接使用对应的 link 局部坐标。底盘碰撞网格取 CAD 三维凸包，保留底部轮廓和离地间隙。
仿真默认使用 COS，旧几何可通过
`SRM27_SENTRY_GEOMETRY` 指向机器人描述包内的 `config/srm27_sentry_geometry.yaml`
切回，使用原尺寸和雷达外参与简模显示。直接展开实车 Xacro 时也默认用简模。

## 运行数据

脚本默认把运行数据放到 `~/srm_nav_27_data/`（可用 `SRM27_DATA_DIR` 覆盖）：

- `bags/`：建图录包
- `diagnostics/`：建图/运行日志
- `generated_pcd/point_lio/`：Point-LIO 累积点云
- `experiments/`、`plots/`、`archive/`：实验产物与历史数据

源码树内不再新增 `log_diag/`、`user_test_log/`、`point_lio/PCD/*.pcd`。
