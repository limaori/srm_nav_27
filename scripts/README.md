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

`start_sim_nav.sh` 默认启动 `rmuc_2027`。指定 `-m rmul_2027` 切换 UL，指定
`-m 219_1121` 自动加载实验室地图和配套仿真。2024／2025 兼容地图仍可按名字显式选择。
直接运行 `ros2 launch` 时也按同样规则读取场景。默认场地配置位于
`srm27_gazebo_simulator/config/srm_sim.yaml`。

```bash
./scripts/bringup/start_sim_nav.sh --gui --rviz --lio --no-behavior
./scripts/bringup/start_sim_nav.sh -m rmul_2027 --gui --rviz --lio --no-behavior
./scripts/bringup/start_sim_nav.sh -m 219_1121 --gui --rviz --lio --no-behavior
```

带 `simulation/sim.yaml` 的地图按目录自动配对，场景声明世界 SDF、通行图、出生点和
`map → odom`。默认直接在 RViz 用 **Nav2 Goal** 发点。可从第二个已加载同一工作区和
`ROS_DOMAIN_ID` 的终端运行下列检查，它读取场景目标并检查导航结果、外部轨迹与停稳。

```bash
source install/setup.bash
python3 tests/simulation/check_grid_navigation.py maps/rmuc_2027/simulation --check-lidar
```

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
仿真使用 `config/srm27_sentry_cos_geometry.yaml` 的 COS 车模，原配置路径
`config/srm27_sentry_geometry.yaml` 指向同一份几何。
`SRM27_SENTRY_GEOMETRY` 可选择自定义几何；实车直接展开 Xacro 时使用实车标定。

## 运行数据

脚本默认把运行数据放到 `~/srm_nav_27_data/`（可用 `SRM27_DATA_DIR` 覆盖）：

- `bags/`：建图录包
- `diagnostics/`：建图/运行日志
- `generated_pcd/point_lio/`：Point-LIO 累积点云
- `experiments/`、`plots/`、`archive/`：实验产物与历史数据

源码树内不再新增 `log_diag/`、`user_test_log/`、`point_lio/PCD/*.pcd`。

## 洞哨 STEP 模型

`modeling/export_dongshao_meshes.py` 为双 yaw、双 pitch 洞哨提取独立刚体网格、安装位姿和 URDF。
可视化、关节运动检查与重新导出见 [洞哨 STEP 转 URDF 与模型预览](../docs/records/2026-12-17-dongshao-step-urdf.md)。

```bash
source install/setup.bash
ros2 launch srm27_robot_description dongshao_display.launch.py
```
