# 2027 UC / UL 官方 STEP 场地仿真

`start_sim_nav.sh` 默认加载 `rmuc_2027`，用 `-m rmul_2027` 切换 UL。启动脚本和
Gazebo、Nav2、SLAM、录包入口共用场景解析器。场地目录下的 `simulation/sim.yaml`
声明 Fortress 世界、通行地图和坐标原点。每个世界加载独立的碰撞 STL 与可视化 STL，
使用场地自身的地面支撑。重复的 UC 零件共享可视化网格，通过 SDF 位姿实例化。

## 坐标与通行性

| 场地 | STEP 毫米坐标转 map 米制坐标 | 碰撞三角面 | STL 体积 |
| --- | --- | ---: | ---: |
| UC | `(X, Y, Z) / 1000 + (13.999989, 6.377222, 1.850921)` | 176,186 | 16.09 MB |
| UL | `(-X, -Z, -Y) / 1000 + (6.3, 4.3, 0)` | 3,643 | 0.37 MB |

两组变换均保持右手系。UL 以官方几何的外包围挡对齐现有 PCD，内场西南角落在 `(0.3, 0.3)`。参考迁移工程的内场原点需要加上这段平移。两幅 PGM 和六份 PCD 仍可供原有定位入口使用。每个场地的 `scene_manifest.json` 记录源文件 SHA-256、网格面数、实例、包围盒与投影参数。

通行图以 0.05 m 网格对 CAD 取垂直截线，按坡度选择支撑面并核算上方净高。薄墙投影使用边在格子附近的实际高度，避免把远处坡顶的高度带到坡脚。栅格默认允许 25° 坡面和相邻格 33 mm 高差，落差边缘仍保持占用。

UC 的出生点 `(3.825, 8.025)` 位于我方基地六边形启动区内，`map → odom` 与出生位姿使用同一组 XY 和航向。堡垒西侧通行线可从 `(5.00, 7.90)` 到 `(6.60, 7.90)`，梯形高地斜坡可从 `(10.35, 11.85)` 到 `(8.05, 13.35)`。高地标称 23°，所选 CAD 坡面约 22.17°。

近场、远场与实车共用同一套支撑层估计。滚动体素保留真实回波及其观测时刻，每列保留不同高程的回波层，相邻支撑层按实测坡度连通。梁边和立面统一计算净高，优先采用同帧支撑点。近处地面被遮挡且连通支撑层与车底平面一致时，使用该扫描时刻的车底 TF 建立高度基准。地形点云在 `intensity` 字段携带点相对支撑面的高度，代价地图使用这一高度标记障碍，点的原始 XYZ 继续用于位置和距离计算。

梯形高地侧边的隧道前接近点为 `goals.json` 中的 `highland_side_approach`。可从出生区用一个 Nav2 Goal 到达。低梁处净空约 0.25 m。地形分析根据实时雷达点云区分上下支撑层。

UL 两处横梁中心约为 `(3.80, 7.76)` 和 `(8.80, 0.84)`。梁下净高为 0.2495 m，梁体沿行驶轴长 0.350 m，侧壁间距 0.800 m。两处梁下中线现在按降高包络投影为自由区域，200 mm 高地台阶内侧 `(2.85, 5.50)` 仍占用。常规规划和控制继续使用圆形包络，梁下栅格开放只表示竖直方向具备通行条件。

### 车体通行包络

生成器与仿真启动默认使用 `SRM27_SENTRY_GEOMETRY` 指向的几何 YAML，默认车型为 COS。几何中的 `collision.terrain_vehicle_height` 是可选通行高度，省略时使用 `collision.overall_height`。降高 COS 的 `chassis_collision.stl` 顶面为 0.244942 m，生成的 URDF 和 SDF 都保留云台关节、雷达外参与云台外观，云台设为非碰撞。场地投影、场景 YAML 及近场和远场地形分析共同使用 0.246 m。`collision.envelope_radius` 为 0.388 m，生成器用它校验出生点和目标点净空，Nav2 的常规膨胀和 MINCO 净空继续使用原有水平余量。

UC 公路两侧的四处横梁沿行驶轴长约 0.350 m，侧壁间距约 0.800 m。两处外侧横梁的净高为 0.249–0.250 m，两处内侧横梁中线约 0.250 m。公路侧另有较矮开口，例如 `(10.525, 3.425)` 处的地面约 0.0897 m、最低梁底约 0.3179 m，净高仅约 0.2282 m。此处底层仍受阻，上层栅格是否自由取决于上层表面经坡道的连通性。

`passage_lanes` 指定沿地图 X 轴的通道区间与中心线，`passage_wall_limits` 记录限制底盘旋转的侧壁范围。普通区域保持 0.458 m 圆形膨胀。洞段按对齐车身的矩形覆盖计算中心可达格，保留静态占用、实时障碍和未知格。YAstar 与 MINCO 使用同一份中心格约束搜索和复验。MINCO 从当前 `FollowPath` 路径前瞻通道，控制进洞前的底盘航向、置中和过洞速度。独立的 `passage_rotation` 节点通过短时授权仲裁 `rotation_cmd`。路径改绕或外部 `BackUp` 接管时，车体在窄段外即可恢复原自转请求。车体仍占用窄段时，仲裁器根据底盘 TF 保持航向，平移交给接管者。仲裁器等待首帧定位位姿后才转发自转请求。

本阶段交付用于后续验证的代码基线。中间版本在原生 ZLIO 下完成过 UC 南外洞纯导航和 UL 北洞自转联动，独立网格求交未发现底盘接触。其余原生 ZLIO 穿越仍有改绕、启动超时或轨迹失败记录，六洞双模式重复验收尚未通过。

`--geometry <yaml>` 可为离线生成指定几何，`--vehicle-height`、`--clearance-radius`、`--max-slope-deg` 和 `--max-cell-rise` 可分别覆盖投影参数。清单记录实际数值、几何文件名与 SHA-256。高度或半径变动时，用同一份几何重生成场地并启动仿真。显式传入的高度或半径会写入场景 YAML，启动时要求它们覆盖当前模型的物理包络。未来俯仰姿态可用对应的模型高度另生成一份通行图。

UL 中路的 STEP 地面图案由独立薄壳叠在连续底板上。薄壳 Z 范围为 7–11 mm，存在 84 个近垂直侧面。初次长跑在同一区域出现车轮接触异常，车体倾斜且脱困动作位移不足。图案与底板分别处理，168 个图案三角面保留在可视化网格，接触交给原始连续底板。验证确认每个移除面下方均有源 STEP 底板支撑。

通行图每个 XY 栅格只表达一个支撑层。源 STEP 的封闭高台夹层、未连通表面与过陡坡面不提供导航路径。UC 的部分机械细节经过简化，坡道、地面与主要墙体保留源三角化。地面和车轮使用仿真摩擦参数，现场摩擦与实车通行能力需要独立实测。

## 重生成与审计

每张官方地图的 `step_scene.yaml` 保存 STEP 哈希、坐标标定、网格尺寸、几何处理和航点。
生成器默认从该文件和 STEP 重建 `simulation/`，并从同一次投影同步顶层同名 PGM 和 YAML。
`--output` 指定其它目录时只生成独立场景，可用于试验不同车模和俯仰姿态的净高。
更换车模后，使用匹配的几何重新投影并用 `--sim-config` 启动该产物。

底盘物理插件的默认平移响应时间为 0.025 s，最大驱动力与整车质量之比为 12 m/s²。
可通过 `sim.yaml` 的 `velocity.speed_response_time` 和 `velocity.max_drive_acceleration`
覆盖，它们分别写入同名 SDF 字段。导航限速仍由导航的速度配置负责。

在仓库根目录用 Python 3.12 和以下依赖执行。将 `step_dir` 指向官方 STEP 文件所在目录。源文件校验值记录于对应的 `scene_manifest.json`。OCCT 仅用于离线转换。

```bash
step_dir=/path/to/official-step
scene_build_dir=$(mktemp -d)
uv venv --python 3.12 "$scene_build_dir/venv"
scene_python="$scene_build_dir/venv/bin/python"
uv pip install --python "$scene_python" \
  cadquery-ocp-novtk==7.9.3.1.1 fast-simplification==0.2.0 \
  numpy==2.5.5 scipy==1.18.1 pillow==13.0.0 pyyaml==6.0.4 \
  trimesh==5.2.2 rtree==1.4.1

"$scene_python" scripts/mapping/build_step_sim_scene.py rmuc_2027 \
  "$step_dir/RMUC2027_V1.0.0.stp" --output "$scene_build_dir/uc"
"$scene_python" scripts/mapping/build_step_sim_scene.py rmul_2027 \
  "$step_dir/RMUL2027_3V3_V1.0.0.stp" --output "$scene_build_dir/ul"
"$scene_python" scripts/mapping/audit_step_sim_scene.py "$scene_build_dir/uc" maps/pcd
"$scene_python" scripts/mapping/audit_step_sim_scene.py "$scene_build_dir/ul" maps/pcd
"$scene_python" tests/simulation/test_step_field_navigation.py
```

可在同一环境用 `--sim-config "$scene_build_dir/ul/sim.yaml" -m rmul_2027` 启动这份场景，入口会一起加载配套通行图。

`tests/simulation/check_step_field.py` 可采集实际激光、真值轨迹和实时率，也可在独立 Gazebo 进程中低速检查指定结构。`audit_step_sim_scene.py --scan` 将保存的 map 帧点云与碰撞网格及既有 PCD 比较，沿用场地坐标变换。默认仿真激光在 `front_mid360_scan`，与 IMU 帧 `front_mid360` 相差局部 +Z 30 mm，Fortress 传感器位姿与 TF 使用同一数值。

在 Humble / Fortress 环境中，两个终端都加载工作空间，并使用同一组 `ROS_DOMAIN_ID` 和 `IGN_PARTITION`。以下编号和分区名可换成其他未占用的值。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=73 ROS_LOCALHOST_ONLY=1 IGN_PARTITION=srm27_field_check
```

```bash
OPEN_MODE=direct PREKILL=0 scripts/bringup/start_sim_nav.sh --gui --rviz --lio --test-behavior test_spin_speed
```

```bash
field_evidence=$(mktemp -d)
python3 tests/simulation/stress_grid_navigation.py maps/rmuc_2027/simulation route \
  "$field_evidence/highland" --check-zlio --goal 12.075 14.925
```

单点测试从出生区直接发一个 `NavigateToPose`。分段测试上下两处坡道时另起一轮，再发送各坡顶、坡脚目标。采集点云和测多点抢占可单独运行。

```bash
python3 tests/simulation/check_step_field.py maps/rmuc_2027/simulation "$field_evidence/scan" --seconds 4
python3 tests/simulation/stress_grid_navigation.py maps/rmuc_2027/simulation waypoints "$field_evidence/waypoints" --check-zlio
```

`stress_grid_navigation.py --help` 列出自旋、路点抢占、动态障碍、狭通道和自主巡逻等模式。定位验收在启动时加 `--lio`，探针加 `--check-zlio`。自主巡逻先用 `make_grid_patrol_fixture.py <地图名> <输出目录>` 生成巡逻树，在启动终端将输出目录加入 `AMENT_PREFIX_PATH`，并传入 `--test-behavior stress_patrol --behavior-params <输出目录的绝对路径>/params.yaml`。

坡道和狗洞的定速探测使用独立的 Gazebo 实例，直接用 `ros2 launch srm27_gazebo_simulator srm_sim.launch.py world:=rmul_2027 odom_link:=gimbal_yaw` 启动，保持 Nav2 停止。用 `check_step_field.py --help` 查看起点与运动参数。审计旧测量时通过 `--robot-geometry` 指定采样时采用的机器人几何配置。

## 2026-11-30 验证快照

两份源 STEP 重生成的场景资源逐文件一致。以下是 Humble / Fortress 6.18.0 的无界面测试结果，导航使用 Gazebo 真值定位，点云叠合用实采仿真回波核算。

| 项目 | UC | UL |
| --- | ---: | ---: |
| 静态激光至碰撞网格 P95 | 11.4 mm | 8.0 mm |
| 静态激光至先验全量 PCD P95 | 20.4 mm | 18.6 mm |
| 普通导航终点误差 | 0.325 m | 0.291 m |
| 自旋到点 / 狭通道路段 | 2/2、4/4 | 2/2、4/4 |
| 五路点巡航后抢占至新轨迹 | 40 ms | 20 ms |
| 挡墙注入至停住 | 0.80 s | 0.76 s |
| 200 s 巡逻完成目标 / RTF | 54 / 0.934 | 72 / 0.995 |

UL 地面图案修正前的同一巡逻用例完成 27 个目标并出现三次脱困超时。修正后的 200 s 巡逻完成 72 个目标，未触发脱困。单独的动态注入场景中，两图均完成行为树调用的 `BackUpFreeSpace`、显式倒车和重规划。两场巡逻的并行负载不同，RTF 是各自运行窗口的实测值。
