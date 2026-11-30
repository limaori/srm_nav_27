# 2027 UC / UL 官方 STEP 场地仿真

`start_sim_nav.sh -w rmuc_2027 -m rmuc_2027` 和 `start_sim_nav.sh -w rmul_2027 -m rmul_2027` 从对应地图的 `simulation/sim.yaml` 读取 Fortress 世界和通行地图。每个世界加载独立的碰撞 STL 和可视化 STL，使用场地自身的地面支撑。重复的 UC 零件共享可视化网格，通过 SDF 位姿实例化。

## 坐标与通行性

| 场地 | STEP 毫米坐标转 map 米制坐标 | 碰撞三角面 | STL 体积 |
| --- | --- | ---: | ---: |
| UC | `(X, Y, Z) / 1000 + (13.999989, 6.377222, 1.850921)` | 176,186 | 16.09 MB |
| UL | `(-X, -Z, -Y) / 1000 + (6.3, 4.3, 0)` | 3,643 | 0.37 MB |

两组变换均保持右手系。UL 以官方几何的外包围挡对齐现有 PCD，内场西南角落在 `(0.3, 0.3)`。参考迁移工程的内场原点需要加上这段平移。两幅 PGM 和六份 PCD 仍可供原有定位入口使用。每个场地的 `scene_manifest.json` 记录源文件 SHA-256、网格面数、实例、包围盒与栅格差异。

仿真通行图沿既有 0.05 m 网格对几何取垂直截线，寻找坡度合适的支撑面并核算上方净高。侧壁投影补齐仅靠格心射线容易漏掉的薄板。投影沿相邻格高差不超过 33 mm 的边扩展，并封闭相邻可达高度层之间的落差边缘。车高取 0.390 m，高于当前仿真 CAD 雷达包络 0.3723 m。仿真地形节点使用相同的高度带。

UL 钢梁下表面为 0.250 m，地面薄面为 0.0005 m，净空 0.2495 m。通行图在该处禁止哨兵通过。Fortress 中 0.180 m 高的实体检具穿过梁下，完整哨兵在梁前被挡停，激光实测回波贴合下表面。UL 的 200 mm 高地边缘按台阶处理。UC 验证了约 210 mm 的真实坡道爬升，并通过 Nav2 到达坡顶目标。

旧 UC 栅格在 `(6.25, 7.15)`、`(6.25, 7.50)` 和 `(6.25, 7.72)` 把坡面或坡顶投影成障碍。新通行图依据连续坡面将这三格设为可通行。UL 梁下中心 `(3.80, 7.75)` 与高地台阶内侧 `(2.85, 5.50)` 保持占用，开口两侧仍保留自由区。

UL 中路的 STEP 地面图案由独立薄壳叠在连续底板上。薄壳 Z 范围为 7–11 mm，存在 84 个近垂直侧面。初次长跑在同一区域出现车轮接触异常，车体倾斜且脱困动作位移不足。图案与底板分别处理，168 个图案三角面保留在可视化网格，接触交给原始连续底板。验证确认每个移除面下方均有源 STEP 底板支撑。

通行图每个 XY 栅格只表达一个支撑层。源 STEP 的封闭高台夹层、未连通表面与过陡坡面不提供导航路径。UC 的部分机械细节经过简化，坡道、地面与主要墙体保留源三角化。地面和车轮使用仿真摩擦参数，现场摩擦与实车通行能力需要独立实测。

## 重生成与审计

在仓库根目录用 Python 3.12 和以下依赖执行。OCCT 仅用于离线转换。

```bash
uv venv --python 3.12 /tmp/srm27-step-venv
uv pip install --python /tmp/srm27-step-venv/bin/python \
  cadquery-ocp-novtk==7.9.3.1.1 fast-simplification==0.2.0 \
  numpy==2.5.5 scipy==1.18.1 pillow==13.0.0 pyyaml==6.0.4 \
  trimesh==5.2.2 rtree==1.4.1

python=/tmp/srm27-step-venv/bin/python
"$python" scripts/mapping/build_step_sim_scene.py rmuc_2027 \
  ../artifact/RMUC2027_V1.0.0.stp --output /tmp/srm27-uc-scene
"$python" scripts/mapping/build_step_sim_scene.py rmul_2027 \
  ../artifact/RMUL2027_3V3_V1.0.0.stp --output /tmp/srm27-ul-scene
"$python" scripts/mapping/audit_step_sim_scene.py /tmp/srm27-uc-scene maps/pcd
"$python" scripts/mapping/audit_step_sim_scene.py /tmp/srm27-ul-scene maps/pcd
```

`tests/simulation/check_step_field.py` 可采集实际激光、真值轨迹和实时率，也可在独立 Gazebo 进程中低速检查指定结构。`audit_step_sim_scene.py --scan` 将保存的 map 帧点云与碰撞网格及既有 PCD 比较，沿用场地坐标变换。默认仿真激光在 `front_mid360_scan`，与 IMU 帧 `front_mid360` 相差局部 +Z 30 mm，Fortress 传感器位姿与 TF 使用同一数值。

在 Humble / Fortress 验证环境中，启动前加载工作空间的 `install/setup.bash`，为每个测试分配独立的 ROS domain 和 `IGN_PARTITION`。用普通启动入口验证导航和扫描。例如在 UC 启动后，另开同环境终端执行以下命令。

```bash
scripts/bringup/start_sim_nav.sh -w rmuc_2027 -m rmuc_2027 --no-gui --no-rviz
```

```bash
python3 tests/simulation/check_grid_navigation.py maps/rmuc_2027/simulation --goal 6.25 7.72
python3 tests/simulation/check_step_field.py maps/rmuc_2027/simulation /tmp/uc-lidar --seconds 4
```

`tests/simulation/stress_grid_navigation.py` 连接按标准入口启动的仿真，记录自旋、路点抢占、动态障碍、狭通道和自主巡逻的 Action、TF、局部代价地图与 Gazebo 真值。`make_grid_patrol_fixture.py` 生成两图各自的自旋巡逻树。坡道和狗洞的直接物理探测用独立 Gazebo 实例，以免试验定速命令与导航出口争抢。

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
