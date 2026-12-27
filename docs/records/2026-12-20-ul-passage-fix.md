# UL 800 mm 门洞失败修复记录

## 录制中的现象

录制 `20261220-170932-7e5a` 中，车辆在入口对齐后尝试进入，停在墙前，随后退回并绕行。
最后导航成功只表明抵达终点，不能作为穿洞成功的依据。

## 原因与处理

- 导航模型半宽曾为 0.50 m，与 Gazebo 0.80 m 净宽不一致，已统一为 0.40 m。
- 模型侧壁长度曾为 1 m，实际侧壁只有 0.35 m。侧壁与横梁范围统一为沿通道的 `[0.325, 0.675]` m。
- 5 cm 代价图离散化消耗了狭窄通道的大部分余量，现场复现出现单侧配准和约 5 cm 偏移。该场景局部和全局代价图改用 2 cm 分辨率。
- 运行的旧版 `terrain_analysis`、`terrain_analysis_ext` 不声明 `passage_model` 参数，无法应用当前通道地面与横梁分类。已按依赖顺序重新构建并重启。

排查期间尝试过提高落地障碍识别高度。该方案会破坏低障碍检测回归，已经完整撤回。
最终保留 `kInCorridorGroundedMinHeight = 0.05`，未放松实时碰撞检查。

## 构建与启动

已有安装内容需要更新时，先停止旧实例并按顺序构建。遵循仓库 AGENTS.md 的进程和内存检查。

```bash
./scripts/bringup/kill_nav.sh
./scripts/bringup/kill_gzb.sh
JOBS=2 PKG_WORKERS=1 ./scripts/build/build_safe.sh --packages-select srm27_passage
JOBS=2 PKG_WORKERS=1 ./scripts/build/build_safe.sh --packages-select terrain_analysis terrain_analysis_ext
source install/setup.bash
./scripts/bringup/start_sim_nav.sh --ul-passage \
  -w rmul_slalom_tunnel -m rmul_slalom_tunnel --truth-odom
```

启动后检查两个节点实际加载的通道参数，输出应包含半宽 `0.4` 和范围 `0.325, 0.675`。

```bash
ros2 param get /red_standard_robot1/terrain_analysis passage_model
ros2 param get /red_standard_robot1/terrain_analysis_ext passage_model
```

若输出 `Parameter not set`，当前地形节点版本不支持此通道配置，应检查安装路径与二进制版本。

## 验证

```bash
python3 tests/simulation/test_ul_passage_scene.py
ctest --test-dir build/terrain_analysis -R '^test_ground_layers$' --output-on-failure
python3 tests/simulation/stress_grid_navigation.py \
  maps/rmul_slalom_tunnel/simulation route .diag_tmp/ul_verify \
  --goal 3.5 3.5 --goal 6.5 3.5 --goal 3.5 3.5 --route-timeout 40
```

最终实测文件位于 `.diag_tmp/ul_final_safe_verified/`。
三个目标均到达并停车，正向和反向都实际穿过 x=5 m 墙面，均未发布 `passage_blocked`。
穿越时底盘参考位置 y 分别约 3.545 m 与 3.453 m，两侧差异来自随车体朝向变化的横向偏置。
该位置不是完整车体几何中心。

地形分类的 35 个功能用例通过，新增场地几何一致性用例通过。
本次动态验证采用 Gazebo 真值定位，未覆盖 ZLIO 漂移、实车或动态堵洞障碍的现场测试。

## 过洞卡顿修复

### 诊断与修改

卡顿时控制器反复输出 `passage_hold`，原因为“通道近场点云暂不可用”，会触发零速度。
诊断中独立采样了 `lidar_odometry`、`sensor_scan`、`terrain_map` 与 `terrain_map_ext`。
近场地形图停发期间，前两路仍有满足 50 ms 匹配条件的数据。

本机设置了 `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`。默认 UDP 接收缓冲区约 208 KiB，
地形图单帧可能超过 1 MiB，系统 UDP `RcvbufErrors` 已累计超过 160 万。
启动入口现在默认加载 `scripts/bringup/config/fastdds_sensor_udp.xml`，配置 4 MiB 收发缓冲区。
Linux 的 `ss -m` 显示实际接收队列为 8 MiB，配置成功生效。
已有显式 `FASTRTPS_DEFAULT_PROFILES_FILE` 或 `FASTDDS_DEFAULT_PROFILES_FILE` 时保留用户配置。
该配置会传入 direct 模式和 GUI 终端子进程，不修改系统 sysctl。

还做了以下感知与执行器修复。

- 更新了运行中的旧 `sensor_scan_generation`，使真值仿真使用源码已有的按扫描时间戳异步等待 TF 路径。
- 两个地形节点共用 `ScanPoseSync`。已有同坐标系、时间差不超过 50 ms 的位姿时立即处理点云，未匹配时只保留最新扫描。
- 点云输入和输出采用 best-effort 传感器 QoS 与短队列，避免旧消息积压。额外的自定义订阅者需要兼容 best-effort。
- 代价图空更新周期保留上次有效观测时间，显式 reset 清零。
- 定位超时仍为 250 ms，点云专用超时改为 350 ms，并拒绝超前超过 50 ms 的观测时间戳。实际观测年龄仍计入制动扫掠距离。
- 未修改落地障碍高度阈值和过洞几何碰撞检查。

排查中单独放宽点云超时、调整 ApproximateTime 的 age penalty 和队列长度，均未稳定消除卡顿。
最终采用上述完整修复，未保留试验中的 450 ms 超时和 ApproximateTime 调参。

### 构建与复测

本次已按限并发方式完成构建。后续从源码重新部署时，先结束旧实例，再执行。

```bash
JOBS=2 PKG_WORKERS=1 ./scripts/build/build_safe.sh --packages-select srm27_costmap_plugins
JOBS=2 PKG_WORKERS=1 ./scripts/build/build_safe.sh --packages-select sensor_scan_generation srm27_passage
JOBS=2 PKG_WORKERS=1 ./scripts/build/build_safe.sh --packages-select terrain_analysis terrain_analysis_ext
```

无桌面环境下采用 direct 模式启动，避免依赖 gnome-terminal 服务。

```bash
OPEN_MODE=direct ./scripts/bringup/start_sim_nav.sh --ul-passage \
  -w rmul_slalom_tunnel -m rmul_slalom_tunnel --truth-odom --no-gui --no-rviz
```

需要可视化时去掉 `--no-gui --no-rviz`。手工启动的诊断订阅者也可加载同一 DDS 配置。

```bash
source install/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/scripts/bringup/config/fastdds_sensor_udp.xml"
python3 tests/simulation/stress_grid_navigation.py \
  maps/rmul_slalom_tunnel/simulation route .diag_tmp/ul_stutter_retest \
  --goal 3.5 3.5 --goal 6.5 3.5 --goal 3.5 3.5 \
  --goal 6.5 3.5 --goal 3.5 3.5 --route-timeout 50
```

最终正常运行报告位于 `.diag_tmp/ul_stutter_final_verified/`。
五个目标均到达并停车，四次实际穿过 `x=4.825..5.175 m` 墙体范围，未采样到 `passage_hold`。
四段过洞目标耗时分别约 3.52、3.52、3.50、3.60 s，墙体范围内最低真值速度约 2.42 m/s。
近场地形图接收延迟中位数约 102 ms，95 分位约 152 ms，最大约 222 ms，最大接收间隔约 160 ms。

主动断流验证报告位于 `.diag_tmp/ul_stream_failure.json`，对应导航报告位于
`.diag_tmp/ul_stutter_dropout_reverse/`。在接近门洞时暂停近场地形节点 1.5 s，
控制器约 274 ms 输出零速，平滑后导航速度约 740 ms 归零，真值车速约 840 ms 降至 0.02 m/s 以下。
出现预期点云失联 hold，恢复节点后继续到达目标。
控制器零速输出、平滑后速度归零、物理停稳是三个独立观测量。

通过了 costmap 插件、通道 preview/committed/spin_guard、地形分类、三个新增时间配对用例，
以及 sensor_scan_generation 的 TF 功能回归。场景几何测试、shell/XML 语法检查和 `git diff --check` 通过。
本机全局 pytest 自动加载的 launch_testing 插件与 pytest 版本冲突，spin_guard 测试使用
`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 ctest --test-dir build/srm27_passage --output-on-failure` 验证通过。

以上为无 GUI、Gazebo 真值定位测试，尚未覆盖实车、ZLIO 漂移和桌面渲染负载。
