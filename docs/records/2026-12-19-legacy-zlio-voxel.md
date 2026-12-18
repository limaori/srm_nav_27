# 老哨兵仿真：Gazebo 车动、RViz 几乎不动

**已修复，用户复测确认。** 老哨兵（`legacy`）仿真导航使用默认 ZLIO 配置时，
将 `map.voxel_size` 从 0.2 m 调为 0.5 m，与该车模的 ZLIO 仿真建图一致。

## 修复前的证据

调试台录制 `20261219-021823-5581`（2026-12-19 02:18:23），场景 `rmul_slalom`，
地图 `227_UL_sim`，ZLIO 前端 + Z-Localization 后端（先验、回环开启）。

| 录制时间 | Gazebo 真值 X 位移 | 导航里程计 X 位移 | 定位状态 |
| --- | ---: | ---: | --- |
| 8.35 s（下发目标） | 0.00 m | 0.00 m | NORMAL |
| 11.50 s | 3.19 m | 0.01 m | OBS_DEGRADED |
| 停车后 | 6.90 m | 2.78 m | LOST |

![修复前：Gazebo 真值、导航里程计与 TF 合成的 X 位移对比](images/2026-12-19-legacy-zlio-before.png)

里程计先低估了沿墙位移，后端才进入 `LOST`。三次重定位所需修正为 3.94～4.60 m，
超过单次修正上限 2.5 m，后端冻结了 `map → odom`。TF 仍在发布，并非 RViz 停止刷新。

## 修改与验证

[仿真启动文件](../../src/bringup/srm27_nav_bringup/launch/nav_srm_simulation_launch.py) 的
`_resolve_simulation_scene()` 原先只在 `slam` 模式下应用 0.5 m 根体素。
老哨兵倾装雷达的远处端墙回波稀疏，增大体素有助于跨扫描线拟合平面，改善沿墙方向约束。
本次去掉仅限建图的条件，保留车模和默认配置路径判断；未调整后端保护阈值。

- 离线展开启动参数：老哨兵默认 0.5 m、COS 默认 0.2 m，自定义 0.35 m 保持不变。实车启动链未改。
- `test_lio_frontend_wiring.py` 6 项通过。用户确认原现象消失，未采集修复后误差统计。
- 如复现，先将 `chassis_odometry_gt` 和 `odometry` 分别减去起点，再比较同一时刻的位移；检查运行时 `zlio_config` 生成的 YAML，不要只看源文件中的默认值。
