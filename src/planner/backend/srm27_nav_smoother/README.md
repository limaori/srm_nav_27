# srm27_nav_smoother

轨迹规划**后端**：Nav2 `Smoother` 插件，把 `srm27_nav_common` 里 vendored 的
T-DT MinimumSnap（OSQP 求解）与 SfcSquare 方形安全走廊包装成路径平滑器。

| 项 | 值 |
|---|---|
| 插件 ID | `srm27_nav_smoother::MinimumSnapSmoother` |
| 基类 | `nav2_core::Smoother`（Humble：`CostmapSubscriber` + `FootprintSubscriber`） |
| 输入/输出 | `nav_msgs/msg/Path` 就地写回；另发 `visualization_msgs/msg/MarkerArray` 走廊 |
| 地图输入 | `srm27_map_adapter::makeGridSnapshot`（Nav2 costmap → `srm27_map_core::GridSnapshot`），SFC 栅格由 `srm27_map_core::makeSfcGrid` 生成 |
| 上游算法 | MinimumSnap + SfcSquare @ `tdt-nav-kit` `814d5ce0`（MIT，源码内置在本包 `vendor/src/MinimumSnapOsqp/`） |

2026-12-23 起，插件保留 MinimumSnap/OSQP 曲线并加上参考路径约束。无障碍近直线会
直接输出直线，曲线相对规划器路径的偏移限制为 0.08 m。输出按弧长每 0.05 m 重采样，
消除零速端点附近的极短样本。代价图走廊使用逐格验证的扩张，碰撞检查不放过障碍栅格。
求解失败时仅保留通过同一占用图逐段碰撞检查的输入路径。输入路径自身有碰撞时，平滑失败
并保持传入路径不变。

行为树必须在 `ComputePathToPose` 与 `FollowPath` 之间插 `SmoothPath`
（`srm27_nav_bringup/nav2_bt/navigate_to_pose_w_smoothing.xml` 已内置）。

## 包内结构

```text
srm27_nav_smoother/
├── vendor/src/MinimumSnapOsqp/ # 上游 MIT 源码（minimumSnap.* + sfcSquare.*）
├── vendor/LICENCE              # MIT 原文
├── include/srm27_nav_smoother/ # 插件头与 SFC Marker 头（Apache-2.0）
├── src/                        # minimum_snap_smoother / sfc_visualization
├── test/                       # pluginlib、Marker、SFC 原点/边界补丁
├── PATCHES.md                  # 上游最小补丁 P3/P6/P7/P10 与已知缺陷
└── THIRD_PARTY_NOTICES.md      # 来源、commit、sha256、许可边界
```

`vendor/` 只在本包内使用（CMake 用 `PRIVATE` include），安装到
`share/srm27_nav_smoother/` 与 `include/srm27_nav_smoother/vendor/` 仅为溯源，不导出给下游。

## 启用

实车当前参数（`config/real/current/nav2_params_srm_minco_fakeyaw.yaml`）已经默认使用；
仿真是按需开关：

```bash
ros2 launch srm27_nav_bringup nav_srm_simulation_launch.py use_minisnap_smoother:=True
ros2 param get /smoother_server smoother_plugins   # ["minimum_snap_smoother"]
```

实例名在 YAML 里是 `minimum_snap_smoother`，参数前缀是
`smoother_server.minimum_snap_smoother.*`。

## 参数

| 参数 | 默认 | 说明 |
|---|---|---|
| `occupancy_threshold` | `252` | SFC 判障阈值；与规划器保持一致 |
| `treat_unknown_as_obstacle` | `true` | 动态层留下的未观测格是否按障碍（实车用 `false`） |
| `order` / `max_dx` | `6` / `3` | 多项式**系数个数**（6 = 五次）/ 最大导数阶数 |
| `strict_collision` | `true` | 严格逐格碰撞检查 |
| `backend` | `corridor` | `corridor`（上游 main.cpp）\| `path` \| `close` |
| `collision_iter` | `6` | 碰撞迭代轮数（上游 6） |
| `norm_time` | `true` | 段内归一化时间 |
| `max_corridor_range` | `2.5` | 走廊最大扩张范围（米），内部硬夹紧到 `1e6` |
| `corridor_shrink` | `0.0` | 走廊初始收缩（米） |
| `max_speed` / `max_acc` | `3.0` / `1.0` | 只用于时间分配，不是硬约束 |
| `input_simplify_tolerance` | `0.03` | 仅在替代弦无碰撞时简化输入路径（米） |
| `input_max_segment_length` | `0.5` | 平滑前的最大控制点间距（米） |
| `max_path_deviation` | `0.08` | 最终平滑路径相对原规划路径的最大偏移（米） |
| `straight_tolerance` | `0.02` | 直线判断横向误差上限（米） |
| `output_spacing` | `0.05` | 输出几何路径按弧长采样间隔（米） |
| `orientation_mode` | `tangent` | `identity` 或 `tangent` |
| `publish_sfc` | `true` | 是否发布走廊 MarkerArray |
| `sfc_topic` | `~/sfc_corridor` | 解析为 `/<smoother_server>/sfc_corridor` |
| `sfc_line_width` | `0.02` | 方块线宽（米） |

## 失败语义

- QP 不收敛或超时：若原路径逐段通过相同占用图的碰撞检查，输出重采样后的原路径并
  返回 `true`。原路径有碰撞时**不改动传入路径**，返回 `false`；
- 代价地图不可用：原样返回路径，节流 WARN；
- `backend=corridor` 以经逐格验证的轴对齐走廊为硬约束，并叠加相对参考路径的局部
  矩形约束。最终曲线仍会按原始占用快照做独立碰撞检查。

## SFC 走廊可视化（RViz）

每次平滑后向 `~/sfc_corridor` 发一个 `MarkerArray`，同一个话题里有两组方块和两行文字：

- **黄色细线**：`getCorridor()` 的初始自由方块，未经过碰撞迭代 `shrink`。看“路径两侧
  实际还剩多少空间”用这一组；它不随求解失败消失。
- **橙色粗线**：求解迭代后真正当约束用的 `result.corridor`（可能插入过控制点、被
  `shrink` 成小方块）。橙色明显小于黄色，说明求解在反复收紧；OSQP 失败时橙色为空。
- **白色文字**：两行，`SFC free (yellow): N box(es) W×H m` 与
  `SFC final (orange): ...`，放在路径中点上方。`final: no result` 表示 OSQP 没解出来。

`srm27_nav_bringup/rviz/nav2_default_view.rviz` 的 Global Planner 组已预置
`SFC (yellow=free, orange=final)` 显示（相对名 `smoother_server/sfc_corridor`）。

```bash
ros2 topic hz /smoother_server/sfc_corridor
```

## 构建与测试

```bash
JOBS=2 PKG_WORKERS=1 ./scripts/build/build_safe.sh \
  --packages-select srm27_nav_smoother --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
colcon test --packages-select srm27_nav_smoother --event-handlers console_direct+
```

测试覆盖：直道保持笔直、录制绕桩路径偏移限制、输出等弧长采样、失败安全回退和障碍
净空（`test_reference_smoothing`）；MarkerArray、pluginlib、SFC 原点及逐格走廊边界。
