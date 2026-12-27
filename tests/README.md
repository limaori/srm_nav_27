# tests

这里放**跨包、可重复执行**的冒烟测试；ROS 包内的单元/回归测试仍在各包 `test/` 下：

- `src/planner/backend/srm27_minco_core/test/`
- `src/planner/backend/srm27_minco_pipeline/test/`（含 2026-12-24 18:06:17 实录交叉路径进度回归）
- `src/planner/backend/srm27_minco_planner/test/`（插件及交叉分支轨迹回归，ROS 测试应使用隔离 domain）
- `src/controller/srm27_minco_controller/test/`
- `src/planner/frontend/srm27_costmap_plugins/test/`
- `src/planner/frontend/srm27_nav_behavior_plugins/test/`
- `src/bringup/srm27_nav_bringup/test/`（launch wiring、参数、TF 契约）
- `src/controller/fake_vel_transform/test/`
- `src/controller/srm27_chassis_control/test/`
- `src/controller/srm27_nav_protocol/test/test_feedback_protocol.py`

## smoke/

| 文件 | 说明 |
|---|---|
| `smoke/test_waypoint_mission.py` | 验证行为树进度同步、到达不回退、距离诊断不停车和剩余点重试；需加载 ROS 环境，不启动节点 |
| `smoke/test_lib_path_guard.sh` | 验证 `scripts/lib/srm_lib_path_guard.sh` 剔除海康 MVS 库路径、幂等、未设置变量等行为；不启动 ROS |

运行：

```bash
bash tests/smoke/test_lib_path_guard.sh
```

一次性问题定位脚本（例如已解决的 TF 树修复脚本）不再放进源码树；结论与命令片段
记录在 `docs/records/`，原始脚本归档在 `~/srm_nav_27_data/archive/`。

## recovery/

跨包恢复回归、隔离 ROS/Gazebo 场景与地图故障注入：

```bash
./tests/recovery/validate_recovery.sh
```

决策及 Nav2/MINCO 联调入口见 `src/decision/backend/srm27_behavior/scripts/validate_decision.sh`；包内测试位于 `src/decision/backend/srm27_behavior/test/`，核心/插件 gtest 分别在 `src/decision/common/srm27_behavior_core/test/` 与 `src/decision/frontend/srm27_behavior_plugins/test/`。
