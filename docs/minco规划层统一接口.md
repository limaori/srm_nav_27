# MINCO 规划层统一接口

2026-12-22 起，MINCO 优化统一由规划层的
`srm27_minco_planner::MincoPlanner` 执行。

## 运行链路

YAstar 全局路径经过平滑后，控制器将当前跟随路径和有效速度约束发布到
`planning/follow_path`。规划层生成时间参数化轨迹，发布到
`planning/minco_trajectory`。控制器验证版本、坐标系、新鲜度、碰撞和动力学约束，
通过验证后执行 MPC 跟踪。

控制器已经删除 PlanningWorker、内部重规划提交、规划结果收集和优化热启动。
保留 MPC、轨迹安全复验、停车、脱困和通道执行逻辑。

## 配置迁移

- `trajectory_source` 默认值为 `topic`，显式使用 `internal` 会报错。
- 标准导航启动入口自动配置规划层 MINCO 插件。
- 旧 YAML 中的 `FollowPath.minco` 由启动入口迁移到
  `planner_server.GridBased.minco`，生成的控制器参数中不再包含该优化配置。
- 最短轨迹段时长校验使用 `FollowPath.validator.min_piece_duration`，
  未设置时从旧 `minco.min_piece_duration` 迁移，默认 0.05 秒。
- 旧 MINCO 配置中的 Theta* 入口迁移为规划层 MINCO 使用的 YAstar 前端。
- 直接自行启动 controller_server 时，需要自行启动规划层并连接上述两个话题。
- 包名和插件类名暂时保留，现有 pluginlib 引用可以继续使用。

接口迁移保留共享默认的安全半径、余量、速度与优化权重。
随后针对 slalom 的场景调参及两轮完整逐点导航结果记录在
`docs/slalom地图调参验证.md`。tunnel 的完整航线尚未在本次调参中复验。
