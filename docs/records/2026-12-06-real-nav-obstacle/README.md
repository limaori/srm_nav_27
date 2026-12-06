# 2026-12-06 实车导航与实时避障版本

保存用户反馈“避障效果还不错”的当前实车版本。运行目录为 `/home/srm/nav_ws`，
源码基线为 `592e6c3` 加现场修改；本快照接续 `64762e5` 的 12 月 3 日验证归档。
本分支用于保留当前运行版本，不表示已合并远端 `feat/综合优化` 后续的所有修改。
采集时间、实际启动命令及修改文件 SHA-256 见 [runtime_manifest.json](runtime_manifest.json)。

## 当前运行链路

- 实车，`use_sim_time=false`，Nav2 组合容器，自动激活。
- Livox MID360 → ZLIO 里程计 → Z-Localization backend 发布 `map -> odom`。
  先验持续配准开启（不是仅初始化一次），回环开启，UWB 关闭。
- 地图：`maps/227to219_1125/227to219_1125.yaml`；先验包：
  `maps/227to219_1125/227to219_1125`。
- YAstar → MinimumSnap 平滑 → MINCO 局部轨迹 → MPC 跟踪。
- 导航只负责平移，`yaw_mode=xy_only`，命令坐标系 `gimbal_yaw_fake`。
  速度经平滑器、`fake_vel_transform` 转为车体系，与决策自转输入在 mux 合成，
  最终从 `cmd_vel_chassis` 经串口节点发往下位机。
- 决策测试树 `test_spin_speed`：无目标/到点/取消时 `-2 rad/s`，
  导航目标 accepted/executing 时 `-6 rad/s`；`decision_required=false`，
  `enforce_mux_guard=false`。这是当前测试模式。

## 已核对的运行参数

以下数值取自在线节点，完整值见 [runtime/](runtime/)。启动参数由主配置与
`config/real/speed_limits.yaml` 合并，因此应以节点快照作为本次实车值的依据。

| 项目 | 当前值 |
| --- | --- |
| 平移合速度上限 | 2.60 m/s（控制器、mux、串口一致） |
| 平移加速度上限 | 7.0 m/s² |
| 自转上限 / 加速度 | 12 rad/s / 25 rad/s²；测试树实际请求 -2/-6 rad/s |
| 控制频率 / 局部重规划频率 | 50 Hz / 10 Hz |
| 局部规划前瞻 | 6.0 m |
| MPC 预测 | 30 步 × 0.02 s = 0.6 s，命令前瞻 0.2 s |
| 路径净空预推最大位移 | 0.30 m；沿 ESDF 梯度继续至净空增益不足或位移用尽 |
| 安全半径 / 额外净空 | 0.245 m / 0.10 m，ESDF 硬门槛 0.345 m |
| 制动减速度 / 反应延迟 | 2.5 m/s² / 0.35 s |
| 状态 / 地图 / 轨迹过期门限 | 0.50 / 0.30 / 0.30 s |
| 到点位置容差 | 0.20 m，不要求最终朝向对齐 |
| 地图分辨率 / 规划车身半径 | 0.05 m / 0.28 m |
| 局部地图 | odom 系，14 × 14 m，更新 10 Hz，发布 5 Hz |
| 全局地图 | map 系，静态图加实时障碍，更新 5 Hz |
| 膨胀半径 / 衰减系数 | 0.50 m / 4.0 |
| YAstar / MinimumSnap 判障阈值 | 均为 160，与额外净空要求对齐 |
| mux 导航 / 自转输入超时 | 0.30 / 0.25 s |
| 串口 | `/dev/ttyACM0`，115200，发送 100 Hz，速度缩放 1.0 |

全局节点 dump 中默认 `width/height=5` 是参数默认值，非实际加载的静态地图尺寸。
制动减速度 2.5 是保守配置估计，尚非底盘实测辨识值；0.35 s 是校验反应延迟配置。

## 实时障碍如何进入地图

局部与全局地图均使用静态层、地形点云层、注册点云层和膨胀层。

| 来源 | 过滤与确认 | 保留时间 |
| --- | --- | --- |
| `/terrain_map`（局部）与 `/terrain_map_ext`（全局） | intensity 表示离地高度，保留 0.15～2.0 m；绝对 z 窗口 -0.15～2.0 m；每格至少 2 点；自身过滤半径 0.30 m | 2.0 s |
| `/registered_scan`（两张地图） | 绝对 odom 高度 0.20～1.50 m，不把原始 intensity 当离地高度；每格/相邻一格范围至少 2 点，只确认已有观测的格，不填空格；自身过滤半径 0.30 m | 障碍保持 1.0 s，观测累积窗 0.30 s |

注册点云的探测距离为 0.10～8.0 m，高度体素 0.10 m × 16 层；
地形点云距离局部 0.30～8.0 m、全局 0.30～10.0 m，高度体素 0.05 m × 16 层。
两层均为 marking 开启、clearing 关闭，`mark_threshold=0`。

新增注册点云层补足地形处理可能遗漏的人体、椅子和稀疏轮廓。
地形离地门槛采用 15 cm，避免空地地面回波被抬成障碍；代价是更低小物体敏感度下降。
注册层的绝对高度窗口适用于本次平地 odom 条件，坡地/高度变化需重新核对。
10 cm 额外净空可能使约 0.8 m 以下的缝无法通行；保持时间会带来短时残影。

## 本次保存的代码修正

- 障碍格同时满足点数与高度层条件；拒绝 NaN/Inf，避免无效点贡献证据。
- 注册点云允许短窗跨帧及相邻格确认稀疏回波，空格不自动标障。
- 机器人自身过滤区/footprint 内的历史障碍真正删除，避免离开后复现。
- 图层生命周期重新初始化复用已声明参数，避免重复声明异常。
- MINCO 控制中断超过轨迹有效期后，再发同一终点也重建会话，清除旧热启动及命令历史。
- 路径预推不再卡在距离软门槛不足 1 mm 的位置，并补充回归测试。
- 保存当前 RViz 显示配置与实测点云测试样本。

## 验证证据与范围

2026-12-06 在已有实车构建产物上串行运行 CTest，使用独立 `ROS_DOMAIN_ID=113`：
障碍图层 28 项、局部路径 18 项、命令坐标/连续性 22 项，合计 68 项通过。
见 [verification.txt](verification.txt)。未重编译、未重启运行中的导航。

现场用户反馈手动导航避障表现较好。本次保留的自动任务证据中，首段完成
（4.90 s，到点误差约 0.084 m），第二段被 raw swept-corridor 点云守卫停车，
所以这份记录不声称自动八段/完整往返通过。见 [results.json](results.json) 与
[mission.log](mission.log)。守卫为该诊断任务的停车措施，并非本导航启动链路的常驻节点。

180 s 观测中，注册点云年龄 P95 39.9 ms、地形点云年龄 P95 54.4 ms、
规划耗时 P95 18.2 ms；两个新回波事件到地图观测的延迟约 36.8/38.8 ms。
这些延迟含采样、100 ms 轮询、服务及回调调度，不是人放入障碍到实际刹停的实测延迟，
也不是最坏情况保证，见 [latency_summary.json](latency_summary.json)。

## 后续复现

完整原始 ROS 启动命令保存在 manifest 中。脚本入口可按本次组合配置：

```bash
source install/setup.bash
./scripts/bringup/start_real_nav.sh \
  --map 227to219_1125 --minco --yastar-planner \
  --lio --lio-frontend zlio \
  --zloc-backend --zloc-prior --zloc-loop \
  --zloc-map "$PWD/maps/227to219_1125/227to219_1125" \
  --test-behavior test_spin_speed --rviz
```

起点不同需另加 `--zloc-start-hint "X Y YAW_DEG [Z]"`；本次旧提示保存在
`runtime/zloc_start_hint.yaml`，只作为历史记录，不应在换起点后直接沿用。
上述命令为按已记录选项整理的复现入口，本次未再次启动验证。
在线 dump 带有机器绝对路径，不应把整份 `runtime/` 直接作为通用 launch 配置。

此前 RViz 点目标无运动的直接原因是 mux 收到 `stop_all` 后锁停；用户授权后
调用 `/srm_cmd_mux/resume_all`，已确认 `stopped=false` 并恢复平移/自转输出。
这属于运行状态，不是需要把自动解锁写入代码的问题。
