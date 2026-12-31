# 导航调试台 v2.1 · 本机启动服务

```bash
# 在仓库根目录执行
./nav_debug/start_nav_debug.sh
# 或：python3 nav_debug/nav_debug_server.py
```

浏览器打开 `http://127.0.0.1:8765/`。网页的“启动后端”检查本机服务连接，“启动选项”打开启动表单；
弹窗会显示本机服务连接状态、当前运行任务，并从服务读取可选地图/前端/后端等选项。网页只提交白名单 JSON，
服务端映射到项目现有的 `scripts/bringup/start_*.sh` 入口（含航点任务 `start_waypoints.sh`），不接受任意 shell 命令。

`GET /api/launch/options` 返回 `robot_models`。启动表单默认选择洞哨（`robot_model: "dongshao"`，常态启动）。导航和建图也支持 `"legacy"`（老哨兵）与 `"cos"`。旧客户端省略 `robot_model` 时仍按老哨兵处理。仿真默认 `gazebo_gui: true`，实车不传 Gazebo 开关。导航默认 `localization_mode: "lio"`、`localization_frontend: "zlio"`、`localization_backend: "zloc_backend"`，`backend_enabled: false` 可关闭后端。建图保持原有前端选择，不启动导航定位后端。

**先验约束不是后端启动开关。** 默认不开先验。现有 2027 官方仿真先验包对应 COS；老哨兵须使用按自身高度生成的地图包。详见[车模和定位](../docs/architecture/launch_matrix.md)。

支持仿真/实车建图与导航、Gazebo 真值或 LIO 定位、ZLIO/Point-LIO、small_gicp/Z-Localization backend、
YAstar/Theta*、路径平滑器（Minimum Snap 或不使用，仿真和实车均可选）、MINCO+MPC 和实车
PID Pursuit（项目实际 `--controller omni`）。实车默认不启动底盘，启动前有二次确认；停止按钮只清理本次
启动对应的模式并执行项目停止入口。

启动选项里的地图不是写死的：服务端按当前模式扫描 `maps/`、包内 `map/simulation` 和 `map/real`，
导航时分别给出仿真/实车可用地图；仿真建图时下拉切换为“仿真世界”，从算例的 `simulation/sim.yaml`
和仿真器的世界文件里发现。地图/世界选项在每次打开启动弹窗时重新读取，新增地图无需改服务端代码。
成功启动后页面会自动切到“实时”视图，避免仍停留在回放画面。

导航的“启用决策”可选一个可执行的 BehaviorTree ID。树列表从决策包 XML 中读取，并排除内部子树。选择 `test_` 开头的 ID 时，启动服务传入 `--test-behavior <ID>`，让测试树使用空场/台架模式；其他树使用 `--behavior <ID>`。

仿真建图的“点云前端”支持 `point_lio`（默认）和 `zlio`。服务端校验 `mapping_frontend`，并以 `start_sim_slam.sh --lio-frontend <point_lio|zlio>` 启动；脚本再透传为 `sim_slam_launch.py` 的 `mapping_frontend:=...` 参数。

定位相关的先验文件也由服务端扫描：

- `small_gicp` 重定位：从 `maps/pcd/*.pcd` 和包内实车 PCD 中选择先验 PCD；按地图名优先预选
  `<地图>_mapframe.pcd` / `<地图>.pcd` / 包内实车 PCD。
- `Z-Localization backend`：选择先验地图包（含 `keyframes.txt`、`clouds/`、`sc_descriptors.bin`），
  按地图名或场景 `zloc_bundle` 优先预选；只在“后端优化”选择“先验约束 / 先验 + 回环”时出现，
  因为只有这时脚本才启用先验配准。
- 有对应文件时自动选中；没有默认文件的图会显示“（无默认，请选择）”，需要手动选择或补充资产。
  服务端只接受真实存在且格式正确的 PCD 文件/地图包。

## 仿真障碍车

`GET /api/launch/options` 返回支持的地图 `dynamic_obstacle_maps` 和车流名称表 `obstacle_profiles`。在 `POST /api/launch/validate` 或 `POST /api/launch/start` 的仿真导航请求中，地图与世界须同为 `rmul_2027` 或同为 `rmuc_2027`。可在原请求中加入以下字段。

```json
{
  "dynamic_obstacles": true,
  "obstacle_profile": "wander",
  "obstacle_seed": 0
}
```

只启用 `dynamic_obstacles` 时沿用 `classic`。另有 `patrol`、`wander`、`stop_go` 三项，区别见[布局与运动方式](README.md#选择障碍车布局和运动方式)。种子须为 0 至 4294967291 的 JSON 整数。省略时依次采用服务端环境变量 `SRM27_OBSTACLE_SEED`、默认值 2700。关闭障碍车时省略车流与种子，不能发送空字符串或 `null`。

调试台在启动响应的 `config`、实时数据和录制的 `launch` 中保留实际使用的配置。老录制缺少种子时无法确认当时的环境变量。两张赛场的动态车录制均按启动时间校验五份 CSV，在停止录制时用仿真时钟对齐，沿用原有的 `ulCars` 字段。历史录制可能没有此字段。

## 仿真定位扰动

`POST /api/launch/start` 的可选布尔字段 `disturb_localization_on_start` 默认关闭。只允许仿真导航、ZLIO 和持续先验后端。调试台为每次兼容的启动分配独立会话，`GET /api/launch/status` 返回 `disturbance_session`。手动入口为同源本机 `POST /api/launch/disturb-localization`，正文仅允许 `{"session":"本次会话名"}`。服务端检查运行中的托管实例并调用该会话专用的 Trigger 服务。过期会话、重入或任意额外参数会被拒绝。

ZLIO 桥接节点检查仿真时钟和后端可信度。扰动绕当前传感器位置施加到共享里程计坐标变换上，预测、点云和后端输入采用同一变换。不会发布额外 TF、修改地图或读取仿真真值。冷却时间为 8 个仿真秒。可在 `/api/live` 的 `disturbance` 最新样本中查看本次请求、实际应用的偏移量、冻结与复核结果。一次超时后应先检查实时回执。

## 路径点

顶部“路径点”有两个页签，与工作台的“开始录制”（回放包）相互独立。

- **录制路径点**：选择所属地图，点击“开始录制”，等提示进入录制后再点选。RViz 的 Fixed Frame 设为 `map`，用 Publish Point（`/clicked_point`，继承上一个 yaw，首点为 0）或 2D Goal Pose（`/goal_pose`，拖动指定朝向）。不要使用 Nav2 Goal，它会直接发起导航。若其他节点也发布 `/goal_pose`，请核对列表并撤销多余点。
- “记录当前位姿”使用实时 `odometry`，必要时经 `map → odom` 变换到地图系；不使用回放光标、雷达原点或世界真值。缺少变换、位姿超时或定位报告不可信时拒绝添加。关闭弹窗或切页停止接收，草稿留在当前页面，刷新会丢失。
- 停止录制后点“保存路径点”。服务端仅创建 `missions/<地图>_waypoints.yaml`，遇重名依次使用 `<地图>_waypoint1.yaml`、`<地图>_waypoint2.yaml` 等，不覆盖已有 `.yaml` / `.yml`。文件采用 `frame_id: map` 和 `waypoints: [{x, y, yaw}, …]`，坐标单位米、航向弧度。保存后只预选新文件，**不自动执行**。
- **跑路径点**：列出 `missions/*.yaml`，默认使用途径点模式，也可以手动切换为逐点模式
（`--pass-through`）调用 `scripts/bringup/start_waypoints.sh --file <绝对路径>`，支持启动/停止和状态显示。文件名按
`<地图>_waypoints.yaml` / `<地图>_waypoint1.yaml` 等规则匹配当前启动地图时自动预选，否则为空并要求手动选择；任务输出追加到 `.nav_debug/waypoints.log`，在终端日志
中显示为“航点任务”。停止导航栈、重新启动导航栈或点击“清理栈”时会一并停止调试台启动的航点任务。
- **管理路径点**：列出当前 `missions/` 中的路径点文件，删除前需要确认。正在运行任务使用的文件会被锁定，服务端也会拒绝路径穿越和符号链接删除。

服务端用 `OPEN_MODE=direct`，不弹终端窗口。启动器输出追加到 `.nav_debug/launch.log`，
各步骤日志在 `.sim_run/logs/`（仿真）、`.real_run/logs/`（实车导航）、`.real_mapping_run/logs/`（实车建图）。
主界面“关键事件”右侧是“终端日志”，会实时读取这些文件，可切换日志来源、自动滚动、复制、下载或清空页面显示
（不清文件）。顶部“清理栈”执行 `kill_nav.sh`、`kill_gzb.sh`、`kill_rviz.sh`，若调试服务托管的实例仍在运行则
先按当前模式安全停止（实车先发零速），不影响调试服务本身。

三个清理脚本通过 `scripts/bringup/stack_processes.py` 按当前用户、工作区和机器人命名空间识别启动进程、子进程及已知残留节点。命名空间由 `ROBOT_NS` 指定，默认 `red_standard_robot1`。没有命名空间的孤立 Gazebo 仅在命令带本工作区路径时按默认机器人处理。可先执行 `scripts/bringup/kill_nav.sh --running` 等只读检查，返回 0 表示存在匹配进程，1 表示没有。仿真预清理失败会取消本次启动。实车停车仍需先走实车安全停止入口。

## 实时 / 回放

右上角“实时 / 回放”切换数据来源。回放模式使用页面内置示例、打开的 `.db3`/`.jsonl`/调试台录制 `.json` 包，或“服务端录制”；
实时模式由服务端按需拉起 `nav_debug/nav_debug_live.py`（在 sourced ROS 工作空间中运行），订阅当前栈的
`map`、`plan`、`plan_smoothed`、`FollowPath/minco_trajectory`、`planning/minco_trajectory`、`odometry`、
`cmd_vel_*`、`FollowPath/diagnostics`、`navigate_to_pose/_action/status`、`backend_node/localization_state`、
`zlio_bridge/matches`、`tf`/`tf_static`、`global_costmap/costmap`、`local_costmap/costmap` 等话题，把地图、轨迹、位姿、速度和关键事件写入 `.nav_debug/live.json` 与
`.nav_debug/live-map.json`。地图和轨迹来自当前运行的栈，终端日志仍是启动器/各步骤的独立日志。
需要 `/opt/ros/<distro>/setup.bash` 和工作空间 `install/setup.bash` 存在；采集器只订阅，不发布 ROS 话题，
退出调试服务时会自动结束。实时视图不再渲染“路径与轨迹”面板，实时运行请看 RViz；页面显示反馈与健康状态、模块状态、关键事件、
终端日志和波形，代价图只用于录制，不写进 `.nav_debug/live.json`。回放仍显示地图/路径/轨迹，并默认开启
全局/局部代价图（含膨胀层）。

### 实时反馈与波形

- 实车 `vx / vy / wz` 取 `chassis_speed`，串口状态按是否启用底盘和最近 500 ms 内是否有反馈判断，不是串口设备自检。仿真优先 `chassis_odometry_gt`，其次仿真轮速 `chassis_speed`、里程计；串口显示“不适用”。卡片注明当前来源和原始速度坐标系，指令不冒充反馈。
- 前端优先显示 `lidar_odometry`，无该流时标注 `odometry`；ZLIO 结合位姿时效、匹配数（少于 30 提示不足）和最近的桥接告警。后端显示 `map → odom` 的平面平移、航向和 `localization_state` 的状态、可信度、冻结信息。没有健康报告时不推断“正常”，静态 TF 不因时间久而误报超时。
- 整机 CPU 为 `/proc/stat` 差分，内存按 `MemTotal - MemAvailable`，约 1 Hz。采集器从 Linux hwmon 读取 CPU 封装温度，多路取最高值。缺失时依次使用 CPU 热区、核心温度或 AMD 控制温度。无法读取时留空。新录制含资源样本，旧包保留原有字段。
- `processes` 以约 1 Hz 记录 `[ms, rows, interval_ms, sample_cost_ms]`。每行是 `[pid, start_ticks, name, cpu_percent_one_core, rss_MiB, threads, main_voluntary_switches, main_involuntary_switches]`。CPU 按进程用户态和内核态累计时间差除以主机单调时间计算，切换次数仅为主线程差分。组长身份失效时跳过该组。实时保留最近 12 帧，录制独立保存。录制时刻 0 可能来自赛前快照，离线统计默认跳过。
- 录制的 `launch` 仅保存地图、模式、模型、定位、规划、控制、决策及仿真开关等白名单字段。启用仿真障碍车时也记录生效的车流与种子。未托管的 ROS 数据使用空对象。不会把会话令牌、先验文件路径或整条命令写入此字段。旧录制可缺少 `launch` 和 `processes`。
- `host` 依次包含 CPU 占用百分比、内存占用百分比、已用 GiB、总 GiB、CPU 摄氏温度、仿真倍速。`resources` 每行在这些字段前加接收时间毫秒。仿真倍速用已有底盘真值时间戳与采集器单调时钟的差分比值估算，取最近 3 秒，至少需要 1 秒连续数据。超过 750 ms 断流或时钟回退后重新累计。实车、旧录制和缺测字段不补零。
- 每张波形可单独滚动、暂停、查看全程、复位。滚轮横向缩放，Shift + 滚轮纵向缩放，拖动暂停并平移；也可使用横、纵加减按钮。冻结只影响当前图，不暂停采集或录制。回放跟随播放光标，独立 CSV / 历史样例使用自己的时钟。
- 回放全局膨胀为紫色，局部为青色；“局部地图范围”独立开关，按原点、朝向、分辨率和宽高绘制虚线框。新录制以最高 5 Hz 单独保存窗口几何，不占栅格预算。没有局部栅格但有轨迹的旧包按默认 MINCO 的 14 × 14 m 示意并标注“估算”，不补造膨胀像素。

## 决策测试台

从 [本机决策页](http://127.0.0.1:8765/?decision) 启动 UL 时，导航配置使用 `behavior_tree=rmul_2027`、`ul_route=bypass|passage`、`ul_sim_referee=true`。`bypass` 全程绕行。`passage` 首次出家绕行，第二次起出家走己方洞，所有回程均绕行。模拟裁判只支持配套 RMUL 仿真，过洞须使用常态洞哨。UC 和 test 沿用各自的行为树。详见[操作和回放](README.md#决策测试台)。

- `POST /api/decision/start-match` 仅接收同源本机请求 `{"session":"本次 ul_session"}`。限当前托管的 UL 仿真裁判处于准备阶段且状态新鲜时使用，重复提交会被拒绝。模拟裁判独立于 Nav2 激活启动。收到 `queued=true` 后以 `simGameStatus` 回传的比赛阶段为准。
- `POST /api/launch/start` 的 `delay_first_match` 默认为 `false`。仅带 UL 仿真裁判的洞哨 ZLIO 持续先验导航可设为 `true`。测试会暂停首次先验匹配，开赛满 10 秒允许前端接管，第 18 秒起恢复配准。可通过 `loc` 序列检查 `INITIALIZING → FRONTEND_FALLBACK → NORMAL`。回退状态沿用后端唯一的 map→odom 发布链。首次修正须在 3 m 内，包含机体和二维导航投影。仿真订阅 `decision_sim/game_status`，实车订阅 `referee/game_status`，均按机器人命名空间解析。
- `POST /api/decision/damage` 只接受同源本机页面。请求体包含本次会话的 `session` 和整数 `amount`（1 至 400）。服务端比对当前托管的仿真会话和实时采集代次，检查比赛阶段、身份和决策时效。成功时的 `queued` 表示已交给模拟裁判，实际血量以回传为准。该操作不写下位机或真实裁判话题。
- 新录制包含 `decision/status`、`decision/tree`、身份与裁判字段。v2.0 在决策状态内记录整程 `waypoints`，在 `nav` 序列中按状态或目标变化记录时间、状态码、动作名和 UUID。v2.1 的 UL 决策增加本程次数 `sortie` 和当前路线 `active_route`，`route` 仍表示启动策略。旧录制仍可读，缺失的字段留空。带五车的 UL 仿真会在停止录制时附加对应的动态车轨迹和接触事件，请先停止录制再结束仿真。回放页的补血记录和本帧链接均为只读操作。
- `?decision=<录制 ID>&ms=<毫秒>` 可直接打开保存在该服务器上的录制。仅本地导入的文件没有服务器链接。

## 实时录制与调试台回放包

实时视图顶部“开始录制”由服务端向同一个实时采集器写入录制控制，停止后生成一份调试台自有的回放包；这不是
`ros2 bag`，页面也不会向机器人发布任何数据。录制内容就是实时视图已经解码的那套数据：地图、各级路径、
MINCO 轨迹、位姿/速度、定位与导航状态、诊断、关键事件，以及全局/局部代价图（含膨胀层）；
不包含终端日志、原始 ROS 话题消息、点云原始消息等。
停止录制后页面自动切到“回放”并载入该包；包尚未保存时，回放区顶部显示“保存到服务端 / 丢弃”提示条。

- 未保存录制保存在 `.nav_debug/recordings/pending/`，保存后移动到 `.nav_debug/recordings/saved/`；每份录制有
  `<id>.json` 回放包和 `<id>.meta.json` 元数据。元数据包含 `id`、标题、模式、起止时间、时长、大小、行数、
  是否截断等。保存操作只移动文件并更新元数据，不会重新采集。
- 未保存录制也会出现在“回放包管理 → 服务端录制”，可以打开、保存或丢弃。已保存录制提供“下载”和“删除”。确认删除后同时移除该包和元数据，无法恢复。下载得到的
  `.json` 可以在另一台机器上通过“打开回放包”重新导入。服务端录制不占页面“最多 4 个本地包”的名额。
- 录制开始时先保存当前画面的地图、最新路径、全局/局部代价图和每个数据流的最新一条样本，保证回放开头就有
  上下文；之后持续追加新样本、路径更新、地图/代价图更新和关键事件。代价图在录制期间限频约 1 Hz，内容不变时
  不重复写入。代价图和地图共用 12 MB 栅格预算，用量达到 4 MB 后仅局部代价图改为每 6 秒最多一帧。
  路径点达到 20 万后，局部轨迹和 MPC 预测分别限至 10 Hz。决策、过洞状态和全局路径的采样不变。录制时间轴从“开始录制”时刻起算，与本次实时会话已经运行了
  多久无关。已有的旧录制没有代价图数据，新录制才会包含膨胀层；ROS bag 导入只要录有
  `/global_costmap/costmap` 或 `/local_costmap/costmap` 也会在回放中默认显示。
- 单包限制为 350,000 行数据、600,000 个路径点、12 MB 栅格（地图与代价图合计）；超过后对应类别不再追加，元数据标记
  `truncated`，页面显示“数据已截断”。没有录到任何数据时服务端会拒绝停止并删除空包。停止按钮是主要入口；
  调试服务正常退出时也会尝试先结束正在进行的录制。服务端重启后，已保存录制仍可通过“服务端录制”列表打开，
  没有点保存的临时录制仍保留在 `pending/`，可以继续保存或手动丢弃。

相关本机接口：`GET /api/version`（程序版本）、`GET /api/live`（实时快照）、`GET /api/live/map`（地图栅格，决策页按地图版本读取）、`POST /api/launch/cleanup`（一键清理栈）；实时接口只在浏览器进入“实时”视图时由页面轮询。航点接口为 `GET /api/waypoints/options`、`GET /api/waypoints/capture?action=start|poll|pose|stop`、`POST /api/waypoints/save`（`{"map":"地图名","points":[[x,y,yaw]]}`）、`POST /api/waypoints/delete`（`{"file":"文件名"}`）、`GET /api/waypoints/status`、`POST /api/waypoints/start`、`POST /api/waypoints/stop`；启动选项里的 PCD/先验包清单位于 `GET /api/launch/options` 的 `pcds`、`pcd_defaults`、`zloc_maps`、`zloc_defaults` 字段。录制接口为 `GET /api/record/status`、`POST /api/record/start`、`POST /api/record/stop`、`GET /api/recordings`、`GET /api/recordings/data?id=...`、`GET /api/recordings/download?id=...`、`POST /api/recordings/save`、`POST /api/recordings/discard`、`POST /api/recordings/delete`。保存、丢弃和删除的请求体均为 `{"id":"..."}`。丢弃只处理待保存录制，删除只处理已保存录制，两者要求本机同源请求。录制中、文件缺失、元数据标识不匹配或软链接均拒绝删除。下载只允许已保存录制。


### 仿真建图键盘控制接口

调试台只在自身托管的 `mode=sim, task=mapping` 任务运行时允许键盘控制。
打开控制窗时调用 `POST /api/teleop/start` 启动受限的 `scripts/manual/teleop_wasd.py`。
请求体 `{"frame":"world"}` 固定场地方向（网页默认），`{"frame":"body"}` 跟随车头（省略参数时的接口默认值）。
启动时最多等待 8 秒，确认两路速度都有订阅者；场地模式还要收到 `chassis_odometry_gt` 的航向，
仅用于把遥控速度转到车体系，不替代建图里程计或 TF。切换参考系须先停止再启动。

用 `POST /api/teleop/speed` 传入 `{"speed":1}` 在线切换 0.5、1、2 m/s 档位，不改变转速。
用 `POST /api/teleop/key` 发送状态事件：按下用大写 `W/S/A/D/Q/E`，松开分别用
`1/2/3/4/5/6`，空格是立即停车；`POST /api/teleop/heartbeat` 续期按住键时的 1 秒
看门狗，`POST /api/teleop/stop` 立即停车并退出控制进程。浏览器方向键映射为 WASD。平移发布到
`/red_standard_robot1/cmd_vel_nav`，自转发布到 `/red_standard_robot1/rotation_cmd`，
不直接写 mux 独占的 `cmd_vel_sim`。浮窗和独立窗口共用同一控制进程，失焦时发送空格清零，回焦后需重新按键。关闭控制窗、关闭调试台、停止仿真/清理栈时控制进程会被停止。

### 仿真建图导出接口

`POST /api/mapping/save` 只接受调试台当前托管的仿真建图会话，请求体为
`{"name":"地图名","session":"mapping-...","map":true,"pcd":true}`。
`name` 支持中文、字母、数字、下划线和短横线，服务端不会覆盖已有同名结果。
`map:true` 保存当前 `/map` 快照为 `maps/<名字>/<名字>.yaml` 与 `.pgm`，建图可以继续。
`pcd:true` 会先安全停止建图，等待前端正常退出并校验完整的 binary PCD，再保存为
`maps/pcd/<名字>.pcd`。Point-LIO 和 ZLIO 都支持此出口。调试台的“保存地图 / PCD”按钮会自动传入会话标识，避免保存上一场任务的数据。正常停止后在启动下一任务或重启服务前也可以补存。返回的 `files` 是实际已发布的文件，若 PCD 保存失败，`warning` 会说明原因，已写入的栅格保留。

### Point-LIO → ZLIO 先验转换

`GET /api/launch/options` 额外返回 `point_lio_sources`，其中只包含可配对的同名二维地图和 Point-LIO 原始 binary PCD。`POST /api/mapping/prior` 请求体为：

```json
{"name":"地图名","output":"先验包名","mode":"sim","robot_model":"legacy","dongshao_mode":"normal"}
```

服务端只调用仓库内固定的三个转换工具，不接受浏览器传入路径或 shell 命令；中间文件放在 `maps/pcd` 临时目录，检查关键帧、局部点云、Scan Context 描述子和描述子高度后才原子发布到 `maps/pcd/map_bundles/<先验包名>`。同名包不会覆盖，转换失败会保留原始 PCD/地图。仿真保存接口的 `prior:true` 是同一流程的快捷入口，要求 `map:true`、`pcd:true` 且建图前端为 Point-LIO。
