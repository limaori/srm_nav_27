# SRM 27 · 导航调试台 v1.0 正式版

## 启动

从仓库根目录运行：

```bash
./nav_debug/start_nav_debug.sh
```

打开 `http://127.0.0.1:8765/`。启动调试台不会自动启动车辆或仿真。实时采集需要已构建的 ROS 2 工作空间，保存路径点需要 PyYAML。实车/仿真启动选项、路径点、录制和接口见 [服务端手册](SERVER.md)。

在“启动选项 → 模式与地图”选择**老哨兵**（默认）或 **COS 哨兵**，导航、建图均生效。导航默认开启 ZLIO 前端和 Z-Localization 后端，先验约束需另选匹配的地图包。Gazebo GUI 默认仅在仿真中开启。切换车模请先停止当前实例。

只做离线回放时，直接用浏览器打开 [web/index.html](web/index.html)，不需要 Node、ROS 或 HTTP 服务。拷到其他电脑时请保留整个 `web/` 目录。浏览器需支持 WebAssembly、Web Worker、DecompressionStream。

## 文件位置

| 位置（相对仓库根目录） | 用途 |
| --- | --- |
| `nav_debug/` | 启动脚本、HTTP 服务、ROS 采集器、版本和测试 |
| `nav_debug/web/` | 可离线使用的完整前端，含示例、图片与 sql.js |
| `missions/` | 路径点 YAML，保留现有命名和保存位置 |
| `.nav_debug/recordings/pending/`、`.nav_debug/recordings/saved/` | 待保存及已保存的回放包和元数据，仅在本机保留 |
| `.nav_debug/` | 运行快照、控制文件、日志，不进入 Git |

升级不需要搬迁已有数据。下载的 `srm27_nav_debug_*.json` 是回放副本；重命名的回放请放到已忽略的 `replays/`，或仓库外的 `~/srm_nav_27_data/`。软件版本 v1.0 与回放包格式版本 `1` 相互独立。

## 使用说明

- **仿真 → 走廊转弯** 默认停在 10.900 s。滚轮缩放、拖拽平移；点图例切换图层。三级路径颜色和米制宽度取自 `src/bringup/srm27_nav_bringup/rviz/nav2_default_view.rviz`：`plan` 红 0.03，`plan_smoothed` 金黄 0.06，`FollowPath/minco_trajectory` 蓝 0.10。远景保留 1.5、3、5 px 最小线宽；路径完全重合时可单独隐藏上层。`planning/minco_trajectory` 仅在没有可视化 Path 时回退使用。
- 回放全局/局部膨胀分别使用紫/青色；虚线框“局部地图范围”按栅格和 TF 还原。旧包缺少局部地图时，按默认 MINCO 的 14 × 14 m 标“估算”，不补画膨胀。
- 波形支持单图滚动、暂停、全程、复位；滚轮横向缩放，Shift + 滚轮纵向缩放，拖动平移。暂停不影响其他图和录制。
- 点模块查看当前帧、接收间隔、近 2 s 样本率、曲线和诊断字段。接收率不等于控制频率。点右侧事件、速度曲线或拖动底部进度条进行定位。工具页的当前包曲线也可跳转。实车包缺失某级路径时不做插值补画。
- **打开回放包** 支持单机器人 ROS 2 SQLite3 `.db3`（小端 CDR）、`tests/simulation/stress_grid_navigation.py` 的 `.jsonl` / `.jsonl.gz`，以及调试台保存的 `.json` 录制包，可选多个文件作为独立记录。本地文件每文件 ≤128 MiB、JSONL 解压后 ≤64 MiB，最多 4 个外部包；刷新页面即清除。未支持 MCAP、ROS 1、分卷合并与全量 TF 树。仅按支持的话题和消息类型解码；大包建议先裁剪时段。栅格保留上限 12 MB，页面会提示截断。点云只读点数。“服务端录制”列表中的包单独列出，不占这 4 个本地包名额。
- **实时录制** 在“实时”视图点“开始录制”/“停止录制”。停止后自动切到回放并载入刚录的包；未保存的录制会显示保存到服务端/丢弃提示条，保存后可下载，也会出现在“服务端录制”列表里。录制的是实时视图已经解码的地图、路径、轨迹、位姿/速度、诊断、事件和全局/局部代价图，不包含终端日志或原始 ROS 消息，不是 `ros2 bag`。单包达到 350k 行、600k 路径点或 12 MB 栅格（地图与代价图合计）后后续数据不再写入并标记“已截断”。
- **实时视图** 不再显示“路径与轨迹”面板（地图/路径画布、图例和图层设置均不加载），实时跑请看 RViz；页面显示 vx/vy/wz、CPU/内存、前端位姿、后端修正、健康和串口反馈。实车速度取底盘反馈，仿真优先真值，不将仿真轮速判断为串口在线。回放仍显示地图、路径与轨迹，并默认开启全局/局部代价图（含膨胀层）。代价图来自 `/global_costmap/costmap` 和 `/local_costmap/costmap`；旧的实时录制没有这两类数据，新的实时录制会采集；ROS bag 中有最终 costmap 时也会显示。
- `.db3` 用包接收时间，导入遥测用 `sim`，内置验收段以首次发目标为零点。叠图使用二维 `map → odom`（静态或最近已收动态变换）。仅当场地和坐标一致时比较两包。路径画的是采样折线，箭头表示位姿朝向而非速度方向。内置走廊包的局部路径、参考输入和预测按约 1/3 抽样，导入原包不进行该抽样。
- **工具 CSV 查看** 可直接打开 `debug_tools` 输出，按列画图、按来源分组；与当前回放时钟独立。速度为源话题，不复算串口报文。工具页按「定位前端、定位后端、规划前端、规划后端、控制器、地图、系统性能」分类；左侧使用一级分类 + 二级可展开工具，不把所有入口平铺；定位页面同时展示 X/Y/Z 与航向、分轴曲线和误差，缺失 Z 会明确显示未录制；展示离线分析，不运行原脚本的主动探测、在线采集或控制功能。实时资源按采集主机整机占用统计；仅独立历史样例使用 16 逻辑核、15 GiB 换算。

## 数据和依赖

`examples.js` 是演示数据快照，原包不随页面分发。内置 `v6_default`、`v0_baseline` 来自 `.diag_tmp/ab2/bags/`，实车段为 `.tmp_bags/real_zloc_1127_172451_clean`，均使用 `227to219_1125` 底图。其余三段来自 `.cache/nav-accept/{smoke2/gap1,smoke/first,topic50/seed1}`；性能表取该次验收的 `report.json`。独立分析样例为 `topic50/resources.jsonl`、`backend_tilt_live_events.csv`、`gimbal_cloud_20261124_005740/analysis/pairs.csv`、`227to219_1125` 的 Scan Context 距离抽样；不代表当前导入包。点云示例图引用仓库 `web/example_gimbal_cloud_overlay.png`。

`web/vendor/` 为 npm `sql.js@1.13.0` 的 `dist/sql-wasm.js` 与 `dist/sql-wasm.wasm`（后者按 Base64 存为 `wasm.js` 以支持 file://）。许可证见 `web/vendor/sql.js-LICENSE.txt`。其余手写源码：`bag.js` 读包，`app.js` 管理回放及地图，`tools.js` 模块详情及工具，`ui.css` 布局样式。

## 验证

```bash
# 仓库根目录；未加载 ROS 时仅跳过采集器相关用例
python3 nav_debug/test_nav_debug.py -v
```

旧的 `debug_tools/start_nav_debug.sh`、`debug_tools/nav_debug_server.py` 和 `docs/design/nav-debug.html` 仍可使用。若已有旧版服务托管导航任务，请先正常结束任务，再退出旧服务并从新入口启动。
