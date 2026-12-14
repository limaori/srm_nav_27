# 227to219_1125 实车验证保存点（2026-12-03）

6 次往复、12 航段全部成功；从前进末端先返回起点，再前进，共重复6次。
起点 `(0.40, -0.03)`，前进末端 `(-6.131, 22.871)`，最终停在前进末端并通过 mux stop_all 保持零速。

- [完整实测报告](report.md)
- [路线对比图](route_comparison.png)、[逐次对比](six_roundtrips.png)、[转角放大](corner_closeup.png)
- 原始结果：results.json、metrics.csv、corner_metrics.json。
- 测试、记录与分析脚本：run_mission.py、analyze.py、report.py。

## 版本边界

基础提交为 `592e6c302b079d89525dadb7c87338ebb4413084`。本次提交完整保存当时 checkout 中的10个已有修改文件，以及本次测试资料，不合并较新的远端综合优化分支。

**源码快照不等于全部源码修改已通过实车验证。** 实测运行的是 `/home/srm/nav_ws/install` 中已编译产物：
`build/srm27_minco_pipeline/libsrm27_minco_pipeline.so` 修改时间为 2026-12-03 11:49:22 +0800，
而当前 `local_path.cpp` 修改时间为12:42:40。这份居中逻辑改动晚于编译库，本次没有重新编译、也不能声称测试覆盖了它。
本机另存已安装 ELF、配置、完整先验地图包及哈希清单，保留实际运行版本；二进制与大地图不提交Git。

本机快照目录：`/home/srm/srm_nav_27_data/snapshots/real-nav-227to219-6roundtrips-20261203/`：

- `tested-runtime-and-prior-map.tar.gz`：跟随安装软链接读取的已编译产物/配置，以及完整先验地图包。
- `runtime_manifest.json`：文件路径、大小、SHA-256与二进制时间信息。
- `raw-test-data.tar.gz`：原始10Hz姿态/速度/净空与路径/诊断记录。

该归档只用于同机ROS Humble环境的版本留存，系统ROS/PCL/GTSAM等依赖仍来自本机，不能当作跨机器独立安装包。

## 实际启动经过与复现约束

原始请求：

```bash
./scripts/bringup/start_real_nav.sh -m 227to219_1125 \
  --lio --lio-frontend zlio --zloc-backend --zloc-prior --zloc-loop \
  --yastar-planner --test-behavior \
  --zloc-map /home/srm/nav_ws/maps/227to219_1125/227to219_1125
```

地图包位于地图同名子目录，而非脚本默认 `maps/pcd/map_bundles`，因此必须显式传 `--zloc-map`。
原始全局初始化落入相似走廊，随后进入LOST。先保持零速，暂停测试行为树，并用起点局部点云匹配恢复初始化。

最终有效配置已完整记录在 `tested_backend_params.yaml`：先验和回环开启，startup_hint为 `(0.07, 0.07, -23.5°)`，高度0.2966m。
**该航向提示只适用于当时已经初始化的那一代LIO出生坐标系。** 完整重启前端后必须在车静止时重新核对/求解提示，不能盲目套用这个数。
测试成功时保留了原有前端，只重启后端：

```bash
source /home/srm/nav_ws/install/setup.bash
source /home/srm/nav_ws/scripts/lib/srm_lib_path_guard.sh
ros2 run srm27_zlocalization_backend srm27_zlocalization_backend_node \
  --ros-args -r __node:=backend_node \
  --params-file /home/srm/nav_ws/.tmp_roslog/zloc_live_start_params.yaml \
  -p use_sim_time:=false -r /tf:=tf -r /tf_static:=tf_static
```

定位持续NORMAL后，启动 `test_spin_speed` 并调用 `/srm_cmd_mux/resume_all`。
`run_mission.py` 会实际驱动车辆完成12段测试，只能在已经确认的上述起末端和运行环境下主动执行；完成或异常后调用stop_all。

## 已观察到的不足

前进方向主转角有横向摆动/反复修正，回程更顺；没有触发中途低速停顿≥0.5秒或纵向回退>0.3米阈值。
起点附近有3个行进采样点估计车身净空小于15cm，最小12.3cm。定位全程NORMAL。
没有外部真值，图中的融合定位和固定对齐LIO轨迹都是估计；最新TF读取未严格时间同步，不能将两路差异峰值作为定位精度。
