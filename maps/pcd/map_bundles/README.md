# 2027 官方仿真先验地图包

UC 和 UL 由同名全量地图系点云生成，保留地面、平台和斜坡。场地标定的地面基准为
`z=0`，UC 出生平台高约 0.209 m。建包的名义高度从 COS 车模的 MID-360 IMU 原点读取，
为 0.208768 m。传感器点云转换另用光学中心相对 IMU 的 0.03 m 外参。
建包先按 0.15 m 体素采样，再按车模雷达的 600×48 角度网格保留每个方向的首回波，
使虚拟关键帧覆盖可见表面。

构建定位后端并加载依赖后，在工作区根目录执行以下命令重建两包。覆盖现有目录时使用 `--force`。

```bash
./scripts/mapping/build_zloc_map_bundle.sh --simulation --name rmuc_2027 \
  --x-min 0 --x-max 28 --y-min 0 --y-max 16
./scripts/mapping/build_zloc_map_bundle.sh --simulation --name rmul_2027 \
  --x-min 0 --x-max 12.6 --y-min 0 --y-max 8.6
```

地图包随 Gazebo 包安装。官方配套场景自动选择同名包，自定义场景可使用
`--lio --zloc-backend --zloc-prior --zloc-map /绝对路径`。

更改雷达安装位置、视场、量程或车模后，按新装配配置重建地图包。
