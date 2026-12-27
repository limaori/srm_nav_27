# 洞哨 STEP 转 URDF 与模型预览

## 交付范围

输入文件为 `/home/srm/哨兵模型/哨兵v1.3重制版1.STEP`。
输出保存在 `src/simulation/srm27_robot_description/` 内。

| 文件 | 用途 |
| --- | --- |
| `urdf/srm27_sentry_dong.urdf.xacro` | 可展开的洞哨关节树，支持活动轮组与可选估算惯性 |
| `urdf/srm27_sentry_dong.urdf` | 默认参数展开后的 URDF，可直接供 URDF 工具读取 |
| `config/srm27_sentry_dong_geometry.yaml` | STEP 提取的安装位姿、各连杆网格、预览参数 |
| `config/srm27_sentry_dong_modes.yaml` | 用户截图对应的常态、过洞姿态和模式约束 |
| `meshes/sentry/dong/*.stl` | 米制网格，坐标已转换到各连杆的局部坐标系 |
| `meshes/sentry/dong/manifest.json` | STEP SHA-256、部件路径、网格统计、坐标转换和零位连杆位姿 |
| `launch/dongshao_display.launch.py` | 独立的 RViz 和关节滑块预览 |
| `rviz/dongshao.rviz` | 模型、地面网格和可选 TF 显示配置 |

没有修改 legacy/COS 的几何参数，没有将洞哨接入现有 Gazebo 导航执行端。
当前交付用于模型查看、关节运动和安装关系核对。Gazebo 控制插件、实车关节反馈、动态净空和导航包络更新仍需后续接入。

![洞哨常态与过洞姿态](images/dongshao_urdf_preview.png)

图中为 2026 年 12 月 17 日的旧姿态。过洞预设已按 12 月 20 日截图更新，以下表和 RViz 预览为准。图示仅用于运动学与外观检查，
未验证自碰撞、线缆约束、过洞净空和实车控制。

## 两种工作模式

| 项目 | 常态 normal | 过洞 passage |
| --- | --- | --- |
| 大 yaw 截图角度 | `0.000 rad` | `-0.153 rad` |
| 小 yaw | 初始 `0.000 rad`，可调 | 保持 `0.000 rad`，锁定 |
| 大 pitch 保持角度 | `-1.299 rad` | `0.178 rad` |
| 小 pitch 保持角度 | `1.265 rad` | `-0.178 rad` |
| 大 yaw 运动条件 | 可连续旋转 | 范围受限，实际上下限待测 |
| 两级 pitch | 到位后保持 | 到位后保持 |

URDF 中两级 pitch 保留独立 `revolute` 关节，切换模式时两轴均可运动。
常态和过洞预览通过 joint_state_publisher 的零系数依赖参数保持 pitch 角度，
URDF 中没有添加 mimic 关系，也没有把物理关节改为 fixed。
小 yaw 在 URDF 中保留活动关节。常态和自由调节模式可调，过洞模式保持零角并隐藏滑块。
预览发布器会屏蔽外部预览命令对锁定小 yaw 的改写。

过洞截图的 `-0.153 rad` 仅记录当前朝向，无法据此确定机械上下限。
未给出上下限时，过洞预览暂时保持该角度并隐藏大 yaw 滑块，启动日志会提示此项限制。
这个预览处理没有定义实车大 yaw 锁死行为，通用 URDF 的大 yaw 仍保留 continuous。
实际测得上下限后，可通过 `passage_yaw_lower` 与 `passage_yaw_upper` 参数传入，
或填写模式 YAML 的 `big_yaw_limits_rad`，格式为两个弧度值组成的列表。
预览随后将大 yaw 展开为带相应限位的 revolute 关节并显示滑块。
这些参数仅作用于模型预览，不是电机限位或安全控制器。

## 查看模型

本次已只构建机器人描述包。以下命令启动常态预览。

```bash
cd /home/srm/srm_nav_27
source install/setup.bash
ros2 launch srm27_robot_description dongshao_display.launch.py mode:=normal
```

启动一个 RViz 窗口和一个 Joint State Publisher 滑块窗口，数值单位为弧度。
常态显示大 yaw 和小 yaw 滑块，两个 pitch 保持上表角度。

关闭当前启动终端中的预览后，可启动过洞姿态。

```bash
ros2 launch srm27_robot_description dongshao_display.launch.py mode:=passage
```

没有设置过洞大 yaw 上下限时，四个关节均保持姿态，滑块窗口不显示活动关节。
设置实际大 yaw 上下限后，过洞模式仅显示大 yaw 滑块，小 yaw 和两级 pitch 继续保持。
查看和手动调整两级 pitch 的切换过程，可启动自由调节模式。

```bash
ros2 launch srm27_robot_description dongshao_display.launch.py mode:=cad
```

自由调节模式从 STEP 零位开始，四个云台关节均显示滑块。
Center 恢复当前模式的初始角度，normal/passage 中保持的关节不会被 Randomize 或外部预览命令改写。
小 yaw 的模式锁定由洞哨专用发布器实现，该发布器复用标准关节滑块界面。
关闭 RViz 或滑块窗口会结束整套预览，也可在启动终端按 `Ctrl+C`。
确认退出后再切换模式，避免重复启动。

RViz 默认固定坐标系为 `base_link`，模型默认显示 visual。
勾选 `Frames` 可以查看坐标轴。展开 `Dongshao` 可分别切换 Visual Enabled 与 Collision Enabled。
碰撞体是每个刚性分组的凸包，局部凹槽可能被填平。
轮组默认固定，四个轮组的网格、原点和轮轴方向均保留。

只发布模型和关节状态时，可以关闭两个图形界面。

```bash
ros2 launch srm27_robot_description dongshao_display.launch.py mode:=normal gui:=false rviz:=false
```

模型预览的 `/tf`、`/tf_static`、`/joint_states` 和 `/robot_description`
分别位于 `/dongshao_preview/` 命名空间，RViz 已配置对应的话题。
预览不会向底盘串口、云台电机或导航执行话题发送命令。

自由调节模式运行时，可向专用预览话题发送四个关节的过洞角度，滑块和模型会同步更新。
该命令没有轨迹规划和碰撞检查，不能直接用于实车。

```bash
ros2 topic pub --once /dongshao_preview/joint_commands sensor_msgs/msg/JointState \
  '{name: [gimbal_yaw_joint, small_yaw_joint, big_pitch_joint, small_pitch_joint], position: [-0.153, 0.0, 0.178, -0.178]}'
```

## 飞出板件的修正

用户截图中的板件对应 STEP 实例 `[2, 113]`，名称为“打印件-c板安装版”。
它与 `[2, 120]`“碳纤-末端连接板 251V1.01”贴合。
最初分组时误归入 `gimbal_yaw`，导致头部俯仰后板件停在原处，与头部分离。
现在已归入 `small_pitch`，重新生成其所在组的 visual、collision、manifest、几何配置和 URDF。
板件随两级 pitch 和两个 yaw 一起运动，与末端连接板保持相对位姿。
增加了实例归属回归检查，防止重新导出时退回错误分组。

## 坐标与关节约定

预览的物理关节树如下。

```text
base_link
├── wheel_front_left / wheel_front_right / wheel_rear_left / wheel_rear_right
└── gimbal_yaw                 大 yaw
    ├── livox_frame            雷达安装基准
    ├── camera_aux_left_link   侧向相机
    ├── camera_aux_right_link  侧向相机
    └── small_yaw              小 yaw
        └── big_pitch          大 pitch
            └── small_pitch    小 pitch 和末端结构
                └── camera_link
                    └── camera_optical_frame
```

`base_link` 沿用 COS 的车体方向约定，`+X` 对应 STEP 的 `-Z`，`+Y` 对应 STEP 的
`+X`，`+Z` 对应 STEP 的 `-Y`。STEP 毫米转换为米，然后把保留轮组的最低点平移到地面。
这只是这份 CAD 的轴向映射，实车车头和电控轴向仍应联合核对。

大 yaw 原点取 RA9008 轴承中面，离地约 `0.084999 m`。
大 yaw 的零位朝向按本装配的 pitch 平面选择，相对底盘绕 Z 偏转约 `1.041488 rad`。
小 yaw 在大 yaw 系内约为 `[0.115, 0, 0.054] m`。
两条 pitch 轴由轴承圆柱面确定，局部关节轴均为 `+Y`。
它们没有被强制移到同一原点。小 pitch 相对大 pitch 的轴间位移约为
`[0.136084, 0, 0.056899] m`。

所有关节零位都表示 STEP 提供的装配姿态，尚未标定电机编码器零点和正负号。
STEP AP203 没有提供可直接转换的机械约束链，零件的刚性分组和连接顺序依据轴承轴线、安装位置与用户说明推定。
特别是夹板、轴承内外圈及转接件的随动归属，应在接入真机前与机械装配核对。

`livox_frame` 的父节点固定为 `gimbal_yaw`。雷达装配有约 22.5° 倾斜，已保留安装旋转。
雷达 frame 使用 CAD 外壳基准和外壳轴向，不声称已经得到 Livox 驱动测量原点或内置 IMU 原点。
没有凭空添加零外参的雷达 IMU frame。

相机的 body frame 使用 X 前、Y 左、Z 上，optical frame 使用 Z 前、X 右、Y 下。
相机外壳模型原点用于安装基准，主点、光心、相机到 IMU 外参仍需标定。
三台相机的外观和安装 frame 均保留。

项目当前 fakeyaw 链路以 `odom → gimbal_yaw` 作为定位锚点，并使用专门的导航参考系和速度变换。
这里采用 `base_link` 为根的模型预览树。接入现有导航时，需要沿用项目处理反向 yaw 关节与 TF 发布权的机制，
不能额外发布一个同名、不同父节点的 `gimbal_yaw`。

## 外观与近似范围

保留方管车架、装甲与防撞结构、轮组护板、悬挂支架、全向轮轮毂与滚子、
大 yaw 转盘、两级 pitch 连接板、相机防护与雷达支架。碳板、金属、打印件、轮组、装甲和传感器分色。

省略独立螺栓、螺母、滚子销和多数电控内部结构。
电机、电池、灯条、测速模块等细节密集的外购件，用该零件自身 CAD 外形的凸包表示。
这些替代项在 manifest 的部件记录中标为 `convex_component_envelope`。
其余部件保留 CAD 表面并逐零件减面，避免跨零件焊接导致接触面畸变。

当前生成 40 份 STL，包含 13 份刚体碰撞网格，总计约 13 MB。
使用米制网格前，减面过程临时放大到毫米量级以改善数值尺度。

小 yaw 的 ±180°、两级 pitch 的 ±90° 是方便滑块查看的占位范围。
关节 effort、velocity 也是预览占位值，不表示电机性能或机械可达范围。
质量仅给出估算值，默认 URDF 不输出估算惯性，避免将其误用为物理参数。
需要检查估算惯性与活动轮组版本时，可以另行展开。

```bash
xacro src/simulation/srm27_robot_description/urdf/srm27_sentry_dong.urdf.xacro \
  wheel_joint_type:=continuous include_estimated_inertials:=true \
  > /tmp/srm27_sentry_dong_estimated.urdf
```

这些估算不构成已经调好的 Gazebo 动力学模型。

## 验证与重新导出

离线回归包括单根关节树、STEP 零位复现、两个 pitch 独立性、雷达随动、相机 optical 轴向、
STL 有效性、零件无重复归属、展开 URDF 一致性、可选惯性和轮组活动版本、板件随动归属、
模式角度保持和过洞 yaw 参数校验，共 11 项测试。

```bash
source install/setup.bash
python3 tests/simulation/test_dongshao_description.py
check_urdf src/simulation/srm27_robot_description/urdf/srm27_sentry_dong.urdf
```

已在实际 ROS 节点上检验两级 pitch、小 yaw 不改变雷达位姿，大 yaw 会改变雷达位姿，所有相关关节均能移动头部。
运行以下检查会向预览话题发送关节角，结束时恢复开始检查前的姿态。
自由调节模式检查独立关节及常态到过洞的插值采样，常态和过洞检查 pitch 保持及 yaw 行为。
需要先启动与检查参数一致的预览，每次只启动一套。

```bash
python3 tests/simulation/check_dongshao_live.py --mode cad
# 常态或过洞预览分别使用 --mode normal 或 --mode passage
```

重新导出使用 `scripts/modeling/export_dongshao_meshes.py`，需要 OCP、fast-simplification、NumPy、SciPy、PyYAML 和 xacro。
本次使用 Python 3.10，`cadquery-ocp-novtk==7.8.1.1.post1` 和 `fast-simplification==0.2.0`。
若本机未提供 CAD 依赖，可放在仓库缓存目录，保留 ROS 已配置的 PYTHONPATH。

```bash
python3 -m pip install --no-deps --target .cache/dongshao_cad_python \
  cadquery-ocp-novtk==7.8.1.1.post1 fast-simplification==0.2.0
source install/setup.bash
PYTHONPATH="$PWD/.cache/dongshao_cad_python:$PYTHONPATH" \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  python3 scripts/modeling/export_dongshao_meshes.py \
  '/home/srm/哨兵模型/哨兵v1.3重制版1.STEP'
```

脚本依据 STEP 哈希复用 `.cache/dongshao_cad/` 的 BREP 缓存，顺序进行网格化与减面。
重新导出会同时更新几何 YAML、网格、manifest 和默认 URDF。
当 STEP 版本变化时，应重新检查部件选择与随动归属，脚本的名称检查不能代替机械装配复核。

若修改文件后需要更新安装目录，只构建描述包。

```bash
JOBS=2 PKG_WORKERS=1 ./scripts/build/build_safe.sh --packages-select srm27_robot_description
source install/setup.bash
```

本机的图形滑块依赖已补到现有用户级 ROS 目录 `~/.local/aptroot`，未修改系统 Python。
移到别的 ROS 环境时，需要提供 `joint_state_publisher_gui`、`joint_state_publisher`、`robot_state_publisher`、`rviz2` 和 `xacro`。
