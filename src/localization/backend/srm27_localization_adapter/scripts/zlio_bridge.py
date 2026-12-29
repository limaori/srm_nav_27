#!/usr/bin/env python3
# Copyright 2026 SRM
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""ZLIO 前端 → 本仓库定位契约的桥接节点（`loam_interface` 的 ZLIO 版本）。

它是 `docs/仿真LIO前端替换Z-LIO实施方案(ai).md` §4 里"唯一的新代码"：方案把定位链拆成
四层，ZLIO 只能替第 ① 层（激光惯性里程计），本节点负责第 ② 层（坐标系改写）。

为什么要单独一个节点，而不是 remap 一下 `loam_interface`
=========================================================
`loam_interface` 的点云通路假设"点云已经在 LIO 世界系里"：

    tf2::Transform tf_odom_to_camera_init = tf_odom_to_lidar_odom_;   // 静态 T_base←lidar
    pcl_ros::transformPointCloud(odom_frame_, tf_odom_to_camera_init, *msg, *out);

它对点云只左乘**一个静态安装变换**（语义：点云本来在世界系，我只把世界系的朝向改成底盘
朝向）。而 ZLIO 的 `FrontendFrame.cloud` 是**局部 IMU 系**（去畸变到后验时刻的
`odometry.child_frame_id`），必须左乘**当时的位姿**。硬接的后果是点云只被旋转了安装角、
平移完全丢失 —— 地形图与避障全错，而且没有任何节点会报错。所以只能新写。

本节点做的事（数学定义，与方案 §4.2 一致）
==========================================
设 ZLIO 给出的原始位姿 `R_k = T_zlodom←lidar`（`frame.odometry.pose`），**首帧**的
安装外参 `M = TF(base_frame ← lidar_frame)`（此时云台被 gimbal_spin_gate 锁在零位），
以及首帧的 ZLIO 位姿 `R_0`：

    T_off           = M · R_0⁻¹           # ★ 必须抵消 R_0，见下
    T_odom←lidar(k) = T_off · R_k
    cloud_odom      = do_transform_cloud(frame.cloud, T_odom←lidar(k))
    lidar_odometry  = { frame_id: odom, child_frame_id: lidar_frame, pose: T_odom←lidar(k) }

**为什么必须乘 `R_0⁻¹`（2026-11-05 修正：迁移引入的 bug）**：契约要求"首帧的 odom 位姿 ==
安装外参"（odom 的原点/轴向 = 出生时的 `base_link`），即 `T_off · R_0 = M`，故
`T_off = M · R_0⁻¹`。少乘这个逆，等价于假设 `R_0 ≈ 单位阵`：

* Point-LIO 的世界系按定义就是首帧机体系，`R_0 ≈ I`，所以 `loam_interface` 那样写没问题；
* **ZLIO 不是**：`src/localization/frontend/frontend/src/initialization.cpp` 的 `alignGravity()` 把世界系旋转到重力
  朝 -Z（`state.rotation = rotation * state.rotation`），于是 `R_0` 就是那次"扶正"旋转。
  仿真雷达装了 30° roll，`R_0` 就带 30° —— 少乘逆等于把安装 roll 算两次，**odom 系整体被
  绕一根水平轴转了约 30°**：`registered_scan` 与地图平面歪 30°，`terrain_analysis` 把地面
  当斜面；同时 odom 的 xy 被投影压缩（沿某方向最多压到 cos30°），表现为方向相关的尺度误差。

`T_off` 只在收到第一帧时查一次，之后绝不每帧查：每帧查等于把云台角重新引进 odom 帧，
`sensor_scan_generation` 会再减一次，姿态直接翻倍（方案 §4.2 的 ⚠）。

输出沿用 `registered_scan` / `lidar_odometry` 两个**原话题名**，因此下游
（`terrain_analysis(_ext)` / `sensor_scan_generation` / `gimbal_spin_gate`）一个 remap 都
不用加；改动只有"关掉 `loam_interface`"这一条。

换代（epoch）锚定 —— 方案 §4.3，必做项
=====================================
ZLIO 在输入中断后会自己换代冷启动（`coordinated_reset: false`），新代次的 odom 原点重置
为当时的位姿。原样转发会让 `odom` 帧发生一次等于"已走距离"的跳变：
`sensor_scan_generation` 有跳变守卫只清速度，但 `terrain_analysis` 的 odom 系地形图会错位
（避障静默失效）。所以在 bridge 里做一次坐标锚定：

    epoch 变化时： T_off ← T_off · R_last_old · ΔL_gap · R_first_new⁻¹

即"让新代次第一帧的 odom 位姿 == 老代次最后一帧的 odom 位姿 **加上** 停摆期间雷达真实转过
的那一截 ΔL_gap"。这个式子是**相对**的、与 `R_0` 无关，所以它本来就是对的；首帧那次抵消用
的也是同一个形式。

`ΔL_gap` 默认按雷达 IMU 在车体竖轴上的角速度分量积分（`_imu_gap_yaw`），拿不到时退回关节角增量
（`_joint_gap_motion`）；都不用时是单位阵，即"停摆期间雷达没动"。**必须补**：2026-11-27
bag `real_zloc_1127_222212` 里前端因 IMU 断流换代、停摆 2.0 s，期间雷达真实转了 −44°，
旧锚定把这段当成 0，新代次点云整体歪 44°，后端 SC 找到了 41° 的正确修正却被
`cumulative-correction-anchor`（8°）挡下，从此一直 LOST。

> ⚠ 不要沿用"冷启动后 `R_first_new ≈ 单位阵`"这个说法（原方案 §4.3 的说法）：那是 Point-LIO
> 的性质。ZLIO 的新代次同样会 `alignGravity()` 扶正，`R_first_new` 带的是**当时**的安装倾角
> （仿真约 30°）。锚定只关心"新代次首帧 vs 老代次末帧"的相对关系，所以不受影响；
> 但任何"假设 R ≈ 单位阵"的推导在 ZLIO 上都是错的。

坐标系基准（本仓库的硬约定，方案 §1.1 / §1.3 C3）
================================================
仿真的 `odom` 与 `map` **同源**：原点 = 出生点、轴向 = 出生时的 `base_link`。
`T_off` 把雷达系位姿改写成底盘轴向，正是这条约定的实现方式；不做这个修正，机器人出生就会
偏 63°（那正是 nav2_params_srm_fakeyaw.yaml:190 附近那段标定的结论）。

参数
====
`odom_frame` / `base_frame` / `lidar_frame` / `frame_topic` / `session_topic` /
`planarize_pose`（默认关，平面化只在 `sensor_scan_generation` 做一次）/ `tf_timeout` /
`anchor_on_epoch_change`（A/B 复现用开关）/ `epoch_topic`（诊断）/
`pose_body_offset_xyz`（前端随体偏置补偿，默认 `[0,0,0]` = 关，见下）/
`epoch_anchor_gap_compensation`（换代断流补偿，默认开）/
`epoch_anchor_gap_min` / `epoch_anchor_gap_max` / `epoch_anchor_max_compensation_deg` /
`epoch_anchor_imu_topic`（默认 `livox/imu`，空 = 只用关节角）/ `epoch_anchor_imu_gap_max` /
`epoch_anchor_imu_buffer_sec`。

`pose_body_offset_xyz`：ZLIO 在"云台绕偏轴自转"这种高角速度场景下，估出来的雷达平移带
一个**随体**常量偏置 —— 云台转一圈，`odom→gimbal_yaw` 就画一个半径等于该偏置的圆
（2026-11-13 实测 0.145~0.150 m）。该值把偏置从**对外发布的位姿**上右乘减掉：

    pose_pub = pose · T(offset)

**2026-11-27 起：offset 只作用于输出链**（`lidar_odometry` → `sensor_scan_generation`
→ `odom→gimbal_yaw` → TF）。发给 backend 的 `frontend/frame` 位姿用**原始**
`T_odom_lidar`，与它收到的原始局部点云同系；否则云台一转，offset 在 odom 里画圆，
预测与观测差 0.2~0.47 m，NIS 爆表（bag real_zloc_1127_161502）。

输出链里世界点云是否也挪，由 `pose_body_offset_apply_to_cloud` 决定
（2026-11-24 起正式配置 = **false**）：

  * **false（正式）**：只改**位姿**；世界点云仍用 ZLIO 原始雷达位姿。2026-11-24 实车实测：
    true 时 `registered_scan` 相对锚点有 R≈9.6 cm 的平移绕圈（`sensor_scan` 9.2、
    `terrain_map_ext` 7.6），而 `odom→base` 只有 R≈1.8 cm ⇒ 障碍物绕车体转；false 后
    RViz 里绕圈消失。旧注释"true 时相对几何仍是外参 A"在实车上不成立。
  * **true（旧默认，仅 A/B/回退）**：位姿和点云一起改，会把 pose 的圆周补偿带进世界点云。
    旧图按带误差的链条建时曾用它；现在不要作为正式配置。

取值不用手算：`debug_tools/capture_gimbal_spin.py` 会把建议值直接打印成
`pose_body_offset_xyz: [x, y, z]`。默认全零时本节点行为与改造前逐位一致。

地面以下裁剪（`floor_clip_*`，2026-11-27）
========================================
光面地板会把墙面/隔断镜像到地面以下（Livox 多径回波）。2026-11-27 实车 bag 实测：过道
中段有 4035 个点落在 z<0，把它们按 z→−z 翻上去，到真实墙面点的 3D 距离中位数 4.2 cm、
100% < 15 cm —— 它们是墙关于地面 z=0 的**精确镜像**，不是随机噪声（见
`user_test_log/20261127_registered_scan_floor_reflection.png`）。这些点对导航无害
（代价地图 `min_obstacle_height: 0.10` 本来就会丢），但 RViz 的 `registered_scan` 里像
"过道中零星几个不存在的点"，也会给 scan-to-map 添外点。

`floor_clip_enabled`（默认 False）打开后，在点云变换到 odom 之后按

    z < floor_z - floor_clip_margin        （默认 0.0 - 0.15 = -0.15）

丢掉点。`ground_frame` 补偿后 odom 的 z=0 就是地面；margin 留 0.15 m 余量，不会切到
真实地面/墙脚。坡道场地、或地面标定偏了，就关掉或调 `floor_z`。
`floor_clip_warn_ratio`（默认 0.5）是保护：单帧丢点超过这个比例就节流告警，基本只会
在 `floor_z` 填错时触发。

输出字段
========
ZLIO 的点云只有 `x/y/z`，而本仓库下游（`terrain_analysis` / `terrain_analysis_ext`）用
`pcl::PointXYZI` 接，缺 `intensity` 会**每条消息**刷一行
`Failed to find match for field 'intensity'`（20 Hz × 2 节点 = 40 行/秒，把真告警淹掉）。
所以这里统一补一个常量 `intensity`（`_with_intensity()`），输出布局与 Point-LIO 时代的
`registered_scan` 一致：`x, y, z, intensity`（全 float32）。

输出 QoS
========
`registered_scan` 与 `lidar_odometry` 都用 reliable + keep_last(5)（与 `loam_interface` 一致）。
注意 `lidar_odometry` **必须** reliable：`terrain_analysis` 用默认 QoS（reliable, depth 5）
订阅它，best-effort 发布会直接建不上连接；`sensor_scan_generation` 的 message_filters 用
best-effort 也能收到 reliable 发布者的数据，所以 reliable 是两边都兼容的那一侧。
"""

import math
import os
import signal
import struct
import sys
from collections import deque

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import Imu, JointState, PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import UInt32, UInt64
from tf2_ros import Buffer, TransformException, TransformListener
from tf2_sensor_msgs import do_transform_cloud, transform_points

from localization_interfaces.msg import FrontendFrame, FrontendSession


# ---------------------------------------------------------------------------
# 只在本节点内使用的刚体变换小工具。
#
# 不依赖 tf_transformations / transforms3d（本工作空间没装，也不值得为一个 7 维复合引入
# 新依赖），四元数按 (w, x, y, z) 存放，与 geometry_msgs 的字段顺序一致但更紧凑。
# ---------------------------------------------------------------------------
def _quat_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    q = (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )
    norm = math.sqrt(sum(v * v for v in q))
    if norm <= 0.0:
        raise ValueError("degenerate quaternion product")
    return tuple(v / norm for v in q)


def _quat_inverse(q):
    w, x, y, z = q
    norm_sq = w * w + x * x + y * y + z * z
    if norm_sq <= 0.0:
        raise ValueError("degenerate quaternion")
    return (w / norm_sq, -x / norm_sq, -y / norm_sq, -z / norm_sq)


def _quat_rotate(q, v):
    """用单位四元数旋转向量（Rodrigues 形式，无矩阵构造开销）。"""
    w, x, y, z = q
    vx, vy, vz = v
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


def _rotation_angle(a, b):
    """两个姿态之间的旋转角（rad），用 |q_a·q_b| 的 acos，与 roll/pitch 无关。"""
    dot = abs(sum(x * y for x, y in zip(a, b)))
    dot = min(1.0, max(-1.0, dot))
    return 2.0 * math.acos(dot)


def _quat_normalize(q):
    w, x, y, z = q
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if norm <= 0.0:
        return (1.0, 0.0, 0.0, 0.0)
    return (w / norm, x / norm, y / norm, z / norm)


def _with_intensity(cloud, value=0.0):
    """给"只有 x,y,z"的点云补一个 `intensity` 字段。

    为什么必须补（2026-11-05 实跑踩到）：ZLIO 的 `FrontendFrame.cloud` 由
    `sensor_msgs::PointCloud2Modifier::setPointCloud2FieldsByString(1, "xyz")` 生成，
    只有 x/y/z 三个字段。而 `terrain_analysis` / `terrain_analysis_ext` 用
    `pcl::PointXYZI` 接：

        pcl::fromROSMsg(*msg, *laserCloud);   // laserCloud 是 PointCloudXYZI

    PCL 找不到 `intensity` 映射时会**每条消息**刷一行

        Failed to find match for field 'intensity'.

    20 Hz × 2 个节点 = 40 行/秒，把真正的告警全淹掉。逻辑上它随后会把
    `point.intensity` 覆盖成扫描时间戳（terrainAnalysis.cpp:170），所以这个值只要**存在**
    就行，取 0.0 即可 —— 但"存在"这件事只能在这里给，改 ZLIO 上游反而更贵。

    另外顺手保证字段布局与 Point-LIO 时代的 `registered_scan` 一致（x,y,z,intensity），
    下游任何按名字取字段的节点都不用改。
    """
    if any(field.name == "intensity" for field in cloud.fields):
        return cloud
    points = point_cloud2.read_points_numpy(
        cloud, field_names=("x", "y", "z"), skip_nans=False
    )
    if points.size == 0:
        return cloud
    points = points.astype(np.float32, copy=False).reshape(-1, 3)
    packed = np.empty((points.shape[0], 4), dtype=np.float32)
    packed[:, :3] = points
    packed[:, 3] = value
    return point_cloud2.create_cloud(
        cloud.header,
        [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
        ],
        packed,
    )


def _clip_below(cloud, min_z):
    """丢掉 odom 系里 z < min_z 的点；返回 `(点云, 丢弃数, 原始点数)`。

    2026-11-27：光面地板把墙面镜像到地面以下（见模块 docstring 的"地面以下裁剪"）。
    只在点云**已经变换到 odom** 之后调用 —— 局部雷达系里 z 不是重力方向。

    按 `point_step` 过滤原始行，保留 xyz 之外的字段（当前是 intensity），不重新打包。
    `min_z` 为 None/NaN 时原样返回（参数默认关）。
    """
    if min_z is None or not math.isfinite(min_z):
        return cloud, 0, 0
    step = int(cloud.point_step)
    count = int(cloud.width) * int(cloud.height)
    if step <= 0 or count <= 0:
        return cloud, 0, 0
    z_offset = next((int(field.offset) for field in cloud.fields if field.name == "z"), None)
    if z_offset is None or z_offset + 4 > step:
        return cloud, 0, 0
    raw = np.frombuffer(cloud.data, dtype=np.uint8)
    usable = min(count, raw.size // step)
    if usable <= 0:
        return cloud, 0, 0
    rows = raw[: usable * step].reshape(usable, step)
    z = rows[:, z_offset:z_offset + 4].copy().view(np.float32).ravel()
    keep = np.isfinite(z) & (z >= min_z)
    removed = int(usable - int(keep.sum()))
    if removed == 0:
        return cloud, 0, usable
    clipped = PointCloud2()
    clipped.header = cloud.header
    clipped.height = 1
    clipped.width = int(keep.sum())
    clipped.fields = list(cloud.fields)
    clipped.is_bigendian = cloud.is_bigendian
    clipped.point_step = step
    clipped.row_step = step * clipped.width
    clipped.is_dense = cloud.is_dense
    clipped.data = rows[keep].tobytes()
    return clipped, removed, usable


def _registered_scan(cloud, transform, min_z):
    """ZLIO 的 XYZ 帧在 NumPy 内完成变换和裁剪，只序列化一次 XYZI。"""
    fields = tuple((field.name, field.datatype, field.count) for field in cloud.fields)
    xyz_fields = tuple((name, PointField.FLOAT32, 1) for name in ("x", "y", "z"))
    if fields != xyz_fields or cloud.height != 1 or cloud.is_bigendian:
        output = _with_intensity(do_transform_cloud(cloud, transform))
        output.header = transform.header
        return _clip_below(output, min_z)

    # ZLIO emits contiguous XYZ with optional per-point padding. Avoid
    # unpacking the structured array into a second XYZ buffer in this case.
    if (tuple(f.offset for f in cloud.fields) == (0, 4, 8)
            and cloud.point_step >= 12 and cloud.row_step >= cloud.point_step * cloud.width
            and len(cloud.data) >= cloud.row_step):
        local = np.ndarray((cloud.width, 3), dtype='<f4', buffer=cloud.data,
                           strides=(cloud.point_step, 4))
        local.flags.writeable = False
    else:
        local = point_cloud2.read_points_numpy(cloud, field_names=("x", "y", "z"))
    world = transform_points(local, transform.transform).astype(np.float32)
    removed = total = 0
    if min_z is not None and math.isfinite(min_z):
        total = len(world)
        z = world[:, 2]
        keep = np.isfinite(z) & (z >= min_z)
        removed = total - int(keep.sum())
        if removed:
            world = world[keep]
    xyzi = np.zeros((len(world), 4), dtype=np.float32)
    xyzi[:, :3] = world
    output_fields = [PointField(name=name, offset=index * 4, datatype=PointField.FLOAT32, count=1)
                     for index, name in enumerate(("x", "y", "z", "intensity"))]
    return point_cloud2.create_cloud(transform.header, output_fields, xyzi), removed, total


class _Rigid:
    """刚体变换：`q` 为 (w, x, y, z)，`t` 为 (x, y, z)。"""

    __slots__ = ("q", "t")

    def __init__(self, q=(1.0, 0.0, 0.0, 0.0), t=(0.0, 0.0, 0.0)):
        self.q = _quat_normalize(q)
        self.t = (float(t[0]), float(t[1]), float(t[2]))

    @classmethod
    def from_transform_stamped(cls, stamped):
        rotation = stamped.transform.rotation
        translation = stamped.transform.translation
        return cls(
            (rotation.w, rotation.x, rotation.y, rotation.z),
            (translation.x, translation.y, translation.z),
        )

    @classmethod
    def from_pose(cls, pose):
        return cls(
            (pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z),
            (pose.position.x, pose.position.y, pose.position.z),
        )

    def __mul__(self, other):
        """复合：`self · other`（先 other 再 self）。"""
        rotated = _quat_rotate(self.q, other.t)
        return _Rigid(
            _quat_mul(self.q, other.q),
            (self.t[0] + rotated[0], self.t[1] + rotated[1], self.t[2] + rotated[2]),
        )

    def inverse(self):
        inverse_rotation = _quat_inverse(self.q)
        rotated = _quat_rotate(inverse_rotation, self.t)
        return _Rigid(inverse_rotation, (-rotated[0], -rotated[1], -rotated[2]))

    def planar(self):
        """压平到平面：保 z 不变、只留 yaw。

        语义与 `loam_interface.cpp` 的 `planarizeBasePose()` 完全一致（z 取 0、roll/pitch
        归零、yaw 保留）。注意本节点默认**不用**它 —— 仿真里这会把倾斜的雷达系当底盘压平，
        yaw 被拉偏几十度（方案 §4.4），平面化只在 `sensor_scan_generation` 做一次。
        """
        w, x, y, z = self.q
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        return _Rigid((math.cos(0.5 * yaw), 0.0, 0.0, math.sin(0.5 * yaw)), (self.t[0], self.t[1], 0.0))


def _yaw_of(q):
    """四元数 (w, x, y, z) 的 yaw（绕 +Z）。"""
    w, x, y, z = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _joint_gap_motion(mount, joint_old, joint_new):
    """断流期间雷达在**自身系**下的运动（假设底盘静止）。

    记 `M = T(gimbal_yaw←lidar)`（固定外参）、`J = T(gimbal_yaw←base_link)`（关节）。
    底盘静止时雷达位姿 `L = T_odom←base · J⁻¹ · M`，于是

        L_new = L_old · M⁻¹ · J_old · J_new⁻¹ · M

    本函数返回右乘给 `L_old` 的 `M⁻¹·J_old·J_new⁻¹·M`。关节是竖直轴，结果是一个纯 yaw
    旋转（符号与关节角相反：关节角增大，雷达世界 yaw 减小）。
    """
    return mount.inverse() * joint_old * joint_new.inverse() * mount


def _yaw_motion(yaw):
    """绕 z 转 `yaw` 的刚体变换（换代断流补偿右乘用）。"""
    return _Rigid((math.cos(0.5 * yaw), 0.0, 0.0, math.sin(0.5 * yaw)))


def _imu_gap_yaw(samples, start, stop):
    """用已投影到车体竖轴的角速度积分 `[start, stop)` 的 yaw 增量。

    `samples` 是递增的 `(stamp_ns, wz_rad_s)` 序列。端点线性插值、内部梯形积分。
    返回 `(yaw_rad, worst_gap_s)`；样本覆盖不到 `[start, stop]`（最早样本晚于 start
    或最新样本早于 stop）时返回 `(None, None)`，由调用方决定退化成什么。

    样本已在 _on_imu 里按安装 TF 旋转。老哨兵倾斜 30°，直接用 IMU z 会少算约 13%。

    为什么优先用 IMU 而不是关节角：IMU 就在雷达上（200 Hz），量到的就是雷达自己的转动；
    关节角是底盘协议转发来的（34 Hz，且带约 60 ms 的时间偏移）。同一段停摆
    （bag `real_zloc_1127_222212` 的 92.07→94.07 s）IMU 积分 −39.4°，关节角增量只给
    −34.3°，而事后扫描匹配量出真实值约 −44° —— IMU 的残差小一半以上。
    """
    if start is None or stop is None or stop <= start:
        return 0.0, 0.0
    values = np.asarray(list(samples), dtype=np.float64)
    if values.size == 0:
        return None, None
    times = values[:, 0]
    if times[0] > start or times[-1] < stop:
        return None, None
    knots = np.concatenate(
        ([float(start)], times[(times > start) & (times < stop)], [float(stop)])
    )
    rates = np.interp(knots, times, values[:, 1])
    yaw = float(np.trapz(rates, (knots - knots[0]) * 1e-9))
    return yaw, float(np.max(np.diff(knots)) * 1e-9)


def _epoch_anchor(t_off, last_raw, first_raw, gap_motion=None):
    """换代锚定：`T_off ← T_off · R_last_old · ΔL_gap · R_first_new⁻¹`。

    `gap_motion` 是断流期间雷达的真实运动（默认单位阵 = 旧的"假设没动"）。
    返回新的 `T_off`，使首帧位姿 `T_off_new · R_first_new == (T_off · R_last_old) · ΔL_gap`。
    """
    motion = _Rigid() if gap_motion is None else gap_motion
    return t_off * last_raw * motion * first_raw.inverse()


def _gap_rate_agreement(front, chassis, joint, start, stop, delta):
    """前置陀螺稀疏时，在其真实采样时刻核对底盘和关节角速度之和。

    先用完整的编码器速度积分验证两端关节角。再按前置 IMU 时刻采样，
    避免把急停发生的整个缺口当成匀减速。绝对残差积分不允许正负抵消。
    """
    if not joint or not chassis or stop <= start:
        return False
    angle = 0.
    for series in (joint, chassis):
        yaw, gap = _imu_gap_yaw(series, start, stop)
        if yaw is None or gap > .035:
            return False
        angle += yaw
    if not math.isfinite(angle) or abs(math.remainder(angle - delta, 2*math.pi)) > math.radians(4):
        return False
    samples = np.asarray([(t, wz) for t, wz in front if start <= t <= stop])
    if len(samples) < 4:
        return False
    times, rates = samples.T
    if np.diff(np.r_[start, times, stop]).max() > 250_000_000:
        return False
    residual = rates.astype(float)
    for series in (chassis, joint):
        stamps, values = np.asarray(series).T
        residual -= np.interp(times, stamps, values)
    return bool(np.trapz(abs(residual), (times-times[0])*1.e-9) <= math.radians(8))


class ZlioBridge(Node):
    """把 ZLIO 的 `FrontendFrame` 改写成 `registered_scan` + `lidar_odometry`。

    `backend_enabled:=true` 时同一个节点还承担 `srm27_zlocalization_backend` 的输入
    适配（`zlocalization_backend_adapter.BackendInputAdapter`）：**必须**是同一个节点，
    因为 backend 的 `map→odom` 与本节点发布的 `lidar_odometry` 共用同一个 `T_off`，
    两个节点各抓一次"第一帧"会让两个 odom 系差一个常量变换（见该模块 docstring）。
    """

    def __init__(self, node_name="zlio_bridge"):
        super().__init__(node_name)

        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        # 原点在地面的参考系（实车 = base_link）。base_frame 不在车底平面时（2026-11-08
        # 云台系改造后是 gimbal_yaw），odom 的 z=0 会跟着抬到云台平面，而代价地图/体素层的
        # min/max_obstacle_height 与 origin_z 都是**绝对 z** —— 抬高之后轮子、低矮台阶会被
        # 当成"太低"丢掉。这里在拍快照时把这段高度反向补偿掉，odom z=0 仍在地面。
        # 留空 = 不补偿（仿真/旧链行为完全不变）。
        self.declare_parameter("ground_frame", "")
        self.declare_parameter("initial_xyyaw", [0.0, 0.0, 0.0])
        self.declare_parameter("lidar_frame", "front_mid360")
        self.declare_parameter("frame_topic", "zlio/frame")
        self.declare_parameter("session_topic", "zlio/session")
        self.declare_parameter("planarize_pose", False)
        # 前端随体偏置补偿（米，雷达/IMU 体坐标系，2026-11-13）。
        # 语义：ZLIO 在"云台绕偏轴自转"这种高角速度场景下，估出来的雷达平移带一个
        # **随体**常量偏置 —— 云台转一圈，`odom→gimbal_yaw` 就画一个半径等于该偏置的圆
        # （2026-11-13 实测 0.15~0.26 m，而外参本身已被"点云 vs 实物"对照证实是对的）。
        # 补偿方式：把该偏置从位姿上右乘减掉
        #     pose_corrected = pose · T(offset)
        # 两种作用范围（`pose_body_offset_apply_to_cloud`，2026-11-24 起正式配置 = false）：
        #   false（**正式配置**）= 只改位姿，世界点云仍按 ZLIO 原始雷达位姿变换。实测 true 时
        #       `registered_scan` 有 R≈9.6 cm 的平移绕圈、`odom→base` 只有 R≈1.8 cm，
        #       障碍物绕车体转；false 后现场绕圈消失。
        #   true（旧默认，仅 A/B/回退）= 位姿和点云一起改；会把 pose 的圆周补偿带进世界点云。
        #       旧注释的"相对几何仍是外参 A、避障不受影响"在实车上不成立。
        # 取值：跑一次 `debug_tools/capture_gimbal_spin.py`，它会把建议值直接打印成
        #   `pose_body_offset_xyz: [x, y, z]`，粘过来即可；默认 [0,0,0] = 不补偿。
        self.declare_parameter("pose_body_offset_xyz", [0.0, 0.0, 0.0])
        self.declare_parameter("pose_body_offset_apply_to_cloud", False)
        self.declare_parameter("tf_timeout", 0.5)
        self.declare_parameter("anchor_on_epoch_change", True)
        # 换代锚定的断流补偿（2026-11-27，bag real_zloc_1127_222212）：
        # 前端因输入断流换代冷启动时，旧锚定假设"停摆期间雷达没动"，把新代次点云整体
        # 转掉一截（实测 −44°），后端 SC + scan-to-map 有 41° 的正确解却过不了
        # cumulative-correction-anchor 门槛（8°），从此再也回不来。
        # 打开后按"停摆期间雷达的真实转动"补上：优先 IMU（雷达自带、200 Hz），
        # 拿不到时退回关节角增量；断流 > gap_max 时不再相信"底盘静止"假设（保持旧行为）。
        self.declare_parameter("epoch_anchor_gap_compensation", True)
        self.declare_parameter("epoch_anchor_gap_min", 0.05)
        self.declare_parameter("epoch_anchor_gap_max", 5.0)
        self.declare_parameter("epoch_anchor_max_compensation_deg", 120.0)
        # 断流补偿的 IMU 来源：默认实车 livox 的 IMU 话题（frame = lidar_frame）。
        # 置空 = 不用 IMU，只靠关节角。
        # gap_max 取 0.25 s：把前端逼换代的那次断流**本身**就带一个 ~0.2 s 的 IMU 缺口
        # （bag real_zloc_1127_222212 是 0.206 s），门槛卡在 0.15 会正好把最需要它的那一次
        # 挡掉；梯形积分跨缺口仍是现有数据下最好的估计，超过 0.25 s 才退回关节角。
        self.declare_parameter("epoch_anchor_imu_topic", "livox/imu")
        self.declare_parameter("epoch_anchor_imu_gap_max", 0.25)
        self.declare_parameter("epoch_anchor_imu_buffer_sec", 10.0)
        self.declare_parameter("sim_epoch_chassis_imu", False)
        self.declare_parameter("epoch_topic", "zlio_bridge/epoch")
        self.declare_parameter("warn_throttle_sec", 5.0)
        # 发散观测（2026-11-05 撞墙飞掉之后加的）：ZLIO 运行时**没有**加速度饱和检查、
        # 没有卡方/新息门限、没有离群点剔除，唯一的门是"一个面都没匹配到"
        # （filter.cpp:112 `if (observation.count == 0) return {}`）。
        # 所以"发散"在它的输出里和"正常"长得一模一样 —— 只能在 bridge 这一层把它显式暴露出来。
        # ---- 累积点云落盘（等价于 Point-LIO 的 pcd_save，见模块 docstring 的"PCD 落盘"）----
        # ZLIO 自己不落盘；这里把它已经转到 odom 系的 registered_scan 累积起来，
        # 退出时按体素降采样写成 PCD（默认写到 point_lio/PCD/scans.pcd，与旧链路同路径、
        # 同坐标系口径：都在建图起点系，转 map 系仍然用 scripts/mapping/pcd_to_mapframe.py）。
        self.declare_parameter("pcd_save_en", False)
        self.declare_parameter("pcd_save_path", "scans.pcd")
        self.declare_parameter("pcd_voxel_leaf", 0.10)      # 米；0 = 不降采样
        self.declare_parameter("pcd_merge_frames", 200)     # 每 N 帧合并一次体素，限制内存
        self.declare_parameter("pcd_save_min_points", 1000)  # 少于这个数不落盘（八成是没数据）
        # ---- 地面以下裁剪（2026-11-27）：光面地板把墙面镜像到 z<0，见模块 docstring ----
        # 默认关，行为与改造前逐位一致；实车导航/建图两份配置里显式打开。
        self.declare_parameter("floor_clip_enabled", False)
        self.declare_parameter("floor_z", 0.0)              # odom 系地面高度（ground_frame 补偿后 = 0）
        self.declare_parameter("floor_clip_margin", 0.15)   # 允许低于地面的余量（米）
        self.declare_parameter("floor_clip_warn_ratio", 0.5)  # 单帧丢点比例超过它就告警
        self.declare_parameter("matches_topic", "zlio_bridge/matches")
        self.declare_parameter("min_matches_warn", 30)
        self.declare_parameter("max_frame_jump_pos", 1.0)      # m/帧：20 Hz 下 = 20 m/s
        self.declare_parameter("max_frame_jump_yaw", 0.5)      # rad/帧：20 Hz 下 = 10 rad/s
        self.declare_parameter("frame_jump_reference_period", 0.0)  # 0: 固定每帧阈值
        self.declare_parameter("reject_implausible_jump", False)
        # 事件流：把 bridge 认为"不对劲"的时刻也发成话题，示波工具会画成竖线。
        # 为什么需要它：这次实跑里 22 s 姿态崩掉，但日志里的 WARN/ERROR 是节流的，
        # 事后只能从图上猜发生在哪一秒 —— 有了事件流，时刻是确定的。
        self.declare_parameter("events_topic", "zlio_bridge/events")

        # ---- Z-Localization backend 输入适配（默认关闭，默认行为逐位不变）----
        # 打开后本节点额外发布 frontend/frame|odometry|session 给 backend，并代理
        # backend 的 reset 事务。四个定位模式仍互斥：backend 模式不能同时起静态
        # map->odom / small_gicp / slam_toolbox（冲突检查在 localization_launch.py）。
        self.declare_parameter("backend_enabled", False)
        self.declare_parameter("sim_disturbance_session", "")
        self.declare_parameter("sim_disturbance_auto", False)
        # backend 订阅的话题；相对名随 namespace 解析（与 backend.yaml 一致）。
        self.declare_parameter("backend_frame_topic", "frontend/frame")
        self.declare_parameter("backend_prediction_topic", "frontend/odometry")
        self.declare_parameter("backend_session_topic", "frontend/session")
        # 前端的预测话题（本节点在 backend 模式下自己订一份）。
        self.declare_parameter("backend_prediction_input_topic", "zlio/frontend_odometry")
        # backend 的 common.sensor_frame；空 = 用本节点的 lidar_frame。
        self.declare_parameter("backend_sensor_frame", "")
        self.declare_parameter("backend_odom_frame", "")
        # backend 调的重置服务（= backend.yaml 的 reset.service）与它转发到的前端服务。
        self.declare_parameter("backend_reset_service", "zlocalization/reset_frontend")
        self.declare_parameter("backend_frontend_reset_service", "/zlio/reset_internal")
        self.declare_parameter("backend_frame_depth", 50)
        self.declare_parameter("backend_prediction_depth", 200)
        self.declare_parameter("backend_reset_timeout", 15.0)

        self.odom_frame = str(self.get_parameter("odom_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.ground_frame = str(self.get_parameter("ground_frame").value)
        x, y, yaw = self.get_parameter("initial_xyyaw").value
        if not all(math.isfinite(value) for value in (x, y, yaw)):
            raise ValueError("initial_xyyaw 必须是有限的 x、y、yaw（弧度）")
        self.initial_pose = _Rigid(_yaw_motion(yaw).q, (x, y, 0.0))
        self.lidar_frame = str(self.get_parameter("lidar_frame").value)
        frame_topic = str(self.get_parameter("frame_topic").value)
        session_topic = str(self.get_parameter("session_topic").value)
        self.planarize_pose = bool(self.get_parameter("planarize_pose").value)
        raw_offset = self.get_parameter("pose_body_offset_xyz").value
        try:
            values = [float(v) for v in raw_offset]
        except (TypeError, ValueError) as error:
            raise ValueError(f"pose_body_offset_xyz 需要 3 个数, 收到 {raw_offset!r}") from error
        if len(values) != 3 or not all(math.isfinite(v) for v in values):
            raise ValueError(f"pose_body_offset_xyz 需要 3 个有限数, 收到 {raw_offset!r}")
        # 全零 = 关闭（保持与改造前逐位一致，不做多余乘算）
        self.pose_body_offset = None if not any(values) else _Rigid(t=values)
        self.pose_body_offset_apply_to_cloud = bool(
            self.get_parameter("pose_body_offset_apply_to_cloud").value)
        self.tf_timeout = float(self.get_parameter("tf_timeout").value)
        self.anchor_on_epoch_change = bool(
            self.get_parameter("anchor_on_epoch_change").value
        )
        self.epoch_anchor_gap_compensation = bool(
            self.get_parameter("epoch_anchor_gap_compensation").value
        )
        self.epoch_anchor_gap_min = float(self.get_parameter("epoch_anchor_gap_min").value)
        self.epoch_anchor_gap_max = float(self.get_parameter("epoch_anchor_gap_max").value)
        self.epoch_anchor_max_compensation_deg = float(
            self.get_parameter("epoch_anchor_max_compensation_deg").value
        )
        if not (0.0 <= self.epoch_anchor_gap_min <= self.epoch_anchor_gap_max):
            self.get_parameter("epoch_anchor_gap_min")  # 只为在日志里可查
            self.get_logger().warn(
                f"epoch_anchor_gap_min/max 非法 ({self.epoch_anchor_gap_min} > "
                f"{self.epoch_anchor_gap_max})，按 0.05/5.0 处理"
            )
            self.epoch_anchor_gap_min, self.epoch_anchor_gap_max = 0.05, 5.0
        self.epoch_anchor_imu_topic = str(
            self.get_parameter("epoch_anchor_imu_topic").value
        )
        self.epoch_anchor_imu_gap_max = float(
            self.get_parameter("epoch_anchor_imu_gap_max").value
        )
        imu_buffer_sec = float(self.get_parameter("epoch_anchor_imu_buffer_sec").value)
        if imu_buffer_sec <= 0.0:
            self.get_logger().warn(
                f"epoch_anchor_imu_buffer_sec={imu_buffer_sec} 非法，按 10.0 处理"
            )
            imu_buffer_sec = 10.0
        self.epoch_anchor_imu_buffer_ns = int(imu_buffer_sec * 1e9)
        epoch_topic = str(self.get_parameter("epoch_topic").value)
        self.warn_throttle_sec = float(self.get_parameter("warn_throttle_sec").value)
        matches_topic = str(self.get_parameter("matches_topic").value)
        self.min_matches_warn = int(self.get_parameter("min_matches_warn").value)
        self.max_frame_jump_pos = float(self.get_parameter("max_frame_jump_pos").value)
        self.max_frame_jump_yaw = float(self.get_parameter("max_frame_jump_yaw").value)
        self.frame_jump_reference_period = float(self.get_parameter("frame_jump_reference_period").value)
        if not math.isfinite(self.frame_jump_reference_period) or self.frame_jump_reference_period < 0.0:
            raise ValueError("frame_jump_reference_period must be finite and non-negative")
        self.reject_implausible_jump = bool(
            self.get_parameter("reject_implausible_jump").value
        )
        events_topic = str(self.get_parameter("events_topic").value)

        # ---- backend 输入适配的接线参数 ----
        self.backend_enabled = bool(self.get_parameter("backend_enabled").value)
        backend_sensor_frame = str(self.get_parameter("backend_sensor_frame").value)
        backend_odom_frame = str(self.get_parameter("backend_odom_frame").value)
        backend_frame_topic = str(self.get_parameter("backend_frame_topic").value)
        backend_prediction_topic = str(self.get_parameter("backend_prediction_topic").value)
        backend_session_topic = str(self.get_parameter("backend_session_topic").value)
        backend_prediction_input_topic = str(
            self.get_parameter("backend_prediction_input_topic").value)
        backend_reset_service = str(self.get_parameter("backend_reset_service").value)
        backend_frontend_reset_service = str(
            self.get_parameter("backend_frontend_reset_service").value)
        backend_frame_depth = int(self.get_parameter("backend_frame_depth").value)
        backend_prediction_depth = int(self.get_parameter("backend_prediction_depth").value)
        backend_reset_timeout = float(self.get_parameter("backend_reset_timeout").value)

        # ---- PCD 累积状态 ----
        self.pcd_save_en = bool(self.get_parameter("pcd_save_en").value)
        self.pcd_save_path = str(self.get_parameter("pcd_save_path").value)
        self.pcd_voxel_leaf = float(self.get_parameter("pcd_voxel_leaf").value)
        self.pcd_merge_frames = max(1, int(self.get_parameter("pcd_merge_frames").value))
        self.pcd_save_min_points = int(self.get_parameter("pcd_save_min_points").value)
        self.floor_clip_enabled = bool(self.get_parameter("floor_clip_enabled").value)
        self.floor_z = float(self.get_parameter("floor_z").value)
        self.floor_clip_margin = float(self.get_parameter("floor_clip_margin").value)
        self.floor_clip_warn_ratio = float(self.get_parameter("floor_clip_warn_ratio").value)
        if not math.isfinite(self.floor_z):
            raise ValueError("floor_z must be finite")
        if not math.isfinite(self.floor_clip_margin) or self.floor_clip_margin < 0.0:
            raise ValueError("floor_clip_margin must be finite and >= 0")
        if not 0.0 < self.floor_clip_warn_ratio <= 1.0:
            raise ValueError("floor_clip_warn_ratio must be in (0, 1]")
        # None = 不裁剪；数值 = 低于它的点全丢。
        self.floor_clip_min_z = (
            self.floor_z - self.floor_clip_margin if self.floor_clip_enabled else None
        )
        self._pcd_chunks = []
        self._pcd_points = None
        self._pcd_frames = 0
        if self.pcd_save_en and np is None:
            self.pcd_save_en = False
            print("[zlio_bridge] 没有 numpy, pcd_save 关闭", file=sys.stderr)

        for name, value in (
            ("odom_frame", self.odom_frame),
            ("base_frame", self.base_frame),
            ("lidar_frame", self.lidar_frame),
        ):
            if not value:
                raise ValueError(f"{name} must not be empty")

        # 缓存状态：T_off、当前代次、上一帧的**原始**（未修正）位姿 —— 换代锚定需要它。
        self.t_off = None            # T_off = T_base←lidar(t0) · R_0⁻¹（含 ZLIO 世界系抵消）
        self.mount = None            # T_base←lidar(t0)，纯安装外参（planarize 用）
        self.first_raw = None        # 首帧 ZLIO 原始位姿 R_0（诊断用）
        self.epoch = None            # 以 frame.epoch 为准（每帧都带）
        self.last_raw = None         # R_last_old，用于换代锚定
        self.last_raw_stamp = None
        self.last_stamp = None       # 上一帧已发布的时间戳（换代断流补偿用）
        self.imu_samples = deque()   # (stamp_ns, wz)：换代断流补偿的 IMU 积分源
        self.chassis_samples = deque()
        self.joint_rates = deque()
        self.imu_gap_frames = 0      # IMU 不覆盖/缺口过大，退回关节角的换代次数
        self._last_warn = {}
        self._offset_used_latest = False
        self._session_epoch = None
        self.frames = 0
        self.dropped = 0
        self.jump_events = 0        # 单帧跳变超阈值的次数（发散的直接证据）
        self.rejected_jumps = 0     # 其中被 reject_implausible_jump 拦下的次数
        self.low_match_frames = 0   # 匹配点过少/更新被拒的帧数
        self.clipped_points = 0     # 地面以下裁剪累计丢弃的点数
        self.clip_total_points = 0  # 参与过裁剪的原始点数（只用于算比例）

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # 输出话题名与 loam_interface 完全一致，下游无需 remap。
        # QoS: reliable + keep_last(5)，理由见模块 docstring 的"输出 QoS"。
        output_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        self.cloud_pub = self.create_publisher(PointCloud2, "registered_scan", output_qos)
        self.odom_pub = self.create_publisher(Odometry, "lidar_odometry", output_qos)
        self.epoch_pub = self.create_publisher(UInt64, epoch_topic, 10)
        # 每帧匹配上的面观测点数：掉到个位数 = 几何退化（对着墙/空旷），
        # 这是"位姿开始不可观"最直接的信号，比事后看图早得多。
        self.matches_pub = self.create_publisher(UInt32, matches_topic, 20)
        self.events_pub = self.create_publisher(DiagnosticArray, events_topic, 50)

        # 输入：zlio 的 frame 发布端是 rclcpp::QoS(64)（reliable, volatile）；
        # session 是 QoS(1).transient_local()，订阅端也必须 transient_local 才能拿到
        # 启动时那一帧（否则重启 bridge 会一直等下一代次才知道 instance/epoch）。
        self.create_subscription(
            FrontendFrame, frame_topic, self._on_frame, QoSProfile(depth=64)
        )
        session_qos = QoSProfile(depth=1)
        session_qos.reliability = ReliabilityPolicy.RELIABLE
        session_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(FrontendSession, session_topic, self._on_session, session_qos)
        # 换代断流补偿要的 IMU：只缓存角速度，best-effort 即可（传感器多播 QoS，
        # 发布端无论 reliable/best-effort 都能连上）。话题名可空 = 不订阅。
        if self.epoch_anchor_imu_topic:
            self.create_subscription(
                Imu, self.epoch_anchor_imu_topic, self._on_imu, qos_profile_sensor_data
            )
        if (self.backend_enabled and self.get_parameter("use_sim_time").value
                and self.get_parameter("sim_epoch_chassis_imu").value
                and self.ground_frame == "base_link" and self.base_frame == "gimbal_yaw"):
            self.create_subscription(
                Imu, "chassis_imu", self._on_chassis_imu, qos_profile_sensor_data
            )
            self.create_subscription(
                JointState, "joint_states", self._on_joint_rate, qos_profile_sensor_data
            )

        # ---- backend 输入适配 ----
        # 与上面的 publisher/subscription 共用同一个节点：T_off 只有一份，
        # backend 的 map→odom 与 registered_scan/lidar_odometry 才逐位自洽。
        self.backend = None
        if self.backend_enabled:
            from zlocalization_backend_adapter import BackendInputAdapter

            # reset 服务回调要等前端回复：客户端回调和它必须能在不同线程执行，
            # 所以各自放一个 Reentrant 组，main() 里配 MultiThreadedExecutor。
            # rclpy Humble 没有 Node.create_callback_group：直接把 CallbackGroup 实例
            # 交给 create_service/create_client（执行器会从实体里收集这些组）。
            service_group = ReentrantCallbackGroup()
            client_group = ReentrantCallbackGroup()
            self.backend = BackendInputAdapter(
                self,
                sensor_frame=backend_sensor_frame or self.lidar_frame,
                odom_frame=backend_odom_frame or self.odom_frame,
                frame_topic=backend_frame_topic,
                prediction_topic=backend_prediction_topic,
                session_topic=backend_session_topic,
                prediction_input_topic=backend_prediction_input_topic,
                reset_service=backend_reset_service,
                frontend_reset_service=backend_frontend_reset_service,
                pose_provider=self._backend_pose_provider,
                frame_depth=backend_frame_depth,
                prediction_depth=backend_prediction_depth,
                reset_timeout_seconds=backend_reset_timeout,
                service_callback_group=service_group,
                client_callback_group=client_group,
            )
            if not self.anchor_on_epoch_change:
                # 这是本链路唯一允许的"关闭锚定"入口：backend 模式下仍必须锚定，
                # 否则 map→odom 的恒等边界就不成立了（会变成双重错误）。
                self.get_logger().error(
                    "backend_enabled=true 需要 anchor_on_epoch_change=true："
                    "适配后 odom 的连续性由本节点锚定提供，backend 只按恒等边界接手"
                )
            self.get_logger().warn(
                "backend 模式已启用：map->odom 的唯一发布者是 backend_node；"
                "静态 TF / small_gicp / slam_toolbox 必须关闭（launch 已做冲突检查）"
            )

        session = self.get_parameter("sim_disturbance_session").value
        if session:
            from sim_disturbance import SimDisturbance
            self.sim_disturbance = SimDisturbance(
                self, session, self.get_parameter("sim_disturbance_auto").value)

        self.get_logger().info(
            f"ZLIO 桥接已启动: 订阅 {frame_topic} / {session_topic}, 用 "
            f"T({self.base_frame}←{self.lidar_frame}) 把位姿改写到 {self.odom_frame} 系; "
            f"发布 registered_scan + lidar_odometry (child={self.lidar_frame}); "
            f"planarize_pose={self.planarize_pose}, "
            f"anchor_on_epoch_change={self.anchor_on_epoch_change}"
            + (
                f", pose_body_offset_xyz=({self.pose_body_offset.t[0]:+.4f}, "
                f"{self.pose_body_offset.t[1]:+.4f}, {self.pose_body_offset.t[2]:+.4f})"
                "（旧模式：位姿+点云一起改，会把圆周补偿带进世界点云；2026-11-24 起不推荐）"
                if self.pose_body_offset is not None
                and self.pose_body_offset_apply_to_cloud
                else (
                    "（位姿单独补偿；世界点云走原始位姿，2026-11-24 起正式配置）"
                    if self.pose_body_offset is not None
                    else ""
                )
            )
        )
        if self.floor_clip_min_z is not None:
            self.get_logger().info(
                f"地面以下裁剪已启用: 丢弃 z < {self.floor_clip_min_z:.3f} m "
                f"(odom, floor_z={self.floor_z:.3f}, "
                f"margin={self.floor_clip_margin:.3f}) 的点"
            )

    # -- 日志节流（sim time 下也能用；rclpy 的 throttle 依赖 wall clock 与版本）------
    def _warn_throttle(self, key, message):
        now = self.get_clock().now().nanoseconds * 1e-9
        last = self._last_warn.get(key)
        if last is None or now - last >= self.warn_throttle_sec:
            self._last_warn[key] = now
            self.get_logger().warn(message)

    def _emit(self, level, name, message):
        """发一条诊断事件（示波工具会把它画成竖线）。level 用 DiagnosticStatus 常量。"""
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        status = DiagnosticStatus()
        # ⚠ DiagnosticStatus.level 是 `byte`，Python 侧是**单字节 bytes**；传 int 会抛
        # AssertionError。这里兼容两种写法，避免调用处踩坑。
        if isinstance(level, int):
            level = bytes([level])
        status.level = level
        status.name = name
        status.message = message
        status.hardware_id = "zlio"
        array.status = [status]
        try:
            self.events_pub.publish(array)
        except Exception:  # noqa: BLE001 - 诊断不该影响主链路
            pass

    def _error_throttle(self, key, message):
        now = self.get_clock().now().nanoseconds * 1e-9
        last = self._last_warn.get("E:" + key)
        if last is None or now - last >= self.warn_throttle_sec:
            self._last_warn["E:" + key] = now
            self.get_logger().error(message)

    # -- 输入 ------------------------------------------------------------------
    def _on_session(self, msg: FrontendSession):
        self._session_epoch = msg.epoch
        # backend 需要 instance/epoch/reset_required/failed 来闭合会话，原样转发。
        if self.backend is not None:
            self.backend.on_session(msg)
        if msg.failed:
            self.get_logger().error(
                f"ZLIO 会话失败 (instance={msg.instance_id}, epoch={msg.epoch}): "
                "前端已停止且禁止自动重试, 需要重启 zlio 节点"
            )
            return
        if msg.reset_required:
            # coordinated_reset=true 时前端不会自己换代，只发这个标志等后端协调。
            if self.backend is None:
                # 非 backend 模式：本链路没有后端，方案要求 coordinated_reset:=false；
                # 这里把配置错误显式暴露出来（否则前端永远不会自己换代）。
                self.get_logger().warn(
                    f"ZLIO 报告 reset_required (instance={msg.instance_id}, "
                    f"epoch={msg.epoch}): coordinated_reset 必须为 false, 否则前端不会自己换代"
                )
            else:
                # backend 模式：由 backend 发起 /localization_reset 事务，本节点代理转发
                # 并把坐标边界改成恒等边界（见 zlocalization_backend_adapter）。
                self.get_logger().warn(
                    f"ZLIO 报告 reset_required (instance={msg.instance_id}, "
                    f"epoch={msg.epoch}): 等待 backend 发起协调重置"
                )
            return
        if self.epoch is not None and msg.epoch != self.epoch:
            # 新代次已经宣告但还没有该代次的 frame；下一帧会自动锚定。
            self.get_logger().info(
                f"ZLIO 会话换代: epoch {self.epoch} -> {msg.epoch} (等待该代次的首帧)"
            )

    def perturb_odometry(self, dx, dy, yaw_deg):
        # 在当前传感器位置绕竖直轴旋转，避免远离 odom 原点时意外放大平移。
        # 同一 T_off 作用于预测、后端帧、里程计和注册点云，换代后仍连续。
        # 不更改原始帧、地图或仿真真值，偏差由后端自己估计及纠正。
        x, y, z = (self.t_off * self.last_raw).t
        step = (_Rigid(t=(x + dx, y + dy, z)) * _yaw_motion(math.radians(yaw_deg))
                * _Rigid(t=(-x, -y, -z)))
        self.t_off = step * self.t_off

    def _backend_pose_provider(self, raw_pose):
        """给 backend 适配层提供当帧 `(T_off, 适配位姿, 随体偏置)`。

        **不**在这里乘 `pose_body_offset`（2026-11-27 修正）：backend 的因子图必须用
        "原始 sensor 位姿 + 原始局部点云"（适配层发的 cloud 就是原始系）。offset 是
        一个随云台转角在 odom 里画圆的 body 常量；若只乘进 backend 位姿、不进点云，
        云台一转预测与观测就差 0.2~0.5 m，NIS 爆表（bag real_zloc_1127_161502）。
        它只在 `_publish()` 的输出链（`lidar_odometry` → `sensor_scan_generation`
        → `odom→gimbal_yaw` → TF）上应用，用来修发布位姿的圆。

        还没抓到 T_off 时返回 None（适配层据此丢帧，绝不发单位变换）。
        """
        if self.t_off is None:
            return None
        pose = self.t_off * _Rigid.from_pose(raw_pose)
        return self.t_off, pose, None

    def _on_frame(self, msg: FrontendFrame):
        stamp = Time.from_msg(msg.odometry.header.stamp)

        # 契约自检（方案 §4.5）：点云坐标系必须等于位姿的子帧，否则整帧丢弃。
        cloud_frame = msg.cloud.header.frame_id
        body_frame = msg.odometry.child_frame_id
        if cloud_frame != body_frame:
            self._warn_throttle(
                "frame_mismatch",
                f"丢弃该帧: 点云坐标系 '{cloud_frame}' != odometry.child_frame_id "
                f"'{body_frame}'",
            )
            self._emit(DiagnosticStatus.WARN, "zlio_bridge:drop",
                       f"cloud/body frame mismatch ({cloud_frame})")
            self.dropped += 1
            return
        if body_frame != self.lidar_frame:
            self._warn_throttle(
                "body_frame_mismatch",
                f"丢弃该帧: ZLIO 的 body_frame '{body_frame}' != lidar_frame "
                f"'{self.lidar_frame}' (检查 zlio 的 body_frame 参数)",
            )
            self.dropped += 1
            return
        if msg.cloud.width * msg.cloud.height == 0:
            # 点云与位姿必须成对发出（契约 C1：同一时刻），空帧整帧丢弃。
            self._warn_throttle("empty_cloud", "丢弃该帧: 点云为 0 点")
            self._emit(DiagnosticStatus.WARN, "zlio_bridge:drop", "empty cloud")
            self.dropped += 1
            return

        try:
            raw = _Rigid.from_pose(msg.odometry.pose.pose)
        except ValueError:
            self._warn_throttle("bad_quat", "丢弃该帧: 位姿四元数退化")
            self.dropped += 1
            return

        # 匹配面观测点数：ZLIO 只会在"一个面都没匹配到"时才拒绝更新（filter.cpp:112），
        # 所以 matches 掉到很低时位姿已经在靠纯 IMU 外推 —— 这时它看起来仍然"正常"。
        self.matches_pub.publish(UInt32(data=int(msg.matches)))
        if not msg.lidar_updated:
            self.low_match_frames += 1
            self._warn_throttle(
                "update_rejected",
                f"ZLIO 本帧没有接受点云更新 (matches={msg.matches}, epoch={msg.epoch}): "
                "位姿在纯 IMU 外推，长时间如此会漂",
            )
            self._emit(DiagnosticStatus.WARN, "zlio_bridge:update_rejected",
                       f"matches={msg.matches}")
        elif msg.matches < self.min_matches_warn:
            self.low_match_frames += 1
            self._warn_throttle(
                "few_matches",
                f"匹配面观测点偏少 (matches={msg.matches} < {self.min_matches_warn}): "
                "几何可能退化（正对单面墙/空旷），平移方向会变得不可观",
            )
            self._emit(DiagnosticStatus.WARN, "zlio_bridge:few_matches",
                       f"matches={msg.matches}")

        # 单帧跳变检查：换代的"重置"由锚定负责，这里只看同一代内的突跳。
        epoch_changed = self.epoch is not None and msg.epoch != self.epoch
        if not epoch_changed and self.last_raw is not None:
            dt = (stamp - self.last_raw_stamp).nanoseconds * 1e-9
            jump_pos = math.sqrt(sum((a - b) ** 2 for a, b in zip(raw.t, self.last_raw.t)))
            jump_yaw = _rotation_angle(self.last_raw.q, raw.q)
            pos_limit, yaw_limit = self._frame_jump_limits(dt)
            if jump_pos > pos_limit or jump_yaw > yaw_limit:
                self.jump_events += 1
                self._error_throttle(
                    "raw_jump",
                    "ZLIO 原始位姿单帧跳变 %.3f m / %.3f rad (间隔 %.3f s，阈值 %.2f m / %.2f rad, "
                    "epoch=%d): 这是里程计发散的典型特征（撞击/几何退化/去畸变失效）。"
                    "下游会被原样继承 —— 检查 terrain_map 是否已错位"
                    % (jump_pos, jump_yaw, dt, pos_limit, yaw_limit, msg.epoch),
                )
                self._emit(DiagnosticStatus.ERROR, "zlio_bridge:frame_jump",
                           "%.3f m / %.3f rad" % (jump_pos, jump_yaw))
                if self.reject_implausible_jump:
                    self.rejected_jumps += 1
                    self.dropped += 1
                    return

        if self.t_off is None:
            mount = self._capture_offset(stamp)
            if mount is None:
                # 还没拿到 T_off 就丢帧。绝不发单位变换 —— 那是"看起来在跑"的静默错误
                # （同 sensor_scan_generation.cpp 里 getTransform() 的注释）。
                self.dropped += 1
                return
            # ⚠ 2026-11-05 修正（迁移引入的 bug，见实施记录 §5.5）：
            #   T_odom←lidar(k) = T_off · R_k 要成立，等价于要求"首帧的 odom 位姿 == 安装外参"，
            #   即 T_off · R_0 = T_base←lidar(t0)  ⇒  T_off = T_base←lidar(t0) · R_0⁻¹。
            #   原实现少乘了 R_0⁻¹，隐含假设"ZLIO 首帧位姿 ≈ 单位阵"。
            #   Point-LIO 成立（它的世界系就是首帧机体系），**ZLIO 不成立**：
            #   initialization.cpp 的 alignGravity() 会把世界系转成重力朝 -Z
            #   （`state.rotation = rotation * state.rotation`），所以 R_0 就是那次扶正旋转 ——
            #   仿真雷达装了 30° roll，R_0 就带 30°，少乘逆等于把安装 roll 算两次：
            #   odom 系整体被绕一根水平轴转了约 30°，点云与地图平面歪 30°。
            #   形式与 _anchor() 的换代锚定完全一致（那里本来就是对的）。
            ground_offset = self._capture_ground_offset(stamp)
            if ground_offset is None:
                # 与 mount 一样：拿不到就不猜，宁可丢帧。
                self.dropped += 1
                return
            self.mount = mount
            # ⚠ 补偿作用在 t_off（= odom 对齐量）上：点云与位姿走同一个 t_off，
            # 两者一起平移，几何关系不变，但 odom 的 z 原点回到地面。
            self.t_off = self.initial_pose * ground_offset * mount * raw.inverse()
            self.first_raw = raw
            self.epoch = msg.epoch
            self.get_logger().info(
                f"已捕获 安装外参 T({self.base_frame}←{self.lidar_frame}): "
                f"t=({mount.t[0]:.4f}, {mount.t[1]:.4f}, {mount.t[2]:.4f}) "
                f"q=({mount.q[0]:.4f}, {mount.q[1]:.4f}, {mount.q[2]:.4f}, {mount.q[3]:.4f})"
                f" @ stamp={msg.odometry.header.stamp.sec}."
                f"{msg.odometry.header.stamp.nanosec:09d}"
                + ("（退化: 用最新可用变换，云台此时应为零位）" if self._offset_used_latest else "")
            )
            self.get_logger().info(
                "  首帧 ZLIO 位姿 R_0: 位置 (%.4f, %.4f, %.4f), 相对重力的倾角 %.2f° "
                "(重力对齐后的世界系，非单位阵 → 已按 T_off = T_base←lidar · R_0⁻¹ 抵消)"
                % (raw.t[0], raw.t[1], raw.t[2],
                   math.degrees(math.acos(min(1.0, max(-1.0, abs(raw.q[0])))) * 2.0))
            )
        elif msg.epoch != self.epoch:
            self._anchor(msg.epoch, raw, stamp)

        self.last_raw = raw
        self.last_raw_stamp = stamp

        pose = self.t_off * raw
        if self.planarize_pose and self.mount is not None:
            # 与 loam_interface 的 planarize_pose 语义一致：只压平底盘位姿，再乘回安装外参。
            # ⚠ 这里必须用 mount（T_base←lidar），不能用 t_off —— 后者含 R_0⁻¹，
            # 已经不是安装外参了。
            pose = (pose * self.mount.inverse()).planar() * self.mount

        # 前端随体偏置补偿：把 `odom→gimbal_yaw` 上那个半径 0.15~0.27 m 的圆减掉。
        # 只作用在**输出链**（lidar_odometry/TF）；backend 的因子图用原始位姿
        # （见 `_backend_pose_provider`）。`apply_to_cloud` 决定世界点云是否也挪：
        # 正式配置 false（与先验 PCD 同口径），true 仅供 A/B。
        pose_pub = pose if self.pose_body_offset is None else pose * self.pose_body_offset
        cloud_pose = pose_pub if self.pose_body_offset_apply_to_cloud else pose
        # backend 拿**原始** pose（不含 offset），与适配层发的原始局部点云保持一致；
        # offset 只作用于 pose_pub 这条输出链。
        self._publish(msg, pose_pub, stamp, cloud_pose=cloud_pose, backend_pose=pose)

    def _frame_jump_limits(self, dt):
        # 偶发单帧空点云会让相邻可用位姿时间间隔翻倍；将放宽上限卡在两倍周期，防止长间隔掩盖异常跳变。
        period = self.frame_jump_reference_period
        scale = min(2.0, max(1.0, dt / period)) if period > 0.0 else 1.0
        return self.max_frame_jump_pos * scale, self.max_frame_jump_yaw * scale

    # -- 关键数学 --------------------------------------------------------------
    def _capture_offset(self, stamp):
        """查一次 T(base_frame ← lidar_frame) 并缓存。返回 None 表示还没查到。"""
        timeout = Duration(seconds=self.tf_timeout)
        try:
            stamped = self.tf_buffer.lookup_transform(
                self.base_frame, self.lidar_frame, stamp, timeout
            )
            return _Rigid.from_transform_stamped(stamped)
        except TransformException as ex:
            exact_error = ex

        # 精确时刻查不到时退化为"最新可用变换"是**显式**降级，不是静默回退：
        # 启动阶段云台由 gimbal_spin_gate 锁定在零位，此刻的安装外参与零位等价；
        # 并且只记一次日志 + 在 info 里标注，避免"抓到的 T_off 已经带了自转角"被忽略。
        try:
            stamped = self.tf_buffer.lookup_transform(
                self.base_frame, self.lidar_frame, Time(), timeout
            )
        except TransformException:
            self._warn_throttle(
                "tf_offset",
                f"等待 T({self.base_frame}←{self.lidar_frame}) 以捕获 T_off "
                f"(精确时刻查询失败: {exact_error}); 在此之前丢帧",
            )
            return None
        self._offset_used_latest = True
        return _Rigid.from_transform_stamped(stamped)

    def _capture_ground_offset(self, stamp):
        """把 odom 的 z 原点拉回地面：返回 T(地面补偿) 或 None（还没查到）。

        `ground_frame` 为空时返回单位变换（不做补偿）。否则查
        `T(base_frame <- ground_frame)`，它的 z 是"地面在 base_frame 下方多少"，
        取负得到"base_frame 离地多少"，作为纯 z 平移前乘到 t_off 上。
        """
        if not self.ground_frame:
            return _Rigid()
        timeout = Duration(seconds=self.tf_timeout)
        try:
            stamped = self.tf_buffer.lookup_transform(
                self.base_frame, self.ground_frame, Time(), timeout
            )
        except TransformException:
            self._warn_throttle(
                "tf_ground",
                f"等待 T({self.base_frame}←{self.ground_frame}) 以补偿 odom 的 z，在此之前丢帧",
            )
            return None
        dz = -stamped.transform.translation.z
        self.get_logger().info(
            f"odom z 按 ground_frame={self.ground_frame} 拉回地面: "
            f"base_frame={self.base_frame} 离地 {dz:.4f} m（补偿 {dz:+.4f} m）"
        )
        return _Rigid(t=(0.0, 0.0, dz))

    def _lookup_joint(self, stamp):
        """查 `T(base_frame←ground_frame)`（gimbal_yaw←base_link，即关节角）。

        拿不到就返回 None：靠关节角补断流只是**兜底**，查不到时退回旧锚定（不猜）。
        """
        if not self.ground_frame:
            return None
        try:
            stamped = self.tf_buffer.lookup_transform(
                self.base_frame, self.ground_frame, stamp,
                Duration(seconds=self.tf_timeout),
            )
            return _Rigid.from_transform_stamped(stamped)
        except TransformException as ex:
            self._warn_throttle(
                "epoch_joint",
                f"换代断流补偿查不到 T({self.base_frame}←{self.ground_frame}) @ {stamp}: {ex}",
            )
            return None

    def _on_imu(self, msg):
        """缓存 IMU 角速度（换代断流补偿用，见 `_imu_gap_yaw`）。"""
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if self.imu_samples and stamp <= self.imu_samples[-1][0]:
            return  # 时间倒退/重复：丢弃，别让积分退化
        if self.mount is None:
            return
        omega = msg.angular_velocity
        wz = _quat_rotate(self.mount.q, (omega.x, omega.y, omega.z))[2]
        if not math.isfinite(wz):
            return
        self.imu_samples.append((stamp, wz))
        horizon = stamp - self.epoch_anchor_imu_buffer_ns
        while self.imu_samples and self.imu_samples[0][0] < horizon:
            self.imu_samples.popleft()

    def _on_chassis_imu(self, msg):
        """仿真底盘 IMU 固定在 base_link，和前置雷达 IMU 独立。"""
        self._store_rate(self.chassis_samples, msg.header.stamp, msg.angular_velocity.z)

    def _on_joint_rate(self, msg):
        try:
            wz = msg.velocity[msg.name.index("gimbal_yaw_joint")]
        except (ValueError, IndexError):
            return
        self._store_rate(self.joint_rates, msg.header.stamp, wz)

    def _store_rate(self, samples, stamp, wz):
        t = Time.from_msg(stamp).nanoseconds
        if not math.isfinite(wz) or (samples and t <= samples[-1][0]):
            return
        samples.append((t, wz))
        while samples[0][0] < t - self.epoch_anchor_imu_buffer_ns:
            samples.popleft()

    def _chassis_gap_motion(self, first_stamp):
        """用底盘角速度积分和两端关节 TF 重建雷达绕云台轴的实际运动。"""
        yaw, worst_gap = _imu_gap_yaw(
            self.chassis_samples, self.last_stamp.nanoseconds, first_stamp.nanoseconds
        )
        if yaw is None or not math.isfinite(yaw) or worst_gap > .035:
            return None
        old = self._lookup_joint(self.last_stamp)
        new = self._lookup_joint(first_stamp)
        if old is None or new is None:
            return None
        return self.mount.inverse() * old * _yaw_motion(yaw) * new.inverse() * self.mount

    def _checked_gap_motion(self, first_stamp, candidate, note):
        """交叉核对前置 IMU 与底盘 IMU + 编码器，返回补偿、来源、说明及是否双路确认。"""
        independent = self._chassis_gap_motion(first_stamp)
        if independent is None:
            return (candidate, "imu" if candidate is not None else None,
                    note + "，底盘 IMU 或关节 TF 覆盖不足", False)
        if candidate is None:
            return independent, "chassis+joint", note, False
        error = math.degrees(_rotation_angle(candidate.q, independent.q))
        note += f"，底盘 IMU + 关节角差异 {error:.1f}°"
        if error <= 8.0:
            # 正常采样时优先使用原有前置 IMU 积分。采样稀疏时用底盘和编码器。
            _, gap = _imu_gap_yaw(
                self.imu_samples, self.last_stamp.nanoseconds, first_stamp.nanoseconds)
            if gap <= .035:
                return candidate, "imu+chassis+joint", note, True
            return independent, "chassis+joint+imu", note, True
        delta = _yaw_of((self.mount * independent * self.mount.inverse()).q)
        if _gap_rate_agreement(self.imu_samples, self.chassis_samples, self.joint_rates,
                               self.last_stamp.nanoseconds, first_stamp.nanoseconds, delta):
            return independent, "chassis+joint+imu", note + "，同戳角速度一致", True
        return candidate, "imu", note + "，同戳角速度未通过", False

    def _imu_gap_motion(self, first_stamp):
        """断流 `[last_stamp, first_stamp]` 期间雷达自身转动的 IMU 估计。

        返回 `(motion, note)`；`motion=None` 表示 IMU 不可用（无样本/未覆盖/缺口过大），
        调用方再退回归关节角。
        """
        if not self.epoch_anchor_imu_topic or not self.imu_samples:
            return None, "IMU 无样本"
        yaw, worst_gap = _imu_gap_yaw(
            self.imu_samples, self.last_stamp.nanoseconds, first_stamp.nanoseconds
        )
        if yaw is None:
            return None, "IMU 未覆盖断流区间"
        if worst_gap > self.epoch_anchor_imu_gap_max:
            return None, (
                f"IMU 缺口 {worst_gap:.2f} s > {self.epoch_anchor_imu_gap_max:.2f} s"
            )
        # 断流补偿右乘在雷达位姿上，转轴和杆臂也必须换算回雷达系。
        motion = self.mount.inverse() * _yaw_motion(yaw) * self.mount
        return motion, f"IMU 积分 {math.degrees(yaw):+.1f}°"

    def _anchor(self, new_epoch, first_raw, first_stamp=None):
        """换代锚定（方案 §4.3）：T_off ← T_off · R_last_old · ΔL_gap · R_first_new⁻¹。

        `ΔL_gap` 是断流期间雷达的真实运动：
          * 旧行为（`epoch_anchor_gap_compensation=false`，或断流不在
            `[gap_min, gap_max]` 内）= 单位阵，即假设"停摆期间车没动"；
          * 正常情况用 IMU 积分估这段转动（IMU 就在雷达上，不需要"底盘静止"假设），
            IMU 不覆盖/缺口过大时退回关节角增量（这个才需要底盘静止）。
        2026-11-27 实测（bag real_zloc_1127_222212）：前端因 IMU 断流换代，停摆 2.0 s，
        期间雷达真实转了约 −50°（点云 vs 先验图扫描匹配量的；IMU 积分 −45.4°、关节角
        −46.5°），旧锚定把这段当成 0 —— 后端 SC 找出的 41° 正确修正被
        cumulative-correction-anchor（8°）挡掉，从此一直 LOST。
        """
        previous_epoch = self.epoch
        previous_raw = self.last_raw
        gap_motion = _Rigid()
        gap_s = None
        source = None
        note = "未做断流补偿（补偿关或缺少位姿/时间戳）"
        if (
            self.epoch_anchor_gap_compensation
            and previous_raw is not None
            and first_stamp is not None
            and self.last_stamp is not None
            and self.mount is not None
        ):
            gap_s = (first_stamp - self.last_stamp).nanoseconds * 1e-9
            if self.epoch_anchor_gap_min <= gap_s <= self.epoch_anchor_gap_max:
                candidate, note = self._imu_gap_motion(first_stamp)
                source = "imu" if candidate is not None else None
                # 快速对转时关节增量包含底盘自转，单用它会污染换代锚点。
                # 大角度需要两条独立测量链一致，单路仍受原角度上限约束。
                checked = False
                if self.chassis_samples:
                    candidate, source, note, checked = self._checked_gap_motion(
                        first_stamp, candidate, note)
                elif candidate is None:
                    self.imu_gap_frames += 1
                    joint_old = self._lookup_joint(self.last_stamp)
                    joint_new = self._lookup_joint(first_stamp)
                    if joint_old is not None and joint_new is not None:
                        candidate = _joint_gap_motion(self.mount, joint_old, joint_new)
                        source = "joint"
                        note = (
                            f"{note}，退回关节角 "
                            f"{math.degrees(_yaw_of(candidate.q)):+.1f}°"
                        )
                if candidate is not None:
                    angle_deg = math.degrees(_rotation_angle(candidate.q, (1.0, 0.0, 0.0, 0.0)))
                    if checked or angle_deg <= self.epoch_anchor_max_compensation_deg:
                        gap_motion = candidate
                    else:
                        source = None
                        note = (
                            f"{note}，补偿 {angle_deg:.1f}° 超过上限 "
                            f"{self.epoch_anchor_max_compensation_deg:.0f}°，不补偿"
                        )
                        self.get_logger().warn(f"换代断流 {gap_s:.2f} s: {note}")
            elif gap_s > self.epoch_anchor_gap_max:
                note = f"断流超过上限 {self.epoch_anchor_gap_max:.2f} s，不补偿"
                self.get_logger().warn(
                    f"换代断流 {gap_s:.2f} s > 上限 {self.epoch_anchor_gap_max:.2f} s: "
                    "断得太久（底盘可能真的动了），按旧锚定处理（点云可能整体偏转）"
                )
            elif gap_s < self.epoch_anchor_gap_min:
                note = f"断流 {gap_s:.3f} s < {self.epoch_anchor_gap_min:.2f} s，不补偿"
        if self.anchor_on_epoch_change and previous_raw is not None:
            try:
                self.t_off = _epoch_anchor(self.t_off, previous_raw, first_raw, gap_motion)
            except ValueError:
                self.get_logger().error(
                    "换代锚定失败（位姿退化），保留原 T_off：odom 帧会跳变一次"
                )
            else:
                compensation_deg = math.degrees(abs(_yaw_of(gap_motion.q)))
                if gap_s is not None:
                    detail = (
                        f"断流 {gap_s:.2f} s，补 {compensation_deg:.1f}°"
                        f"（{source}），odom 帧保持连续"
                        if source
                        else f"断流 {gap_s:.2f} s，{note}"
                    )
                else:
                    detail = note
                self.get_logger().warn(
                    f"ZLIO 换代 {previous_epoch} -> {new_epoch}: 已锚定 T_off, {detail}"
                )
                event_text = f"{previous_epoch} -> {new_epoch} (anchored"
                if gap_s is not None:
                    event_text += f", gap={gap_s:.2f}s, comp={compensation_deg:.1f}deg"
                    if source:
                        event_text += f", src={source}"
                self._emit(DiagnosticStatus.OK, "zlio_bridge:epoch", event_text + ")")
        else:
            self.get_logger().warn(
                f"ZLIO 换代 {previous_epoch} -> {new_epoch}: "
                "anchor_on_epoch_change=false, 未锚定 —— odom 帧会发生一次等于已走距离的跳变, "
                "terrain_analysis 的地形图会整体错位"
            )
        self.epoch = new_epoch
        epoch_msg = UInt64()
        epoch_msg.data = int(new_epoch)
        self.epoch_pub.publish(epoch_msg)

    # -- 输出 ------------------------------------------------------------------
    def _publish(self, msg: FrontendFrame, pose: _Rigid, stamp: Time, cloud_pose=None,
                 backend_pose=None):
        """发布 registered_scan + lidar_odometry；backend 模式下再发一份适配观测。

        `pose` 是**输出**位姿（含 `pose_body_offset`，走 lidar_odometry/TF 链）；
        `backend_pose` 是给 backend 的**原始**位姿（不含 offset，与局部点云同系）。

        返回 True 表示这一帧确实发布了（点云变换失败时返回 False，backend 侧也不发，
        避免"导航没有、backend 有"的两套观测）。
        """
        odometry = Odometry()
        odometry.header.stamp = msg.odometry.header.stamp
        odometry.header.frame_id = self.odom_frame
        odometry.child_frame_id = self.lidar_frame
        odometry.pose.pose.position.x = pose.t[0]
        odometry.pose.pose.position.y = pose.t[1]
        odometry.pose.pose.position.z = pose.t[2]
        odometry.pose.pose.orientation.w = pose.q[0]
        odometry.pose.pose.orientation.x = pose.q[1]
        odometry.pose.pose.orientation.y = pose.q[2]
        odometry.pose.pose.orientation.z = pose.q[3]
        # twist / covariance 留零：与 loam_interface 的输出形态一致。
        # 速度由 sensor_scan_generation 对 pose 做差分得到（它的 max_sample_gap /
        # max_position_jump / max_yaw_jump 三个守卫都在那里），这里给一份"二手速度"
        # 只会多一个可能打架的来源。

        stamped = TransformStamped()
        stamped.header.stamp = msg.odometry.header.stamp
        stamped.header.frame_id = self.odom_frame
        stamped.child_frame_id = self.lidar_frame
        # 点云用 cloud_pose（= 未做 pose_body_offset 补偿的原始 pose）：
        # 补偿只修"发布出去的位姿"，不能把点云一起挪，否则旧地图/先验 PCD 的配准会变。
        cloud_pose = pose if cloud_pose is None else cloud_pose
        stamped.transform.translation.x = cloud_pose.t[0]
        stamped.transform.translation.y = cloud_pose.t[1]
        stamped.transform.translation.z = cloud_pose.t[2]
        stamped.transform.rotation.w = cloud_pose.q[0]
        stamped.transform.rotation.x = cloud_pose.q[1]
        stamped.transform.rotation.y = cloud_pose.q[2]
        stamped.transform.rotation.z = cloud_pose.q[3]

        try:
            cloud, clipped, total = _registered_scan(msg.cloud, stamped, self.floor_clip_min_z)
        except Exception as ex:  # noqa: BLE001 - 库异常类型不稳定, 一律按"整帧丢弃"处理
            self._warn_throttle("cloud_transform", f"点云变换失败, 丢弃该帧: {ex}")
            self.dropped += 1
            return False

        if self.floor_clip_min_z is not None:
            if clipped:
                self.clipped_points += clipped
                self.clip_total_points += total
                if total > 0 and clipped > self.floor_clip_warn_ratio * total:
                    self._warn_throttle(
                        "floor_clip",
                        f"地面以下裁剪丢掉 {clipped}/{total} 点 "
                        f"(> {self.floor_clip_warn_ratio:.0%}): 检查 floor_z="
                        f"{self.floor_z:.2f} / floor_clip_margin={self.floor_clip_margin:.2f}",
                    )

        if self.pcd_save_en:
            self._accumulate(cloud)

        self.odom_pub.publish(odometry)
        self.cloud_pub.publish(cloud)
        self.frames += 1
        if self.backend is not None:
            # backend 必须拿**原始**位姿：它的局部点云是原始系，把 offset 加到位姿上
            # 会让"预测点云"和"实测点云"差一个随云台转动的常量（云台一转就冲突）。
            # offset 只走上面的 lidar_odometry/TF 输出链去修发布位姿的圆。
            backend_pose = pose if backend_pose is None else backend_pose
            self.backend.on_frame(msg, self.t_off, backend_pose, None)
        if self.frames == 1 or self.frames % 200 == 0:
            self.get_logger().info(
                f"已转发 {self.frames} 帧 (丢弃 {self.dropped}), epoch={self.epoch}, "
                f"匹配点过少 {self.low_match_frames} 帧, 单帧跳变 {self.jump_events} 次"
                + (f" (拦下 {self.rejected_jumps})" if self.rejected_jumps else "")
                + (
                    f", 地面下裁剪 {self.clipped_points}/{self.clip_total_points} 点"
                    if self.clipped_points
                    else ""
                )
                + (
                    f", IMU 缺样本退关节角 {self.imu_gap_frames} 次"
                    if self.imu_gap_frames
                    else ""
                )
                + f", odom←lidar t=({pose.t[0]:.3f}, {pose.t[1]:.3f}, {pose.t[2]:.3f})"
            )
        # 换代断流补偿的计时基准：只记录**确实发布**的帧（丢弃帧不算，否则断流被低估）。
        self.last_stamp = stamp
        return True


    # ------------------------------------------------------------------
    # PCD 落盘（等价 Point-LIO 的 pcd_save）
    # ------------------------------------------------------------------
    def _accumulate(self, cloud):
        xyz = _cloud_xyz(cloud)
        if xyz is None or len(xyz) == 0:
            return
        self._pcd_chunks.append(xyz)
        self._pcd_frames += 1
        if len(self._pcd_chunks) >= self.pcd_merge_frames:
            self._merge_chunks()

    def _merge_chunks(self):
        """把新到的帧并进累积体素，控制内存。"""
        if not self._pcd_chunks:
            return
        arr = np.concatenate(self._pcd_chunks) if len(self._pcd_chunks) > 1 else self._pcd_chunks[0]
        self._pcd_chunks = []
        if self._pcd_points is not None and len(self._pcd_points):
            arr = np.concatenate([self._pcd_points, arr])
        if self.pcd_voxel_leaf > 0.0 and len(arr):
            keys = np.round(arr / self.pcd_voxel_leaf).astype(np.int64)
            _, idx = np.unique(keys, axis=0, return_index=True)
            arr = arr[np.sort(idx)]
        self._pcd_points = arr

    def save_pcd_if_enabled(self):
        if not self.pcd_save_en:
            return
        try:
            self._merge_chunks()
            pts = self._pcd_points
            if pts is None or len(pts) < self.pcd_save_min_points:
                self.get_logger().warn(
                    "累积点云只有 %d 点（阈值 %d），不落盘"
                    % (0 if pts is None else len(pts), self.pcd_save_min_points)
                )
                return
            path = os.path.abspath(os.path.expanduser(self.pcd_save_path))
            os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
            with open(path, "wb") as stream:
                header = (
                    "# .PCD v0.7 - Point Cloud Data file format\n"
                    "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
                    "WIDTH %d\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA binary\n"
                    % (len(pts), len(pts))
                )
                stream.write(header.encode("ascii"))
                stream.write(pts.astype(np.float32).tobytes())
            self.get_logger().info(
                "累积点云已落盘: %s (%d 点, %d 帧, 体素 %.2f m)"
                % (path, len(pts), self._pcd_frames, self.pcd_voxel_leaf)
            )
        except Exception as ex:  # noqa: BLE001 - 落盘失败不能掩盖真正的退出原因
            self.get_logger().error("累积点云落盘失败: %s" % ex)


def _cloud_xyz(cloud):
    """从 PointCloud2 里取出 (N,3) float32 的 xyz；字段缺失返回 None。"""
    if np is None:
        return None
    offsets = {f.name: f.offset for f in cloud.fields}
    if not {"x", "y", "z"} <= set(offsets):
        return None
    step = cloud.point_step
    count = cloud.width * cloud.height
    if step <= 0 or count <= 0:
        return None
    raw = np.frombuffer(cloud.data, dtype=np.uint8)
    if raw.size < count * step:
        count = raw.size // step
        if count <= 0:
            return None
    arr = raw[: count * step].reshape(count, step)
    out = np.empty((count, 3), dtype=np.float32)
    for i, key in enumerate(("x", "y", "z")):
        off = offsets[key]
        out[:, i] = arr[:, off:off + 4].copy().view(np.float32).ravel()
    finite = np.isfinite(out).all(axis=1)
    return out[finite]


def main(args=None):
    # 先等正在执行的桥接回调退出，再关 ROS 上下文，避免回调仍在发布时销毁发布器。
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        node = ZlioBridge()
    except Exception as ex:  # noqa: BLE001 - 参数错误要让启动直接失败, 不要静默跑空
        print(f"[zlio_bridge] 初始化失败: {ex}", file=sys.stderr)
        rclpy.shutdown()
        return 1
    # backend 模式：reset 代理的服务回调要等前端服务回复，回复回调必须在另一个线程
    # 执行，单线程执行器会自锁死。非 backend 模式保持原来的单线程语义不变。
    executor = None
    if node.backend is not None:
        from rclpy.executors import MultiThreadedExecutor

        executor = MultiThreadedExecutor(num_threads=3)
        executor.add_node(node)
        spin = executor.spin
    else:
        spin = lambda: rclpy.spin(node)  # noqa: E731 - 两种模式只差执行器
    try:
        spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if executor is not None:
            executor.shutdown()
        # Ctrl-C / SIGINT 走后正常落盘（与 Point-LIO 的 pcd_save 同一语义：
        # kill -9 不会执行到这里，这一趟的累积点云就丢了）。
        node.save_pcd_if_enabled()
        if node.backend is not None:
            frames, predictions, resets = node.backend.summary()
            node.get_logger().info(
                f"backend 输入适配统计: 帧={frames} 预测={predictions} reset={resets}"
            )
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
