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

"""`zlio_bridge` 的坐标数学回归（纯数学，不需要 ROS 图、不启节点）。

钉住的是那次**迁移引入的 bug**（实施记录 §5.5）：

    首帧 T_off 必须是  M · R_0⁻¹，不是 M

其中 `M = T_base←lidar(t0)` 是安装外参，`R_0` 是 ZLIO 首帧位姿。少乘 `R_0⁻¹` 等价于假设
`R_0 ≈ 单位阵`——Point-LIO 成立，**ZLIO 不成立**（`initialization.cpp` 的 `alignGravity()`
把世界系扶正到重力朝 -Z，于是 `R_0` 带上了雷达的安装倾角，仿真里 30° roll）。

判据（本测试的断言）：

1. `T_off · R_0 · M⁻¹ == I` —— 首帧的 odom→base_link 位姿必须是单位阵（契约 C3）；
2. 用旧的 `T_off = M` 时，同一个量会是一个**约 30° 的旋转**（就是"odom 系被转了 30°"）；
3. 之后各帧满足 `T_off · R_k · M_k⁻¹` 只反映底盘的真实运动，不含那 30° 常量；
4. 换代锚定 `T_off ← T_off·R_last·R_first⁻¹` 在 `R_0 ≠ I` 时仍然保持连续；
5. 换代断流补偿（`_imu_gap_yaw` / `_joint_gap_motion`）把停摆期间雷达的真实转动补回去，
   补偿后的残差落进后端 8° 的修正门槛（bag real_zloc_1127_222212 的 −44° 停摆）。
"""

import math
import sys
import types
from collections import deque
from pathlib import Path
from types import SimpleNamespace

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_ROOT / "scripts"))

from rclpy.time import Time  # noqa: E402

from zlio_bridge import (  # noqa: E402
    ZlioBridge,
    _Rigid,
    _clip_below,
    _epoch_anchor,
    _gap_rate_agreement,
    _imu_gap_yaw,
    _joint_gap_motion,
    _quat_inverse,
    _quat_rotate,
    _registered_scan,
    _yaw_motion,
    _yaw_of,
)


def _assert(condition, message):
    if not condition:
        raise AssertionError(message)


def quat_from_rpy(roll, pitch, yaw):
    """ZYX 欧拉角（rad）→ 四元数 (w, x, y, z)。"""
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


def angle_between(a, b):
    """两个姿态之间的旋转角（rad）。"""
    dot = abs(sum(x * y for x, y in zip(a.q, b.q)))
    return 2.0 * math.acos(min(1.0, max(-1.0, dot)))


def identity():
    return _Rigid()


# 仿真的真实几何：雷达装在云台上，相对 base_link 有 30° roll（+ 63° yaw 的安装朝向）。
MOUNT = _Rigid(quat_from_rpy(math.radians(30.0), 0.0, math.radians(63.0)),
               (0.032, 0.187, 0.456))
# ZLIO 首帧：世界系被 alignGravity() 扶正，所以 R_0 带着雷达相对重力的倾角（≈ 30° roll），
# 再叠上出生时的车体航向。
R0 = _Rigid(quat_from_rpy(math.radians(30.0), 0.0, math.radians(25.0)), (0.0, 0.0, 0.0))


def test_first_frame_pose_is_identity():
    """核心不变量：首帧的 odom→base_link 必须是单位阵。"""
    t_off = MOUNT * R0.inverse()             # ← 修好之后的写法
    base_at_first = (t_off * R0) * MOUNT.inverse()
    _assert(
        angle_between(base_at_first, identity()) < 1e-9,
        "首帧 base 位姿应为单位阵，实际差 %.3f°"
        % math.degrees(angle_between(base_at_first, identity())),
    )
    _assert(
        math.sqrt(sum(v * v for v in base_at_first.t)) < 1e-9,
        "首帧 base 平移应为 0，实际 %r" % (base_at_first.t,),
    )


def test_old_formula_leaves_a_30_degree_tilt():
    """旧写法（少乘 R_0⁻¹）必须能把那次倾斜复现出来 —— 这就是当初观察到的现象。

    * 纯 roll 30° 的首帧位姿 → 残留倾斜**正好 30°**，绕一根水平轴（与实跑一致）；
    * 一般首帧位姿（roll 30° + yaw 25°）→ 残留倾斜 = `R_0` 的旋转角 ≈ 38.9°
      （共轭不改变旋转角），其中 roll 分量仍是 30°。
    """
    # 子用例 1：雷达装在 30° roll 的云台上、出生朝向为 0
    r0_pure_roll = _Rigid(quat_from_rpy(math.radians(30.0), 0.0, 0.0), (0.0, 0.0, 0.0))
    base = (MOUNT * r0_pure_roll) * MOUNT.inverse()
    tilt = math.degrees(angle_between(base, identity()))
    _assert(
        abs(tilt - 30.0) < 1e-6,
        "纯 roll 30° 的首帧应残留 30.0° 倾斜，实际 %.4f°" % tilt,
    )
    # 倾斜轴必须是水平的（z 分量≈0）—— 实跑看到的"绕一根水平轴转 30°"
    sin_half = math.sqrt(max(0.0, 1.0 - base.q[0] ** 2))
    if sin_half > 1e-9:
        _assert(
            abs(base.q[3]) / sin_half < 1e-6,
            "倾斜轴应是水平的，实际 z 分量 %.3e" % (base.q[3] / sin_half),
        )

    # 子用例 2：一般情形下，残留倾斜的角度 == R_0 的旋转角
    base = (MOUNT * R0) * MOUNT.inverse()
    tilt = math.degrees(angle_between(base, identity()))
    r0_angle = math.degrees(angle_between(R0, identity()))
    _assert(
        abs(tilt - r0_angle) < 1e-6 and tilt > 25.0,
        "残留倾斜应等于 R_0 的旋转角 %.2f°，实际 %.2f°" % (r0_angle, tilt),
    )


def test_relative_motion_is_unaffected():
    """修好之后，相邻帧之间的**相对**运动必须与 ZLIO 给的一致（不能顺手改坏尺度）。"""
    t_off = MOUNT * R0.inverse()
    for yaw_delta in (0.05, 0.10, -0.20):
        # 底盘原地转 yaw_delta（rad）：雷达系随之转同样的角度
        r_k = _Rigid(quat_from_rpy(0.0, 0.0, yaw_delta), (0.0, 0.0, 0.0)) * R0
        base_k = (t_off * r_k) * MOUNT.inverse()
        expected = _Rigid(quat_from_rpy(0.0, 0.0, yaw_delta), (0.0, 0.0, 0.0))
        _assert(
            angle_between(base_k, expected) < 1e-9,
            "底盘转了 %.2f rad，重建出来却是 %.3f°"
            % (yaw_delta, math.degrees(angle_between(base_k, expected))),
        )


def test_epoch_anchor_stays_continuous_with_non_identity_r0():
    """换代锚定与 R_0 无关：R_0 ≠ I 时锚定后仍然连续。"""
    t_off = MOUNT * R0.inverse()
    # 老代次最后一帧：底盘转了 0.3 rad
    r_last_old = _Rigid(quat_from_rpy(0.0, 0.0, 0.3), (1.0, 0.0, 0.0)) * R0
    pose_before = t_off * r_last_old
    # 新代次第一帧：ZLIO 换了世界系，又做了一次 alignGravity → 原始位姿带 30° roll、位置归零
    r_first_new = _Rigid(quat_from_rpy(math.radians(30.0), 0.0, 0.0), (0.0, 0.0, 0.0))
    t_off_new = t_off * r_last_old * r_first_new.inverse()
    pose_after = t_off_new * r_first_new
    _assert(
        angle_between(pose_after, pose_before) < 1e-9
        and math.sqrt(sum((a - b) ** 2 for a, b in zip(pose_after.t, pose_before.t))) < 1e-9,
        "换代锚定后位姿应连续",
    )


def test_epoch_anchor_gap_motion_keeps_the_real_rotation():
    """断流补偿：新代次首帧位姿 = 老代次末帧位姿 · 断流期间的真实运动。"""
    t_off = MOUNT * R0.inverse()
    r_last_old = _Rigid(quat_from_rpy(0.0, 0.0, 0.3), (1.0, 0.0, 0.0)) * R0
    r_first_new = _Rigid(quat_from_rpy(math.radians(30.0), 0.0, 0.0), (0.0, 0.0, 0.0))
    # 2026-11-27 bag real_zloc_1127_222212：停摆 2 s 期间云台把雷达世界 yaw 转了 −32°。
    gap_motion = _Rigid(quat_from_rpy(0.0, 0.0, math.radians(-32.0)))
    pose_before = t_off * r_last_old
    pose_expected = pose_before * gap_motion

    t_off_new = _epoch_anchor(t_off, r_last_old, r_first_new, gap_motion)
    pose_after = t_off_new * r_first_new
    _assert(
        angle_between(pose_after, pose_expected) < 1e-9
        and math.sqrt(sum((a - b) ** 2 for a, b in zip(pose_after.t, pose_expected.t))) < 1e-9,
        "断流补偿后，新代次首帧位姿应等于老位姿叠加断流期间的真实运动（而不是原地不动）",
    )
    # 不补偿（旧行为）时，两者恰好差这 32° —— 这就是"点云整体被转掉"的量。
    t_off_old = _epoch_anchor(t_off, r_last_old, r_first_new)
    _assert(
        abs(math.degrees(angle_between(t_off_old * r_first_new, pose_expected)) - 32.0) < 1e-6,
        "旧锚定（假设没动）应正好少算断流期间的 32°",
    )


def test_epoch_anchor_without_gap_motion_is_the_old_formula():
    """默认 gap_motion=None 时与旧公式逐位一致（回退路径）。"""
    t_off = MOUNT * R0.inverse()
    r_last_old = _Rigid(quat_from_rpy(0.0, 0.0, 0.3), (1.0, 0.0, 0.0)) * R0
    r_first_new = _Rigid(quat_from_rpy(math.radians(30.0), 0.0, 0.0))
    expected = t_off * r_last_old * r_first_new.inverse()
    got = _epoch_anchor(t_off, r_last_old, r_first_new)
    _assert(angle_between(got, expected) < 1e-12, "gap_motion 省略时应等于旧锚定")


def test_joint_gap_motion_is_minus_the_joint_rotation():
    """关节角 +30°（云台相对底盘）→ 底盘静止时雷达世界 yaw −30°。"""
    joint_old = _Rigid()
    joint_new = _Rigid(quat_from_rpy(0.0, 0.0, math.radians(30.0)))
    motion = _joint_gap_motion(_Rigid(), joint_old, joint_new)
    _assert(
        abs(math.degrees(_yaw_of(motion.q)) + 30.0) < 1e-6,
        f"雷达应在世界系里反向转 30°，实际 {math.degrees(_yaw_of(motion.q)):.3f}°",
    )
    # 真实安装外参（30° roll + 63° yaw）下，共轭不改变转角：仍是 30°。
    motion_real = _joint_gap_motion(MOUNT, joint_old, joint_new)
    _assert(
        abs(math.degrees(angle_between(motion_real, identity())) - 30.0) < 1e-6,
        "安装外参共轭后旋转角应保持 30°",
    )


def test_joint_gap_motion_is_identity_when_joint_is_unchanged():
    """关节没动（或没有关节）时补偿必须是单位阵，不能凭空加旋转。"""
    joint = _Rigid(quat_from_rpy(0.0, 0.0, math.radians(-12.0)), (0.01, -0.02, 0.03))
    motion = _joint_gap_motion(MOUNT, joint, joint)
    _assert(
        angle_between(motion, identity()) < 1e-12
        and math.sqrt(sum(a * a for a in motion.t)) < 1e-12,
        "同一关节角下补偿应为单位阵",
    )


def _imu_ramp(rate_rad_s, duration_s, step_s=0.005, start_ns=1_000_000_000, hole=None):
    """构造 (stamp_ns, wz) 序列；`hole=(t0_s, t1_s)` 表示这段时间没有样本。"""
    samples = []
    t = 0.0
    while t <= duration_s + 1e-9:
        if hole is None or not (hole[0] <= t < hole[1]):
            samples.append((start_ns + int(round(t * 1e9)), rate_rad_s))
        t += step_s
    return samples


def test_imu_gap_yaw_integrates_the_gimbal_rotation():
    """云台以 −1.6 rad/s 转了 1 s，取中间 0.8 s → 积分 = −1.28 rad，无缺口。"""
    samples = _imu_ramp(-1.6, 1.0)
    start = samples[0][0] + 100_000_000
    stop = samples[0][0] + 900_000_000
    yaw, worst_gap = _imu_gap_yaw(samples, start, stop)
    _assert(abs(yaw + 1.6 * 0.8) < 1e-6, f"IMU 积分应为 −1.28 rad，实际 {yaw:.6f}")
    _assert(abs(worst_gap - 0.005) < 1e-6, f"最坏间隔应是采样步长，实际 {worst_gap:.6f}")


def test_imu_gap_yaw_interpolates_the_endpoints():
    """端点不在样本上时按线性插值取角速度（梯形积分仍是解析解）。"""
    samples = [(0, 0.0), (1_000_000_000, -1.0)]  # 角速度从 0 线性降到 −1 rad/s
    yaw, worst_gap = _imu_gap_yaw(samples, 250_000_000, 750_000_000)
    # 两端插值到 −0.25 / −0.75 rad/s，梯形 = (0.25+0.75)/2 × 0.5 s = −0.25 rad
    _assert(abs(yaw + 0.25) < 1e-9, f"插值+梯形积分应为 −0.25 rad，实际 {yaw:.9f}")
    _assert(abs(worst_gap - 0.5) < 1e-9, f"整段都是插值段，最坏间隔应是 0.5 s，实际 {worst_gap}")


def test_imu_gap_yaw_reports_a_sampling_hole():
    """采样中间断 0.2 s：积分照算（匀速时仍精确），但要把最坏间隔报出来。"""
    samples = _imu_ramp(-1.6, 1.0, hole=(0.3, 0.5))
    base = samples[0][0]
    yaw, worst_gap = _imu_gap_yaw(samples, base + 100_000_000, base + 900_000_000)
    _assert(abs(yaw + 1.6 * 0.8) < 1e-6, f"匀速下断流不影响积分，实际 {yaw:.6f}")
    _assert(
        abs(worst_gap - 0.2) < 0.006,
        f"应报出 0.2 s 的采样缺口，实际 {worst_gap:.4f}",
    )


def test_imu_gap_yaw_needs_coverage():
    """样本覆盖不到断流区间就返回 None，让调用方退回归关节角（绝不外推）。"""
    samples = _imu_ramp(-1.6, 0.4)          # 只有 0..0.4 s 的样本
    base = samples[0][0]
    yaw, _ = _imu_gap_yaw(samples, base, base + 900_000_000)
    _assert(yaw is None, "区间尾部没有样本时必须返回 None")
    yaw, _ = _imu_gap_yaw(samples, base - 100_000_000, base + 100_000_000)
    _assert(yaw is None, "区间头部没有样本时必须返回 None")


def test_imu_gap_yaw_is_zero_for_an_empty_interval():
    """断流为 0 或为负（时间戳异常）时必须是零旋转，不能凭空补。"""
    samples = _imu_ramp(-1.6, 1.0)
    _assert(_imu_gap_yaw(samples, 500_000_000, 500_000_000)[0] == 0.0, "零长度断流应为 0")
    _assert(_imu_gap_yaw(samples, 500_000_000, 400_000_000)[0] == 0.0, "负长度断流应为 0")


def test_epoch_anchor_with_imu_compensation_covers_the_measured_gap():
    """复现 bag real_zloc_1127_222212 的换代：补偿后残差必须落在后端门槛（8°）内。

    实测：停摆 2.0 s 期间雷达真实转 −44°（扫描匹配量出来的），IMU 积分 −39.4°，
    关节角增量只有 −34.3°。旧锚定（不补）差 44°，后端 8° 的修正门槛永远过不去。
    """
    t_off = MOUNT * R0.inverse()
    r_last_old = _Rigid(quat_from_rpy(0.0, 0.0, math.radians(120.0)), (1.0, 0.0, 0.0)) * R0
    r_first_new = _Rigid(quat_from_rpy(math.radians(30.0), 0.0, math.radians(9.0)))
    pose_before = t_off * r_last_old
    truth = math.radians(-44.0)

    # 停摆 2.0 s，IMU 积分 −39.4°（实测值）。
    gap_ns = 2_000_000_000
    rate = math.radians(-39.4) / 2.0
    yaw, _ = _imu_gap_yaw([(0, rate), (gap_ns, rate)], 0, gap_ns)
    _assert(
        abs(math.degrees(yaw) + 39.4) < 1e-6,
        f"IMU 积分应是 −39.4°，实际 {math.degrees(yaw):.3f}°",
    )
    compensated = _epoch_anchor(t_off, r_last_old, r_first_new, _yaw_motion(yaw)) * r_first_new
    frozen = _epoch_anchor(t_off, r_last_old, r_first_new) * r_first_new
    expected = pose_before * _yaw_motion(truth)
    residual_comp = math.degrees(angle_between(compensated, expected))
    residual_frozen = math.degrees(angle_between(frozen, expected))
    _assert(
        residual_comp < 8.0,
        f"IMU 补偿后残差应 < 8°（后端门槛），实际 {residual_comp:.1f}°",
    )
    _assert(
        residual_frozen > 40.0 and residual_comp < residual_frozen,
        f"旧锚定应差 ~44°（实际 {residual_frozen:.1f}°），且补偿必须把它压下去",
    )


class _AnchorScope:
    """给 `ZlioBridge._anchor` 当 `self` 用（不建 ROS 节点、不启执行器）。"""

    def __init__(self, **fields):
        self.__dict__.update(fields)
        self.events = []
        self.warns = []
        self.epoch_pub = types.SimpleNamespace(publish=lambda msg: None)
        self._logger = types.SimpleNamespace(
            warn=self.warns.append, info=self.warns.append, error=self.warns.append
        )

    def get_logger(self):
        return self._logger

    def _emit(self, status, name, text):
        self.events.append((name, text))

    def _imu_gap_motion(self, first_stamp):
        return ZlioBridge._imu_gap_motion(self, first_stamp)

    def _chassis_gap_motion(self, first_stamp):
        return ZlioBridge._chassis_gap_motion(self, first_stamp)

    def _checked_gap_motion(self, first_stamp, candidate, note):
        return ZlioBridge._checked_gap_motion(self, first_stamp, candidate, note)


def _anchor_scope(**overrides):
    """复现 bag real_zloc_1127_222212 的换代：末帧在 0 s，首帧在 2.0 s。"""
    mount = _Rigid(quat_from_rpy(0.0, 0.0, math.radians(63.0)))
    fields = dict(
        epoch=0,
        last_raw=_Rigid(quat_from_rpy(0.0, 0.0, math.radians(120.0)), (1.0, 2.0, 0.0)) * R0,
        t_off=mount * R0.inverse(),
        mount=mount,
        last_stamp=Time(nanoseconds=0),
        epoch_anchor_gap_compensation=True,
        epoch_anchor_gap_min=0.05,
        epoch_anchor_gap_max=5.0,
        epoch_anchor_max_compensation_deg=120.0,
        epoch_anchor_imu_topic="livox/imu",
        epoch_anchor_imu_gap_max=0.25,
        imu_samples=deque(),
        chassis_samples=deque(),
        joint_rates=deque(),
        imu_gap_frames=0,
        anchor_on_epoch_change=True,
        _lookup_joint=lambda stamp: None,
    )
    fields.update(overrides)
    return _AnchorScope(**fields)


FIRST_STAMP = Time(nanoseconds=2_000_000_000)


def test_sparse_front_imu_matches_encoders_at_acquisition_time():
    # The gimbal stops 10 ms into one 250 ms hole. Connecting the two
    # front samples linearly mis-estimates the integrated angle by > 8 deg.
    stop = FIRST_STAMP.nanoseconds
    body = _imu_ramp(8., 2., start_ns=0)
    joint = [(t, -8. - (2.6 if t < 1_260_000_000 else 0.)) for t, _ in body]
    front = [(t, v+8.) for t, v in joint if t % 250_000_000 == 0]
    delta = -2.6*1.2575
    assert abs(_imu_gap_yaw(front, 0, stop)[0] - delta) > math.radians(8.)
    assert _gap_rate_agreement(front, body, joint, 0, stop, delta)
    assert not _gap_rate_agreement(front, body, joint, 0, stop, delta+.2)
    assert not _gap_rate_agreement(front, body, joint[30:], 0, stop, delta)
    assert not _gap_rate_agreement(front[2:], body, joint, 0, stop, delta)
    wrong = [(t, v+(.4 if i % 2 else -.4)) for i, (t, v) in enumerate(front)]
    assert not _gap_rate_agreement(wrong, body, joint, 0, stop, delta)


def test_spinning_epoch_needs_independent_agreement_for_large_yaw():
    # In 2 s the chassis turns more than twice, the gimbal turns -165 degrees.
    yaw = math.radians(-165.)
    first_raw = _Rigid()
    for error, missing, expect in ((3., False, True), (14., False, False),
                                   (0., True, False)):
        chassis = _imu_ramp(8., 2., start_ns=0)
        scope = _anchor_scope(
            mount=MOUNT, imu_samples=deque(_imu_ramp((yaw+math.radians(error))/2, 2.,
                                                      step_s=.25, start_ns=0)),
            chassis_samples=deque(v for v in chassis if not missing or v[0] > 200_000_000),
            _lookup_joint=lambda stamp: _yaw_motion(16.-yaw if stamp.nanoseconds else 0.))
        previous = scope.t_off * scope.last_raw
        ZlioBridge._anchor(scope, 1, first_raw, FIRST_STAMP)
        motion = MOUNT.inverse() * _yaw_motion(yaw) * MOUNT if expect else _Rigid()
        expected = previous * motion
        assert angle_between(scope.t_off, expected) < 1.e-7
        assert max(abs(a-b) for a, b in zip(scope.t_off.t, expected.t)) < 1.e-8
        assert ("src=chassis+joint+imu" in scope.events[-1][1]) == expect


def test_tilted_imu_gap_uses_mount_axis_and_lever_arm():
    for roll in (-30.0, 0.0, 30.0):
        mount = _Rigid(quat_from_rpy(math.radians(roll), 0.0, 1.1), (0.12, -0.06, 0.08))
        scope = _anchor_scope(mount=mount, epoch_anchor_imu_buffer_ns=3_000_000_000)
        x, y, z = _quat_rotate(mount.inverse().q, (0.0, 0.0, -0.5))
        for stamp in range(0, 2_000_000_001, 100_000_000):
            msg = types.SimpleNamespace(
                header=types.SimpleNamespace(stamp=Time(nanoseconds=stamp).to_msg()),
                angular_velocity=types.SimpleNamespace(x=x, y=y, z=z))
            ZlioBridge._on_imu(scope, msg)
        delta, _ = scope._imu_gap_motion(FIRST_STAMP)
        expected = _yaw_motion(-1.0) * mount
        actual = mount * delta
        assert angle_between(actual, expected) < 1e-7
        assert max(abs(a - b) for a, b in zip(actual.t, expected.t)) < 1e-9


def test_anchor_prefers_the_imu_integral():
    """IMU 覆盖断流区间时，锚定必须按 IMU 积分补，而不是退回关节角。"""
    scope = _anchor_scope(
        # 200 Hz 的角速度样本：2 s × −0.5 rad/s = −1.0 rad
        imu_samples=deque(_imu_ramp(-0.5, 2.0, start_ns=0)),
        _lookup_joint=lambda stamp: _Rigid(quat_from_rpy(0.0, 0.0, math.radians(30.0))),
    )
    first_raw = _Rigid(quat_from_rpy(math.radians(30.0), 0.0, math.radians(9.0)))
    t_off_before = scope.t_off
    ZlioBridge._anchor(scope, 1, first_raw, FIRST_STAMP)
    expected = (t_off_before * scope.last_raw) * _yaw_motion(-1.0)
    got = scope.t_off * first_raw
    _assert(
        math.degrees(angle_between(got, expected)) < 1e-6,
        f"应按 IMU 的 −1.0 rad 锚定，实际差 "
        f"{math.degrees(angle_between(got, expected)):.3f}°",
    )
    _assert(scope.events and "src=imu" in scope.events[-1][1], f"事件应标注来源: {scope.events}")
    _assert(scope.imu_gap_frames == 0, "IMU 可用时不应记退化计数")
    _assert(scope.epoch == 1, "换代后 epoch 应更新")


def test_anchor_falls_back_to_the_joint_when_the_imu_hole_is_too_big():
    """IMU 缺口超过 imu_gap_max 时退回关节角（并记一次退化计数）。"""
    scope = _anchor_scope(
        imu_samples=deque(_imu_ramp(-0.5, 2.0, start_ns=0)),
        epoch_anchor_imu_gap_max=0.001,         # 采样间隔 5 ms > 1 ms → 判定缺口过大
        # 断流期间关节从 0 转到 +30°（=> 雷达世界 yaw −30°）
        _lookup_joint=lambda stamp: (
            _Rigid() if stamp.nanoseconds == 0
            else _Rigid(quat_from_rpy(0.0, 0.0, math.radians(30.0)))
        ),
    )
    first_raw = _Rigid(quat_from_rpy(math.radians(30.0), 0.0, math.radians(9.0)))
    t_off_before = scope.t_off
    ZlioBridge._anchor(scope, 1, first_raw, FIRST_STAMP)
    motion = _joint_gap_motion(
        scope.mount,
        _Rigid(),
        _Rigid(quat_from_rpy(0.0, 0.0, math.radians(30.0))),
    )
    expected = (t_off_before * scope.last_raw) * motion
    got = scope.t_off * first_raw
    _assert(
        math.degrees(angle_between(got, expected)) < 1e-6,
        "IMU 缺口过大时应按关节角（−30°）补偿",
    )
    _assert(scope.imu_gap_frames == 1, "应记一次 IMU 退化")
    _assert(scope.events and "src=joint" in scope.events[-1][1], f"事件应标注 joint: {scope.events}")


def test_anchor_frozen_when_both_sources_are_missing():
    """IMU 和关节角都拿不到时退回旧行为（不猜），并在日志里说清楚。"""
    scope = _anchor_scope()
    first_raw = _Rigid(quat_from_rpy(math.radians(30.0), 0.0, math.radians(9.0)))
    t_off_before = scope.t_off
    ZlioBridge._anchor(scope, 1, first_raw, FIRST_STAMP)
    expected = t_off_before * scope.last_raw * first_raw.inverse()   # 旧公式
    _assert(angle_between(scope.t_off, expected) < 1e-12, "无任何观测量时必须保持旧锚定")
    _assert(any("不补偿" in w or "IMU 无样本" in w for w in scope.warns), f"应给出告警: {scope.warns}")
    _assert(all("src=" not in e[1] for e in scope.events), "没有补偿时不应标注来源")


def test_planarize_uses_mount_not_t_off():
    """planarize 分支必须用安装外参 M，而不是含 R_0⁻¹ 的 T_off。"""
    t_off = MOUNT * R0.inverse()
    # 用 T_off 当安装外参去"压平再乘回"会算错；这里只钉住"两者确实不同"这个前提。
    _assert(
        angle_between(t_off, MOUNT) > math.radians(5.0),
        "T_off 与安装外参不应该相等（否则说明 R_0⁻¹ 没生效）",
    )


def test_pose_body_offset_cancels_the_residual():
    """`pose_body_offset_xyz` 的语义与**符号**（2026-11-13 加，实车云台自转画圈）。

    症状：前端在"云台绕偏轴自转"时给出的位姿带一个**随体**常量偏置 c_true，于是
    `odom→gimbal_yaw` 画一个半径 = |残差| 的圆（实测 0.145~0.150 m）。本参数把该偏置
    从**发布出去的位姿**上右乘减掉：

        pose_pub = pose · T(c_corr)          c_corr = −R_Aᵀ · 残差(水平)

    钉住三件事：

    1. 不补偿时 `pose·A⁻¹` 的平移画半径为 |d| 的圆；
    2. 用上面那个 c_corr 后圆消失（< 1 mm）—— **符号反了会加倍**（这是最容易错的）；
    3. 补偿只应移动"发布出去的位姿"；世界点云走 ZLIO 原始位姿（
       `pose_body_offset_apply_to_cloud: false`）。2026-11-24 实车实测：true 时
       `registered_scan` 相对锚点有 R≈9.6 cm 的平移绕圈、车位姿只有 R≈1.8 cm，
       障碍物绕车体转；false 后现场绕圈消失。
    """
    mount_true = (
        _Rigid(quat_from_rpy(math.radians(-30.0), 0.0, math.radians(63.0)),
               (0.12081, -0.056721, 0.346388))
        * _Rigid(t=(0.011, 0.02329, -0.04412))   # livox_frame -> livox_imu（URDF 的 −extrinsic_T）
    )
    ground = _Rigid(t=(0.0, 0.0, 0.26805))
    c_true = (-0.10, -0.09, 0.0)                 # 前端"随体偏置"的真值
    first = mount_true * _Rigid(t=c_true)        # 首帧（云台 0 位）前端给的位姿
    t_off = ground * mount_true * first.inverse()

    count = 72
    angles = [2.0 * math.pi * i / count for i in range(count)]

    def body(phi):
        return _Rigid(quat_from_rpy(0.0, 0.0, phi), (0.0, 0.0, 0.0)) * first

    def published(phi, correction):
        pose = t_off * body(phi) * _Rigid(t=correction)
        return pose * mount_true.inverse()

    def lock(points):
        """锁相分量 d = mean(R(−φ)·(p − 质心))；整圈采样时质心即圆心。"""
        mean_x = sum(p[0] for p in points) / len(points)
        mean_y = sum(p[1] for p in points) / len(points)
        d = [0.0, 0.0]
        for (x, y, _), phi in zip(((p[0] - mean_x, p[1] - mean_y, 0.0) for p in points), angles):
            cos_a, sin_a = math.cos(-phi), math.sin(-phi)
            d[0] += cos_a * x - sin_a * y
            d[1] += sin_a * x + cos_a * y
        return (d[0] / len(points), d[1] / len(points))

    raw_points = [published(phi, (0.0, 0.0, 0.0)).t for phi in angles]
    residual = lock(raw_points)
    residual_radius = math.hypot(residual[0], residual[1])
    _assert(residual_radius > 0.10,
            f"不补偿时应当画一个明显的圆，实测半径 {residual_radius:.4f} m")

    # 工具打印的就是这个式子：c_corr = −R_Aᵀ·[d, 0]
    body_vector = _quat_rotate(_quat_inverse(mount_true.q), (residual[0], residual[1], 0.0))
    correction = (-body_vector[0], -body_vector[1], -body_vector[2])
    fixed_points = [published(phi, correction).t for phi in angles]
    fixed = lock(fixed_points)
    fixed_radius = math.hypot(fixed[0], fixed[1])
    _assert(fixed_radius < 1e-3,
            f"按 −R_Aᵀ·d 补偿后残差应≈0，实测 {fixed_radius:.4f} m")

    wrong = [published(phi, (-correction[0], -correction[1], -correction[2])).t
             for phi in angles]
    wrong_radius = math.hypot(*lock(wrong))
    _assert(wrong_radius > residual_radius * 1.5,
            f"符号反了残差应当变大（实测 {wrong_radius:.4f} m），说明这个符号不能随手改")

    # 修正确实改变了"发布出去的位姿"（所以必须只作用在位姿上，点云另走 cloud_pose）
    shift = math.dist(published(0.0, (0.0, 0.0, 0.0)).t, published(0.0, correction).t)
    _assert(shift > 0.05, f"补偿应当移动发布出去的位姿（实测只动了 {shift:.4f} m）")


def test_mapping_and_nav_share_the_same_pose_body_offset():
    """建图与导航必须用同一条 zlio_bridge 补偿链。

    地图是"点云 + 位姿"一起建出来的：如果建图时没补随体偏置、导航时补了（或反过来，
    或补偿值不同），地图里固化的那部分和导航实时补掉的那部分会打架 —— 表现就是
    定位在 map 里整体偏/转一个常量，`--no-reloc` 下尤其明显。

    偏移量表达在**雷达/IMU 体坐标系**，与 base_frame 选谁无关，所以两份配置必须逐项一致。

    2026-11-24 起两份都用 pose-only（`apply_to_cloud: false`）：偏置只修位姿，世界点云
    走 ZLIO 原始位姿；旧的 true 会把 ~9.6 cm 的圆周补偿带进世界点云，障碍物跟着绕圈。
    """
    import yaml

    workspace_root = PACKAGE_ROOT.parents[3]
    real_dir = workspace_root / "src" / "bringup" / "srm27_nav_bringup" / "config" / "real" / "current"

    def settings(name, required):
        with open(real_dir / name, encoding="utf-8") as stream:
            document = yaml.safe_load(stream)
        section = (document.get("zlio_bridge") or {}).get("ros__parameters")
        if section is None:
            _assert(not required, f"{name} 缺少 zlio_bridge 段")
            return ([0.0, 0.0, 0.0], True, "base_link", "")
        return (
            [float(v) for v in section.get("pose_body_offset_xyz", [0.0, 0.0, 0.0])],
            bool(section.get("pose_body_offset_apply_to_cloud", True)),
            str(section.get("base_frame", "base_link")),
            str(section.get("ground_frame", "")),
        )

    nav_offset, nav_cloud, nav_base, nav_ground = settings(
        "nav2_params_srm_minco_fakeyaw.yaml", required=True)
    map_offset, map_cloud, map_base, map_ground = settings("mapping_params.yaml", required=True)
    _assert(nav_offset == map_offset,
            f"建图与导航的 pose_body_offset_xyz 不一致：nav={nav_offset} mapping={map_offset}")
    _assert(nav_cloud == map_cloud,
            f"建图与导航的 pose_body_offset_apply_to_cloud 不一致：nav={nav_cloud} "
            f"mapping={map_cloud}")
    _assert(nav_base == map_base,
            f"建图与导航的 zlio_bridge.base_frame 不一致：nav={nav_base} mapping={map_base}")
    _assert(nav_ground == map_ground,
            f"建图与导航的 zlio_bridge.ground_frame 不一致：nav={nav_ground} "
            f"mapping={map_ground}")
    _assert(not nav_cloud,
            "apply_to_cloud=true 会把 pose 的圆周补偿带进世界点云（2026-11-24 实测 "
            "registered_scan R≈9.6 cm、车位姿 R≈1.8 cm），正式配置应为 false")


def test_frame_jump_limits_account_for_a_single_missing_frame():
    profile = SimpleNamespace(max_frame_jump_pos=1.0, max_frame_jump_yaw=0.5,
                              frame_jump_reference_period=0.05)
    assert ZlioBridge._frame_jump_limits(profile, 0.05) == (1.0, 0.5)
    # 复现 UL 运动与避障过程中实测到的合法位姿时间间隔。
    for dt, yaw in ((0.09, 0.540), (0.094, 0.578)):
        _, limit = ZlioBridge._frame_jump_limits(profile, dt)
        assert 0.5 < yaw < limit
    assert ZlioBridge._frame_jump_limits(profile, 0.3) == (2.0, 1.0)
    profile.frame_jump_reference_period = 0.0
    assert ZlioBridge._frame_jump_limits(profile, 0.094) == (1.0, 0.5)


def _make_cloud(rows, frame_id="odom"):
    """`[(x, y, z, intensity), ...]` → PointCloud2；布局与 bridge 输出一致（xyz+intensity）。"""
    from std_msgs.msg import Header
    from sensor_msgs.msg import PointCloud2, PointField
    from sensor_msgs_py import point_cloud2

    header = Header()
    header.frame_id = frame_id
    return point_cloud2.create_cloud(
        header,
        [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
        ],
        rows,
    )


def test_registered_scan_transforms_before_clipping_and_keeps_stamp():
    from geometry_msgs.msg import TransformStamped
    from sensor_msgs_py import point_cloud2

    fields = _make_cloud([(0., 0., 0., 0.)]).fields[:3]
    transform = TransformStamped()
    transform.header.stamp.sec = 8
    transform.header.frame_id = "odom"
    transform.transform.rotation.w = 0.0
    transform.transform.rotation.x = 1.0
    transform.transform.translation.z = 0.5
    local = point_cloud2.create_cloud(transform.header, fields,
                                      [(1., 2., 0.5), (3., 4., 1.), (5., 6., -1.)])
    output, removed, total = _registered_scan(local, transform, 0.)
    points = point_cloud2.read_points_numpy(output)
    assert output.header == transform.header
    assert (removed, total) == (1, 3)
    assert tuple(field.name for field in output.fields) == ("x", "y", "z", "intensity")
    assert points.tolist() == [[1., -2., 0., 0.], [5., -6., 1.5, 0.]]
    original = _make_cloud([(1., 2., 0.5, 42.)])
    transformed, _, _ = _registered_scan(original, transform, None)
    assert point_cloud2.read_points_numpy(transformed).tolist() == [[1., -2., 0., 42.]]


def test_registered_scan_preserves_padded_input_and_nonstandard_offsets():
    import struct
    from geometry_msgs.msg import TransformStamped
    from sensor_msgs_py import point_cloud2
    from sensor_msgs.msg import PointCloud2, PointField

    transform = TransformStamped()
    transform.header.frame_id = "odom"
    transform.transform.rotation.w = 1.0
    transform.transform.translation.z = 0.25
    for offset in (0, 4):
        fields = [PointField(name=name, offset=offset+4*i, datatype=PointField.FLOAT32, count=1)
                  for i, name in enumerate("xyz")]
        raw = bytearray(60)
        for i, z in enumerate((-1., 0., 2.)):
            struct.pack_into("<fff", raw, 20*i+offset, 1., 2., z)
        cloud = PointCloud2(height=1, width=3, fields=fields, point_step=20, row_step=60,
                            data=bytes(raw))
        output, removed, total = _registered_scan(cloud, transform, 0.)
        assert (removed, total) == (1, 3)
        assert bytes(cloud.data) == raw
        assert point_cloud2.read_points_numpy(output).tolist() == [
            [1., 2., .25, 0.], [1., 2., 2.25, 0.]]


def test_clip_below_drops_floor_reflections_and_keeps_fields():
    """2026-11-27：光面地板的墙面镜像点（z<0）要精确丢掉，intensity 跟着自己的点走。

    实车 01:27 bag：过道中段 4035 个点在 z<0，按 z→−z 翻上去到真实墙面点的 3D 距离
    中位数 4.2 cm、100% < 15 cm —— 墙关于地面 z=0 的镜像，不是噪声。这就是这条裁剪
    要吃掉的东西。判据：
      * 阈值取 `floor_z - margin`，恰好等于阈值的点**保留**（>=）；
      * NaN 的 z 一并丢掉（本来就是无效点）；
      * 除 xyz 外的字段（intensity）、header、point_step 原样保留。
    """
    from sensor_msgs_py import point_cloud2

    cloud = _make_cloud([
        (1.0, 2.0, -0.60, 1.0),        # 反射点
        (1.0, 2.0, -0.20, 2.0),        # 反射点
        (1.0, 2.0, float("nan"), 6.0),  # 无效点：一并丢
        (1.0, 2.0, -0.15, 3.0),        # 边界：>= 阈值 → 保留
        (1.0, 2.0, 0.02, 4.0),         # 地面
        (1.0, 2.0, 1.50, 5.0),         # 墙
    ])
    clipped, removed, total = _clip_below(cloud, -0.15)
    _assert(
        removed == 3 and total == 6 and clipped.width == 3,
        f"应丢 3/6 点，实际 {removed}/{total} → width {clipped.width}",
    )
    points = list(point_cloud2.read_points(
        clipped, field_names=("x", "y", "z", "intensity"), skip_nans=True))
    kept_z = [p[2] for p in points]
    _assert(
        len(kept_z) == 3
        and all(abs(a - b) < 1e-6 for a, b in zip(kept_z, (-0.15, 0.02, 1.50))),
        f"保留的 z 不对: {kept_z}",
    )
    _assert(
        [p[3] for p in points] == [3.0, 4.0, 5.0],
        f"intensity 没有跟着自己的点走: {[p[3] for p in points]}",
    )
    _assert(
        clipped.header.frame_id == "odom"
        and clipped.point_step == 16
        and len(clipped.fields) == 4
        and clipped.height == 1,
        "裁剪后必须保留 header / 字段布局 / point_step",
    )


def test_clip_below_disabled_is_a_no_op():
    """默认关（None/NaN）时逐位返回原点云 —— 不能悄悄改变现网行为。"""
    cloud = _make_cloud([(0.0, 0.0, -5.0, 0.0), (0.0, 0.0, 1.0, 0.0)])
    for value in (None, float("nan")):
        out, removed, total = _clip_below(cloud, value)
        _assert(out is cloud and removed == 0 and total == 0,
                f"min_z={value!r} 时不应改点云")


def test_clip_below_all_below_gives_empty_cloud():
    """整帧都在地面以下（如掉进地下的极端帧）→ 宽度 0，但不能返回 None。"""
    cloud = _make_cloud([(0.0, 0.0, -1.0, 0.0), (0.0, 0.0, -0.5, 0.0)])
    out, removed, total = _clip_below(cloud, -0.15)
    _assert(
        removed == 2 and total == 2 and out.width == 0 and out.height == 1
        and out.row_step == 0 and len(out.data) == 0,
        "全丢时应该是合法的空点云（width=0, height=1）",
    )


def test_clip_below_keeps_cloud_when_nothing_is_below():
    """没有点在地面以下 → 返回原对象，不做无谓的拷贝（20 Hz 下别白搬数据）。"""
    cloud = _make_cloud([(0.0, 0.0, 0.0, 0.0), (0.0, 0.0, 1.0, 0.0)])
    out, removed, total = _clip_below(cloud, -0.15)
    _assert(out is cloud and removed == 0 and total == 2,
            f"没有可丢的点时应原样返回（实际 removed={removed}, total={total}）")


def test_floor_clip_config_matches_between_mapping_and_nav():
    """建图与导航的地面以下裁剪必须同值：地图里固化的与导航实时丢的必须是同一刀。

    建图时打开：避免光面地板的墙面镜像被累积进先验 PCD；导航时打开：RViz/scan-to-map
    干净。两边 floor_z/margin 不一致会在建图与导航之间制造一个常量高度差，和
    `pose_body_offset_xyz` 一样属于"必须成对"的参数。
    """
    import yaml

    workspace_root = PACKAGE_ROOT.parents[3]
    real_dir = workspace_root / "src" / "bringup" / "srm27_nav_bringup" / "config" / "real" / "current"

    def clip(name):
        with open(real_dir / name, encoding="utf-8") as stream:
            document = yaml.safe_load(stream)
        section = (document.get("zlio_bridge") or {}).get("ros__parameters") or {}
        return (
            bool(section.get("floor_clip_enabled", False)),
            float(section.get("floor_z", 0.0)),
            float(section.get("floor_clip_margin", 0.15)),
        )

    nav = clip("nav2_params_srm_minco_fakeyaw.yaml")
    mapping = clip("mapping_params.yaml")
    _assert(nav == mapping, f"建图/导航地面以下裁剪不一致: nav={nav} mapping={mapping}")
    _assert(nav[0], "实车导航应打开地面以下裁剪（2026-11-27 光面地板镜像）")
    _assert(nav[2] > 0.0, "floor_clip_margin 应 > 0，否则会切到真实地面/墙脚")


def test_sim_disturbance_is_a_common_rigid_step_around_the_sensor():
    from random import Random
    from sim_disturbance import random_delta

    rng = Random(23)
    for _ in range(50):
        dx, dy, yaw = random_delta(rng)
        assert .42 <= math.hypot(dx, dy) <= .64 and 3. <= abs(yaw) <= 6.
        node = SimpleNamespace(t_off=_Rigid(t=(27., -17., 0.)) * R0, last_raw=MOUNT)
        old = node.t_off * node.last_raw
        ZlioBridge.perturb_odometry(node, dx, dy, yaw)
        new = node.t_off * node.last_raw
        assert math.dist(new.t, (old.t[0]+dx, old.t[1]+dy, old.t[2])) < 1.e-10
        assert abs(angle_between(old, new) - math.radians(abs(yaw))) < 1.e-10
        assert node.last_raw is MOUNT
        anchored = _epoch_anchor(node.t_off, MOUNT, R0) * R0
        assert math.dist(new.t, anchored.t) < 1.e-10


def test_sim_disturbance_one_shot_cooldown_and_stale_state():
    from unittest.mock import Mock
    from sim_disturbance import SimDisturbance

    node = Mock(backend_enabled=True, epoch=0, _session_epoch=0)
    node.get_parameter.return_value.value = False
    session = "sim_0123456789abcdef"
    try:
        SimDisturbance(node, session, True)
        raise AssertionError('wall-clock service must not be created')
    except ValueError:
        node.create_service.assert_not_called()
    node.get_parameter.return_value.value = True
    d = SimDisturbance(node, session, True)

    def feed(t, status="NORMAL"):
        node.get_clock.return_value.now.return_value.nanoseconds = round(t*1.e9)
        node.last_stamp.nanoseconds = round((t-.03)*1.e9)
        d.on_state(SimpleNamespace(data=f'status={status};epoch=0;stamp_ns={node.last_stamp.nanoseconds};'
                                       'tf_published=true;tf_frozen=false;pose_trusted=true'))
        d.tick()

    for i in range(80):
        feed(1. + i/10.)
    node.perturb_odometry.assert_not_called()
    feed(9.)
    node.perturb_odometry.assert_called_once()
    assert d.last['automatic'] and not d.automatic
    assert not d.trigger(None, SimpleNamespace()).success
    feed(9.1, 'LOST')
    for i in range(85):
        feed(9.2 + i/10.)
    node.perturb_odometry.assert_called_once()
    assert 'lost_s' in d.last and 'trusted_s' in d.last
    node._session_epoch = 1
    assert not d.trigger(None, SimpleNamespace()).success
    node._session_epoch = 0
    d.wall -= 2.
    assert not d.trigger(None, SimpleNamespace()).success
    feed(17.7)
    assert d.trigger(None, SimpleNamespace()).success and d.last['sequence'] == 2


def test_imu_guard_marks_only_replaced_samples_when_enabled():
    from imu_saturation_guard import ImuSaturationGuard
    from sensor_msgs.msg import Imu
    for enabled in (False, True):
        samples = []
        scope = SimpleNamespace(
            samples=0, saturated=0, worst=0., replaced=0, last_good=None, last_good_time=None,
            report_variance=enabled, max_acceleration=30., max_hold_sec=.5,
            get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1000000)),
            _warn_throttle=lambda *args: None, publisher=SimpleNamespace(publish=samples.append))
        for force in (9.81, 200., 1000., 10.):
            msg = Imu()
            msg.linear_acceleration.z = force
            msg.angular_velocity.z = -2.617
            ImuSaturationGuard._on_imu(scope, msg)
        assert [m.linear_acceleration.z for m in samples] == [9.81, 9.81, 9.81, 10.]
        assert all(m.angular_velocity.z == -2.617 for m in samples)
        expected = [0., 10000., 90000., 0.] if enabled else [0.] * 4
        for i in range(9):
            assert [m.linear_acceleration_covariance[i] for m in samples] == (
                expected if i in (0, 4, 8) else [0.] * 4)


def main():
    tests = [
        test_imu_guard_marks_only_replaced_samples_when_enabled,
        test_sim_disturbance_is_a_common_rigid_step_around_the_sensor,
        test_sim_disturbance_one_shot_cooldown_and_stale_state,
        test_first_frame_pose_is_identity,
        test_old_formula_leaves_a_30_degree_tilt,
        test_relative_motion_is_unaffected,
        test_epoch_anchor_stays_continuous_with_non_identity_r0,
        test_epoch_anchor_gap_motion_keeps_the_real_rotation,
        test_epoch_anchor_without_gap_motion_is_the_old_formula,
        test_joint_gap_motion_is_minus_the_joint_rotation,
        test_joint_gap_motion_is_identity_when_joint_is_unchanged,
        test_imu_gap_yaw_integrates_the_gimbal_rotation,
        test_imu_gap_yaw_interpolates_the_endpoints,
        test_imu_gap_yaw_reports_a_sampling_hole,
        test_imu_gap_yaw_needs_coverage,
        test_imu_gap_yaw_is_zero_for_an_empty_interval,
        test_epoch_anchor_with_imu_compensation_covers_the_measured_gap,
        test_tilted_imu_gap_uses_mount_axis_and_lever_arm,
        test_anchor_prefers_the_imu_integral,
        test_anchor_falls_back_to_the_joint_when_the_imu_hole_is_too_big,
        test_anchor_frozen_when_both_sources_are_missing,
        test_planarize_uses_mount_not_t_off,
        test_pose_body_offset_cancels_the_residual,
        test_mapping_and_nav_share_the_same_pose_body_offset,
        test_frame_jump_limits_account_for_a_single_missing_frame,
        test_registered_scan_transforms_before_clipping_and_keeps_stamp,
        test_clip_below_drops_floor_reflections_and_keeps_fields,
        test_clip_below_disabled_is_a_no_op,
        test_clip_below_all_below_gives_empty_cloud,
        test_clip_below_keeps_cloud_when_nothing_is_below,
        test_floor_clip_config_matches_between_mapping_and_nav,
    ]
    for test in tests:
        test()
        print(f"[OK] {test.__name__}")
    print(f"\n全部通过: {len(tests)} 项")
    return 0


if __name__ == "__main__":
    sys.exit(main())
