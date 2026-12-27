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

"""SRM 机器人描述包。

几何、安装外参和 URDF/SDF 生成集中在本包，仿真与实车不再各自维护一份模型。
"""

import math
import os
import struct
from pathlib import Path

import yaml

MODEL_FILES = {
    "legacy": "srm27_sentry_geometry.yaml",
    "cos": "srm27_sentry_cos_geometry.yaml",
    "dongshao": "srm27_sentry_dong_geometry.yaml",
}
DEFAULT_MODEL = "legacy"


def get_share_directory():
    """返回本包 share 目录（源码树运行时同样可用）。"""
    try:
        from ament_index_python.packages import get_package_share_directory

        return get_package_share_directory("srm27_robot_description")
    except Exception:  # pragma: no cover - 未安装时回退到源码树
        return os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def default_model():
    return os.getenv("SRM27_ROBOT_MODEL") or (
        "custom" if os.getenv("SRM27_SENTRY_GEOMETRY") else DEFAULT_MODEL)


def get_geometry_file(model=None):
    """显式车模优先；保留原先通过环境变量指定自定义 YAML 的入口。"""
    model = default_model() if model is None else model
    if model == "custom" and os.getenv("SRM27_SENTRY_GEOMETRY"):
        return os.path.abspath(os.environ["SRM27_SENTRY_GEOMETRY"])
    if model not in MODEL_FILES:
        raise ValueError(f"未知机器人模型: {model!r}，请选择 legacy、cos 或 dongshao")
    return os.path.join(get_share_directory(), "config", MODEL_FILES[model])


def model_launch_actions():
    """在展开 TF、参数及子进程之前选定同一套车模（含真值里程计）。"""
    from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
    from launch.substitutions import LaunchConfiguration

    choices = list(MODEL_FILES)
    if os.getenv("SRM27_SENTRY_GEOMETRY"):
        choices.append("custom")
    return [
        DeclareLaunchArgument("robot_model", default_value=default_model(), choices=choices,
                              description="机器人模型：legacy 老哨兵 / cos COS 哨兵 / dongshao 洞哨"),
        SetEnvironmentVariable("SRM27_ROBOT_MODEL", LaunchConfiguration("robot_model")),
        DeclareLaunchArgument("dongshao_mode", default_value=os.getenv("SRM27_DONGSHAO_MODE", "normal"),
                              choices=["normal", "passage"], description="洞哨运行姿态"),
        SetEnvironmentVariable("SRM27_DONGSHAO_MODE", LaunchConfiguration("dongshao_mode")),
    ]


def load_geometry(path=None, *, model=None, real=False, dongshao_mode=None):
    """每次独立加载，禁止实车安装角或临时标定污染仿真。"""
    geometry_file = path or get_geometry_file(model)
    with open(geometry_file, encoding="utf-8") as handle:
        geometry = yaml.safe_load(handle)
    if geometry.get("robot", {}).get("name") == "srm27_sentry_dong":
        from .dongshao_runtime import adapt_geometry
        geometry = adapt_geometry(geometry, dongshao_mode or os.getenv("SRM27_DONGSHAO_MODE", "normal"))
        geometry["dongshao"]["geometry_file"] = str(Path(geometry_file).resolve())
    if real:
        lidar = geometry["lidar"]
        for key in ("xyz", "rpy"):
            if "real_" + key in lidar:
                lidar[key] = lidar["real_" + key]
    return geometry


def yaw_origin(config):
    """云台 yaw 轴在底盘坐标系的原点。旧模型用简化底盘顶面。"""
    chassis = config["chassis"]
    return (config.get("yaw_envelope") or {}).get("origin_xyz", [
        0.0, 0.0, float(chassis["center_z"]) + float(chassis["length"]) / 2.0])


def scan_context_height(geometry, *, real=False, imu_height=None):
    """仿真后端使用雷达壳体帧；实车使用 livox_imu，历史地图按建包标定值。"""
    lidar = geometry["lidar"]
    if not real:
        return float(lidar["xyz"][2])
    if "real_scan_context_height" in lidar:
        return float(lidar["real_scan_context_height"])
    if imu_height is None:
        raise ValueError("未标定 Scan Context 高度，需要传入实车 IMU 安装高度")
    return float(imu_height)


def check_prior_height(bundle, expected):
    """与后端 scan_context/storage.cpp 的 v1 描述子头、容差一致。"""
    header = struct.Struct("<4sIIBBiiddd")
    path = Path(bundle) / "sc_descriptors.bin"
    with path.open("rb") as stream:
        data = stream.read(header.size)
    if len(data) != header.size:
        raise ValueError(f"先验地图包描述子头不完整: {path}")
    magic, version, *_, height = header.unpack(data)
    if magic != b"YXCS" or version != 1:
        raise ValueError(f"不支持的先验地图包版本: {path}")
    if not abs(height - expected) < 1e-6:
        raise ValueError(f"地图包 {bundle} 的 Scan Context 高度 {height:g} m 与当前车模 "
                         f"{expected:g} m 不符，请选匹配的地图包或关闭先验约束")


def sim_control(geometry):
    """从唯一车模配置读取仿真执行与制动参数，兼容旧车模。"""
    control = geometry.get("control", {})
    reference = load_geometry(os.path.join(
        get_share_directory(), "config", "srm27_sentry_cos_geometry.yaml"))["control"]
    values = {}
    for name, default in reference.items():
        if name.startswith("sim_"):
            value = float(control.get(name, default))
            if not math.isfinite(value) or value < 0.0 or (
                    value == 0.0 and name not in ("sim_actuation_delay", "sim_reaction_margin")):
                raise ValueError(f"无效的仿真动力学参数 {name}: {value}")
            values[name] = value
    return values
