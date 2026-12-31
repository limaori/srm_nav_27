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

"""SRM 仿真导航入口。

数据流（fakeyaw 转换平移，独立输入底盘角速度）::

    MINCO/Nav2（gimbal_yaw_fake，只出 vx/vy）──cmd_vel_nav_fake──► fake_vel_transform
        ──cmd_vel_nav_body──► srm_cmd_mux ◄── rotation_cmd（决策层底盘 wz）
                                  └──cmd_vel_sim──► 适配器 ──► Gazebo
                                                     （插件按云台关节角把 vx/vy 旋到底盘）

2026-11-12：仿真与实车链对齐（云台系）。导航的"车"是云台 `gimbal_yaw`：
`odom -> gimbal_yaw` 只依赖固定外参，TF 树反过来（URDF `gimbal_is_root:=true`）。
导航**只出平移**（`yaw_policy.mode=xy_only`），底盘 `wz` 由决策层发
`rotation_cmd`，在 `srm_cmd_mux` 里合成。有窄段配置时，`passage_rotation` 先仲裁
决策自转与 MINCO 通道对正请求。
云台系导航必须走 fakeyaw 转换（`use_fakeyaw_transform:=False` 会直接报错）。

两个开关必须与参数文件一致，本入口按 `params_file` 的文件名给出默认值，并在启动时
核对/打印最终速度链：

* `use_fakeyaw_transform`：是否启用 fake_vel_transform（唯一链路，必须为 True）。
* `command_frame`：MINCO 的速度命令坐标系；本链路是 `gimbal_yaw_fake`。

其余约定：

* 复用现有点云转换、地形分析、定位与 Nav2 启动链路。机器人参考系统一为
  gimbal_yaw_fake（与 odom 平行、朝向稳定）；定位与里程计用真实云台 gimbal_yaw。
* 速度出口由 `cmd_vel_nav_topic` 决定，再由 srm_cmd_mux 合成 cmd_vel_sim；底盘执行由
  srm27_gazebo_simulator 的 SRM 速度插件负责（`velocity_command_frame:=gimbal`）。
* 本入口默认同时启动 Gazebo 和底盘控制。脚本分标签页启动 Gazebo 时传
  start_simulation:=False，确保仿真实例只有一个。

用法：
  ros2 launch srm27_nav_bringup nav_srm_simulation_launch.py \\
    world:=rmuc_2027

  # 云台系迁移链路（空场 + 真值里程计）
  ros2 launch srm27_nav_bringup nav_srm_simulation_launch.py \\
    truth_odom:=True params_file:=.../nav2_params_srm_fakeyaw.yaml
"""

import math
import os
from pathlib import Path
import sys
import tempfile

import yaml

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetLaunchConfiguration,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression, TextSubstitution
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml
from srm27_robot_description import (
    check_prior_height, load_geometry, model_launch_actions, scan_context_height, sim_control, yaw_origin,
)
from srm27_gazebo_simulator.scene import Scene, load_yaml, select_scene

# 速度限幅的合并模块装在 lib/<包名> 下（scripts/srm_speed_limits.py），
# 预检脚本与本 launch 共用同一份实现。
_SCRIPTS_DIR = os.path.join(
    get_package_prefix("srm27_nav_tools"), "lib", "srm27_nav_tools"
)
_PASSAGE_SCRIPTS_DIR = os.path.join(
    get_package_prefix("srm27_passage"), "lib", "srm27_passage"
)
for _dir in (_SCRIPTS_DIR, _PASSAGE_SCRIPTS_DIR):
    if _dir not in sys.path:
        sys.path.insert(0, _dir)

from srm_passage import (  # noqa: E402
    block_low_passages as _block_low_passages,
    configure_passage_goal_recovery,
    configure_passages,
    passage_geometry,
    passage_spin_guard_node,
)
from srm_speed_limits import SpeedLimitParams  # noqa: E402

#: fakeyaw 迁移链上 Nav2 的输出话题（fake_vel_transform 的输入）。
FAKEYAW_NAV_TOPIC = "cmd_vel_nav_fake"
#: fake 转换后的车体系速度话题（mux 的 nav_topic）。
FAKEYAW_MUX_TOPIC = "cmd_vel_nav_body"


def _as_bool(value):
    return str(value).strip().lower() in ("1", "true", "yes", "on")


def _scene_for_robot(scene, geometry):
    """场地净高不能截短车体；低通道按整组停用，不加载降高控制和通行放宽层。"""
    config = dict(scene)
    collision = geometry["collision"]
    # 兼容旧场景字段，但不再用 CAD 包络选取或校验导航半径。
    config.pop("navigation_use_mesh_envelope", None)
    height = collision.get("terrain_vehicle_height", collision["overall_height"])
    if 0 < config.get("terrain_vehicle_height", height) < collision["overall_height"]:
        config["terrain_vehicle_height"] = height
    folded = passage_geometry(scene, geometry)["collision"]
    height = folded.get("terrain_vehicle_height", folded["overall_height"])
    surfaces = config.get("passage_surfaces", [])
    if any(len(row) >= 2 and row[1] <= height for row in surfaces):
        config.pop("passage_model", None)
    return config


def _resolve_simulation_scene(context):
    share = get_package_share_directory("srm27_gazebo_simulator")
    bringup = get_package_share_directory("srm27_nav_bringup")
    settings = context.launch_configurations
    selected = select_scene(
        share, os.path.join(share, "maps"), os.path.join(bringup, "map/simulation"),
        world=settings["world"], map_value=settings["map"],
        config_file=settings["sim_config_file"], require_map=not _as_bool(settings["slam"]))
    values = {"world": selected.world, "map": str(selected.map_file or ""),
              "sim_config_file": str(selected.scene.path)}
    geometry = load_geometry(model=settings.get("robot_model"),
                             dongshao_mode=settings.get("dongshao_mode", "normal"))
    scene = _scene_for_robot(selected.scene.data, geometry)
    slam = _as_bool(settings["slam"])
    if _as_bool(settings.get("block_passages", "False")):
        scene.pop("passage_model", None)
    has_passages = not slam and bool(scene.get("passage_model"))
    if not slam and selected.map_file:
        blocked_passages = (
            selected.scene.data.get("passage_model", []) if not has_passages else [])
        values["map"] = _block_low_passages(selected.map_file, blocked_passages)
    if has_passages and not settings["mux_spin_topic"]:
        raise ValueError("狗洞地图需要 rotation_cmd 输入以仲裁底盘航向")
    values["passage_rotation_enabled"] = str(has_passages)
    values["selected_spin_topic"] = (
        "passage/rotation_cmd" if has_passages else settings["mux_spin_topic"])
    for axis, value in zip(("x", "y", "yaw"), selected.origin):
        name = f"map_to_odom_{axis}"
        values[name] = settings[name] or str(value)
    values["use_scene_odom_origin"] = (
        settings["use_scene_odom_origin"] or ("True" if selected.paired else "False"))
    if not settings["prior_pcd_file"]:
        map_name = selected.world
        if selected.map_file and selected.map_file.parent.name != "simulation":
            map_name = selected.map_file.stem
        prior = Path(share) / "maps" / "pcd" / f"{map_name}_mapframe.pcd"
        legacy_prior = Path(bringup) / "pcd" / "simulation" / f"{selected.world}.pcd"
        values["prior_pcd_file"] = str(prior if prior.is_file() else legacy_prior)
    lio = _as_bool(settings["use_lio_odometry"])
    gicp = _as_bool(settings["use_pcd_localization"])
    truth = _as_bool(settings["truth_odom"])
    backend = _as_bool(settings["use_zlocalization_backend"])
    prior = _as_bool(settings["zlocalization_prior_enabled"])
    guard = _as_bool(settings.get("localization_guard", "False"))
    automatic = _as_bool(settings.get("localization_auto_recovery", "False"))
    if guard and (not backend or has_passages or not _as_bool(settings["use_sim_time"])):
        raise ValueError("localization_guard 仅用于启用后端且无通道的仿真场景")
    if guard:
        prefix = Path(get_package_prefix("srm27_minco_controller"))
        if not (prefix / "share/srm27_minco_controller/localization_guard_v1").is_file():
            raise ValueError("已安装的控制器不支持 localization_guard，请先完成同版本构建")
    if automatic and (not guard or settings["zlocalization_backend_config"]):
        raise ValueError("自动恢复试验要求 localization_guard 和自动生成的仿真配置")
    values.update(use_lio_odometry=str(lio), use_pcd_localization=str(gicp), slam=str(slam),
                  use_zlocalization_backend=str(backend))
    if sum((lio, gicp, slam, truth)) > 1:
        raise ValueError("truth_odom、use_lio_odometry、use_pcd_localization、slam 互斥")
    if backend and (not lio or settings["odometry_frontend"] != "zlio"):
        raise ValueError("定位后端要求 use_lio_odometry:=True 和 odometry_frontend:=zlio")
    if not backend and (any(_as_bool(settings[name]) for name in (
            "zlocalization_prior_enabled", "zlocalization_prior_initialization_only",
            "zlocalization_loop_enabled", "zlocalization_uwb_enabled")) or any(
                settings[name] for name in ("zlocalization_prior_map", "zlocalization_backend_config",
                                            "zlocalization_trajectory_directory"))):
        raise ValueError("先验地图、回环、UWB 和后端配置要求 use_zlocalization_backend:=True")
    if _as_bool(settings["zlocalization_prior_initialization_only"]) and not prior:
        raise ValueError("zlocalization_prior_initialization_only 需要启用先验定位")
    if (lio or slam) and settings["odometry_frontend"] == "zlio":
        get_package_prefix("frontend")
        lidar = geometry["lidar"]
        zlio = load_yaml(settings["zlio_config"])
        default_zlio = Path(bringup) / "config/simulation/zlio_mid360.yaml"
        if (selected.world == "rmul_2027" and settings.get("robot_model") == "dongshao"
                and Path(settings["zlio_config"]).resolve() == default_zlio.resolve()):
            # 红方出生点靠近短墙，细分启动窗口的拟合体素，保留各方向的独立平面。
            zlio["initialization"]["optimization"]["voxel_size"] = 0.3
        if (settings.get("robot_model") == "legacy"
                and Path(settings["zlio_config"]).resolve() == default_zlio.resolve()):
            # 老哨兵倾装雷达的远处端墙回波稀疏，建图和导航都用 0.5 m 根体素，
            # 让跨线回波能拟面，约束沿墙方向。
            zlio["map"]["voxel_size"] = 0.5
        zlio["sensor"].update(minimum_range=float(lidar["range_min"]),
                              maximum_range=float(lidar["range_max"]))
        zlio["sensor"]["body_from_lidar"]["translation"] = [0.0, 0.0, float(lidar.get("scan_offset_z", 0.03))]
        with tempfile.NamedTemporaryFile(mode="w", suffix=".yaml", delete=False) as stream:
            yaml.safe_dump(zlio, stream)
            values["zlio_config"] = stream.name
        values["zlio_body_frame"] = lidar["link_name"]
    if backend:
        backend_share = Path(get_package_share_directory("srm27_zlocalization_backend"))
        bundle = settings["zlocalization_prior_map"] or selected.prior_bundle(Path(share) / "maps")
        if prior:
            if not bundle:
                raise ValueError("场景没有配套先验地图包；请指定 zlocalization_prior_map 或显式选择对照模式")
            bundle = Path(bundle)
            if (not bundle.is_absolute() or not (bundle / "keyframes.txt").is_file()
                    or not (bundle / "sc_descriptors.bin").is_file()
                    or not (bundle / "clouds").is_dir()):
                raise ValueError(f"先验地图包不完整: {bundle}")
            if not settings["zlocalization_backend_config"]:
                check_prior_height(bundle, scan_context_height(geometry))
            values["zlocalization_prior_map"] = str(bundle)
        if not settings["zlocalization_backend_config"]:
            lidar = geometry["lidar"]
            yaw_xyz = yaw_origin(geometry)
            # 后端 body 使用与雷达刚性连接的云台，外参符号按 BodyTransform 的定义。
            profile = {
                "extends": str(backend_share / "config/srm27_localization_sim.yaml"),
                "common": {
                    "body": {
                        "frame": "gimbal_yaw",
                        "offset": dict(zip(("x", "y", "z"),
                                           (a - b for a, b in zip(yaw_xyz, lidar["xyz"])))),
                        "rotation": dict(zip(("roll_deg", "pitch_deg", "yaw_deg"),
                                             map(math.degrees, lidar["rpy"]))),
                    },
                    "scan_context": {"lidar_height": scan_context_height(geometry)},
                },
            }
            # Recovery belongs to the paired 2027 prior and the spinning robot.
            # It must work even when no obstacle cars are spawned.
            if (selected.world in ("rmul_2027", "rmuc_2027") and settings.get("robot_model") == "dongshao"
                    and prior and not _as_bool(settings["zlocalization_prior_initialization_only"])
                    and _as_bool(settings["use_sim_time"])):
                values["arena_recovery_enabled"] = "True"
                # Simulated scans are instantaneous even at the 150 deg/s test rate.
                profile["tracking"] = {"max_body_angular_rate_deg": 180.0,
                                       "suspicious_linear_speed": 5.0}
                # During a collision, waiting seven half-second corrections can
                # propagate a divergent pose beyond the local recovery radius.
                profile["innovation"] = {"conflicts_before_suspect": 3}
                profile["recovery"] = {
                    "automatic_when_lost": True, "confirmation_frames": 3,
                    "parallel_candidates": 4, "period": 0.15,
                    "suspect_failures_before_lost": 2,
                }
                # Scan-to-map errors share a common component (0.07 m voxels,
                # rapid rotation). Do not treat thousands of points as independent.
                profile["registration"] = {
                    "measurement_translation_std_floor": 0.035,
                    "measurement_rotation_std_floor_deg": 1.20,
                }
            if automatic:
                profile.setdefault("recovery", {}).update(
                    automatic_when_lost=True, confirmation_frames=3)
            # 场地标定的出生点只给首次几何配准提供搜索初值。
            if prior and selected.paired and selected.prior_bundle(Path(share) / "maps"):
                robot = selected.scene.data["robot"]
                profile["startup_hint"] = {
                    "enabled": True, "force_until_matched": False,
                    "x": float(values["map_to_odom_x"]), "y": float(values["map_to_odom_y"]),
                    "z": float(robot["z"]) + yaw_xyz[2],
                    "yaw_deg": math.degrees(float(values["map_to_odom_yaw"])),
                }
            with tempfile.NamedTemporaryFile(mode="w", suffix=".yaml", delete=False) as stream:
                yaml.safe_dump(profile, stream)
                values["zlocalization_backend_config"] = stream.name
        elif not Path(settings["zlocalization_backend_config"]).is_file():
            raise ValueError(f"定位后端配置不存在: {settings['zlocalization_backend_config']}")
    trajectory_source = settings["trajectory_source"]
    if not slam and selected.paired and not trajectory_source:
        trajectory_source = selected.scene.data.get("trajectory_source", "")
    use_yastar = settings["use_yastar_planner"] or str(trajectory_source == "topic")
    values["use_yastar_planner"] = use_yastar
    if _as_bool(use_yastar):
        values["trajectory_source"] = trajectory_source
    # The command supervisor must only defer to a live external MINCO
    # planner. Resolve this once, before either node gets its parameters.
    values["ul_minco_avoidance"] = str(
        selected.world == "rmul_2027" and not slam and _as_bool(use_yastar) and
        settings.get("robot_model") == "dongshao" and
        geometry.get("dongshao", {}).get("mode") == "normal" and
        trajectory_source == "topic" and _as_bool(settings.get("cloud_avoidance", "false")) and
        (_as_bool(settings.get("ul_mixed_route", "false")) or
         _as_bool(settings.get("block_passages", "false"))))
    return [SetLaunchConfiguration(key, value) for key, value in values.items()]


def _find_node_section(cfg, node_name):
    """在参数文件里递归找 `<node_name>: ros__parameters: {...}`（兼容命名空间嵌套）。"""
    if not isinstance(cfg, dict):
        return None
    section = cfg.get(node_name)
    if isinstance(section, dict):
        if isinstance(section.get("ros__parameters"), dict):
            return section["ros__parameters"]
        return section
    for value in cfg.values():
        found = _find_node_section(value, node_name)
        if found is not None:
            return found
    return None


def _report_speed_chain(context, params_file, use_fakeyaw, command_frame,
                        cmd_vel_nav_topic, mux_nav_topic, slam=False):
    """启动时核对并打印最终速度链与 TF owner（方案 §4.4、§4.6 的记录要求）。

    这里做的是**读参数文件核对**，不做任何改写：
    * fake 节点的话题与 launch 的 `cmd_vel_nav_topic` / mux `nav_topic` 必须首尾相接，
      否则车不动而日志里只有"导航输入超时"这种间接症状；
    * 参数文件里的 `FollowPath.command_frame` 与 launch 的 `command_frame` 不一致时
      直接报错 —— 那意味着"转一次还是转两次"变成了隐含约定，正是要消灭的坑。
    """
    messages = []
    warnings = []
    if not _as_bool(use_fakeyaw):
        if not _as_bool(slam):
            raise RuntimeError(
                "非 SLAM 仿真导航必须走 fakeyaw 链（独立自转链已删除）；只有 slam:=True 建图允许 chassis/base_link。"
            )
        if command_frame != "base_link":
            raise RuntimeError(
                f"chassis 仿真链 command_frame 必须是 base_link，实际是 {command_frame!r}"
            )
        return [LogInfo(msg=(
            "[速度链] chassis/base_link: Nav2 与键盘输入直接进入 "
            f"srm_cmd_mux[{mux_nav_topic}] -> cmd_vel_sim -> Gazebo"
        ))]
    if command_frame != "gimbal_yaw_fake":
        raise RuntimeError(
            f"fakeyaw 链上 command_frame 必须是 gimbal_yaw_fake，实际是 {command_frame!r}："
            "速度必须先由 fake_vel_transform 转一次，控制器再转一次就是重复旋转。"
            "（2026-11-12 云台系：导航参考系是云台，不再是 base_link_fake。）"
        )
    try:
        import yaml

        with open(params_file, "r") as stream:
            cfg = yaml.safe_load(stream) or {}
    except Exception as error:  # noqa: BLE001 - 参数文件读不了不该阻止启动
        messages.append(
            f"[速度链] 参数文件无法预读（{error}）；跳过一致性核对，链路以节点启动日志为准。"
        )
        cfg = None

    fake_section = _find_node_section(cfg, "fake_vel_transform") if cfg else None
    follow_path = _find_node_section(cfg, "controller_server") if cfg else None
    if isinstance(follow_path, dict):
        follow_path = follow_path.get("FollowPath")

    if not fake_section:
        warnings.append(
            "[速度链] 参数文件里没有 fake_vel_transform 段："
            "fake 节点会退回节点默认话题（cmd_vel_nav_fake/cmd_vel_nav_body）。"
        )
    else:
        fake_in = str(fake_section.get("input_cmd_vel_topic", ""))
        fake_out = str(fake_section.get("output_cmd_vel_topic", ""))
        if fake_in and fake_in != cmd_vel_nav_topic:
            warnings.append(
                f"[速度链] Nav2 输出话题 {cmd_vel_nav_topic} 与 fake_vel_transform."
                f"input_cmd_vel_topic={fake_in} 不一致：链路断开（车不会动）。"
            )
        if fake_out and fake_out != mux_nav_topic:
            warnings.append(
                f"[速度链] srm_cmd_mux.nav_topic={mux_nav_topic} 与 fake_vel_transform."
                f"output_cmd_vel_topic={fake_out} 不一致：链路断开（车不会动）。"
            )
        mode = str(fake_section.get("transform_mode", "legacy"))
        if mode != "nav_se2":
            warnings.append(
                f"[速度链] fake_vel_transform.transform_mode={mode}，本链路应为 nav_se2"
                "（legacy 会叠加 cmd_spin，造成角速度双重叠加）。"
            )
    if isinstance(follow_path, dict):
        configured = str(follow_path.get("command_frame", ""))
        if configured and configured != command_frame:
            raise RuntimeError(
                "参数文件里 FollowPath.command_frame="
                f"{configured} 与 launch 的 command_frame={command_frame} 不一致："
                "两者必须同时是 gimbal_yaw_fake（fake_vel_transform 转一次），"
                "否则会重复旋转或完全不旋转。"
            )
    spin_input = LaunchConfiguration(
        "selected_spin_topic", default=LaunchConfiguration("mux_spin_topic")).perform(context)
    messages.append(
        "[速度链] 导航 → fakeyaw 转换（云台系）:\n"
        f"    Nav2[{cmd_vel_nav_topic}] → fake_vel_transform"
        f"[{mux_nav_topic}] → srm_cmd_mux → cmd_vel_sim → Gazebo\n"
        f"    srm_cmd_mux 角速度输入：{spin_input or '导航输入'}\n"
        "    TF owner: odom->gimbal_yaw = 定位/真值里程计；"
        "gimbal_yaw->gimbal_yaw_fake = fake_vel_transform"
    )

    messages.append(
        f"[速度链] 参数: use_fakeyaw_transform={use_fakeyaw}, command_frame={command_frame}"
    )
    for warning in warnings:
        messages.append("⚠ " + warning)
    return [LogInfo(msg="\n".join(messages))]


# ---------------------------------------------------------------------------
# 可选规划插件（2026-11-24：原 tdt_nav_kit 拆包并入 src/planner）
#   前端 srm27_nav_planner::YAstarGlobalPlanner      —— 稀疏但更快的 A* 路径
#   后端 srm27_nav_smoother::MinimumSnapSmoother     —— MinimumSnap + SFC 平滑
# 参数只注入这两段，不维护整份参数副本：单一来源仍是 params_file。
# ---------------------------------------------------------------------------
YASTAR_PLANNER_OVERRIDE = {
    "plugin": "srm27_nav_planner::YAstarGlobalPlanner",
    "occupancy_threshold": 252,
    "treat_unknown_as_obstacle": False,
    "mask_num_layers": 4,
    "cost_inflate_radius": 1.0,
    "simplify_epsilon": 0.1,
    "save_point_max_radius": 0.4,
    "goal_snap_max_radius": 0.4,
    "orientation_mode": "tangent",
}

MINISNAP_SMOOTHER_INSTANCE = "minimum_snap_smoother"
MINISNAP_SMOOTHER_OVERRIDE = {
    "plugin": "srm27_nav_smoother::MinimumSnapSmoother",
    "occupancy_threshold": 252,
    "treat_unknown_as_obstacle": False,
    "order": 6,
    "max_dx": 3,
    "strict_collision": False,
    "backend": "corridor",
    "collision_iter": 6,
    "norm_time": True,
    "max_corridor_range": 2.5,
    "corridor_shrink": 0.0,
    "max_speed": 3.0,
    "max_acc": 10.0,
    "orientation_mode": "tangent",
    "publish_sfc": True,
    "sfc_topic": "~/sfc_corridor",
    "sfc_line_width": 0.02,
}


def _align_truth_costmap_grid(config, settings):
    """Keep rolling static cells on the map lattice when map->odom is fixed.

    Re-sampling the static layer on an offset lattice changes obstacle clearance
    between the planner and controller. Costmap2D preserves this initial lattice
    when moving its rolling window by an integer number of cells.
    """
    if (not _as_bool(settings.get("truth_odom", "False")) or
            not _as_bool(settings.get("use_scene_odom_origin", "False")) or
            any(_as_bool(settings.get(key, "False")) for key in (
                "slam", "use_lio_odometry", "use_pcd_localization", "use_zlocalization_backend"))):
        return
    local = config.get("local_costmap", {}).get("local_costmap", {}).get("ros__parameters", {})
    if (local.get("global_frame") != "odom" or not local.get("rolling_window") or
            "static_layer" not in local.get("plugins", []) or not settings.get("map")):
        return
    metadata = load_yaml(settings["map"])
    resolution = float(metadata["resolution"])
    # Deliberately finer course-specific grids keep their configured resolution.
    if not math.isclose(float(local["resolution"]), resolution, rel_tol=1e-6):
        return
    ox, oy, yaw = map(float, metadata["origin"])
    tx, ty, heading = (float(settings.get("map_to_odom_" + key) or 0.0)
                       for key in ("x", "y", "yaw"))
    # Nav2 costmaps are axis-aligned. Rotated map/odom frames need resampling
    # and cannot share a lattice through an origin adjustment alone.
    if any(abs(math.remainder(angle, 2.0 * math.pi)) > 1e-9 for angle in (yaw, heading)):
        return
    local.update(resolution=resolution,
                 origin_x=ox - tx, origin_y=oy - ty)


class SimPlannerSmootherParams(RewrittenYaml):
    """同步车体几何与导航感知配置，并按开关注入规划插件。"""

    def perform(self, context):
        path = super().perform(context)
        use_yastar = _as_bool(
            LaunchConfiguration("use_yastar_planner").perform(context))
        use_minisnap = _as_bool(
            LaunchConfiguration("use_minisnap_smoother").perform(context))
        trajectory_source = LaunchConfiguration("trajectory_source").perform(context)
        scene_file = LaunchConfiguration("sim_config_file", default="").perform(context)
        scene = Scene.load(scene_file) if scene_file else None
        config = load_yaml(path)

        geometry = load_geometry(model=context.launch_configurations.get("robot_model"),
                               dongshao_mode=context.launch_configurations.get("dongshao_mode", "normal"))
        scene_config = _scene_for_robot(scene.data if scene else {}, geometry)
        if _as_bool(context.launch_configurations.get("block_passages", "False")):
            scene_config.pop("passage_model", None)
        if _as_bool(context.launch_configurations.get("slam", "False")):
            # 建图参数使用底盘系，不装配场地专用的导航控制器和通道插件。
            scene_config.pop("passage_model", None)
            trajectory_source = ""
        # 场地参数先合并，导航半径由场地或控制器配置决定。
        overrides = scene_config.get("navigation_overrides", {})
        if not isinstance(overrides, dict):
            raise ValueError("navigation_overrides must be a ROS parameter mapping")

        def merge_parameters(target, values):
            for key, value in values.items():
                if isinstance(value, dict):
                    if not isinstance(target.get(key), dict):
                        target[key] = {}
                    merge_parameters(target[key], value)
                else:
                    target[key] = value

        if not _as_bool(context.launch_configurations.get("slam", "False")):
            merge_parameters(config, overrides)
        else:
            overrides = {}
        lidar = geometry["lidar"]
        if "ign_sim_pointcloud_tool" in config:
            scan = config["ign_sim_pointcloud_tool"]["ros__parameters"]
            rings = int(lidar["vertical_samples"])
            scan.update(
                n_scan=rings,
                horizon_scan=int(lidar["samples"]),
                ang_bottom=-math.degrees(lidar["vertical_min_angle"]),
                ang_res_y=math.degrees(lidar["vertical_max_angle"] - lidar["vertical_min_angle"])
                / max(1, rings - 1),
            )
        if "point_lio" in config:
            point_lio = config["point_lio"]["ros__parameters"]
            if "preprocess" in point_lio:
                point_lio["preprocess"].update(scan_rate=int(lidar["update_rate"]),
                                               scan_line=int(lidar["vertical_samples"]),
                                               blind=float(lidar["range_min"]))
            mapping = point_lio["mapping"]
            roll, pitch, _ = lidar["rpy"]
            g = float(mapping.get("acc_norm", 9.81))
            gravity = [g * math.sin(pitch), -g * math.cos(pitch) * math.sin(roll),
                       -g * math.cos(pitch) * math.cos(roll)]
            mapping.update(gravity=gravity, gravity_init=list(gravity),
                           extrinsic_T=[0.0, 0.0, lidar.get("scan_offset_z", 0.03)])

        bridge = _find_node_section(config, "zlio_bridge")
        if bridge is not None:
            bridge["lidar_frame"] = lidar["link_name"]
        control = sim_control(geometry)
        fake = _find_node_section(config, "fake_vel_transform")
        if fake is not None:
            fake["actuation_delay"] = control["sim_actuation_delay"]
        collision = geometry["collision"]
        costmap_padding = scene_config.get("navigation_costmap_padding", 0.01)
        if (not isinstance(costmap_padding, (int, float)) or not math.isfinite(costmap_padding)
                or costmap_padding < 0.0):
            raise ValueError("navigation_costmap_padding must be a finite nonnegative value")
        follow = config.get("controller_server", {}).get("ros__parameters", {}).get("FollowPath", {})
        if "safety" in follow:
            safety = follow["safety"]
            clearance_radius = scene_config.get("navigation_clearance_radius", safety.get("robot_radius"))
            if (isinstance(clearance_radius, bool) or
                    not isinstance(clearance_radius, (int, float)) or
                    not math.isfinite(clearance_radius) or clearance_radius <= 0.0):
                raise ValueError("navigation_clearance_radius must be a finite positive number")
            # 场地显式配置优先，其余沿用控制器参数，不查询 CAD 半径。
            scene_margin = scene_config.get("navigation_clearance_margin")
            if scene_margin is not None:
                if (not isinstance(scene_margin, (int, float)) or
                        not math.isfinite(scene_margin) or scene_margin < 0.0):
                    raise ValueError("navigation_clearance_margin must be a finite nonnegative value")
                safety["clearance_margin"] = float(scene_margin)
            safety.update(
                robot_radius=clearance_radius,
                braking_deceleration=control["sim_braking_deceleration"],
                reaction_latency=round(control["sim_actuation_delay"] + control["sim_reaction_margin"], 9),
            )
            radius = round(safety["robot_radius"] + safety.get("clearance_margin", 0.0)
                           + costmap_padding, 6)
            if "recovery" in follow:
                follow["recovery"].update(stuck_clearance=radius,
                                          escaped_clearance=round(radius + 0.10, 6))
            for name in ("local_costmap", "global_costmap"):
                if name in config:
                    costmap = config[name][name]["ros__parameters"]
                    costmap["robot_radius"] = radius
                    if scene_config.get("navigation_align_inflation_radius", False):
                        inflation = costmap.get("inflation_layer", {})
                        inflation["inflation_radius"] = max(
                            float(inflation.get("inflation_radius", 0.0)), radius)
                    if geometry.get("cad_visuals", False) and "intensity_voxel_layer" in costmap:
                        # CAD 雷达自身已经遮罩了车体区域；若再清除膨胀后的规划足迹，会在刹车后把紧贴车体外的真实障碍擦掉。
                        costmap["intensity_voxel_layer"]["footprint_clearing_enabled"] = False

        if _as_bool(context.launch_configurations.get("localization_guard", "False")):
            if follow.get("plugin") != "srm27_minco_controller::MincoMpcController":
                raise ValueError("localization_guard 需要 MincoMpcController 作为 FollowPath")
            follow.setdefault("localization_guard", {})["enabled"] = True
        if trajectory_source:
            follow["trajectory_source"] = trajectory_source

        # configure_passages also installs the lowered chassis radius for
        # narrow doors. The normal driving profile must survive that setup.
        road_safety = dict(follow.get("safety", {}))
        road_reserve = follow.get("minco", {}).get("optimization_clearance_margin")
        if passages := scene_config.get("passage_model"):
            if not _as_bool(LaunchConfiguration("start_chassis_control", default="True").perform(context)):
                raise ValueError("过洞需要本入口同时启动底盘控制")
            # 通道配置会按外接圆抬高膨胀半径。仿真保留 YAML 膨胀层，车体包络仍用于碰撞检查。
            layers = [config[name][name]["ros__parameters"]["inflation_layer"]
                      for name in ("local_costmap", "global_costmap")
                      if "inflation_layer" in config[name][name]["ros__parameters"]]
            radii = [layer.get("inflation_radius") for layer in layers]
            configure_passages(
                config, passages, passage_geometry(scene_config, geometry),
                scene_config.get("passage_surfaces", []),
                float(scene_config.get("passage_static_half_width", 0.0)),
                resolution=scene_config.get("passage_costmap_resolution"), active_geometry=geometry,
            )
            if (context.launch_configurations.get("world") in ("rmul_2027", "rmuc_2027") and
                    geometry.get("dongshao", {}).get("mode") == "normal"):
                # 以通道近端侧壁入口中心为准，留出 3 m/s 接近时的停旋和对齐距离。
                follow["passage"]["approach_radius"] = 1.50
            for layer, configured_radius in zip(layers, radii):
                if configured_radius is not None:
                    layer["inflation_radius"] = configured_radius

        # 调试台每次启动单独命名，普通 launch 和实车均不创建扰动服务。
        session = os.environ.get("SRM27_SIM_DISTURBANCE_SESSION", "")
        settings = context.launch_configurations
        if (session and bridge is not None and _as_bool(settings.get("use_sim_time", "false"))
                and _as_bool(settings.get("use_zlocalization_backend", "false"))
                and _as_bool(settings.get("zlocalization_prior_enabled", "false"))
                and not _as_bool(settings.get("zlocalization_prior_initialization_only", "false"))
                and not _as_bool(settings.get("slam", "false"))):
            bridge["sim_disturbance_session"] = session
            bridge["sim_disturbance_auto"] = os.environ.get("SRM27_SIM_DISTURBANCE_AUTO") == "1"

        if _as_bool(settings.get("arena_recovery_enabled", "false")):
            if bridge is not None:
                bridge["sim_epoch_chassis_imu"] = True
            guard = _find_node_section(config, "imu_saturation_guard")
            zlio = _find_node_section(config, "zlio")
            if guard is not None and zlio is not None:
                guard["report_saturation_variance"] = True
                zlio["use_guard_accel_variance"] = True
                if settings.get("world") == "rmuc_2027":
                    # 3 m/s 底盘加坡道、雷达偏心和短时冲击余量。只校验饱和帧的激光后验。
                    zlio["impact_update_speed_mps"] = 4.5
            if not _as_bool(context.launch_configurations.get("localization_guard", "false")):
                follow.setdefault("localization_guard", {})["replan_on_recovery"] = True
            checker = config["controller_server"]["ros__parameters"]["general_goal_checker"]
            checker["require_localization"] = True

        ul_normal = (settings.get("world") == "rmul_2027" and
                     geometry.get("dongshao", {}).get("mode") == "normal" and
                     (_as_bool(settings.get("ul_mixed_route", "false")) or
                      _as_bool(settings.get("block_passages", "false"))))
        reference_clearance = 0.0
        if _as_bool(context.launch_configurations.get("cloud_avoidance", "false")):
            adaptive = _as_bool(settings.get("ul_minco_avoidance", "false"))
            if (adaptive or _as_bool(settings.get("ul_bypass_yield", "false"))) and "recovery" in follow:
                # In the west lane a moving obstacle can reach a stopped robot
                # before ten failed replans. Ask the controller's ESDF recovery
                # to find clearance early, keeping its normal validation gates.
                recovery = follow["recovery"]
                stuck = max(.66, recovery["stuck_clearance"])
                recovery.update(fail_threshold=2, cooldown_sec=.20, window_sec=1.20,
                                stuck_clearance=stuck, escaped_clearance=stuck + .08)
            # One terrain acquisition per costmap. Ext already includes its
            # same-stamp near field, so do not merge two asynchronous buffers.
            for name in ("local_costmap", "global_costmap"):
                costmap = config[name][name]["ros__parameters"]
                costmap["inflation_layer"]["inflation_radius"] = max(
                    costmap["inflation_layer"]["inflation_radius"], costmap["robot_radius"] + .02)
                layer = costmap["intensity_voxel_layer"]
                layer["hold_time"] = 0.0
                source = "terrain_map" if name == "local_costmap" else "terrain_map_ext"
                layer["observation_sources"] = source
                layer[source]["observation_persistence"] = 0.0
                # Publish fresh frames to RViz without changing the speed tier.
                costmap["update_frequency"] = 20.0
                costmap["publish_frequency"] = 10.0
            for name in ("terrain_analysis", "terrain_analysis_ext"):
                terrain = config[name]["ros__parameters"]
                terrain.update(decayTime=0.0, noDecayDis=0.0, voxelTimeUpdateThre=0.0)
            planner = config["planner_server"]["ros__parameters"]
            local_planner = planner.setdefault("MincoPlanner", {})
            local_planner["velocity_field_topic"] = "dynamic_velocity_field"
            if adaptive:
                # The passage executor owns its rectangular sweep when
                # locked. MINCO and MPC use the unmodified road clearance
                # against lethal cells everywhere they own the command.
                follow["safety"] = dict(road_safety, use_center_space_costmap=False,
                                        project_braking_velocity=True)
                if road_reserve is not None:
                    follow["minco"]["optimization_clearance_margin"] = road_reserve
                global_map = config["global_costmap"]["global_costmap"]["ros__parameters"]
                reference_clearance = global_map["robot_radius"]
                local_planner.setdefault("minco", {}).update(
                    adaptive_avoidance=True, avoidance_reference_ratio=0.075)
                # Both validators use the upcoming branch. The margin covers
                # lateral offsets up to 1.44 m plus the road footprint and
                # interpolation cells. Map age and collision limits stay fixed.
                local_planner["esdf_crop_margin"] = 2.1
                follow["esdf_crop_margin"] = local_planner["esdf_crop_margin"]
                follow["esdf_crop_horizon"] = follow["planning_horizon"]

        terrain_height = scene_config.get("terrain_vehicle_height", collision.get(
            "terrain_vehicle_height", collision.get("overall_height")))
        if (not isinstance(terrain_height, (int, float)) or not 0.0 < terrain_height < 2.0
                or terrain_height < collision.get("overall_height", 0.0)):
            raise ValueError("terrain_vehicle_height must cover the active robot's collision envelope")
        ground_slope = scene_config.get("terrain_max_ground_slope_deg")
        if ground_slope is not None and (
                not isinstance(ground_slope, (int, float)) or not 0.0 <= ground_slope < 90.0):
            raise ValueError("terrain_max_ground_slope_deg must be in [0, 90)")
        for name in ("terrain_analysis", "terrain_analysis_ext"):
            if name in config:
                terrain = config[name]["ros__parameters"]
                terrain["vehicleHeight"] = terrain_height
                if ground_slope is not None:
                    terrain["maxGroundSlopeDeg"] = ground_slope

        # 带 passage_model 的场地强制使用 YAstar；不能依赖 launch 参数的
        # 早期求值顺序，否则 sim.yaml 的 trajectory_source=topic 尚未注入时会
        # 把 fakeyaw 参数文件里的 MincoPlanner 原样留下。
        if use_yastar or scene_config.get("passage_model"):
            use_yastar = True
            planner = config.get("planner_server", {}).get("ros__parameters", {})
            if planner.get("planner_plugins") != ["GridBased"] or "GridBased" not in planner:
                raise RuntimeError(
                    "use_yastar_planner requires planner_server with a single "
                    "GridBased planner")
            existing = planner.get("GridBased") or {}
            # 该开关的语义必须是“真正加载 YAstarGlobalPlanner”。旧逻辑在
            # fakeyaw/minco 参数文件下保留 MincoPlanner，结果带 passage_model 时
            # Minco 在 configure/activate 阶段直接 SIGFPE，随后所有导航 action 都被拒绝。
            # 因此只合并 YAstar 自己的参数，绝不保留其它插件的 plugin 字段。
            merged = dict(YASTAR_PLANNER_OVERRIDE)
            if existing.get("plugin") == YASTAR_PLANNER_OVERRIDE["plugin"]:
                merged.update(existing)
            merged["plugin"] = YASTAR_PLANNER_OVERRIDE["plugin"]
            if _as_bool(settings.get("ul_mixed_route", "false")):
                merged["reject_passage_detours"] = True
            planner["GridBased"] = merged
            # The default YAstar table replaces legacy GridBased parameters.
            # Reapply an explicit scene-scoped YAstar section afterward so
            # conservative goal re-snapping settings survive that migration.
            scene_planner = (overrides.get("planner_server", {}).get("ros__parameters", {})
                             if isinstance(overrides, dict) else {})
            scene_yastar = scene_planner.get("yastar", {})
            if scene_yastar:
                if not isinstance(scene_yastar, dict):
                    raise ValueError("navigation_overrides planner_server.yastar must be a mapping")
                merge_parameters(planner.setdefault("yastar", {}), scene_yastar)

            if ul_normal:
                # Do not move a through-pose onto a neighbouring cell just
                # because another vehicle covers it in one terrain scan.
                for target in (planner["GridBased"], planner.setdefault("yastar", {})):
                    target.update(goal_snap_max_radius=0.0, goal_recovery_radius=0.0,
                                  static_reference_clearance=reference_clearance)

        if use_minisnap:
            smoother = config.get("smoother_server", {}).get("ros__parameters", {})
            smoother["smoother_plugins"] = [MINISNAP_SMOOTHER_INSTANCE]
            existing = smoother.get(MINISNAP_SMOOTHER_INSTANCE) or {}
            merged = dict(MINISNAP_SMOOTHER_OVERRIDE)
            if existing.get("plugin") == merged["plugin"]:
                merged.update(existing)
            # Keep the UL road-centre poses fixed, without constraining
            # intermediate detour vertices to the obstacle's initial position.
            if ul_normal:
                merged["preserve_path_joins"] = True
                merged["static_reference_clearance"] = reference_clearance
            smoother[MINISNAP_SMOOTHER_INSTANCE] = merged
            # 行为树没有 SmoothPath 节点时 smoother_server 根本不会被调用
            # （2026-11-16 教训），所以打开平滑器时把两份 BT 一起切到平滑版。
            bt = config.get("bt_navigator", {}).get("ros__parameters", {})
            scene_bt = overrides.get("bt_navigator", {}).get("ros__parameters", {})
            for key, filename in (
                ("default_nav_to_pose_bt_xml", "navigate_to_pose_w_smoothing.xml"),
                ("default_nav_through_poses_bt_xml", "navigate_through_poses_w_smoothing.xml"),
            ):
                bt[key] = scene_bt.get(
                    key, "$(find-pkg-share srm27_nav_bringup)/nav2_bt/" + filename)

        if not use_minisnap:
            bt = config.setdefault("bt_navigator", {}).setdefault("ros__parameters", {})
            bt["default_nav_to_pose_bt_xml"] = (
                "$(find-pkg-share srm27_nav_bringup)/nav2_bt/navigate_to_pose_w_replanning_and_recovery.xml")
            bt["default_nav_through_poses_bt_xml"] = (
                "$(find-pkg-share srm27_nav_bringup)/nav2_bt/navigate_through_poses_w_replanning_and_recovery.xml")

        if scene_config.get("passage_model"):
            configure_passage_goal_recovery(config)
        _align_truth_costmap_grid(config, context.launch_configurations)
        with open(path, "w", encoding="utf-8") as stream:
            yaml.safe_dump(config, stream)
        return path


def generate_launch_description():
    bringup_dir = get_package_share_directory("srm27_nav_bringup")
    launch_dir = os.path.join(bringup_dir, "launch")

    namespace = LaunchConfiguration("namespace")
    robot_model = LaunchConfiguration("robot_model")
    dongshao_mode = LaunchConfiguration("dongshao_mode")
    slam = LaunchConfiguration("slam")
    world = LaunchConfiguration("world")
    map_yaml_file = LaunchConfiguration("map")
    prior_pcd_file = LaunchConfiguration("prior_pcd_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")
    speed_limits_file = LaunchConfiguration("speed_limits_file")
    autostart = LaunchConfiguration("autostart")
    use_composition = LaunchConfiguration("use_composition")
    use_respawn = LaunchConfiguration("use_respawn")
    rviz_config_file = LaunchConfiguration("rviz_config_file")
    use_rviz = LaunchConfiguration("use_rviz")
    use_pcd_localization = LaunchConfiguration("use_pcd_localization")
    use_lio_odometry = LaunchConfiguration("use_lio_odometry")
    # 里程计前端（方案 §6.2）：point_lio（默认 = 旧行为）或 zlio。只透传给 nav2_stack，
    # 分叉点在 localization_launch / navigation_launch。
    odometry_frontend = LaunchConfiguration("odometry_frontend")
    use_velocity_smoother = LaunchConfiguration("use_velocity_smoother")
    cmd_vel_nav_topic = LaunchConfiguration("cmd_vel_nav_topic")
    map_to_odom_x = LaunchConfiguration("map_to_odom_x")
    map_to_odom_y = LaunchConfiguration("map_to_odom_y")
    map_to_odom_yaw = LaunchConfiguration("map_to_odom_yaw")
    # Z-Localization 后端默认随 ZLIO 启动；先验、回环、UWB 独立选择。
    use_zlocalization_backend = LaunchConfiguration("use_zlocalization_backend")
    zlocalization_backend_config = LaunchConfiguration("zlocalization_backend_config")
    zlocalization_prior_enabled = LaunchConfiguration("zlocalization_prior_enabled")
    zlocalization_prior_initialization_only = LaunchConfiguration(
        "zlocalization_prior_initialization_only")
    zlocalization_loop_enabled = LaunchConfiguration("zlocalization_loop_enabled")
    zlocalization_uwb_enabled = LaunchConfiguration("zlocalization_uwb_enabled")
    zlocalization_prior_map = LaunchConfiguration("zlocalization_prior_map")
    zlocalization_trajectory_directory = LaunchConfiguration("zlocalization_trajectory_directory")

    use_fakeyaw_transform = LaunchConfiguration("use_fakeyaw_transform")
    command_frame = LaunchConfiguration("command_frame")

    start_simulation = LaunchConfiguration("start_simulation")
    sim_config_file = LaunchConfiguration("sim_config_file")
    gui = LaunchConfiguration("gui")
    run_immediately = LaunchConfiguration("run_immediately")
    start_chassis_control = LaunchConfiguration("start_chassis_control")

    # 仅在显式真值模式下用 Gazebo 里程计发布 odom -> gimbal_yaw。
    use_ground_truth_odometry = PythonExpression([
        "not ", slam, " and not ", use_pcd_localization,
        " and not ", use_lio_odometry,
    ])

    # 建图直接接 mux；导航走 fake_vel_transform 的输出。
    mux_nav_topic = PythonExpression([
        "'", FAKEYAW_MUX_TOPIC, "' if ", use_fakeyaw_transform,
        " else '", cmd_vel_nav_topic, "'",
    ])
    # 决策层底盘自转输入（只取 angular.z）：与实车链同一个话题名。
    mux_spin_topic = LaunchConfiguration("mux_spin_topic")

    # 航向策略（2026-11-12 云台系）：导航**只出平移**，底盘 wz 由决策层
    # rotation_cmd -> srm_cmd_mux 给，完全和导航解耦。
    #   mux_spin_topic 非空（默认 rotation_cmd）-> 固定 xy_only：mux 的 nav 输入
    #     永远忽略 angular.z，se2/spin 在本入口不可能生效。
    #   mux_spin_topic 留空（单输入回退旧行为）-> 才按 yaw_mode run（A/B 对照用）。
    yaw_mode_arg = LaunchConfiguration("yaw_mode")
    effective_yaw_mode = PythonExpression([
        "'xy_only' if '", mux_spin_topic, "' != '' else ('",
        yaw_mode_arg, "' if '", yaw_mode_arg, "' not in ('auto', 'se2') "
        "else 'xy_only')",
    ])

    # 全链启动时由门控在定位可用后放开云台。
    gimbal_rate_arg = LaunchConfiguration("gimbal_spin_rate")
    effective_gimbal_rate = PythonExpression([
        "('0.0' if ('", LaunchConfiguration("robot_model"), "' == 'dongshao' and '",
        LaunchConfiguration("dongshao_mode"), "' == 'passage') else ",
        "(('-2.6179938779914944' if '", LaunchConfiguration("robot_model"), "' == 'dongshao' else '-1.0')",
        " if '", gimbal_rate_arg, "' == 'auto' else '", gimbal_rate_arg, "'))",
    ])

    # 判停器：导航只出平移（xy_only），到点时底盘可能仍在自转（决策层小陀螺驻车），
    # 带角速度判停的 StoppedGoalChecker 永远判不了到点 —— 一律用只看平移的
    # OmniStoppedGoalChecker（与实车链一致）。
    effective_goal_checker = PythonExpression([
        "'srm27_nav_plugins/OmniStoppedGoalChecker'",
    ])

    # Nav2 栈的参数文件：在通用文件之上注入航向策略与判停器（点分全路径，
    # 见 nav2_common RewrittenYaml 的 substitute_params"total path"分支）。
    # root_key 留空：nav2_stack 内部的 RewrittenYaml 会再做命名空间包装，这里先包
    # 会双重嵌套导致参数加载不到。实车链（start_real_nav.sh）直接走
    # nav2_stack_launch、不经过本包装，其 yaw_policy/判停器不受影响。
    nav_stack_params = SimPlannerSmootherParams(
        source_file=params_file,
        root_key=None,
        param_rewrites={
            "controller_server.ros__parameters.FollowPath.yaw_policy.mode": effective_yaw_mode,
            "controller_server.ros__parameters.general_goal_checker.plugin":
                effective_goal_checker,
        },
        convert_types=True,
    )

    # 雷达转换与地形、定位节点使用同一份车模覆盖参数。
    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=nav_stack_params,
            root_key=namespace,
            param_rewrites={"use_sim_time": use_sim_time},
            convert_types=True,
        ),
        allow_substs=True,
    )

    # 1) Gazebo 世界 + SRM 模型 + 传感器桥接 + 速度执行（可选，默认由启动脚本拉起）
    simulation_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("srm27_gazebo_simulator"),
                "launch",
                "srm_sim.launch.py",
            )
        ),
        condition=IfCondition(start_simulation),
        launch_arguments={
            "robot_model": LaunchConfiguration("robot_model"),
            "dongshao_mode": LaunchConfiguration("dongshao_mode"),
            "gimbal_spin_rate": effective_gimbal_rate,
            "gimbal_world_rate": PythonExpression([
                "'true' if '", LaunchConfiguration("robot_model"), "' == 'dongshao' and '",
                LaunchConfiguration("dongshao_mode"), "' == 'normal' else 'false'",
            ]),
            # 建图 chassis 模式：URDF 与 Gazebo odom 都以底盘为根；导航仍可
            # 显式选择 fakeyaw 云台链，但 sim_slam_launch 会关闭该选项。
            "velocity_command_frame": PythonExpression([
                "'gimbal' if ", use_fakeyaw_transform, " else 'chassis'",
            ]),
            "gimbal_driver": PythonExpression([
                "'external' if '", use_fakeyaw_transform, "'.lower() in ('true', '1') and '",
                use_lio_odometry, "'.lower() in ('true', '1') else 'system'",
            ]),
            "odom_link": PythonExpression([
                "'gimbal_yaw' if ", use_fakeyaw_transform, " else 'base_link'",
            ]),
            "config_file": sim_config_file,
            "world": world,
            "robot_name": namespace,
            "gui": gui,
            "run_immediately": run_immediately,
        }.items(),
    )

    # 2) 点云转换：保持现有 ign_sim_pointcloud_tool 链路。
    #    该节点在参数文件里有自己的 pcd_topic / n_scan / horizon_scan，
    #    必须把参数文件传给它，只传 use_sim_time 会让它回退到别的默认值。
    start_velodyne_convert_tool = Node(
        package="ign_sim_pointcloud_tool",
        executable="ign_sim_pointcloud_tool_node",
        name="ign_sim_pointcloud_tool",
        output="screen",
        namespace=namespace,
        parameters=[configured_params],
    )

    # 3) 仿真真值里程计（空场与静态地图模式使用）
    start_simulation_odometry = Node(
        condition=IfCondition(use_ground_truth_odometry),
        package="srm27_nav_tools",
        executable="simulation_ground_truth_odometry.py",
        name="simulation_ground_truth_odometry",
        output="screen",
        namespace=namespace,
        # 桥接已使用仿真时间戳，适配器无需订阅高频 /clock。
        parameters=[
            {"use_sim_time": False},
            # 仅真值导航启用，发布 odom -> gimbal_yaw。
            {"base_frame": "gimbal_yaw",
             "robot_model": LaunchConfiguration("robot_model"),
             "dongshao_mode": LaunchConfiguration("dongshao_mode")},
            {
                "use_scene_odom_origin": ParameterValue(
                    LaunchConfiguration("use_scene_odom_origin"), value_type=bool),
                "origin_x": ParameterValue(map_to_odom_x, value_type=float),
                "origin_y": ParameterValue(map_to_odom_y, value_type=float),
                "origin_yaw": ParameterValue(map_to_odom_yaw, value_type=float),
            },
        ],
        remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
    )

    # LIO 里程计和 map -> odom 就绪后允许云台自转。真值模式由 SDF 直接驱动关节。
    start_gimbal_spin_gate = Node(
        # IfCondition 接受 'True'/'true'/'1'，与脚本传入的写法兼容。
        condition=IfCondition(use_lio_odometry),
        package="srm27_nav_tools",
        executable="gimbal_spin_gate.py",
        name="gimbal_spin_gate",
        output="screen",
        namespace=namespace,
        parameters=[
            {"use_sim_time": use_sim_time},
            {
                "spin_rate": ParameterValue(
                    effective_gimbal_rate, value_type=float
                )
            },
            {"odometry_topic": "lidar_odometry"},
            {"command_topic": "cmd_gimbal_vel"},
            {"require_map_to_odom": ParameterValue(use_zlocalization_backend, value_type=bool)},
        ],
        remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
    )

    cloud_avoidance = LaunchConfiguration("cloud_avoidance")
    cloud_guard = Node(
        condition=IfCondition(cloud_avoidance),
        package="srm27_nav_tools", executable="cloud_avoidance.py",
        name="cloud_avoidance", namespace=namespace, output="screen",
        parameters=[{"use_sim_time": use_sim_time,
                     "controller_config": ParameterValue(params_file, value_type=str),
                     "robot_model": LaunchConfiguration("robot_model"),
                     "dongshao_mode": LaunchConfiguration("dongshao_mode"),
                     "simulation_profile": True,
                     "minco_avoidance": ParameterValue(
                         LaunchConfiguration("ul_minco_avoidance"), value_type=bool),
                     "scene_config": ParameterValue(LaunchConfiguration("sim_config_file"), value_type=str),
                     "yield_on_turn": ParameterValue(LaunchConfiguration("ul_bypass_yield"), value_type=bool),
                     "terrain_heights": ParameterValue(
            PythonExpression(["'", world, "' == 'rmuc_2027'"]), value_type=bool)}],
        remappings=[("output", cmd_vel_nav_topic)],
        additional_env={"OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "1"},
    )

    # 4) Nav2 栈：参数与速度出口都指向 SRM 版本
    bringup_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "nav2_stack_launch.py")),
        launch_arguments={
            "namespace": namespace,
            "slam": slam,
            "map": map_yaml_file,
            "prior_pcd_file": prior_pcd_file,
            "use_sim_time": use_sim_time,
            "params_file": nav_stack_params,
            "robot_model": LaunchConfiguration("robot_model"),
            "dongshao_mode": LaunchConfiguration("dongshao_mode"),
            "speed_limits_file": speed_limits_file,
            "autostart": autostart,
            "use_composition": use_composition,
            "use_respawn": use_respawn,
            "use_pcd_localization": use_pcd_localization,
            "use_lio_odometry": use_lio_odometry,
            "odometry_frontend": odometry_frontend,
            "zlio_config": LaunchConfiguration("zlio_config"),
            "zlio_body_frame": LaunchConfiguration("zlio_body_frame"),
            # 迁移链路：fake_vel_transform 夹在 Nav2 输出与 mux 之间（方案 §4.4）。
            "use_fake_vel_transform": use_fakeyaw_transform,
            "use_velocity_smoother": use_velocity_smoother,
            "cmd_vel_nav_topic": PythonExpression([
                "'cmd_vel_before_avoidance' if '", cloud_avoidance,
                "'.lower() == 'true' else '", cmd_vel_nav_topic, "'",
            ]),
            "map_to_odom_x": map_to_odom_x,
            "map_to_odom_y": map_to_odom_y,
            "map_to_odom_yaw": map_to_odom_yaw,
            "use_zlocalization_backend": use_zlocalization_backend,
            "zlocalization_backend_config": zlocalization_backend_config,
            "zlocalization_prior_enabled": zlocalization_prior_enabled,
            "zlocalization_prior_initialization_only": zlocalization_prior_initialization_only,
            "zlocalization_loop_enabled": zlocalization_loop_enabled,
            "zlocalization_uwb_enabled": zlocalization_uwb_enabled,
            "zlocalization_prior_map": zlocalization_prior_map,
            "zlocalization_trajectory_directory": zlocalization_trajectory_directory,
        }.items(),
    )

    # 5) 速度出口（mux 是 cmd_vel_sim 的唯一发布者）
    chassis_control_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("srm27_chassis_control"),
                "launch",
                "srm_chassis_control.launch.py",
            )
        ),
        condition=IfCondition(start_chassis_control),
        launch_arguments={
            "decision_required": LaunchConfiguration("decision_required"),
            # 仿真角加速度档位与 speed_limits.yaml 中的 max_angular_accel=30 对齐。
            # 实车入口从 srm_chassis_control.yaml 读取相同的 30 rad/s²。
            "wz_ramp": "30.0",
            "namespace": namespace,
            "use_sim_time": use_sim_time,
            # 显式传底盘控制自己的参数文件：底盘限速（vx_max/vy_max/v_max/wz_max）与超时
            # 都是这条链的权威值，必须与控制器规划用的 limits 一致。虽然该 launch 的默认值
            # 已经指向包内配置，但显式传递能让"参数从哪来"在启动命令里可见，也避免将来
            # 默认值变化时静默改变行为。
            #
            # 限速本身已经搬到 config/simulation/speed_limits.yaml（唯一来源），这里用
            # SpeedLimitParams 在启动时把它合并进底盘配置：mux 与自转链拿到的是同一份
            # 速度档位，改档位不用再回来改这个文件。
            "params_file": SpeedLimitParams(
                os.path.join(
                    get_package_share_directory("srm27_chassis_control"),
                    "config",
                    "srm_chassis_control.yaml",
                ),
                speed_limits_file,
            ),
            # fakeyaw 时是转换器输出；chassis 时与 Nav2/键盘输入相同。
            "nav_topic": mux_nav_topic,
            # 决策层底盘自转（只取 angular.z）：与实车链同名同义。仿真里
            # --chassis-spin / scripts/manual/spin_control.sh 发的就是这个话题。
            "spin_topic": LaunchConfiguration("selected_spin_topic", default=mux_spin_topic),
        }.items(),
    )

    passage_rotation = passage_spin_guard_node(
        namespace, use_sim_time, mux_spin_topic, use_zlocalization_backend,
        IfCondition(LaunchConfiguration("passage_rotation_enabled")),
    )

    rviz_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "rviz_launch.py")),
        condition=IfCondition(use_rviz),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
            "rviz_config": rviz_config_file,
        }.items(),
    )

    ld = LaunchDescription(model_launch_actions())
    ld.add_action(DeclareLaunchArgument(
        "decision_required", default_value="false",
        description="需要行为树许可时开启。手动发 Nav2 目标默认直接使用 mux 输出。",
    ))

    ld.add_action(
        DeclareLaunchArgument(
            "namespace", default_value="red_standard_robot1", description="Top-level namespace"
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "yaw_mode",
            default_value="auto",
            description=(
                "MINCO 航向策略：云台系固定 xy_only（导航只出平移，底盘 wz 走 "
                "rotation_cmd -> srm_cmd_mux）。只有把 mux_spin_topic 留空（单输入回退）"
                "时才按本参数跑，用于 A/B 对照；判停器一律 OmniStoppedGoalChecker"
            ),
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "slam",
            default_value="False",
            description="Whether run a SLAM. If True, it will disable small_gicp and send static tf (map->odom)",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "use_pcd_localization",
            default_value="False",
            description="Use prior-PCD localization instead of a fixed simulation origin",
        )
    )
    ld.add_action(DeclareLaunchArgument("zlio_body_frame", default_value="front_mid360"))
    ld.add_action(DeclareLaunchArgument(
        "zlio_config",
        default_value=os.path.join(bringup_dir, "config/simulation/zlio_mid360.yaml"),
        description="仿真 ZLIO 基础配置，装配外参和量程由车模覆盖",
    ))
    ld.add_action(DeclareLaunchArgument(
        "truth_odom", default_value="False",
        description="显式用 Gazebo 真值定位，供对照及空场测试",
    ))
    ld.add_action(
        DeclareLaunchArgument(
            "use_lio_odometry",
            default_value=PythonExpression([
                "not any(v.lower() in ('true', '1', 'yes', 'on') for v in ('",
                LaunchConfiguration("truth_odom"), "', '", slam, "', '", use_pcd_localization, "'))",
            ]),
            description="使用激光惯性里程计；默认与 Z-Localization 后端协同",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "odometry_frontend",
            default_value=PythonExpression([
                "'zlio' if '", use_lio_odometry, "'.lower() in ('true', '1') else 'point_lio'",
            ]),
            description=(
                "纯 LIO 仿真默认用 zlio；真值/GICP 模式默认用 point_lio。"
                "zlio 在 use_lio_odometry:=True 或 slam:=True 时生效，并会同时起 zlio_bridge "
                "做坐标系改写与换代锚定。启动脚本开关: --lio-frontend"
            ),
        )
    )
    ld.add_action(DeclareLaunchArgument(
        "world", default_value="", description="场景或世界名，留空用仿真配置中的默认场地"))
    ld.add_action(DeclareLaunchArgument(
        "map", default_value="", description="地图名、地图目录或 YAML 路径"))
    ld.add_action(DeclareLaunchArgument(
        "prior_pcd_file", default_value="", description="先验点云，可覆盖场地配套 PCD"))
    ld.add_action(
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="True",
            description="Use simulation (Gazebo) clock if True",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "params_file",
            default_value=os.path.join(
                bringup_dir, "config", "simulation", "nav2_params_srm_fakeyaw.yaml"
            ),
            description="Full path to the ROS2 parameters file to use for all launched nodes",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "speed_limits_file",
            default_value=os.path.join(
                bringup_dir, "config", "simulation", "speed_limits.yaml"
            ),
            description=(
                "仿真速度限幅的唯一来源（控制器 / 平滑器 / mux / 恢复行为的限幅参数）。"
                "启动时合并进 Nav2 参数文件与底盘控制参数文件；控制器、平滑器、mux 三层"
                "的限速都在这里改。给空串可关闭合并，但那会退回插件默认值"
                "（Omni v_linear_max 默认 3.0 m/s），只适合排查问题。"
            ),
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "autostart", default_value="true", description="Automatically startup the nav2 stack"
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "use_composition", default_value="True", description="Whether to use composed bringup"
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "use_respawn",
            default_value="False",
            description="Whether to respawn if a node crashes. Applied when composition is disabled.",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "use_velocity_smoother",
            default_value="True",
            description="True: controller→velocity_smoother→cmd_vel_nav；False: controller 直接输出",
        )
    )
    # 可选规划插件（原 tdt_nav_kit 的两段参数，2026-11-24 收进本入口）：
    #   --yastar-planner + --minisnap-smoother 复现原来的 TDT 仿真链路，
    #   单独打开任何一个也可以（参数各自注入，不互相依赖）。
    ld.add_action(
        DeclareLaunchArgument(
            "use_yastar_planner",
            default_value="",
            choices=["", "True", "False"],
            description=(
                "默认根据场景的轨迹来源选择；True 使用 YAstar，False 保留参数文件中的插件"
            ),
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "use_minisnap_smoother",
            default_value="False",
            choices=["True", "False"],
            description=(
                "True: smoother_server 换成 srm27_nav_smoother::MinimumSnapSmoother，"
                "并把行为树切到带 SmoothPath 的版本；False: 保持 SimpleSmoother"
            ),
        )
    )
    # --- wz 控制迁移 / fakeyaw（方案 §4.4）-------------------------------------
    # 导航固定用 fakeyaw；sim_slam_launch 显式指定 chassis 链和话题。
    fakeyaw_default = "True"
    ld.add_action(
        DeclareLaunchArgument(
            "use_fakeyaw_transform",
            default_value=fakeyaw_default,
            description=(
                "是否启用 fake_vel_transform（fakeyaw 迁移链路）。True 时 Nav2 输出 "
                "cmd_vel_nav_fake，经 fake 转换成为 cmd_vel_nav_body 后进入 mux。"
                "仅建图可以关闭。"
            ),
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "command_frame",
            default_value=PythonExpression([
                "'gimbal_yaw_fake' if ", fakeyaw_default, " else 'base_link'",
            ]),
            description=(
                "MINCO 速度命令坐标系。base_link = 控制器做一次 R(-psi)；"
                "gimbal_yaw_fake = 输出 odom 对齐的平移速度，由 fake_vel_transform 做唯一转换。"
                "必须与参数文件里的 FollowPath.command_frame 一致（不一致会直接报错）。"
            ),
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "mux_spin_topic",
            default_value="rotation_cmd",
            description=(
                "srm_cmd_mux 的第二路输入：决策层底盘自转（只取 angular.z）。"
                "与实车链同名同义；留空 = 单输入（旧行为，导航同时拥有 wz）。"
            ),
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "cmd_vel_nav_topic",
            default_value=FAKEYAW_NAV_TOPIC,
            description=(
                "导航最终速度出口；fakeyaw 链使用 cmd_vel_nav_fake，chassis 链直接接 cmd_vel_nav。"
            ),
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "rviz_config_file",
            default_value=PythonExpression([
                "'", robot_model, "' == 'dongshao' and '", dongshao_mode,
                "' == 'passage' and '", os.path.join(
                    bringup_dir, "rviz", "nav2_dongshao_passage_view.rviz"),
                "' or '", robot_model, "' == 'dongshao' and '",
                os.path.join(bringup_dir, "rviz", "nav2_dongshao_normal_view.rviz"),
                "' or '", os.path.join(bringup_dir, "rviz", "nav2_default_view.rviz"), "'",
            ]),
            description="Full path to the RVIZ config file to use",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "use_rviz", default_value="True", description="Whether to start RVIZ"
        )
    )
    ld.add_action(DeclareLaunchArgument("map_to_odom_x", default_value=""))
    ld.add_action(DeclareLaunchArgument("map_to_odom_y", default_value=""))
    ld.add_action(DeclareLaunchArgument("map_to_odom_yaw", default_value=""))
    ld.add_action(DeclareLaunchArgument(
        "use_scene_odom_origin", default_value="",
        description="配套世界和通行图共用场景里程计原点，可显式覆盖。",
    ))
    ld.add_action(
        DeclareLaunchArgument(
            "use_zlocalization_backend",
            default_value=PythonExpression([
                "'", use_lio_odometry, "'.lower() in ('true', '1', 'yes', 'on') and '",
                odometry_frontend, "' == 'zlio'",
            ]),
            description=(
                "用 srm27_zlocalization_backend 发布 map->odom（默认启用）。"
                "要求 use_lio_odometry:=True + odometry_frontend:=zlio；先验/回环/UWB 独立选择；"
                "与 use_pcd_localization / 静态 map->odom / slam 互斥"
            ),
        )
    )
    ld.add_action(DeclareLaunchArgument("localization_guard", default_value="False"))
    ld.add_action(DeclareLaunchArgument("localization_auto_recovery", default_value="False"))
    ld.add_action(
        DeclareLaunchArgument(
            "zlocalization_backend_config",
            default_value="",
            description=(
                "backend 算法配置绝对路径；空 = 由 localization_launch 用包内默认"
                "（仿真 srm27_localization_sim.yaml）"
            ),
        )
    )
    ld.add_action(DeclareLaunchArgument(
        "zlocalization_prior_enabled", default_value="False",
        description="启用先验配准，需选择与当前车模匹配的地图包",
    ))
    ld.add_action(DeclareLaunchArgument(
        "zlocalization_prior_initialization_only", default_value="False",
        description=(
            "先验只在初始化时匹配一次；首次匹配成功后 map->odom 冻结，"
            "定位完全由前端 ZLIO 里程计传播（需要 zlocalization_prior_enabled:=True）"
        ),
    ))
    ld.add_action(DeclareLaunchArgument(
        "zlocalization_loop_enabled", default_value="False",
        description="启用运行轨迹回环，独立开关，默认关闭",
    ))
    ld.add_action(DeclareLaunchArgument(
        "zlocalization_uwb_enabled", default_value="False",
        description="启用UWB 融合，独立开关，默认关闭",
    ))
    ld.add_action(
        DeclareLaunchArgument(
            "zlocalization_prior_map",
            default_value="",
            description=(
                "先验地图包绝对目录（keyframes.txt + clouds/ + 描述符）。"
                "官方配套场景自动选择，也可由 --zloc-map 覆盖"
            ),
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "zlocalization_trajectory_directory", default_value="",
            description="backend 轨迹地图包绝对目录（先验定位模式不使用）",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "start_simulation",
            default_value="True",
            description="同时启动 Gazebo 与 SRM 模型；外部已经启动时传 False",
        )
    )
    ld.add_action(DeclareLaunchArgument("block_passages", default_value="False"))
    ld.add_action(DeclareLaunchArgument("ul_mixed_route", default_value="False"))
    ld.add_action(DeclareLaunchArgument("ul_bypass_yield", default_value="False"))
    ld.add_action(DeclareLaunchArgument("sim_config_file", default_value=""))
    ld.add_action(
        DeclareLaunchArgument(
            "trajectory_source", default_value="",
            description="规划层轨迹接口（仅支持 topic，留空使用默认值）",
        )
    )
    ld.add_action(DeclareLaunchArgument("gui", default_value="True"))
    ld.add_action(DeclareLaunchArgument("run_immediately", default_value="True"))
    ld.add_action(
        DeclareLaunchArgument(
            "start_chassis_control",
            default_value="True",
            description="是否启动速度出口 srm_cmd_mux",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "gimbal_spin_rate",
            default_value="auto",
            description="云台自转速度 (rad/s)，auto 为常态洞哨对地顺时针 150°/s，其余车模 -1.0，0 关闭扫头",
        )
    )
    # 启动时核对并打印最终速度链与 TF owner（方案 §4.4 的启动日志要求）。
    # 放在最前面：链路配错时第一条日志就说清楚，而不是等 10 s 后 mux 报"导航输入超时"。
    def _speed_chain_report(context, _mux_nav_topic):
        return _report_speed_chain(
            context,
            context.launch_configurations.get("params_file", ""),
            context.launch_configurations.get("use_fakeyaw_transform", "True"),
            context.launch_configurations.get("command_frame", "gimbal_yaw_fake"),
            context.launch_configurations.get("cmd_vel_nav_topic", ""),
            # 用与 include 完全同一个替换求值，避免"核对的是另一套表达式"。
            # perform_substitutions 只接受替换列表，单个替换要先归一化。
            perform_substitutions(
                context, normalize_to_list_of_substitutions(_mux_nav_topic)
            ),
            context.launch_configurations.get("slam", "False"),
        )

    ld.add_action(
        OpaqueFunction(
            function=lambda context: _speed_chain_report(context, mux_nav_topic)
        )
    )

    ld.add_action(DeclareLaunchArgument("cloud_avoidance", default_value="true",
                                        description="默认启用预测式点云动态避障"))
    ld.add_action(OpaqueFunction(function=_resolve_simulation_scene))
    ld.add_action(simulation_cmd)
    ld.add_action(start_velodyne_convert_tool)
    ld.add_action(start_simulation_odometry)
    ld.add_action(start_gimbal_spin_gate)
    ld.add_action(cloud_guard)
    ld.add_action(bringup_cmd)
    ld.add_action(passage_rotation)
    ld.add_action(chassis_control_cmd)
    ld.add_action(rviz_cmd)

    return ld
