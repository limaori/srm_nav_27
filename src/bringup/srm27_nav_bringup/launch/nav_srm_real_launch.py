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

"""SRM 实车导航入口（与仿真 `nav_srm_simulation_launch.py` 同构的唯一链路）。

2026-11-06：把仿真验证过的 fakeyaw 迁移链原样搬到实车。数据流（与仿真**只差执行端**）::

    MINCO/Nav2(gimbal_yaw_fake) ─cmd_vel_nav_fake─► fake_vel_transform
        ─cmd_vel_nav_body─► srm_cmd_mux ─cmd_vel_chassis─► srm27_nav_protocol ─► 串口 ─► C 板
                                ▲
                   rotation_cmd（决策层底盘 wz）

仿真里最后一段是 `cmd_vel_sim → srm_velocity_adapter → Gazebo`；实车是
`cmd_vel_chassis → srm27_nav_protocol`。**mux 之后的差别只有话题名**，这也是
`output_topic` 成为本入口参数的原因。

2026-11-08（docs/导航改云台系与决策层小陀螺实施方案.md）：导航的"车"改成**云台**。
雷达装在云台上，下位机按云台的"前"执行 vx/vy；导航参考系因此是
`gimbal_yaw`（定位直接给）/ `gimbal_yaw_fake`（与 odom 平行的虚拟系），不再是
`base_link`。导航**只出平移**：`yaw_mode` 实车默认 `xy_only`，底盘 wz 由决策层通过
`rotation_cmd` 进 mux（方案 §4.3），MINCO 不参与。`se2` 在云台系下没有意义
（导航的 yaw 是云台、wz 转的是底盘），脚本层直接拒绝。

`wz` 归属三件必须同时成立的事本入口都会核对：
`use_fakeyaw_transform=True`、`command_frame=gimbal_yaw_fake`、
参数文件里 `FollowPath.command_frame` 与之相同（不一致直接报错，不让"转一次还是转两次"
变成隐含约定）。

与仿真入口的区别（其余全部复用）：
* 没有 Gazebo / 真值里程计 / 点云格式转换器；odom->base_link 由 `sensor_scan_generation`
  从 LIO 反推（`use_lio_odometry:=True` 或 `use_pcd_localization:=True`）。
* 雷达驱动、车体 TF、底盘串口由 `scripts/bringup/start_real_nav.sh` 分标签页拉起（与仿真一致：
  Gazebo 也是脚本单独拉），所以本入口只起"导航 + 速度出口 + RViz"。
* `speed_limits_file` 默认取 `config/real/speed_limits.yaml`；`@fakeyaw` 段会按参数文件
  内容自动命中（smoother 的 yaw 界钳 0），并给 mux 提供 wz_max。
* 云台：仿真里 `--gimbal-spin` 由 Gazebo 插件直接施加；实车云台由下位机驱动。
  `gimbal_joint_topic` 非空时起 `gimbal_joint_state_relay`，把下位机回传角转成
  `/joint_states`（协议 §4.4.1 补齐字段后即可用）。

用法::

    # 默认：ZLIO + Z-Localization + MINCO + fakeyaw + mux（推荐入口是 scripts/bringup/start_real_nav.sh）
    ros2 launch srm27_nav_bringup nav_srm_real_launch.py \\
        map:=/abs/map.yaml prior_pcd_file:=/abs/prior.pcd \\
        params_file:=/abs/config/real/nav2_params_srm_minco_fakeyaw.yaml \\
        use_lio_odometry:=True

    # 小陀螺：底盘 wz 由决策层发 rotation_cmd（mux 消费），导航照常出平移
    ros2 launch srm27_nav_bringup nav_srm_real_launch.py ... yaw_mode:=spin

⚠ 安全：本入口不启动底盘串口节点，但一旦 `srm27_nav_protocol` 在跑、`cmd_vel_chassis`
有数据，车就会动。首跑请架起车辆或守物理急停；C 板固件没有超时清零，进程被 kill -9
时底盘会保持最后一帧速度。
"""

import os
import sys
from pathlib import Path

import yaml

from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_prefix,
    get_package_share_directory,
)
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
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile, ParameterValue
from nav2_common.launch import RewrittenYaml
from srm27_robot_description import model_launch_actions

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
    apply_semantic_forbidden_zones,
    block_low_passages,
    calibrated_profile,
    configure_passage_goal_recovery,
    configure_real_passages,
    passage_spin_guard_node,
)
from srm_speed_limits import SpeedLimitParams  # noqa: E402

#: fakeyaw 迁移链上 Nav2 的输出话题（fake_vel_transform 的输入）。
FAKEYAW_NAV_TOPIC = "cmd_vel_nav_fake"
#: fake 转换后的车体系速度话题（mux 的 nav_topic）。
FAKEYAW_MUX_TOPIC = "cmd_vel_nav_body"
#: 实车执行端话题：srm27_nav_protocol 唯一订阅的速度话题（串口节点的出口名）。
REAL_EXEC_TOPIC = "cmd_vel_chassis"
#: 导航的机器人参考系（2026-11-08 云台系改造，方案 §4.1）：
#:   * 真实系 `gimbal_yaw`：雷达定位直接给出，位置/朝向不经过关节角；
#:   * 虚拟系 `gimbal_yaw_fake`：与 odom 平行、朝向稳定，导航全部用它。
#: MINCO 的 command_frame 必须是后者，平移的 R(-yaw) 只在 fake_vel_transform 做一次。
NAV_BASE_FRAME = "gimbal_yaw"
NAV_FAKE_FRAME = "gimbal_yaw_fake"
#: 实车默认航向策略：导航只出平移（底盘 wz 由决策层 rotation_cmd 进 mux，方案 §4.3）。
DEFAULT_YAW_MODE = "xy_only"
#: 决策层底盘 wz 的输入话题（mux 的第二路，方案 §4.3 / §8.2）。
MUX_SPIN_TOPIC = "rotation_cmd"


def _as_bool(value):
    return str(value).strip().lower() in ("1", "true", "yes", "on")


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
                        cmd_vel_nav_topic, mux_nav_topic, mux_output_topic,
                        use_mux, yaw_mode, cloud_avoidance=False):
    """启动时核对并打印最终速度链与 TF owner（实车版，规则与仿真入口一致）。

    这里只**读参数文件核对**，不改写任何东西：
    * fake 节点的话题与 launch 的 `cmd_vel_nav_topic` / mux `nav_topic` 必须首尾相接；
    * `FollowPath.command_frame` 与 launch 的 `command_frame` 不一致直接报错；
    * 开了 mux 时，mux 的输出**必须**是 `cmd_vel_chassis` —— 否则串口节点收不到速度，
      现场表现是"链路全绿、车不动"。
    """
    if not _as_bool(use_fakeyaw):
        raise RuntimeError(
            "use_fakeyaw_transform=False 不支持实车迁移链：本入口就是 fakeyaw 链路"
            "（导航参考系 gimbal_yaw_fake）。要用旧链（导航不控自转）请走"
            " nav2_stack_launch.py（scripts/bringup/start_real_nav.sh -c omni）。"
        )
    if command_frame != NAV_FAKE_FRAME:
        raise RuntimeError(
            f"fakeyaw 链上 command_frame 必须是 {NAV_FAKE_FRAME}，实际是 {command_frame!r}："
            "速度必须先由 fake_vel_transform 转一次，控制器再转一次就是重复旋转。"
        )

    messages = []
    warnings = []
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
    controller = _find_node_section(cfg, "controller_server") if cfg else None
    follow_path = controller.get("FollowPath") if isinstance(controller, dict) else None

    if not fake_section:
        warnings.append(
            "[速度链] 参数文件里没有 fake_vel_transform 段："
            "fake 节点会退回节点默认话题，链路大概率断开。"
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
                f"[速度链] mux 输入 {mux_nav_topic} 与 fake_vel_transform."
                f"output_cmd_vel_topic={fake_out} 不一致：链路断开（车不会动）。"
            )
        mode = str(fake_section.get("transform_mode", "legacy"))
        if mode != "nav_se2":
            warnings.append(
                f"[速度链] fake_vel_transform.transform_mode={mode}，本链路应为 nav_se2"
                "（legacy 会叠加 cmd_spin，造成角速度双重叠加）。"
            )
        odom_timeout = fake_section.get("odom_timeout")
        if isinstance(odom_timeout, (int, float)) and odom_timeout < 0.3:
            warnings.append(
                f"[速度链] fake_vel_transform.odom_timeout={odom_timeout}s 对实车偏小："
                "实车 /odometry 跟随雷达帧率（约 10 Hz），建议 >= 0.6 s，"
                "否则真值/里程计偶尔慢一拍就会清零速度。"
            )
        extrapolation_topic = str(fake_section.get("chassis_cmd_vel_topic", ""))
        if extrapolation_topic and extrapolation_topic != mux_output_topic:
            warnings.append(
                f"[速度链] yaw 外推的指令源 chassis_cmd_vel_topic={extrapolation_topic} "
                f"不是 mux 的输出 {mux_output_topic}：外推会用错的 wz 序列。"
            )
    if isinstance(follow_path, dict):
        configured = str(follow_path.get("command_frame", ""))
        if configured and configured != command_frame:
            raise RuntimeError(
                "参数文件里 FollowPath.command_frame="
                f"{configured} 与 launch 的 command_frame={command_frame} 不一致："
                f"两者必须同时是 {NAV_FAKE_FRAME}（fake_vel_transform 转一次）。"
            )
        configured_mode = ""
        yaw_policy = follow_path.get("yaw_policy")
        if isinstance(yaw_policy, dict):
            configured_mode = str(yaw_policy.get("mode", ""))
        if configured_mode and configured_mode != yaw_mode:
            # launch 会在下面用 RewrittenYaml 覆盖成 yaw_mode，所以这只是提示。
            messages.append(
                f"[速度链] 参数文件 yaw_policy.mode={configured_mode}，"
                f"启动时改写为 {yaw_mode}（launch 负责，不是配置错误）。"
            )

    if use_mux and mux_output_topic != REAL_EXEC_TOPIC:
        raise RuntimeError(
            f"实车链路里 mux 的输出必须是 {REAL_EXEC_TOPIC}（串口节点订阅的话题），"
            f"实际是 {mux_output_topic!r}：否则 srm27_nav_protocol 收不到速度。"
        )

    if cloud_avoidance:
        chain = (
            "    Nav2[cmd_vel_before_avoidance] → "
            f"cloud_avoidance[{cmd_vel_nav_topic}] → "
            f"fake_vel_transform[{mux_nav_topic}]"
        )
    else:
        chain = f"    Nav2[{cmd_vel_nav_topic}] → fake_vel_transform[{mux_nav_topic}]"
    chain += (f" → srm_cmd_mux[{mux_output_topic}]" if use_mux else " → （不经 mux）")
    chain += " → srm27_nav_protocol → 串口\n"
    if use_mux:
        chain += (
            f"    {MUX_SPIN_TOPIC}(决策层 wz) → srm_cmd_mux（只取 angular.z，"
            "停发 0.25 s 即停转）\n"
        )
    if not use_mux:
        warnings.append(
            f"[速度链] 未启用 mux：导航出口直接是 {mux_nav_topic}，而串口节点订阅的是 "
            f"{REAL_EXEC_TOPIC} —— 除非你把 srm27_nav_protocol 重映射过去，否则车不会动。"
        )
    messages.append("[速度链] 实车 fakeyaw 迁移链:\n" + chain +
                    f"    TF owner: odom->{NAV_BASE_FRAME} = 定位(LIO/GICP/SLAM)；"
                    f"{NAV_BASE_FRAME}->{NAV_FAKE_FRAME} = fake_vel_transform；"
                    "odom->base_link 只给 RViz（经关节角）")
    messages.append(
        f"[速度链] 参数: use_fakeyaw_transform={use_fakeyaw}, command_frame={command_frame}, "
        f"yaw_mode={yaw_mode}, use_chassis_mux={use_mux}"
    )
    if yaw_mode == "se2":
        # 云台系下 se2 不成立：导航的 yaw 是云台，wz 转的是底盘（方案 §4.2）。
        warnings.append(
            "[速度链] yaw_mode=se2 在云台系下没有意义：导航的 yaw 是云台，而 wz 转的是底盘。"
            "底盘 wz 请改用决策层 rotation_cmd（srm_cmd_mux 消费）。"
        )
    if yaw_mode in ("se2", "spin"):
        messages.append(
            "⚠ 本链路导航只出平移（xy_only 语义）：wz 由决策层经 rotation_cmd 进 mux，"
            "MINCO 不参与。C 板固件必须已实现 wz（协议 §3.3 早年写着「被忽略」）。"
            "首跑请架起车辆或守物理急停，先确认符号与增益。"
        )
    for warning in warnings:
        messages.append("⚠ " + warning)
    return [LogInfo(msg="\n".join(messages))]


REAL_YASTAR_OVERRIDE = {
    "plugin": "srm27_nav_planner::YAstarGlobalPlanner",
    "occupancy_threshold": 252,
    "treat_unknown_as_obstacle": True,
    "save_point_max_radius": 0.4,
    # 0.0 会在目标格被动态障碍/地形点占用后让每次重规划都报 "goal unavailable"
    # 并触发恢复行为（实车表现为车停住、反复 abort）。放宽到 0.4 让目标吸附到
    # 最近的可通行格，与 planner 默认值一致。
    "goal_snap_max_radius": 0.4,
    # 2026-11-24: 参数与调用逻辑直接对齐 tdt-nav-kit 开源 main.cpp:
    #   setMaskNumLayers(4), setCostField(1.0, 0.5/(0.1+d)),
    #   search -> simplifyPath(0.1) -> simplifyPathHypot，不加密。
    "cost_inflate_radius": 1.0,
    "mask_num_layers": 4,
    "simplify_epsilon": 0.1,
    "orientation_mode": "tangent",
}


class RealPlannerParams(RewrittenYaml):
    def perform(self, context):
        path = super().perform(context)
        use_yastar = _as_bool(LaunchConfiguration("use_yastar_planner").perform(context))
        use_minisnap = _as_bool(LaunchConfiguration("use_minisnap_smoother").perform(context))
        use_cloud_avoidance = _as_bool(
            LaunchConfiguration("cloud_avoidance").perform(context))
        profile = LaunchConfiguration("passage_profile", default="").perform(context)
        if not use_yastar and use_minisnap and not profile and not use_cloud_avoidance:
            return path

        with open(path, encoding="utf-8") as stream:
            config = yaml.safe_load(stream)
        if profile:
            settings = context.launch_configurations
            # A semantic mask changes the navigation filename, not the map
            # against which the operator surveyed the passage geometry.
            source_map = settings.get("passage_source_map", settings.get("map", ""))
            configure_real_passages(
                config, profile, source_map, settings.get("robot_model"),
                settings.get("dongshao_mode", "normal"), settings.get("passage_geometry"),
            )

        if use_yastar or profile:
            planner = config.get("planner_server", {}).get("ros__parameters", {})
            if planner.get("planner_plugins") != ["GridBased"] or "GridBased" not in planner:
                raise RuntimeError("YAstar 需要单一 GridBased 规划器")
            existing = planner.get("GridBased") or {}
            if existing.get("plugin") == "srm27_minco_planner::MincoPlanner":
                if not profile and use_minisnap and not use_cloud_avoidance:
                    return path
            else:
                merged = dict(REAL_YASTAR_OVERRIDE)
                if existing.get("plugin") == REAL_YASTAR_OVERRIDE["plugin"]:
                    merged.update(existing)
                if merged == existing and not profile and use_minisnap and not use_cloud_avoidance:
                    return path
                planner["GridBased"] = merged
        if not use_minisnap:
            bt = config.get("bt_navigator", {}).get("ros__parameters", {})
            bt["default_nav_to_pose_bt_xml"] = (
                "$(find-pkg-share srm27_nav_bringup)/nav2_bt/navigate_to_pose_w_replanning_and_recovery.xml")
            bt["default_nav_through_poses_bt_xml"] = (
                "$(find-pkg-share srm27_nav_bringup)/nav2_bt/navigate_through_poses_w_replanning_and_recovery.xml")
        if profile:
            configure_passage_goal_recovery(config)
        if use_cloud_avoidance:
            # Match simulation's single-acquisition dynamic velocity-field path.
            # Real terrain_analysis stores ground-relative obstacle height in
            # PointCloud2.intensity, so cloud_avoidance consumes terrain_map.
            for name in ("local_costmap", "global_costmap"):
                section = config[name][name]["ros__parameters"]
                inflation = section["inflation_layer"]
                inflation["inflation_radius"] = max(
                    float(inflation["inflation_radius"]), float(section["robot_radius"]) + 0.02)
                layer = section["intensity_voxel_layer"]
                layer["hold_time"] = 0.0
                source = "terrain_map" if name == "local_costmap" else "terrain_map_ext"
                layer["observation_sources"] = source
                layer[source]["observation_persistence"] = 0.0
                section["update_frequency"] = 20.0
                section["publish_frequency"] = 10.0
            for name in ("terrain_analysis", "terrain_analysis_ext"):
                terrain = config[name]["ros__parameters"]
                terrain.update(decayTime=0.0, noDecayDis=0.0, voxelTimeUpdateThre=0.0)
            planner = config["planner_server"]["ros__parameters"]
            planner.setdefault("MincoPlanner", {})["velocity_field_topic"] = "dynamic_velocity_field"
        # 需要合并时写临时文件，源文件保持只读：launch 不应修改仓库里的配置。
        import tempfile

        handle = tempfile.NamedTemporaryFile(
            mode="w", prefix="srm27_real_nav_params_", suffix=".yaml", delete=False)
        with handle as stream:
            yaml.safe_dump(config, stream)
        return handle.name



def _resolve_passage_rotation(context):
    settings = context.launch_configurations
    enabled = bool(settings["passage_profile"])
    upstream = settings["mux_spin_topic"]
    if _as_bool(settings.get("block_passages", "False")):
        if not enabled:
            raise ValueError("封洞绕行需要已标定的通道配置")
        profile = calibrated_profile(settings["passage_profile"], settings["map"], settings["robot_model"])
        if not profile.get("map_name"):
            raise ValueError("封洞配置必须绑定实测地图")
        blocked = block_low_passages(settings["map"], profile["passage_model"])
        return [
            SetLaunchConfiguration("map", blocked),
            SetLaunchConfiguration("passage_profile", ""),
            SetLaunchConfiguration("passage_rotation_enabled", "False"),
            SetLaunchConfiguration("selected_spin_topic", upstream),
        ]
    map_file = settings.get("map", "")
    map_actions = []
    if enabled:
        map_actions.append(SetLaunchConfiguration("passage_source_map", map_file))
    # The real SLAM entry point can pass a placeholder for a future survey.
    if map_file and not _as_bool(settings.get("slam", "False")):
        blocked = apply_semantic_forbidden_zones(map_file)
        if blocked != str(Path(map_file).resolve()):
            map_actions.append(SetLaunchConfiguration("map", blocked))
    if enabled and (not _as_bool(settings["use_chassis_mux"]) or not upstream):
        raise ValueError("实车过洞需要底盘 mux 和独立自转话题")
    return map_actions + [
        SetLaunchConfiguration("passage_rotation_enabled", str(enabled)),
        SetLaunchConfiguration("selected_spin_topic", "passage/rotation_cmd" if enabled else upstream),
    ]

def _default_backend_config(profile):
    """backend 是可选实验包：没装时返回空串，由 localization_launch 在真正启用时报错。"""
    try:
        share = get_package_share_directory("srm27_zlocalization_backend")
    except PackageNotFoundError:
        return ""
    return os.path.join(share, "config", profile)


def generate_launch_description():
    bringup_dir = get_package_share_directory("srm27_nav_bringup")
    launch_dir = os.path.join(bringup_dir, "launch")

    namespace = LaunchConfiguration("namespace")
    slam = LaunchConfiguration("slam")
    map_yaml_file = LaunchConfiguration("map")
    prior_pcd_file = LaunchConfiguration("prior_pcd_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")
    speed_limits_file = LaunchConfiguration("speed_limits_file")
    chassis_mux_params_file = LaunchConfiguration("chassis_mux_params_file")
    autostart = LaunchConfiguration("autostart")
    use_composition = LaunchConfiguration("use_composition")
    use_respawn = LaunchConfiguration("use_respawn")
    rviz_config_file = LaunchConfiguration("rviz_config_file")
    use_rviz = LaunchConfiguration("use_rviz")
    use_pcd_localization = LaunchConfiguration("use_pcd_localization")
    use_lio_odometry = LaunchConfiguration("use_lio_odometry")
    odometry_frontend = LaunchConfiguration("odometry_frontend")
    zlio_config = LaunchConfiguration("zlio_config")
    use_velocity_smoother = LaunchConfiguration("use_velocity_smoother")
    cmd_vel_nav_topic = LaunchConfiguration("cmd_vel_nav_topic")
    cloud_avoidance = LaunchConfiguration("cloud_avoidance")
    map_to_odom_x = LaunchConfiguration("map_to_odom_x")
    map_to_odom_y = LaunchConfiguration("map_to_odom_y")
    map_to_odom_yaw = LaunchConfiguration("map_to_odom_yaw")
    # Z-Localization backend 实验模式（默认关闭）：只透传，接线在 localization_launch。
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

    use_chassis_mux = LaunchConfiguration("use_chassis_mux")
    mux_nav_topic = LaunchConfiguration("mux_nav_topic")
    mux_spin_topic = LaunchConfiguration("mux_spin_topic")
    mux_output_topic = LaunchConfiguration("mux_output_topic")

    gimbal_joint_topic = LaunchConfiguration("gimbal_joint_topic")

    yaw_mode_arg = LaunchConfiguration("yaw_mode")
    # 实车默认 xy_only（2026-11-08 云台系改造，方案 §4.2）：导航只出平移，
    # 底盘 wz 由决策层 rotation_cmd 进 mux。auto 与 xy_only 等价。
    effective_yaw_mode = PythonExpression([
        "'", yaw_mode_arg, "' if '", yaw_mode_arg,
        "' not in ('auto', 'se2') else 'xy_only'",
    ])
    # 判停器与航向策略必须配套：xy_only / spin 下车到点时可能仍在自转（小陀螺由决策层
    # 控制），StoppedGoalChecker 的角速度判停永远不会通过，必须换成只看平移的
    # OmniStoppedGoalChecker（方案 §4.2）。
    effective_goal_checker = PythonExpression([
        "'srm27_nav_plugins/OmniStoppedGoalChecker' if '", yaw_mode_arg,
        "' in ('spin', 'xy_only', 'auto', 'se2') "
        "else 'nav2_controller::StoppedGoalChecker'",
    ])

    # Nav2 栈的参数文件：在通用文件之上注入航向策略与判停器（点分全路径，
    # 见 nav2_common RewrittenYaml 的 substitute_params "total path" 分支）。
    # root_key 留空：nav2_stack 内部的 RewrittenYaml 会再做命名空间包装。
    nav_stack_params = RealPlannerParams(
        source_file=params_file,
        root_key=None,
        param_rewrites={
            "controller_server.ros__parameters.FollowPath.yaw_policy.mode": effective_yaw_mode,
            "controller_server.ros__parameters.general_goal_checker.plugin":
                effective_goal_checker,
        },
        convert_types=True,
    )

    # 1) Nav2 栈（定位 + 导航 + fake_vel_transform，全部由 nav2_stack 负责）
    bringup_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "nav2_stack_launch.py")),
        launch_arguments={
            "namespace": namespace,
            "slam": slam,
            "map": map_yaml_file,
            "prior_pcd_file": prior_pcd_file,
            "use_sim_time": use_sim_time,
            "params_file": nav_stack_params,
            "speed_limits_file": speed_limits_file,
            "autostart": autostart,
            "use_composition": use_composition,
            "use_respawn": use_respawn,
            "use_pcd_localization": use_pcd_localization,
            "use_lio_odometry": use_lio_odometry,
            "odometry_frontend": odometry_frontend,
            "zlio_config": zlio_config,
            # 实车的 ZLIO 输入接线（与仿真那份不同：消息格式、话题名、IMU 单位、帧名）。
            # 抄仿真会让滤波器当场发散：仿真 IMU 是 m/s²（scale 1.0），实车 MID-360 是 g（9.81）。
            "robot_model": LaunchConfiguration("robot_model"),
            "dongshao_mode": LaunchConfiguration("dongshao_mode"),
            "lidar_xyz": LaunchConfiguration("lidar_xyz"),
            "lidar_rpy": LaunchConfiguration("lidar_rpy"),
            "zlio_input_type": "livox",
            "zlio_lidar_topic": "livox/lidar",
            "zlio_imu_topic": "livox/imu_saturated",
            "zlio_imu_acceleration_scale": "9.81",
            "zlio_body_frame": "livox_imu",
            # 迁移链路：fake_vel_transform 夹在 Nav2 输出与 mux 之间。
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

    # 2) 速度出口：srm_cmd_mux（cmd_vel_chassis 的唯一发布者）
    chassis_mux_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("srm27_chassis_control"),
                "launch",
                "srm_chassis_control.launch.py",
            )
        ),
        condition=IfCondition(use_chassis_mux),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
            # 显式传底盘控制自己的参数文件：限速（vx_max/vy_max/v_max/wz_max）与超时是
            # 这条链的权威值，必须与控制器规划用的 limits 一致。
            "params_file": SpeedLimitParams(
                chassis_mux_params_file, speed_limits_file
            ),
            # mux 的输入 1：fake_vel_transform 的输出（只取平移）。
            "nav_topic": mux_nav_topic,
            # mux 的输入 2：决策层的底盘 wz（方案 §4.3）。留空 = 单输入（导航同时拥有 wz）。
            "spin_topic": LaunchConfiguration("selected_spin_topic", default=mux_spin_topic),
            # 实车出口必须是串口节点订阅的话题。
            "output_topic": mux_output_topic,
            "decision_required": LaunchConfiguration("decision_required"),
        }.items(),
    )

    passage_rotation = passage_spin_guard_node(
        namespace, use_sim_time, mux_spin_topic, use_zlocalization_backend,
        IfCondition(LaunchConfiguration("passage_rotation_enabled")),
    )

    cloud_guard = Node(
        condition=IfCondition(cloud_avoidance),
        package="srm27_nav_tools",
        executable="cloud_avoidance.py",
        name="cloud_avoidance",
        output="screen",
        namespace=namespace,
        parameters=[{
            "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
            "controller_config": ParameterValue(params_file, value_type=str),
            "speed_limits_file": ParameterValue(speed_limits_file, value_type=str),
            "robot_model": LaunchConfiguration("robot_model"),
            "dongshao_mode": LaunchConfiguration("dongshao_mode"),
            # Real terrain_analysis publishes ground-relative height in intensity.
            "terrain_heights": ParameterValue(True, value_type=bool),
        }],
        remappings=[("output", cmd_vel_nav_topic)],
        additional_env={"OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "1"},
    )

    # 3) 云台关节角 -> /joint_states（**必须起**，见下）
    #    2026-11-08 起 TF 树反转（URDF gimbal_is_root:=true，由 start_real_nav.sh 传给
    #    robot_state_publisher）：gimbal_yaw 是根，gimbal_yaw->base_link 这条 TF 只来自
    #    /joint_states。没有发布者时 robot_state_publisher 一个动态 TF 都不发，底盘那一支
    #    （base_link/wheel_*）从树上断开 —— RViz 里车体模型消失。导航不受影响（它用
    #    odom->gimbal_yaw），但底盘的朝向、自车过滤都要这条，所以中继必须常驻。
    #      · 给了 gimbal_joint_topic -> 用真实回传角（协议 0x0010 第 4 字段）；
    #      · 没给 -> constant 模式，暂位 0 度：TF 与 fixed 完全等价，但结构已就绪，
    #        以后只传 gimbal_joint_topic 即可，不用再动模型/launch。
    gimbal_relay_cmd = Node(
        package="srm27_nav_tools",
        executable="gimbal_joint_state_relay.py",
        name="gimbal_joint_state_relay",
        output="screen",
        namespace=namespace,
        parameters=[
            {"use_sim_time": ParameterValue(use_sim_time, value_type=bool)},
            {"input_topic": gimbal_joint_topic},
            {
                "input_type": PythonExpression([
                    "'float32' if '", gimbal_joint_topic, "' != '' else 'constant'",
                ])
            },
            {"constant_angle": 0.0},
        ],
        remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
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
    ld.add_action(DeclareLaunchArgument("lidar_xyz", default_value=""))
    ld.add_action(DeclareLaunchArgument("lidar_rpy", default_value=""))
    ld.add_action(DeclareLaunchArgument("decision_required", default_value="true"))
    ld.add_action(DeclareLaunchArgument(
        "cloud_avoidance", default_value="true",
        description="启用预测式 terrain_map 动态避障",
    ))

    ld.add_action(
        DeclareLaunchArgument(
            "namespace", default_value="", description="Top-level namespace (实车默认根命名空间)"
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "yaw_mode",
            default_value=DEFAULT_YAW_MODE,
            description=(
                "MINCO 航向策略：xy_only（默认，导航只出平移；底盘 wz 由决策层 "
                "rotation_cmd 进 mux）/ spin（同上，保留给 A/B 对照）/ auto"
                "（= xy_only）/ se2（云台系下不成立，会告警）。"
                "判停器统一换成 OmniStoppedGoalChecker（只看平移）"
            ),
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "slam", default_value="False", description="Whether run SLAM"
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "use_pcd_localization",
            default_value="False",
            description="Use prior-PCD localization (small_gicp) for map->odom",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "use_lio_odometry",
            default_value="True",
            description=(
                "LIO 提供 odom->base_link（实车默认 True：没有 Gazebo 真值，"
                "必须有里程计来源，否则 Nav2 起不来）"
            ),
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "odometry_frontend",
            default_value=PythonExpression([
                "'zlio' if '", use_lio_odometry, "'.lower() in ('true','1','yes','on') and not any(",
                "v.lower() in ('true','1','yes','on') for v in ('", slam, "','", use_pcd_localization,
                "')) else 'point_lio'",
            ]),
            description=(
                "里程计前端: point_lio 或 zlio（默认，实车参数见 "
                "config/real/zlio_mid360.yaml）。zlio 需要 use_lio_odometry:=True"
            ),
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "zlio_config",
            default_value=os.path.join(
                bringup_dir, "config", "real", "zlio_mid360.yaml"
            ),
            description="ZLIO 算法配置（实车那份：IMU 单位 g、livox CustomMsg、实车外参）",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "map",
            default_value=os.path.join(
                bringup_dir, "map", "real", "srm_site_01.yaml"
            ),
            description="Full path to the map YAML file to load",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "prior_pcd_file",
            default_value=os.path.join(bringup_dir, "pcd", "real", "srm_site_01.pcd"),
            description="Full path to prior PCD file to load (仅 --reloc 需要)",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "use_sim_time", default_value="False", description="实车使用系统时钟"
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "params_file",
            default_value=os.path.join(
                bringup_dir, "config", "real", "nav2_params_srm_minco_fakeyaw.yaml"
            ),
            description="实车迁移链参数文件（MINCO + gimbal_yaw 云台系）",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "use_yastar_planner",
            default_value="False",
            choices=["True", "False"],
            description="Use srm27_nav_planner::YAstarGlobalPlanner as the GridBased global planner",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "use_minisnap_smoother",
            default_value="True",
            choices=["True", "False"],
            description="是否启用 MinimumSnap 路径平滑器；False 时使用不含 SmoothPath 的行为树",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "speed_limits_file",
            default_value=os.path.join(
                bringup_dir, "config", "real", "speed_limits.yaml"
            ),
            description=(
                "实车速度限幅的唯一来源。启动时合并进 Nav2 参数文件与 srm_cmd_mux 配置；"
                "`@fakeyaw` 段按参数文件内容自动命中（把 smoother 的 yaw 界钳 0）。"
            ),
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "chassis_mux_params_file",
            default_value=os.path.join(
                get_package_share_directory("srm27_chassis_control"),
                "config",
                "srm_chassis_control.yaml",
            ),
            description="srm_cmd_mux 的基础配置（限速由 speed_limits_file 合并进来）",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "use_chassis_mux",
            default_value="True",
            description=(
                "是否串 srm_cmd_mux。它是 cmd_vel_chassis 的唯一发布者，负责钳位、"
                "导航超时清零与 stop_all/resume_all 急停服务。建议常开"
            ),
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "mux_nav_topic",
            default_value=FAKEYAW_MUX_TOPIC,
            description="mux 的输入（fake_vel_transform 的输出）",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "mux_spin_topic",
            default_value=MUX_SPIN_TOPIC,
            description=(
                "mux 的第二路输入：决策层底盘自转（只取 angular.z）。实车默认 rotation_cmd；"
                "留空 = 单输入（导航同时拥有平移与 wz，旧行为）"
            ),
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "mux_output_topic",
            default_value=REAL_EXEC_TOPIC,
            description=(
                "mux 的输出 = 串口节点订阅的话题。实车必须 cmd_vel_chassis，"
                "改成别的名字 launch 会直接报错"
            ),
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "gimbal_joint_topic",
            default_value="",
            description=(
                "云台关节角回传话题（空=不起中继）。实车云台由下位机驱动，"
                "协议补齐关节角字段后指过去；在此之前请保持云台固定，否则 base_link yaw 会差一个云台角"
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
            description="Whether to respawn if a node crashes (composition disabled only)",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "use_velocity_smoother",
            default_value="True",
            description="True: controller→velocity_smoother→cmd_vel_nav_fake；False: 直接输出",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "use_fakeyaw_transform",
            default_value="True",
            description="是否启用 fake_vel_transform（实车唯一链路，必须为 True）",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "command_frame",
            default_value=NAV_FAKE_FRAME,
            description=(
                "MINCO 速度命令坐标系。实车迁移链必须是 gimbal_yaw_fake（与 odom 平行）："
                "控制器输出 odom 对齐的平移速度，由 fake_vel_transform 做唯一一次 R(-yaw)"
            ),
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "cmd_vel_nav_topic",
            default_value=FAKEYAW_NAV_TOPIC,
            description=(
                "导航链路最终速度出口（fakeyaw 链上是 fake_vel_transform 的输入）。"
                "必须与参数文件 fake_vel_transform.input_cmd_vel_topic 一致"
            ),
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "rviz_config_file",
            default_value=os.path.join(bringup_dir, "rviz", "nav2_default_view.rviz"),
            description="Full path to the RVIZ config file to use",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "use_rviz", default_value="True", description="Whether to start RVIZ"
        )
    )
    ld.add_action(DeclareLaunchArgument("map_to_odom_x", default_value="0.0"))
    ld.add_action(DeclareLaunchArgument("map_to_odom_y", default_value="0.0"))
    ld.add_action(DeclareLaunchArgument("map_to_odom_yaw", default_value="0.0"))
    ld.add_action(
        DeclareLaunchArgument(
            "use_zlocalization_backend",
            default_value=PythonExpression([
                "'", use_lio_odometry, "'.lower() in ('true','1','yes','on') and '",
                odometry_frontend, "' == 'zlio'",
            ]),
            description=(
                "用 srm27_zlocalization_backend 发布 map->odom（ZLIO 导航默认开启）。"
                "要求 use_lio_odometry:=True + odometry_frontend:=zlio；先验/回环/UWB 独立选择；"
                "与 use_pcd_localization / 静态 map->odom / slam 互斥"
            ),
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "zlocalization_backend_config",
            default_value=_default_backend_config("srm27_localization_real.yaml"),
            description=(
                "backend 算法配置（实车 profile，继承包内 backend.yaml）；"
                "空 = 由 localization_launch 用包内默认"
            ),
        )
    )
    ld.add_action(DeclareLaunchArgument(
        "zlocalization_prior_enabled", default_value="False",
        description="启用先验配准，独立开关，默认关闭",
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
                "由 start_real_nav.sh 的 --zloc-map 传入"
            ),
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "zlocalization_trajectory_directory", default_value="",
            description="backend 轨迹地图包绝对目录（先验定位模式不使用）",
        )
    )

    # 启动时核对并打印最终速度链与 TF owner。放在最前面：链路配错时第一条日志就说清楚，
    # 而不是等 10 s 后 mux 报"导航输入超时"或车干脆不动。
    def _speed_chain_report(context, _mux_nav_topic, _mux_output_topic):
        return _report_speed_chain(
            context,
            context.launch_configurations.get("params_file", ""),
            context.launch_configurations.get("use_fakeyaw_transform", "True"),
            context.launch_configurations.get("command_frame", NAV_FAKE_FRAME),
            context.launch_configurations.get("cmd_vel_nav_topic", ""),
            # 用与 include 完全同一个替换求值，避免"核对的是另一套表达式"。
            perform_substitutions(
                context, normalize_to_list_of_substitutions(_mux_nav_topic)
            ),
            perform_substitutions(
                context, normalize_to_list_of_substitutions(_mux_output_topic)
            ),
            _as_bool(context.launch_configurations.get("use_chassis_mux", "True")),
            context.launch_configurations.get("yaw_mode", "auto"),
            _as_bool(context.launch_configurations.get("cloud_avoidance", "False")),
        )

    ld.add_action(
        OpaqueFunction(
            function=lambda context: _speed_chain_report(
                context, mux_nav_topic, mux_output_topic
            )
        )
    )

    ld.add_action(DeclareLaunchArgument(
        "passage_profile", default_value="",
        description="当前地图经过校验的通道几何 YAML（需含 calibrated: true）"))
    ld.add_action(DeclareLaunchArgument(
        "passage_geometry", default_value="",
        description="可选：覆盖实车标定几何 YAML；留空默认使用 srm27_robot_description 唯一车模"))
    ld.add_action(DeclareLaunchArgument("block_passages", default_value="False"))
    ld.add_action(OpaqueFunction(function=_resolve_passage_rotation))
    ld.add_action(cloud_guard)
    ld.add_action(bringup_cmd)
    ld.add_action(passage_rotation)
    ld.add_action(chassis_mux_cmd)
    ld.add_action(gimbal_relay_cmd)
    ld.add_action(rviz_cmd)

    return ld
