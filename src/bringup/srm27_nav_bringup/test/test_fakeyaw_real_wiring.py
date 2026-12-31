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

"""实车迁移链（nav_srm_real_launch.py）的接线回归。

仿真那份链路由 test_fakeyaw_launch_wiring.py 守住；实车入口多了一层**执行端**差异，
而这层错了的表现同样是"链路全绿、车不动"，所以这里钉住四件事：

1. **唯一链路**：实车入口恒走 fakeyaw 迁移链（use_fakeyaw_transform=True、
   command_frame=gimbal_yaw_fake、cmd_vel_nav_topic=cmd_vel_nav_fake）。
2. **mux 出口是 cmd_vel_chassis**：串口节点只会订阅这个名字；出口写成 cmd_vel_sim
   （仿真默认值）时 launch 必须直接报错，而不是让车静默不动。
3. **参数文件与 launch 一致**：fake 的输入/输出 == Nav2 出口/mux 输入；导航参考系在
   bt / 两份 costmap / behavior 四处都是 gimbal_yaw_fake；odom_timeout 容得下实车
   10 Hz 的 /odometry。
4. **云台系（2026-11-08）**：/odometry 的 child = gimbal_yaw 且固定外参已缓存（不再依赖
   关节角 TF）；loam_interface 的开机快照也取 gimbal_yaw，并把 odom 的 z 拉回地面。
5. **两路 wz**：mux 的第二路是决策层 rotation_cmd（只取 angular.z）；导航默认 xy_only
   （只出平移），判停器是只看平移的 OmniStoppedGoalChecker。
6. **TF 树方向**：`odom -> gimbal_yaw` 由本节点直接发（`publish_robot_base_tf`），
   关节角只留在末端 `gimbal_yaw -> base_link`（细节见 test_gimbal_tree_direction.py）。

测试不启动任何节点：只构造 LaunchDescription、求值替换、跑一个 OpaqueFunction。
"""

import os
import sys
from pathlib import Path

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
LAUNCH_FILE = PACKAGE_ROOT / "launch" / "nav_srm_real_launch.py"
CONFIG_DIR = PACKAGE_ROOT / "config" / "real"

FAKEYAW_PARAMS = CONFIG_DIR / "nav2_params_srm_minco_fakeyaw.yaml"
MINCO_PARAMS = CONFIG_DIR / "nav2_params_srm_minco.yaml"
OMNI_PARAMS = CONFIG_DIR / "nav2_params_srm.yaml"


def _assert(condition, message):
    if not condition:
        raise AssertionError(message)


def _sub(context, value):
    """求值替换：同时接受 str、Substitution 与它们的列表。"""
    from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions

    return perform_substitutions(context, normalize_to_list_of_substitutions(value))


def _load_launch_module():
    """按路径加载 launch 模块（不通过 ament index，便于在源码树里直接跑）。"""
    import importlib.util

    spec = importlib.util.spec_from_file_location("srm_real_launch", str(LAUNCH_FILE))
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def _make_context(module, overrides):
    """构造 LaunchDescription 并把声明参数的默认值灌进 LaunchContext。"""
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
    from launch_ros.actions import Node

    description = module.generate_launch_description()
    context = LaunchContext()
    context.launch_configurations["params_file"] = overrides["params_file"]

    arguments = [e for e in description.entities if isinstance(e, DeclareLaunchArgument)]
    # 默认值之间互相引用（mux 出口、yaw_mode 等），多轮求值直到稳定。
    pending = list(arguments)
    for _ in range(len(arguments) + 1):
        progressed = False
        for argument in list(pending):
            name = _sub(context, argument.name)
            if name in overrides:
                pending.remove(argument)
                continue
            try:
                value = _sub(context, argument.default_value)
            except Exception:  # noqa: BLE001 - 依赖尚未就绪，下一轮再来
                continue
            context.launch_configurations[name] = value
            pending.remove(argument)
            progressed = True
        if not progressed:
            break
    _assert(not pending, f"有参数默认值无法求值: {[_sub(context, a.name) for a in pending]}")

    for key, value in overrides.items():
        if key != "params_file":
            context.launch_configurations[key] = value

    includes = [e for e in description.entities if isinstance(e, IncludeLaunchDescription)]
    nodes = [e for e in description.entities if isinstance(e, Node)]
    functions = [e for e in description.entities if isinstance(e, OpaqueFunction)]
    return description, context, includes, nodes, functions


def _run_speed_chain_check(functions, context):
    """执行启动时的速度链核对（launch 里注册的那个 OpaqueFunction）。"""
    for entity in functions:
        result = entity.execute(context)
        if result:
            return [_sub(context, action.msg) for action in result]
    raise AssertionError("没找到速度链核对函数")


def _source_text(source):
    """取 launch 源的路径文本（`LaunchDescriptionSource` 的 location 替换）。"""
    location = getattr(source, "_LaunchDescriptionSource__location", None)
    if location is None:
        return str(source)
    parts = []
    for substitution in location:
        parts.append(str(getattr(substitution, "text", substitution)))
    return "".join(parts)


def _include_arguments(includes, context, target):
    """按目标 launch 文件名取某个 include 的 launch_arguments（已求值）。"""
    for include in includes:
        source = getattr(include, "launch_description_source", None)
        if source is None:
            continue
        if target in _source_text(source):
            arguments = {}
            for key, value in include.launch_arguments:
                arguments[_sub(context, key)] = _sub(context, value)
            return arguments
    raise AssertionError(f"没有找到 {target} 的 include")


# ---------------------------------------------------------------------------
# 用例
# ---------------------------------------------------------------------------
def test_defaults_select_the_migration_chain():
    module = _load_launch_module()
    _, context, includes, _, functions = _make_context(
        module, {"params_file": str(FAKEYAW_PARAMS)}
    )
    conf = context.launch_configurations

    _assert(conf["use_fakeyaw_transform"] == "True", f"实车入口必须默认启用 fake 转换器: {conf}")
    _assert(conf["command_frame"] == "gimbal_yaw_fake", "命令系必须是 gimbal_yaw_fake")
    _assert(conf["cmd_vel_nav_topic"] == "cmd_vel_nav_fake",
            "Nav2 出口必须是 cmd_vel_nav_fake（fake 的输入）")
    _assert(conf["use_chassis_mux"] == "True", "实车入口必须默认串 mux")
    _assert(conf["mux_spin_topic"] == "rotation_cmd",
            "mux 的第二路必须默认是决策层的 rotation_cmd（方案 §4.3）")
    _assert(conf["yaw_mode"] == "xy_only",
            "实车默认必须是 xy_only：导航只出平移，底盘 wz 由决策层给（方案 §4.2）")
    _assert(conf["mux_nav_topic"] == "cmd_vel_nav_body", "mux 输入必须是 fake 的输出")
    _assert(conf["mux_output_topic"] == "cmd_vel_chassis",
            "mux 输出必须是 cmd_vel_chassis（串口节点订阅它）")
    _assert(conf["use_sim_time"] == "False", "实车入口不能开 use_sim_time")
    _assert(conf["params_file"] == str(FAKEYAW_PARAMS) or
            conf["params_file"].startswith(str(CONFIG_DIR.parent)), conf["params_file"])

    nav2 = _include_arguments(includes, context, "nav2_stack_launch.py")
    _assert(nav2["use_fake_vel_transform"] == "True", f"Nav2 必须打开 fake 转换器: {nav2}")
    _assert(nav2["cmd_vel_nav_topic"] == "cmd_vel_before_avoidance", nav2)
    _assert(nav2["use_sim_time"] == "False", nav2)
    _assert(nav2["use_lio_odometry"] == "True", f"实车必须有里程计来源: {nav2}")

    mux = _include_arguments(includes, context, "srm_chassis_control.launch.py")
    _assert(mux["nav_topic"] == "cmd_vel_nav_body", mux)
    _assert(mux["spin_topic"] == "rotation_cmd", f"mux 必须订阅决策层自转: {mux}")
    _assert(mux["output_topic"] == "cmd_vel_chassis", mux)

    messages = "\n".join(_run_speed_chain_check(functions, context))
    _assert("cmd_vel_chassis" in messages and "srm27_nav_protocol" in messages,
            f"启动日志必须打印到串口的完整链路: {messages}")


def test_cloud_avoidance_matches_the_simulation_velocity_field_chain():
    """实车默认由 MINCO 规划绕行，点云保护器监督 MPC 速度。"""
    import yaml

    module = _load_launch_module()
    _, defaults, _, default_nodes, _ = _make_context(
        module, {"params_file": str(FAKEYAW_PARAMS)})
    assert "avoidance_mode" not in defaults.launch_configurations
    _assert(defaults.launch_configurations["cloud_avoidance"] == "true",
            "预测点云避障应默认启用")
    _assert(any(node.node_executable == "cloud_avoidance.py" for node in default_nodes),
            "实车 launch 应具备与仿真相同的云点避障节点入口")

    _, context, includes, nodes, functions = _make_context(
        module, {"params_file": str(FAKEYAW_PARAMS), "cloud_avoidance": "true",
                 "robot_model": "dongshao"})
    nav2 = _include_arguments(includes, context, "nav2_stack_launch.py")
    _assert(nav2["cmd_vel_nav_topic"] == "cmd_vel_before_avoidance",
            f"Nav2 应先输出到避障节点: {nav2}")
    cloud = next(node for node in nodes if node.node_executable == "cloud_avoidance.py")
    from launch_ros.utilities import evaluate_parameters
    settings = evaluate_parameters(context, cloud._Node__parameters)[0]
    assert "avoidance_mode" not in settings
    assert settings["minco_avoidance"] is True
    assert settings["terrain_heights"] is True
    assert settings["robot_model"] == "dongshao"
    assert settings["controller_config"] == str(FAKEYAW_PARAMS)
    assert settings["speed_limits_file"] == context.launch_configurations["speed_limits_file"]
    remaps = [(_sub(context, source), _sub(context, target))
              for source, target in cloud._Node__remappings]
    _assert(("output", "cmd_vel_nav_fake") in remaps,
            f"避障输出应接回 fakeyaw 输入: {remaps}")
    messages = "\n".join(_run_speed_chain_check(functions, context))
    _assert("cmd_vel_before_avoidance" in messages and "cloud_avoidance" in messages,
            f"启动日志应显示避障节点位于 fakeyaw 前: {messages}")

    config = yaml.safe_load(Path(nav2["params_file"]).read_text(encoding="utf-8"))
    for name, source in (("local_costmap", "terrain_map"),
                         ("global_costmap", "terrain_map_ext")):
        costmap = config[name][name]["ros__parameters"]
        layer = costmap["intensity_voxel_layer"]
        _assert(layer["hold_time"] == 0.0, f"{name} 不应保留点云栅格历史")
        _assert(layer["observation_sources"] == source, f"{name} 点云输入不一致")
        _assert(layer[source]["observation_persistence"] == 0.0,
                f"{name} observation persistence 必须为 0")
        _assert(costmap["inflation_layer"]["inflation_radius"] >= costmap["robot_radius"] + 0.02,
                f"{name} 膨胀半径必须覆盖机器人")
    for name in ("terrain_analysis", "terrain_analysis_ext"):
        params = config[name]["ros__parameters"]
        _assert(params["decayTime"] == params["noDecayDis"] == params["voxelTimeUpdateThre"] == 0.0,
                f"{name} 不应保留历史点云")
    local = config["planner_server"]["ros__parameters"]["MincoPlanner"]
    follow = config["controller_server"]["ros__parameters"]["FollowPath"]
    assert local["velocity_field_topic"] == "dynamic_velocity_field"
    assert local["minco"]["adaptive_avoidance"] is True
    assert not follow["safety"].get("project_braking_velocity", False)


def test_params_file_matches_the_launch_wiring():
    """参数文件里的接线必须与 launch 的替换逐一对应（否则链路断开）。"""
    import yaml

    module = _load_launch_module()
    _, context, includes, _, _ = _make_context(module, {"params_file": str(FAKEYAW_PARAMS)})
    cfg = yaml.safe_load(FAKEYAW_PARAMS.read_text())
    fake = cfg["fake_vel_transform"]["ros__parameters"]
    nav2 = _include_arguments(includes, context, "nav2_stack_launch.py")
    mux = _include_arguments(includes, context, "srm_chassis_control.launch.py")

    cloud = next(node for node in module.generate_launch_description().entities
                 if getattr(node, "node_executable", None) == "cloud_avoidance.py")
    remaps = [(_sub(context, source), _sub(context, target))
              for source, target in cloud._Node__remappings]
    _assert(("output", fake["input_cmd_vel_topic"]) in remaps,
            f"避障输出必须接到 fake 输入 {fake['input_cmd_vel_topic']}: {remaps}")
    _assert(fake["output_cmd_vel_topic"] == mux["nav_topic"],
            f"fake 输出 {fake['output_cmd_vel_topic']} != mux 输入 {mux['nav_topic']}")
    _assert(fake["transform_mode"] == "nav_se2", "实车参数必须是 nav_se2（legacy 会叠加自转）")
    _assert(fake["robot_base_frame"] == "gimbal_yaw" and
            fake["fake_robot_base_frame"] == "gimbal_yaw_fake",
            "fake 节点 TF 父子必须与 TF 拓扑一致 (gimbal_yaw -> gimbal_yaw_fake)")
    _assert(float(fake["odom_timeout"]) >= 0.3,
            f"实车 /odometry 是 10 Hz，odom_timeout 至少 0.3 s（当前 {fake['odom_timeout']}）")
    _assert(fake.get("yaw_rate_source") == "imu",
            "云台系下 yaw 外推必须用云台转速（默认 imu；gimbal_rate 待 §8.1 验符号后切换）")
    _assert(fake.get("chassis_cmd_vel_topic", "") == "",
            "cmd_wz 源必须保持关闭（云台系下底盘 wz ≠ 云台转速）")

    scan = cfg["sensor_scan_generation"]["ros__parameters"]
    _assert(scan["robot_base_frame"] == "gimbal_yaw",
            "/odometry 的机器人系必须是 gimbal_yaw（雷达定位直接给出，不经过关节角）")
    _assert(scan.get("cache_robot_base_transform") is True,
            "实车必须打开固定外参缓存，否则关节角断流会拖垮 /odometry（方案 §4.1.1）")
    _assert(scan.get("publish_robot_base_tf") is True,
            "TF 树反转后必须直接发 odom->gimbal_yaw（不能再发 odom->base_link，"
            "否则 base_link 有两个父节点）")
    for node in ("loam_interface", "zlio_bridge"):
        section = cfg[node]["ros__parameters"]
        _assert(section["base_frame"] == "gimbal_yaw",
                f"{node}.base_frame 必须是 gimbal_yaw（开机快照不能含关节角，方案 §4.7）")
        _assert(section.get("ground_frame") == "base_link",
                f"{node}.ground_frame 必须补偿云台高度，否则代价地图的绝对 z 阈值整体上移")

    follow_path = cfg["controller_server"]["ros__parameters"]["FollowPath"]
    _assert(follow_path["base_frame"] == "gimbal_yaw",
            "MINCO 的车体系必须是 odometry 的 child（gimbal_yaw）")
    _assert(follow_path["command_frame"] == context.launch_configurations["command_frame"],
            "参数文件的 command_frame 与 launch 默认值必须一致")
    _assert(follow_path["fake_base_frame"] == fake["fake_robot_base_frame"],
            "FollowPath.fake_base_frame 必须与 fake 节点的 fake_robot_base_frame 一致")
    _assert(follow_path["yaw_policy"]["mode"] == "xy_only",
            "实车参数文件必须是 xy_only（云台系下导航只出平移，方案 §4.2）")
    spin_request = follow_path["spin_request"]
    _assert(spin_request["topic"] == "rotation_cmd",
            f"spin_request.topic 必须是 rotation_cmd（spin_control.sh 发的就是它）: {spin_request}")
    _assert(float(spin_request["timeout"]) > 0.0, "spin_request.timeout 必须为正")

    checker = cfg["controller_server"]["ros__parameters"]["general_goal_checker"]
    _assert("OmniStoppedGoalChecker" in checker["plugin"],
            f"xy_only 下必须用只看平移的判停器（自转时 StoppedGoalChecker 永不判到点）: "
            f"{checker['plugin']}")

    for node in ("bt_navigator", "behavior_server"):
        section = cfg[node]["ros__parameters"]
        _assert(section["robot_base_frame"] == "gimbal_yaw_fake",
                f"{node}.robot_base_frame 必须是 gimbal_yaw_fake")
    for node in ("local_costmap", "global_costmap"):
        section = cfg[node][node]["ros__parameters"]
        _assert(section["robot_base_frame"] == "gimbal_yaw_fake",
                f"{node}.robot_base_frame 必须是 gimbal_yaw_fake")


def test_zlio_real_wiring_uses_g_units_and_livox():
    """ZLIO 的实车输入接线必须是 g/9.81 + livox CustomMsg + livox_imu。"""
    module = _load_launch_module()
    _, context, includes, _, _ = _make_context(module, {"params_file": str(FAKEYAW_PARAMS)})
    nav2 = _include_arguments(includes, context, "nav2_stack_launch.py")

    _assert(nav2["zlio_input_type"] == "livox", nav2)
    _assert(nav2["zlio_lidar_topic"] == "livox/lidar", nav2)
    _assert(nav2["zlio_imu_acceleration_scale"] == "9.81",
            f"实车 MID-360 输出单位是 g，必须 9.81: {nav2}")
    _assert(nav2["zlio_body_frame"] == "livox_imu", nav2)
    _assert(nav2["zlio_config"].endswith("config/real/zlio_mid360.yaml"),
            f"实车必须用 config/real 那份 ZLIO 算法配置: {nav2['zlio_config']}")


def test_yaw_mode_is_injected_into_the_params():
    """yaw_mode 要真的改写参数文件，且判停器跟着换（方案 §4.2）。

    实车默认 xy_only：导航只出平移，底盘 wz 由决策层 rotation_cmd 给。
    se2 / auto 都必须被改写（se2 在云台系下不成立），spin 保留但同样用平移判停器。
    """
    import yaml

    module = _load_launch_module()
    for requested, expected_mode in (
        ("auto", "xy_only"),
        ("xy_only", "xy_only"),
        ("se2", "xy_only"),
        ("spin", "spin"),
    ):
        _, context, includes, _, _ = _make_context(
            module, {"params_file": str(FAKEYAW_PARAMS), "yaw_mode": requested}
        )
        nav2 = _include_arguments(includes, context, "nav2_stack_launch.py")
        path = _sub(context, nav2["params_file"])
        cfg = yaml.safe_load(open(path))
        mode = cfg["controller_server"]["ros__parameters"]["FollowPath"]["yaw_policy"]["mode"]
        plugin = cfg["controller_server"]["ros__parameters"]["general_goal_checker"]["plugin"]
        _assert(mode == expected_mode,
                f"yaw_mode={requested} 应注入成 {expected_mode}，实际 {mode}")
        _assert("OmniStoppedGoalChecker" in plugin,
                f"yaw_mode={requested} 的判停器必须只看平移（自转中停不下来）: {plugin}")


def test_mux_output_must_be_the_serial_topic():
    """mux 出口被改成别的名字时必须直接报错（否则串口收不到速度、车不动）。"""
    module = _load_launch_module()
    _, context, _, _, functions = _make_context(
        module, {"params_file": str(FAKEYAW_PARAMS), "mux_output_topic": "cmd_vel_sim"}
    )
    try:
        _run_speed_chain_check(functions, context)
    except RuntimeError as error:
        _assert("cmd_vel_chassis" in str(error),
                f"报错信息应指明串口节点订阅的话题: {error}")
    else:
        raise AssertionError("mux 出口写成 cmd_vel_sim 没有被拦下来")


def test_old_chain_and_bad_frame_are_rejected():
    """实车入口不接受"不迁移"的配置。"""
    module = _load_launch_module()
    _, context, _, _, functions = _make_context(
        module, {"params_file": str(MINCO_PARAMS), "use_fakeyaw_transform": "False"}
    )
    try:
        _run_speed_chain_check(functions, context)
    except RuntimeError as error:
        _assert("fakeyaw" in str(error), f"报错应说明必须走 fakeyaw 链: {error}")
    else:
        raise AssertionError("use_fakeyaw_transform=False 没有被拦下来")

    _, context, _, _, functions = _make_context(module, {"params_file": str(FAKEYAW_PARAMS)})
    context.launch_configurations["command_frame"] = "gimbal_yaw"
    try:
        _run_speed_chain_check(functions, context)
    except RuntimeError as error:
        _assert("command_frame" in str(error), f"报错应指明 command_frame: {error}")
    else:
        raise AssertionError("不一致的 command_frame 没有被拦下来")


def test_gimbal_relay_is_always_started_and_follows_the_topic_arg():
    """云台关节角中继必须常驻，输入类型随 gimbal_joint_topic 切换。

    revolute 关节的 `base_link -> gimbal_yaw` 这条 TF 只来自 `/joint_states`，
    没有中继时 `robot_state_publisher` 一个动态 TF 都不发，整棵树断开。所以中继
    不能"没话题就不起"：
      · 给了话题 -> float32，用真实回传角（0x0010 第 4 字段，2026-11-08 起可用）；
      · 没给     -> constant 暂位 0 度，TF 与 fixed 等价，结构保持不断。
    """
    module = _load_launch_module()
    _, context, _, nodes, _ = _make_context(
        module,
        {"params_file": str(FAKEYAW_PARAMS), "gimbal_joint_topic": "gimbal_joint_angle"},
    )
    relay = [n for n in nodes
             if getattr(n, "_Node__node_executable", "") == "gimbal_joint_state_relay.py"]
    _assert(len(relay) == 1, f"应该有一个云台关节角中继节点: {len(relay)}")

    def _param(node, context, key):
        # launch_ros 把参数字典归一化成 {(TextSubstitution,): value}，value 可能是
        # tuple[Substitution] / ParameterValue / 字面量，这里统一取出可求值的东西。
        for entry in getattr(node, "_Node__parameters"):
            if not isinstance(entry, dict):
                continue
            for raw_key, raw_value in entry.items():
                if _sub(context, raw_key) != key:
                    continue
                if hasattr(raw_value, "value"):  # ParameterValue
                    return raw_value.value
                return raw_value
        return None

    input_topic = _param(relay[0], context, "input_topic")
    _assert(input_topic is not None, "中继必须声明 input_topic")
    _assert(_sub(context, input_topic) == "gimbal_joint_angle",
            f"input_topic 应跟随 gimbal_joint_topic，实得 {_sub(context, input_topic)}")

    input_type = _param(relay[0], context, "input_type")
    _assert(input_type is not None, "中继必须声明 input_type")
    _assert(_sub(context, input_type) == "float32",
            f"给了话题就该走 float32，实得 {_sub(context, input_type)}")

    # 话题为空 -> constant 暂位（结构已就绪，TF 不断）
    _, empty_context, _, _, _ = _make_context(
        module, {"params_file": str(FAKEYAW_PARAMS), "gimbal_joint_topic": ""})
    _assert(_sub(empty_context, input_type) == "constant",
            f"话题为空时应退回 constant，实得 {_sub(empty_context, input_type)}")


def test_yastar_planner_opt_in_preserves_the_real_navigation_chain():
    """`use_yastar_planner` 的注入行为：ThetaStar -> YAstar 只换 GridBased 一段。

    基线不再直接拿仓库里那份实车参数：2026-11-26（commit 2d7c108）起它**本身就是
    YAstar**，拿它当"未开启"基线会让本用例恒假。这里先确认它是 YAstar（脚本默认值
    与之一致），再在临时目录里把它还原成 ThetaStar 来验注入逻辑。
    """
    import tempfile

    import yaml

    module = _load_launch_module()
    shipped = yaml.safe_load(FAKEYAW_PARAMS.read_text())
    _assert(
        shipped["planner_server"]["ros__parameters"]["GridBased"]["plugin"]
        == "srm27_nav_planner::YAstarGlobalPlanner",
        "实车默认参数文件应该已经是 YAstar（脚本 --yastar-planner 也是默认值）",
    )

    theta = yaml.safe_load(FAKEYAW_PARAMS.read_text())
    theta["planner_server"]["ros__parameters"]["GridBased"] = {
        "plugin": "nav2_theta_star_planner/ThetaStarPlanner",
        "how_many_corners": 8,
        "w_euc_cost": 1.0,
        "w_traversal_cost": 10.0,
        "w_heuristic_cost": 1.0,
    }
    with tempfile.TemporaryDirectory() as tmp:
        theta_path = Path(tmp) / "nav2_params_real_theta.yaml"
        theta_path.write_text(yaml.safe_dump(theta), encoding="utf-8")
        for enabled in ("False", "True"):
            _, context, includes, _, _ = _make_context(
                    module, {"params_file": str(theta_path), "use_yastar_planner": enabled,
                            "cloud_avoidance": "false"}
            )
            args = _include_arguments(includes, context, "nav2_stack_launch.py")
            with open(args["params_file"]) as stream:
                config = yaml.safe_load(stream)

            planner = config["planner_server"]["ros__parameters"]
            grid = planner["GridBased"]
            expected = ("srm27_nav_planner::YAstarGlobalPlanner" if enabled == "True"
                        else "nav2_theta_star_planner/ThetaStarPlanner")
            _assert(planner["planner_plugins"] == ["GridBased"],
                    "BT planner ID must stay GridBased")
            _assert(grid["plugin"] == expected, f"Unexpected global planner: {grid['plugin']}")
            if enabled == "True":
                _assert(grid["mask_num_layers"] == 4, "Upstream YAstar uses 4 mask layers")
                _assert(grid["simplify_epsilon"] == 0.1, "Upstream DP simplify threshold is 0.1 m")
                _assert("path_resample_step" not in grid, "Upstream YAstar does not resample")
                _assert(grid["treat_unknown_as_obstacle"] is True, "Unknown space must be blocked")
            for name in ("local_costmap", "global_costmap", "fake_vel_transform",
                         "smoother_server", "bt_navigator"):
                _assert(config[name] == theta[name],
                        f"YAstar override changed {name} parameters")
            follow_path = config["controller_server"]["ros__parameters"]["FollowPath"]
            _assert(follow_path["plugin"] == "srm27_minco_controller::MincoMpcController",
                    "YAstar override must keep the real-robot controller")
            _assert(follow_path["command_frame"] == "gimbal_yaw_fake", "Unexpected command frame")



def test_passage_profile_controls_both_costmaps_and_routes_rotation_through_arbiter():
    from tempfile import TemporaryDirectory

    import yaml
    from PIL import Image
    from srm27_robot_description import load_geometry

    module = _load_launch_module()
    geometry = load_geometry()
    height = geometry["collision"].get(
        "terrain_vehicle_height", geometry["collision"]["overall_height"])
    model = [2.0, 1.0, 4.0, 3.0, 0.35, 0.10, 2.70, 1.30, 1.60]
    with TemporaryDirectory() as tmp:
        # A semantic mask gives Nav2 a temporary navigation.yaml. The passage
        # profile must still be validated against the surveyed map name.
        source_map = Path(tmp) / "rmuc_2027_real.yaml"
        source_image = source_map.with_suffix(".pgm")
        Image.new("L", (100, 100), 254).save(source_image)
        source_map.write_text(yaml.safe_dump({
            "image": source_image.name, "resolution": 0.05, "origin": [0, 0, 0],
        }))
        (Path(tmp) / "semantic_map.yaml").write_text(yaml.safe_dump({"zones": [{
            "code": "enemy_supply_zone", "type": "forbidden",
            "polygon": [[0, 0], [1, 0], [1, 1], [0, 1]],
        }]}))
        profile = Path(tmp) / "passage_profile.yaml"
        profile.write_text(yaml.safe_dump({
            "calibrated": True,
            "map_name": "rmuc_2027_real",
            "terrain_vehicle_height": height,
            "passage_static_half_width": 0.385,
            "passage_model": [model],
            "passage_surfaces": [[0.0, height + 0.01]],
        }))
        # 不传 passage_geometry 时自动使用 srm27_robot_description 唯一默认车模。
        _, context, includes, _, _ = _make_context(module, {
            "map": str(source_map),
            "params_file": str(FAKEYAW_PARAMS),
            "passage_profile": str(profile),
        })
        for action in module._resolve_passage_rotation(context):
            action.execute(context)
        nav_args = _include_arguments(includes, context, "nav2_stack_launch.py")
        masked_map = Path(nav_args["map"])
        assert masked_map != source_map
        with Image.open(yaml.safe_load(masked_map.read_text())["image"]) as image:
            assert image.getpixel((10, 89)) == 0
            assert image.getpixel((60, 59)) == 254
        with Image.open(source_image) as image:
            assert image.getpixel((10, 89)) == 254
        mux_args = _include_arguments(includes, context, "srm_chassis_control.launch.py")
        assert mux_args["spin_topic"] == "passage/rotation_cmd"
        assert mux_args["output_topic"] == "cmd_vel_chassis"
        params = yaml.safe_load(Path(nav_args["params_file"]).read_text())
        follow = params["controller_server"]["ros__parameters"]["FollowPath"]
        assert follow["passage"]["model"] == model
        assert abs(follow["passage"]["static_half_width"] - 0.385) < 1e-6
        for name in ("local_costmap", "global_costmap"):
            layer = params[name][name]["ros__parameters"]["passage_layer"]
            assert layer["model"] == model
            assert abs(layer["static_half_width"] - 0.385) < 1e-6
            assert layer["route_exclusion"] == (name == "global_costmap")


def test_slam_does_not_read_a_placeholder_navigation_map():
    from tempfile import TemporaryDirectory

    module = _load_launch_module()
    with TemporaryDirectory() as tmp:
        placeholder = Path(tmp) / "unsurveyed.yaml"
        _, context, _, _, _ = _make_context(module, {
            "params_file": str(FAKEYAW_PARAMS), "map": str(placeholder), "slam": "True",
            "odometry_frontend": "point_lio", "use_zlocalization_backend": "False",
        })
        for action in module._resolve_passage_rotation(context):
            action.execute(context)
        assert context.launch_configurations["map"] == str(placeholder)
        assert context.launch_configurations["passage_rotation_enabled"] == "False"
        assert not placeholder.exists()


def test_passage_profile_rejects_uncalibrated_or_mismatched_map():
    from tempfile import TemporaryDirectory

    import yaml
    from srm27_robot_description import load_geometry

    module = _load_launch_module()
    geometry = load_geometry()
    height = geometry["collision"].get(
        "terrain_vehicle_height", geometry["collision"]["overall_height"])
    model = [2.0, 1.0, 4.0, 3.0, 0.35, 0.10, 2.70, 1.30, 1.60]
    with TemporaryDirectory() as tmp:
        uncalibrated = Path(tmp) / "uncalibrated.yaml"
        uncalibrated.write_text(yaml.safe_dump({
            "terrain_vehicle_height": height,
            "passage_model": [model],
        }))
        _, context, includes, _, _ = _make_context(module, {
            "params_file": str(FAKEYAW_PARAMS),
            "passage_profile": str(uncalibrated),
        })
        try:
            _include_arguments(includes, context, "nav2_stack_launch.py")
        except ValueError as err:
            assert "calibrated" in str(err)
        else:
            raise AssertionError("未标记 calibrated: true 的通道配置必须被拒绝")

        wrong_map = Path(tmp) / "wrong_map.yaml"
        wrong_map.write_text(yaml.safe_dump({
            "calibrated": True,
            "map_name": "rmuc_2027_real",
            "terrain_vehicle_height": height,
            "passage_model": [model],
        }))
        _, context, includes, _, _ = _make_context(module, {
            "map": str(Path(tmp) / "other_field.yaml"),
            "params_file": str(FAKEYAW_PARAMS),
            "passage_profile": str(wrong_map),
        })
        try:
            _include_arguments(includes, context, "nav2_stack_launch.py")
        except ValueError as err:
            assert "不一致" in str(err)
        else:
            raise AssertionError("map_name 与加载地图不一致时必须被拒绝")

def test_dongshao_scanned_map_reaches_minco_and_both_terrain_nodes():
    """将 RMUL 图绕原点转 90° 再平移，核对标注工具及两层导航参数。"""
    import math
    import runpy
    from tempfile import TemporaryDirectory

    import yaml
    from srm27_robot_description import load_geometry

    root = PACKAGE_ROOT.parents[2]
    tool = runpy.run_path(str(root / "scripts/mapping/calibrate_rmul_passages.py"))
    module = _load_launch_module()
    stack = runpy.run_path(str(PACKAGE_ROOT / "launch/nav2_stack_launch.py"))
    folded = load_geometry(model="dongshao", dongshao_mode="passage", real=True)["collision"]
    with TemporaryDirectory() as tmp:
        field = root / "maps/rmul_2027"
        meta = yaml.safe_load((field / "rmul_2027.yaml").read_text())
        meta.update(origin=[11.5, -1.5, math.pi / 2], image=str(field / meta["image"]))
        map_file = Path(tmp) / "new_scan.yaml"
        map_file.write_text(yaml.safe_dump(meta))
        holes = [(3.24, 2.8, 90), (10.16, 7.8, 90)]
        data = tool["build_profile"](map_file, holes, confirmed=True)
        assert data["passage_model"][0][:4] == [3.24, 1.55, 3.24, 4.05]
        assert data["passage_model"][1][:4] == [10.16, 6.55, 10.16, 9.05]
        profile = Path(tmp) / "passage_profile.yaml"
        profile.write_text(yaml.safe_dump(data))
        for mode in ("normal", "passage"):
            _, context, includes, _, _ = _make_context(module, {
                "map": str(map_file), "params_file": str(FAKEYAW_PARAMS),
                "passage_profile": str(profile), "robot_model": "dongshao",
                "dongshao_mode": mode, "use_zlocalization_backend": "False",
            })
            for action in module._resolve_passage_rotation(context):
                action.execute(context)
            args = _include_arguments(includes, context, "nav2_stack_launch.py")
            context.launch_configurations.update(args)
            params = stack["MincoPlannerParams"](
                source_file=module.SpeedLimitParams(args["params_file"], args["speed_limits_file"]),
                param_rewrites={}).perform(context)
            config = yaml.safe_load(Path(params).read_text())
            follow = config["controller_server"]["ros__parameters"]["FollowPath"]
            passage = follow["passage"]
            assert passage["lower_gimbal"] is (mode == "normal")
            assert passage["turn_radius"] == 0.495
            assert passage["half_size"] == [v / 2 for v in folded["passage_size_xy"]]
            assert passage["lateral_offset"] == folded["passage_lateral_offset"]
            assert passage["forward_yaw"] == math.pi
            assert passage["model"] == sum(data["passage_model"], [])
            assert follow["trajectory_source"] == "topic"
            assert follow["safety"]["braking_deceleration"] == 7.0
            assert follow["safety"]["reaction_latency"] == 0.1
            if mode == "normal":
                assert follow["safety"]["robot_radius"] == 0.35
                assert follow["safety"]["clearance_margin"] == 0.0146
            planner = config["planner_server"]["ros__parameters"]
            assert planner["passage_model"] == passage["model"]
            assert planner["GridBased"]["plugin"] == "srm27_minco_planner::MincoPlanner"
            assert planner["GridBased"]["minco"]["adaptive_avoidance"] is True
            assert planner["yastar"]["goal_recovery_radius"] > 0
            for name in ("local_costmap", "global_costmap"):
                costmap = config[name][name]["ros__parameters"]
                assert costmap["resolution"] == 0.02
                assert costmap["passage_layer"]["model"] == passage["model"]
                if mode == "normal":
                    assert costmap["robot_radius"] == 0.40
            for name in ("terrain_analysis", "terrain_analysis_ext"):
                terrain = config[name]["ros__parameters"]
                assert terrain["vehicleHeight"] == (0.361 if mode == "normal" else 0.246)
                assert terrain.get("passage_vehicle_height", terrain["vehicleHeight"]) == 0.246
                assert terrain["passage_surfaces"] == [0.0, 0.250, 0.0] * 2


def test_passage_annotation_preserves_unknown_cells_in_old_dashboard_maps():
    import runpy
    from tempfile import TemporaryDirectory
    from unittest import TestCase

    import yaml
    from PIL import Image

    tool = runpy.run_path(str(PACKAGE_ROOT.parents[2] / "scripts/mapping/calibrate_rmul_passages.py"))
    with TemporaryDirectory() as tmp:
        path = Path(tmp) / "scan.yaml"
        path.write_text(yaml.safe_dump(dict(image="scan.pgm", resolution=0.05,
                                            origin=[0, 0, 0], negate=0, free_thresh=0.25)))
        grid = Image.new("L", (80, 40), color=254)
        for gray in (205, 0):
            grid.putpixel((40, 19), gray)
            grid.save(path.with_suffix(".pgm"))
            with TestCase().assertRaisesRegex(ValueError, "未知格或占用格"):
                tool["build_profile"](path, [(2.0, 1.0, 0.0)], confirmed=True)


def test_dongshao_profile_rejects_insufficient_height_wrong_robot_and_bad_resolution():
    from tempfile import TemporaryDirectory
    from unittest import TestCase

    import yaml

    module = _load_launch_module()
    scene = PACKAGE_ROOT.parents[2] / "maps/rmul_2027/simulation/sim.yaml"
    data = yaml.safe_load(scene.read_text())
    data.update(calibrated=True, map_name="test", robot_model="dongshao")
    with TemporaryDirectory() as tmp:
        profile = Path(tmp) / "passage_profile.yaml"
        for override, reason in [
            ({"passage_surfaces": [[0.0, 0.250], [0.0, 0.246]]}, "梁下净高"),
            ({"robot_model": "cos"}, "车型"),
            ({"terrain_vehicle_height": 0.245}, "校验高度"),
            ({"passage_costmap_resolution": 0.1}, "分辨率"),
        ]:
            profile.write_text(yaml.safe_dump(dict(data, **override)))
            with TestCase().assertRaisesRegex(ValueError, reason):
                module.configure_real_passages(yaml.safe_load(FAKEYAW_PARAMS.read_text()),
                                               profile, "test.yaml", "dongshao", "normal")


def _run_all():
    failures = 0
    for name, function in sorted(globals().items()):
        if not name.startswith("test_") or not callable(function):
            continue
        try:
            function()
        except Exception as error:  # noqa: BLE001 - 测试入口需要报告任意失败
            failures += 1
            print(f"FAIL {name}: {error!r}")
        else:
            print(f"PASS {name}")
    return failures


if __name__ == "__main__":
    sys.exit(1 if _run_all() else 0)
