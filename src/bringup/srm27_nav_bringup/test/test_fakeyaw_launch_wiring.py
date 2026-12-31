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

"""wz 控制迁移 / fakeyaw 的 launch 接线回归（方案 §4.4）。

这一层错了的表现是"车不动"或"重复旋转"，而且从日志上很难直接看出来，所以把三件事测住：

1. **唯一链路**：本入口恒走 fakeyaw 迁移链（`use_fakeyaw_transform=True`、
   `command_frame=gimbal_yaw_fake`、`cmd_vel_nav_topic=cmd_vel_nav_fake`）；独立自转链
   已于 2026-10-19 删除，`use_fakeyaw_transform=False` 必须直接报错而不是退回旧行为。
2. **一致性核对真的会拒绝**：参数文件里的 `FollowPath.command_frame` 与 launch 的
   `command_frame` 不一致时必须直接报错，而不是让"转一次还是转两次"变成隐含约定。
3. **节点接线正确**：Nav2 的速度出口 == fake_vel_transform 的输入 == fakeyaw 配置里的
   `input_cmd_vel_topic`；mux 的 `nav_topic` == fake 的输出；mux 的 `spin_topic`
   == `rotation_cmd`（2026-11-12 云台系：wz 与导航解耦，由决策层给）。
4. **云台系参考系**：四处 `robot_base_frame` / `FollowPath.command_frame` 都是
   `gimbal_yaw_fake`，`yaw_policy.mode=xy_only`，判停器是只看平移的
   `OmniStoppedGoalChecker`（导航不再拥有 wz）。

测试不启动任何节点：只构造 LaunchDescription、求值替换、跑一个 OpaqueFunction。
"""

import os
import sys
from pathlib import Path

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
LAUNCH_FILE = PACKAGE_ROOT / "launch" / "nav_srm_simulation_launch.py"
CONFIG_DIR = PACKAGE_ROOT / "config" / "simulation"

FAKEYAW_PARAMS = CONFIG_DIR / "nav2_params_srm_fakeyaw.yaml"
MINCO_PARAMS = CONFIG_DIR / "nav2_params_srm_minco.yaml"
BASELINE_PARAMS = CONFIG_DIR / "simulation" / "nav2_params_srm.yaml"
if not BASELINE_PARAMS.is_file():  # pragma: no cover - 正常路径
    BASELINE_PARAMS = CONFIG_DIR / "nav2_params_srm.yaml"


def _assert(condition, message):
    if not condition:
        raise AssertionError(message)


def _sub(context, value):
    """求值替换：同时接受 str、Substitution 与它们的列表。"""
    from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions

    return perform_substitutions(context, normalize_to_list_of_substitutions(value))


def _load_launch_module(path=LAUNCH_FILE):
    """按路径加载 launch 模块（不通过 ament index，便于在源码树里直接跑）。"""
    import importlib.util

    spec = importlib.util.spec_from_file_location(path.stem, str(path))
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def _make_context(module, overrides):
    """构造 LaunchDescription 并把声明参数的默认值灌进 LaunchContext。"""
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction

    description = module.generate_launch_description()
    context = LaunchContext()
    context.launch_configurations["params_file"] = overrides["params_file"]

    arguments = [e for e in description.entities if isinstance(e, DeclareLaunchArgument)]
    # 默认值之间互相引用（command_frame 依赖 params_file 是否 fakeyaw），所以多轮求值直到稳定。
    pending = list(arguments)
    for _ in range(len(arguments) + 1):
        progressed = False
        for argument in list(pending):
            name = _sub(context, argument.name)
            # overrides 优先：params_file 由调用方给定，其余也允许显式覆盖默认值。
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
    functions = [e for e in description.entities if isinstance(e, OpaqueFunction)]
    return description, context, includes, functions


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


def _chassis_include_arguments(includes, context):
    return _include_arguments(includes, context, "srm_chassis_control.launch.py")


def _nav2_include_arguments(includes, context):
    return _include_arguments(includes, context, "nav2_stack_launch.py")


def test_fakeyaw_config_turns_the_whole_chain_on():
    module = _load_launch_module()
    _, context, includes, functions = _make_context(
        module, {"params_file": str(FAKEYAW_PARAMS)}
    )

    _assert(context.launch_configurations["use_fakeyaw_transform"] == "True",
            f"fakeyaw 配置应默认启用迁移链路: {context.launch_configurations}")
    _assert(context.launch_configurations["command_frame"] == "gimbal_yaw_fake",
            "云台系 fakeyaw 配置的命令系必须是 gimbal_yaw_fake")
    _assert(context.launch_configurations["cmd_vel_nav_topic"] == "cmd_vel_nav_fake",
            "fakeyaw 链上 Nav2 的输出必须是 cmd_vel_nav_fake")

    nav2 = _nav2_include_arguments(includes, context)
    _assert(nav2["use_fake_vel_transform"] == "True", f"Nav2 入口必须打开 fake 转换器: {nav2}")
    _assert(nav2["cmd_vel_nav_topic"] == "cmd_vel_before_avoidance",
            f"启用预测避障时 Nav2 应先输出到避障节点: {nav2}")

    chassis = _chassis_include_arguments(includes, context)
    _assert(chassis["nav_topic"] == "cmd_vel_nav_body",
            f"mux 的 nav_topic 必须是 fake 转换器的输出: {chassis}")
    _assert(chassis["spin_topic"] == "rotation_cmd",
            f"云台系 wz 归决策层：mux 的 spin_topic 必须是 rotation_cmd: {chassis}")
    _assert("wz_control_mode" not in chassis and "start_rotation_sender" not in chassis,
            f"独立自转链已删除，mux 不该再有 wz_control_mode/自转发送器参数: {chassis}")

    messages = "\n".join(_run_speed_chain_check(functions, context))
    _assert("gimbal_yaw_fake" in messages and "cmd_vel_nav_body" in messages,
            f"启动日志必须打印最终速度链: {messages}")
    assert "cmd_vel_before_avoidance" in messages and "cloud_avoidance" in messages
    _assert("rotation_cmd" in messages,
            f"启动日志必须写明 wz 来自决策层 rotation_cmd: {messages}")


def test_prediction_avoidance_is_default_and_random_cars_remain_opt_in():
    """预测避障和 Gazebo 随机障碍车分别控制。"""
    import importlib.util

    module = _load_launch_module()
    _, context, _, _ = _make_context(module, {"params_file": str(FAKEYAW_PARAMS)})
    assert context.launch_configurations["cloud_avoidance"].lower() == "true"

    sim_path = PACKAGE_ROOT.parents[2] / "src/simulation/srm27_gazebo_simulator/launch/srm_sim.launch.py"
    spec = importlib.util.spec_from_file_location("srm_sim_launch_for_test", sim_path)
    sim = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(sim)
    from launch.actions import DeclareLaunchArgument
    arguments = [action for action in sim.generate_launch_description().entities
                 if isinstance(action, DeclareLaunchArgument)]
    dynamic_obstacles = next(action for action in arguments
                             if _sub(context, action.name) == "dynamic_obstacles")
    assert _sub(context, dynamic_obstacles.default_value).lower() == "false"


def test_params_file_topics_match_the_launch_wiring():
    """参数文件里 fake 节点的话题必须与 launch 的接线逐一对应（否则链路断开）。"""
    import yaml

    module = _load_launch_module()
    _, context, includes, _ = _make_context(module, {"params_file": str(FAKEYAW_PARAMS)})
    cfg = yaml.safe_load(FAKEYAW_PARAMS.read_text())
    fake = cfg["fake_vel_transform"]["ros__parameters"]
    nav2 = _nav2_include_arguments(includes, context)
    chassis = _chassis_include_arguments(includes, context)
    _assert(chassis["decision_required"] == "false", "直接启动仿真应允许手动 Nav2 目标")

    module = _load_launch_module()
    cloud = next(node for node in module.generate_launch_description().entities
                 if getattr(node, "node_executable", None) == "cloud_avoidance.py")
    remaps = [(_sub(context, source), _sub(context, target))
              for source, target in cloud._Node__remappings]
    _assert(("output", fake["input_cmd_vel_topic"]) in remaps,
            f"避障输出必须接到 fake 输入 {fake['input_cmd_vel_topic']}: {remaps}")
    _assert(fake["output_cmd_vel_topic"] == chassis["nav_topic"],
            f"fake 输出 {fake['output_cmd_vel_topic']} != mux 输入 {chassis['nav_topic']}")
    _assert(fake["transform_mode"] == "nav_se2", "fakeyaw 配置的 transform_mode 必须是 nav_se2")
    _assert(fake["robot_base_frame"] == "gimbal_yaw" and
            fake["fake_robot_base_frame"] == "gimbal_yaw_fake",
            "fake 节点的 TF 父子关系必须与云台系 TF 拓扑一致")
    _assert(fake["yaw_rate_source"] == "imu",
            "云台系下 yaw 外推必须用云台自己的实测转速（imu），不能用底盘 cmd_wz")

    follow_path = cfg["controller_server"]["ros__parameters"]["FollowPath"]
    _assert(follow_path["base_frame"] == "gimbal_yaw",
            "FollowPath.base_frame 必须是真实云台（与 fake 节点的父系一致）")
    _assert(follow_path["command_frame"] == context.launch_configurations["command_frame"],
            "参数文件的 command_frame 与 launch 默认值必须一致")
    _assert(follow_path["fake_base_frame"] == fake["fake_robot_base_frame"],
            "FollowPath.fake_base_frame 必须与 fake 节点的 fake_robot_base_frame 一致")
    _assert(follow_path["yaw_policy"]["mode"] == "xy_only",
            "云台系配置导航只出平移（yaw_policy.mode=xy_only），wz 归决策层")
    goal_checker = cfg["controller_server"]["ros__parameters"]["general_goal_checker"]
    _assert("OmniStoppedGoalChecker" in goal_checker["plugin"],
            f"导航只出平移时必须用只看平移的判停器: {goal_checker['plugin']}")
    _assert("rot_stopped_velocity" not in goal_checker,
            "OmniStoppedGoalChecker 不应再依赖 rot_stopped_velocity")
    for node in ("bt_navigator", "local_costmap", "global_costmap", "behavior_server"):
        section = cfg[node]
        section = section.get(node, section)["ros__parameters"]
        _assert(section["robot_base_frame"] == "gimbal_yaw_fake",
                f"{node}.robot_base_frame 必须是 gimbal_yaw_fake")

    # 定位链：/odometry 与 TF 的机器人参考系都必须是真实云台，且不经过关节角。
    scan = cfg["sensor_scan_generation"]["ros__parameters"]
    _assert(scan["robot_base_frame"] == "gimbal_yaw",
            "sensor_scan_generation.robot_base_frame 必须是 gimbal_yaw")
    _assert(scan["cache_robot_base_transform"] is True,
            "云台系必须缓存固定外参（lidar -> gimbal_yaw），否则关节角仍会进 /odometry")
    _assert(scan["publish_robot_base_tf"] is True,
            "LIO/GICP 模式必须直接发 odom -> gimbal_yaw（不能发 odom -> base_link）")
    for node in ("loam_interface", "zlio_bridge"):
        section = cfg[node]["ros__parameters"]
        _assert(section["base_frame"] == "gimbal_yaw",
                f"{node}.base_frame 必须是 gimbal_yaw")
        _assert(section["ground_frame"] == "base_link",
                f"{node}.ground_frame 必须是 base_link（把 odom 的 z 原点拉回地面）")


def test_old_chain_config_is_rejected():
    """独立自转链已删除：非 fakeyaw 的配置不能再启动（没有合法链路可走）。"""
    module = _load_launch_module()
    for params in (BASELINE_PARAMS, MINCO_PARAMS):
        _, context, _, functions = _make_context(
            module, {"params_file": str(params), "use_fakeyaw_transform": "False"}
        )
        try:
            _run_speed_chain_check(functions, context)
        except RuntimeError as error:
            _assert("独立自转链" in str(error), f"报错应说明自转链已删除: {error}")
        else:
            raise AssertionError(f"{params.name} + use_fakeyaw_transform=False 没有被拦下来")


def test_inconsistent_command_frame_is_rejected():
    """参数文件说 gimbal_yaw_fake、launch 说 base_link（或反过来）必须直接失败。"""
    module = _load_launch_module()
    _, context, _, functions = _make_context(module, {"params_file": str(FAKEYAW_PARAMS)})
    # 伪造：参数文件是云台系 fakeyaw 的（command_frame=gimbal_yaw_fake），但 launch 传 base_link。
    context.launch_configurations["command_frame"] = "base_link"
    try:
        _run_speed_chain_check(functions, context)
    except RuntimeError as error:
        _assert("command_frame" in str(error), f"报错信息应指明 command_frame: {error}")
    else:
        raise AssertionError("不一致的 command_frame 没有被拦下来")

    # 反向：关掉 fakeyaw（= 没有 fake 转换节点）时也必须被拦下来。
    _, context, _, functions = _make_context(
        module, {"params_file": str(FAKEYAW_PARAMS), "use_fakeyaw_transform": "False"}
    )
    try:
        _run_speed_chain_check(functions, context)
    except RuntimeError as error:
        _assert("fakeyaw" in str(error), f"报错信息应指明 fakeyaw: {error}")
    else:
        raise AssertionError("关掉 fakeyaw 后没有被拦下来")


def test_scene_uses_active_geometry_unless_passed_an_explicit_override():
    from tempfile import TemporaryDirectory
    import yaml

    from srm27_robot_description import load_geometry

    module = _load_launch_module()
    tmp = TemporaryDirectory()
    scene = Path(tmp.name) / "sim.yaml"

    def read_parameters(overrides, robot_model="legacy", dongshao_mode="normal"):
        scene.write_text(yaml.safe_dump(overrides))
        _, context, includes, _ = _make_context(module, {
            "params_file": str(FAKEYAW_PARAMS), "sim_config_file": str(scene),
            "robot_model": robot_model, "dongshao_mode": dongshao_mode,
            "rviz_config_file": "", "cloud_avoidance": "false",
        })
        path = _nav2_include_arguments(includes, context)["params_file"]
        generated = yaml.safe_load(Path(path).read_text())
        original = yaml.safe_load(FAKEYAW_PARAMS.read_text())
        for name in ("local_costmap", "global_costmap"):
            expected = original[name][name]["ros__parameters"]["inflation_layer"]
            assert generated[name][name]["ros__parameters"]["inflation_layer"] == expected
        return generated

    collision = load_geometry()["collision"]
    height = collision.get("terrain_vehicle_height", collision["overall_height"])
    base = yaml.safe_load(FAKEYAW_PARAMS.read_text())
    radius = base["controller_server"]["ros__parameters"]["FollowPath"]["safety"]["robot_radius"]
    for changes in ({}, {"navigation_clearance_radius": radius - 0.04},
                    {"terrain_vehicle_height": height + 0.05,
                         "navigation_clearance_radius": radius + 0.04,
                         "terrain_max_ground_slope_deg": 25.0}):
        parameters = read_parameters(changes)
        for name in ("terrain_analysis", "terrain_analysis_ext"):
            terrain = parameters[name]["ros__parameters"]
            assert terrain["vehicleHeight"] == changes.get("terrain_vehicle_height", height)
            assert terrain.get("maxGroundSlopeDeg") == changes.get("terrain_max_ground_slope_deg")
        follow = parameters["controller_server"]["ros__parameters"]["FollowPath"]
        assert follow["safety"]["robot_radius"] == changes.get("navigation_clearance_radius", radius)

    import unittest
    for invalid in (0.0, -0.35, float("nan"), float("inf"), True, "0.35", None):
        with unittest.TestCase().assertRaisesRegex(ValueError, "finite positive"):
            read_parameters({"navigation_clearance_radius": invalid})

    lanes = [[2.55, 7.76, 4.60, 9.80, 0.35, 0.4, 2.1, 0.9, 1.3]]
    parameters = read_parameters({"navigation_clearance_radius": 0.15,
                                  "passage_model": lanes,
                                  "passage_costmap_resolution": 0.02,
                                  "passage_static_half_width": 0.385,
                                  "passage_surfaces": [[0.0, height + 0.01]] * len(lanes)},
                                 robot_model="dongshao", dongshao_mode="passage")
    follow = parameters["controller_server"]["ros__parameters"]["FollowPath"]
    assert follow["passage"]["model"] == lanes[0]
    assert follow["safety"]["use_center_space_costmap"]
    assert follow["safety"]["robot_radius"] == 0.15
    assert "limits" not in follow
    for name in ("local_costmap", "global_costmap"):
        costmap = parameters[name][name]["ros__parameters"]
        assert costmap["resolution"] == 0.02
        assert costmap["plugins"][-2:] == ["inflation_layer", "passage_layer"]
        assert costmap["passage_layer"]["model"] == lanes[0]
        assert costmap["passage_layer"]["static_half_width"] == 0.385
        assert costmap["passage_layer"]["route_exclusion"] == (name == "global_costmap")


def test_optional_yastar_and_minisnap_injection():
    """可选规划插件的参数注入：默认不改链路，打开后只替换两段。"""
    import yaml

    module = _load_launch_module()
    base = yaml.safe_load(FAKEYAW_PARAMS.read_text())
    base_grid = base["planner_server"]["ros__parameters"]["GridBased"]
    base_smoother = base["smoother_server"]["ros__parameters"]

    # 默认（两个开关都关）：参数文件逐字保持不变。
    _, context, includes, _ = _make_context(module, {"params_file": str(FAKEYAW_PARAMS)})
    nav2 = _nav2_include_arguments(includes, context)
    with open(nav2["params_file"], encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    default_config = config
    _assert(
        config["planner_server"]["ros__parameters"]["GridBased"] == base_grid,
        "默认仿真链路不应改动 GridBased",
    )
    _assert(
        config["smoother_server"]["ros__parameters"] == base_smoother,
        "默认仿真链路不应改动 smoother_server",
    )

    # 打开两个开关：只替换 planner/smoother 两段，其余段逐字不变。
    _, context, includes, _ = _make_context(
        module,
        {
            "params_file": str(FAKEYAW_PARAMS),
            "use_yastar_planner": "True",
            "use_minisnap_smoother": "True",
        },
    )
    nav2 = _nav2_include_arguments(includes, context)
    with open(nav2["params_file"], encoding="utf-8") as stream:
        config = yaml.safe_load(stream)

    grid = config["planner_server"]["ros__parameters"]["GridBased"]
    _assert(
        grid["plugin"] == "srm27_nav_planner::YAstarGlobalPlanner",
        f"YAstar 开关没有替换全局规划器: {grid}",
    )
    _assert(grid["mask_num_layers"] == 4, "上游 main.cpp 固定 4 层 Mask")
    _assert(grid["simplify_epsilon"] == 0.1, "上游 DP 化简阈值 0.1 m")
    _assert("path_resample_step" not in grid, "上游不做输出加密")

    smoother = config["smoother_server"]["ros__parameters"]
    _assert(
        smoother["smoother_plugins"] == ["minimum_snap_smoother"],
        f"平滑器实例名不对: {smoother.get('smoother_plugins')}",
    )
    _assert(
        smoother["minimum_snap_smoother"]["plugin"]
        == "srm27_nav_smoother::MinimumSnapSmoother",
        f"平滑器插件 ID 不对: {smoother['minimum_snap_smoother']}",
    )
    smoother_params = smoother["minimum_snap_smoother"]
    _assert(smoother_params["order"] == 6, "上游 setOrder(6) = 五次多项式")
    _assert(smoother_params["backend"] == "corridor", "上游 main.cpp 用 OSQPCorridor")
    for removed in ("path_resample_step", "corner_round_cut",
                    "fallback_to_resampled", "init_vel_from_odom", "min_points"):
        _assert(removed not in smoother_params, f"上游没有 {removed} 参数")
    bt = config["bt_navigator"]["ros__parameters"]
    _assert(
        "navigate_to_pose_w_smoothing.xml" in bt["default_nav_to_pose_bt_xml"],
        f"打开平滑器后行为树必须带 SmoothPath: {bt['default_nav_to_pose_bt_xml']}",
    )
    _assert(
        "navigate_through_poses_w_smoothing.xml"
        in bt["default_nav_through_poses_bt_xml"],
        f"多目标行为树也必须带 SmoothPath: {bt['default_nav_through_poses_bt_xml']}",
    )
    # controller_server 的两个 yaw/判停键由 nav_stack_params 统一改写，
    # bt_navigator 在打开平滑器时按设计改两份 BT —— 两者都单独断言。
    for name in ("local_costmap", "global_costmap", "fake_vel_transform",
                 "behavior_server"):
        _assert(config[name] == default_config[name], f"规划插件注入改动了 {name}")
    _assert(
        config["controller_server"]["ros__parameters"]["FollowPath"]["plugin"]
        == base["controller_server"]["ros__parameters"]["FollowPath"]["plugin"],
        "规划插件注入不应改动控制器",
    )


def test_yastar_override_keeps_a_params_file_that_is_already_yastar():
    """参数文件本身就是 YAstar（例如 maps/<图>/simulation/nav2_params_yastar.yaml）时，
    launch 只能补它没写的键，不能把里面的调参整段冲掉。"""
    import tempfile

    import yaml

    module = _load_launch_module()
    base = yaml.safe_load(FAKEYAW_PARAMS.read_text())
    base["planner_server"]["ros__parameters"]["GridBased"] = {
        "plugin": "srm27_nav_planner::YAstarGlobalPlanner",
        "cost_inflate_radius": 0.7,     # 故意和硬编码 1.0 不同，代表调参现场
        "simplify_epsilon": 0.25,
    }
    with tempfile.TemporaryDirectory() as tmp:
        params = Path(tmp) / "nav2_params_yastar.yaml"
        params.write_text(yaml.safe_dump(base), encoding="utf-8")
        _, context, includes, _ = _make_context(
            module, {"params_file": str(params), "use_yastar_planner": "True"}
        )
        nav2 = _nav2_include_arguments(includes, context)
        with open(nav2["params_file"], encoding="utf-8") as stream:
            grid = yaml.safe_load(stream)["planner_server"]["ros__parameters"]["GridBased"]

    _assert(grid["cost_inflate_radius"] == 0.7, "参数文件里的调参被硬编码值覆盖了")
    _assert(grid["simplify_epsilon"] == 0.25, "参数文件里的调参被硬编码值覆盖了")
    _assert(grid["mask_num_layers"] == 4, "文件里没写的规范键应该被补上")
    _assert(grid["treat_unknown_as_obstacle"] is False, "仿真档 unknown 不挡")


def test_route_progress_is_not_throttled_with_global_planning():
    from xml.etree import ElementTree

    for variant, hz in (("route_aware", 3.0), ("slalom", 0.02),
                        ("w_replanning_and_recovery", 3.0)):
        name = f"navigate_through_poses_{variant}.xml"
        root = ElementTree.parse(PACKAGE_ROOT / "nav2_bt" / name)
        pipeline = root.find(".//PipelineSequence")
        progress, rate = pipeline[:2]
        assert progress.tag == "RemovePassedGoalsByRoute", name
        assert progress.get("keep_last") == "true"
        assert float(progress.get("radius")) == 0.40
        assert progress.get("approach_radius") is None
        assert progress.get("route_margin") is None
        assert pipeline[-1].tag == "AllIntermediateGoalsReached"
        assert pipeline[-1].get("goals") == "{goals}"
        if variant == "slalom":
            assert rate.find(".//SmoothPath") is not None
        assert progress.get("input_goals") == progress.get("output_goals") == "{goals}"
        assert rate.tag == "ReplanOnGoalUpdate" and float(rate.get("hz")) == hz
        assert rate.get("goals") == "{goals}"
        assert rate.get("planning_goals") == "{planning_goals}"
        assert len(root.findall(".//RemovePassedGoalsByRoute")) == 1
        assert rate.find(".//ComputePathThroughPoses").get("goals") == "{planning_goals}"
        commit = rate.find(".//CommitRoutePath")
        assert commit is not None and commit.get("goals") == "{goals}"
        assert commit.get("planning_goals") == "{planning_goals}"
        assert rate.find(".//PassageCommitted").get("goals") == progress.get(
            "route_request") == "{route_request}"


def test_smoothed_through_poses_uses_waypoints_only_to_shape_one_route():
    from xml.etree import ElementTree

    root = ElementTree.parse(
        PACKAGE_ROOT / "nav2_bt" / "navigate_through_poses_w_smoothing.xml")
    sequence = root.find(".//SequenceStar")
    assert sequence is not None
    compute = sequence.find("./RecoveryNode/ComputePathThroughPoses")
    assert compute is not None and compute.get("goals") == "{goals}"
    assert sequence.find("./SmoothPath") is not None
    follow = sequence.find("./RecoveryNode[@name='FollowPath']/FollowPath")
    assert follow is not None and follow.get("path") == "{smoothed_path}"
    assert root.find(".//RemovePassedGoalsByRoute") is None
    assert root.find(".//AllIntermediateGoalsReached") is None
    assert root.find(".//ReplanOnGoalUpdate") is None


def test_passage_lease_stays_inside_replan_rate_and_preserves_active_path():
    from xml.etree import ElementTree

    trees = PACKAGE_ROOT / "nav2_bt"
    for name in (
        "navigate_to_pose_w_replanning_and_recovery.xml",
        "navigate_through_poses_w_replanning_and_recovery.xml",
        "navigate_through_poses_route_aware.xml",
        "navigate_through_poses_slalom.xml",
        "navigate_to_pose_w_smoothing.xml",
    ):
        root = ElementTree.parse(trees / name)
        rate = root.find(".//RateController")
        if rate is None:
            rate = root.find(".//ReplanOnGoalUpdate")
        guard = rate.find("./ReactiveFallback")
        assert guard[0].tag == "PassageCommitted", name
        copy = guard.find(".//SetBlackboard")
        commit = guard.find(".//CommitRoutePath")
        active_path = root.find(".//FollowPath").attrib["path"]
        if commit is not None:
            assert commit.get("path") == active_path, name
            assert commit.get("candidate") != active_path, name
        else:
            assert copy.attrib["output_key"] == active_path[1:-1], name
            assert copy.attrib["value"] != active_path, name


def test_slalom_scene_parameters_preserve_geometry_and_planner_ownership():
    import yaml
    from srm27_robot_description import load_geometry

    module = _load_launch_module()
    scene = PACKAGE_ROOT.parents[2] / "maps/rmul_slalom/simulation/sim.yaml"
    _, context, includes, _ = _make_context(module, {
        "params_file": str(FAKEYAW_PARAMS), "sim_config_file": str(scene),
        "robot_model": "dongshao", "dongshao_mode": "normal",
        "use_zlocalization_backend": "False", "truth_odom": "True",
        "use_lio_odometry": "False", "odometry_frontend": "point_lio",
        "use_yastar_planner": "True", "use_minisnap_smoother": "True",
        "rviz_config_file": "", "cloud_avoidance": "false",
    })
    path = _nav2_include_arguments(includes, context)["params_file"]
    stack = _load_launch_module(PACKAGE_ROOT / "launch" / "nav2_stack_launch.py")
    merged = stack.MincoPlannerParams(source_file=path, param_rewrites={}).perform(context)
    config = yaml.safe_load(Path(merged).read_text())
    follow = config["controller_server"]["ros__parameters"]["FollowPath"]
    radius = yaml.safe_load(FAKEYAW_PARAMS.read_text())["controller_server"]["ros__parameters"]["FollowPath"]["safety"]["robot_radius"]
    assert follow["safety"]["robot_radius"] == radius
    assert follow["safety"]["clearance_margin"] == 0.02
    assert config["controller_server"]["ros__parameters"]["general_goal_checker"]["xy_goal_tolerance"] == 0.18
    assert follow["safety"]["project_braking_velocity"] is True
    assert follow.get("trajectory_source") == "topic"
    bt = config["bt_navigator"]["ros__parameters"]["default_nav_through_poses_bt_xml"]
    assert bt.endswith("/navigate_through_poses_slalom.xml")
    assert not follow["safety"].get("use_center_space_costmap", False)
    assert "passage" not in follow or not follow["passage"].get("enabled", False)
    for name in ("local_costmap", "global_costmap"):
        costmap = config[name][name]["ros__parameters"]
        assert costmap["resolution"] == 0.008
        if name == "local_costmap":
            assert min(costmap["width"], costmap["height"]) / 2 >= follow["esdf_crop_horizon"]
        assert costmap["footprint_padding"] == 0.0
        assert abs(costmap["robot_radius"] - radius - 0.02) < 1e-9
        assert costmap["inflation_layer"]["inflation_radius"] == 0.30
        assert "passage_layer" not in costmap["plugins"]
    planner = config["planner_server"]["ros__parameters"]
    assert planner["GridBased"]["plugin"] == "srm27_minco_planner::MincoPlanner"
    assert "minco" not in follow
    assert planner["GridBased"]["path_centering_max_displacement"] == 0.20
    assert planner["GridBased"]["minco"]["w_obstacle"] == 24000.0
    assert planner["GridBased"]["minco"]["w_jerk"] == 0.0
    assert planner["GridBased"]["opt_frequency"] == 15.0
    assert planner["GridBased"]["planning_horizon"] == follow["planning_horizon"] == 3.85
    assert follow["mpc"]["cruise_feedforward"] == 0.065
    assert planner["yastar"]["minimum_clearance"] == 0.453
    smooth = config["smoother_server"]["ros__parameters"]["minimum_snap_smoother"]
    assert smooth["strict_collision"] is True
    assert smooth["minimum_clearance"] == 0.453
    assert smooth["collision_iter"] >= 6
    assert smooth["input_max_segment_length"] == 1.2
    assert smooth["max_corridor_range"] == 0.085
    assert planner["yastar"]["goal_recovery_radius"] == 0.15


def test_slalom_limits_keep_sim_and_real_drive_profiles_explicit():
    import yaml

    real_dir = PACKAGE_ROOT / "config/real"
    real = yaml.safe_load((real_dir / "nav2_params_srm_minco_fakeyaw.yaml").read_text())
    real_follow = real["controller_server"]["ros__parameters"]["FollowPath"]
    scene = yaml.safe_load((PACKAGE_ROOT.parents[2] / "maps/rmul_slalom/simulation/sim.yaml").read_text())
    overrides = scene["navigation_overrides"]
    sim_limits = yaml.safe_load((CONFIG_DIR / "speed_limits.yaml").read_text())
    sim_linear = sim_limits["controller_server@minco"]["ros__parameters"]["FollowPath"]["limits"]
    real_limits = yaml.safe_load((real_dir / "speed_limits.yaml").read_text())
    real_linear = real_limits["controller_server@minco"]["ros__parameters"]["FollowPath"]["limits"]
    assert sim_linear["max_linear_speed"] == 3.0
    assert sim_linear["max_linear_accel"] == 10.0
    assert sim_linear["max_angular_speed"] == 10.0
    assert sim_linear["max_angular_accel"] == 30.0
    assert real_linear["max_linear_speed"] == 3.0
    assert real_linear["max_linear_accel"] == 10.0
    assert real_linear["max_angular_speed"] == 10.0
    assert real_linear["max_angular_accel"] == 30.0
    assert "velocity_smoother" not in overrides and "srm_cmd_mux" not in overrides
    follow = overrides["controller_server"]["ros__parameters"]["FollowPath"]
    planner = overrides["planner_server"]["ros__parameters"]["MincoPlanner"]
    for layer in (follow, planner):
        assert "limits" not in layer
        assert not {"braking_deceleration", "reaction_latency"} & layer.get("safety", {}).keys()
    assert "minco" not in follow
    assert "project_braking_velocity" not in real_follow["safety"]
    assert real_follow["mpc"].get("cruise_feedforward", 0.0) == 0.0
    smoother = overrides["smoother_server"]["ros__parameters"]["minimum_snap_smoother"]
    assert smoother["max_speed"] == sim_linear["max_linear_speed"]
    assert smoother["max_acc"] == sim_linear["max_linear_accel"]
    recovery = overrides["controller_server"]["ros__parameters"]["FollowPath"]["recovery"]
    assert recovery["escape_speed"] == real_follow["recovery"]["escape_speed"]


def test_scene_overrides_are_ignored_for_mapping():
    from tempfile import TemporaryDirectory
    import yaml

    module = _load_launch_module()
    with TemporaryDirectory() as directory:
        scene = Path(directory) / "sim.yaml"
        scene.write_text(yaml.safe_dump({"navigation_overrides": {
            "controller_server": {"ros__parameters": {"scene_test_marker": 42}},
            "planner_server": {"ros__parameters": {"yastar": {"scene_test_marker": 42}}},
        }}))
        _, context, includes, _ = _make_context(module, {
            "params_file": str(FAKEYAW_PARAMS), "sim_config_file": str(scene), "slam": "True",
            "use_lio_odometry": "False", "odometry_frontend": "point_lio",
            "use_zlocalization_backend": "False",
        })
        path = _nav2_include_arguments(includes, context)["params_file"]
        config = yaml.safe_load(Path(path).read_text())
        assert "scene_test_marker" not in config["controller_server"]["ros__parameters"]
        planner = config["planner_server"]["ros__parameters"]
        assert "scene_test_marker" not in planner.get("yastar", {})


def test_mesh_swept_circle_covers_dongshao_visual_and_collision_geometry():
    import math
    import numpy as np
    from srm27_robot_description import load_geometry
    from srm27_robot_description.dongshao_runtime import cad_transforms, vertices

    module = _load_launch_module()
    for mode in ("normal", "passage"):
        geometry = load_geometry(model="dongshao", dongshao_mode=mode)
        collision = geometry["collision"]
        radius = collision["mesh_swept_radius"]
        cad = geometry["dongshao"]["cad"]
        frames = cad_transforms(cad, geometry["dongshao"]["positions"])
        pivot = np.array(cad["joints"]["gimbal_yaw"]["xyz"][:2])
        for name, link in cad["links"].items():
            points = np.concatenate([vertices(link["collision_mesh"])] + [
                vertices(visual["mesh"]) for visual in link["visuals"]])
            points = (points @ frames[name][:3, :3].T + frames[name][:3, 3])[:, :2]
            if name == "base_link" or name.startswith("wheel_"):
                assert np.linalg.norm(points, axis=1).max() <= radius
            else:
                # Every yaw-bearing angle, including extrema between samples,
                # is covered by the sum-of-radii bound used in the model.
                assert np.linalg.norm(points - pivot, axis=1).max() + np.linalg.norm(pivot) <= radius
                for yaw in np.linspace(-math.pi, math.pi, 13):
                    rotation = np.array([[math.cos(yaw), -math.sin(yaw)],
                                         [math.sin(yaw), math.cos(yaw)]])
                    assert np.linalg.norm((points - pivot) @ rotation.T + pivot, axis=1).max() <= radius
        scene = module._scene_for_robot({"navigation_use_mesh_envelope": True}, geometry)
        assert "navigation_clearance_radius" not in scene
        assert "navigation_clearance_radius" not in module._scene_for_robot({}, geometry)
        explicit = module._scene_for_robot({"navigation_use_mesh_envelope": True,
                                           "navigation_clearance_radius": 0.35}, geometry)
        assert explicit["navigation_clearance_radius"] == 0.35


def test_ulwzxt2_dongshao_uses_explicit_035m_radius():
    import math
    import yaml
    from unittest.mock import patch

    module = _load_launch_module()
    scene = PACKAGE_ROOT.parents[2] / "maps/ULWZXT2/simulation/sim.yaml"
    with patch.dict(os.environ):
        os.environ["SRM27_ROBOT_MODEL"] = "dongshao"
        os.environ["SRM27_DONGSHAO_MODE"] = "normal"
        _, context, includes, _ = _make_context(module, {
            "params_file": str(FAKEYAW_PARAMS), "sim_config_file": str(scene),
            "robot_model": "dongshao", "dongshao_mode": "normal",
            "map": str(scene.parent.parent / "ULWZXT2.yaml"),
            "world": "ULWZXT2", "use_yastar_planner": "True",
            "rviz_config_file": "",
            "use_zlocalization_backend": "False", "truth_odom": "True",
            "use_lio_odometry": "False", "use_pcd_localization": "False",
            "odometry_frontend": "point_lio",
            "map_to_odom_x": "0.116657", "map_to_odom_y": "-0.066949",
            "map_to_odom_yaw": "0.0",
        })
        path = _nav2_include_arguments(includes, context)["params_file"]
        stack = _load_launch_module(PACKAGE_ROOT / "launch/nav2_stack_launch.py")
        path = stack.MincoPlannerParams(source_file=path, param_rewrites={}).perform(context)
        config = yaml.safe_load(Path(path).read_text())
    follow = config["controller_server"]["ros__parameters"]["FollowPath"]
    planner = config["planner_server"]["ros__parameters"]
    assert follow["safety"]["robot_radius"] == 0.35
    assert follow["safety"]["clearance_margin"] == 0.0146
    assert planner["GridBased"]["safety"] == follow["safety"]
    assert math.isclose(planner["yastar"]["minimum_clearance"], 0.3646)
    for name in ("local_costmap", "global_costmap"):
        costmap = config[name][name]["ros__parameters"]
        assert costmap["robot_radius"] == 0.40
        assert costmap["footprint_padding"] == 0.0
        assert costmap["inflation_layer"]["inflation_radius"] == 0.50


def test_old_mesh_envelope_option_cannot_validate_or_override_navigation_radius():
    from srm27_robot_description import load_geometry

    module = _load_launch_module()
    for model in ("legacy", "dongshao"):
        geometry = load_geometry(model=model)
        for option in (True, False, "true", "auto"):
            scene = module._scene_for_robot({"navigation_use_mesh_envelope": option,
                                             "navigation_clearance_radius": 0.35}, geometry)
            assert "navigation_use_mesh_envelope" not in scene
            assert scene["navigation_clearance_radius"] == 0.35


def test_truth_rolling_costmap_preserves_static_grid_alignment():
    import copy
    import math
    from tempfile import TemporaryDirectory
    import yaml

    module = _load_launch_module()
    with TemporaryDirectory() as directory:
        metadata = Path(directory) / "map.yaml"
        metadata.write_text(yaml.safe_dump({
            "resolution": 0.05000000074505806,
            "origin": [-5.8115562887333665, -6.55701324285113, 0.0],
        }))
        settings = {
            "truth_odom": "True", "use_scene_odom_origin": "True", "map": str(metadata),
            "map_to_odom_x": "0.116657", "map_to_odom_y": "-0.066949",
            "map_to_odom_yaw": "0.0",
        }
        source = {"local_costmap": {"local_costmap": {"ros__parameters": {
            "global_frame": "odom", "rolling_window": True,
            "plugins": ["static_layer"], "resolution": 0.05,
        }}}}
        config = copy.deepcopy(source)
        module._align_truth_costmap_grid(config, settings)
        local = config["local_costmap"]["local_costmap"]["ros__parameters"]
        assert local["resolution"] == 0.05000000074505806
        assert math.isclose(local["origin_x"], -5.928213288733367, abs_tol=1e-12)
        assert math.isclose(local["origin_y"], -6.49006424285113, abs_tol=1e-12)
        # Costmap2D moves the window by whole cells. Both directions preserve
        # the static cell centers after repeated rolling-window updates.
        for axis, translation, origin in (("x", 0.116657, -5.8115562887333665),
                                          ("y", -0.066949, -6.55701324285113)):
            for steps in (-127, -1, 0, 1, 237):
                moved = local["origin_" + axis] + steps * local["resolution"]
                index = (moved + translation - origin) / local["resolution"]
                assert math.isclose(index, steps, abs_tol=1e-10)
        for changes in ({"truth_odom": "False"}, {"use_scene_odom_origin": "False"},
                        {"slam": "True"}, {"use_lio_odometry": "True"},
                        {"use_pcd_localization": "True"}, {"use_zlocalization_backend": "True"},
                        {"map_to_odom_yaw": "0.1"}):
            config = copy.deepcopy(source)
            module._align_truth_costmap_grid(config, dict(settings, **changes))
            assert config == source
        finer = copy.deepcopy(source)
        finer["local_costmap"]["local_costmap"]["ros__parameters"]["resolution"] = 0.01
        expected = copy.deepcopy(finer)
        module._align_truth_costmap_grid(finer, settings)
        assert finer == expected
        metadata.write_text(yaml.safe_dump({
            "resolution": 0.05, "origin": [0.0, 0.0, 0.1],
        }))
        config = copy.deepcopy(source)
        module._align_truth_costmap_grid(config, dict(settings, map_to_odom_yaw="0.1"))
        assert config == source


def test_ulwzxt2_parameters_use_configured_radius_and_publish_inflation_gradient():
    import math
    import yaml

    module = _load_launch_module()
    root = PACKAGE_ROOT.parents[2]
    scene_path = root / "maps/ULWZXT2/simulation/sim.yaml"
    scene = yaml.safe_load(scene_path.read_text())
    _, context, includes, _ = _make_context(module, {
        "params_file": str(FAKEYAW_PARAMS), "sim_config_file": str(scene_path),
        "robot_model": "dongshao", "dongshao_mode": "normal",
        "map": str(root / "maps/ULWZXT2/ULWZXT2.yaml"),
        "truth_odom": "True", "use_scene_odom_origin": "True", "use_lio_odometry": "False",
        "odometry_frontend": "zlio", "use_zlocalization_backend": "False", "rviz_config_file": "",
        **{"map_to_odom_" + key: str(value) for key, value in scene["map_to_odom"].items()},
    })
    path = _nav2_include_arguments(includes, context)["params_file"]
    config = yaml.safe_load(Path(path).read_text())
    safety = config["controller_server"]["ros__parameters"]["FollowPath"]["safety"]
    assert safety["robot_radius"] == scene["navigation_clearance_radius"] == 0.35
    assert safety["clearance_margin"] == scene["navigation_clearance_margin"] == 0.0146
    for name in ("local_costmap", "global_costmap"):
        costmap = config[name][name]["ros__parameters"]
        assert math.isclose(costmap["robot_radius"], 0.40)
        assert costmap["footprint_padding"] == 0.0
        assert costmap["inflation_layer"]["inflation_radius"] == 0.50
    assert "origin_x" in config["local_costmap"]["local_costmap"]["ros__parameters"]


def test_rmul_dynamic_obstacles_use_one_acquisition_per_costmap():
    import yaml

    module = _load_launch_module()
    scene = PACKAGE_ROOT.parents[2] / "maps/rmul_2027/simulation/sim.yaml"
    description, context, includes, _ = _make_context(module, {
        "params_file": str(FAKEYAW_PARAMS), "sim_config_file": str(scene),
        "world": "rmul_2027", "cloud_avoidance": "true", "robot_model": "dongshao",
        "dongshao_mode": "normal", "rviz_config_file": "", "trajectory_source": "topic",
    })
    for action in module._resolve_simulation_scene(context):
        action.execute(context)
    from launch_ros.actions import Node
    from launch_ros.utilities import evaluate_parameters
    assert "avoidance_mode" not in context.launch_configurations
    guard = next(n for n in description.entities if isinstance(n, Node)
                 and n.node_executable == "cloud_avoidance.py")
    settings = evaluate_parameters(context, guard._Node__parameters)[0]
    assert "avoidance_mode" not in settings
    assert settings["simulation_profile"]
    assert settings["controller_config"] == str(FAKEYAW_PARAMS)
    assert settings["scene_config"] == str(scene) and settings["robot_model"] == "dongshao"
    nav = _nav2_include_arguments(includes, context)
    assert nav["cmd_vel_nav_topic"] == "cmd_vel_before_avoidance"
    config = yaml.safe_load(Path(nav["params_file"]).read_text())
    for name in ("terrain_analysis", "terrain_analysis_ext"):
        terrain = config[name]["ros__parameters"]
        assert terrain["decayTime"] == terrain["noDecayDis"] == terrain["voxelTimeUpdateThre"] == 0.
    for name, source in (("local_costmap", "terrain_map"), ("global_costmap", "terrain_map_ext")):
        costmap = config[name][name]["ros__parameters"]
        assert "static_layer" in costmap["plugins"]
        layer = costmap["intensity_voxel_layer"]
        assert layer["enabled"] and layer["observation_sources"] == source
        assert layer["hold_time"] == layer[source]["observation_persistence"] == 0.
    planner = config["planner_server"]["ros__parameters"]["MincoPlanner"]
    assert planner["velocity_field_topic"] == "dynamic_velocity_field"


def test_minco_avoidance_is_independent_of_scene_controller_posture_and_smoothing():
    import yaml
    from launch_ros.actions import Node
    from launch_ros.utilities import evaluate_parameters

    module = _load_launch_module()
    stack = _load_launch_module(PACKAGE_ROOT / "launch/nav2_stack_launch.py")
    for world, robot, posture, yastar, snap in (
            ("rmul_2027", "dongshao", "normal", "true", "true"),
            ("rmuc_2027", "dongshao", "normal", "true", "true"),
            ("rmul_2027", "dongshao", "passage", "true", "false"),
            ("rmuc_2027", "legacy", "normal", "false", "false"),
            ("rmul_slalom", "cos", "normal", "true", "true"),
            ("rmul_slalom_tunnel", "dongshao", "normal", "true", "true")):
        scene = PACKAGE_ROOT.parents[2] / "maps" / world / "simulation/sim.yaml"
        description, context, includes, _ = _make_context(module, {
            "params_file": str(FAKEYAW_PARAMS), "sim_config_file": str(scene), "world": world,
            "robot_model": robot, "dongshao_mode": posture, "rviz_config_file": "",
            "use_yastar_planner": yastar, "use_minisnap_smoother": snap,
            "decision_required": "false", "trajectory_source": "",
        })
        for action in module._resolve_simulation_scene(context):
            action.execute(context)
        guard = next(n for n in description.entities if isinstance(n, Node)
                     and n.node_executable == "cloud_avoidance.py")
        settings = evaluate_parameters(context, guard._Node__parameters)[0]
        assert settings["minco_avoidance"] and guard.condition.evaluate(context)
        assert settings["terrain_heights"] == (world == "rmuc_2027")
        nav = _nav2_include_arguments(includes, context)
        assert nav["cmd_vel_nav_topic"] == "cmd_vel_before_avoidance"
        final = stack.MincoPlannerParams(source_file=nav["params_file"], param_rewrites={}).perform(context)
        config = yaml.safe_load(Path(final).read_text())
        grid = config["planner_server"]["ros__parameters"]["GridBased"]
        follow = config["controller_server"]["ros__parameters"]["FollowPath"]
        assert grid["plugin"] == "srm27_minco_planner::MincoPlanner"
        assert grid["minco"]["adaptive_avoidance"] is True
        assert grid["velocity_field_topic"] == "dynamic_velocity_field"
        assert grid["trajectory_topic"] == "planning/minco_trajectory"
        assert grid["follow_path_topic"] == "planning/follow_path"
        assert follow["trajectory_source"] == "topic" and "minco" not in follow
        assert grid["safety"] == follow["safety"]
        if world == "rmul_slalom":
            assert grid["minco"]["w_reference"] == 5200.
            assert follow["esdf_crop_horizon"] == 4.15


def test_explicit_cloud_off_and_mapping_do_not_install_a_minco_supervisor():
    import yaml
    from launch_ros.actions import Node
    from launch_ros.utilities import evaluate_parameters

    module = _load_launch_module()
    for slam in ("True", "False"):
        description, context, includes, _ = _make_context(module, {
            "params_file": str(BASELINE_PARAMS if slam == "True" else FAKEYAW_PARAMS),
            "world": "rmul_2027", "rviz_config_file": "", "slam": slam,
            "use_lio_odometry": "False", "use_zlocalization_backend": "False",
            "cloud_avoidance": slam, "odometry_frontend": "point_lio",
        })
        for action in module._resolve_simulation_scene(context):
            action.execute(context)
        guard = next(n for n in description.entities if isinstance(n, Node)
                     and n.node_executable == "cloud_avoidance.py")
        assert not guard.condition.evaluate(context)
        assert not evaluate_parameters(context, guard._Node__parameters)[0]["minco_avoidance"]
        args = _nav2_include_arguments(includes, context)
        assert args["cmd_vel_nav_topic"] != "cmd_vel_before_avoidance"
        params = yaml.safe_load(Path(args["params_file"]).read_text())
        local = params["planner_server"]["ros__parameters"].get("MincoPlanner", {})
        assert not local.get("velocity_field_topic")
        assert not local.get("minco", {}).get("adaptive_avoidance", False)


def test_mixed_route_rejects_passage_detours_only_when_requested():
    import yaml

    module = _load_launch_module()
    scene = PACKAGE_ROOT.parents[2] / "maps/rmul_2027/simulation/sim.yaml"
    for mixed, blocked in (("false", "false"), ("true", "false"), ("false", "true")):
        description, context, includes, _ = _make_context(module, {
            "params_file": str(FAKEYAW_PARAMS), "sim_config_file": str(scene),
            "world": "rmul_2027", "robot_model": "dongshao", "dongshao_mode": "normal",
            "rviz_config_file": "", "trajectory_source": "topic", "ul_mixed_route": mixed,
            "block_passages": blocked, "use_minisnap_smoother": "True", "cloud_avoidance": "true",
        })
        for action in module._resolve_simulation_scene(context):
            action.execute(context)
        path = _nav2_include_arguments(includes, context)["params_file"]
        config = yaml.safe_load(Path(path).read_text())
        planner = config["planner_server"]["ros__parameters"]
        assert planner["GridBased"].get("reject_passage_detours", False) == (mixed == "true")
        smoother = config["smoother_server"]["ros__parameters"]["minimum_snap_smoother"]
        assert smoother.get("preserve_path_joins", False) == (mixed == "true" or blocked == "true")
        assert smoother["max_corridor_range"] == 2.5
        local = planner["MincoPlanner"]
        from launch_ros.actions import Node
        from launch_ros.utilities import evaluate_parameters
        guard = next(n for n in description.entities if isinstance(n, Node)
                     and n.node_executable == "cloud_avoidance.py")
        supervisor = evaluate_parameters(context, guard._Node__parameters)[0]["minco_avoidance"]
        enabled = mixed == "true" or blocked == "true"
        assert supervisor is True and local["minco"]["adaptive_avoidance"] is True
        follow = config["controller_server"]["ros__parameters"]["FollowPath"]
        if not enabled:
            assert not follow.get("esdf_crop_margin", 0.)
        if enabled:
            assert follow["esdf_crop_margin"] == local["esdf_crop_margin"] == 2.1
            assert follow["esdf_crop_horizon"] == follow["planning_horizon"]
            assert follow["map_timeout"] == 0.30
            assert not follow["safety"]["use_center_space_costmap"]
            assert follow["recovery"]["fail_threshold"] == 2
            # A passage-equipped vehicle drives at its full open-road
            # clearance until the independent passage executor takes over.
            normal = yaml.safe_load(FAKEYAW_PARAMS.read_text())
            normal = normal["controller_server"]["ros__parameters"]["FollowPath"]
            for key in ("robot_radius", "clearance_margin"):
                assert follow["safety"][key] == normal["safety"][key]
            assert (follow["minco"]["optimization_clearance_margin"] ==
                    normal["minco"]["optimization_clearance_margin"])
            costmap = config["global_costmap"]["global_costmap"]["ros__parameters"]
            clearance = costmap["robot_radius"]
            assert "intensity_voxel_layer" in costmap["plugins"]
            assert smoother["static_reference_clearance"] == clearance > 0.
            for name in ("GridBased", "yastar"):
                assert planner[name]["static_reference_clearance"] == clearance
                assert planner[name]["goal_snap_max_radius"] == 0.
                assert planner[name]["goal_recovery_radius"] == 0.
        if blocked == "true":
            assert not planner.get("passage_model")
        else:
            assert planner["passage_model"]
            follow = config["controller_server"]["ros__parameters"]["FollowPath"]
            assert follow["passage"]["approach_radius"] == 1.5


def test_ul_detour_recovery_only_with_dynamic_yield():
    import yaml

    module = _load_launch_module()
    scene = PACKAGE_ROOT.parents[2] / "maps/rmul_2027/simulation/sim.yaml"
    for avoidance_enabled, yielding in (("true", "false"), ("false", "true"), ("true", "true")):
        _, context, includes, _ = _make_context(module, {
            "params_file": str(FAKEYAW_PARAMS), "sim_config_file": str(scene),
            "world": "rmul_2027", "cloud_avoidance": avoidance_enabled, "robot_model": "dongshao",
            "block_passages": "true", "ul_bypass_yield": yielding,
            "dongshao_mode": "normal", "rviz_config_file": "", "trajectory_source": "topic",
        })
        path = _nav2_include_arguments(includes, context)["params_file"]
        config = yaml.safe_load(Path(path).read_text())
        follow = config["controller_server"]["ros__parameters"]["FollowPath"]
        assert not follow.get("passage", {}).get("enabled", False)
        recovery = follow["recovery"]
        if avoidance_enabled == yielding == "true":
            assert recovery["fail_threshold"] == 2
            assert recovery["cooldown_sec"] == .20 and recovery["window_sec"] == 1.20
            assert recovery["stuck_clearance"] >= .66
            assert recovery["escaped_clearance"] > recovery["stuck_clearance"]
        else:
            assert recovery["fail_threshold"] == 10


def test_rmul_recovery_wiring_requires_continuous_prior_with_or_without_cars():
    import struct
    import tempfile

    module = _load_launch_module()
    scene = PACKAGE_ROOT.parents[2] / "maps/rmul_2027/simulation/sim.yaml"

    # Exercise the real bundle-height check without requiring the locally generated PCDs.
    with tempfile.TemporaryDirectory() as directory:
        bundle = Path(directory)
        height = module.scan_context_height(module.load_geometry(model="dongshao"))
        (bundle / "clouds").mkdir()
        (bundle / "keyframes.txt").touch()
        (bundle / "sc_descriptors.bin").write_bytes(
            struct.pack("<4sIIBBiiddd", b"YXCS", 1, 0, 0, 0, 0, 0, 0., 0., height))
        _check_rmul_recovery(module, scene, bundle)
        _check_rmul_recovery(module, PACKAGE_ROOT.parents[2] / "maps/rmuc_2027/simulation/sim.yaml", bundle)


def _check_rmul_recovery(module, scene, bundle):
    import yaml

    for cars, initial_only in (("true", "false"), ("false", "false"), ("true", "true")):
        _, context, includes, _ = _make_context(module, {
            "params_file": str(FAKEYAW_PARAMS), "sim_config_file": str(scene),
            "world": scene.parents[1].name, "cloud_avoidance": "true", "robot_model": "dongshao",
            "dongshao_mode": "normal", "rviz_config_file": "", "trajectory_source": "topic",
            "use_lio_odometry": "True", "odometry_frontend": "zlio",
            "use_zlocalization_backend": "True", "zlocalization_prior_enabled": "True",
            "zlocalization_prior_initialization_only": initial_only,
            "zlocalization_prior_map": str(bundle),
        })
        for action in module._resolve_simulation_scene(context):
            action.execute(context)
        profile = yaml.safe_load(Path(context.launch_configurations[
            "zlocalization_backend_config"]).read_text())
        from unittest.mock import patch
        session = "sim_0123456789abcdef"
        env = {"SRM27_SIM_DISTURBANCE_SESSION": session if cars == "true" else "",
               "SRM27_SIM_DISTURBANCE_AUTO": "1"}
        with patch.dict(module.os.environ, env):
            path = _nav2_include_arguments(includes, context)["params_file"]
        params = yaml.safe_load(Path(path).read_text())
        bridge = params["zlio_bridge"]["ros__parameters"]
        if cars == "true" and initial_only == "false":
            assert bridge["sim_disturbance_session"] == session
            assert bridge["sim_disturbance_auto"] is True
        else:
            assert "sim_disturbance_session" not in bridge
        controller = params["controller_server"]["ros__parameters"]
        assert controller["FollowPath"]["passage"]["approach_radius"] == 1.5
        guard = controller["FollowPath"].get("localization_guard", {})
        enabled = initial_only == "false"
        assert bridge.get("sim_epoch_chassis_imu", False) is enabled
        assert params["imu_saturation_guard"]["ros__parameters"].get(
            "report_saturation_variance", False) is enabled
        assert params["zlio"]["ros__parameters"].get("use_guard_accel_variance", False) is enabled
        limit = params["zlio"]["ros__parameters"].get("impact_update_speed_mps", 0.)
        assert limit == (4.5 if enabled and scene.parents[1].name == "rmuc_2027" else 0.)
        assert guard.get("replan_on_recovery", False) is enabled
        assert controller["general_goal_checker"].get("require_localization", False) is enabled
        if enabled:
            assert profile["recovery"]["confirmation_frames"] == 3
            assert profile["recovery"]["automatic_when_lost"] is True
            assert profile["tracking"]["max_body_angular_rate_deg"] == 180.
        else:
            assert "recovery" not in profile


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
