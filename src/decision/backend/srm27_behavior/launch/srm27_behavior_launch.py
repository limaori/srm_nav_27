# Copyright 2025 Lihan Chen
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


import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    # Get the package directory
    bringup_dir = get_package_share_directory("srm27_behavior")

    # Create the launch configuration variables
    namespace = LaunchConfiguration("namespace")
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")
    target_tree = LaunchConfiguration("target_tree")
    enforce_mux_guard = LaunchConfiguration("enforce_mux_guard")
    log_level = LaunchConfiguration("log_level")

    # Create our own temporary YAML files that include substitutions
    param_substitutions = {
        "use_sim_time": use_sim_time,
        "target_tree": target_tree,
        "enforce_mux_guard": enforce_mux_guard,
    }

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites=param_substitutions,
            convert_types=True,
        ),
        allow_substs=True,
    )

    stdout_linebuf_envvar = SetEnvironmentVariable(
        "RCUTILS_LOGGING_BUFFERED_STREAM", "1"
    )

    colorized_output_envvar = SetEnvironmentVariable("RCUTILS_COLORIZED_OUTPUT", "1")

    # Declare the launch arguments
    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace",
        default_value="",
        description="Top-level namespace",
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation (Gazebo) clock if true",
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(bringup_dir, "params", "sentry_behavior.yaml"),
        description="Full path to the ROS2 parameters file to use for all launched nodes",
    )

    declare_target_tree_cmd = DeclareLaunchArgument(
        "target_tree",
        default_value="rmul_2027",
        description="Behavior tree ID to execute (e.g. rmul_2027, rmuc_2027, rmul_2025)",
    )

    declare_enforce_mux_guard_cmd = DeclareLaunchArgument(
        "enforce_mux_guard",
        default_value="true",
        description="Force srm_cmd_mux decision_required=true; false only for bench tests",
    )

    declare_log_level_cmd = DeclareLaunchArgument(
        "log_level", default_value="info", description="log level"
    )

    def configure_ul(context):
        route = LaunchConfiguration("ul_route").perform(context)
        fixture = LaunchConfiguration("ul_sim_referee").perform(context).lower() == "true"
        if route not in ("bypass", "passage"):
            raise ValueError("ul_route must be bypass or passage")
        actions = []
        params = [configured_params]
        if target_tree.perform(context) == "rmul_2027":
            overrides = {"ul.route": route}
            if LaunchConfiguration("ul_require_localization").perform(context).lower() == "true":
                overrides["ul.require_localization"] = True
            if use_sim_time.perform(context).lower() == "true":
                overrides["waypoints_file"] = os.path.join(bringup_dir, "params", "rmul_2027_sim.yaml")
            elif fixture:
                raise ValueError("Simulated referee requires use_sim_time")
            params.append(overrides)
        elif fixture:
            raise ValueError("UL fixture requires rmul_2027")
        if fixture:
            if LaunchConfiguration("ul_external_referee").perform(context).lower() != "true":
                actions.append(Node(package="srm27_behavior", executable="ul_referee_sim.py",
                                    output="screen", parameters=[{"use_sim_time": True}]))
            actions.append(SetRemap("/srm/sefdefined", "decision_sim/identity"))
            for name in ("game_status", "rfid_status", "event_data", "projectile_allowance",
                         "robot_status", "ally_robot_hp", "switch_position", "buff", "ground_robot_position"):
                actions.append(SetRemap("referee/" + name, "decision_sim/" + name))
        actions.append(Node(
                package="srm27_behavior",
                executable="srm27_behavior_server",
                name="srm27_behavior_server",
                output="screen",
                parameters=params,
                arguments=["--ros-args", "--log-level", log_level],
            ))
        return actions

    bringup_cmd_group = GroupAction(
        [
            PushRosNamespace(namespace=namespace),
            SetRemap("/tf", "tf"),
            SetRemap("/tf_static", "tf_static"),
            OpaqueFunction(function=configure_ul),
            Node(
                package="srm27_behavior",
                executable="srm27_behavior_client",
                name="srm27_behavior_client",
                output="screen",
                parameters=[configured_params],
                arguments=["--ros-args", "--log-level", log_level],
            ),
        ]
    )

    # Create the launch description and populate
    ld = LaunchDescription()

    # Set environment variables
    ld.add_action(stdout_linebuf_envvar)
    ld.add_action(colorized_output_envvar)

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(DeclareLaunchArgument("ul_route", default_value="bypass"))
    ld.add_action(DeclareLaunchArgument("ul_sim_referee", default_value="false"))
    ld.add_action(DeclareLaunchArgument("ul_external_referee", default_value="false"))
    ld.add_action(DeclareLaunchArgument("ul_require_localization", default_value="false"))
    ld.add_action(declare_target_tree_cmd)
    ld.add_action(declare_enforce_mux_guard_cmd)
    ld.add_action(declare_log_level_cmd)

    # Add the actions to launch the nodes
    ld.add_action(bringup_cmd_group)

    return ld
