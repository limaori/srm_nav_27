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
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _extract_scale_factors(raw):
    """从 QT_SCREEN_SCALE_FACTORS 或 QT_SCALE_FACTOR 中解析正浮点缩放系数。"""
    factors = []
    for token in re.split(r"[;,]", raw or ""):
        part = token.split("=", 1)[-1].strip()
        if not part:
            continue
        try:
            val = float(part)
        except ValueError:
            continue
        if val > 0.0:
            factors.append(val)
    return factors


def _rviz_additional_env():
    """锁定 RViz2 的 Qt 像素缩放为 1，避免高分屏缩放引发 Ogre 3D 视口黑帧闪烁。"""
    if os.environ.get("SRM27_RVIZ_KEEP_QT_SCALE") == "1":
        return {}

    factors = _extract_scale_factors(os.environ.get("QT_SCREEN_SCALE_FACTORS", ""))
    factors.extend(_extract_scale_factors(os.environ.get("QT_SCALE_FACTOR", "")))
    scaled_env = (
        any(abs(f - 1.0) > 1e-3 for f in factors)
        or os.environ.get("QT_ENABLE_HIGHDPI_SCALING") == "1"
        or os.environ.get("PLASMA_USE_QT_SCALING") == "1"
    )
    if not scaled_env:
        return {}

    env = {
        "QT_SCREEN_SCALE_FACTORS": "",
        "QT_ENABLE_HIGHDPI_SCALING": "0",
        "QT_AUTO_SCREEN_SCALE_FACTOR": "0",
        "PLASMA_USE_QT_SCALING": "0",
        "QT_SCALE_FACTOR": "1",
    }
    max_factor = max(factors) if factors else 1.0
    if max_factor > 1.05 and "QT_FONT_DPI" not in os.environ:
        env["QT_FONT_DPI"] = str(int(round(96.0 * min(max_factor, 1.5))))
    return env


def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory("srm27_nav_bringup")

    # Create the launch configuration variables
    namespace = LaunchConfiguration("namespace")
    rviz_config_file = LaunchConfiguration("rviz_config")
    use_sim_time = LaunchConfiguration("use_sim_time")

    # Declare the launch arguments
    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace",
        default_value="",
        description=(
            "Top-level namespace. The value will be used to replace the "
            "<robot_namespace> keyword on the RViz config file."
        ),
    )

    declare_rviz_config_file_cmd = DeclareLaunchArgument(
        "rviz_config",
        default_value=os.path.join(bringup_dir, "rviz", "nav2_default_view.rviz"),
        description="Full path to the RViz config file to use",
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="False",
        description="Use the Gazebo /clock when enabled",
    )

    # Launch rviz
    start_rviz_cmd = Node(
        package="rviz2",
        executable="rviz2",
        namespace=namespace,
        arguments=["-d", rviz_config_file],
        output="screen",
        additional_env=_rviz_additional_env(),
        parameters=[{"use_sim_time": use_sim_time}],
        remappings=[
            ("/tf", "tf"),
            ("/tf_static", "tf_static"),
        ],
    )

    exit_event_handler = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=start_rviz_cmd,
            on_exit=EmitEvent(event=Shutdown(reason="rviz exited")),
        ),
    )

    # Create the launch description and populate
    ld = LaunchDescription()

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_rviz_config_file_cmd)
    ld.add_action(declare_use_sim_time_cmd)

    # Add any conditioned actions
    ld.add_action(start_rviz_cmd)

    # Add other nodes and processes we need
    ld.add_action(exit_event_handler)

    return ld
