"""洞哨独立模型预览，TF 和关节话题隔离在 /dongshao_preview。"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro
import yaml

from srm27_robot_description.dongshao_preview import preview_settings


def _nodes(context):
    share = Path(get_package_share_directory("srm27_robot_description"))
    config = LaunchConfiguration("geometry_file").perform(context)
    modes = yaml.safe_load((share / "config/srm27_sentry_dong_modes.yaml").read_text())
    mode = LaunchConfiguration("mode").perform(context)
    mappings, parameters, notice = preview_settings(
        modes, mode, LaunchConfiguration("passage_yaw_lower").perform(context),
        LaunchConfiguration("passage_yaw_upper").perform(context))
    mappings["geometry_file"] = config
    description = xacro.process_file(
        str(share / "urdf/srm27_sentry_dong.urdf.xacro"),
        mappings=mappings,
    ).toxml()
    gui = LaunchConfiguration("gui").perform(context).lower() == "true"
    rviz = LaunchConfiguration("rviz").perform(context).lower() == "true"
    nodes = [
        Node(
            package="robot_state_publisher", executable="robot_state_publisher",
            namespace="dongshao_preview", name="robot_state_publisher",
            parameters=[{"robot_description": description, "use_sim_time": False}],
            remappings=[("/tf", "tf"), ("/tf_static", "tf_static")], output="screen",
        ),
        Node(
            package="srm27_robot_description", executable="dongshao_joint_state_publisher.py",
            arguments=["--gui"] if gui else [],
            namespace="dongshao_preview", name="joint_state_publisher",
            parameters=[{"robot_description": description, "use_sim_time": False,
                         "source_list": ["joint_commands"], **parameters}],
            output="screen",
        ),
    ]
    if gui:
        nodes.append(RegisterEventHandler(OnProcessExit(
            target_action=nodes[1],
            on_exit=[EmitEvent(event=Shutdown(reason="Joint preview window closed"))],
        )))
    if rviz:
        rviz_node = Node(
            package="rviz2", executable="rviz2", namespace="dongshao_preview",
            name="rviz2", arguments=["-d", str(share / "rviz/dongshao.rviz")],
            remappings=[("/tf", "tf"), ("/tf_static", "tf_static")], output="screen",
        )
        nodes.extend([rviz_node, RegisterEventHandler(OnProcessExit(
            target_action=rviz_node,
            on_exit=[EmitEvent(event=Shutdown(reason="RViz preview window closed"))],
        ))])
    nodes.insert(0, LogInfo(msg=f"Dongshao preview mode {mode}. Angles are in radians."))
    if notice:
        nodes.insert(1, LogInfo(msg=notice))
    return nodes


def generate_launch_description():
    share = Path(get_package_share_directory("srm27_robot_description"))
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="normal", choices=["normal", "passage", "cad"],
                              description="normal/passage hold both pitch joints; cad allows articulation"),
        DeclareLaunchArgument("passage_yaw_lower", default_value="",
                              description="Measured passage yaw lower bound in radians"),
        DeclareLaunchArgument("passage_yaw_upper", default_value="",
                              description="Measured passage yaw upper bound in radians"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument(
            "geometry_file", default_value=str(share / "config/srm27_sentry_dong_geometry.yaml")),
        OpaqueFunction(function=_nodes),
    ])
