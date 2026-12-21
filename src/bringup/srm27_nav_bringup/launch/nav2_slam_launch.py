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
from launch.conditions import IfCondition
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile, ParameterValue
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    # Getting directories and launch-files
    bringup_dir = get_package_share_directory("srm27_nav_bringup")

    # Input parameters declaration
    namespace = LaunchConfiguration("namespace")
    params_file = LaunchConfiguration("params_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    use_respawn = LaunchConfiguration("use_respawn")
    log_level = LaunchConfiguration("log_level")
    mapping_frontend = LaunchConfiguration("mapping_frontend")
    zlio_config = LaunchConfiguration("zlio_config")
    zlio_input_type = LaunchConfiguration("zlio_input_type")
    zlio_lidar_topic = LaunchConfiguration("zlio_lidar_topic")
    zlio_imu_topic = LaunchConfiguration("zlio_imu_topic")
    zlio_point_time_field = LaunchConfiguration("zlio_point_time_field")
    zlio_point_time_scale = LaunchConfiguration("zlio_point_time_scale")
    zlio_point_time_absolute = LaunchConfiguration("zlio_point_time_absolute")
    zlio_imu_acceleration_scale = LaunchConfiguration("zlio_imu_acceleration_scale")
    zlio_body_frame = LaunchConfiguration("zlio_body_frame")
    use_point_lio = PythonExpression(["'", mapping_frontend, "' == 'point_lio'"])
    use_zlio = PythonExpression(["'", mapping_frontend, "' == 'zlio'"])

    # 调试台为每次仿真建图分配独立目录；命令行启动保持原有行为。
    mapping_dir = os.environ.get("SRM27_SIM_MAPPING_DIR")
    bridge_pcd = ({"pcd_save_en": True, "pcd_save_path": os.path.join(mapping_dir, "scans.pcd")}
                  if mapping_dir else {})

    # Variables
    lifecycle_nodes = ["map_saver"]

    # Create our own temporary YAML files that include substitutions
    param_substitutions = {"use_sim_time": use_sim_time}

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites=param_substitutions,
            convert_types=True,
        ),
        allow_substs=True,
    )

    # Declare the launch arguments
    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace", default_value="", description="Top-level namespace"
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(bringup_dir, "config", "simulation", "nav2_params.yaml"),
        description="Full path to the ROS2 parameters file to use for all launched nodes",
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="True",
        description="Use simulation (Gazebo) clock if true",
    )

    declare_autostart_cmd = DeclareLaunchArgument(
        "autostart",
        default_value="True",
        description="Automatically startup the nav2 stack",
    )

    declare_mapping_frontend_cmd = DeclareLaunchArgument(
        "mapping_frontend", default_value="point_lio", choices=["point_lio", "zlio"],
        description="SLAM 里程计前端",
    )
    declare_zlio_config_cmd = DeclareLaunchArgument(
        "zlio_config", default_value=os.path.join(bringup_dir, "config", "simulation", "zlio_mid360.yaml")
    )
    declare_zlio_lidar_topic_cmd = DeclareLaunchArgument("zlio_lidar_topic", default_value="velodyne_points")
    declare_zlio_imu_topic_cmd = DeclareLaunchArgument("zlio_imu_topic", default_value="livox/imu_saturated")
    declare_zlio_point_time_field_cmd = DeclareLaunchArgument("zlio_point_time_field", default_value="time")
    declare_zlio_point_time_scale_cmd = DeclareLaunchArgument("zlio_point_time_scale", default_value="1.0")
    declare_zlio_point_time_absolute_cmd = DeclareLaunchArgument("zlio_point_time_absolute", default_value="False")
    declare_zlio_imu_acceleration_scale_cmd = DeclareLaunchArgument("zlio_imu_acceleration_scale", default_value="1.0")
    declare_zlio_body_frame_cmd = DeclareLaunchArgument("zlio_body_frame", default_value="front_mid360")

    declare_use_respawn_cmd = DeclareLaunchArgument(
        "use_respawn",
        default_value="False",
        description="Whether to respawn if a node crashes. Applied when composition is disabled.",
    )

    declare_log_level_cmd = DeclareLaunchArgument(
        "log_level", default_value="info", description="log level"
    )

    start_map_saver_server_cmd = Node(
        package="nav2_map_server",
        executable="map_saver_server",
        output="screen",
        respawn=use_respawn,
        respawn_delay=2.0,
        arguments=["--ros-args", "--log-level", log_level],
        parameters=[configured_params],
    )

    start_lifecycle_manager_cmd = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_slam",
        output="screen",
        arguments=["--ros-args", "--log-level", log_level],
        parameters=[
            {"use_sim_time": use_sim_time},
            {"autostart": autostart},
            {"node_names": lifecycle_nodes},
        ],
    )

    start_pointcloud_to_laserscan_node = Node(
        package="pointcloud_to_laserscan",
        executable="pointcloud_to_laserscan_node",
        name="pointcloud_to_laserscan",
        output="screen",
        respawn=use_respawn,
        respawn_delay=2.0,
        # 2D 建图使用完整配准点云，并在 base_link 中保留 0.10–1.00 m 高度带。
        # terrain_map_ext 已按避障净空和时间衰减处理，静止场景下会丢失大量建图回波。
        parameters=[configured_params, {
            "min_height": 0.10,
            "max_height": 1.00,
            "min_intensity": 0.0,
            "max_intensity": 255.0,
        }],
        arguments=["--ros-args", "--log-level", log_level],
        remappings=[
            ("cloud_in", "registered_scan"),
            ("scan", "obstacle_scan"),
        ],
    )

    start_sync_slam_toolbox_node = Node(
        package="slam_toolbox",
        executable="sync_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        respawn=use_respawn,
        respawn_delay=2.0,
        parameters=[configured_params, {"use_sim_time": use_sim_time}],
        arguments=["--ros-args", "--log-level", log_level],
        remappings=[
            ("/map", "map"),
            ("/map_metadata", "map_metadata"),
            ("/map_updates", "map_updates"),
        ],
    )

    start_point_lio_node = Node(
        condition=IfCondition(use_point_lio),
        package="point_lio",
        executable="pointlio_mapping",
        name="point_lio",
        output="screen",
        respawn=use_respawn,
        respawn_delay=2.0,
        parameters=[
            configured_params,
            {"use_sim_time": use_sim_time},
            {"prior_pcd.enable": False},
            # 建图模式下始终落盘；Point-LIO 从运行期 SRM27_PCD_DIR 读取输出目录。
            {"pcd_save.pcd_save_en": True},
        ],
        arguments=["--ros-args", "--log-level", log_level],
    )

    ld = LaunchDescription()

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_respawn_cmd)
    ld.add_action(declare_log_level_cmd)
    ld.add_action(declare_mapping_frontend_cmd)
    ld.add_action(declare_zlio_config_cmd)
    ld.add_action(DeclareLaunchArgument("zlio_input_type", default_value="pointcloud2"))
    ld.add_action(declare_zlio_lidar_topic_cmd)
    ld.add_action(declare_zlio_imu_topic_cmd)
    ld.add_action(declare_zlio_point_time_field_cmd)
    ld.add_action(declare_zlio_point_time_scale_cmd)
    ld.add_action(declare_zlio_point_time_absolute_cmd)
    ld.add_action(declare_zlio_imu_acceleration_scale_cmd)
    ld.add_action(declare_zlio_body_frame_cmd)

    # Running Map Saver Server
    ld.add_action(start_map_saver_server_cmd)
    ld.add_action(start_lifecycle_manager_cmd)

    ld.add_action(start_pointcloud_to_laserscan_node)
    ld.add_action(start_sync_slam_toolbox_node)
    ld.add_action(start_point_lio_node)
    # ZLIO + its saturation guard + bridge mirror localization_launch ownership.
    # Exactly one frontend is active; bridge publishes registered_scan/lidar_odometry
    # consumed by navigation_launch's sensor_scan_generation/terrain chain.
    ld.add_action(Node(
        condition=IfCondition(use_zlio),
        package="srm27_localization_adapter", executable="imu_saturation_guard.py",
        name="imu_saturation_guard", output="screen",
        parameters=[configured_params], arguments=["--ros-args", "--log-level", log_level],
    ))
    ld.add_action(Node(
        condition=IfCondition(use_zlio),
        package="frontend", executable="zlio_node", name="zlio",
        output="screen", parameters=[
            configured_params, {"use_sim_time": use_sim_time}, {"config_file": zlio_config},
            {"input_type": zlio_input_type}, {"lidar_topic": zlio_lidar_topic},
            {"imu_topic": zlio_imu_topic}, {"point_time_field": zlio_point_time_field},
            {"point_time_scale": ParameterValue(zlio_point_time_scale, value_type=float)},
            {"point_time_absolute": ParameterValue(zlio_point_time_absolute, value_type=bool)},
            {"imu_acceleration_scale": ParameterValue(zlio_imu_acceleration_scale, value_type=float)},
            {"publish_tf": False}, {"world_frame": "odom"}, {"body_frame": zlio_body_frame},
            {"reset_mode": "warm"}, {"coordinated_reset": False},
        ], remappings=[
            ("odometry", "zlio/odometry"), ("lidar_odometry", "zlio/lidar_odometry"),
            ("frontend/frame", "zlio/frame"), ("frontend/odometry", "zlio/frontend_odometry"),
            ("frontend/session", "zlio/session"),
        ], arguments=["--ros-args", "--log-level", log_level],
    ))
    ld.add_action(Node(
        condition=IfCondition(use_zlio),
        package="srm27_localization_adapter", executable="zlio_bridge.py", name="zlio_bridge",
        output="screen", parameters=[configured_params,
            {"backend_enabled": False}, {"backend_sensor_frame": zlio_body_frame}, bridge_pcd],
        arguments=["--ros-args", "--log-level", log_level],
    ))

    return ld
