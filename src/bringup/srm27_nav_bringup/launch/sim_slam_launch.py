# 仿真 SLAM 建图入口（Gazebo 由 scripts/bringup/start_sim_slam.sh 单独拉起）。

"""仿真 SLAM 建图的 launch 入口（Gazebo 由 scripts/bringup/start_sim_slam.sh 单独拉起）。

本文件本身很薄：把 ``nav_srm_simulation_launch.py`` 固定成 ``slam:=True``，
并把 RViz 配置和世界名透传下去。真正的建图节点都在下面这条链路里：

  * ``nav2_slam_launch.py`` 起 **Point-LIO**（里程计 + 3D 建图）、slam_toolbox
    （2D 栅格）、map_saver_server、pointcloud_to_laserscan；
  * ``navigation_launch.py`` 起 loam_interface / sensor_scan_generation
    （在 has_odometry_source 为真时把 publish_tf 置 True，发布 odom -> base_link）。

Point-LIO 退出时把累积点云落盘为 ``scans.pcd``，默认写入运行数据目录
``~/srm_nav_27_data/generated_pcd/point_lio``；入口脚本通过运行期 ``SRM27_PCD_DIR`` 指定该目录。
用 ``./scripts/bringup/start_sim_slam.sh --collect`` 把它收走。

完整链路：

    Gazebo gpu_lidar ──bridge──> livox/lidar ──ign_sim_pointcloud_tool──> velodyne_points
                                                  livox/imu ─────────────────┤
                                                                             ▼
                                                                        Point-LIO
                                        ┌──────────────────────────────────┤
                                        ▼                                  ▼
                          cloud_registered / aft_mapped_to_init        PCD/scans.pcd
                                        │
                                 loam_interface ──> registered_scan
                                        │
                            sensor_scan_generation ──> odom->base_link / sensor_scan
                                        │
                    terrain_analysis* ──> terrain_map_ext ──> pointcloud_to_laserscan
                                        │                              │
                                        ▼                              ▼
                                   代价地图                        slam_toolbox ──> map (2D)

用法：
    ros2 launch srm27_nav_bringup sim_slam_launch.py
    ros2 launch srm27_nav_bringup sim_slam_launch.py save_pcd:=false
    ros2 launch srm27_nav_bringup sim_slam_launch.py rviz:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from srm27_robot_description import model_launch_actions
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bringup_dir = get_package_share_directory("srm27_nav_bringup")
    launch_dir = os.path.join(bringup_dir, "launch")

    namespace = LaunchConfiguration("namespace")
    world = LaunchConfiguration("world")
    params_file = LaunchConfiguration("params_file")
    rviz = LaunchConfiguration("rviz")
    rviz_config_file = LaunchConfiguration("rviz_config_file")
    chassis_control = LaunchConfiguration("start_chassis_control")

    # 1) Nav2 + 建图栈（slam:=True），Gazebo 不在这里起
    slam_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, "nav_srm_simulation_launch.py")
        ),
        launch_arguments={
            "namespace": namespace,
            "robot_model": LaunchConfiguration("robot_model"),
            "dongshao_mode": LaunchConfiguration("dongshao_mode"),
            "world": world,
            "params_file": params_file,
            "slam": "True",
            "use_pcd_localization": "False",
            "use_lio_odometry": "False",
            # 建图/SLAM 链路固定 Point-LIO：nav2_slam_launch.py 自己起 point_lio，
            # 不经过 localization_launch，所以 ZLIO 在这里起不来（方案 §10 的边界）。
            # 必须显式给，否则仿真入口的默认值 zlio 会撞上 nav2_stack_launch 的
            # "zlio + slam 不兼容"校验，把建图入口直接打死。
            "odometry_frontend": "point_lio",
            "start_simulation": "False",
            "start_chassis_control": chassis_control,
            # 建图时不做自转测试，避免把旋转揉进地图
            "start_rotation_sender": "False",
            "use_sim_time": "True",
            "use_rviz": rviz,
            "rviz_config_file": rviz_config_file,
        }.items(),
    )

    return LaunchDescription(
        [
            *model_launch_actions(),
            DeclareLaunchArgument(
                "namespace", default_value="red_standard_robot1", description="机器人命名空间"
            ),
            DeclareLaunchArgument(
                "world", default_value="", description="Gazebo 世界名（仅用于透传）"
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=os.path.join(
                    bringup_dir, "config", "simulation", "nav2_params_srm.yaml"
                ),
                description="仿真参数文件（含 point_lio / slam_toolbox 段）",
            ),
            DeclareLaunchArgument("rviz", default_value="true", description="是否启动 RViz"),
            DeclareLaunchArgument(
                "rviz_config_file",
                default_value=os.path.join(bringup_dir, "rviz", "nav2_default_view.rviz"),
                description="RViz 配置路径",
            ),
            DeclareLaunchArgument(
                "start_chassis_control",
                default_value="True",
                description="是否一并启动速度合成（cmd_mux 等）",
            ),
            slam_stack,
        ]
    )
