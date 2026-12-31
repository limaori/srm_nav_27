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

"""SRM 仿真入口：世界 + SRM 模型 + 传感器桥接 + 速度执行。

改动要点（相对旧步兵的 bringup_sim.launch.py）：

* 机器人模型由 srm27_robot_description 按几何 YAML 现场生成，只含 SRM 圆柱底盘、
  轮组、MID360 和底盘 IMU；没有装甲、灯条、射击、云台关节链。
* 底盘速度执行走 srm_velocity_system 插件 + srm_velocity_adapter 适配器，
  不再使用 MecanumDrive2 / rmoss_gz_base 的底盘与云台控制器。
* 世界、初始位姿和速度参数统一来自 config/srm_sim.yaml。

用法：
  ros2 launch srm27_gazebo_simulator srm_sim.launch.py
  ros2 launch srm27_gazebo_simulator srm_sim.launch.py world:=srm_empty
"""

import math
import xml.etree.ElementTree as ET
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node
from nav2_common.launch import ReplaceString

from srm27_robot_description import load_geometry, model_launch_actions
from srm27_robot_description.model_builder import WHEEL_MOUNTING, build_sdf, build_urdf
import numpy as np
from srm27_gazebo_simulator.scene import legacy_world_sdf, select_scene
from srm27_gazebo_simulator.obstacles import OBSTACLE_PROFILES, world_with_obstacles


def _launch_setup(context):
    pkg_share = get_package_share_directory("srm27_gazebo_simulator")
    selection = select_scene(
        pkg_share, os.path.join(pkg_share, "maps"), os.path.join(pkg_share, "maps"),
        world=LaunchConfiguration("world").perform(context),
        config_file=LaunchConfiguration("config_file").perform(context), require_map=False)
    config = selection.scene.data
    world_sdf = (LaunchConfiguration("world_sdf").perform(context)
                 or selection.scene.resource("world_sdf")
                 or legacy_world_sdf(pkg_share, selection.world))
    if not world_sdf or not os.path.isfile(world_sdf):
        raise FileNotFoundError(f"找不到世界 {selection.world} 的 SDF: {world_sdf}")
    world_sdf = str(world_sdf)
    if LaunchConfiguration("dynamic_obstacles").perform(context).lower() == "true":
        from launch.event_handlers import OnShutdown
        generated = world_with_obstacles(
            world_sdf, selection.world, LaunchConfiguration("obstacle_profile").perform(context))
        world_sdf = str(generated)
        context.register_event_handler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda context: generated.unlink(missing_ok=True))
        ]))
    gui_config = config.get("gui_config") or os.path.join(
        pkg_share,
        "resource",
        "ign",
        "gui.config",
    )

    gui = LaunchConfiguration("gui").perform(context).lower() in ("1", "true", "yes")
    run_immediately = LaunchConfiguration("run_immediately").perform(
        context
    ).lower() in ("1", "true", "yes")

    # 在无显示服务器环境下运行无头仿真时，GPU 雷达仍需要开启 Ogre 渲染。
    gz_flags = "" if gui else " -s --headless-rendering"
    if run_immediately:
        gz_flags += " -r"

    robot = config["robot"]
    robot_name = LaunchConfiguration("robot_name").perform(context) or robot["name"]
    velocity = config["velocity"]

    # 机器人模型与 URDF 由同一份几何 YAML 生成，仿真与实车不会各自漂移。
    # 云台自转角速度：小陀螺时由启动脚本给非零值，仿真器每步直接施加。
    gimbal_spin_rate = float(
        LaunchConfiguration("gimbal_spin_rate").perform(context) or 2.0
    )
    gimbal_driver = LaunchConfiguration("gimbal_driver").perform(context) or "system"
    if gimbal_driver not in ("system", "external"):
        raise RuntimeError(f"gimbal_driver 只能是 system/external，收到 {gimbal_driver!r}")
    # 速度命令坐标系：chassis = 旧行为（vx/vy 按底盘系执行）；
    # gimbal = 云台系（插件按云台关节角旋到底盘，等价实车下位机按云台执行）。
    velocity_command_frame = (
        LaunchConfiguration("velocity_command_frame").perform(context) or "chassis"
    )
    if velocity_command_frame not in ("chassis", "gimbal"):
        raise RuntimeError(
            "velocity_command_frame 只能是 chassis/gimbal，"
            f"收到 {velocity_command_frame!r}"
        )
    gimbal_frame = velocity_command_frame == "gimbal"
    odom_link = LaunchConfiguration("odom_link").perform(context) or ""
    if gimbal_frame and not odom_link:
        # 云台系导航的 odom 必须跟导航参考系一致：odom -> gimbal_yaw。
        odom_link = "gimbal_yaw"
    geometry = load_geometry(model=context.launch_configurations.get("robot_model"),
                             dongshao_mode=context.launch_configurations.get("dongshao_mode", "normal"))
    if geometry.get("dongshao", {}).get("mode") == "passage":
        gimbal_spin_rate = 0.0
        gimbal_driver = "system"
    # 打印生效的云台转速：这条日志是"云台为什么转/不转"的第一现场证据。
    from launch.actions import LogInfo
    if gimbal_driver == "external":
        gimbal_note = (
            f"云台转速交给外部命令（LIO 模式）：gimbal_spin_gate 会在 定位初始化后"
            f"按 {gimbal_spin_rate} rad/s 启动，之前保持锁定"
        )
    elif abs(gimbal_spin_rate) > 0.0:
        gimbal_note = f"云台匀速自转 {gimbal_spin_rate} rad/s（仿真器直接施加，雷达随之转动）"
    else:
        gimbal_note = "云台锁定（转速 0）：不会自转，只跟随底盘"
    launch_note = LogInfo(msg=f"[云台] {gimbal_note}")
    robot_sdf = build_sdf(
        geometry=geometry,
        velocity_topic=velocity["gz_command_topic"],
        odometry_topic=velocity["odom_topic"],
        command_timeout=float(velocity["command_timeout"]),
        gimbal_spin_rate=gimbal_spin_rate,
        gimbal_driver=gimbal_driver,
        command_in_gimbal_frame=gimbal_frame,
        odom_link=odom_link,
        speed_response_time=velocity.get("speed_response_time"),
        max_drive_acceleration=velocity.get("max_drive_acceleration"),
        passage_alignment=bool(config.get("passage_model")),
    )
    if LaunchConfiguration("gimbal_world_rate").perform(context).lower() == "true":
        if geometry.get("dongshao", {}).get("mode") != "normal":
            raise ValueError("云台对地转速测试需要常态洞哨")
        sdf = ET.fromstring(robot_sdf)
        driver = sdf.find("model/plugin[gimbal_joint]")
        ET.SubElement(driver, "gimbal_world_rate").text = "true"
        # 8 rad/s + 150°/s requires 10.618 rad/s relative joint motion.
        sdf.find("model/joint[@name='gimbal_yaw_joint']/axis/limit/velocity").text = "12"
        robot_sdf = ET.tostring(sdf, encoding="unicode")
    # 云台系导航：TF 树反过来（gimbal_yaw 当根、base_link 挂末端），关节轴取反，
    # 因为 Gazebo /joint_states 的云台角是"云台相对底盘"。机器人参考系变成云台后，
    # odom -> gimbal_yaw 才不经过关节角。
    robot_urdf = build_urdf(
        geometry=geometry,
        gimbal_is_root=gimbal_frame,
        gimbal_axis_sign=-1.0 if gimbal_frame else 1.0,
    )

    bridge_config = os.path.join(pkg_share, "config", "ros_gz_bridge.yaml")
    bridged = ReplaceString(
        source_file=bridge_config, replacements={
            "<robot_name>": robot_name,
            "<lidar_link>": geometry["lidar"]["link_name"],
            "<chassis_link>": geometry["robot"]["base_link"],
            "<chassis_imu>": geometry["imu"]["sensor_name"],
        }
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py"
            )
        ),
        launch_arguments={
            "gz_version": "6",
            "gz_args": [
                TextSubstitution(text=gz_flags),
                TextSubstitution(text=" "),
                TextSubstitution(text=world_sdf),
                TextSubstitution(text=" --gui-config "),
                TextSubstitution(text=gui_config),
            ],
        }.items(),
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-string",
            robot_sdf,
            "-name",
            robot_name,
            "-allow_renaming",
            "true",
            "-x",
            str(robot["x"]),
            "-y",
            str(robot["y"]),
            "-z",
            str(robot["z"]),
            "-Y",
            str(robot["yaw"]),
        ],
        output="screen",
    )

    # 场地世界使用 level performer，需要把新生成的模型设为当前关注的 performer。
    set_performer_service = ExecuteProcess(
        cmd=[
            "ign",
            "service",
            "-s",
            "/world/default/level/set_performer",
            "--reqtype",
            "ignition.msgs.StringMsg",
            "--reptype",
            "ignition.msgs.Boolean",
            "--timeout",
            "2000",
            "--req",
            f'data: "{robot_name}"',
        ],
        output="screen",
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace=robot_name,
        output="screen",
        remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
        parameters=[
            {"use_sim_time": True, "robot_description": robot_urdf},
        ],
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        namespace=robot_name,
        parameters=[{"config_file": bridged}],
        output="screen",
    )

    # 云台 Z 轴在 IMU 坐标中的分量。转速反馈与外参使用同一车模。
    roll, pitch, _ = geometry["lidar"]["rpy"]
    yaw_axis_imu = [-math.sin(pitch), math.cos(pitch) * math.sin(roll),
                    math.cos(pitch) * math.cos(roll)]
    # 速度适配器：校验 cmd_vel_sim 并转发到 Gazebo Transport，带单调时钟超时清零。
    wheel = geometry["wheel"]
    wheel_names = list(wheel["positions"])
    rows = []
    for name in wheel_names:
        x, y, _ = wheel["positions"][name]
        angle = wheel.get("axle_yaw", {}).get(name, WHEEL_MOUNTING[name][0])
        tx, ty = math.sin(angle), -math.cos(angle)
        rows.append([tx, ty, x * ty - y * tx])
    if np.linalg.matrix_rank(rows) < 3:
        raise ValueError("轮轴布局无法解算平移和自转")
    wheel_inverse = np.linalg.pinv(rows) * wheel["radius"]
    velocity_adapter = Node(
        package="srm27_gazebo_simulator",
        executable="srm_velocity_adapter",
        name="srm_velocity_adapter",
        namespace=robot_name,
        output="screen",
        parameters=[
            {
                "robot_name": robot_name,
                "cmd_vel_topic": velocity["cmd_vel_topic"],
                "gz_command_topic": velocity["gz_command_topic"],
                "command_timeout": float(velocity["command_timeout"]),
                "publish_rate": float(velocity["publish_rate"]),
                "gimbal_yaw_axis_imu": yaw_axis_imu,
                "wheel_names": [f"wheel_{name}_joint" for name in wheel_names],
                "wheel_inverse": wheel_inverse.flatten().tolist(),
            }
        ],
    )

    return [
        launch_note,
        gazebo,
        spawn_robot,
        set_performer_service,
        robot_state_publisher,
        bridge,
        velocity_adapter,
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            *model_launch_actions(),
            DeclareLaunchArgument(
                "config_file",
                default_value="",
                description="仿真入口配置（世界、初始位姿与速度参数）",
            ),
            DeclareLaunchArgument("gimbal_world_rate", default_value="false",
                                  description="洞哨仿真按对地角速度驱动大 yaw"),
            DeclareLaunchArgument(
                "gimbal_driver",
                default_value="system",
                description=(
                    "云台转速由谁决定：system=仿真插件按 gimbal_spin_rate 直接驱动（默认）；"
                    "external=执行 ROS 话题 /cmd_gimbal_vel 经 bridge 转发的云台速度"
                    "（LIO 模式用，由 gimbal_spin_gate 在 定位初始化后才发）"
                ),
            ),
            DeclareLaunchArgument(
                "gimbal_spin_rate",
                default_value="2.0",
                description=(
                    "云台匀速自转角速度 (rad/s, 负值反向, 0=不转)。默认 2.0 = 起来就一直转，"
                    "与有没有导航目标无关；由 SrmVelocitySystem 每个物理步直接施加。"
                    "要停就用 gimbal_spin_rate:=0。"
                ),
            ),

            DeclareLaunchArgument(
                "velocity_command_frame",
                default_value="chassis",
                description=(
                    "速度命令坐标系：chassis=旧行为（vx/vy 按底盘系执行）；"
                    "gimbal=云台系（插件按云台关节角把 vx/vy 旋到底盘，等价实车下位机"
                    "按云台执行；wz 仍是底盘角速度）。云台系导航入口由启动脚本传 gimbal。"
                ),
            ),
            DeclareLaunchArgument(
                "odom_link",
                default_value="",
                description=(
                    "真值里程计输出哪个 link：留空=底盘（旧行为）；云台系导航填 gimbal_yaw，"
                    "使 odom -> gimbal_yaw 与导航参考系一致。velocity_command_frame=gimbal "
                    "时留空会自动取 gimbal_yaw。"
                ),
            ),

            DeclareLaunchArgument(
                "robot_name",
                default_value="",
                description="覆盖配置中的机器人名（同时作为命名空间与 Gazebo 模型名）",
            ),
            DeclareLaunchArgument(
                "world",
                default_value="",
                description="覆盖 config/srm_sim.yaml 中的世界名",
            ),
            DeclareLaunchArgument(
                "dynamic_obstacles", default_value="false",
                description="启动地图对应的五辆随机快慢老哨障碍车",
            ),
            DeclareLaunchArgument(
                "obstacle_profile", default_value="classic", choices=list(OBSTACLE_PROFILES),
                description="障碍车布局与运动方式：经典随机、环线巡游、自由游走或随机启停",
            ),
            DeclareLaunchArgument(
                "world_sdf",
                default_value="",
                description="直接指定世界 SDF 绝对路径，优先级最高",
            ),
            DeclareLaunchArgument(
                "gui", default_value="true", description="是否启动 Gazebo GUI"
            ),
            DeclareLaunchArgument(
                "run_immediately",
                default_value="false",
                description="true 时 Gazebo 直接开始运行（-r），否则保持暂停等待手动播放",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
