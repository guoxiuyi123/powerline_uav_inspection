#!/usr/bin/env python3
"""
P2 一键启动文件 (p2_servo_safety.launch.py)：
启动输电走廊 3D 场景 + 3 类缺陷 RGB-D 检测 + 2 轴云台视觉伺服 (IBVS) + 高压安全净空门控避障。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _launch_setup(context: LaunchContext):
    desc_share = get_package_share_directory("inspection_description")
    bringup_share = get_package_share_directory("inspection_bringup")
    ros_gz_sim_share = get_package_share_directory("ros_gz_sim")

    xacro_path = os.path.join(desc_share, "urdf", "powerline_uav.urdf.xacro")
    world_path = os.path.join(desc_share, "worlds", "powerline_corridor.sdf")
    rviz_config_path = os.path.join(desc_share, "rviz", "p2_servo_view.rviz")
    bridge_cfg_path = os.path.join(bringup_share, "config", "gz_bridge.yaml")

    headless = context.perform_substitution(LaunchConfiguration("headless")).strip().lower() == "true"
    enable_servo = context.perform_substitution(LaunchConfiguration("enable_servo")).strip().lower() == "true"
    enable_safety = context.perform_substitution(LaunchConfiguration("enable_safety")).strip().lower() == "true"
    use_rviz = LaunchConfiguration("use_rviz")

    gz_args = (
        f"-s -r --headless-rendering -v 2 {world_path}"
        if headless
        else f"-r -v 2 {world_path}"
    )

    robot_description = ParameterValue(
        Command(["xacro ", xacro_path]),
        value_type=str,
    )

    return [
        SetEnvironmentVariable("DISPLAY", ":0"),
        SetEnvironmentVariable("GALLIUM_DRIVER", "d3d12"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ros_gz_sim_share, "launch", "gz_sim.launch.py")
            ),
            launch_arguments={"gz_args": gz_args}.items(),
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{
                "robot_description": robot_description,
                "use_sim_time": True,
            }],
        ),
        Node(
            package="ros_gz_sim",
            executable="create",
            name="spawn_powerline_uav",
            arguments=[
                "-name", "powerline_uav",
                "-topic", "robot_description",
                "-x", "-4.5",
                "-y", "2.6",
                "-z", "7.4",
            ],
            output="screen",
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="gz_bridge",
            parameters=[{
                "config_file": bridge_cfg_path,
                "use_sim_time": True,
            }],
            output="screen",
        ),
        # 航点导航输出重映射到 /uav/cmd_vel_nav，由安全守卫过滤后再送往底层无人机
        Node(
            package="inspection_control",
            executable="uav_waypoint_server",
            name="uav_waypoint_server",
            output="screen",
            parameters=[{"use_sim_time": True}],
            remappings=[("/uav/cmd_vel", "/uav/cmd_vel_nav")],
        ),
        Node(
            package="inspection_control",
            executable="gimbal_controller",
            name="gimbal_controller",
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "servo_enabled_default": enable_servo,
            }],
        ),
        Node(
            package="inspection_perception",
            executable="powerline_defect_detector",
            name="powerline_defect_detector",
            output="screen",
            parameters=[{"use_sim_time": True}],
        ),
        Node(
            package="inspection_control",
            executable="gimbal_visual_servo",
            name="gimbal_visual_servo",
            output="screen",
            parameters=[{"use_sim_time": True}],
        ),
        Node(
            package="inspection_perception",
            executable="clearance_safety_guard",
            name="clearance_safety_guard",
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "enabled": enable_safety,
            }],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", rviz_config_path],
            parameters=[{"use_sim_time": True}],
            output="screen",
            condition=IfCondition(use_rviz),
        ),
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument("enable_servo", default_value="true"),
        DeclareLaunchArgument("enable_safety", default_value="true"),
        OpaqueFunction(function=_launch_setup),
    ])
