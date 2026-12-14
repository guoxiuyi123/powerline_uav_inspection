#!/usr/bin/env python3
"""
P6 一键启动文件 (p6_microgrid_aidc.launch.py)：
「新能源 + 储能 + AI 数据中心（源-网-荷-储）」谐波/振荡致热双光自主立体巡检与四宫格 MP4 自动录制系统。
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
    world_path = os.path.join(desc_share, "worlds", "microgrid_aidc_park.sdf")
    rviz_config_path = os.path.join(desc_share, "rviz", "p6_microgrid_view.rviz")
    bridge_cfg_path = os.path.join(bringup_share, "config", "gz_bridge.yaml")
    p6_cfg_path = os.path.join(bringup_share, "config", "microgrid_aidc_mission.yaml")

    headless = context.perform_substitution(LaunchConfiguration("headless")).strip().lower() == "true"
    auto_start = context.perform_substitution(LaunchConfiguration("auto_start")).strip().lower() == "true"
    record_demo = LaunchConfiguration("record_demo")
    report_base_dir = context.perform_substitution(LaunchConfiguration("report_base_dir")).strip()
    demo_video_path = context.perform_substitution(LaunchConfiguration("demo_video_path")).strip()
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
        # 从停机坪 (-4.2, 0.0, 0.35) 起飞，面向 +X 源网荷储园区走廊
        Node(
            package="ros_gz_sim",
            executable="create",
            name="spawn_powerline_uav",
            arguments=[
                "-name", "powerline_uav",
                "-topic", "robot_description",
                "-x", "-4.2",
                "-y", "0.0",
                "-z", "0.35",
                "-Y", "0.0",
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
                "servo_enabled_default": True,
            }],
        ),
        Node(
            package="inspection_perception",
            executable="microgrid_electrothermal_sim",
            name="microgrid_electrothermal_sim",
            output="screen",
            parameters=[
                p6_cfg_path,
                {"use_sim_time": True},
            ],
        ),
        Node(
            package="inspection_perception",
            executable="thermal_camera_sim",
            name="thermal_camera_sim",
            output="screen",
            parameters=[
                p6_cfg_path,
                {"use_sim_time": True},
            ],
        ),
        Node(
            package="inspection_perception",
            executable="rgbt_fusion_detector",
            name="rgbt_fusion_detector",
            output="screen",
            parameters=[
                p6_cfg_path,
                {"use_sim_time": True},
            ],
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
            parameters=[{"use_sim_time": True}],
        ),
        Node(
            package="inspection_mapping",
            executable="defect_mapper",
            name="defect_mapper",
            output="screen",
            parameters=[
                p6_cfg_path,
                {
                    "use_sim_time": True,
                    "report_base_dir": report_base_dir,
                },
            ],
        ),
        Node(
            package="inspection_control",
            executable="corridor_mission_runner",
            name="corridor_mission_runner",
            output="screen",
            parameters=[
                p6_cfg_path,
                {
                    "use_sim_time": True,
                    "auto_start": auto_start,
                },
            ],
        ),
        Node(
            package="inspection_perception",
            executable="latency_profiler",
            name="latency_profiler",
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "report_base_dir": report_base_dir,
                "mode_label": "microgrid_aidc",
                "detector_label": "rgbt_fusion",
            }],
        ),
        Node(
            package="inspection_perception",
            executable="demo_video_recorder",
            name="demo_video_recorder",
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "output_video_path": demo_video_path,
                "fps": 10.0,
                "auto_record_on_mission": True,
                "scene_profile": "microgrid_aidc",
            }],
            condition=IfCondition(record_demo),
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
        DeclareLaunchArgument("auto_start", default_value="false"),
        DeclareLaunchArgument("record_demo", default_value="true"),
        DeclareLaunchArgument(
            "report_base_dir",
            default_value="/mnt/c/Users/Gxy/Desktop/Embodied AI/powerline_uav_inspection/reports",
        ),
        DeclareLaunchArgument(
            "demo_video_path",
            default_value="/mnt/c/Users/Gxy/Desktop/Embodied AI/powerline_uav_inspection/demos/microgrid_aidc_demo.mp4",
        ),
        OpaqueFunction(function=_launch_setup),
    ])
