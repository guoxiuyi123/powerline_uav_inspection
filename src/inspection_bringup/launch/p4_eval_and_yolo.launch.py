#!/usr/bin/env python3
"""
P4 统一评测与热插拔启动文件 (p4_eval_and_yolo.launch.py)。

支持双运行模式与双检测器自由组合：
- mode:=gazebo|offline
  - gazebo : 启动完整 P3 输电走廊 Gazebo Harmonic 仿真 + 无人机 + 云台伺服 + 净空门控 + 3D 建图与报告；
  - offline: 启动 media_stream_publisher 回放本地航拍视频 (.mp4/.avi)、图片目录或合成输电测试流；
- detector:=opencv|yolo
  - opencv : 内置 HSV RGB-D 多类电力缺陷检测器 (powerline_defect_detector)；
  - yolo   : 热插拔 yolo_defect_adapter（对接外部 ~/ros2_ws 中 run_powerline_yolo.sh 拉起的 yolo_ros）；
- 两种模式均自动挂载端到端性能与延迟探针 (latency_profiler)，发布 /metrics/summary 并支持一键导出基准报告。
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

    mode = context.perform_substitution(LaunchConfiguration("mode")).strip().lower()
    detector = context.perform_substitution(LaunchConfiguration("detector")).strip().lower()
    source_type = context.perform_substitution(LaunchConfiguration("source_type")).strip().lower()
    source_path = context.perform_substitution(LaunchConfiguration("source_path")).strip()
    publish_hz = float(context.perform_substitution(LaunchConfiguration("publish_hz")).strip())
    loop_media = context.perform_substitution(LaunchConfiguration("loop")).strip().lower() == "true"
    headless = context.perform_substitution(LaunchConfiguration("headless")).strip().lower() == "true"
    auto_start = context.perform_substitution(LaunchConfiguration("auto_start")).strip().lower() == "true"
    report_base_dir = context.perform_substitution(LaunchConfiguration("report_base_dir")).strip()
    yolo_mapping_file = context.perform_substitution(LaunchConfiguration("yolo_mapping_file")).strip()
    yolo_topic_arg = context.perform_substitution(LaunchConfiguration("yolo_detections_topic")).strip()
    use_rviz = LaunchConfiguration("use_rviz")

    use_sim_time = mode == "gazebo"
    if not yolo_topic_arg:
        yolo_detections_topic = "/yolo/detections_3d" if mode == "gazebo" else "/yolo/detections"
    else:
        yolo_detections_topic = yolo_topic_arg

    actions = []

    if mode == "gazebo":
        xacro_path = os.path.join(desc_share, "urdf", "powerline_uav.urdf.xacro")
        world_path = os.path.join(desc_share, "worlds", "powerline_corridor.sdf")
        rviz_config_path = os.path.join(desc_share, "rviz", "p3_mapping_view.rviz")
        bridge_cfg_path = os.path.join(bringup_share, "config", "gz_bridge.yaml")
        mission_cfg_path = os.path.join(bringup_share, "config", "corridor_mission.yaml")

        gz_args = (
            f"-s -r --headless-rendering -v 2 {world_path}"
            if headless
            else f"-r -v 2 {world_path}"
        )
        robot_description = ParameterValue(Command(["xacro ", xacro_path]), value_type=str)

        actions.extend([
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
                    mission_cfg_path,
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
                    mission_cfg_path,
                    {
                        "use_sim_time": True,
                        "auto_start": auto_start,
                    },
                ],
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
        ])
    else:
        actions.append(
            Node(
                package="inspection_perception",
                executable="media_stream_publisher",
                name="media_stream_publisher",
                output="screen",
                parameters=[{
                    "use_sim_time": False,
                    "source_type": source_type,
                    "source_path": source_path,
                    "publish_hz": publish_hz,
                    "loop": loop_media,
                }],
            )
        )

    if detector == "yolo":
        actions.append(
            Node(
                package="inspection_perception",
                executable="yolo_defect_adapter",
                name="yolo_defect_adapter",
                output="screen",
                parameters=[{
                    "use_sim_time": use_sim_time,
                    "yolo_detections_topic": yolo_detections_topic,
                    "mapping_file": yolo_mapping_file,
                    "passthrough_unmapped": True,
                }],
            )
        )
    else:
        actions.append(
            Node(
                package="inspection_perception",
                executable="powerline_defect_detector",
                name="powerline_defect_detector",
                output="screen",
                parameters=[{"use_sim_time": use_sim_time}],
            )
        )

    actions.append(
        Node(
            package="inspection_perception",
            executable="latency_profiler",
            name="latency_profiler",
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "report_base_dir": report_base_dir,
                "mode_label": mode,
                "detector_label": detector,
            }],
        )
    )

    return actions


def generate_launch_description() -> LaunchDescription:
    bringup_share = get_package_share_directory("inspection_bringup")
    default_mapping = os.path.join(bringup_share, "config", "yolo_class_mapping.yaml")

    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="gazebo"),
        DeclareLaunchArgument("detector", default_value="opencv"),
        DeclareLaunchArgument("source_type", default_value="synthetic"),
        DeclareLaunchArgument("source_path", default_value=""),
        DeclareLaunchArgument("publish_hz", default_value="15.0"),
        DeclareLaunchArgument("loop", default_value="true"),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument("auto_start", default_value="false"),
        DeclareLaunchArgument(
            "report_base_dir",
            default_value="/mnt/c/Users/Gxy/Desktop/Embodied AI/powerline_uav_inspection/reports",
        ),
        DeclareLaunchArgument("yolo_mapping_file", default_value=default_mapping),
        DeclareLaunchArgument("yolo_detections_topic", default_value=""),
        OpaqueFunction(function=_launch_setup),
    ])
