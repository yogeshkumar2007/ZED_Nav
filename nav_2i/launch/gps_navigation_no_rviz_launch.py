#!/usr/bin/env python3
"""
GPS Navigation Launch File (No RViz)
Headless version without visualization
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Get package share directory
    pkg_share = FindPackageShare("nav_2i").find("nav_2i")

    # Launch arguments
    use_sim_time = LaunchConfiguration("use_sim_time")

    # Declare launch arguments
    declare_use_sim_time = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation clock if true",
    )

    # ==================== ROBOT DESCRIPTION ====================
    robot_description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, "launch", "robot_description_launch.py")
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
        }.items(),
    )

    # ==================== ZED 2i CAMERA ====================
    zed_camera_launch = TimerAction(
        period=1.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_share, "launch", "zed_camera_launch.py")
                ),
                launch_arguments={
                    "use_sim_time": use_sim_time,
                }.items(),
            )
        ],
    )

    # ==================== RTAB-MAP SLAM ====================
    rtabmap_launch = TimerAction(
        period=5.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_share, "launch", "rtabmap_launch.py")
                ),
                launch_arguments={
                    "use_sim_time": use_sim_time,
                }.items(),
            )
        ],
    )

    # ==================== NAV2 ====================
    nav2_launch = TimerAction(
        period=8.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_share, "launch", "nav2_launch.py")
                ),
                launch_arguments={
                    "use_sim_time": use_sim_time,
                }.items(),
            )
        ],
    )

    # ==================== GPS GOAL SENDER ====================
    gps_goal_sender_node = TimerAction(
        period=12.0,
        actions=[
            Node(
                package="nav_2i",
                executable="gps_goal_sender",
                name="gps_goal_sender",
                output="screen",
                emulate_tty=True,
            )
        ],
    )

    return LaunchDescription(
        [
            declare_use_sim_time,
            robot_description_launch,
            zed_camera_launch,
            rtabmap_launch,
            nav2_launch,
            gps_goal_sender_node,
        ]
    )
