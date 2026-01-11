#!/usr/bin/env python3
"""
Complete GPS Navigation Launch File with ZED 2i Camera
This launch file starts all components needed for GPS navigation:
- Robot description (URDF)
- ZED 2i Camera
- RTAB-Map SLAM (using ZED visual odometry)
- Nav2 Navigation Stack
- GPS Goal Sender (interactive terminal)
- RViz2 (optional)

Usage:
  ros2 launch nav_2i complete_navigation_launch.py
  ros2 launch nav_2i complete_navigation_launch.py use_rviz:=true
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Get package share directory
    pkg_share = FindPackageShare("nav_2i").find("nav_2i")

    # Launch arguments
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_rviz = LaunchConfiguration("use_rviz")
    rviz_config = LaunchConfiguration("rviz_config")

    # Declare launch arguments
    declare_use_sim_time = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation clock if true",
    )

    declare_use_rviz = DeclareLaunchArgument(
        "use_rviz", default_value="true", description="Launch RViz2 for visualization"
    )

    declare_rviz_config = DeclareLaunchArgument(
        "rviz_config",
        default_value=os.path.join(pkg_share, "rviz", "nav_2i.rviz"),
        description="Path to RViz config file",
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
    # Delay RTAB-Map to ensure ZED is publishing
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
    # Delay Nav2 to ensure SLAM and map are available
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
    # Delay GPS goal sender to ensure Nav2 is ready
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

    # ==================== RVIZ2 ====================
    rviz_node = TimerAction(
        period=2.0,
        actions=[
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="screen",
                arguments=["-d", rviz_config],
                parameters=[{"use_sim_time": use_sim_time}],
                condition=IfCondition(use_rviz),
            )
        ],
    )

    return LaunchDescription(
        [
            # Declare arguments
            declare_use_sim_time,
            declare_use_rviz,
            declare_rviz_config,
            # Launch components
            robot_description_launch,
            zed_camera_launch,
            rtabmap_launch,
            nav2_launch,
            gps_goal_sender_node,
            rviz_node,
        ]
    )
