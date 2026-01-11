#!/usr/bin/env python3
"""
Launch file for ZED 2i Camera
Starts the ZED camera node with navigation-optimized settings
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Get package share directory
    pkg_share = FindPackageShare("nav_2i").find("nav_2i")

    # ZED params file
    zed_params_file = os.path.join(pkg_share, "config", "zed_params.yaml")

    # Launch arguments
    use_sim_time = LaunchConfiguration("use_sim_time")
    camera_model = LaunchConfiguration("camera_model")
    camera_name = LaunchConfiguration("camera_name")

    declare_use_sim_time = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation clock if true",
    )

    declare_camera_model = DeclareLaunchArgument(
        "camera_model",
        default_value="zed2i",
        description="ZED camera model",
    )

    declare_camera_name = DeclareLaunchArgument(
        "camera_name",
        default_value="zed",
        description="Camera namespace",
    )

    # ZED Camera Node
    zed_node = Node(
        package="zed_wrapper",
        executable="zed_wrapper",
        name="zed_node",
        namespace="zed",
        output="screen",
        parameters=[
            zed_params_file,
            {
                "use_sim_time": use_sim_time,
                "general.camera_model": camera_model,
                "general.camera_name": camera_name,
            },
        ],
    )

    # Static transform from zed_camera_link to base_footprint
    # This is a backup in case the URDF doesn't provide this transform
    static_tf_zed = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="zed_to_base_link_tf",
        arguments=["0.39", "0", "0.45", "0", "0", "0", "base_link", "zed_camera_link"],
    )

    return LaunchDescription(
        [
            declare_use_sim_time,
            declare_camera_model,
            declare_camera_name,
            zed_node,
            # static_tf_zed,  # Uncomment if needed
        ]
    )
