#!/usr/bin/env python3
"""
Launch file for RTAB-Map SLAM with ZED 2i Camera
Provides visual SLAM and 2D occupancy grid mapping
Uses ZED visual odometry - no wheel encoders required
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

    # RTAB-Map params file
    rtabmap_params_file = os.path.join(pkg_share, "config", "rtabmap_params.yaml")

    # Launch arguments
    use_sim_time = LaunchConfiguration("use_sim_time")
    localization = LaunchConfiguration("localization")

    declare_use_sim_time = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation clock if true",
    )

    declare_localization = DeclareLaunchArgument(
        "localization",
        default_value="false",
        description="Set to true for localization mode (load existing map)",
    )

    # Common parameters
    rtabmap_parameters = [
        rtabmap_params_file,
        {
            "use_sim_time": use_sim_time,
            "subscribe_depth": True,
            "subscribe_rgb": True,
            "subscribe_rgbd": False,
            "approx_sync": True,
            "queue_size": 10,
            "frame_id": "base_footprint",
            "odom_frame_id": "odom",
            "map_frame_id": "map",
            "publish_tf": True,
        },
    ]

    # Remappings for ZED 2i topics
    remappings = [
        ("rgb/image", "/zed/zed_node/rgb/image_rect_color"),
        ("depth/image", "/zed/zed_node/depth/depth_registered"),
        ("rgb/camera_info", "/zed/zed_node/rgb/camera_info"),
        ("odom", "/zed/zed_node/odom"),
        ("grid_map", "/map"),
    ]

    # RTAB-Map SLAM Node
    rtabmap_slam_node = Node(
        package="rtabmap_slam",
        executable="rtabmap",
        name="rtabmap",
        output="screen",
        parameters=rtabmap_parameters,
        remappings=remappings,
        arguments=["--delete_db_on_start"],  # Remove for persistent mapping
    )

    # RTAB-Map Visualization Node (optional, for debugging)
    rtabmap_viz_node = Node(
        package="rtabmap_viz",
        executable="rtabmap_viz",
        name="rtabmap_viz",
        output="screen",
        parameters=rtabmap_parameters,
        remappings=remappings,
        condition=None,  # Set to IfCondition to enable conditionally
    )

    # Point cloud to laser scan converter for Nav2 costmap compatibility
    pointcloud_to_laserscan_node = Node(
        package="pointcloud_to_laserscan",
        executable="pointcloud_to_laserscan_node",
        name="pointcloud_to_laserscan",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "target_frame": "base_footprint",
                "transform_tolerance": 0.01,
                "min_height": 0.1,
                "max_height": 1.5,
                "angle_min": -1.5708,  # -90 degrees
                "angle_max": 1.5708,  # 90 degrees
                "angle_increment": 0.0087,  # ~0.5 degrees
                "scan_time": 0.1,
                "range_min": 0.3,
                "range_max": 10.0,
                "use_inf": True,
                "inf_epsilon": 1.0,
            }
        ],
        remappings=[
            ("cloud_in", "/zed/zed_node/point_cloud/cloud_registered"),
            ("scan", "/scan"),
        ],
    )

    # Odom to TF publisher (bridges ZED odom to standard TF)
    odom_tf_publisher_node = Node(
        package="nav_2i",
        executable="odom_tf_publisher",
        name="odom_tf_publisher",
        output="screen",
        parameters=[
            {
                "odom_topic": "/zed/zed_node/odom",
                "odom_frame": "odom",
                "base_frame": "base_footprint",
                "publish_tf": True,
            }
        ],
    )

    return LaunchDescription(
        [
            declare_use_sim_time,
            declare_localization,
            rtabmap_slam_node,
            pointcloud_to_laserscan_node,
            odom_tf_publisher_node,
            # rtabmap_viz_node,  # Uncomment for RTAB-Map visualization
        ]
    )
