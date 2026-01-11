# Nav 2i - ZED 2i Camera Navigation Package

A ROS2 navigation package using ZED 2i stereo camera for visual SLAM, odometry, and obstacle detection. This package provides GPS-based goal navigation using UTM coordinates with Nav2 navigation stack.

**⚡ Optimized for Jetson Orin Nano 8GB RAM**

## Features

- **ZED 2i Visual Odometry**: No wheel encoders required - uses ZED camera's built-in visual-inertial odometry
- **RTAB-Map SLAM**: Real-time 2D occupancy grid mapping using RGB-D data
- **Nav2 Navigation**: Full navigation stack with path planning, obstacle avoidance, and recovery behaviors
- **GPS Goal Input**: Send navigation goals using GPS coordinates (lat/lon) or UTM format
- **Waypoint Navigation**: Automatically breaks long distances into manageable waypoints
- **Jetson Optimized**: All parameters tuned for embedded performance on Jetson Orin Nano

## Jetson Orin Nano 8GB Optimizations

This package includes specific optimizations for running on Jetson Orin Nano with 8GB RAM:

### ZED Camera (zed_params.yaml)
- VGA resolution (672x376) instead of HD720/HD1080
- 15 FPS instead of 30 FPS
- PERFORMANCE depth mode instead of NEURAL (saves GPU memory)
- 2D tracking mode enabled for navigation
- Point cloud at 5 Hz instead of 10 Hz
- Area memory disabled to save RAM

### RTAB-Map (rtabmap_params.yaml)
- Max features: 200 (reduced from 500)
- ORB detector (GPU-accelerated, faster than GFTT)
- Short-term memory limited to 10 nodes
- Images and binary data not kept in memory
- Grid cell size: 0.1m (coarser = less memory)
- g2o optimizer instead of GTSAM (lighter)
- Detection rate: 0.5 Hz (every 2 seconds)

### Nav2 (nav2_params.yaml)
- Controller frequency: 5 Hz (reduced from 10)
- Costmap update: 2 Hz local, 0.5 Hz global
- Costmap resolution: 0.1m (reduced from 0.05m)
- Local costmap: 3x3m (reduced from 4x4m)
- Velocity samples: 10 (reduced from 20)
- AMCL particles: 500 max (reduced from 2000)
- LaserScan-based costmaps (lighter than PointCloud2)

### Memory Usage Tips
```bash
# Monitor memory usage
watch -n 1 free -h

# Set ZED SDK to use less memory
export ZED_SDK_GPU_MEMORY_USAGE=MINIMUM

# Limit CUDA memory
export CUDA_MEMORY_FRACTION=0.5
```

### Performance Tips
```bash
# Set Jetson to max performance mode
sudo nvpmodel -m 0
sudo jetson_clocks

# Monitor GPU usage
tegrastats
```

## Dependencies

### ROS2 Packages
```bash
sudo apt install ros-$ROS_DISTRO-navigation2
sudo apt install ros-$ROS_DISTRO-nav2-bringup
sudo apt install ros-$ROS_DISTRO-rtabmap-ros
sudo apt install ros-$ROS_DISTRO-pointcloud-to-laserscan
sudo apt install ros-$ROS_DISTRO-robot-localization
```

### ZED SDK and ROS2 Wrapper
Follow the official ZED SDK installation guide:
- [ZED SDK](https://www.stereolabs.com/developers/release)
- [ZED ROS2 Wrapper](https://github.com/stereolabs/zed-ros2-wrapper)

## Installation

```bash
cd ~/ros2_ws/src
# Clone or copy nav_2i package here

cd ~/ros2_ws
colcon build --packages-select nav_2i
source install/setup.bash
```

## Usage

### Complete Navigation (Recommended)
Launch all components including RViz visualization:
```bash
ros2 launch nav_2i complete_navigation_launch.py
```

### Without RViz (Headless)
For robots without display:
```bash
ros2 launch nav_2i gps_navigation_no_rviz_launch.py
```

### SLAM Only
For mapping without navigation:
```bash
ros2 launch nav_2i slam_only_launch.py
```

### GPS Goal Sender Only
If navigation stack is already running:
```bash
ros2 launch nav_2i gps_goal_sender_launch.py
```

## GPS Goal Commands

Once the GPS Goal Sender is running, you can input goals in the terminal:

### GPS Coordinates (Decimal Degrees)
```
> 12.9716 77.5946
```

### UTM Coordinates
```
> 644500 1435000 43N
```

### Other Commands
- `gps` - Show current GPS position from /fix topic
- `pos` - Show robot position in map frame
- `utm` - Show current position in UTM format
- `cancel` - Cancel current navigation
- `status` - Show navigation status
- `help` - Show help
- `quit` - Exit

## Topics

### Subscribed
- `/fix` (sensor_msgs/NavSatFix) - GPS position
- `/zed/zed_node/odom` (nav_msgs/Odometry) - Visual odometry
- `/zed/zed_node/rgb/image_rect_color` (sensor_msgs/Image) - RGB image
- `/zed/zed_node/depth/depth_registered` (sensor_msgs/Image) - Depth image
- `/zed/zed_node/point_cloud/cloud_registered` (sensor_msgs/PointCloud2) - Point cloud

### Published
- `/cmd_vel` (geometry_msgs/Twist) - Velocity commands
- `/map` (nav_msgs/OccupancyGrid) - 2D occupancy grid
- `/odom` (nav_msgs/Odometry) - Odometry (republished with standard frames)

## Configuration Files

- `config/nav2_params.yaml` - Nav2 navigation parameters
- `config/rtabmap_params.yaml` - RTAB-Map SLAM parameters
- `config/zed_params.yaml` - ZED 2i camera parameters
- `config/ekf_params.yaml` - EKF sensor fusion parameters (optional)

## TF Tree

```
map
└── odom
    └── base_footprint
        └── base_link
            ├── zed_camera_link
            │   └── zed_camera_center
            │       ├── zed_left_camera_frame
            │       │   └── zed_left_camera_optical_frame
            │       ├── zed_right_camera_frame
            │       │   └── zed_right_camera_optical_frame
            │       └── zed_imu_link
            ├── laser_frame
            └── ... (wheels, arm, etc.)
```

## Troubleshooting

### No odometry data
- Check if ZED camera is properly connected
- Verify `/zed/zed_node/odom` topic is publishing
- Ensure proper lighting for visual odometry

### RTAB-Map not building map
- Check if depth and RGB images are being received
- Verify camera calibration
- Ensure sufficient visual features in the environment

### Navigation fails
- Check if map and odom TF transforms are available
- Verify costmaps are being updated
- Check Nav2 lifecycle manager status

## License

Apache-2.0
