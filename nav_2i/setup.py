from setuptools import setup, find_packages
import os
from glob import glob

package_name = "nav_2i"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        # Launch files
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        # Config files
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        # URDF files
        (os.path.join("share", package_name, "urdf"), glob("urdf/*.xacro")),
        (os.path.join("share", package_name, "urdf"), glob("urdf/*.urdf")),
        # RViz files
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
        # Maps directory
        (os.path.join("share", package_name, "maps"), glob("maps/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="yogesh",
    maintainer_email="yogesh@todo.todo",
    description="GPS Navigation package with ZED 2i Camera, RTAB-Map SLAM, and Nav2",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "gps_goal_sender = nav_2i.gps_goal_sender:main",
            "gps_to_local = nav_2i.gps_to_local:main",
            "goal_pose_publisher = nav_2i.goal_pose_publisher:main",
            "odom_tf_publisher = nav_2i.odom_tf_publisher:main",
        ],
    },
)
