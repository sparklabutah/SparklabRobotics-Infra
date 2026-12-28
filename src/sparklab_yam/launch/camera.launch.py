"""Launch only the RealSense camera publisher for one rig file.

    ros2 launch sparklab_yam camera.launch.py camera_rig:=/path/to/rig.yaml
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    config = Path(get_package_share_directory("sparklab_yam")) / "config"
    return LaunchDescription([
        DeclareLaunchArgument("camera_rig", default_value=str(config / "cameras.yaml"),
                              description="RealSense rig YAML"),
        Node(package="sparklab_cameras", executable="cameras", name="workstation_cameras",
             parameters=[{"rig": LaunchConfiguration("camera_rig")}]),
    ])
