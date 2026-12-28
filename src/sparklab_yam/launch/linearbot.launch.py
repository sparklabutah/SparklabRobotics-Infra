"""LinearBot, on the robot's computer: yam.launch.py plus the base and rail bridge.

    ros2 launch sparklab_yam linearbot.launch.py

Takes yam.launch.py's arguments. i2rt's flow_base_controller.py must already be running.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    config = Path(get_package_share_directory("sparklab_yam")) / "config"
    return LaunchDescription([
        DeclareLaunchArgument("base_host", default_value="localhost",
                              description="where flow_base_controller.py runs"),
        IncludeLaunchDescription(str(Path(__file__).parent / "yam.launch.py"),
                                 launch_arguments={"arm_host": "local",
                                                   "quest_rig": str(config / "cameras_pi05.yaml"),
                                                   "camera_rig": str(config / "cameras_pi05_wrist.yaml")}.items()),
        Node(package="sparklab_yam", executable="base", name="flow_base",
             parameters=[{"host": LaunchConfiguration("base_host")}]),
    ])
