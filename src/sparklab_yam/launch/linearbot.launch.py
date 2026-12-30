"""Workstation YAM launch with the vendor base and rail bridge on hardware."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("mobile", default_value="true",
                              description="Include the base and rail bridge on hardware"),
        IncludeLaunchDescription(str(Path(__file__).with_name("yam.launch.py"))),
    ])
