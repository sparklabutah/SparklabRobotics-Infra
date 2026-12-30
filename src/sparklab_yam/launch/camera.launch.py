"""Start only the selected camera rig. Pi profiles include a workstation router."""

import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from sparklab_yam.camera_rig import on_pi, pi_host, rig_path


def _camera(context):
    rig = LaunchConfiguration("camera_rig").perform(context)
    if not on_pi(rig):
        return [Node(package="sparklab_cameras", executable="cameras", name="workstation_cameras",
                     parameters=[{"rig": rig}])]
    host = LaunchConfiguration("camera_host").perform(context)
    return [ExecuteProcess(
        cmd=[sys.executable, "-m", "sparklab_yam.remote_arms", host, "-", "cameras", rig],
        additional_env={"RMW_IMPLEMENTATION": "rmw_zenoh_cpp",
                        "ZENOH_CONFIG_OVERRIDE": 'mode="client";connect/endpoints=["tcp/127.0.0.1:7447"]'},
        output="both", sigterm_timeout="20", on_exit=[Shutdown(reason="Camera session ended")])]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("camera_rig", default_value=str(rig_path("cameras_pi05.yaml"))),
        DeclareLaunchArgument("camera_host", default_value=pi_host(), description="SSH target for Pi profiles"),
        OpaqueFunction(function=_camera),
    ])
