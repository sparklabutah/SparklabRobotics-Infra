"""Bring up the YAM-Ultra rig: a driver per arm, the cameras, the Quest bridge and the camera TF.

    ros2 launch sparklab_yam yam.launch.py
    ros2 launch sparklab_yam yam.launch.py sim:=true viewer:=true cameras:=false
    ros2 launch sparklab_yam yam.launch.py teleop:=true

Leave it running; recording, rollouts and the harness are clients of it.
"""

import os
import sys
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler,
    SetEnvironmentVariable, Shutdown,
)
from launch.event_handlers import OnProcessIO
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from sparklab_yam.camera_rig import on_pi, pi_host


def _static_tf(t: dict) -> Node:
    x, y, z = map(str, t["translation"])
    qx, qy, qz, qw = map(str, t["rotation"])
    return Node(package="tf2_ros", executable="static_transform_publisher", name=f"tf_{t['child']}",
                arguments=["--x", x, "--y", y, "--z", z, "--qx", qx, "--qy", qy, "--qz", qz, "--qw", qw,
                           "--frame-id", t["parent"], "--child-frame-id", t["child"]])


def _arms(context, params, drivers, clients, camera=None):
    sim = IfCondition(LaunchConfiguration("sim")).evaluate(context)
    host = LaunchConfiguration("arm_host").perform(context)
    if host == "auto" and not sim:
        host = pi_host()
    local = host == "local" or (sim and host == "auto")
    mobile = not sim and IfCondition(LaunchConfiguration("mobile")).evaluate(context)
    tunnel_base = False
    if mobile:
        base_host = LaunchConfiguration("base_host").perform(context)
        tunnel_base = not local and base_host == "auto"
        bridge = Node(package="sparklab_yam", executable="base", name="flow_base",
                      parameters=[{"host": "127.0.0.1" if base_host == "auto" else base_host}])
        clients = [*clients, bridge]
    remote_rig = []
    if IfCondition(LaunchConfiguration("cameras")).evaluate(context):
        rig = LaunchConfiguration("camera_rig").perform(context)
        if not local and on_pi(rig):
            remote_rig = [rig]
        elif camera is not None:
            clients = [camera, *clients]
    if local:
        return drivers + clients
    if os.environ.get("ROS_DISTRO") != "jazzy":
        raise RuntimeError("Pi arms require Jazzy. In a fresh shell activate sparklab-jazzy "
                           "and source install-jazzy/setup.bash")
    session = ExecuteProcess(cmd=[sys.executable, "-m", "sparklab_yam.remote_arms", host, params,
                                  "sim" if sim else ("mobile" if tunnel_base else "hardware"),
                                  *remote_rig], output="both", sigterm_timeout="35",
                             on_exit=[Shutdown(reason="Pi arm session ended")])
    # Zenoh clients fail immediately if they race the SSH tunnel.
    def ready(event):
        if b"ROUTER_READY" in event.text:
            return clients

    return [
        SetEnvironmentVariable("RMW_IMPLEMENTATION", "rmw_zenoh_cpp"),
        SetEnvironmentVariable("ZENOH_CONFIG_OVERRIDE", 'mode="client";connect/endpoints=["tcp/127.0.0.1:7447"]'),
        RegisterEventHandler(OnProcessIO(target_action=session, on_stdout=ready)),
        session,
    ]


def generate_launch_description() -> LaunchDescription:
    config = Path(get_package_share_directory("sparklab_yam")) / "config"
    params = str(config / "yam.yaml")
    arg = LaunchConfiguration
    args = [
        DeclareLaunchArgument("mobile", default_value="false",
                              description="Include the base and rail bridge on hardware"),
        DeclareLaunchArgument("base_host", default_value="auto",
                              description="auto tunnels the Pi base server, or give a direct RPC host"),
        DeclareLaunchArgument("arm_host", default_value="auto",
                              description="SSH target for Pi drivers, local, or auto (local in simulation)"),
        DeclareLaunchArgument("sim", default_value="false",
                              description="i2rt SimRobots instead of CAN hardware"),
        DeclareLaunchArgument("viewer", default_value="false",
                              description="MuJoCo window per simulated arm (sim only)"),
        DeclareLaunchArgument("cameras", default_value="true",
                              description="publish the RealSense cameras"),
        DeclareLaunchArgument("camera_rig", default_value=str(config / "cameras_pi05.yaml"),
                              description="RealSense YAML with capture host and stream settings"),
        DeclareLaunchArgument("quest_rig", default_value=arg("camera_rig"),
                              description="All camera topics available to the headset, including remote views"),
        DeclareLaunchArgument("teleop", default_value="false",
                              description="Quest teleop drives the arms directly"),
        DeclareLaunchArgument("certfile", default_value=str(Path.cwd() / "cert.pem")),
        DeclareLaunchArgument("keyfile", default_value=str(Path.cwd() / "key.pem")),
    ]
    # Parking runs after SIGINT and takes park_duration_s, twice that if the arm lags;
    # launch's default 5 s before escalating to SIGTERM would cut it short.
    drivers = [
        Node(package="sparklab_yam", executable="driver", name="yam_driver", namespace=side,
             parameters=[params, {"sim": arg("sim"), "viewer": arg("viewer")}],
             sigterm_timeout="30")
        for side in ("left", "right")
    ]
    static_tf = [_static_tf(t) for t in yaml.safe_load((config / "extrinsics.yaml").read_text())["transforms"]]
    camera = Node(package="sparklab_cameras", executable="cameras", name="cameras",
                  parameters=[{"rig": arg("camera_rig")}])
    clients = [
        *static_tf,
        Node(package="sparklab_quest", executable="bridge", name="quest_bridge",
             parameters=[{"rig": arg("quest_rig"),
                          "certfile": arg("certfile"), "keyfile": arg("keyfile")}]),
        Node(package="sparklab_yam", executable="teleop", name="yam_teleop",
             parameters=[params], sigterm_timeout="20",
             condition=IfCondition(arg("teleop"))),
    ]
    return LaunchDescription([*args, OpaqueFunction(function=_arms, args=[params, drivers, clients, camera])])
