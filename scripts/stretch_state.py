#!/usr/bin/env python3
"""/joint_states and /wheel_odom as stretch_driver publishes them, read off stretch4_body without commanding.

For recording while a program that needs stretch_driver stopped, such as Hello Robot's Quest teleop,
drives the robot. Pulling status takes no lease, so it runs beside that program. On the robot:

    python3 stretch_state.py
"""

import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import JointState
from stretch4_body.robot.robot_client import RobotClient
from stretch_core.command_groups import (ArmCommandGroup, GripperCommandGroup, LiftCommandGroup,
                                         WristPitchCommandGroup, WristRollCommandGroup, WristYawCommandGroup)

RATE_HZ = 100.0
ARM_STAGES = ("arm_l4_joint", "arm_l3_joint", "arm_l2_joint", "arm_l1_joint")


def joint_state(groups, status) -> JointState:
    msg = JointState()
    for group in groups:
        pos, vel, eff = group.joint_state(status)
        names = (group.name,)
        if isinstance(group, ArmCommandGroup):
            names, pos, vel = ARM_STAGES, pos / 4, vel / 4
        for name in names:
            msg.name.append(name)
            msg.position.append(pos)
            msg.velocity.append(vel)
            msg.effort.append(eff)
    return msg


def odometry(status) -> Odometry:
    base = status["omnibase"]
    msg = Odometry()
    msg.header.frame_id, msg.child_frame_id = "wheel_odom", "base_footprint"
    msg.pose.pose.position.x, msg.pose.pose.position.y = float(base["x"]), float(base["y"])
    msg.pose.pose.orientation.z = math.sin(base["theta"] / 2)
    msg.pose.pose.orientation.w = math.cos(base["theta"] / 2)
    twist = msg.twist.twist
    twist.linear.x, twist.linear.y, twist.angular.z = float(base["x_vel"]), float(base["y_vel"]), float(base["theta_vel"])
    return msg


def main() -> None:
    robot = RobotClient(client_id="sparklab_state")
    if not robot.startup(verbose=False):
        raise SystemExit("Could not connect to the robot server. Try: stretch_body_server --launch")
    groups = [LiftCommandGroup(), ArmCommandGroup(), WristYawCommandGroup(), WristPitchCommandGroup(),
              WristRollCommandGroup(), GripperCommandGroup()]

    rclpy.init()
    node = rclpy.create_node("stretch_state")
    joints_pub = node.create_publisher(JointState, "/joint_states", 10)
    odom_pub = node.create_publisher(Odometry, "/wheel_odom", 10)

    def publish() -> None:
        if not robot.pull_status(blocking=False):
            return
        stamp = node.get_clock().now().to_msg()
        for pub, msg in ((joints_pub, joint_state(groups, robot.status)), (odom_pub, odometry(robot.status))):
            msg.header.stamp = stamp
            pub.publish(msg)

    node.create_timer(1.0 / RATE_HZ, publish)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
