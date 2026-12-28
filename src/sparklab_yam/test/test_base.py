"""The base bridge against a fake flow_base_controller.py, over real topics."""

import time

import numpy as np
import portal
import pytest
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

from sparklab_yam.base import CMD_TIMEOUT_S, PORT, FlowBase


@pytest.fixture
def rig():
    sent = []
    server = portal.Server(PORT)
    server.bind("set_target_velocity", lambda d: sent.append(np.array(d["target_velocity"])))
    server.bind("get_odometry", lambda d: {"translation": np.array([1.0, 2.0]), "rotation": 0.5})
    server.bind("get_linear_rail_state", lambda d: {"position": 3.0, "velocity": 0.0})
    server.start(block=False)
    rclpy.init()
    base, probe, odom = FlowBase(), Node("probe"), []
    probe.create_subscription(Odometry, "base/odom", odom.append, 10)
    pub = probe.create_publisher(Twist, "base/cmd_vel", 1)

    def spin(seconds, twist=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if twist is not None:
                pub.publish(twist)
            rclpy.spin_once(probe, timeout_sec=0.01)
            rclpy.spin_once(base, timeout_sec=0.01)

    yield spin, sent, odom
    base.close()
    base.destroy_node()
    probe.destroy_node()
    rclpy.shutdown()
    server.close()


def test_scales_clips_and_stops_forwarding_stale_commands(rig):
    spin, sent, odom = rig
    spin(0.5)
    assert not sent, "nothing may be sent before a command: that would lock out the gamepad"
    twist = Twist()
    twist.linear.x, twist.linear.y, twist.angular.z = 0.4, 0.4, 30.0
    spin(1.0, twist)
    np.testing.assert_allclose(sent[-1], [0.5, -0.5, -1.0, 0.0])
    assert (odom[-1].pose.pose.position.x, odom[-1].pose.pose.position.y) == (1.0, -2.0)
    spin(CMD_TIMEOUT_S + 0.2)
    n = len(sent)
    spin(0.3)
    assert len(sent) == n
