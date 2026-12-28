"""linearbot adds base and rail to the arm pair, and commands them only when the action names them."""

import threading
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

from lerobot_robot_sparklab import ros
from lerobot_robot_sparklab.linearbot import LinearBot, LinearBotConfig


def test_base_and_rail():
    ros.init()
    node, stop, twists, rails = Node("fake_linearbot"), threading.Event(), [], []
    pubs = [(node.create_publisher(JointState, t, 10), [0.0] * n)
            for t, n in (("/left/joint_states", 7), ("/right/joint_states", 7), ("/rail/joint_states", 1))]
    odom = node.create_publisher(Odometry, "/base/odom", 10)
    node.create_subscription(Twist, "/base/cmd_vel", twists.append, 10)
    node.create_subscription(Float64, "/rail/command", rails.append, 10)
    close = ros.spin_in_background(node)

    def publish():
        while not stop.wait(0.02):
            stamp = node.get_clock().now().to_msg()
            for pub, q in pubs:
                msg = JointState(position=q, velocity=q)
                msg.header.stamp = stamp
                pub.publish(msg)
            msg = Odometry()
            msg.twist.twist.linear.y = 0.3
            msg.header.stamp = stamp
            odom.publish(msg)

    thread = threading.Thread(target=publish)
    thread.start()
    robot = LinearBot(LinearBotConfig(camera_ids=[], park_on_disconnect=False))
    try:
        robot.connect()
        assert set(robot.get_observation()) == set(robot.observation_features)
        assert set(robot.send_action({})) == set(robot.action_features)
        time.sleep(0.3)
        assert not twists and not rails
        robot.send_action({"base.vx": 0.1, "rail.vel": 2.0})
        time.sleep(0.3)
        assert twists[-1].linear.x == 0.1 and rails[-1].data == 2.0
        assert twists[-1].linear.y == 0.0  # no sideways command from measured drift
    finally:
        robot.disconnect()
        stop.set()
        thread.join()
        close()
