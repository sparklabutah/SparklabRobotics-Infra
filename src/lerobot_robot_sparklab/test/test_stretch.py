"""stretch4 pairs each camera frame with the joints of its capture instant, and records the joints after it."""

import threading
import time

import cv2
import numpy as np
import pytest
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, JointState

from lerobot_robot_sparklab import ros
from lerobot_robot_sparklab.stretch import CAMERAS, Stretch4, Stretch4Config

HEAD_LAG_S = 0.15  # the head's frames are stamped this far behind the others, as over WiFi


def _stamped(msg, t: float):
    msg.header.stamp.sec, msg.header.stamp.nanosec = int(t), int((t % 1) * 1e9)
    return msg


@pytest.fixture
def driver():
    """joint_states at 100 Hz with lift = its own stamp - T0, odometry, a 30 Hz gripper and a 10 Hz head."""
    ros.init()
    node = Node("fake_stretch")
    joints = node.create_publisher(JointState, "/joint_states", 10)
    odom = node.create_publisher(Odometry, "/wheel_odom", 10)
    cams = {c: node.create_publisher(CompressedImage, CAMERAS[c][0], qos_profile_sensor_data) for c in CAMERAS}
    jpeg = {c: cv2.imencode(".jpg", np.zeros((h * (4 if c == "head" else 1), w * (4 if c == "head" else 1), 3),
                                             np.uint8))[1].tobytes()
            for c, (_, (h, w, _), _) in CAMERAS.items()}
    t0 = time.time()
    stop = threading.Event()

    def publish():
        i = 0
        while not stop.is_set():
            now = time.time()
            names = ["lift_joint", "arm_l1_joint", "arm_l2_joint", "arm_l3_joint", "arm_l4_joint",
                     "wrist_yaw_joint", "wrist_pitch_joint", "wrist_roll_joint", "gripper_joint"]
            joints.publish(_stamped(JointState(name=names, position=[now - t0] + [0.1] * 4 + [0.0] * 4), now))
            o = Odometry()
            o.twist.twist.linear.y = 0.2
            odom.publish(_stamped(o, now))
            if i % 3 == 0:
                cams["gripper"].publish(_stamped(CompressedImage(format="jpeg", data=jpeg["gripper"]), now))
            if i % 10 == 0:
                cams["head"].publish(_stamped(CompressedImage(format="jpeg", data=jpeg["head"]), now - HEAD_LAG_S))
            i += 1
            time.sleep(0.01)
    thread = threading.Thread(target=publish)
    thread.start()
    yield t0
    stop.set()
    thread.join()
    node.destroy_node()


def test_observation_is_delayed_at_the_loop_rate_and_the_action_is_the_joints_after_it(driver):
    robot = Stretch4(Stretch4Config())
    robot.connect()
    try:
        time.sleep(0.5)
        lifts = []
        for _ in range(5):
            observed_at = time.time()
            obs = robot.get_observation()
            lifts.append(obs["lift.pos"])
            time.sleep(1 / 30)
        action = robot.send_action({})
        t = robot._obs_t
    finally:
        robot.disconnect()

    assert obs["head"].shape == (480, 640, 3) and obs["gripper"].shape == (400, 640, 3)
    assert t == pytest.approx(observed_at - 0.3, abs=0.03)
    assert obs["lift.pos"] == pytest.approx(t - driver, abs=0.011)
    assert action["lift.pos"] == pytest.approx(t - driver + 0.1, abs=0.011)
    assert np.all(np.diff(lifts) > 0.02)  # advances every tick, not at the head's 10 Hz
    assert obs["arm.pos"] == pytest.approx(0.4)
    assert action["base.vy"] == pytest.approx(0.2)
    assert set(action) == set(robot.action_features)
