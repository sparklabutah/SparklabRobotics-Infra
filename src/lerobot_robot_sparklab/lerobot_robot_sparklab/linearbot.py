"""The LinearBot as a LeRobot ``Robot``, ``--robot.type=linearbot``: the YAM pair plus base and rail.

A ROS 2 client of the robot's nodes, so start those first::

    ros2 launch sparklab_yam linearbot.launch.py
"""

from __future__ import annotations

from dataclasses import dataclass
from functools import cached_property

from geometry_msgs.msg import Twist
from lerobot.robots.config import RobotConfig
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

from .follower import STALE_S, YamUltraFollower, YamUltraFollowerConfig

BASE = ("base.vx", "base.vy", "base.wz")


@RobotConfig.register_subclass("linearbot")
@dataclass
class LinearBotConfig(YamUltraFollowerConfig):
    """``--robot.type=linearbot``; command_arms=false also leaves the base and rail alone."""

    camera_rig: str = "cameras_pi05.yaml"


class LinearBot(YamUltraFollower):
    """Actions add base velocity and rail motor velocity; those an action omits are left to the gamepad."""

    config_class = LinearBotConfig
    name = "linearbot"

    @cached_property
    def action_features(self) -> dict[str, type]:
        arms = super().action_features
        return {**arms, **dict.fromkeys((*BASE, "rail.vel"), float)}

    @cached_property
    def observation_features(self) -> dict[str, type | tuple]:
        return {**self.action_features, "rail.pos": float, **self.cameras}

    def _subscribe(self, node) -> None:
        node.create_subscription(Odometry, "/base/odom",
                                 lambda m: self._state.__setitem__("base", m), 10)
        node.create_subscription(JointState, "/rail/joint_states",
                                 lambda m: self._state.__setitem__("rail", m), 10)
        if self.config.command_arms:
            self._twist_pub = node.create_publisher(Twist, "/base/cmd_vel", 1)
            self._rail_pub = node.create_publisher(Float64, "/rail/command", 1)

    def _stale(self) -> list[str]:
        return super()._stale() + [topic for key, topic in
                                   (("base", "/base/odom"), ("rail", "/rail/joint_states"))
                                   if key not in self._state or self._age(self._state[key]) > STALE_S]

    def _mobile_state(self) -> dict[str, float]:
        v = self._state["base"].twist.twist
        return {**dict(zip(BASE, (v.linear.x, v.linear.y, v.angular.z))),
                "rail.vel": self._state["rail"].velocity[0]}

    def get_observation(self) -> dict:
        return {**super().get_observation(), **self._mobile_state(),
                "rail.pos": self._state["rail"].position[0]}

    def send_action(self, action: dict) -> dict:
        sent = super().send_action(action)
        mobile = {k: float(action.get(k, v)) for k, v in self._mobile_state().items()}
        if self.config.command_arms:
            if any(k in action for k in BASE):
                mobile.update({k: float(action.get(k, 0.0)) for k in BASE})
                twist = Twist()
                twist.linear.x, twist.linear.y, twist.angular.z = (mobile[k] for k in BASE)
                self._twist_pub.publish(twist)
            if "rail.vel" in action:
                self._rail_pub.publish(Float64(data=mobile["rail.vel"]))
        return {**sent, **mobile}
