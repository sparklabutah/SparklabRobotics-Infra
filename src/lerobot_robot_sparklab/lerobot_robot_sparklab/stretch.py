"""Hello Robot's Stretch 4 in LeRobot, over its own ROS 2 drivers through Zenoh.

``--robot.type=stretch4``: joints, base velocity and cameras, read off the drivers; it never commands.
``--teleop.type=stretch_gamepad``: the gamepad on the robot, which drives it through stretch_driver.
``--teleop.type=stretch_quest``: scripts/stretch_quest_teleop.py on the robot, which drives it directly.

Run from the Jazzy env; ``scripts/stretch_record.sh`` sets up the Zenoh client. The robot's side is in the README.
"""

from __future__ import annotations

import logging
import time
from collections import deque
from dataclasses import dataclass, field
from functools import cached_property

import cv2
import numpy as np
from lerobot.robots.config import RobotConfig
from lerobot.robots.robot import Robot
from lerobot.teleoperators.teleoperator import Teleoperator, TeleoperatorConfig
from lerobot.utils.errors import DeviceNotConnectedError
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, JointState

from . import ros

logger = logging.getLogger(__name__)

# Judged by arrival time: the robot's clock is not synced to this one.
STALE_S = 0.5
HISTORY_S = 3.0

# stretch_driver's joint_states names; it reports the arm as four stages, a quarter of the extension each.
JOINTS = {"lift": ("lift_joint",),
          "arm": ("arm_l1_joint", "arm_l2_joint", "arm_l3_joint", "arm_l4_joint"),
          "wrist_yaw": ("wrist_yaw_joint",), "wrist_pitch": ("wrist_pitch_joint",),
          "wrist_roll": ("wrist_roll_joint",), "gripper": ("gripper_joint",)}
BASE = ("base.vx", "base.vy", "base.wz")
# id -> (topic, (H, W, 3) as recorded, imdecode flag)
CAMERAS = {
    "gripper": ("/cameras_gripper/right/image_raw/compressed", (400, 640, 3), cv2.IMREAD_COLOR),
    # The head streams its full 4032x3040 sensor at 10 Hz; a quarter-size decode is several times faster.
    "head": ("/cameras_head/center/image_raw/compressed", (480, 640, 3), cv2.IMREAD_REDUCED_COLOR_4),
}
START_HINT = ("On the robot: stretch_driver (mode:=teleop for the gamepad, navigation for the Quest), the cameras' "
              "launches, and remote_gamepad or stretch_quest_teleop.py. See lerobot_robot_sparklab's README.")


def _stamp(msg) -> float:
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


@RobotConfig.register_subclass("stretch4")
@dataclass
class Stretch4Config(RobotConfig):
    """``--robot.type=stretch4`` in any LeRobot CLI."""

    camera_ids: list[str] = field(default_factory=lambda: list(CAMERAS))
    # Observations are of this long before the newest joint state, so every camera's frame has arrived:
    # head frames reached the desktop ~0.2 s after capture over WiFi (2026-11-30).
    observation_delay_s: float = 0.3
    # The action is the state this long after the observation: stretch4_lerobot's default, 3 frames at 30 fps.
    action_lookahead_s: float = 0.1
    connect_timeout_s: float = 10.0


class Stretch4(Robot):
    """Stretch 4's joints, base velocity and cameras. Commands nothing: the gamepad drives it."""

    config_class = Stretch4Config
    name = "stretch4"

    def __init__(self, config: Stretch4Config):
        super().__init__(config)
        self.config = config
        # LeRobot sizes its image writers by len(robot.cameras).
        self.cameras = {c: CAMERAS[c][1] for c in config.camera_ids}
        self._topics = {"/joint_states": JointState, "/wheel_odom": Odometry,
                        **{CAMERAS[c][0]: CompressedImage for c in self.cameras}}
        self._node: Node | None = None
        self._history: dict[str, deque] = {}
        self._received: dict[str, float] = {}
        self._obs_t: float | None = None

    @cached_property
    def action_features(self) -> dict[str, type]:
        return {**{f"{j}.pos": float for j in JOINTS}, **dict.fromkeys(BASE, float)}

    @cached_property
    def observation_features(self) -> dict[str, type | tuple]:
        return {**self.action_features, **self.cameras}

    def _stale(self) -> list[str]:
        now = time.monotonic()
        return [t for t in self._topics if now - self._received.get(t, -np.inf) > STALE_S]

    @property
    def is_connected(self) -> bool:
        return self._node is not None and not self._stale()

    @property
    def is_calibrated(self) -> bool:
        return True

    def calibrate(self) -> None:
        pass

    def configure(self) -> None:
        pass

    def _on(self, topic: str, msg) -> None:
        self._history[topic].append(msg)
        self._received[topic] = time.monotonic()

    def connect(self, calibrate: bool = True) -> None:
        if self._node is not None:
            raise RuntimeError(f"{self} is already connected")
        # Sized for the 100 Hz joint states; the cameras and odometry are slower.
        self._history = {t: deque(maxlen=int(100 * HISTORY_S)) for t in self._topics}
        ros.init()
        node = self._node = Node("stretch4_follower")
        for topic, kind in self._topics.items():
            node.create_subscription(kind, topic, lambda m, t=topic: self._on(t, m), qos_profile_sensor_data)
        self._close_node = ros.spin_in_background(node)
        deadline = time.monotonic() + self.config.connect_timeout_s
        while (missing := self._stale()) and time.monotonic() < deadline:
            time.sleep(0.05)
        if missing:
            self.disconnect()
            raise DeviceNotConnectedError(f"{self}: nothing fresh on {', '.join(missing)} after "
                                          f"{self.config.connect_timeout_s:.0f}s. {START_HINT}")
        logger.info("%s connected (%d cameras).", self, len(self.cameras))

    def disconnect(self) -> None:
        if self._node is None:
            return
        self._close_node()
        self._node = None
        self._received.clear()
        self._obs_t = None

    def _require_fresh(self, where: str) -> None:
        if self._node is None:
            raise DeviceNotConnectedError(f"{self} is not connected. Run `.connect()` first.")
        if missing := self._stale():
            raise RuntimeError(f"{self}: nothing fresh on {', '.join(missing)} (at {where}). "
                               "Check the WiFi and that the robot's nodes are still up.")

    def _nearest(self, topic: str, t: float):
        # tuple() copies under the GIL, so the spin thread's appends cannot break the scan.
        return min(tuple(self._history[topic]), key=lambda m: abs(_stamp(m) - t))

    def _state(self, t: float) -> dict[str, float]:
        js = self._nearest("/joint_states", t)
        q = dict(zip(js.name, js.position))
        state = {f"{j}.pos": float(sum(q[n] for n in names)) for j, names in JOINTS.items()}
        v = self._nearest("/wheel_odom", t).twist.twist
        state.update(zip(BASE, (v.linear.x, v.linear.y, v.angular.z)))
        return state

    def _image(self, camera: str, t: float) -> np.ndarray:
        topic, (h, w, _), flag = CAMERAS[camera]
        bgr = cv2.imdecode(np.frombuffer(self._nearest(topic, t).data, np.uint8), flag)
        if bgr.shape[:2] != (h, w):
            bgr = cv2.resize(bgr, (w, h), interpolation=cv2.INTER_AREA)
        return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)

    def get_observation(self) -> dict:
        """The joints observation_delay_s before the newest, with each camera's frame nearest that instant."""
        self._require_fresh("get_observation")
        t = self._obs_t = _stamp(self._history["/joint_states"][-1]) - self.config.observation_delay_s
        return {**self._state(t), **{c: self._image(c, t) for c in self.cameras}}

    def send_action(self, action: dict) -> dict:
        """Sends nothing.

        Returns: the joints and base velocity action_lookahead_s after the last observation, the newest
        before any; what the gamepad made the robot do.
        """
        self._require_fresh("send_action")
        return self._state(np.inf if self._obs_t is None else self._obs_t + self.config.action_lookahead_s)


@TeleoperatorConfig.register_subclass("stretch_gamepad")
@dataclass
class StretchGamepadConfig(TeleoperatorConfig):
    connect_timeout_s: float = 5.0


class StretchGamepad(Teleoperator):
    """The gamepad plugged into the robot. Its commands never reach LeRobot; ``stretch4`` records their effect."""

    config_class = StretchGamepadConfig
    name = "stretch_gamepad"

    def __init__(self, config: StretchGamepadConfig) -> None:
        super().__init__(config)
        self.config = config
        self._connected = False

    @property
    def action_features(self) -> dict:
        return {}

    @property
    def feedback_features(self) -> dict:
        return {}

    @property
    def is_connected(self) -> bool:
        return self._connected

    @property
    def is_calibrated(self) -> bool:
        return True

    def calibrate(self) -> None:
        pass

    def configure(self) -> None:
        pass

    def connect(self, calibrate: bool = True) -> None:
        """Wait for remote_gamepad's /joy, which stretch_driver acts on in teleop mode."""
        ros.init()
        node = Node("stretch_gamepad_check")
        deadline = time.monotonic() + self.config.connect_timeout_s
        while not node.count_publishers("/joy") and time.monotonic() < deadline:
            time.sleep(0.05)
        found = node.count_publishers("/joy")
        node.destroy_node()
        if not found:
            raise RuntimeError(f"nothing publishes /joy. {START_HINT}")
        self._connected = True

    def disconnect(self) -> None:
        self._connected = False

    def get_action(self) -> dict:
        return {}

    def send_feedback(self, feedback: dict) -> None:
        pass


@TeleoperatorConfig.register_subclass("stretch_quest")
@dataclass
class StretchQuestConfig(TeleoperatorConfig):
    pass


class StretchQuest(StretchGamepad):
    """scripts/stretch_quest_teleop.py on the robot. It publishes nothing, so there is nothing to check."""

    config_class = StretchQuestConfig
    name = "stretch_quest"

    def connect(self, calibrate: bool = True) -> None:
        self._connected = True
