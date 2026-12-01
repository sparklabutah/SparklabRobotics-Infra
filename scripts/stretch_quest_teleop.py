#!/usr/bin/env python3
"""Hello Robot's stretch_quest_dex_teleop, reading the Quest from sparklab_quest's bridge instead of oculus_reader.

The bridge runs on the desktop (scripts/stretch_quest_bridge.sh); its /quest/* topics reach the robot over
Zenoh. Takes stretch_quest_dex_teleop.py's flags; --ip and the headset-app ones do nothing. On the robot:

    ~/repos/stretch4_quest_teleop/.venv/bin/python ~/stretch_quest_teleop.py --dry-run
"""

import atexit
import sys
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Joy

sys.path.insert(0, str(Path.home() / "repos" / "stretch4_quest_teleop"))
import quest_teleop.headset_link as headset_link  # noqa: E402

# sparklab_quest.buttons' indices; that package is not on the robot.
TRIGGER, GRIP, A, B, STICK_X, STICK_Y = 0, 1, 4, 5, 10, 11


def _matrix(msg: PoseStamped) -> np.ndarray:
    p, q = msg.pose.position, msg.pose.orientation
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    T[:3, 3] = p.x, p.y, p.z
    return T


def _at(values, i: int) -> float:
    return float(values[i]) if i < len(values) else 0.0


class RosHeadsetLink(headset_link.HeadsetLink):
    """HeadsetLink fed by /quest/head/pose, /quest/right/pose and /quest/right/joy.

    Hands Hello Robot's code what oculus_reader would: the right controller's pose relative to the headset
    under "r", and its buttons under oculus_reader's names. The link-state logic (poll, read) is theirs.
    """

    def __init__(self, ip_address=None, stale_after=1.0, reconnect_after=3.0, on_event=None):
        # Not super().__init__(), which opens adb: these are the attributes their methods use.
        self.stale_after, self.reconnect_after = float(stale_after), float(reconnect_after)
        self.on_event = on_event or (lambda msg: None)
        self._lock = threading.Lock()
        self._transforms, self._buttons = {}, {}
        self._last_data = self._last_retry = self._last_diag = 0.0
        self.state, self.reconnects, self.problem = self.DOWN, 0, []
        self._head = self._joy = None

        # Ctrl-C stays with their script, which stops the robot on KeyboardInterrupt.
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node("stretch_quest_teleop")
        node.create_subscription(PoseStamped, "/quest/head/pose", lambda m: setattr(self, "_head", m), 10)
        node.create_subscription(Joy, "/quest/right/joy", lambda m: setattr(self, "_joy", m), 10)
        node.create_subscription(PoseStamped, "/quest/right/pose", self._on_pose, 10)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        self._spinner = threading.Thread(target=self._spin, args=(executor,), daemon=True)
        self._spinner.start()
        # Also at exit: a process that ends with a spinner running aborts in rclpy.
        atexit.register(self.stop)

    @staticmethod
    def _spin(executor) -> None:
        try:
            executor.spin()
        except ExternalShutdownException:
            pass

    def _on_pose(self, msg: PoseStamped) -> None:
        if self._head is None or self._joy is None:
            return
        pressed, values = self._joy.buttons, self._joy.axes
        buttons = {"rightJS": (_at(values, STICK_X), -_at(values, STICK_Y)),  # WebXR's stick is -1 forward
                   "rightGrip": (_at(values, GRIP),), "rightTrig": (_at(values, TRIGGER),),
                   "A": bool(_at(pressed, A)), "B": bool(_at(pressed, B))}
        transform = np.linalg.inv(_matrix(self._head)) @ _matrix(msg)
        with self._lock:
            self._transforms, self._buttons = {"r": transform}, buttons
            self._last_data = time.time()

    def start(self, restart_app=True, wait_s=5.0):
        return self.wait_for_pose(wait_s)

    def launch_app(self):
        pass

    bring_app_to_front = force_stop_app = launch_app

    def diagnose(self):
        return ["- Nothing on /quest/right/pose.",
                "    -> On the desktop run scripts/stretch_quest_bridge.sh, open its page in the Quest and enter VR."]

    def stop(self):
        rclpy.try_shutdown()
        self._spinner.join()


headset_link.HeadsetLink = RosHeadsetLink
import stretch_quest_dex_teleop  # noqa: E402  (after the swap: it imports HeadsetLink by name)

if __name__ == "__main__":
    sys.exit(stretch_quest_dex_teleop.main())
