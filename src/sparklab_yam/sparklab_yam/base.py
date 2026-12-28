"""ROS 2 bridge to i2rt's flow_base_controller.py, which keeps owning the base and rail motors.

    ros2 run sparklab_yam base --ros-args -p host:=localhost

    base/cmd_vel       in   geometry_msgs/Twist     m/s, rad/s; +x ahead, +y left, +z CCW
    base/odom          out  nav_msgs/Odometry       odom -> base_link
    rail/command       in   std_msgs/Float64        rail motor velocity, rad/s, positive up
    rail/joint_states  out  sensor_msgs/JointState  rail motor angle (rad) and velocity

Commands older than CMD_TIMEOUT_S are not forwarded, which hands the base back to its gamepad.
Holding the gamepad's Left2 overrides these topics.
"""

from __future__ import annotations

import time

import numpy as np
import portal
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

from .run import run

PORT = 11323  # i2rt's BASE_DEFAULT_PORT
CMD_TIMEOUT_S = 0.25
RPC_TIMEOUT_S = 0.5


class FlowBase(Node):
    def __init__(self) -> None:
        super().__init__("flow_base")
        host = self.declare_parameter("host", "localhost").value
        rate_hz = self.declare_parameter("rate_hz", 50.0).value
        # The server's full scale: i2rt 0.0.1 takes commands in -1..1 and multiplies by these.
        self._max = np.append(self.declare_parameter("max_vel", [0.8, 0.8, 3.0]).value,
                              self.declare_parameter("rail_max_vel", 14.0).value)
        # Server axes to ROS axes (x, y, theta), read off the gamepad mapping; verify on the robot.
        self._signs = np.asarray(self.declare_parameter("signs", [1.0, -1.0, -1.0]).value, dtype=float)
        self._client = portal.Client(f"{host}:{PORT}")
        self._base, self._base_t = np.zeros(3), -np.inf
        self._rail, self._rail_t = 0.0, -np.inf
        self._last = None  # (time, pose) of the previous odometry reading
        self.create_subscription(Twist, "base/cmd_vel", self._on_twist, 1)
        self.create_subscription(Float64, "rail/command", self._on_rail, 1)
        self._odom_pub = self.create_publisher(Odometry, "base/odom", 10)
        self._rail_pub = self.create_publisher(JointState, "rail/joint_states", 10)
        self.create_timer(1.0 / rate_hz, self._tick)

    def _on_twist(self, msg: Twist) -> None:
        self._base = np.array([msg.linear.x, msg.linear.y, msg.angular.z])
        self._base_t = time.monotonic()

    def _on_rail(self, msg: Float64) -> None:
        self._rail, self._rail_t = msg.data, time.monotonic()

    def _tick(self) -> None:
        try:
            self._send()
            self._publish()
        except TimeoutError:
            self.get_logger().warning("no answer from flow_base_controller.py", throttle_duration_sec=2.0)

    def _send(self) -> None:
        now = time.monotonic()
        base_live, rail_live = now - self._base_t < CMD_TIMEOUT_S, now - self._rail_t < CMD_TIMEOUT_S
        if not (base_live or rail_live):
            return
        cmd = np.append(self._signs * self._base * base_live, self._rail * rail_live)
        if not np.all(np.isfinite(cmd)):
            return
        # The server does not clip.
        cmd = np.clip(cmd / self._max, -1.0, 1.0)
        self._client.set_target_velocity({"target_velocity": cmd, "frame": "local"}).result(RPC_TIMEOUT_S)

    def _publish(self) -> None:
        odom = self._client.get_odometry({}).result(RPC_TIMEOUT_S)
        rail = self._client.get_linear_rail_state({}).result(RPC_TIMEOUT_S)
        pose = self._signs * np.append(odom["translation"], odom["rotation"])
        now, stamp = time.monotonic(), self.get_clock().now().to_msg()

        msg = Odometry()
        msg.header.stamp, msg.header.frame_id, msg.child_frame_id = stamp, "odom", "base_link"
        x, y, th = pose.tolist()
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = float(np.sin(th / 2)), float(np.cos(th / 2))
        if self._last is not None:
            # The server reports pose only, so the body twist is its difference.
            vx, vy, wz = (pose - self._last[1]) / (now - self._last[0])
            c, s = np.cos(th), np.sin(th)
            msg.twist.twist.linear.x, msg.twist.twist.linear.y = float(c * vx + s * vy), float(c * vy - s * vx)
            msg.twist.twist.angular.z = float(wz)
        self._last = now, pose
        self._odom_pub.publish(msg)

        joints = JointState(name=["rail"], position=[float(rail["position"])], velocity=[float(rail["velocity"])])
        joints.header.stamp = stamp
        self._rail_pub.publish(joints)

    def close(self) -> None:
        self._client.close(timeout=1.0)


def main() -> None:
    run(FlowBase)


if __name__ == "__main__":
    main()
