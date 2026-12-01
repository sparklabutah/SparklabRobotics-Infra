#!/usr/bin/env python3
"""Quest teleop for Stretch 4, beside stretch_driver in navigation mode, reading the Quest from sparklab_quest's bridge.

A stows or unstows the arm. Stowed, the left stick drives the base and the right stick turns it. Unstowed, while
grip is held the gripper follows the right controller: Hello Robot's stretch4_kinematics solves the whole body,
the base translating as needed with its heading held. The trigger sets the gripper in either mode: open at rest,
closed when pressed fully. The bridge runs on the desktop (scripts/stretch_quest_bridge.sh). On the robot:

    python3 ~/stretch_quest_teleop.py
"""

import time

import numpy as np
import pinocchio as pin
import rclpy
from control_msgs.msg import JointJog
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState, Joy
from std_srvs.srv import Trigger
from stretch4_kinematics.kinematic_models.tool_frame_kinematics import ToolFrameKinematics
from stretch4_kinematics.state.joint_positions import StretchJointPositions

RATE_HZ = 30.0
STALE_S = 0.3  # Judged by arrival: the robot's clock is not synced to the desktop's.
FRAME = "grasp_center_link"
POSE_GAIN = 3.0  # 1/s, from the gripper's pose error to its twist
MAX_LINEAR, MAX_ANGULAR = 0.25, 1.5  # gripper twist caps, m/s and rad/s
# Per-joint velocity caps in stretch4_kinematics' order: base x, y (m/s), heading, lift, arm, wrist yaw, pitch, roll.
JOINT_CAPS = np.array([0.3, 0.3, 1.0, 0.3, 0.3, 2.0, 2.0, 2.0])
DRIVE_SPEED, TURN_SPEED, STICK_DEADZONE = 0.3, 1.2, 0.15
GRIPPER_GAIN, GRIPPER_SPEED, GRIPPER_DEADBAND = 5.0, 1.0, 0.01
# Unstowing: the lift first, to swing the wrist out clear of the base.
READY = ({"lift_joint": 0.9}, {"arm_joint": 0.05, "wrist_yaw_joint": 0.0, "wrist_pitch_joint": 0.0,
                               "wrist_roll_joint": 0.0})
READY_TOLERANCE, READY_GAIN = 0.03, 2.0
ARM_JOINTS = ("lift_joint", "arm_joint", "wrist_yaw_joint", "wrist_pitch_joint", "wrist_roll_joint")
ARM_STAGES = ("arm_l1_joint", "arm_l2_joint", "arm_l3_joint", "arm_l4_joint")
# sparklab_quest.buttons' indices; that package is not on the robot.
TRIGGER, GRIP, A, STICK_X, STICK_Y = 0, 1, 4, 10, 11
# Quest axes (x right, y up, -z ahead) to the base's (x ahead, y left, z up).
QUEST_TO_BASE = np.array([[0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
# A secondary task holding the base heading, so the base strafes rather than turns to reach sideways.
HOLD_HEADING = np.eye(8)[2:3]


def _rz(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _ry(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def _pose(msg: PoseStamped) -> pin.SE3:
    p, q = msg.pose.position, msg.pose.orientation
    return pin.SE3(pin.Quaternion(q.w, q.x, q.y, q.z).toRotationMatrix(), np.array([p.x, p.y, p.z]))


def _at(values, i: int) -> float:
    return float(values[i]) if i < len(values) else 0.0


def _stick(joy, i: int) -> float:
    v = 0.0 if joy is None else _at(joy.axes, i)
    return 0.0 if abs(v) < STICK_DEADZONE else v


def quest_to_odom(head: pin.SE3 | None, base_theta: float) -> np.ndarray:
    """Rotation taking Quest vectors to odometry ones, the way the operator faces becoming the robot's ahead.

    head: the headset's pose; None takes the Quest's own ahead, -Z.
    base_theta: the base's heading in odometry.
    """
    yaw = 0.0
    if head is not None:
        ahead = -head.rotation[:, 2]
        yaw = np.arctan2(-ahead[0], -ahead[2])
    return _rz(base_theta) @ QUEST_TO_BASE @ _ry(yaw).T


def follow(kin: ToolFrameKinematics, q: StretchJointPositions, latch: tuple, hand: pin.SE3) -> np.ndarray:
    """Whole-body velocities taking the gripper toward the hand's motion since the latch.

    latch: (hand pose, gripper pose in odometry, quest_to_odom) when grip was pressed.
    hand: the controller's pose now, in the Quest frame.
    Returns: joint velocities in stretch4_kinematics' order (8,), capped.
    """
    hand0, grip0, W = latch
    target = pin.SE3(W @ hand.rotation @ hand0.rotation.T @ W.T @ grip0.rotation,
                     grip0.translation + W @ (hand.translation - hand0.translation))
    twist = POSE_GAIN * pin.log6(kin.forward(q, FRAME).inverse() * target).vector
    twist[:3] *= min(1.0, MAX_LINEAR / max(np.linalg.norm(twist[:3]), 1e-9))
    twist[3:] *= min(1.0, MAX_ANGULAR / max(np.linalg.norm(twist[3:]), 1e-9))
    qd = kin.hierarchical_differential_ik(q, v1=twist, target_frame=FRAME, J2=HOLD_HEADING, v2=np.zeros(1))
    v = np.array([qd.base_x, qd.base_y, qd.base_theta, qd.lift, qd.arm, qd.wrist_yaw, qd.wrist_pitch, qd.wrist_roll])
    return np.clip(v, -JOINT_CAPS, JOINT_CAPS)


class QuestTeleop(Node):
    """Modes: "stowed", "unstowing", "unstowed", "stowing" (stretch_driver's routine runs; the node stays quiet)."""

    def __init__(self) -> None:
        super().__init__("stretch_quest_teleop")
        self.kin = ToolFrameKinematics()
        self.mode = "stowed"
        self._msgs: dict[str, object] = {}
        self._arrived: dict[str, float] = {}
        for topic, kind in (("/joint_states", JointState), ("/wheel_odom", Odometry),
                            ("/quest/head/pose", PoseStamped), ("/quest/right/pose", PoseStamped),
                            ("/quest/right/joy", Joy), ("/quest/left/joy", Joy)):
            self.create_subscription(kind, topic, lambda m, t=topic: self._on(t, m), qos_profile_sensor_data)
        self._joint_vel = self.create_publisher(JointJog, "/joint_vel", 1)
        self._cmd_vel = self.create_publisher(Twist, "/cmd_vel", 1)
        self._stow = self.create_client(Trigger, "/stow_the_robot")
        self._latch = None
        self._moving = self._a_was = False
        self._ready_stage = 0
        self._gripper_range: tuple[float, float] | None = None
        params = self.create_client(GetParameters, "/stretch_driver/get_parameters")
        params.call_async(GetParameters.Request(names=["tool_info.urdf_range"])).add_done_callback(
            lambda f: setattr(self, "_gripper_range", tuple(f.result().values[0].double_array_value)))
        self.create_timer(1.0 / RATE_HZ, self._tick)
        self.get_logger().info("Stowed: the sticks drive. A unstows.")

    def _on(self, topic: str, msg) -> None:
        self._msgs[topic] = msg
        self._arrived[topic] = time.monotonic()

    def _fresh(self, *topics: str) -> bool:
        now = time.monotonic()
        return all(now - self._arrived.get(t, -np.inf) < STALE_S for t in topics)

    def _joints(self) -> tuple[StretchJointPositions, dict[str, float]]:
        """The whole-body state, and joint_states by name with the arm summed as arm_joint."""
        js = self._msgs["/joint_states"]
        named = dict(zip(js.name, js.position))
        named["arm_joint"] = sum(named[n] for n in ARM_STAGES)
        pose = self._msgs["/wheel_odom"].pose.pose
        q = StretchJointPositions(
            base_x=pose.position.x, base_y=pose.position.y,
            base_theta=2 * np.arctan2(pose.orientation.z, pose.orientation.w),
            lift=named["lift_joint"], arm=named["arm_joint"], wrist_yaw=named["wrist_yaw_joint"],
            wrist_pitch=named["wrist_pitch_joint"], wrist_roll=named["wrist_roll_joint"])
        return q, named

    def _send(self, arm: np.ndarray, gripper: float, base: np.ndarray) -> None:
        """Lift, arm and wrist velocities (5,), the gripper's, and the base's (vx, vy, wz) in its own frame.

        All zero is sent once: stretch_driver keeps the last velocity it was given.
        """
        if not (self._moving or arm.any() or gripper or base.any()):
            return
        self._joint_vel.publish(JointJog(joint_names=[*ARM_JOINTS, "gripper_joint"],
                                         velocities=[*map(float, arm), float(gripper)], duration=1.0 / RATE_HZ))
        twist = Twist()
        twist.linear.x, twist.linear.y, twist.angular.z = map(float, base)
        self._cmd_vel.publish(twist)
        self._moving = bool(arm.any() or gripper or base.any())

    def stop(self) -> None:
        self._send(np.zeros(5), 0.0, np.zeros(3))

        """Velocity toward the trigger's opening: released is the top of the driver's range, open."""
        """Velocity toward the trigger's opening: released, the top of the driver's range (open); pressed, the bottom."""
        if self._gripper_range is None:
            return 0.0
        closed, opened = self._gripper_range
        error = opened + _at(joy.axes, TRIGGER) * (closed - opened) - position
        if abs(error) < GRIPPER_DEADBAND:
            return 0.0
        return float(np.clip(GRIPPER_GAIN * error, -GRIPPER_SPEED, GRIPPER_SPEED))

    def _tick(self) -> None:
        if self.mode == "stowing":
            return
        if not self._fresh("/joint_states", "/wheel_odom", "/quest/right/pose", "/quest/right/joy"):
            self._latch = None
            self.stop()
            return
        joy = self._msgs["/quest/right/joy"]
        a = _at(joy.buttons, A) > 0
        a_pressed, self._a_was = a and not self._a_was, a
        grip = _at(joy.axes, GRIP) > 0.5
        q, named = self._joints()
        gripper = self._gripper(joy, named["gripper_joint"])

        if self.mode == "stowed" and a_pressed:
            self.mode, self._ready_stage = "unstowing", 0
            self.get_logger().info("Unstowing ...")
        if self.mode == "stowed":
            left = self._msgs.get("/quest/left/joy")
            base = np.array([-_stick(left, STICK_Y) * DRIVE_SPEED, -_stick(left, STICK_X) * DRIVE_SPEED,
                             -_stick(joy, STICK_X) * TURN_SPEED])
            self._send(np.zeros(5), gripper, base)
        elif self.mode == "unstowing":
            self._unstow(named, gripper)
        elif a_pressed and not grip:
            self._start_stow()
        else:
            if not grip:
                self._latch = None
            elif self._latch is None:
                head = self._msgs.get("/quest/head/pose")
                W = quest_to_odom(None if head is None else _pose(head), q.base_theta)
                # forward() returns pinocchio's own buffer, which the next call overwrites.
                self._latch = (_pose(self._msgs["/quest/right/pose"]), self.kin.forward(q, FRAME).copy(), W)
            v = follow(self.kin, q, self._latch, _pose(self._msgs["/quest/right/pose"])) if grip else np.zeros(8)
            self._send(v[3:], gripper, v[:3])

    def _unstow(self, named: dict[str, float], gripper: float) -> None:
        error = np.array([READY[self._ready_stage].get(j, named[j]) - named[j] for j in ARM_JOINTS])
        if np.all(np.abs(error) < READY_TOLERANCE):
            self._ready_stage += 1
            if self._ready_stage == len(READY):
                self.mode = "unstowed"
                self.get_logger().info("Unstowed: hold grip to move the gripper. A stows.")
            self._send(np.zeros(5), gripper, np.zeros(3))
            return
        self._send(np.clip(READY_GAIN * error, -JOINT_CAPS[3:], JOINT_CAPS[3:]), gripper, np.zeros(3))

    def _start_stow(self) -> None:
        self.stop()
        self.mode = "stowing"
        self.get_logger().info("Stowing ...")

        def done(future) -> None:
            result = future.result()
            self.mode = "stowed" if result.success else "unstowed"
            self.get_logger().info("Stowed: the sticks drive. A unstows." if result.success else
                                   f"Stow failed: {result.message}")

        self._stow.call_async(Trigger.Request()).add_done_callback(done)


def main() -> None:
    # Ctrl-C stays a KeyboardInterrupt, so the context is still up to send the final stop.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = QuestTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
