#!/usr/bin/env python3
"""Quest teleop for Stretch 4 on Hello Robot's stretch4_quest_teleop, reading the Quest from sparklab_quest's bridge.

A stows or unstows the arm. Stowed, the left stick drives the base and the right stick turns it. Unstowed,
while grip is held the gripper follows the right controller through Dex Teleop's IK (lift, arm, base turn,
wrist); the trigger closes the gripper and B opens it. The bridge runs on the desktop
(scripts/stretch_quest_bridge.sh). On the robot, with stretch_driver stopped and the robot homed:

    ~/repos/stretch4_quest_teleop/.venv/bin/python ~/stretch_quest_teleop.py [--speed fast] [--rate 30]
"""

import argparse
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
import stretch_quest_dex_teleop as dex  # noqa: E402  (Hello Robot's script, for its robot and gripper helpers)
from quest_teleop.config import DexCfg  # noqa: E402
from quest_teleop.dex_bridge import dt as dex_params  # noqa: E402
from quest_teleop.dex_bridge import make_gripper_to_goal, rezero_base_heading  # noqa: E402
from quest_teleop.dex_frontend import GoalState, PoseTarget, base_speed_mps, read_live_configuration, rotz  # noqa: E402
from quest_teleop.dex_wrist import WRIST_NAMES, orientation_from_wrist  # noqa: E402
from quest_teleop.headset_link import HeadsetLink  # noqa: E402
from quest_teleop.mapping import HandInput, js_unit  # noqa: E402

# sparklab_quest.buttons' indices; that package is not on the robot.
TRIGGER, GRIP, A, B, STICK_X, STICK_Y = 0, 1, 4, 5, 10, 11
TURN_SPEED = 0.5  # rad/s at full right stick


def _matrix(msg: PoseStamped) -> np.ndarray:
    p, q = msg.pose.position, msg.pose.orientation
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    T[:3, 3] = p.x, p.y, p.z
    return T


def _at(values, i: int) -> float:
    return float(values[i]) if i < len(values) else 0.0


def _stick(joy) -> tuple[float, float]:
    """(x, y) with y +1 forward, as oculus_reader reports it; WebXR's is -1 forward."""
    return (0.0, 0.0) if joy is None else (_at(joy.axes, STICK_X), -_at(joy.axes, STICK_Y))


class RosHeadsetLink(HeadsetLink):
    """HeadsetLink fed by /quest/head/pose, /quest/right/pose and /quest/{left,right}/joy.

    Hands Hello Robot's code what oculus_reader would: the right controller's pose relative to the headset
    under "r", and its buttons under oculus_reader's names. The link-state logic (poll, read) is theirs.
    """

    def __init__(self, stale_after=0.5, reconnect_after=3.0, on_event=None):
        # Not super().__init__(), which opens adb: these are the attributes their methods use.
        self.stale_after, self.reconnect_after = float(stale_after), float(reconnect_after)
        self.on_event = on_event or print
        self._lock = threading.Lock()
        self._transforms, self._buttons = {}, {}
        self._last_data = self._last_retry = self._last_diag = 0.0
        self.state, self.reconnects, self.problem = self.DOWN, 0, []
        self._head = self._joy = self._left_joy = None

        # Ctrl-C stays with main(), which stops the robot on KeyboardInterrupt.
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node("stretch_quest_teleop")
        node.create_subscription(PoseStamped, "/quest/head/pose", lambda m: setattr(self, "_head", m), 10)
        node.create_subscription(Joy, "/quest/right/joy", lambda m: setattr(self, "_joy", m), 10)
        node.create_subscription(Joy, "/quest/left/joy", lambda m: setattr(self, "_left_joy", m), 10)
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
        buttons = {"rightJS": _stick(self._joy), "leftJS": _stick(self._left_joy),
                   "rightGrip": (_at(values, GRIP),), "rightTrig": (_at(values, TRIGGER),),
                   "A": bool(_at(pressed, A)), "B": bool(_at(pressed, B))}
        transform = np.linalg.inv(_matrix(self._head)) @ _matrix(msg)
        with self._lock:
            self._transforms, self._buttons = {"r": transform}, buttons
            self._last_data = time.time()

    def launch_app(self):
        pass

    bring_app_to_front = force_stop_app = launch_app

    def diagnose(self):
        return ["- Nothing on /quest/right/pose.",
                "    -> On the desktop run scripts/stretch_quest_bridge.sh, open its page in the Quest and enter VR."]

    def stop(self):
        rclpy.try_shutdown()
        self._spinner.join()


class Arm:
    """The unstowed arm: Dex Teleop's clutch, goal and GripperToGoal, built afresh by each unstow.

    robot: a started RobotClient. Constructing this moves the arm to Dex Teleop's starting configuration.
    speed: Dex Teleop's motion profile, "slow", "default" or "fast".
    """

    def __init__(self, robot, speed: str):
        starting = dex_params.get_starting_configuration(dex_params.get_lift_middle(False))
        self.g2g = make_gripper_to_goal(robot, use_robot_client=True, robot_speed=speed,
                                        starting_configuration=starting, robot_allowed_to_move=True)
        robot.pull_status()
        live = read_live_configuration(robot)
        self.g2g.filtered_wrist_orientation = np.array([live[j] for j in WRIST_NAMES])
        self.start_p = np.array(self.g2g.simple_ik.fk_rotary_base({
            "mobile_base_rotation_joint": 0.0, "lift_joint": live["lift"], "arm_l4_joint": live["arm"],
            **{f"{j}_joint": live[j] for j in WRIST_NAMES}}), dtype=float)
        self.clutch = PoseTarget()
        self.goal = GoalState(self.g2g.simple_ik)

    def _anchor(self):
        """-> (R, p, heading) a new grip starts from; Hello Robot's current_pose_for_latch."""
        R = orientation_from_wrist(*self.g2g.filtered_wrist_orientation)
        p = np.array(self.goal.wrist_position if self.goal.wrist_position is not None else self.start_p, float)
        theta = rezero_base_heading(self.g2g)
        if theta is not None:
            p = rotz(-theta) @ p
            self.goal.wrist_position = p
        return np.array(R, dtype=float), p, 0.0

    def release(self) -> None:
        self.clutch.clear()
        self.clutch.engaged = False

    def step(self, inp: HandInput) -> None:
        self.clutch.step(inp, self._anchor)
        if not (inp.inner and self.clutch.latched):
            return
        R_t, p_t = self.clutch.target(inp.pose)
        goal = self.goal.build(R_t, p_t, self.g2g.wrist_joint_limits, wrist_prev=self.g2g.filtered_wrist_orientation)
        # At a limit the goal is clamped there; dropping the hand's overshoot makes moving back respond at once.
        if self.goal.pinned:
            self.clutch.rebase_position(p_t, goal["wrist_position"])
        if self.goal.wrist_pinned:
            self.clutch.rebase_orientation(R_t, self.goal.R_request, self.goal.yaw_shift)
        self.g2g.update_goal(grip_width=None, **goal)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--speed", default="default", choices=["slow", "default", "fast"],
                    help="Dex Teleop's motion profile for the arm and the base")
    ap.add_argument("--rate", type=float, default=DexCfg.RATE_HZ, help="loop rate, Hz; higher speeds the wrist up")
    args = ap.parse_args()

    link = RosHeadsetLink()
    print("Waiting for the Quest on /quest/right/pose ...", flush=True)
    while not link.wait_for_pose(5.0):
        print("\n".join(link.diagnose()), flush=True)
    robot = dex.build_robot(direct=False)
    if robot is None:
        return 1
    _, gripper = dex.make_gripper_cmd(robot)
    drive_speed, drive_accel = base_speed_mps(args.speed)
    accel = {} if drive_accel is None else {"a_m": drive_accel}

    def set_base(vx, vy, wz):
        robot.base.set_velocity(vx, vy, wz, **accel)
        robot.push_command()

    def halt():
        gripper.stop_gripper(robot)
        set_base(0.0, 0.0, 0.0)
        if arm is not None:
            arm.release()

    arm, a_was, driving, halted = None, False, False, False
    print("Stowed: the sticks drive. A unstows.", flush=True)
    try:
        while True:
            tick = time.time()
            fresh = link.poll()
            transforms, buttons = link.read()
            inp = HandInput.decode(transforms, buttons) if fresh else HandInput()
            robot.pull_status()
            a_pressed = inp.valid and inp.a and not a_was
            a_was = inp.valid and inp.a

            if not inp.valid or robot.is_runstopped():
                if not halted:
                    halt()
                halted, driving = True, False
            elif a_pressed and arm is None:
                halted = False
                halt()
                print("Unstowing ...", flush=True)
                try:
                    arm = Arm(robot, args.speed)
                    print("Unstowed: hold grip to move the gripper. A stows.", flush=True)
                except Exception as e:
                    print(f"Unstow failed: {e}", file=sys.stderr, flush=True)
            elif a_pressed and not inp.inner:
                halt()
                arm = None
                print("Stowing ...", flush=True)
                finished, _ = robot.routines.routine_robot_stow(do_push=False, wait_on_completion=True,
                                                                timeout=30, do_pull=False)
                print("Stowed: the sticks drive. A unstows." if finished else "Stow did not finish.", flush=True)
            elif arm is not None:
                halted = False
                arm.step(inp)
                want = "close" if inp.front else "open" if inp.b else "hold"
                queued = want != "hold" or gripper.stop_reqd
                dex.apply_gripper(gripper, robot, want)
                if queued:
                    robot.push_command()
            else:
                halted = False
                lx, ly = (js_unit(v) for v in buttons.get("leftJS", (0.0, 0.0)))
                base = (ly * drive_speed, -lx * drive_speed, -js_unit(inp.js_x) * TURN_SPEED)
                if any(base) or driving:
                    set_base(*base)
                driving = any(base)
            time.sleep(max(0.0, 1.0 / args.rate - (time.time() - tick)))
    except KeyboardInterrupt:
        pass
    finally:
        print("\nStopping ...")
        for step in (lambda: gripper.stop_gripper(robot), lambda: set_base(0.0, 0.0, 0.0), robot.stop, link.stop):
            try:  # each on its own, so one failure cannot skip stopping the base
                step()
            except Exception as e:
                print(f"  warning: {e}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
