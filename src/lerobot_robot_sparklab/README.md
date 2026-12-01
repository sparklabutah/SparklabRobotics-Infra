# lerobot_robot_sparklab

The rig in [LeRobot](https://github.com/huggingface/lerobot). Once the workspace is
built and sourced, every `lerobot-*` command understands:

```
--robot.type=yam_ultra_bimanual   the real arms, through the drivers
--robot.type=yam_ultra_sim        the Isaac twin, over HTTP
--teleop.type=bi_quest_teleop     the Quest headset
--teleop.type=bi_gello            what the GELLO nodes command, to record them
--robot.type=stretch4             Stretch 4, from the Jazzy env
--teleop.type=stretch_gamepad     Stretch's own gamepad, to record it
--teleop.type=stretch_quest       the Stretch's Quest teleop (scripts/stretch_quest_teleop.py), to record it
```

```mermaid
flowchart LR
    subgraph lerobot["one LeRobot process: record or rollout"]
        teleop[quest_teleop] --> robot[yam_follower]
        policy([policy]) --> robot
        gr[gello_recorder]
    end
    bridge[quest_bridge] -->|"/quest/*"| teleop
    gello["gello x2"] -.->|"/*/arm/command<br/>/*/gripper/command"| gr
    robot -- "/*/arm/command<br/>/*/gripper/command" --> drivers["yam_driver x2"]
    drivers -- "/*/joint_states" --> robot
    cams[cameras] -->|"/cameras/*/color/image_raw"| robot
    harness[harness page] <-->|"/rollout/*"| lerobot
    gm[gaze_mapping] -->|"/gaze_mapping/gaze"| lerobot
    window[collection window] <-->|"/record_manual/*"| lerobot
```

```
lerobot_robot_sparklab/follower.py       the real robot
lerobot_robot_sparklab/teleoperator.py   the Quest, and GELLO for recording
lerobot_robot_sparklab/sim_follower.py   the Isaac twin
lerobot_robot_sparklab/stretch.py        Stretch 4, its gamepad and Quest teleop
lerobot_robot_sparklab/record_manual.py  record a dataset, episodes started and ended by hand
lerobot_robot_sparklab/gaze.py           the Aria wearer's gaze columns, for --gaze=true
lerobot_robot_sparklab/rollout/          run a policy you can retarget while it runs
lerobot_robot_sparklab/harness/          a web page and AI agent that pick the policy's task
```

Start the rig first: `ros2 launch sparklab_yam yam.launch.py`.

## The robot (`yam_ultra_bimanual`)

- **Observation:** `left_joint_1.pos` … `left_joint_6.pos`, `left_gripper.pos`, the
  same for `right_`, and one RGB image per camera.
- **Action:** the same `.pos` keys, clamped per step like the driver clamps.
- **Safety:** it raises instead of acting on joint states or images older than
  0.5 s, and parks both arms on disconnect.
- **`--robot.command_arms=false`:** it only watches. Nothing is published to the
  arms and nothing parks, as when the GELLO nodes drive them.

## Recording (`record_manual`)

Run `./scripts/record_manual.sh` (flags as for `lerobot-record`) and drive the arms
with the Quest:

| key | does |
|---|---|
| Space, or B/Y on a controller | start / end an episode (saved, then the arms park) |
| `r` | throw away the current episode (and park) |
| `q` / Esc | quit; an unfinished episode is thrown away |

A window can follow and drive it: `/record_manual/state` (`std_msgs/String`, JSON at
10 Hz: `state`, `episode`, `seconds`, `frames`, `saved`, `discarded`, `gaze`) and
`/record_manual/command` (`std_msgs/String`: `space`, `r` or `q`, as if typed).

It records the action actually sent, and also the raw headset and controller poses
(`observation.xr.*`). `--resume=true` adds to an existing dataset.

To record the GELLO leaders instead, start `ros2 launch sparklab_gello teleop.launch.py
cameras:=true` (not `yam.launch.py`) and pass `--teleop.type=bi_gello
--robot.command_arms=false --log_xr=false`. The GELLO nodes keep driving the arms; the
action is their last command, clamped as the driver clamps it, and the arms never park.

`--gaze=true` records the Aria wearer's gaze from aria_ros2_bridge's `/gaze_mapping/gaze`
as Gaze4Collab's `observation.gaze` and `observation.gaze_px`, each frame the newest
sample to have arrived by then; the top camera stays clean. An episode then starts only
while gaze is coming in (a point in the last 0.5 s). Gaze4Collab's
`real/record.sh` starts everything this needs, with a window showing the person the pin
layout to build, and makes the gaze and no-gaze sets afterwards.

## Stretch 4

`stretch4`, `stretch_gamepad` and `stretch_quest` run from the `sparklab-jazzy` env (see the
[top README](../../README.md#stretch-4-the-jazzy-env)), as a Zenoh client of the robot's
router; `scripts/stretch_record.sh` sets that up (`STRETCH=<robot-ip>`).

- **Observation:** `lift.pos`, `arm.pos` (the four stages summed), `wrist_yaw.pos`,
  `wrist_pitch.pos`, `wrist_roll.pos`, `gripper.pos`, `base.vx`, `base.vy`, `base.wz`
  (`/wheel_odom`), and RGB `gripper` (640x400) and `head` (the centre camera, 640x480).
  It is the scene `--robot.observation_delay_s` (0.3 s) before the newest joint state, each
  camera's frame the one captured nearest that instant, by the robot's own stamps.
- **Action:** the same keys, the joints and base `--robot.action_lookahead_s` (0.1 s) after
  the observation. Nothing is commanded: the gamepad or the Quest drives the robot. See [`DESIGN.md`](../../DESIGN.md#stretch-4).
- **Safety:** it raises on joint states, odometry or images that arrived over 0.5 s ago.

On the robot (`ssh stretch4`), each in its own terminal, with the gamepad's dongle in the robot:

```bash
ros2 launch stretch_core stretch_driver.launch.py mode:=teleop
ros2 launch stretch_core gripper_camera.launch.py
ros2 launch stretch_core luxonis.launch.py use_center:=true use_left:=true use_right:=true
ros2 run stretch_core remote_gamepad
```

Start the head cameras once the gripper camera is up: started together, the head's
failed to find its device. Then `./scripts/stretch_record.sh`, with keys as in
[Recording](#recording-record_manual).

### With the Quest

`scripts/stretch_quest_teleop.py` drives the robot from the Quest, through our
[bridge](../sparklab_quest/README.md) and Hello Robot's
[stretch4_quest_teleop](https://github.com/hello-robot/stretch4_quest_teleop) motion code
(Dex Teleop's IK). On the robot that repo is in `~/repos/stretch4_quest_teleop`, with its venv
(`urchin`, `numba`) in `.venv`; copy our two scripts over once:
`scp scripts/stretch_state.py scripts/stretch_quest_teleop.py stretch4:~/`.

| | |
|---|---|
| A | stow / unstow the arm (stow only with the grip released) |
| stowed: left stick | drive the base forward/back and sideways |
| stowed: right stick | turn the base |
| unstowed: grip | hold to make the gripper follow your hand: lift, arm, base turn, wrist |
| unstowed: trigger / B | close / open the gripper, while held |

It starts in the stowed mode, wherever the arm is. Unstowing moves the arm to Dex Teleop's start pose (lift about 0.95 m).
`--speed fast` and a higher `--rate` (15 Hz by default) make the arm and wrist faster.

On the desktop, from the Jazzy env:

```bash
./scripts/stretch_quest_bridge.sh   # then open https://<desktop>:8443/ in the Quest and enter VR
```

As Hello Robot's README says, `stretch_driver` must not be running. On the robot, each in its
own terminal:

```bash
ros2 launch stretch_core gripper_camera.launch.py
ros2 launch stretch_core luxonis.launch.py use_center:=true use_left:=true use_right:=true
python3 ~/stretch_state.py   # /joint_states and /wheel_odom in stretch_driver's place; never commands
~/repos/stretch4_quest_teleop/.venv/bin/python ~/stretch_quest_teleop.py
```

The robot must be homed (`stretch_robot_home`) with its server up (`stretch_body_server --launch`).
Then on the desktop `TELEOP=stretch_quest ./scripts/stretch_record.sh`.

## More

- [`rollout/`](lerobot_robot_sparklab/rollout/README.md): retarget a running policy
- [`harness/`](lerobot_robot_sparklab/harness/README.md): the AI agent web page
