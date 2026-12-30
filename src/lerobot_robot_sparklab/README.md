# LeRobot robot and teleoperator plugins

Choose a robot type and a single command source. Start the corresponding
ROS drivers or Isaac server before connecting LeRobot.

| `--robot.type` | Setup | Teleoperator |
|---|---|---|
| `yam_ultra_bimanual` | [Pi arms](../sparklab_yam/README.md#starting-the-rig) | `bi_quest_teleop` or observation-only `bi_gello` |
| `linearbot` | [Pi arms plus base and rail](../sparklab_yam/README.md#linearbot) | Actions can include base and rail |
| `yam_ultra_sim` | [Isaac HTTP server](../sparklab_sim/README.md#the-policy-server) | Policy client |
| `stretch4` | [Stretch fleet](#stretch-4) | `stretch_gamepad` or `stretch_quest` |

## The robot (`yam_ultra_bimanual`)

In a [client shell](../../README.md#client-terminal), use the profile that
matches the launch. The default `cameras_pi05.yaml` expects three 424×240 RGB
images. For the USB 3 rig, use `--robot.camera_rig=cameras_gaze4collab.yaml`.

| Field | Meaning |
|---|---|
| `left_joint_1.pos` … `left_joint_6.pos` | Joint observations and targets in radians |
| `left_gripper.pos` | Opening from 0 (closed) to 1 (open) |
| Corresponding `right_` keys | Right arm, same units |
| `observation.images.<id>` | RGB image for each configured camera |

The [follower](lerobot_robot_sparklab/follower.py) clamps each target relative
to measured joints. It rejects stale joint states or images after 0.5 s.
On disconnect it requests parking if the drivers are responsive.
`--robot.command_arms=false` disables commands and parking.

### `linearbot`

The [mobile follower](lerobot_robot_sparklab/linearbot.py) adds `base.vx`,
`base.vy`, `base.wz` and `rail.vel` to actions and observations. `rail.pos`
is observation-only. The follower sends base or rail commands only when
the action includes them. Both YAM types use the same camera profile.

## Recording (`record_manual`)

Start YAM without direct teleop. Run `./scripts/record_manual.sh` in the
client shell. Check the dataset ID and task first. `--resume=true` appends
to an existing dataset.

| Input | Effect |
|---|---|
| Space or B/Y | Start an episode or save it and park |
| `r` | Discard the episode and park |
| `q` or Esc | Quit and discard any unfinished episode |

The recorder saves the applied action and raw Quest poses (`observation.xr.*`).
An external UI can send `space`, `r` or `q` to `/record_manual/command`
(`std_msgs/String`). `/record_manual/state` carries JSON at 10 Hz with
`state`, `episode`, `seconds`, `frames`, `saved`, `discarded` and `gaze`.

### GELLO recording

Use [GELLO with local CAN](../sparklab_gello/README.md#running) and
`cameras:=true`. That launch owns both drivers and uses `cameras.yaml`.
In another terminal on the same ROS graph run

```bash
./scripts/record_manual.sh --teleop.type=bi_gello --robot.command_arms=false --log_xr=false --robot.camera_rig=cameras.yaml
```

The recorder observes the leader commands. It does not park between episodes.

### Gaze recording

`--gaze=true` reads `/gaze_mapping/gaze` and stores `observation.gaze` and
`observation.gaze_px` alongside clean images. Starting an episode requires
a gaze point within 0.5 s. The sibling Gaze4Collab project manages collection
and dataset derivation in `real/record.sh`. Its [study rollout](../../HANDOVER_LINEARBOT.md#gaze4collab-rollout)
uses a separate launch path.

## Stretch 4

### Lab fleet

The lab has four Stretch 4 robots. Two have SSH access configured under the
`sparklab` account on the workstation. Other accounts need their own SSH
keys, aliases and desktop launchers. Two robots await setup.

| Robot | Factory hostname | Workstation SSH | Network |
|---|---|---|---|
| 1 | `stretch-se4-4050` | `ssh stretch` or `ssh stretch4` | Configured address `10.195.64.113`, offline at last check |
| 2 (HRC1) | `stretch-se4-4076` | `ssh stretch-hrc1` | `sparklab50`, mDNS name `stretch-se4-4076.local` |
| 3 | Unrecorded | Unconfigured | Unrecorded |
| 4 | Unrecorded | Unconfigured | Unrecorded |

### HRC1 wireless access

The main computer joins `sparklab50` automatically on `wlo1` at boot. Its
system-wide NetworkManager profile has priority 100 and unlimited retries.
It provides LAN access without a default internet route. The last verified
lease was `10.195.64.115`. The SSH alias uses the mDNS name so DHCP can
change the address. The external Ethernet cable can be disconnected.

| Computer | Role | Shell | Desktop |
|---|---|---|---|
| Main x86-64 computer, user `hello-robot` | ROS 2 Jazzy, drivers, cameras and teleoperation | `ssh stretch-hrc1` | `stretch-hrc1-desktop` |
| NVIDIA Jetson Orin NX, user `jetson1` | Onboard GPU inference and Docker | `ssh stretch-hrc1-jetson` | `stretch-hrc1-jetson-desktop` |

Use the main computer for ROS, teleoperation and recording. Run CUDA
workloads on the Jetson. The main computer can send observations to an
inference service there. SSH access alone does not start that service.

The Jetson alias uses SSH ProxyJump through the main computer. The factory
Ethernet link connects `192.168.1.2` to `192.168.1.101` inside the robot.
Keep that link intact. The Jetson needs no separate Wi-Fi connection.

Run the desktop commands from a graphical workstation terminal. Each shares
the active X11 session through a private socket over SSH. The viewer needs
no public VNC port. For a headless check, run these on the workstation.

```bash
ssh stretch-hrc1 'hostname; nmcli -g GENERAL.CONNECTION,IP4.ADDRESS device show wlo1'
ssh stretch-hrc1-jetson 'hostname; nvidia-smi -L'
stretch-hrc1-desktop --check
stretch-hrc1-jetson-desktop --check
```

If SSH works but the desktop fails, check `systemctl --user status stretch-hrc1-view`
on the affected computer. If Wi-Fi fails, reconnect the external cable to
the lab router. The workstation's `ssh stretch-hrc1-wired` and
`ssh stretch-hrc1-jetson-wired` use IPv6 on `enp12s0`. To reactivate the
saved profile, run `ssh -t stretch-hrc1-wired 'sudo nmcli connection up sparklab50'`.

### Select the robot for ROS and recording

The workstation scripts default to SE4-4050 at `10.195.64.113`. For HRC1,
run the following in **each workstation terminal** used for the bridge or
recorder. Check that SSH reports `stretch-se4-4076` and that the printed
address matches `wlo1` before starting. Stop if the lookup fails. An
empty `STRETCH` selects the older robot.

```bash
conda activate sparklab-jazzy
source install-jazzy/setup.bash
export STRETCH=stretch-se4-4076.local
getent ahostsv4 "$STRETCH"
ssh stretch-hrc1 'hostname; ip -br -4 addr show wlo1'
```

Use `unset STRETCH` to restore the default. The scripts use the robot's
Zenoh router on port 7447. The SSH aliases are separate from the LeRobot
type `stretch4`, which applies to both robots. Wireless SSH and desktop
access have been tested on HRC1. The following physical workflows still
need validation on that unit.

### Gamepad recording

The Stretch recorder observes motion. The gamepad or Quest controls the robot.
It reads `lift.pos`, summed `arm.pos`, wrist yaw, pitch and roll (`.pos`),
`gripper.pos`, `base.vx`, `base.vy` and `base.wz` from the joint and odometry
streams. Action labels use the same fields 0.1 s later (`action_lookahead_s`).
RGB views are `gripper` (640×400) and center `head` (640×480). Each observation
uses the closest frames to 0.3 s before the latest joint state
(`observation_delay_s`). Inputs older than 0.5 s raise an error.

**Keep an operator at the robot.** Connect the gamepad receiver and run
each command in its own terminal on the selected main computer. Wait for
the gripper camera before starting the head cameras.

```bash
ros2 launch stretch_core stretch_driver.launch.py mode:=teleop
ros2 launch stretch_core gripper_camera.launch.py
ros2 launch stretch_core luxonis.launch.py use_center:=true use_left:=true use_right:=true
ros2 run stretch_core remote_gamepad
```

On the workstation, run `./scripts/stretch_record.sh` with the selected
`STRETCH` value. Use the [manual controls](#recording-record_manual).

### With the Quest

Use this workflow instead of the gamepad launch. Copy the teleoperator and
startup script to the main computer once. Replace `stretch-hrc1` with
`stretch4` for SE4-4050.

```bash
scp scripts/stretch_quest_teleop.py scripts/stretch_quest_robot.sh stretch-hrc1:~/
```

1. On the workstation, select the robot and run `./scripts/stretch_quest_bridge.sh`.
   Open the [headset page](../sparklab_quest/README.md#running).
2. On the homed robot, run `~/stretch_quest_robot.sh`. It launches the driver
   in navigation mode, both camera systems and `stretch_quest_teleop.py`.
3. In a second workstation terminal with the same `STRETCH` value, run
   `TELEOP=stretch_quest ./scripts/stretch_record.sh`.
4. Stop recording before pressing Ctrl-C in the robot launch terminal.
   For startup failures, check `~/.ros/stretch_quest/` on the main computer.

### Stretch Quest controls

| Control | Effect |
|---|---|
| A | Toggle navigation or end-effector mode without moving |
| Left stick in navigation mode | Drive forward, backward or sideways |
| Right stick in navigation mode | Turn the base |
| Grip in end-effector mode | Hold to move the gripper with your hand. The base can translate while holding heading. |
| Trigger in either mode | Release to open, squeeze fully to close |

The robot starts in navigation mode. Pressing grip sets forward to your
current heading. The teleop node commands zero velocity on runstop or
after 0.3 s without fresh Quest or joint data.

## Policy interfaces

[Live rollout](lerobot_robot_sparklab/rollout/README.md) ·
[Harness UI and API](lerobot_robot_sparklab/harness/README.md) ·
[Stretch timing and control](../../DESIGN.md#stretch-4)
