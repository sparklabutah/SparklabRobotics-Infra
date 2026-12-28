# sparklab_yam

The YAM-Ultra robot: the arm driver, Quest teleop, keyboard control, IK, the arm
model, camera calibration, and `yam.launch.py`, which starts the whole rig.

What `yam.launch.py` starts:

```mermaid
flowchart LR
    quest([Quest]) <-->|"web page, video"| bridge[quest_bridge]
    cams[cameras] -->|"/cameras/*"| bridge
    bridge -->|"/quest/*"| teleop["yam_teleop<br/>(teleop:=true)"]
    teleop -- "/*/arm/command<br/>/*/gripper/command" --> drivers["/left/yam_driver<br/>/right/yam_driver"]
    drivers -- "/*/joint_states<br/>/*/ee_pose" --> teleop
    drivers <-->|CAN| arms[[two YAM arms]]
    drivers -->|"/tf"| tf((TF))
    static[camera poses] -->|"/tf_static"| tf
```

```
launch/yam.launch.py        Pi drivers, workstation cameras, Quest, camera poses and optional teleop
launch/camera.launch.py     camera-only check, defaults to the workstation RGB-D rig
sparklab_yam/remote_arms.py workstation router and SSH session, Pi driver supervisor
config/                     this rig's settings: see config/README.md
sparklab_yam/driver.py      the arm driver (one per arm)
sparklab_yam/base.py        ROS bridge to the LinearBot base and rail
sparklab_yam/teleop_node.py Quest teleop
sparklab_yam/keyboard.py    keyboard control, one joint at a time
sparklab_yam/calibration.py camera-to-arm calibration
sparklab_yam/ik/            inverse kinematics
sparklab_yam/model/         the arm model
```

## Starting the rig

Run from the workstation repository root in the `sparklab-jazzy` environment
with `install-jazzy/setup.bash` sourced. Keep the workspace clear. The grippers
home and arms move to rest at startup. Ctrl-C requests parking before torque off.

The default launch starts a workstation Zenoh router on loopback port 7447,
all three USB cameras, TF, Quest and optional teleop. It connects by SSH to
`i2rt@10.195.64.109`, forwards the router to Pi loopback port 17447 and runs
both drivers there with the workstation's current `yam.yaml`. No second launch
or separate router is needed. If clock skew exceeds 100 ms the Pi supervisor
sets the robot clock from the workstation using passwordless sudo.
Do not run a second driver or the LinearBot launch on the same arms.

For LeRobot or ROS tools in a separate workstation terminal, run these
commands from the Infra root after starting the real rig.

```bash
conda activate sparklab-jazzy
source install-jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/127.0.0.1:7447"]'
```

`sim:=true` runs locally by default. Add `arm_host:=i2rt@10.195.64.109` to
simulate on the Pi. Set `arm_host:=local` for local CAN. Local launches
inherit the terminal middleware and do not start a router. Use a fresh
terminal for simulation. For a different Pi, set `YAM_ARM_HOST=user@host`
for launch and CAN scripts, or override the launch with `arm_host:=user@host`.

The default [camera profile](config/README.md) enables aligned depth on
all three workstation cameras. The optional `cameras_pi05.yaml` profile
uses 424×240 colour only. To select it, pass the absolute path as
`camera_rig` and set `--robot.camera_rig=cameras_pi05.yaml` for LeRobot.
Gaze4Collab expects top depth, so use the default profile for studies.

The Pi starts the left driver first. The right waits for the left to publish
state after reaching rest. Each driver has 60 seconds to report ready. A fault
or startup timeout requests shutdown of both. Hardware logs report the largest
ROS callback interval and sampled age of the oldest motor feedback every ten
seconds. The samples can miss shorter stalls between callbacks.

The Pi supervisor holds an exclusive session lock. A driver exit, closed SSH
input, or three seconds without a heartbeat requests shutdown of both drivers.
Parking can move the arms. This is not an emergency stop.

```bash
ros2 launch sparklab_yam yam.launch.py                    # real arms
ros2 launch sparklab_yam yam.launch.py teleop:=true       # + Quest teleop
ros2 launch sparklab_yam yam.launch.py sim:=true viewer:=true cameras:=false
```

| argument | default | |
|---|---|---|
| `arm_host` | `auto` | Pi for hardware, local for simulation |
| `camera_rig` | `config/cameras.yaml` | camera publisher configuration |
| `quest_rig` | `camera_rig` | views available to Quest |
| `sim` | `false` | simulated arms instead of CAN |
| `viewer` | `false` | a MuJoCo window per simulated arm |
| `cameras` | `true` | start the camera node |
| `teleop` | `false` | start Quest teleop |
| `certfile`, `keyfile` | `./cert.pem`, `./key.pem` | HTTPS certificate for the headset page |

## The driver

One per arm, in the `/left` or `/right` namespace.

| name | | |
|---|---|---|
| `joint_states` | out | joints 1–6 + gripper, 100 Hz |
| `ee_pose` | out | gripper pose (`tool0`) in the arm's base frame; also on `/tf` |
| `arm/command` | in | 6 joint targets, rad |
| `gripper/command` | in | 0 closed .. 1 open |
| `park` | service | fold the arm to all zeros and hold it |
| `zero_gravity` | service (`SetBool`) | `true`: the arm floats, commands are ignored; `false`: hold where it is |

- **Every command is clamped:** no joint moves more than `max_step` (0.133 rad
  for joints 1–3, 0.15 for 4–6) from where it is.
- **On start** the gripper homes itself, then the arm ramps to the rest pose
  `[0, 0.5, 1.0, -1.0, 0, 0]` (`rest_on_start`), ignoring commands until it is
  there. The upper arm swings up to 28 cm behind the base on the way: keep it clear.
- **On Ctrl-C** it parks, then cuts torque.
- **If the motors stop responding**, `joint_states` stops.

Settings are in `config/yam.yaml`. To tune one arm only, put the line under
`/left/yam_driver` or `/right/yam_driver`. `kp`, `kd` and `velocity_feedforward`
set how tightly the arm tracks its commands; GELLO teleop raises them
([why](../../DESIGN.md#wrist-gains-and-velocity-feed-forward-in-teleoplaunchpy)).

**Gravity compensation.** If the arm sinks in zero gravity, raise
`zero_gravity_comp_factor`; if it drifts up, lower it, in steps of about 0.05,
mostly on joints 2, 3 and 5. `gravity_comp_factor` does the same while holding
position. After changing the gripper, set `ee_mass` first (0.953 for the long
fin-ray gripper; 0 for i2rt's stock one).

## LinearBot

The standard LinearBot wiring uses [yam.launch.py](#starting-the-rig).
The optional `linearbot.launch.py` is an experimental mobile configuration
for a robot computer with the full ROS workspace, local CAN, wrist cameras,
and an existing Zenoh router. It launches both drivers itself. Never run
it alongside the standard rig.

The mobile launch uses `cameras_pi05_wrist.yaml` on the robot. For its top
view, a workstation on the same ROS graph runs
`ros2 launch sparklab_yam camera.launch.py camera_rig:="$PWD/src/sparklab_yam/config/cameras_pi05_top.yaml"`.
Quest and the `linearbot` LeRobot plugin use the combined RGB profile.

The mobile bridge expects the vendor's `flow_base_controller.py` on
`can_base` (rail homes at startup), reachable at `base_host` on port 11323.
See [base and rail design](../../DESIGN.md#linearbot) for version assumptions.

| topic | | |
|---|---|---|
| `/base/cmd_vel` | in | `Twist`: m/s, rad/s; +x ahead, +y left, +z CCW |
| `/base/odom` | out | `Odometry`, `odom` → `base_link` |
| `/rail/command` | in | `Float64`: rail motor velocity, rad/s, positive up |
| `/rail/joint_states` | out | rail motor angle (rad) and velocity |

Commands must repeat at least every 0.25 s. When they stop, the gamepad has the base again;
holding its Left2 overrides them. `signs` (default `[1, -1, -1]`) maps the server's x, y, theta
to ROS axes: check it with slow commands, wheels off the ground, before relying on it.

## Quest teleop

| control | does |
|---|---|
| **B/Y** | arm / disarm. Starts disarmed; disarming sends the arms home |
| **Grip** (hold) | clutch: the arm follows your hand only while held |
| **Trigger** | close the gripper |
| **A/X** (hold) | precision mode: slower, finer motion |
| **Thumbstick click** | send that arm home |

Home is the rest pose. Speeds and scales are in `config/yam.yaml`; the headset
page's sliders change the scales live. Don't run it while recording or running
a policy; those bring their own teleoperator.

## Keyboard

```bash
ros2 run sparklab_yam keyboard                     # 0.02 rad per press
ros2 run sparklab_yam keyboard --ros-args -p step:=0.05 -p arm:=right
```

| keys | do |
|---|---|
| `q w e r t y` | joint 1–6 **+** |
| `a s d f g h` | joint 1–6 **−** |
| `z` / `x` | open / close the gripper |
| space | switch arm |
| Ctrl-C | quit; the arm holds where it is |

## Calibrating a camera

Finds where a camera sits relative to an arm, with the lab's ChArUco board
(24 × 17 squares of 15 mm, already set in `config/yam.yaml`). Redo it whenever a
camera moves.

1. Start the rig without teleop.
2. Start the calibration for one camera:

   ```bash
   P="--ros-args --params-file src/sparklab_yam/config/yam.yaml"
   ros2 run sparklab_yam calibrate $P -p mode:=eye_in_hand -p arm:=left  -p camera:=left_wrist
   ros2 run sparklab_yam calibrate $P -p mode:=eye_in_hand -p arm:=right -p camera:=right_wrist
   ros2 run sparklab_yam calibrate $P -p mode:=eye_to_hand -p arm:=left  -p camera:=top -p output:=calibration_top_left.yaml
   ros2 run sparklab_yam calibrate $P -p mode:=eye_to_hand -p arm:=right -p camera:=top -p output:=calibration_top_right.yaml
   ```

   For a wrist camera the board lies still on the table, about 20 cm away. For
   the top camera it is clamped to the gripper, within about 50 cm.
3. The arm floats: guide it by hand, and support it the first time. Watch the
   detection on `/calibration/image` in Foxglove.
4. Capture 10–20 poses. Move, hold still, press **Enter**. Tilt and turn the
   gripper a lot, not just slide it. `u` drops the last capture; `s` saves;
   `q` quits.
5. Aim for an **error** under about 1 px and a few mm. A warning means you need
   more rotation.
6. Copy `translation_m` and `quaternion_xyzw` from the saved
   `calibration_<camera>.yaml` into [`config/extrinsics.yaml`](config/extrinsics.yaml)
   and restart the launch.

Save with `s` before quitting: `q` and Ctrl-C discard the captures. If
`calibrate` is killed, the arm keeps floating until
`ros2 service call /left/zero_gravity std_srvs/srv/SetBool "{data: false}"`.

## More

- [`ik/`](sparklab_yam/ik/README.md): the inverse kinematics
- [`model/`](sparklab_yam/model/README.md): the arm model
- [`config/`](config/README.md): cameras and rig settings
