# YAM-Ultra arm control

## Starting the rig

**Startup moves both arms and homes the grippers.** Have an operator present,
clear both workspaces and check [power and CAN](../../HANDOVER_LINEARBOT.md).
Use one launch. The launch starts both drivers, camera capture, static TF
and the [Quest bridge](../sparklab_quest/README.md).

On the workstation, from the repository root in a fresh terminal, run

```bash
conda activate sparklab-jazzy
source install-jazzy/setup.bash
ros2 launch sparklab_yam yam.launch.py
```

For direct Quest control, append `teleop:=true`. Leave it off for recording,
rollouts and other controllers. Wait for **both** drivers to report
`at the rest pose` before issuing commands. Start a [client terminal](../../README.md#client-terminal)
for each additional ROS tool.

| Stage | Expected behavior |
|---|---|
| Workstation | `remote_arms.py` starts Zenoh on loopback port 7447. SSH forwards Pi ports 17447 for arms and 17448 for cameras. |
| Cameras | The Pi receives the [profile and presets](config/README.md). With JPEG enabled, the workstation waits for a decoded frame from every camera. |
| Drivers | The Pi checks CAN serials, takes an exclusive lock and corrects clock skew over 100 ms. The left arm reaches rest and publishes state before the right starts. Each has 60 s to become ready. |
| Shutdown | Ctrl-C, a driver fault, closed SSH input or 3 s without a heartbeat requests shutdown. Wait for parking to finish. A dead motor loop cannot park. |

Parking moves the arms. Use the physical E-stop for emergencies. Hardware
logs report the largest ROS callback interval and sampled motor feedback age
every 10 s. Short stalls can fall between samples.

### Launch options

For local MuJoCo without physical devices, use a fresh Jazzy shell and run
`ros2 launch sparklab_yam yam.launch.py sim:=true viewer:=true cameras:=false`.
For headless Pi simulation, use `sim:=true arm_host:=linearbot cameras:=false`.
With `cameras:=true` simulation still opens real cameras. The viewer applies
to local simulation only.

| Argument | Default | Effect |
|---|---|---|
| `arm_host` | `auto` | Pi for hardware, local for simulation |
| `camera_rig` | `config/cameras_pi05.yaml` | camera publisher configuration |
| `quest_rig` | `camera_rig` | views available to Quest |
| `sim` | `false` | simulated arms instead of CAN |
| `viewer` | `false` | a MuJoCo window per simulated arm |
| `cameras` | `true` | start the camera node |
| `teleop` | `false` | start Quest teleop |
| `certfile`, `keyfile` | `./cert.pem`, `./key.pem` | HTTPS certificate for the headset page |
| `mobile` | `false` for YAM, `true` for LinearBot | Include the base bridge on hardware |
| `base_host` | `auto` | Forward the Pi vendor server or use an explicit RPC host |

`YAM_ARM_HOST=user@host` overrides the default SSH target for launch and CAN
scripts. Use `arm_host:=local` for workstation CAN. Local launches inherit the
shell middleware, read the camera profile locally and start no router.

## The driver

Use `left` or `right` for `<arm>`. All joint targets are absolute radians in
joint order. The gripper ranges from 0 (closed) to 1 (open).

| ROS name | Type | Direction and units |
|---|---|---|
| `/<arm>/joint_states` | `JointState` | Output, six joints and gripper at 100 Hz |
| `/<arm>/ee_pose` | `PoseStamped` | Output, `tool0` in the arm base frame, also on `/tf` |
| `/<arm>/arm/command` | `Float64MultiArray` | Input, six joint targets |
| `/<arm>/gripper/command` | `Float64` | Input, normalized opening |
| `/<arm>/park` | `Trigger` | Fold to zero and hold |
| `/<arm>/zero_gravity` | `SetBool` | True allows hand guidance and ignores commands. False holds the current pose. |

[Driver parameters](config/yam.yaml) apply on startup. With `rest_on_start`
enabled, the driver ignores commands during its ramp to
[`DEFAULT_Q_REST`](sparklab_yam/model/kinematics.py), currently six zeros.
It clamps each target relative to measured position by 0.133 rad for joints
1–3 and 0.15 rad for joints 4–6. If motor communication fails, state
publication stops. [Recovery instructions](../../HANDOVER_LINEARBOT.md#can-and-ssh-recovery).

### Tuning

For a [client terminal](../../README.md#client-terminal) with a clear workspace,
`ros2 service call /left/park std_srvs/srv/Trigger` requests a left-arm park.
For hand guidance, support the arm before calling
`ros2 service call /left/zero_gravity std_srvs/srv/SetBool "{data: true}"`.
Pass `false` to return to position hold.

Set per-arm overrides under `/left/yam_driver` or `/right/yam_driver`.
`kp`, `kd` and `velocity_feedforward` affect tracking. See
[GELLO overrides](../../DESIGN.md#wrist-gains-and-velocity-feed-forward-in-teleoplaunchpy).

Set `ee_mass` for the fitted gripper first (0.953 for the long fin-rays,
0 for the stock configuration). `gravity_comp_factor` applies during position
control. For hand guidance, support the arm and adjust `zero_gravity_comp_factor`
in steps of about 0.05, primarily on joints 2, 3 and 5. Increase for sinking,
decrease for upward drift.

## LinearBot

The mobile launch uses the same Pi, three cameras, arm drivers and workstation
clients as the standard rig. It adds a bridge to the Pi's vendor server.
Use **one** launch at a time. Ordinary arm sessions do not need this server.

**The rail homes when the vendor controller starts.** With an operator present,
a connected gamepad and the rail clear, run these commands in a separate
terminal. Leave the vendor process running during the mobile session.

```bash
ssh linearbot
cd ~/i2rt
SDL_VIDEODRIVER=dummy PYTHONPATH="$PWD" .venv/bin/python i2rt/flow_base/flow_base_controller.py --channel can_base
```

From the workstation repository root, with both arms clear, run

```bash
conda activate sparklab-jazzy
source install-jazzy/setup.bash
ros2 launch sparklab_yam linearbot.launch.py
```

The default SSH session checks for the server on Pi port 11323 before
starting the arms, then forwards it to workstation loopback port 11323.
`base_host:=HOST` selects a directly reachable server and bypasses the tunnel
and check. `sim:=true` skips the base and rail entirely. Stop the ROS launch
first and wait for parking, then stop the vendor server separately.
Base axis signs and rail motion still need physical validation.
See [base and rail design](../../DESIGN.md#linearbot) for version assumptions.

| Topic | Direction | Message |
|---|---|---|
| `/base/cmd_vel` | in | `Twist` in m/s and rad/s (+x forward, +y left, +z CCW) |
| `/base/odom` | out | `Odometry`, `odom` → `base_link` |
| `/rail/command` | in | `Float64` rail motor velocity in rad/s, positive up |
| `/rail/joint_states` | out | rail motor angle (rad) and velocity |

Commands must repeat at least every 0.25 s. When they stop, the gamepad has the base again.
Holding Left2 overrides them. `signs` (default `[1, -1, -1]`) maps the server's x, y, theta
to ROS axes. Validate with slow commands and the wheels off the ground.

## Quest teleop

Start with `teleop:=true` and open the [headset page](../sparklab_quest/README.md#running).
The controllers start disarmed. The page sliders adjust the scales from `yam.yaml`.

| control | does |
|---|---|
| **B/Y** | Enable or disable control. Disarming sends the arms home |
| **Grip** (hold) | clutch: the arm follows your hand only while held |
| **Trigger** | close the gripper |
| **A/X** (hold) | precision mode: slower, finer motion |
| **Thumbstick click** | send that arm home |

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
| Ctrl-C | Quit. The arm holds where it is |

## Calibrating a camera

Recalibrate after moving a camera. The lab ChArUco board has 24 × 17
squares, 15 mm sides and 11 mm markers. Check `config/yam.yaml`.

1. Start YAM without teleop. Support the selected arm before hand guidance.
2. For a wrist camera, leave the board on the table about 20 cm from the
   lens. For the top view, clamp the board to the gripper within about 50 cm
   of the camera.
3. In a [client terminal](../../README.md#client-terminal), set `P` and run
   **one** calibration command per session.

   ```bash
   P="--ros-args --params-file src/sparklab_yam/config/yam.yaml"
   ros2 run sparklab_yam calibrate $P -p mode:=eye_in_hand -p arm:=left  -p camera:=left_wrist
   ros2 run sparklab_yam calibrate $P -p mode:=eye_in_hand -p arm:=right -p camera:=right_wrist
   ros2 run sparklab_yam calibrate $P -p mode:=eye_to_hand -p arm:=left  -p camera:=top -p output:=calibration_top_left.yaml
   ros2 run sparklab_yam calibrate $P -p mode:=eye_to_hand -p arm:=right -p camera:=top -p output:=calibration_top_right.yaml
   ```

4. Watch `/calibration/image` in Foxglove. Guide the floating arm by hand.
   Capture 10–20 poses with substantial rotation about different axes.
   Hold still and press Enter for each sample. Use `u` to undo.
5. Aim for under 1 px reprojection error and a few millimeters of positional
   error. Add rotation if the solver warns about insufficient spread.
   **Press `s` to save.** `q` and Ctrl-C discard unsaved captures.
6. Update [extrinsics.yaml](config/extrinsics.yaml) with `translation_m` and
   `quaternion_xyzw` for the matching parent and child. The top camera has
   one parent, `left_base`. Compute `T_left_right = T_left_top @ inv(T_right_top)`
   from both top captures. Restart the launch to publish the new transforms.

If calibration dies while the arm floats, support it and call the service for
that arm. For the left arm use
`ros2 service call /left/zero_gravity std_srvs/srv/SetBool "{data: false}"`.

See [IK](sparklab_yam/ik/README.md), [arm geometry](sparklab_yam/model/README.md)
and [calibration measurements](../../DESIGN.md#camera-calibration).
