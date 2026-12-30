# SparkLab Robotics Infra

Use this workspace to operate the YAM arms, LinearBot and Stretch 4, record
LeRobot datasets, or test policies in simulation. Run workstation commands
from the repository root. Robot-side commands are marked separately.

## Choose a robot

| System | Workstation access | Guide |
|---|---|---|
| Bimanual YAM on LinearBot | `ssh linearbot` · `linearbot-desktop` | [Start the arms](#start-the-lab-rig) · [Wiring and recovery](HANDOVER_LINEARBOT.md) |
| LinearBot with base and rail | Same Pi, separate vendor controller | [Mobile startup](src/sparklab_yam/README.md#linearbot) |
| Stretch 4 SE4-4050 | `ssh stretch` or `ssh stretch4` | [Fleet and recording](src/lerobot_robot_sparklab/README.md#stretch-4) |
| Stretch 4 SE4-4076 | `ssh stretch-hrc1` · `stretch-hrc1-desktop` | [Wi-Fi and Jetson](src/lerobot_robot_sparklab/README.md#hrc1-wireless-access) |
| HRC1 Jetson Orin NX | `ssh stretch-hrc1-jetson` · `stretch-hrc1-jetson-desktop` | GPU inference via the main computer |

Run desktop commands directly in a graphical workstation terminal. Append
`--check` to test video from a shell. SSH aliases and launchers are per account.
[LinearBot access](HANDOVER_LINEARBOT.md#linearbot-access-over-the-lab-lan)
and [Stretch access](src/lerobot_robot_sparklab/README.md#stretch-4) work on the lab LAN.

## ROS 2 nodes and launch files

**Hardware launches can move the robot.** Have an operator present and follow
the linked startup steps before running a command.

| ROS 2 node | Where to launch | Command |
|---|---|---|
| Stretch `/stretch_driver` | [Stretch main computer](src/lerobot_robot_sparklab/README.md#gamepad-recording) via `ssh stretch` or `ssh stretch-hrc1` | `ros2 launch stretch_core stretch_driver.launch.py mode:=teleop` |
| LinearBot [`/flow_base`](src/sparklab_yam/sparklab_yam/base.py) plus both arms | Workstation after [starting the Pi controller](src/sparklab_yam/README.md#linearbot) | `ros2 launch sparklab_yam linearbot.launch.py` |
| YAM [`/left/yam_driver` and `/right/yam_driver`](src/sparklab_yam/sparklab_yam/driver.py) without base or rail | [Workstation](#start-the-lab-rig) starts both drivers on the Pi | `ros2 launch sparklab_yam yam.launch.py` |

On HRC1, the Stretch driver source is in
`~/ament_ws/src/stretch4_ros2/stretch_core/stretch_core/stretch_driver.py`.
LinearBot uses the workstation's [mobile launch file](src/sparklab_yam/launch/linearbot.launch.py).

**Check running nodes** with `ros2 node list --no-daemon --spin-time 2`.
For Stretch, run it in the robot's SSH session. For LinearBot, open a second
workstation terminal, load Jazzy as below and run `source scripts/yam_client.bash`
before listing nodes. Each system uses a separate Zenoh router.

## Start the lab rig

**Physical operation requires someone in the lab.** Startup homes both
grippers and moves the arms. Keep the workspace clear. Use one launch and
one source of arm commands at a time. Check [power warnings](HANDOVER_LINEARBOT.md#power-and-usb)
before running hardware.

In a fresh workstation terminal, load Jazzy. Skip the CAN check for local simulation.

```bash
conda activate sparklab-jazzy
source install-jazzy/setup.bash
./scripts/can_health.sh
```

Choose **one** command. Stop a camera test before launching the arms.

| Goal | Workstation command |
|---|---|
| Local simulation without cameras or motors | `ros2 launch sparklab_yam yam.launch.py sim:=true cameras:=false viewer:=true` |
| Check the three Pi cameras only | `ros2 launch sparklab_yam camera.launch.py` |
| Real arms for recording, keyboard control or a policy | `ros2 launch sparklab_yam yam.launch.py` |
| Drive directly with Quest | `ros2 launch sparklab_yam yam.launch.py teleop:=true` |

For an arm launch, wait for both drivers to report `at the rest pose`. Leave the launch running.
Ctrl-C requests parking before torque cuts out. A failed motor loop cannot
park the arm. See [CAN recovery](HANDOVER_LINEARBOT.md#can-and-ssh-recovery).

### Client terminal

For each additional terminal on the workstation, connect to the running Pi
launch. Local simulation and Stretch use their own middleware settings.

```bash
conda activate sparklab-jazzy
source install-jazzy/setup.bash
source scripts/yam_client.bash
ros2 topic list --no-daemon --spin-time 1
```

Check for `/left/joint_states`, `/right/joint_states` and the expected camera
topics. Then choose a [recording or rollout script](scripts/README.md).
Gaze4Collab has its own [USB 3 wiring and startup](HANDOVER_LINEARBOT.md#gaze4collab-rollout).

## Guides

| Task | Reference |
|---|---|
| Launch options, keyboard, calibration and ROS interfaces | [YAM](src/sparklab_yam/README.md) · [IK](src/sparklab_yam/sparklab_yam/ik/README.md) · [Model](src/sparklab_yam/sparklab_yam/model/README.md) |
| Configure sensors and controllers | [Camera profiles](src/sparklab_yam/config/README.md) · [RealSense](src/sparklab_cameras/README.md) · [Quest](src/sparklab_quest/README.md) · [GELLO with local CAN](src/sparklab_gello/README.md) |
| Collect data or run a policy | [LeRobot](src/lerobot_robot_sparklab/README.md) · [Live rollout](src/lerobot_robot_sparklab/lerobot_robot_sparklab/rollout/README.md) · [Harness](src/lerobot_robot_sparklab/lerobot_robot_sparklab/harness/README.md) |
| Run an experiment | [Isaac Sim](src/sparklab_sim/README.md) · [ABC](src/abc_bridge/README.md) · [cap-x](src/capx_sparklab/README.md) · [Coding agent](src/coding_agent_sparklab/README.md) |
| Maintain the workspace | [Design decisions](DESIGN.md) · [Agent conventions](CLAUDE.md) · [Retired code](archive/README.md) |

## Workstation setup

For a new workstation, install RoboStack Jazzy and the Python dependencies.
The existing lab workstation already has this environment. The Pi uses its
own ARM64 installation, described in the [handover](HANDOVER_LINEARBOT.md).

```bash
mamba create -n sparklab-jazzy -c conda-forge -c robostack-jazzy \
    python=3.12 numpy=2.2 ros-jazzy-ros-base ros-jazzy-rmw-zenoh-cpp ros-jazzy-tf2-ros \
    colcon-common-extensions ros-jazzy-foxglove-bridge ros-jazzy-rosbag2-storage-mcap ffmpeg
conda activate sparklab-jazzy
CONDA_NO_PLUGINS=true conda env config vars set LD_LIBRARY_PATH="$CONDA_PREFIX/lib"
conda activate sparklab-jazzy
pip install "lerobot[dataset,transformers-dep]==0.7.0" mujoco pyrealsense2 fastapi "uvicorn[standard]" aiortc av \
    opencv-python-headless pyyaml "setuptools<80" "pytest<8" portal
git clone https://github.com/i2rt-robotics/i2rt
git -C i2rt checkout 234d895b3e54439e5186c15209544a5d622bd8ef
pip install -e ./i2rt
pip install "lerobot_teleoperator_yamactiveleader @ git+https://github.com/uynitsuj/lerobot_teleoperator_yamactiveleader@4ed519781152562ba338a8ebcd0e4cd781b3029f"   # GELLO only
```

Build from the repository root. Use separate build and install directories
for Jazzy to keep the older Humble workspace isolated.

```bash
colcon --log-base log/jazzy build --base-paths src --symlink-install --build-base build-jazzy --install-base install-jazzy
source install-jazzy/setup.bash
```

The `sparklab-ros` environment and `install/setup.bash` belong to legacy
Humble workflows. Mixing them with Jazzy can break middleware loading
(`ros_trace_do_rmw_take`). Start a fresh terminal if that happens.

## Foxglove

In a [client terminal](#client-terminal), run
`ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8766`.
Open a Foxglove WebSocket connection to `ws://localhost:8766`.
For laptop access, forward the port with `ssh -L 8766:localhost:8766 <workstation>`.
Set the 3D display frame to `left_base`. Point clouds require the RGB-D
profile. To save selected topics, use `ros2 bag record -s mcap <topics>`.

## Tests

Use a fresh Jazzy shell with the workspace sourced and no active robot clients.
These commands select the Jazzy build tree.

```bash
colcon --log-base log/jazzy test --base-paths src --build-base build-jazzy --install-base install-jazzy
colcon test-result --test-result-base build-jazzy --verbose
```

Run [cap-x GPU planning tests](src/capx_sparklab/README.md#the-gripper) separately in the legacy environment.

## License

[Apache-2.0](LICENSE).
