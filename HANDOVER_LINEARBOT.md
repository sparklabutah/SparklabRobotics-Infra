# LinearBot handover

## Standard wiring

| Host | Connections | Processes |
|---|---|---|
| Workstation | Both D405 wrists and the D435F top camera directly on USB 3 | Cameras, static TF, Quest, Zenoh router, LeRobot and the study interface |
| LinearBot Pi 5 | Left and right CAN adapters | Two YAM drivers under the SSH supervisor |
| LinearBot base | Dedicated `can_base` adapter | Separate vendor controller for the base and rail |

Leave the cameras on the workstation. With cameras on the Pi hub, USB
over-current and disconnects coincided with adapters entering DFU mode.
The current setup needs no powered camera hub. The RGB-D profile in
[`cameras.yaml`](src/sparklab_yam/config/cameras.yaml) uses 640×480 for both
wrists and 1280×720 for the top, all at 30 fps. An eight-second camera-only
test received 235–237 frames per stream, including aligned depth.

## Workstation runbook

Use a fresh terminal in the Infra repository. The first three commands
check the environment and read Pi link statistics without starting drivers.

```bash
conda activate sparklab-jazzy
source install-jazzy/setup.bash
./scripts/can_health.sh
```

For a camera-only check, run `ros2 launch sparklab_yam camera.launch.py`
and stop it before starting the full rig. To test local simulated arms
without cameras, use `ros2 launch sparklab_yam yam.launch.py sim:=true cameras:=false`.

**Real startup moves the arms and self-homes both grippers.** Have an operator
present and keep the work area clear. Start one rig only.

```bash
ros2 launch sparklab_yam yam.launch.py
```

The workstation opens a Zenoh router on 127.0.0.1 port 7447 and an SSH
reverse tunnel to Pi loopback port 17447. The supervisor checks CAN serials,
syncs the Pi clock if needed and starts left then right. Wait for both arms
to report rest. Ctrl-C requests parking. Let shutdown finish before restarting.
See [YAM launch options and client environment](src/sparklab_yam/README.md#starting-the-rig).

## Gaze4Collab rollout

The sibling Gaze4Collab checkout owns its rollout scripts. From a fresh
workstation terminal, check dependencies and both checkpoint configurations
without opening hardware.

```bash
cd ~/Documents/Gaze4Collab
conda activate sparklab-jazzy
G4C_PREFLIGHT_ONLY=1 ./real/rollout.sh study
```

Then choose one command. The script sources the Jazzy overlay and can start
the real rig itself. The policy starts held, after the driver's startup motion.

| Command | Use |
|---|---|
| `./real/rollout.sh gaze` | Gaze policy with Aria |
| `./real/rollout.sh hand` | Hand policy with gaze recorded |
| `NO_GLASSES=1 ./real/rollout.sh hand` | Hand policy without Aria |
| `./real/rollout.sh study P01` | Study with participant ID P01 |

Open the phone URL printed by the running collector. The server uses port
8770 and a private path. It also runs over SSH without a desktop. Keep that
link private because the page can start motion. Check the session's
`logs/collector.log` if the page is unavailable.

The Aria bridge keeps its own Humble environment. Gaze4Collab relays sensor
messages to and from Jazzy. If discovery reports `No devices found`, check
`lsusb`, `ip -brief addr` and `nmcli device status`. The glasses can enumerate
as USB while their network interface has no address. Reconnect the glasses
USB cable and verify discovery with
`/opt/miniforge/envs/project_aria/bin/aria_gen2 device list` before retrying.

## CAN and SSH recovery

Run the CAN scripts as your workstation user so SSH uses the same keys and
known hosts as the launch. The default is `i2rt@10.195.64.109`. If DHCP changes
the Pi address, set `YAM_ARM_HOST` to the new SSH target for launch and scripts.
The launch also accepts `arm_host:=user@host`. Check connectivity with
`ssh -o BatchMode=yes i2rt@10.195.64.109 hostname`.

| Interface | Adapter serial | Pi udev rule |
|---|---|---|
| `can_left` | `000C004133354B0332333837` | `70-linearbot-left.rules` |
| `can_right` | `0048001333354B0432333837` | `70-linearbot-right.rules` |
| `can_base` | `0021001833354B0432333837` | `70-can-names.rules` |

- On this unit the CAN selector points down for the Pi. The adapters use
  `gs_usb` at 1 Mbit/s. Arm power is separate from USB data.
- If a driver reports `loss communication`, treat the arm as unable to park.
  Check the E-stop, power, adapter enumeration and driver logs. Zero CAN
  error counters do not rule out missed motor deadlines.
- After shutting down all arm drivers, `./scripts/can_refresh.sh` cycles
  only the two arm links. It needs passwordless sudo for `ip` on the Pi.
  A missing adapter or USB DFU device (`0483:df11`) needs separate recovery.
- If port 7447 is busy, identify the existing session before launching again.
  The Pi supervisor also locks `~/linearbot-arms/arms.lock`.

## Pi deployment

The Pi uses an ARM64 Jazzy Python 3.12 prefix at `~/linearbot-jazzy`.
The arm runtime in `~/linearbot-arms` contains `deps/`, `i2rt/i2rt/`,
`src/sparklab_yam/sparklab_yam/` and a top-level copy of `remote_arms.py`.
The workstation sends `yam.yaml` each launch. Python and model changes require
a separate deployment. With the drivers stopped, compare copies from the
Infra root before updating the Pi.

```bash
sha256sum src/sparklab_yam/sparklab_yam/{driver,remote_arms}.py
ssh i2rt@10.195.64.109 'cd ~/linearbot-arms && sha256sum src/sparklab_yam/sparklab_yam/driver.py remote_arms.py'
```

The base and rail use the vendor's separate `~/i2rt` environment (0.0.1).
The optional [mobile configuration](src/sparklab_yam/README.md#linearbot)
uses a different camera layout and launches its own arm drivers. Base axis
signs and rail motion still need physical validation. Keep this configuration
separate from the standard study rig.
