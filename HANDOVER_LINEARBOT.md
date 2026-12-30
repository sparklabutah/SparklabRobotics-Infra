# LinearBot operations

Use [standard YAM startup](README.md#start-the-lab-rig) for arm control.
For the base and rail, follow [mobile startup](src/sparklab_yam/README.md#linearbot).
Use a single launch for the rig.

## LinearBot access over the lab LAN

The LinearBot Pi joins `sparklab50` over Wi-Fi. Leave the USB cameras and CAN adapters on
the robot. Run ROS commands on the workstation. Neither internet access nor
a desktop session is required to run the rig.

| From the workstation | Command |
|---|---|
| Open a shell on the Pi as `i2rt` | `ssh linearbot` |
| Check unattended SSH access | `ssh -o BatchMode=yes linearbot hostname` |
| Open the Pi desktop from a graphical terminal | `linearbot-desktop` or the **LinearBot Desktop** menu entry |
| Test desktop video from a shell without a display | `linearbot-desktop --check` |
| Check desktop services | `ssh linearbot 'systemctl --user status linearbot-desktop linearbot-view'` |
| Check the Pi power flags and CAN links from the repo root | `./scripts/can_health.sh` |

`linearbot-desktop` runs TigerVNC on the workstation and tunnels a private
Pi socket through SSH. It shows a separate virtual desktop. Run it directly,
without an `ssh` prefix. If you see `Can't open display`, open a terminal in
your graphical workstation session. Closing the viewer leaves ROS running.

SSH configuration and the desktop launcher are per Linux account. On a new
account, add the following block to `~/.ssh/config` and use that account's
own authorized SSH key. If DHCP changes the Pi address, update `HostName`
in each account. Verify the Pi host key on first login and run the unattended
check above before launching.

```sshconfig
Host linearbot
    HostName 10.195.64.109
    User i2rt
```

On a new graphical workstation account with TigerVNC Viewer installed, run
`install -Dm755 scripts/linearbot-desktop ~/.local/bin/linearbot-desktop` from
the repo root. Ensure `~/.local/bin` is on your PATH or use
`./scripts/linearbot-desktop` directly.

## Standard wiring

| Host | Connections | Processes |
|---|---|---|
| Workstation | Network link to Pi | Static TF, Quest, Zenoh router, LeRobot and study interface |
| LinearBot Pi 5 | Both CAN adapters and three passive cables on a USB 2 camera hub | YAM drivers and RGB camera publisher |
| LinearBot base | Dedicated `can_base` adapter | Separate vendor controller for the base and rail |

The [Pi profile](src/sparklab_yam/config/cameras_pi05.yaml) captures three RGB
streams at 424×240, 30 fps. Check the [camera feed](src/sparklab_cameras/README.md#wiring)
before running a policy. The [YAM supervisor](src/sparklab_yam/README.md#starting-the-rig)
manages SSH, clock sync, driver sequencing and shutdown.

## Power and USB

**The Pi logged undervoltage with all cameras and both simulated arms running.**
Voltage recovered after the test. A repeat triggered another warning. The
cause remains unresolved. The Pi input reading tells you neither battery
charge nor voltage at the far end of a camera cable.

```bash
./scripts/can_health.sh
ssh linearbot 'vcgencmd get_throttled; vcgencmd pmic_read_adc | grep EXT5V'
```

Compare the timestamps of kernel warnings before and after a load test.
Historical flags can remain set after voltage recovers. Check power delivery
and USB resets before physical operation. Stop the drivers before rewiring.
See [transport measurements](DESIGN.md#cameras).

## Gaze4Collab rollout

Stop the default launch and move all three cameras to workstation USB 3.
The sibling Gaze4Collab checkout selects
[`cameras_gaze4collab.yaml`](src/sparklab_yam/config/cameras_gaze4collab.yaml)
for the launcher and follower. Both wrists use 640×480 and the top uses
1280×720, all with aligned depth at 30 fps. From a fresh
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
known hosts as the launch. The default is `linearbot`. If DHCP changes
the Pi address, update the alias in `~/.ssh/config`. For a temporary override,
set `YAM_ARM_HOST` for launch and scripts.
The launch also accepts `arm_host:=user@host`. Check connectivity with
`ssh -o BatchMode=yes linearbot hostname`.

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
ssh linearbot 'cd ~/linearbot-arms && sha256sum src/sparklab_yam/sparklab_yam/driver.py remote_arms.py'
```

The base and rail use the vendor's separate `~/i2rt` environment (0.0.1).
The optional [mobile configuration](src/sparklab_yam/README.md#linearbot)
uses the same rig and adds an SSH forward to the vendor server. Base axis
signs and rail motion still need physical validation.

The camera interpreter is `~/linearbot-camera/camera-python`. Its copy of
`src/sparklab_cameras/sparklab_cameras/node.py` must support `jpeg_quality`.
To deploy a changed publisher with all launches stopped, run from the workstation

```bash
scp src/sparklab_cameras/sparklab_cameras/node.py linearbot:linearbot-camera/src/sparklab_cameras/sparklab_cameras/node.py
```

The launch sends the selected profile and presets every time. The workstation
waits for all three decoded streams before it starts the Pi arm supervisor.
