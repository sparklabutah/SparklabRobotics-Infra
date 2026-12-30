# GELLO leader control

**Connect both arm CAN adapters locally.** This launch starts its own drivers.
Stop any YAM or LinearBot launch first. Keep hands off the leaders during
homing and shutdown. Even `sim:=true` uses physical leaders.

Install `lerobot_teleoperator_yamactiveleader` from the
[workstation setup](../../README.md#workstation-setup). Use fresh Jazzy
terminals with the same local middleware.

## Running

Choose one launch in terminal 1.

```bash
ros2 launch sparklab_gello teleop.launch.py                          # real arms
ros2 launch sparklab_gello teleop.launch.py sim:=true viewer:=true   # simulated arms
ros2 launch sparklab_gello teleop.launch.py cameras:=true            # also the cameras, to record
```

Wait for `leader homed and released` on both sides. Use terminal 2 to
enable or disable following.

```bash
ros2 service call /gello/arm std_srvs/srv/Trigger                    # both arms follow
ros2 service call /gello/disarm std_srvs/srv/Trigger                 # both stop
```

For a single leader with its driver already running, start the node in one terminal and call the service in another.

```bash
ros2 run sparklab_gello gello --ros-args -p arm:=left
ros2 service call /gello/arm std_srvs/srv/Trigger
```

## What to expect

1. **Start:** once its arm holds still, each leader moves to match it, then goes
   limp. Keep your hands off until `leader homed and released` is logged.
2. **Disarmed:** the leader gently follows its arm. You can push it by hand.
3. **`/gello/arm`:** arms both arms, or neither. It is refused, with the reason,
   if a leader joint is more than 0.15 rad from its arm, if something else is
   commanding the arm, or if `joint_states` is stale.
4. **Armed:** the leader is limp and the arm follows subject to speed limits.
5. **Fault:** a bad reading, an unplugged leader or a silent driver holds the arm
   where it is. Call `/gello/arm` again. After a USB replug, restart the node first.
6. **Ctrl-C:** the leaders fold to zero, then go limp, while the drivers park the
   arms. Keep hands off.

If the node is killed, the arm holds its last target.

To record a LeRobot dataset while you drive, see
[`lerobot_robot_sparklab`](../lerobot_robot_sparklab/README.md#recording-record_manual).

## Parameters

| Parameter | Default | Behavior |
|---|---|---|
| `arm` | `left` | `left` or `right` |
| `port` | auto | the leader's serial port, auto when only one is plugged in. The launch picks each leader by USB serial |
| `home` | `true` | match the leader to the arm at start |
| `mirror` | `true` | while disarmed, the leader follows the arm |
| `hold` | `false` | lock the leader's joints once you hold it still for 1 s. Push a joint to release |

`GuardLimits` in [guard.py](sparklab_gello/guard.py) contains speed and timeout
limits. Hardware tuning is pending.

## Leader calibration

Each leader unit has two files in `config/`:

- `yam_active_leader*_eeprom.json`: its servo calibration, read back from the
  EEPROM. This package never writes the EEPROM.
- `gello_to_yam*.yaml`: per joint, the sign and zero that map the leader to the
  YAM, plus the lever's closed and open ends. Both mappings are provisional.

A new leader unit needs its own pair of files.

## Simulation on macOS

```bash
export ROS_LOCALHOST_ONLY=1    # in every terminal
mjpython -m sparklab_yam.driver --ros-args -r __ns:=/left -r __node:=yam_driver -p sim:=true -p viewer:=true
ros2 run sparklab_gello gello --ros-args -p arm:=left
```

The MuJoCo window needs `mjpython` on macOS. Stop the GELLO node before the driver.
