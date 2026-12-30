# Live policy control

[Setup and checkpoint selection](../../../../scripts/README.md#run-a-policy)
apply to both YAM and Isaac. Use one client terminal for the policy and
another on the same ROS graph for status and commands.

```bash
./scripts/rollout.sh --mode=live --start-held=true
```

The default starts unheld. Starting held prevents policy steps until a task
or resume arrives. Hardware startup and parking can still move the arms.

```bash
ros2 topic echo /rollout/status
```

Use the [harness](../harness/README.md) or send a command from another
terminal. **A task can move the arms immediately.** Reset also moves them.

```bash
ros2 topic pub --once /rollout/task std_msgs/msg/String "{data: 'pick up the scissors'}"
ros2 service call /rollout/reset std_srvs/srv/Trigger
```

## ROS interface

All services use `std_srvs/srv/Trigger`. A response acknowledges the request.
Check status for completion between policy ticks.

| Name | Interface | Effect |
|---|---|---|
| `/rollout/task` | String input | Replace the task and drop queued actions |
| `/rollout/reset` | service | send the arms home, clear queued actions, wait for a new task |
| `/rollout/home` | service | send the arms home and wait |
| `/rollout/park` | service | park the arms and wait |
| `/rollout/pause`, `/rollout/resume` | service | stop / continue stepping the policy |
| `/rollout/quit` | service | end the rollout |
| `/rollout/status` | String output | 2 Hz JSON with task, paused, held, ticks, resets, cameras |
| `/rollout/state`, `/rollout/images/<cam>/compressed` | topic out | what the policy was shown |

Reset, home and park hold until the next task or resume. Home defaults to
a 5 s move. Set `--home-duration` and `--home` to override it. `--publish-every`
controls how often the policy input is published.
