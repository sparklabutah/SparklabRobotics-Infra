# ABC policy bridge

The [bridge](abc_bridge/node.py) sends joint state and RGB observations to
[ABC](https://github.com/amazon-far/abc) over WebSocket. It previews actions
by default. **The YAM launch itself still homes and moves the arms.**

## Running

1. In the ABC checkout, set `ABC_CACHE` to the checkpoint directory and start
   the server. Warm it up before live control. The first fast-inference
   request can spend several minutes compiling.

   ```bash
   uv run deploy/serve_policy.py --policy.fast-inference \
     --policy.checkpoint-path="$ABC_CACHE/abc_dit_xl_200k_model.pt" --port 8000
   ```

2. Start [YAM without teleop](../sparklab_yam/README.md#starting-the-rig).
   Wait for both arms to reach rest.
3. In a [client terminal](../../README.md#client-terminal), preview a trained task.

   ```bash
   ros2 run abc_bridge bridge --ros-args -p prompt:="throw plastic bottles in bin"
   ```

4. Inspect `/abc/preview/*`. Stop the preview before repeating the command
   with `-p dry_run:=false`. **Live mode moves to the start pose over 5 s
   before waiting for Enter.** Review the first joint deltas before continuing.

The policy runs at 30 Hz. Ctrl-C requests parking in live mode. The bridge
also stops on observations older than 0.5 s, a requested joint jump above
0.5 rad or a recording failure. Parking requires responsive drivers.

| Parameter | Default | Meaning |
|---|---|---|
| `prompt` | required | must match a task the checkpoint was trained on |
| `dry_run` | `true` | publish to `/abc/preview/*` instead of moving the arms |
| `host`, `port` | `localhost`, `8000` | ABC's server |
| `record_dir` | none | record each episode to `<record_dir>/<time>_<prompt>/` (MCAP) |
| `noise_seed` | `-1` | Nonnegative seeds send fresh noise per request. The default uses zeros ([why](../../DESIGN.md#the-abc-bridge)) |
| `start_pose` | ABC's | per-arm start, 6 joints then gripper, e.g. `[0.,0.,0.,0.,0.,0.,1.]` for policies trained on our GELLO demos |

## What ABC sees and sends

| ABC | rig |
|---|---|
| `state` (14,) | left then right `joint_states`: joints 1–6, gripper |
| `images.top`, `.left`, `.right` | the `top`, `left_wrist` and `right_wrist` colour images, cropped to 4:3 and resized to 640x480 |
| `actions[:, 0:7]` | left arm (6 joints) and gripper |
| `actions[:, 7:14]` | right arm and gripper |

Use absolute joint angles in radians. Gripper opening ranges from 0 (closed) to 1 (open). Each reply holds
30 actions, of which 16 run, using ABC's real-time chunking settings.

With `record_dir`, the bag holds the joint states, the commands, and every request
and reply as sent (`/abc/obs/*`, `/abc/actions`).
