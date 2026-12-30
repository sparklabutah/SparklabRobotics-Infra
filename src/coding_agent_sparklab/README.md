# Coding agent for the YAM arms

[ui.py](coding_agent_sparklab/ui.py) serves chat, camera views and command
output. Claude Code or Antigravity writes Python against the
[robot API](coding_agent_sparklab/robot.py). A script can move both arms.
Keep a human operator present and use no other controller.

## Running

1. Sign in to `claude` or `agy` and confirm it is on `PATH`.
2. Start [YAM without teleop](../sparklab_yam/README.md#starting-the-rig).
   **Table perception and picking require aligned depth.** Use the
   [workstation RGB-D profile](../sparklab_yam/config/README.md#gaze4collab-rgb-d-profile)
   for these skills. The default Pi rig supplies RGB only.
3. In a [client terminal](../../README.md#client-terminal), run
   `ros2 run coding_agent_sparklab ui`. Open http://localhost:8090.

For a different port or directory, run
`ros2 run coding_agent_sparklab ui --port 8091 --workdir ~/robot_scripts`.
The default directory is a new session under `~/.local/share/coding_agent_sparklab/`.
For laptop access, use `ssh -L 8090:localhost:8090 <workstation>`.

Each backend has its own chat history. Expand a command to inspect output.
**Stop** terminates both agent process trees and requests parking. Parking
can move both arms and depends on working drivers. Check measured joints
before resuming. The UI stop does not replace the E-stop.

## Permissions

Limit writes to the session and saved skills. Allow only the selected
Python interpreter for script execution. The Antigravity integration is
untested. Its CLI reads `~/.gemini/antigravity-cli/settings.json`. Substitute
the path from `python -c "import sys; print(sys.executable)"` in this example.

```json
{"permissions":{"allow":["command(/opt/miniforge/envs/sparklab-jazzy/bin/python)"]}}
```

## Saved skills

The [prompt](coding_agent_sparklab/prompt.md) includes each skill's name and
description at session start. Keep scripts and their `SKILL.md` together.

| Skill | Use |
|---|---|
| [rig-toolkit](coding_agent_sparklab/saved_skills/rig-toolkit/SKILL.md) | Frames, motion helpers and grasp checks |
| [perceive-table](coding_agent_sparklab/saved_skills/perceive-table/SKILL.md) | Estimate object positions in the left base frame |
| [pick](coding_agent_sparklab/saved_skills/pick/SKILL.md) | Refine the position, grasp and lift |
| [place-down](coding_agent_sparklab/saved_skills/place-down/SKILL.md) | Release directly below the current gripper |

## The robot API

```python
from coding_agent_sparklab.robot import (get_joint_angles, get_ee_pose, fk, ik, command, get_image,
                                         get_depth, get_intrinsics, EXTRINSICS, FINGERTIPS)
```

| function | returns |
|---|---|
| `get_joint_angles(arm)` | joints 1–6 (rad) and the gripper (1 open .. 0 closed) |
| `get_ee_pose(arm)` | tool0 position `(3,)` and quaternion wxyz `(4,)` |
| `fk(joint_angles)` | tool0 pose for joints 1–6 |
| `ik(position, quat_wxyz, seed=None)` | joints 1–6, or `ValueError` if unreachable |
| `command(arm, joint_angles)` | moves the arm (and gripper, if a 7th value is given) at ≤ 0.4 rad/s and returns the measured state |
| `get_image(camera)` | a fresh colour frame, `(H, W, 3)` uint8 RGB |
| `get_depth(camera)` | a fresh depth frame in m, aligned with `get_image` |
| `get_intrinsics(camera)` | `K` and distortion coefficients |
| `EXTRINSICS` | `{(parent, child): 4x4}` from `sparklab_yam/config/extrinsics.yaml` |
| `FINGERTIPS` | 0.075 m from `tool0` to the fin-ray tips |

- `arm` is `"left"` or `"right"`. Poses are in that arm's base frame (x forward,
  y left, z up). `camera` is `"top"`, `"left_wrist"` or `"right_wrist"`.
- `command` stops and holds the arm if it falls 0.15 rad behind.
- Joint reads reject states older than 0.5 s. Check measured position after a move.
