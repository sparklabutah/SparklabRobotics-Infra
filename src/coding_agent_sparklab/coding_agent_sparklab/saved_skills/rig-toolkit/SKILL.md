---
name: rig-toolkit
description: Shared frame transforms, IK, guarded motion, wrist depth and grasp verification for the YAM skills.
---

# rig-toolkit

Import the helpers from a sibling skill script.

```python
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "rig-toolkit" / "scripts"))
from skill_core import *          # brings in all of lib too
from grasp_lib import localise, grasp_R
```

| Task | Module and helpers |
|---|---|
| Rotate and transform | `lib.py` — `quat_to_R`, `R_to_quat`, `topdown_R`, `wrap_close_yaw`, `T_from`, `left_to_right`, `right_to_left` |
| Plan and move | `lib.py` — `tool0_for_tips`, `solve`, `path_min_z`, `move`, `cart_line`, `grip` |
| Read wrist depth | `lib.py` — `wrist_T`, `wrist_cloud`, `project_to_wrist` |
| Track fingertips | `skill_core.py` — `stamp`, `tips_of`, `tips_now`, `fast_move`, `fast_line` |
| Select and check a grasp | `grasp_lib.py` — `localise` and `grasp_R`. `skill_core.py` — `grasp_point`, `held_zone_check` and `held_check`. |

`move` rejects paths below `min_tip_z`. `cart_line` uses 1 cm steps. Prefer
`fast_move` and `fast_line` to reduce settling delays. `REST` is the skills'
bent-arm pose. Verify `TABLE_Z` from wrist depth. `T_L_R` maps right-base
points into the left base frame.

## Measured on the rig

These measurements used the long fin-ray fingers on 2026-11-10.

- Every `command()` costs about 2 s of settling, so `fast_move` and `fast_line`
  use as few commands as the path allows.
- Joints 2 and 3 can trip `command()`'s lag check when lifting an extended arm,
  and when breaking away from park. `fast_move` takes one 0.12 rad step out of
  park first, and finishes a tripped leg in 0.12 rad steps. A second trip raises an error and may indicate an obstruction.
- `held_zone_check` counted 6318 and 11341 depth pixels beside the fingertips
  while holding, 0 and 199 with the gripper empty. It reports a hold at 1000 pixels
  or more, or when the gripper stops between 0.1 and 0.9.
