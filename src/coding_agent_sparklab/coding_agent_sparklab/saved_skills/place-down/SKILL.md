---
name: place-down
description: Lower a held object vertically, release it and return the arm to the toolkit rest pose.
---

# place-down

Position the held object over its destination with ample clearance first.
The script keeps the current XY position and orientation during descent.

```text
python <skill-dir>/scripts/place_down.py ARM TABLE_Z [H_PLACE] [H_CLEAR]
```

Use the agent interpreter in the session directory. Supply `left` or `right`
and the measured `table z` from the pick in that arm's base frame. All
heights use meters. The fingertips descend to `TABLE_Z + H_PLACE` (default
0.02 m above the table). The gripper opens, rises to `TABLE_Z + H_CLEAR`
(default 0.085 m above the table) and moves to toolkit `REST`.

Check `place_down_top.png` in the working directory after the move.
