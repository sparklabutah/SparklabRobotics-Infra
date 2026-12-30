---
name: perceive-table
description: Locate tabletop objects in the left arm base frame using top RGB and depth. No motion.
---

# perceive-table

Run `python <skill-dir>/scripts/perceive.py` from the session directory
with the agent interpreter. Inspect the numbered overlay before picking.

| Output | Content |
|---|---|
| `objects.json` | `plane` stores `[a,b,c]` for `z = ax + by + c`. `objs` holds one record per detection. |
| `top_seg.png` | Outlines and IDs on the top image |
| `top_height.png` | Height from 0 to 5 cm mapped from black to white |

Each detection includes `id`, pixel `px`, center `c`, long-axis unit vector
`axis`, `len`, `wid` and height `top`. Positions and sizes use meters.
The script prints the plane and a summary for each object.

Search bounds are X 0.12–0.75 m and Y −0.80–0.25 m. The arm mask removes
X below 0.30 m. Light gray objects need 6 mm of height. Dark or colored
objects in the upper half can survive depth gaps.

Convert right-arm targets with `left_to_right`. Refine each estimate with
`localise` and wrist depth before grasping.
