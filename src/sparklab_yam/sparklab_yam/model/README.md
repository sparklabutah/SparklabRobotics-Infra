# YAM-Ultra model

Imported from i2rt v1.2.4, `robot_models/arm/yam_ultra` and `robot_models/gripper/linear_4310`.

| File | Use |
|---|---|
| [kinematics.py](kinematics.py) | MuJoCo model builder, `tool0` site and startup rest pose |
| [yam_ultra.xml](yam_ultra.xml), [linear_4310.xml](linear_4310.xml) | Arm and gripper for MuJoCo |
| [yam_ultra.urdf](yam_ultra.urdf) | Combined model for Isaac |
| `assets/*.stl` | Meshes |

IK and `ee_pose` refer to `tool0` at the grasp center. Preserve the rig's
**3.0 rad upper limit for joint 3** when importing upstream changes.
Run `python -m sparklab_yam.model.kinematics` in the sourced workspace after updates.
