# Retired YAM solver

`decoupled_ik.py` contains the former `DecoupledIKSolver`. It solves position
with joints 1–3 and orientation with 4–6. The active stack uses the
[current solver](../src/sparklab_yam/sparklab_yam/ik/README.md).

For a historical comparison, source the workspace and run
`python archive/decoupled_ik.py` from the repository root.
See [solver tradeoffs](../DESIGN.md#inverse-kinematics).
