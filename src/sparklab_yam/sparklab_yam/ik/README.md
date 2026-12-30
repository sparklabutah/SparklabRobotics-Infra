# YAM inverse kinematics

[`IKSolver.solve`](solver.py) takes one damped least-squares step from the
supplied joint angles toward a `tool0` pose in the arm base frame. It returns
six angles in radians within joint limits. One step does not guarantee convergence.

Teleop calls it once per control tick. `coding_agent_sparklab.robot.ik` iterates
and checks convergence. See the constructor for damping, rotation weighting
and joint step limits. [Design](../../../../DESIGN.md#inverse-kinematics) ·
[Previous solver](../../../../archive/README.md)
