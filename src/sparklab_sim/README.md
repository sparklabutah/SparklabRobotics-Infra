# Isaac Sim

Use [isaac_python.sh](../../scripts/isaac_python.sh) from the repository root
in a fresh shell. It selects Isaac Sim 5.1 and bundled Humble libraries.
The default `ISAAC_ENV` is `~/.conda/envs/behavior`. Set it to the environment
directory if yours differs. Isaac is excluded from colcon.

| Interface | Client | Connection |
|---|---|---|
| [twin.py](twin.py) | ROS tools and agents | DDS, domain 42 by default |
| [policy_server.py](policy_server.py) | LeRobot `yam_ultra_sim` | HTTP on port 8081 |

## The digital twin

```bash
./scripts/isaac_python.sh -m sparklab_sim.convert --twin
./scripts/isaac_python.sh -m sparklab_sim.twin
```

Repeat conversion after rebuilding the cap-x model. Use `--gui` to open
a window and `--domain N` to change domains. Set the same `ROS_DOMAIN_ID`
in every DDS client. Keep simulation separate from the live robot graph.
For cap-x, follow its [environment setup](../capx_sparklab/README.md#running-a-session)
and run `ROS_DOMAIN_ID=42 ./scripts/capx_python.sh -m capx_sparklab.agent`.

The twin publishes joint states, poses, camera streams at 8 Hz and TF.
It supports `/<arm>/park` and rejects `zero_gravity`. Reserve `twin/<prop>`
ground truth for scoring. Controllers must use sensor observations.

The model uses the stock gripper. `twin_scene.DEFAULT_PROPS` lists the
BEHAVIOR-1K assets. Override `~/BEHAVIOR-1K` with `BEHAVIOR_1K`.

## The policy server

```bash
./scripts/isaac_python.sh -m sparklab_sim.convert
./scripts/isaac_python.sh -m sparklab_sim.policy_server --port 8081 --physics
```

In a separate LeRobot terminal run `./scripts/rollout.sh --robot=sim --policy=stock`.
Use physics for contact and grasping. The server parks after 45 s idle.
It was developed on Isaac 6.0. Compatibility with 5.1 remains unverified.

For live editing, run `./scripts/isaac_python.sh -m sparklab_sim.live`,
open http://127.0.0.1:8080/ and edit `src/sparklab_yam/sparklab_yam/sim/scene.usda`.

## Notebooks

Run `./scripts/install_isaac_kernel.sh` once, then in VS Code pick **Select Kernel →
Jupyter Kernel → SparkLab Isaac Sim**. Create `SimulationApp` before importing
anything from `omni.*` or `isaacsim.*`, and `print(..., flush=True)`.
