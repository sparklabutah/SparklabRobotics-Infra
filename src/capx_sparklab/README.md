# cap-x planning and perception

**Compatibility limits** — The [launcher](../../scripts/capx_python.sh) sources
the Humble `install/setup.bash` overlay. The Pi rig uses Jazzy and Zenoh.
Use the [Isaac twin](../sparklab_sim/README.md#the-digital-twin) for the
documented DDS workflow. The current Pi RGB profile lacks the depth required
for collision planning. The cap-x model also uses stock fingers while the
physical rig has long fin-rays. Resolve those differences before hardware use.

## Running a session

Use a separate terminal for each long-running process. In each cap-x terminal
activate `sparklab-ros`. The wrapper uses the Python 3.12 environment in
`../cap-x/.venv`. Set `CAPX` for a different checkout.

1. Start the Isaac ROS twin on domain 42. In the agent terminal set
   `export ROS_DOMAIN_ID=42`. Keep the physical rig disconnected from this graph.
2. Start the perception servers. Set the paths in both terminals.

   ```bash
   export CAPX="${CAPX:-../cap-x}"
   G="$CAPX/capx/third_party/GraspGenX"
   ./scripts/capx_python.sh $CAPX/capx/serving/launch_sam3_server.py --port 8114
   ./scripts/capx_python.sh $G/client-server/graspgenx_server.py --port 5556 \
       --config $G/ext/graspgenx_checkpoints/GraspGenXModel/release/gen/config.yaml \
       --assets_dir $G/ext/gripper_descriptions/gripper_descriptions/assets
   ```

   SAM3 requires Hugging Face access to its gated weights and an authenticated account.
3. Configure `OPENAI_API_KEY` for OpenAI or `GEMINI_KEY_FILE` for Vertex AI.
   The default key file is `~/.config/capx/gemini_key.json`. Keep it outside
   the repo with mode 600.
4. Run the agent on the twin.

   ```bash
   ROS_DOMAIN_ID=42 ./scripts/capx_python.sh -m capx_sparklab.agent --model gemini:gemini-3.8-flash
   ```

Open http://localhost:8090 for chat and cameras. `--cameras` selects views
(default `top`). `--silent` disables speech. Ctrl-C requests parking, which
can move both arms with any held object.

For Foxglove use frame `left_base`. Add URDF layers from
`/left/robot_description` and `/right/robot_description`. Enable
`/capx/perceived`, `/capx/perceived_box` and `/capx/grasps`.

## The gripper

After changing [geometry constants](capx_sparklab/robot/__init__.py), rebuild
and test the model in a cap-x terminal.

```bash
./scripts/capx_python.sh -m capx_sparklab.robot.build
./scripts/capx_python.sh -m pytest src/capx_sparklab/test
```

## The tools

| tool | on this rig |
|---|---|
| anything that moves an arm or gripper | needs `arm_id`, `"left"` or `"right"` |
| `get_state(arm_id=None)` | both arms when none is named |
| `close_gripper` | returns `{final_width, effort}`. Check the grasp with `view_cameras` |
| `handover(from_arm, to_arm, height=0.30)` | Pass a held object to the other gripper |
| `lift(arm_id)` | Back out of the grasp just reached |

cuRobo checks planned arm motion against the depth map and table. A planning
failure raises before execution. An arm that falls 0.15 rad behind its
trajectory stops and holds.

See [planning limits and gripper measurements](../../DESIGN.md#cap-x-on-the-rig).
