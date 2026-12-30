# Workstation scripts

Run from the repository root. Choose the robot before opening a client.

| Target | Setup |
|---|---|
| YAM on the Pi | [Launch once](../README.md#start-the-lab-rig), then use a [Jazzy client shell](../README.md#client-terminal) |
| Stretch 4 | [Select the robot](../src/lerobot_robot_sparklab/README.md#select-the-robot-for-ros-and-recording) before using `stretch_record.sh` or `stretch_quest_bridge.sh` |
| Isaac Sim | Use [isaac_python.sh](../src/sparklab_sim/README.md) in a clean shell |
| cap-x | [capx_python.sh](../src/capx_sparklab/README.md) loads the legacy Humble overlay |

## LinearBot utilities

| Command | Effect |
|---|---|
| `./scripts/linearbot-desktop --check` | Test a desktop frame over SSH. Omit `--check` for a graphical viewer. |
| `./scripts/can_health.sh` | Read CAN, USB and Pi power diagnostics |
| `./scripts/can_refresh.sh` | Cycle only the two arm links after driver shutdown |
| `source scripts/yam_client.bash` | Select the workstation Zenoh router at `127.0.0.1:7447` |

Run as your workstation user. The SSH target defaults to `linearbot`.
Override with `YAM_ARM_HOST=user@host`. Both CAN scripts accept `--local`.
Refresh requires passwordless `ip` privileges on the target. See
[CAN recovery](../HANDOVER_LINEARBOT.md#can-and-ssh-recovery).

## Record a dataset

Start YAM **without** `teleop:=true`. Both scripts supply Quest control.

| Script | Episode controls |
|---|---|
| `./scripts/record_manual.sh` | Space or B/Y toggles capture, `r` discards, `q` quits. Accepts extra recorder flags. |
| `./scripts/record.sh` | Fixed duration. Edit the dataset and task in the script before running. |

Review the output dataset ID before recording. See
[fields, gaze and GELLO](../src/lerobot_robot_sparklab/README.md#recording-record_manual).

## Run a policy

Start the rig without direct teleop. Set `FINETUNED_PATH` to the directory
containing the trained MolmoAct2 `config.json` and weights. The fallback
`../SparkRobot/MolmoAct2/lerobot_training/last/pretrained_model` was missing
on the lab workstation at the last check. Confirm the task and checkpoint
before live operation.

```bash
export FINETUNED_PATH=/path/to/pretrained_model
./scripts/rollout.sh --dry-run
```

A dry run checks topic discovery and prints the command. It does not load
or validate weights. Gaze4Collab has [separate checkpoints and startup](../HANDOVER_LINEARBOT.md#gaze4collab-rollout).

**Choose one run mode.** These commands target hardware. A live task or
resume can start motion. Extra flags such as `--duration=120` pass through.

| Command | Behavior |
|---|---|
| `./scripts/rollout.sh` | Run the fine-tuned checkpoint |
| `./scripts/rollout.sh --policy=stock` | Load the stock checkpoint |
| `./scripts/rollout.sh --policy=stock-typed` | Specify stock policy parameters explicitly |
| `./scripts/rollout.sh --mode=live --start-held=true` | Wait for a task or resume via [ROS](../src/lerobot_robot_sparklab/lerobot_robot_sparklab/rollout/README.md) or the [harness](../src/lerobot_robot_sparklab/lerobot_robot_sparklab/harness/README.md) |
| `./scripts/rollout.sh --mode=dagger` | Record corrections with Quest takeover |

If the log reports `loop running slower than target`, try `--no-foxglove`.

### Isaac policy server

Follow [Isaac conversion and startup](../src/sparklab_sim/README.md#the-policy-server).
Use `--robot=sim` in the rollout terminal. Omitting it selects hardware.

## Diagnose a rollout

Set `FINETUNED_PATH` as above and `OTHER_CHECKPOINT` to a second model for
the noise comparison. Run one analysis job at a time. A model (~13 GB),
Isaac (~4 GB) and an analysis job (~13–27 GB) can exceed 32 GB of GPU memory.

```bash
# Compare predicted actions with human demonstrations.
python scripts/analysis/validate_policy_pipeline.py --checkpoint "$FINETUNED_PATH"

# Test instructions about visible objects.
python scripts/analysis/lang_probe.py --checkpoint "$FINETUNED_PATH" --in-scene

# Compare action noise across checkpoints.
python scripts/analysis/compare_action_noise.py --checkpoints "$FINETUNED_PATH" "$OTHER_CHECKPOINT" --episodes 0 5 12 --frames 2

# Inspect early moves toward rest.
python scripts/analysis/inspect_policy_chunks.py --checkpoint "$FINETUNED_PATH" --episode 5

# Compare rendered and real inputs with the Isaac server running.
python scripts/analysis/compare_real_vs_sim_images.py --checkpoint "$FINETUNED_PATH" --port 8081
```

`scripts/analysis/profile_rollout.py` times each stage. It accepts
`lerobot-rollout` flags plus `--ticks`.

## Make the headset certificate

Run `./scripts/make_certs.sh` once for all local IP addresses or
`./scripts/make_certs.sh 10.195.64.140` for the lab LAN only.
The launch reads `cert.pem` and `key.pem` from the repo root. Verify and
accept the new certificate on the headset after regeneration.
