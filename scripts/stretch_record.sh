#!/usr/bin/env bash
# Record Stretch 4 driven by its gamepad, or by the Quest with TELEOP=stretch_quest: space starts/ends each
# episode, r discards it, q quits. From the sparklab-jazzy env with install-jazzy sourced; the robot's side is
# in lerobot_robot_sparklab's README.
#
#   STRETCH=<robot-ip> TELEOP=stretch_quest ./scripts/stretch_record.sh [extra flags for record_manual]
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

# A Zenoh client of the robot's router. The robot has no NTP; Zenoh drops messages stamped too far ahead.
export RMW_IMPLEMENTATION=rmw_zenoh_cpp UHLC_MAX_DELTA_MS=5000
export ZENOH_CONFIG_OVERRIDE="mode=\"client\";connect/endpoints=[\"tcp/${STRETCH:-10.195.64.113}:7447\"]"

exec ros2 run lerobot_robot_sparklab record_manual \
    --robot.type=stretch4 \
    --teleop.type="${TELEOP:-stretch_gamepad}" \
    --log_xr=false \
    --control_hz=30 \
    --dataset.repo_id=minhphd/stretch \
    --dataset.single_task="pick up the cup" \
    --dataset.num_episodes=100 --dataset.fps=30 \
    --dataset.streaming_encoding=true \
    --dataset.encoder_threads=2 \
    --dataset.push_to_hub=false \
    "$@"
