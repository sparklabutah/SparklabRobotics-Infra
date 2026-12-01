#!/usr/bin/env bash
# The Quest bridge for Stretch 4, as a Zenoh client of the robot's router: open https://<this-machine>:8443/
# in the Quest browser. From the sparklab-jazzy env with install-jazzy sourced, with cert.pem and key.pem
# from make_certs.sh. The robot's side is in lerobot_robot_sparklab's README.
#
#   STRETCH=<robot-ip> ./scripts/stretch_quest_bridge.sh
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

# As in stretch_record.sh.
export RMW_IMPLEMENTATION=rmw_zenoh_cpp UHLC_MAX_DELTA_MS=5000
export ZENOH_CONFIG_OVERRIDE="mode=\"client\";connect/endpoints=[\"tcp/${STRETCH:-10.195.64.113}:7447\"]"

exec ros2 run sparklab_quest bridge --ros-args -p certfile:="$PWD/cert.pem" -p keyfile:="$PWD/key.pem"
