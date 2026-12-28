#!/usr/bin/env bash
# On the robot, homed, from a terminal with its ROS env: stretch_driver (navigation mode), the gripper and head
# cameras, then the Quest teleop in front. Ctrl-C stops them all; the launches log to ~/.ros/stretch_quest/.
#
#   ~/stretch_quest_robot.sh
set -euo pipefail
LOGS=~/.ros/stretch_quest
mkdir -p "$LOGS"
pids=()
# TERM, not INT: a script's background jobs ignore SIGINT.
trap 'kill -TERM "${pids[@]}" 2>/dev/null; wait' EXIT

# Waits for one $2 message on $1, up to $3 seconds. Given the type, echo waits for the topic to appear.
wait_for() {
    echo "waiting for $1 ..."
    timeout "$3" ros2 topic echo --once --field header.stamp "$1" "$2" >/dev/null \
        || { echo "nothing on $1 after $3 s; see $LOGS/" >&2; exit 1; }
}

ros2 launch stretch_core stretch_driver.launch.py mode:=navigation >"$LOGS/driver.log" 2>&1 & pids+=($!)
ros2 launch stretch_core gripper_camera.launch.py >"$LOGS/gripper_camera.log" 2>&1 & pids+=($!)
# Started together with the gripper camera, the head cameras failed to find their device.
wait_for /cameras_gripper/right/image_raw/compressed sensor_msgs/msg/CompressedImage 60
ros2 launch stretch_core luxonis.launch.py use_center:=true use_left:=true use_right:=true \
    >"$LOGS/head_cameras.log" 2>&1 & pids+=($!)
# The teleop asks the driver for the gripper's range as it starts.
wait_for /joint_states sensor_msgs/msg/JointState 60

python3 ~/stretch_quest_teleop.py
