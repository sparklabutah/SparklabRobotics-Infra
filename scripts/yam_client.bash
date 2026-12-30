# Source in a Jazzy workstation shell for clients of the Pi launch.
# When sourced automatically, leave local simulation and explicit transports alone.
if [[ ${1:-} == --auto ]]; then
    [[ ${ROS_DISTRO:-} == jazzy && -z ${RMW_IMPLEMENTATION:-} ]] || return 0
    (exec 3<>/dev/tcp/127.0.0.1/7447) 2>/dev/null || return 0
fi
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/127.0.0.1:7447"]'
