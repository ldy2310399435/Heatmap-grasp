#!/usr/bin/env bash
# RViz + MoveIt + mock controllers only. No ESTUN TCP bridge is launched.
set -e
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
WORKSPACE="$(cd -- "${SCRIPT_DIR}/.." && pwd -P)"
if [[ ! -r "${WORKSPACE}/install/setup.bash" ]]; then
    echo "Build this workspace before starting the simulator: ${WORKSPACE}" >&2
    exit 1
fi
source /opt/ros/humble/setup.bash
source "${WORKSPACE}/install/setup.bash"
# Keep the simulator separate from the project's real-robot ROS domain 51.
export ROS_DOMAIN_ID=52
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
cd "${WORKSPACE}"
exec ros2 launch s360eco_moveit demo.launch.py db:=false
