#!/usr/bin/env bash

# Safe one-shot hand-eye sample capture.
# This script never publishes trajectories or actuator commands.

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)" || exit 1
WORKSPACE="$(cd -- "${ESTUN_WORKSPACE:-${SCRIPT_DIR}/..}" && pwd -P)" || exit 1
STATUS_SERVICE="/estun_handeye_calibration/status"
CAPTURE_SERVICE="/estun_handeye_calibration/capture"
RECEIVER_EXE="${WORKSPACE}/install/s360eco_comm/lib/s360eco_comm/subscribe_joint_states_from_controller"

if [[ ! -r /opt/ros/humble/setup.bash || ! -r "${WORKSPACE}/install/setup.bash" ]]; then
    echo "ERROR: ROS 2 Humble or the workspace install/setup.bash is missing."
    echo "Build the workspace first, or set ESTUN_WORKSPACE to its built WSL location."
    exit 1
fi

source /opt/ros/humble/setup.bash || exit 1
source "${WORKSPACE}/install/setup.bash" || exit 1
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-51}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"

# Enable strict variable checks only after ROS setup scripts have populated
# their optional environment variables.
set -u
set -o pipefail

if ! timeout 4 ros2 service list 2>/dev/null | grep -qx "${STATUS_SERVICE}"; then
    echo "ERROR: hand-eye calibration node is not running (${STATUS_SERVICE} missing)."
    exit 1
fi

echo "[1/4] Checking the read-only robot joint-state stream..."

if timeout 3 ros2 topic echo /joint_states --once >/dev/null 2>&1; then
    echo "Joint-state stream is healthy; keeping the existing receiver."
else
    echo "Joint-state stream is stale; reconnecting TCP port 11002..."

    # Stop only stale WSL joint-state receivers. Never touch test.out or motion nodes.
    while read -r pid; do
        [ -n "${pid}" ] && kill -KILL "${pid}" 2>/dev/null || true
    done < <(pgrep -f "^${RECEIVER_EXE}($| )" || true)

    while read -r pid; do
        [ -n "${pid}" ] && kill -KILL "${pid}" 2>/dev/null || true
    done < <(pgrep -f '^/usr/bin/python3 /opt/ros/humble/bin/ros2 run s360eco_comm subscribe_joint_states_from_controller$' || true)

    sleep 1
    nohup setsid ros2 run s360eco_comm subscribe_joint_states_from_controller \
        </dev/null >/tmp/estun_joint_receiver.log 2>&1 &
fi

echo "[2/4] Waiting for fresh joint states and TF..."
if ! timeout 6 ros2 topic echo /joint_states --once >/dev/null 2>&1; then
    echo "ERROR: no fresh /joint_states. Check test.out and TCP port 11002."
    cat /tmp/estun_joint_receiver.log 2>/dev/null || true
    exit 2
fi

if ! timeout 6 ros2 topic echo /tf --once >/dev/null 2>&1; then
    echo "ERROR: no fresh /tf. robot_state_publisher is not updating."
    exit 3
fi

echo "[3/4] Waiting for synchronized, stable calibration data..."
status_output=""
for _attempt in $(seq 1 12); do
    status_output="$(timeout 5 ros2 service call \
        "${STATUS_SERVICE}" std_srvs/srv/Trigger "{}" 2>&1 || true)"
    if grep -q 'ready=True' <<<"${status_output}"; then
        echo "${status_output}"
        break
    fi
    sleep 1
done

if ! grep -q 'ready=True' <<<"${status_output}"; then
    echo "ERROR: sample is not ready; nothing was captured."
    echo "${status_output}"
    exit 4
fi

echo "[4/4] Capturing exactly one sample..."
capture_output="$(timeout 6 ros2 service call \
    "${CAPTURE_SERVICE}" std_srvs/srv/Trigger "{}" 2>&1 || true)"
echo "${capture_output}"

if ! grep -q 'success=True' <<<"${capture_output}"; then
    echo "ERROR: capture was rejected; no sample was written."
    exit 5
fi

echo "DONE: one hand-eye sample was safely captured."
