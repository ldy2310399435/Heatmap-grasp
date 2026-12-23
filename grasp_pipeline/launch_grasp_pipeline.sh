#!/usr/bin/env bash
# Print / run helper for YOLO + GraspNet -> MoveIt grasp pipeline in WSL (Ubuntu-22.04)
# Usage:
#   ./launch_grasp_pipeline.sh yolo     # Terminal 1: YOLO segmentation mask node
#   ./launch_grasp_pipeline.sh graspnet # Terminal 2: Table-removed GraspNet + Z-EFG-C50 planner
#   ./launch_grasp_pipeline.sh dryrun   # Terminal 3: MoveIt executor (PLAN-ONLY safe mode)
#   ./launch_grasp_pipeline.sh execute  # Terminal 3: MoveIt executor (REAL ROBOT LOW SPEED)

set -e
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
source "$HOME/ESTUN_ros_ws/estun_env.sh"

MODE="${1:-help}"
case "$MODE" in
  yolo)
    exec "$HOME/venvs/estun_vision/bin/python3" "${SCRIPT_DIR}/yolo_mask_node.py" "${@:2}"
    ;;
  graspnet)
    exec "$HOME/venvs/graspnet/bin/python3" "${SCRIPT_DIR}/graspnet_planner_node.py" "${@:2}"
    ;;
  dryrun)
    exec /usr/bin/python3 "${SCRIPT_DIR}/moveit_grasp_executor.py" "${@:2}"
    ;;
  execute)
    echo "[WARNING] REAL ROBOT EXECUTION ENABLED (vel=0.1, acc=0.1). Keep E-Stop in hand!"
    exec /usr/bin/python3 "${SCRIPT_DIR}/moveit_grasp_executor.py" --execute "${@:2}"
    ;;
  *)
    echo "Usage: $0 {yolo|graspnet|dryrun|execute} [extra args...]"
    exit 1
    ;;
esac
