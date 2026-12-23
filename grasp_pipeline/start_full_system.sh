#!/usr/bin/env bash
# ESTUN S3-60 Eco 完整抓取系统一键启动脚本（感知 + 规划 + 官方运控接口 + 8780 网页平台）
# 前置要求：工控机 192.168.10.10 上只运行 `sudo ./test.out`（不要开工控机 MoveIt/RViz）
set -euo pipefail

WS_DIR="${ESTUN_WS_DIR:-$HOME/ESTUN_ros_ws}"
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
YOLO_MODEL="${YOLO_MODEL:-$REPO_DIR/yoloPT(czx)/best(4).pt}"
CAM_FPS="${CAM_FPS:-6}"
GRASP_ENGINE="${GRASP_ENGINE:-graspnet}"  # graspnet | hggd

set +u
source "$WS_DIR/estun_env.sh"
set -u

PIDS=()
cleanup() {
  echo ""
  echo "正在安全关闭所有节点..."
  for pid in "${PIDS[@]}"; do
    kill "$pid" 2>/dev/null || true
  done
  wait 2>/dev/null || true
  echo "已全部退出。"
}
trap cleanup INT TERM EXIT

echo "[1/7] 启动 RealSense D435i (640x480@${CAM_FPS} FPS, 对齐深度)..."
ros2 launch realsense2_camera rs_launch.py \
  align_depth.enable:=true enable_color:=true enable_depth:=true \
  rgb_camera.color_profile:="640x480x${CAM_FPS}" \
  depth_module.depth_profile:="640x480x${CAM_FPS}" &
PIDS+=($!)
sleep 2

echo "[2/7] 启动官方关节回传节点 (192.168.10.10:11002 -> /joint_states)..."
ros2 run s360eco_comm subscribe_joint_states_from_controller &
PIDS+=($!)

echo "[3/7] 启动官方轨迹执行节点 (192.168.10.10:11000 <- /execute_trajectory)..."
ros2 run s360eco_comm publish_sequence_to_controller &
PIDS+=($!)

echo "[4/7] 启动 MoveIt 2 运动学与规划服务 (rsp + move_group)..."
ros2 launch s360eco_moveit rsp.launch.py &
PIDS+=($!)
sleep 1
ros2 launch s360eco_moveit move_group.launch.py &
PIDS+=($!)
sleep 3

echo "[5/7] 启动 YOLO RGB-D 分割节点..."
"$HOME/venvs/estun_vision/bin/python" -u -m estun_vision.yolo_rgbd_node \
  --ros-args \
  --params-file "$WS_DIR/install/estun_vision/share/estun_vision/config/vision.yaml" \
  -p "model_path:=$YOLO_MODEL" \
  -p publish_base_points:=false &
PIDS+=($!)

if [ "$GRASP_ENGINE" = "hggd" ]; then
  echo "[6/7] 启动 HGGD 热力图 6-DoF 抓取位姿推理节点..."
  "$HOME/venvs/hggd/bin/python3" -u "$REPO_DIR/grasp_pipeline/hggd_viz_node.py" &
else
  echo "[6/7] 启动 GraspNet 6-DoF 抓取位姿推理节点..."
  "$HOME/venvs/graspnet/bin/python3" -u "$REPO_DIR/grasp_pipeline/graspnet_viz_node.py" &
fi
PIDS+=($!)

echo "[7/7] 启动综合可视化与操控平台 http://127.0.0.1:8780 ..."
/usr/bin/python3 -u "$REPO_DIR/grasp_pipeline/dashboard_server.py" --host 127.0.0.1 --port 8780 &
PIDS+=($!)

echo "=================================================================="
echo "全部节点已启动！请等待 6 秒让 11002/11000 跨过工控机 sleep(5)。"
echo "  - 网页操控平台: http://127.0.0.1:8780/"
echo "  - 命令行抓取:   /usr/bin/python3 $REPO_DIR/grasp_pipeline/run_full_grasp.py [--execute]"
echo "按 Ctrl+C 一键关闭全部节点。"
echo "=================================================================="
wait
