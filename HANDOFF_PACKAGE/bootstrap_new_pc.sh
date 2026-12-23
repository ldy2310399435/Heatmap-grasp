#!/usr/bin/env bash
# ESTUN S3-60 Eco 新电脑一键引导脚本（Ubuntu 22.04 / WSL2 + ROS 2 Humble）
# 用法: chmod +x bootstrap_new_pc.sh && ./bootstrap_new_pc.sh
set -euo pipefail

WS_DIR="${ESTUN_WS_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
echo "=== [1/5] 工作区路径: $WS_DIR ==="

# 1. 生成统一的 ROS 2 环境脚本 estun_env.sh
cat > "$WS_DIR/estun_env.sh" <<EOF
#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
if [ -f "$WS_DIR/install/setup.bash" ]; then
  source "$WS_DIR/install/setup.bash"
fi
export ROS_DOMAIN_ID=51
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
EOF
chmod +x "$WS_DIR/estun_env.sh"
echo "已生成 $WS_DIR/estun_env.sh"

# 2. 检查基础依赖（ROS 2 Humble / MoveIt / RealSense / CycloneDDS / CUDA）
echo "=== [2/5] 检查基础环境 ==="
if [ ! -f /opt/ros/humble/setup.bash ]; then
  echo "[ERROR] 未找到 /opt/ros/humble/setup.bash，请先安装 ROS 2 Humble！"
  exit 1
fi
command -v nvidia-smi >/dev/null && nvidia-smi --query-gpu=name,driver_version,memory.total --format=csv,noheader || echo "[WARN] 未检测到 nvidia-smi"
command -v nvcc >/dev/null && nvcc --version | tail -n 1 || echo "[WARN] 未检测到 nvcc（安装 cuRobo/GraspNet CUDA 扩展需要 CUDA toolkit）"

# 3. 检查与工控机 192.168.10.10 连通性
echo "=== [3/5] 检查工控机 192.168.10.10 网络 ==="
if ping -c 2 -W 1 192.168.10.10 >/dev/null 2>&1; then
  echo "[OK] 工控机 192.168.10.10 网络畅通"
else
  echo "[WARN] 暂未 ping 通 192.168.10.10（请确认网线插在工控机 enp1s0，且本机有线 IP 设为 192.168.10.20/24）"
fi

# 4. 确保辅助目录带 COLCON_IGNORE，避免 colcon 误扫
for d in ESTUN_control Graspnet grasp_pipeline tcp_calibration HANDOFF_PACKAGE; do
  if [ -d "$WS_DIR/$d" ] && [ ! -f "$WS_DIR/$d/COLCON_IGNORE" ]; then
    touch "$WS_DIR/$d/COLCON_IGNORE"
  fi
done

# 5. 编译 ROS 2 工作区
echo "=== [4/5] 编译 ROS 2 工作区 (colcon build) ==="
set +u
source /opt/ros/humble/setup.bash
set -u
cd "$WS_DIR"
colcon build --symlink-install --packages-select \
  s360eco_description s360eco_moveit s360eco_comm estun_vision

echo "=== [5/5] 验证核心几何单元测试 ==="
python3 -m unittest discover -s "$WS_DIR/grasp_pipeline" -p "test_*.py" -v || true

cat <<'NEXT_STEPS'

========================================================================
基础 ROS 2 工作区已就绪！接下来按需创建独立 Python 虚拟环境：

1) YOLO 视觉环境 (~/venvs/estun_vision):
   python3 -m venv ~/venvs/estun_vision --system-site-packages
   ~/venvs/estun_vision/bin/pip install torch torchvision --index-url https://download.pytorch.org/whl/cu121
   ~/venvs/estun_vision/bin/pip install ultralytics opencv-python pyyaml

2) GraspNet 环境 (~/venvs/graspnet):
   参考 Graspnet/WSL_GRASPNET_ENVIRONMENT.md 安装 torch + open3d + graspnetAPI + pointnet2/knn

3) NVIDIA cuRobo 环境 (~/venvs/curobo，下阶段核心规划器):
   python3 -m venv ~/venvs/curobo
   ~/venvs/curobo/bin/pip install torch==2.1.2 torchvision==0.16.2 --index-url https://download.pytorch.org/whl/cu121
   git clone https://github.com/NVlabs/curobo.git ~/third_party/curobo
   cd ~/third_party/curobo && ~/venvs/curobo/bin/pip install -e . --no-build-isolation

启动运行顺序（工控机只跑 sudo ./test.out，不要开工控机 MoveIt）：
  终端1: source ~/ESTUN_ros_ws/estun_env.sh && ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true rgb_camera.color_profile:=640x480x6 depth_module.depth_profile:=640x480x6
  终端2: source ~/ESTUN_ros_ws/estun_env.sh && ros2 run s360eco_comm subscribe_joint_states_from_controller
  终端3: source ~/ESTUN_ros_ws/estun_env.sh && ros2 run s360eco_comm publish_sequence_to_controller
  终端4: source ~/ESTUN_ros_ws/estun_env.sh && ros2 launch s360eco_moveit rsp.launch.py & sleep 1 && ros2 launch s360eco_moveit move_group.launch.py
  终端5: source ~/ESTUN_ros_ws/estun_env.sh && ~/venvs/estun_vision/bin/python -u -m estun_vision.yolo_rgbd_node --ros-args --params-file ~/ESTUN_ros_ws/install/estun_vision/share/estun_vision/config/vision.yaml -p "model_path:=$WS_DIR/yoloPT(czx)/best(4).pt" -p publish_base_points:=false
  终端6: source ~/ESTUN_ros_ws/estun_env.sh && ~/venvs/graspnet/bin/python3 -u "$WS_DIR/grasp_pipeline/graspnet_viz_node.py"
  终端7: source ~/ESTUN_ros_ws/estun_env.sh && /usr/bin/python3 -u "$WS_DIR/grasp_pipeline/dashboard_server.py" --host 127.0.0.1 --port 8780
========================================================================
NEXT_STEPS
