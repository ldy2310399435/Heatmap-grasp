# `estun_vision`

这是比赛视觉第一阶段：YOLOv8-seg 分割 + RealSense D435i 对齐深度 + 相机坐标反投影。

该节点只发布识别结果和 3D 点，不会访问轨迹、夹爪、吸盘或伺服接口。

## 当前默认模型

默认权重：

```text
yoloPT(czx)/best(4).pt
```

按用户指定使用该权重。节点从当前目录或源码/安装目录的上级查找此相对路径，因此移动工作区不需要修改用户名或盘符。构建时保留工作区根目录下的 `yoloPT(czx)` 文件夹；模型不会复制到 ROS 安装目录。

已通过离线读取 checkpoint 元数据确认其任务为 `segment`；类别以权重中的 `names` 为准，启动后会打印。旧四类模型说明不再适用。本次未运行推理，也未验证识别精度。

如果源码与权重分别放在 WSL 和 Windows，显式指定实际文件位置（包含括号时保留引号）：

```bash
ros2 launch estun_vision vision.launch.py \
  'model_path:=/mnt/c/Users/Lenovo/Desktop/ESTUN_ros_ws/yoloPT(czx)/best(4).pt'
```

缺失权重会直接报出本地查找路径，不会自动下载或切换其他模型。

## 安装依赖（WSL 视觉环境）

在 ROS 环境之外建立独立 Python 虚拟环境，安装与你的 CUDA/PyTorch 匹配的版本：

```bash
python3 -m venv ~/venvs/estun_vision
source ~/venvs/estun_vision/bin/activate
python -m pip install -U pip
python -m pip install ultralytics opencv-python numpy
```

如果使用 ROS 的系统 Python，需要确保 `ultralytics` 对当前 ROS Python 可见；不要在尚未测试的环境中直接连接实体机械臂。

## 构建

```bash
cd ~/ESTUN_ros_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select estun_vision
source install/setup.bash
```

## 启动

先启动相机，再启动视觉节点：

```bash
ros2 launch realsense2_camera rs_launch.py \
  align_depth.enable:=true \
  enable_color:=true \
  enable_depth:=true \
  rgb_camera.color_profile:=640x480x30 \
  depth_module.depth_profile:=640x480x30

ros2 launch estun_vision vision.launch.py
```

也可以让本 launch 同时启动相机：

```bash
ros2 launch estun_vision vision.launch.py start_camera:=true
```

## 验证话题

```bash
ros2 topic echo /estun/vision/detections
ros2 topic echo /estun/vision/target_points_camera
ros2 run rqt_image_view rqt_image_view /estun/vision/debug_image
```

第一阶段保持 `publish_base_points:=false`。只有相机 TF 和手眼标定完成后，才打开：

```bash
ros2 launch estun_vision vision.launch.py publish_base_points:=true
```

此时仍然只发布坐标，不会触发 MoveIt 运动。下一阶段再将检测消息替换为正式的自定义接口，并接入 GraspNet。
