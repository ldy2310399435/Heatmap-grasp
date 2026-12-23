# ESTUN S3-60 + D435i 眼在手上标定

## 安全边界

本包仅订阅：

- D435i彩色图和内参；
- TF中的 `base_link -> link_e`；
- 固定ChArUco标定板的视觉位姿。

本包没有轨迹、MoveIt Execute、夹爪、吸盘、伺服或控制柜I/O发布者。机械臂必须由现场人员使用示教器/手动低速模式移动；每次采样前必须完全停止并确认急停可用。

## 标定关系

相机固定在机械臂末端，标定板固定在工作台上：

```text
base_T_target = base_T_gripper × gripper_T_camera × camera_T_target
```

工程配置：

```text
base：    base_link
gripper： link_e（MoveIt机械臂链末端）
camera：  camera_color_optical_frame
target：  charuco_board
```

求解结果为 `link_e -> camera_color_optical_frame`。

## 标定板

默认板：

```text
ChArUco：5 × 7格
字典：DICT_5X5_1000
方格：20.0 mm
标记：15.0 mm
板面：100 × 140 mm
```

生成A4、300 DPI图片：

```bash
source /opt/ros/humble/setup.bash
source ~/ESTUN_ros_ws/install/setup.bash
export ROS_DOMAIN_ID=51
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 run estun_handeye_calibration generate_charuco_board \
  --output ~/ESTUN_ros_ws/handeye_board/charuco_5x7_20mm_A4_300dpi.png
```

打印必须选择“实际尺寸/100%”，关闭“适合页面”。打印后实测多个方格必须为 `20.0 mm`。纸张应完整粘贴在刚性、平整、哑光板上，标定过程中标定板相对机器人底座不得移动。原来的 30 mm 版本可以保留，但采集时只能使用与配置尺寸一致的 20 mm 版本。

## 构建

```bash
cd ~/ESTUN_ros_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select estun_handeye_calibration
source install/setup.bash
```

默认工作区位置为 `~/ESTUN_ros_ws`，本文命令在 WSL 中执行。所有相关终端应统一使用 `ROS_DOMAIN_ID=51`、`ROS_LOCALHOST_ONLY=0` 和 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`。迁移工作区后，将命令中的该路径替换为实际位置；采样输出位置可通过 `config/eye_in_hand.yaml` 的 `session_root` 修改。节点直接运行、launch 配置和打印板生成器的默认尺寸均为 20/15 mm。

## 安全启动顺序

### 1. 仅启动机器人状态与TF

先确认工控机状态端口只有一个客户端。终端A：

```bash
source /opt/ros/humble/setup.bash
source ~/ESTUN_ros_ws/install/setup.bash
export ROS_DOMAIN_ID=51
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 launch s360eco_moveit rsp.launch.py
```

终端B：

```bash
source /opt/ros/humble/setup.bash
source ~/ESTUN_ros_ws/install/setup.bash
export ROS_DOMAIN_ID=51
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 run s360eco_comm subscribe_joint_states_from_controller
```

这套组合不启动 `publish_sequence_to_controller`，不会向机械臂发送轨迹。检查：

```bash
ros2 topic hz /joint_states
ros2 run tf2_ros tf2_echo base_link link_e
```

必须确认关节状态持续约10 Hz，TF姿态随真实机械臂一致变化。

### 2. 启动D435i彩色流

手眼标定不需要深度，使用低带宽彩色模式：

```bash
source /opt/ros/humble/setup.bash
source ~/ESTUN_ros_ws/install/setup.bash
export ROS_DOMAIN_ID=51
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 launch realsense2_camera rs_launch.py \
  enable_color:=true \
  enable_depth:=false \
  enable_infra1:=false \
  enable_infra2:=false \
  align_depth.enable:=false \
  pointcloud.enable:=false \
  rgb_camera.color_profile:=640x480x15
```

### 3. 启动标定采集节点

```bash
source /opt/ros/humble/setup.bash
source ~/ESTUN_ros_ws/install/setup.bash
export ROS_DOMAIN_ID=51
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 launch estun_handeye_calibration eye_in_hand.launch.py
```

默认创建：

```text
~/ESTUN_ros_ws/handeye_data/session_日期_时间
```

### 4. 查看检测图

在支持图形界面的 WSL 终端运行标准 ROS 图像查看器：

```bash
source /opt/ros/humble/setup.bash
source ~/ESTUN_ros_ws/install/setup.bash
export ROS_DOMAIN_ID=51
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 run rqt_image_view rqt_image_view /estun/handeye/debug_image
```

此命令使用 `rqt_image_view` 包，不依赖历史聊天目录中的外部网页脚本。图像中的绿色 `ready` 表示本帧检测与同步 TF 有效；采样所需的静止和新鲜度检查以 `status` 服务返回的 `ready=True` 为准。

## 采样

每个姿态遵循同一顺序：

1. 使用示教器/手动模式低速移动；
2. 保持标定板完整可见，尽量占画面30%至70%；
3. 完全停止机械臂，松开手动操作；
4. 查看调试图，并确认 `status` 服务返回 `ready=True`；
5. 查询状态并采样：

```bash
ros2 service call /estun_handeye_calibration/status std_srvs/srv/Trigger "{}"
ros2 service call /estun_handeye_calibration/capture std_srvs/srv/Trigger "{}"
```

也可在状态、TF 与标定节点都已由操作员启动后，运行工作区中的单次采样脚本：

```bash
bash ~/ESTUN_ros_ws/scripts/handeye_capture_safe.sh
```

脚本默认使用自身所在工作区的 `install/setup.bash`。若源码和已构建工作区分开保存，可用 `ESTUN_WORKSPACE=/实际/已构建工作区` 覆盖路径。它会检查关节状态，必要时重启只读状态接收器，再等待 `ready=True` 并采集一个样本。

建议采集18至25个姿态，最低12个。姿态要求：

- 不只做平移，必须绕不同轴改变末端方向；
- 相邻样本至少相差约15 mm或8°；
- 覆盖画面中心、四周、近处和远处；
- 避免所有旋转轴平行；
- 每张至少12个ChArUco角点；
- 重投影误差小于1.5像素；
- 标定板全程固定。

## 求解

```bash
ros2 service call /estun_handeye_calibration/solve std_srvs/srv/Trigger "{}"
```

节点同时计算OpenCV支持的多种方法，默认选择PARK。结果保存为：

```text
handeye_result.yaml
```

默认阈值：训练样本中固定板一致性平移RMS不大于10 mm、旋转RMS不大于2°。`publish_result_tf=false`，因此即使求解成功也不会自动发布TF或影响YOLO坐标转换。

## 独立验证

求解后，不要移动标定板。将机械臂移动到未参与求解的3至5个新姿态，每次静止并显示 `ready` 后执行：

```bash
ros2 service call /estun_handeye_calibration/validate std_srvs/srv/Trigger "{}"
```

验证记录保存为 `validation.json`。只有独立验证重复通过、坐标轴方向经过人工检查后，才允许将结果写入URDF/静态TF并把视觉节点的 `publish_base_points` 改为 `true`。

## 重置当前会话样本

```bash
ros2 service call /estun_handeye_calibration/reset std_srvs/srv/Trigger "{}"
```

重置前的 `samples.json` 会先备份，不会直接丢失。

## 已知工程注意事项

- `link_e` 是MoveIt机械臂链的tip，URDF中固定在 `link6` 下；正式使用前还需核对它与真实夹爪TCP定义。
- 当前URDF没有D435i安装结构；在获得并独立验证标定结果前不要添加猜测的相机固定关节。
- 不要用 `run_s360eco_demo.launch.py` 进行第一轮采样，因为它会同时启动轨迹发送节点。
- 相机内参来自RealSense `CameraInfo`，标定板尺寸单位必须是米且打印尺寸必须准确。
- OpenCV 4.5.4与4.6之后的ChArUco板坐标轴定义存在变化；生成板、检测和求解应保持本项目当前OpenCV版本一致。
