# ESTUN 机械臂项目工作记忆

更新日期：2026-11-06（Asia/Shanghai）

当前路径与模型选择以第23节为准，IoU平台见第24节；前面的部署、测试与模型记录保留作历史参考。

## 1. 项目目标与最终部署架构

目标是在 Windows 笔记本的 WSL2 中运行 ROS 2 Humble、MoveIt、RViz 和视觉算法，通过以太网连接工控机；工控机只负责 `test.out`、EtherCAT 实时控制和机械臂/末端 I/O。

```text
Windows 11
└─ WSL2 Ubuntu 22.04
   ├─ ROS 2 Humble
   ├─ MoveIt / RViz
   ├─ RealSense D435i
   └─ ESTUN_ros_ws
          │ TCP 192.168.10.10
          ▼
工控机 Ubuntu
└─ ESTUN_control/test.out
   └─ EtherCAT → 机械臂伺服与末端 I/O
```

重要结论：WSL 可以使用 CPU 做上层规划，不需要双系统；1 kHz EtherCAT 等硬实时任务必须继续运行在工控机原生 Linux 中。

## 2. 网络状态

- Windows 有线网卡：`192.168.10.20/24`
- 工控机：`192.168.10.10/24`
- 工控机网口：`enp1s0`
- Windows 到工控机 ping：0% 丢包，约 1-3 ms
- WSL 到工控机 ping：0% 丢包，约 2 ms
- 工控机 `test.out` 使用的 TCP 端口：
  - `11000`：机械臂轨迹
  - `11002`：机械臂关节状态
  - `11004`：夹爪数字输出
  - `11005`：其他末端/控制柜 I/O
- 工控机 UFW：不活动

WSL 出现“localhost 代理未镜像到 WSL，NAT 模式不支持 localhost 代理”的提示。它未影响机械臂 TCP、ROS 安装或相机使用，可以暂时忽略。

## 3. WSL 与 ROS 环境

- WSL 发行版：`Ubuntu-22.04`
- WSL 用户：`lenovo`
- WSL 数据盘：`D:\WSL\Ubuntu-22.04\ext4.vhdx`
- 系统：Ubuntu 22.04 WSL2（项目所需 ROS 2 Humble 环境）
- 资源：32 CPU、约 15 GiB 内存、4 GiB swap
- ROS 2 Humble Desktop：已安装
- MoveIt、CycloneDDS、ros2_control、RealSense2、rosdep、colcon：已安装
- WSL 工作空间：`/home/lenovo/ESTUN_ros_ws`
- 环境脚本：`/home/lenovo/ESTUN_ros_ws/estun_env.sh`
- 环境变量：
  - `ROS_DOMAIN_ID=51`
  - `ROS_LOCALHOST_ONLY=0`
  - `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`

每个 WSL 终端都应先执行（不要输入反斜杠）：

```bash
source ~/ESTUN_ros_ws/estun_env.sh
```

错误写法：

```bash
source \~/ESTUN\_ros\_ws/estun\_env.sh
```

Windows PowerShell 进入 WSL：

```powershell
wsl -d Ubuntu-22.04
```

## 4. 工作空间与构建状态

Windows 源码副本：`C:\Users\Lenovo\Desktop\ESTUN_ros_ws`

主要目录：

```text
ESTUN_ros_ws/
├─ ESTUN_control/                     工控机底层源码和 test.out 副本
├─ src/s360eco_comm/                  TCP轨迹/状态/I/O通信
├─ src/s360eco_description/           URDF与网格
├─ src/s360eco_moveit/                MoveIt配置和启动文件
├─ src/estun_moveit_control/           键盘/任务控制程序
├─ src/yellow_block_detector/          RealSense黄色物块检测
├─ build/
├─ install/
└─ log/
```

已修复的 `package.xml` 依赖名称：

- `sensor_msgs.msg` → `sensor_msgs`
- `moveit_msgs.msg` → `moveit_msgs`
- `control_msgs.msg` → `control_msgs`
- `trajectory_msgs.msg` → `trajectory_msgs`
- `robots_state_publisher` → `robot_state_publisher`

代码中的工控机目标地址已经设为 `192.168.10.10`。

工作空间已成功构建 7 个包：

- `s360eco_description`
- `comm_test`
- `estun_moveit_control`
- `s360eco_comm`
- `s360eco_moveit`
- `yellow_block_detector`
- `estun_vision`

构建命令：

```bash
cd ~/ESTUN_ros_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --parallel-workers 4
```

`warehouse_ros_mongo` 为可选功能，当前启动参数默认 `db=False`，不影响使用。

## 5. 工控机底层控制

工控机用户/提示符示例：`seuauto@seuauto-NODKA-PC`

工控机原始目录结构中，底层通常位于：

```text
~/1009/ESTUN_control
```

启动顺序：

```bash
cd ~/1009/ESTUN_control
sudo /etc/init.d/ethercat start
sudo ./test.out
```

严禁同时运行两个 `test.out`。若出现：

```text
Failed to reserve master: Device or resource busy
```

表示另一个程序已占用 EtherCAT master。先按 `Ctrl+C` 结束刚启动失败的实例，再检查：

```bash
pgrep -af test.out
sudo ss -lntp | grep -E ':11000|:11002|:11004|:11005'
```

如果已有一个 `test.out` 且四个端口均监听，就继续使用它，不要再启动。不要盲目使用 `kill -9`；停止现有底层前必须先确保实体机械臂停止、退出自动运行并关闭伺服。

## 6. WSL 上层真实机启动

工控机只运行 `test.out`；ROS/MoveIt/RViz 在 WSL 运行。

WSL 启动真实机上层：

```bash
source ~/ESTUN_ros_ws/estun_env.sh
ros2 launch s360eco_moveit run_s360eco_demo.launch.py
```

纯仿真启动：

```bash
source ~/ESTUN_ros_ws/estun_env.sh
ros2 launch s360eco_moveit demo.launch.py
```

区别：

- `demo.launch.py`：纯仿真，不应向实体机械臂发送轨迹
- `run_s360eco_demo.launch.py`：启动 TCP 状态接收和真实轨迹/I/O发送，可能驱动实体机械臂

真实机启动后，第二个 WSL 终端检查：

```bash
source ~/ESTUN_ros_ws/estun_env.sh
ros2 node list
ros2 topic info /float_input
```

正常应存在 `/publish_sequence`，且 `/float_input` 的 `Subscription count` 至少为 1。

## 7. 机械臂与 MoveIt 使用状态

- RViz/MoveIt 界面已成功启动并显示机器人模型。
- `Global Status: Ok` 只表示 ROS/RViz数据正常，不代表实体机械臂安全。
- `Planning Group=manipulator`：六轴机械臂
- `Planning Group=gripper`：夹爪模型
- `Plan`：只规划和预览
- `Execute`、`Plan & Execute`：真实机启动模式下可能直接发送实体轨迹
- RViz `Stop` 不是安全急停，当前底层停止链路不完整。
- 规划动画重复播放时，在 `Displays → MotionPlanning → Planned Path` 中关闭 `Loop Animation`。
- 下一次规划起点使用 `Start State=<current>`；不要把每次当前位置称为或修改成机械零点。

只读状态测试成功：

```bash
ros2 run s360eco_comm subscribe_joint_states_from_controller
```

示教点保存示例：

```bash
mkdir -p ~/ESTUN_ros_ws/teach_points
ros2 topic echo /joint_states --once > ~/ESTUN_ros_ws/teach_points/P001.yaml
```

## 8. 夹爪状态

夹爪型号：Z-EFG-C50。

手册主要参数：

- 供电：DC 24V ±10%
- 额定电流：0.8 A；峰值：2 A
- 通信：RS485 / Modbus RTU 或 I/O
- 默认 Modbus：115200、ID 1、8N1
- 位置寄存器 `0x0002`：0-50 mm
- 速度寄存器 `0x0004`：1-100 mm/s
- 电流寄存器 `0x0006`：0.1-0.5 A
- 状态寄存器：`0x0040/0x0041/0x0042`

当前工程实际使用的是简单 I/O 控制链：

```text
/float_input → s360eco_comm → TCP 11004 → test.out → EtherCAT数字输出 → 夹爪
```

已经实机测试成功，夹爪可以动作。原工程映射：

```bash
# 张开（现场已测试链路可动，但每次仍应先确认方向）
ros2 topic pub --once /float_input std_msgs/msg/UInt8 "{data: 1}"

# 闭合
ros2 topic pub --once /float_input std_msgs/msg/UInt8 "{data: 0}"
```

注意：0/1本质上控制 I/O 预设点位，实际方向受 NPN/PNP 极性与夹爪点位配置影响。测试时必须空载并让手指、工具离开夹爪区域。

目前 RViz 的 `gripper` 规划组不能可靠驱动实体夹爪，原因：

- `moveit_controllers.yaml` 中 `gripper_controller` 被注释
- 夹爪关节状态当前固定发布为 0
- 六轴轨迹发送程序不支持夹爪三关节轨迹

## 9. RealSense D435i 相机

型号：Intel RealSense D435i

- USB VID:PID：`8086:0b3a`
- Windows `usbipd` BUSID（当日）：`1-24`
- 序列号：`134722070637`
- 固件：`5.17.3.10`
- USB类型：3.2
- WSL用户 `lenovo` 已加入 `video` 组
- `/dev/video0` 到 `/dev/video5` 已成功创建并可访问
- `usbipd bind` 已完成并持久化共享；WSL重启、Windows重启或USB拔插后通常需要重新 `attach`

重新连接相机到 WSL（管理员 PowerShell）：

```powershell
usbipd list
usbipd attach --wsl Ubuntu-22.04 --busid 1-24
```

如果 BUSID 变化，以 `usbipd list` 中 `8086:0b3a RealSense D435i` 对应值为准。

WSL 检查：

```bash
lsusb | grep 8086
source ~/ESTUN_ros_ws/estun_env.sh
rs-enumerate-devices -s
```

相机启动命令（已验证成功）：

```bash
source ~/ESTUN_ros_ws/estun_env.sh
ros2 launch realsense2_camera rs_launch.py \
  align_depth.enable:=true \
  enable_color:=true \
  enable_depth:=true \
  rgb_camera.color_profile:=640x480x30 \
  depth_module.depth_profile:=640x480x30
```

已验证彩色和深度流均为 `640x480@30`，相机节点输出 `RealSense Node Is Up!`。

主要话题：

```text
/camera/camera/color/image_raw
/camera/camera/color/camera_info
/camera/camera/depth/camera_info
/camera/camera/aligned_depth_to_color/image_raw
```

查看彩色画面：

```bash
source ~/ESTUN_ros_ws/estun_env.sh
ros2 run rqt_image_view rqt_image_view /camera/camera/color/image_raw
```

相机日志提示 IMU/HID 暂时不可用，但不影响彩色和深度图。2026-08-28 已再次验证 RGB、对齐深度、相机内参和视觉识别链路均可用。工控机 `test.out` 不由 Codex停止或修改。

## 10. 黄色物块检测代码

包：`yellow_block_detector`

代码订阅：

```text
/camera/camera/color/image_raw
/camera/camera/aligned_depth_to_color/image_raw
/camera/camera/color/camera_info
```

输出：

```text
/yellow_block_center
/yellow_block_debug
```

检测逻辑：HSV黄色阈值、轮廓面积过滤、深度图中心像素、相机内参反投影为3D坐标。

建议先用官方 `rs_launch.py` 启动相机，再单独运行检测节点，避免重复启动相机：

```bash
source ~/ESTUN_ros_ws/estun_env.sh
ros2 run yellow_block_detector yellow_block_detector
```

查看检测图：

```bash
ros2 run rqt_image_view rqt_image_view /yellow_block_debug
```

## 11. 已发现但尚未修复的高风险问题

在进行无人值守自动运动前必须处理：

1. `publish_sequence_to_controller.cpp` 接受轨迹后立即发送，未充分验证。
2. 取消请求被接受，但执行循环没有真正执行 STOP/HOLD。
3. 轨迹数据直接按数组下标取前六个关节，未按 `joint_names` 映射。
4. 未完整检查关节数量、NaN/Inf、时间递增、当前状态新鲜度和起始误差。
5. TCP使用原始结构体，缺少完整帧、版本、校验、ACK和短写处理。
6. 自定义动作服务与 MoveIt 共用 `/execute_trajectory`，存在冲突风险。
7. 底层轨迹缓存为固定长度（约100点），上层没有严格限制点数。
8. 底层收到轨迹可能自动请求上电。
9. 网络中断、WSL退出、轨迹取消时没有经过验证的安全停止协议。
10. MoveIt关节限位未按埃斯顿官方型号手册逐项核对；加速度限制当前被关闭。
11. SRDF中存在多个标注 `Never` 的禁用碰撞对，尚未按真实工具和工位验证。
12. 夹爪无真实位置/夹持/掉落反馈，ROS中夹爪关节状态固定为0。

安全相关功能必须由控制柜、伺服、急停、安全门和工控机底层承担；WSL和ROS只能作为上层防御，不能成为唯一安全层。

## 12. 下一阶段计划

推荐顺序：

1. 固化当前成功基线：IP、端口、启动顺序、软件版本和日志。
2. 新增默认 `enable_hardware_output:=false` 的安全调试模式。
3. 新增 `safe_teach.launch.py`：只读状态、RViz与规划，默认不发送轨迹。
4. 轨迹按关节名称重排并严格验证六轴、数值、时间、起点和点数。
5. 将自定义动作改名为 `/estun/execute_trajectory`，避免与 MoveIt 冲突。
6. 设计并验证 IPC 的 ACK、STOP/HOLD、超时、断网与看门狗协议。
7. 将夹爪0/1话题封装为明确的 open/close/status 服务，并加入反馈与超时。
8. 核对真实关节限位、TCP、负载和碰撞模型。
9. 低速完成单关节约1°、末端约5 mm、预抓取/接近/撤离等动作原语。
10. 完成相机内参与手眼标定，在不运动机械臂的情况下验证目标3D坐标。
11. 最后实现状态机：观察→检测→预抓取→接近→夹持→抬升→放置→释放→撤离→异常处理。

## 13. 下次开始时的最短 Windows/WSL 检查清单

工控机的 EtherCAT、`test.out`、伺服和底层端口由用户自行完成；Codex 的启动清单不包含工控机命令。

1. 用户确认工控机准备完毕、工作区安全、急停可用。
2. Windows检查工控机网络：

```powershell
ping 192.168.10.10
```

3. 打开 WSL、加载环境，确认没有旧的 MoveIt、RViz 或关节接收进程，并 Ping 工控机。
4. 使用 `verify_joint_stream.py` 完成一次只读 60 字节关节帧预检。
5. 启动实机 MoveIt 后，确认 `/joint_states` 约 10 Hz、只有一个预期发布者且姿态与实机一致。
6. 先 `Plan` 检查小幅低速轨迹，满足安全条件后才允许 `Execute`。
7. 如需相机，在管理员 PowerShell 检查并 attach：

```powershell
usbipd list
usbipd attach --wsl Ubuntu-22.04 --busid 1-24
```

8. 收工时先停止 Windows/WSL 的相机、MoveIt、RViz 和 ROS 节点；工控机收工由用户完成。

## 14. 2026-08-28 开工检查与故障定位结果

- Windows `192.168.10.20/24`、工控机 `192.168.10.10/24` 和 WSL 路由均已验证。
- 工控机四个端口 `11000/11002/11004/11005` 已确认监听，WSL TCP 连接成功。
- 曾发现工控机本地 `subscribe_joint`（PID 3076）通过 `127.0.0.1` 独占单客户端状态端口 `11002`，导致 Windows/WSL 连接堆积为 `CLOSE-WAIT` 且收不到状态；停止该工控机上层节点后恢复。
- 使用 `verify_joint_stream.py` 从 WSL 只读收到完整 60 字节关节帧，头部为 `(56, 10, 1, 0, 0)`。
- ROS `/joint_states` 已验证能发布完整消息，实测频率约 `9.99 Hz`。
- 所有临时测试接收节点均已正常关闭，没有发送轨迹、夹爪或伺服控制指令。
- 固化的每次开发必做顺序见 `DEVELOPMENT_STARTUP_CHECKLIST.md`；该文件只包含 Windows/WSL 侧工作，工控机命令由用户自行完成。

## 15. 比赛技术路线与备赛计划

- 用户要求严格沿用教程路线：硬件调试 → EtherCAT 底层 → ROS 2/MoveIt 2 → YOLOv8 → GraspNet → 手眼/TCP 标定 → 真机抓取与计时优化。
- 已对 `C:\Users\Lenovo\Desktop\ESTUN_ros_ws` 六个现有包逐项核对，并形成 `COMPETITION_PREPARATION_PLAN.md`。
- 现有工程已经具备真机 MoveIt 轨迹、约 10 Hz 关节状态、夹爪和吸盘基础 I/O、D435i RGB-D 以及黄色块 HSV 检测。
- 仓库已新增 YOLOv8 RGB-D 视觉包，但仍没有 GraspNet、相机到机器人基座的有效 TF、可复现手眼标定或完整任务状态机；`sensors_3d.yaml` 尚未有效配置。
- WSL 已识别 NVIDIA RTX 4060 Laptop 8GB，ROS/MoveIt/RealSense ROS 包、PyTorch CUDA、Ultralytics、Open3D、graspnetAPI 和 GraspNet CUDA 自定义算子均已验证。
- 下一步优先级：固化视觉基线 → 手眼标定并验证相机点到 `base_link` 的变换 → 再接 GraspNet/抓取姿态规划 → 最后接入安全状态机和真机低速抓取。

## 16. 2026-08-28 YOLO RGB-D 视觉模块完成情况

### 16.1 模型与 Python 环境

训练模型：

```text
Windows: C:\Users\Lenovo\Desktop\ESTUN_ros_ws\vision\RGMC_2025_4_7.pt
WSL:     /mnt/c/Users/Lenovo/Desktop/ESTUN_ros_ws/vision/RGMC_2025_4_7.pt
```

模型已由 Ultralytics 成功加载，任务类型为 `segment`，共有 10 类：

```text
Cheez-it
Frenchs_Mustard
Mug
Plastic_Banana
Starkist_Tuna
meat_can
Tomato_Soup
Foam_Brick
Scissors
Clamp
```

视觉虚拟环境：

```text
/home/lenovo/venvs/estun_vision
```

已安装并验证：

- Python 3.10
- NumPy `1.26.4`
- OpenCV `4.10.0`
- PyTorch `2.5.1+cu121`
- Ultralytics `8.4.131`
- torchvision `0.20.1+cu121`
- `polars`、`ultralytics-thop`、`nvidia-ml-py`、`cffi`
- `pip check`：`No broken requirements found`
- `torch.cuda.is_available()`：`True`
- GPU：`NVIDIA GeForce RTX 4060 Laptop GPU`

### 16.2 新增 ROS 2 视觉包

Windows 源码：

```text
C:\Users\Lenovo\Desktop\ESTUN_ros_ws\src\estun_vision
```

WSL 源码：

```text
/home/lenovo/ESTUN_ros_ws/src/estun_vision
```

主要文件：

```text
estun_vision/
├─ estun_vision/yolo_rgbd_node.py
├─ config/vision.yaml
├─ launch/vision.launch.py
├─ package.xml
├─ setup.py
└─ README.md
```

包已使用 `colcon build --symlink-install --packages-select estun_vision` 构建成功，ROS 可执行程序为 `estun_vision_node`。

节点输入：

```text
/camera/camera/color/image_raw
/camera/camera/aligned_depth_to_color/image_raw
/camera/camera/color/camera_info
```

节点输出：

```text
/estun/vision/debug_image
/estun/vision/detections
/estun/vision/target_points_camera
/estun/vision/target_points_base
/estun/vision/target_poses
```

算法流程：YOLOv8 实例分割 → mask 中值深度 → 相机内参反投影 → 相机坐标系三维点。当前 `publish_base_points=false`，因为尚未完成手眼标定和相机到 `base_link` 的可信 TF。

安全边界：该节点为纯感知节点，明确不发布机械臂轨迹、夹爪、吸盘或伺服命令。

### 16.3 已验证的启动顺序

1. Windows 查看 RealSense BUSID 并附加到 WSL；BUSID 可能因重新插拔变化：

```powershell
usbipd list
usbipd attach --wsl Ubuntu-22.04 --busid 1-24
```

2. WSL 终端 1 启动相机：

```bash
source ~/ESTUN_ros_ws/estun_env.sh
source ~/venvs/estun_vision/bin/activate
ros2 launch realsense2_camera rs_launch.py \
  align_depth.enable:=true \
  enable_color:=true \
  enable_depth:=true \
  rgb_camera.color_profile:=640x480x30 \
  depth_module.depth_profile:=640x480x30
```

3. WSL 终端 2 启动视觉节点。必须显式使用虚拟环境 Python：

```bash
source ~/ESTUN_ros_ws/estun_env.sh
source ~/ESTUN_ros_ws/install/setup.bash
~/venvs/estun_vision/bin/python3 -m estun_vision.yolo_rgbd_node \
  --ros-args \
  --params-file ~/ESTUN_ros_ws/install/estun_vision/share/estun_vision/config/vision.yaml
```

原因：当前 `ros2 run/launch` 生成的入口脚本首行为 `#!/usr/bin/python3`，会使用系统 Python，因而报 `ultralytics is not installed`；直接使用虚拟环境 Python 已验证可用。后续应正式修复打包/入口解释器问题。

4. 检查视觉结果：

```bash
source ~/ESTUN_ros_ws/estun_env.sh
source ~/ESTUN_ros_ws/install/setup.bash
ros2 node list
ros2 topic echo /estun/vision/detections --once
```

已实测视觉节点持续识别约 1-4 个目标，检测 JSON 正常发布，例如 `Frenchs_Mustard` 置信度约 `0.98`。

### 16.4 浏览器实时识别窗口

WSLg 的 `rqt_image_view` 进程和订阅均存在，但窗口不可见/无法正常显示。已改用本机浏览器 MJPEG 预览，辅助脚本：

```text
C:\Users\Lenovo\Documents\Codex\2026-08-27\new-chat-2\ros_image_web_viewer.py
```

启动命令：

```bash
source ~/ESTUN_ros_ws/estun_env.sh
source ~/ESTUN_ros_ws/install/setup.bash
/usr/bin/python3 \
  /mnt/c/Users/Lenovo/Documents/Codex/2026-08-27/new-chat-2/ros_image_web_viewer.py \
  --topic /estun/vision/debug_image \
  --host 127.0.0.1 \
  --port 8765
```

Windows 浏览器打开：

```text
http://127.0.0.1:8765/
```

健康检查：

```powershell
(Invoke-WebRequest -UseBasicParsing http://127.0.0.1:8765/health).Content
```

已验证网页流持续收到帧，采样健康检查为 `frames=359 age_seconds=0.017`。服务器只绑定 `127.0.0.1`，不会向局域网公开摄像头。

关键故障结论：`/estun/vision/debug_image` 发布器为 `RELIABLE`；网页查看器也必须使用 `RELIABLE` QoS。使用 `BEST_EFFORT` 时虽然 ROS 图上能看到订阅连接，但实际收不到图像帧。

### 16.5 下次视觉工作直接从这里继续

1. 重新插相机后先执行 `usbipd list`，按 `8086:0b3a` 的当前 BUSID attach。
2. 按 16.3 启动相机和显式虚拟环境视觉节点。
3. 按 16.4 启动浏览器预览；不要再依赖当前有问题的 `rqt_image_view`。
4. 先继续做纯视觉验证：类别、置信度、深度、遮挡、透明/反光物体和料箱场景。
5. 下一项核心开发是手眼标定：求相机坐标系到机器人基座/末端的变换，并用固定目标做独立误差验证。
6. 手眼标定通过前，保持 `publish_base_points=false`，不得把相机坐标直接作为机械臂运动目标。
7. 随后再接 GraspNet 或规则抓取姿态、MoveIt 碰撞场景和安全状态机；真机首次联调只做低速、单步、可急停测试。

## 17. 2026-08-30 GraspNet 环境与权重验证

GraspNet 使用独立环境，不修改现有 YOLO 环境：

```text
虚拟环境：/home/lenovo/venvs/graspnet
baseline：/home/lenovo/third_party/graspnet-baseline
API：     /home/lenovo/third_party/graspnetAPI
权重：    /home/lenovo/models/graspnet/checkpoint-rs.tar
```

已安装并验证：

- Python 3.10
- PyTorch `2.1.2+cu121`
- torchvision `0.16.2`
- CUDA Toolkit `12.1`，`nvcc 12.1.105`
- GPU：NVIDIA GeForce RTX 4060 Laptop，compute capability `8.9`
- NumPy `1.26.4`
- SciPy `1.11.4`
- OpenCV `4.10.0`
- Open3D `0.18.0`
- Matplotlib `3.5.1`
- graspnetAPI `1.2.11`
- `pointnet2` 和 `knn` 已针对 `sm_89` 编译成功，并通过随机 CUDA 张量运算测试
- `pip check`：`No broken requirements found`

RealSense 权重已由用户手动下载并复制到 Linux 文件系统。验证结果：

```text
文件大小：约 12 MiB
torch.load keys：epoch、optimizer_state_dict、loss、model_state_dict
epoch：18
model_state_dict 张量数：162
strict=True 加载：<All keys matched successfully>
模型设备：cuda:0
```

因此权重文件有效，并与当前官方 baseline 网络结构严格匹配。下一步先运行仓库自带 RGB-D demo，确认完整推理、碰撞过滤、NMS 和 Open3D 可视化；通过后再开发 D435i 实时 GraspNet ROS 2 节点。现阶段只做感知，不发布机械臂轨迹、夹爪、吸盘或伺服命令。

### 17.1 浏览器三维可视化与图片导出

官方 Open3D demo 已完成推理，但 WSLg 窗口虽然处于 `IsViewable` 状态，用户侧无法稳定看到。现已改用不依赖 Open3D 桌面窗口的导出脚本：

```text
C:\Users\Lenovo\Documents\Codex\2026-08-27\new-chat-2\graspnet_browser_demo.py
```

脚本保持官方处理路线不变：加载 RGB-D 示例、生成点云、GraspNet CUDA 推理、模型自由碰撞检测、NMS、按分数排序并保留 Top-50。最后只导出感知结果，不连接 ROS 控制或机械臂执行接口。

已用官方 `doc/example_data` 实测成功：checkpoint epoch 18 在 `cuda:0` 加载，碰撞过滤后保留 50 个候选。输出目录：

```text
Linux： /home/lenovo/graspnet_browser_result/
Windows：C:\Users\Lenovo\Documents\Codex\2026-08-27\new-chat-2\graspnet_browser_result\
```

输出文件：

- `graspnet-viewer.html`：自包含 WebGL 三维页面，无需 Three.js/CDN；支持旋转、右键平移、滚轮缩放、候选数量和点大小调节。
- `graspnet-result.png`：无需 GUI 的离线结果图。
- `scene.ply`：带颜色的场景点云。
- `grasps.npy`：过滤、NMS、排序后的抓取候选数组。

重新生成官方示例结果：

```bash
/home/lenovo/venvs/graspnet/bin/python \
  /mnt/c/Users/Lenovo/Documents/Codex/2026-08-27/new-chat-2/graspnet_browser_demo.py
```

浏览器查看 Linux 输出：

```bash
python3 -m http.server 8766 --bind 0.0.0.0 \
  --directory /home/lenovo/graspnet_browser_result
```

Windows 浏览器打开：

```text
http://127.0.0.1:8766/graspnet-viewer.html
```

当前只验证了官方离线示例。下一步才是把脚本输入替换为 D435i 实时对齐后的彩色图、深度图、相机内参和工作区掩膜；在手眼标定完成前，GraspNet 输出始终只作为相机坐标系下的候选，不得直接驱动机械臂。

## 18. 2026-08-31 Windows 原生 Open3D 可视化方案

### 18.1 WSLg 故障结论

WSL 中的官方 Open3D demo 能完成推理并创建 X11 窗口，但窗口在 Windows 侧不可稳定显示。诊断结果：

```text
窗口标题：[WARN:COPY MODE] Open3D ...
/mnt/shared_memory：不存在
weston.log：rdp_allocate_shared_memory ... Input/output error
/dev/dxg：存在
```

已执行并验证：

- WSL 从 `2.7.3` 更新到 `2.7.12`
- Linux kernel 更新为 `6.18.33.2-2`
- WSLg 更新为 `1.0.73.2`
- MSRDC 更新为 `1.2.7214`
- 执行 `wsl --shutdown` 后重新启动 Ubuntu 22.04
- 测试强制 X11、CPU 软件渲染和 `MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA`

更新和重启 WSL 后 `/mnt/shared_memory` 仍未挂载，COPY MODE 仍存在。因此当前不再依赖 WSLg 显示 Open3D；WSL 只负责 GraspNet/CUDA 推理，Windows 负责原生 Open3D 显示。

### 18.2 Windows 独立查看器环境

项目目录：

```text
C:\Users\Lenovo\Documents\Codex\2026-08-27\new-chat-2\open3d_windows_viewer\
```

该目录使用 Pixi 创建隔离环境，不覆盖系统 Python，也不修改 WSL GraspNet 环境：

```text
Python：  3.11.16
Open3D： 0.19.0
NumPy：  1.26.4
环境：   open3d_windows_viewer\.pixi\envs\default\
```

关键文件：

- `pixi.toml`：Windows 查看器环境定义；NumPy 必须保持 `<2`。
- `viewer.py`：读取 `scene.ply` 和 `grasps.npy`，使用与 graspnetAPI `plot_gripper_pro_max` 一致的夹爪网格结构。
- `start-viewer.ps1`：正确补齐 Pixi 环境、`Scripts` 和 `Library\bin` 的 DLL 搜索路径后启动查看器。

不要直接调用 `.pixi\envs\default\python.exe viewer.py`。直接调用时没有激活 `Library\bin`，NumPy 首次矩阵乘法会因 BLAS DLL 找不到而出现 Windows 原生异常 `0xc06d007f`。必须使用 `start-viewer.ps1`。

### 18.3 已验证的启动方法

Windows PowerShell 执行：

```powershell
& "C:\Users\Lenovo\Documents\Codex\2026-08-27\new-chat-2\open3d_windows_viewer\start-viewer.ps1" --top-k 20
```

已验证 Top-1 原生窗口：

```text
窗口标题：GraspNet Windows Viewer - Top 1
Responding：True
点云输入：513,688 点
最高抓姿分数：1.273019
```

用户确认最终显示效果可接受。查看器默认使用兼容性更好的传统 GLFW 窗口，而不是会卡在 `FEngine resolved backend: OpenGL` 后的 Filament `O3DVisualizer`。显示时只把点云降采样到约 22 万点以提高交互速度，`grasps.npy` 中的推理结果不变。

### 18.4 分工与下一步实时化

当前链路：

```text
WSL GraspNet/CUDA 推理
  -> 导出 scene.ply + grasps.npy
  -> Windows 原生 Open3D 静态显示
```

Windows Open3D 环境只负责可视化，不负责神经网络推理，也不包含 ROS、机械臂、夹爪、吸盘、伺服或 MoveIt 执行接口。

下一步改成实时链路时，不应每帧写入约 14 MB 的 PLY。推荐实现：

```text
D435i 对齐 RGB-D
  -> WSL GraspNet CUDA 推理
  -> 降采样点云 + Top-N 抓姿
  -> localhost TCP 二进制传输
  -> Windows Open3D 原生窗口原地刷新
```

手眼标定完成前，实时抓姿仍然只表示相机坐标系下的感知候选，不得直接转换为机械臂执行目标。

## 19. 2026-08-31 D435i + GraspNet 实时感知链路

### 19.1 新增实现

本地开发目录：

```text
C:\Users\Lenovo\Documents\Codex\2026-08-27\new-chat-2\
```

新增：

- `graspnet_stream_protocol.py`：TCP V1 二进制协议，包含长度检查、CRC32、sequence 和 `recv_exact()`。
- `test_graspnet_stream_protocol.py`：7 字节拆包重组和 CRC 损坏测试。
- `replay_graspnet_stream.py`：离线点云与抓姿回放服务。
- `wsl_graspnet_stream_server.py`：订阅 D435i ROS 2 RGB-D、生成点云、可选 GraspNet CUDA 推理，并通过本机 TCP 发送。
- `open3d_windows_viewer/realtime_viewer.py`：Windows 原生 Open3D 实时更新窗口。
- `open3d_windows_viewer/start-realtime-viewer.ps1`：激活 Pixi DLL 路径并启动实时查看器。
- `TODAY_GRASPNET_REALTIME_PLAN.md`：分阶段计划、验收和当日结果。

实时服务必须用：

```text
--host 127.0.0.1
```

不要绑定 `0.0.0.0`，避免将实时相机点云暴露到局域网。

### 19.2 已验证结果

- D435i：序列号 `134722070637`，测试时 usbipd BUSID 为 `1-24`（每次重插后应重新查询）。
- ROS 2 相机：RGB8 640x480@30 Hz，Z16 640x480@30 Hz，对齐深度实测约 23.8 Hz。
- 离线 TCP：30000 点 + 20 抓姿，约 0.45 MB/帧，5 Hz，sequence gap 0，error 0。
- 实时点云：30000 点、2 Hz，生成约 6-12 ms。
- GraspNet：`checkpoint-rs.tar` epoch 18，PyTorch 2.1.2+cu121，RTX 4060 CUDA。
- 首帧 CUDA 预热约 5-7 秒，稳态推理约 0.26-0.55 秒/帧。
- 连续运行超过 10 分钟、620 帧，每帧 20 个候选，无 CUDA OOM、USB 断开、TCP 错误或进程崩溃。
- 运行时 GPU 约 1103/8188 MiB、43%、49°C；WSL 内存约 1.6/15 GiB，swap 0。

Windows 查看器的 socket 超时已从 3 秒改为 10 秒，以容纳首帧 CUDA 预热；Open3D 最小化窗口产生的重复 ViewControl warning 已降为不显示。

### 19.3 重要算法结论

单帧最高分抓姿不可直接使用。静止场景下 top-1 会在多个区域间切换，实测相邻结果的位置变化可超过 100 mm、姿态变化可超过 100°。这不是 TCP 问题，主要来自深度点云噪声、随机采样和多个相近候选的分数排序变化。

实抓前必须依次完成：

1. 收紧三维工作区并去除桌面/机械臂点云。
2. 用 YOLO 分割 mask 把候选限制在指定目标实例。
3. 对 Top-N 做跨帧位置和旋转匹配、聚类、平滑与连续帧稳定锁定；禁止直接选单帧 top-1。
4. 完成 D435i 到 `base_link` 的手眼标定和误差验证。
5. 再做逆解、可达性、环境碰撞、预抓取/接近/撤离规划。

当前阶段仍是纯感知：脚本没有 ROS 发布者，不连接 `s360eco_comm`、`estun_moveit_control`、MoveIt Execute、夹爪、吸盘、伺服或控制柜 I/O。不得用当前候选驱动机械臂。

## 20. 2026-08-31 yolo.pt + D435i 实时检测复测

用户指定的新模型：

```text
C:\Users\Lenovo\Desktop\ESTUN_ros_ws\yolo.pt
/mnt/c/Users/Lenovo/Desktop/ESTUN_ros_ws/yolo.pt
```

已确认模型为 Ultralytics `segment`，10 个比赛类别，CUDA 0 加载成功。测试时保持 `publish_base_points=false`，未连接任何控制接口。

D435i 在 WSL USB 转发下以 640x480@30 FPS 长时间运行后大量出现 `Incomplete video frame / Frame Corrupted`，最终 ROS 话题仍有发布器但无有效帧。重启相机并降到 RGB/深度 640x480@15 FPS 后，有效彩色流恢复到约 14.4-15.0 FPS。

60 帧检测统计：YOLO 9.221 Hz、空帧 3/60、平均 1.15 个检测/帧、深度有效率 100%、GPU 657 MiB/约41%/52°C。Frenchs_Mustard 49/60 帧、平均置信度 0.86；Tomato_Soup 15/60、0.5949；Mug 5/60、0.7256。现场 ground truth 未记录，后两类只能判定为检测闪烁，不能确定是漏检还是误检。

详细报告：`YOLO_D435I_TEST_2026-08-31.md`。新增只读统计工具：`yolo_detection_monitor.py`。

### 20.1 本次成功经验与下次直接复用步骤

这次成功链路：

```text
D435i 640x480@15 FPS
  -> ROS 2 对齐 RGB-D
  -> WSL estun_vision CUDA 环境
  -> yolo.pt 实例分割
  -> /estun/vision/debug_image + /estun/vision/detections
  -> 127.0.0.1:8765 Windows 浏览器实时查看
```

关键经验：

1. 当前正式使用的模型是仓库根目录下的 `yolo.pt`，不是旧的 `vision/RGMC_2025_4_7.pt`：

   ```text
   C:\Users\Lenovo\Desktop\ESTUN_ros_ws\yolo.pt
   /mnt/c/Users/Lenovo/Desktop/ESTUN_ros_ws/yolo.pt
   ```

2. 启动前先停止 GraspNet 和 Open3D 实时窗口，释放 GPU；保留或重启 RealSense 相机节点。

3. WSL 下 D435i 不要优先使用 640x480@30 FPS 做长时间测试。USBIP 转发在 30 FPS 下会积累大量 `Incomplete video frame / Frame Corrupted`，最终可能出现“ROS 话题仍存在、Publisher count 仍为 1，但实际没有任何新帧”的假在线状态。

4. 判断相机是否正常，必须实际测帧率，不能只执行 `ros2 topic list` 或 `ros2 topic info`：

   ```bash
   source ~/ESTUN_ros_ws/estun_env.sh
   source ~/ESTUN_ros_ws/install/setup.bash
   timeout 8 ros2 topic hz /camera/camera/color/image_raw
   ```

   正常结果应持续输出平均帧率。本次 15 FPS 配置实测约 14.4-15.0 FPS。

5. 相机稳定启动命令：

   ```bash
   source ~/ESTUN_ros_ws/estun_env.sh
   ros2 launch realsense2_camera rs_launch.py \
     align_depth.enable:=true \
     enable_color:=true \
     enable_depth:=true \
     rgb_camera.color_profile:=640x480x15 \
     depth_module.depth_profile:=640x480x15
   ```

6. YOLO 必须显式调用虚拟环境 Python，并通过 ROS 参数覆盖模型路径；不要直接使用当前 `ros2 run` 的系统 Python 入口：

   ```bash
   source ~/ESTUN_ros_ws/estun_env.sh
   source ~/ESTUN_ros_ws/install/setup.bash
   source ~/venvs/estun_vision/bin/activate
   python -u -m estun_vision.yolo_rgbd_node \
     --ros-args \
     --params-file ~/ESTUN_ros_ws/install/estun_vision/share/estun_vision/config/vision.yaml \
     -p model_path:=/mnt/c/Users/Lenovo/Desktop/ESTUN_ros_ws/yolo.pt \
     -p publish_base_points:=false
   ```

   成功日志应包含：

   ```text
   Model task=segment
   device=0
   Perception-only mode
   Detected N target(s)
   ```

7. Windows 实时画面继续使用浏览器 MJPEG，因为 WSLg/rqt窗口不可靠。启动：

   ```bash
   source ~/ESTUN_ros_ws/estun_env.sh
   source ~/ESTUN_ros_ws/install/setup.bash
   /usr/bin/python3 \
     /mnt/c/Users/Lenovo/Documents/Codex/2026-08-27/new-chat-2/ros_image_web_viewer.py \
     --topic /estun/vision/debug_image \
     --host 127.0.0.1 \
     --port 8765
   ```

   Windows 打开：

   ```text
   http://127.0.0.1:8765/
   ```

   健康检查：

   ```powershell
   (Invoke-WebRequest -UseBasicParsing http://127.0.0.1:8765/health).Content
   ```

   `frames` 应持续增加，`age_seconds` 应保持很小；本次约 0.059 秒。

8. `/estun/vision/debug_image` 的发布和网页订阅必须使用 `RELIABLE` QoS。QoS 不匹配时，ROS 图中可能显示订阅存在但收不到图像。

9. 不依赖异常的 ROS CLI daemon 获取检测统计。使用：

   ```bash
   /usr/bin/python3 \
     /mnt/c/Users/Lenovo/Documents/Codex/2026-08-27/new-chat-2/yolo_detection_monitor.py \
     --samples 60 \
     --timeout 20
   ```

10. 这次成功只证明实时视觉链路和相机坐标系深度定位可用，不代表分类精度已经达标，也不代表可以控制机械臂。实抓前仍需记录现场 ground truth、解决类别闪烁、完成手眼标定和安全规划。

推荐的每次排错顺序：

```text
usbipd/lsusb确认设备
  -> 相机实际 topic hz
  -> YOLO 是否出现 Detected 日志
  -> debug_image Publisher/Subscriber QoS
  -> /health 的 frames 和 age_seconds
  -> yolo_detection_monitor 统计类别稳定性
```

## 21. 2026-09-04 D435i 网页拍照数据集采集

### 21.1 本次目标与边界

本次只进行 D435i 彩色图像采集，用于后续 YOLO 二维数据集制作。没有启动 MoveIt、轨迹发送、夹爪、吸盘、伺服或工控机控制接口。

数据链路：

```text
D435i
  -> usbipd 转发到 WSL2 Ubuntu-22.04
  -> realsense2_camera ROS 2 节点
  -> /camera/camera/color/image_raw
  -> ros_yolo_dataset_capture.py
  -> http://127.0.0.1:8768/
  -> D:\ESTUN_YOLO_Dataset\raw\session_20260904\images
```

### 21.2 成功启动参数

- D435i VID:PID：`8086:0b3a`
- 本次 BUSID：`1-24`，状态从 `Shared` 变为 `Attached`
- 序列号：`134722070637`
- USB：3.2
- ROS 相机节点：`/camera/camera`
- 彩色话题：`/camera/camera/color/image_raw`
- 彩色流：RGB8、`640x480x15`
- 预热后实测帧率约 `13.5 Hz`
- UI：`http://127.0.0.1:8768/`，仅绑定 `127.0.0.1`
- 图片格式：JPG，质量 95

相机使用纯彩色、低带宽配置：

```bash
source ~/ESTUN_ros_ws/estun_env.sh
ros2 launch realsense2_camera rs_launch.py \
  enable_color:=true \
  enable_depth:=false \
  enable_infra1:=false \
  enable_infra2:=false \
  align_depth.enable:=false \
  pointcloud.enable:=false \
  rgb_camera.color_profile:=640x480x15
```

网页拍照节点：

```bash
source ~/ESTUN_ros_ws/estun_env.sh
/usr/bin/python3 \
  /mnt/c/Users/Lenovo/Documents/Codex/2026-08-27/new-chat-2/ros_yolo_dataset_capture.py \
  --topic /camera/camera/color/image_raw \
  --host 127.0.0.1 \
  --port 8768 \
  --output-dir /mnt/d/ESTUN_YOLO_Dataset/raw/session_20260904/images \
  --image-format jpg \
  --save-quality 95
```

快捷键：`Space` 或 `S` 拍照，`G` 切换构图网格，`F` 全屏。网页网格、十字线、按钮和文字不会写入原图。

### 21.3 最终采集结果

最终目录：

```text
D:\ESTUN_YOLO_Dataset\raw\session_20260904\images
```

最终统计：

- JPG 原图：`434` 张
- 同名 JSON 元数据：`434` 份
- 最后一张：`20260904_160821_495_00434.jpg`
- 最终健康检查：`has_frame=true`、`frames=78673`、`age_seconds=0.0604`
- 图像分辨率：`640x480`

每份 JSON 包含图片名、本地拍摄时间、ROS 时间戳、`frame_id`、源话题、源帧序号、宽高和数据用途。

### 21.4 重要故障与恢复经验

1. `usbipd attach` 要求 WSL 2 发行版持续运行。仅执行一次短命令后 WSL 会立即停止，随后 attach 会报：

   ```text
   There is no WSL 2 distribution running
   ```

   手动操作时应先打开并保持一个 `wsl -d Ubuntu-22.04` 终端，再执行 attach。

2. 不要用过宽的 `pgrep -f rs_launch.py` 判断相机是否运行，因为检查命令自身可能匹配该字符串，造成“相机已运行”的误判。应检查：

   ```bash
   ros2 node list | grep '^/camera/camera$'
   timeout 9 ros2 topic hz /camera/camera/color/image_raw
   ```

3. 本次采集过程中发生一次图像流卡死：相机节点和网页节点仍存在，但网页 `age_seconds` 增长到约 173 秒，相机日志连续出现：

   ```text
   Frames didn't arrive within 5 seconds
   ```

   这说明节点/话题存在不等于有有效新帧。正确恢复方式是只停止并重新启动 `realsense2_camera`，保留 `ros_yolo_dataset_capture.py`。恢复后网页帧数从 `21442` 增长到 `21472`，帧龄回到约 `0.03 s`，已拍照片和会话计数均未丢失。

4. 判断采集是否健康，优先查看：

   ```powershell
   (Invoke-WebRequest -UseBasicParsing http://127.0.0.1:8768/api/status).Content
   ```

   `frames` 必须持续增长，`age_seconds` 应远小于 1 秒。

5. WSL USBIP 下仍优先使用 `640x480@15 FPS`。此前 30 FPS 长时间运行曾产生大量 `Incomplete video frame / Frame Corrupted`。

6. `No HID info provided` 和 `HID Motion Sensor Failure` 只影响 D435i IMU，不影响本次二维彩色图像采集。

完整的可重复操作手册：

```text
C:\Users\Lenovo\Documents\Codex\2026-08-27\new-chat-2\vision 435.md
```

## 22. 2026-09-14 眼在手上标定准备

- 已确认D435i安装在机械臂末端，采用Eye-in-Hand：相机随末端移动、ChArUco板固定在工作台。
- 新增独立ROS 2包：`src/estun_handeye_calibration`，只订阅彩色图、相机内参和 `base_link -> link_e` TF，不包含轨迹、夹爪、吸盘或伺服发布者。
- 标定frame配置：`base_link`、MoveIt tip `link_e`、`camera_color_optical_frame`。
- 采集节点具有ChArUco检测、重投影误差、图像时间同步TF、机械臂静止检查、相邻姿态差异检查、样本图片与JSON留档。
- 求解器调用OpenCV Hand-Eye的TSAI、PARK、HORAUD、ANDREFF和DANIILIDIS方法；默认选择PARK，并计算固定标定板在base坐标系下的平移/旋转一致性。
- 默认 `publish_result_tf=false`，求解结果不会自动进入现有TF树。另有独立新姿态 `validate` 服务。
- WSL工作空间已同步并构建成功；`colcon test`实测2项测试全部通过；ROS节点只读启动冒烟测试通过。
- 2026-09-14按用户要求换成小版：`handeye_board/charuco_5x7_20mm_A4_300dpi.png`，A4、300 DPI、5×7格、方格20 mm、标记15 mm、图案100×140 mm、DICT_5X5_1000；配置同步改为0.020/0.015 m并重新构建。检测自检得到17个ArUco标记和24个ChArUco角点。原30 mm版本保留但不可与当前参数混用。
- 现场下一步：按100%打印并测量20 mm方格，贴在刚性哑光板并固定；随后仅启动RSP和只读关节状态接收器，验证 `/joint_states` 与 `base_link -> link_e`，再采集18至25个多轴姿态。
- 完整说明：`src/estun_handeye_calibration/README.md`；准备清单：`HAND_EYE_CALIBRATION_PREPARATION.md`。

## 23. 2026-10-27 本地路径与配置修复

- 本轮用户要求仅修复路径与配置，不连接工控机、不启动机械臂。修复、编译和测试均按此边界执行。
- 用户指定当前YOLO权重为 `C:\Users\Lenovo\Desktop\ESTUN_ros_ws\yoloPT(czx)\best(4).pt`。节点、YAML和launch统一使用 `yoloPT(czx)/best(4).pt`；相对路径可从工作区或安装目录定位，也可用绝对 `model_path` 覆盖。包含括号的shell参数必须整体加引号。
- 当前权重的checkpoint元数据为 `segment`。以前四类/十类模型及 `vision/RGMC_2025_4_7.pt`、根目录 `yolo.pt` 的记录不代表本轮选定模型；类别以选定权重内的 `names` 为准。本轮未运行推理。
- 手眼节点、YAML和生成器默认统一为20 mm方格、15 mm标记。采样根目录使用可展开的 `~/ESTUN_ros_ws/handeye_data`，可通过参数修改；采样辅助脚本从自身位置定位工作区，支持 `ESTUN_WORKSPACE`。
- GraspNet静态查看器与回放脚本默认读取本项目的 `Graspnet/results`。查看器运行环境未随源码复制，缺失时脚本会给出 `pixi install --manifest-path ...` 命令；本轮没有安装环境或启动查看器。
- `ESTUN_control`、`Graspnet` 和历史构建备份根目录增加 `COLCON_IGNORE`，避免普通ROS构建扫描独立的EtherCAT应用、Eigen和CUDA扩展。建议明确使用 `colcon build --base-paths src`。
- 旧 `build/install/log` 已保留在 `_legacy_build_artifacts/20261027_105623`。当前目录的构建产物从当前源码重新生成，不手工修改旧CMake缓存内的机器路径。
- 本轮实际构建的是当前Windows目录对应的WSL路径 `/mnt/c/Users/Lenovo/Desktop/ESTUN_ros_ws`；未自动同步或覆盖另一份 `/home/lenovo/ESTUN_ros_ws`。使用本轮产物时，在WSL进入前者，依次 `source /opt/ros/humble/setup.bash` 和 `source install/setup.bash`；沿用 `ROS_DOMAIN_ID=51`、`ROS_LOCALHOST_ONLY=0`、`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`。
- 验证结果：全部8个ROS包重新构建通过；5个模型路径回归测试与2个既有手眼求解测试通过。已从 `/tmp` 验证安装后模型与包路径、Xacro及网格资源，并生成视觉、标定、模型显示、TCP与模拟入口的launch描述检查参数；没有执行launch动作或启动节点。安装后的YAML与源码一致。
- 模型显示入口支持缺少RViz布局时回退；旧导出URDF的网格URI修正为真实包名。纯模拟demo的控制器配置与真机TCP入口分开；本轮未运行任何入口。
- 轨迹到位判断的9/6关节匹配、取消与底层停止等执行逻辑问题仍待后续单独修复。
- 用户提供两份硬件手册作为后续参数核对依据，已只读检查，未据此改关节限位、TCP、速度或I/O映射：
  - `C:\Users\Lenovo\Documents\xwechat_files\wxid_qseefbrtgf0d22_a58c\msg\file\2026-10\【埃斯顿酷卓】S系列用户手册CN20250213.pdf`
  - `C:\Users\Lenovo\Documents\xwechat_files\wxid_qseefbrtgf0d22_a58c\msg\file\2026-10\Z-EFG-C50产品手册(2).pdf`


## 24. 2026-11-06 本地 IoU 评测平台

- 用户明确指定 `C:\Users\Lenovo\Desktop\estun_raw_data\single` 的现有 LabelMe 标注作为标准答案；权重为 `yoloPT(czx)/best(4).pt`。
- 平台源码与启动入口：工作区 `iou_platform`，Windows执行 `iou_platform/start.ps1`，浏览器 <http://127.0.0.1:8772>。当前服务已启动，复用WSL `/home/lenovo/venvs/estun_vision`，仅绑定本地回环地址，无ROS或机器人控制接口。
- 已完整运行456图、459标准实例、40类：平均Mask IoU=0.9335197996596695，453/459实例达到0.75（98.6928%），未达标6实例分布在5张图片。预测置信度0.25、imgsz640、NMS IoU0.7；Mask IoU与BBox IoU分别列出。
- 按相同类别一对一贪心匹配，漏检/错类为0；多余预测单独列出。均值与达标率分母为标准实例，样本库大分数取每张图最低实例IoU。
- 支持原图/标准/预测/叠加、类别/失败状态/文件名筛选、逐图/本类/全量评测、CSV/JSON导出。实际结果缓存位于 `iou_platform/results`，完整首轮报告为 `evaluation_report.json` 与 `evaluation_report.csv`。
- 验证：6项评分单测通过；JavaScript语法、HTTP接口与459行导出一致性通过；浏览器实测失败样本筛选、逐实例详情和轮廓图层切换，平台页已作为可保留交付页打开。
