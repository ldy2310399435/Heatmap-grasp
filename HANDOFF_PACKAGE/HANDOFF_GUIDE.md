# ESTUN S3-60 Eco 视觉抓取项目 · 完整转接部署手册（HANDOFF GUIDE）

> **生成时间**：2026-12-22  
> **适用对象**：更换新电脑 / 交接给新 AI Agent 继续开发（ROS 2 Humble + RealSense D435i + YOLO + GraspNet/HGGD + MoveIt 2 / NVIDIA cuRobo）

---

## 1. 硬件与网络拓扑（已实机验证）

| 设备 | 参数 / 标识 | 关键说明 |
| :--- | :--- | :--- |
| **机械臂** | 埃斯顿 ESTUN S3-60 Eco（6 轴 UR 构型，臂展 ~600 mm） | 关节限位：`J1/J2/J4/J5/J6 ∈ [-2.5, 2.5] rad`，`J3 ∈ [-2.0, 2.0] rad` |
| **末端夹爪** | Z-EFG-C50 平行电动夹爪（最大行程 50 mm） | **实测开合方向**：两根手指沿 D435i 长边方向开合 = **`link6 / TCP +Y` 轴**（不是 `+X`！） |
| **深度相机** | Intel RealSense D435i（Eye-in-Hand 挂在夹爪支架） | USB 接入算法机；若走 WSL2 `usbipd`，必须用 **`640×480 @ 6 FPS`**（15 FPS 约 5 分钟会卡死）；原生 Ubuntu 22.04 可用 15/30 FPS |
| **工控机（IPC）** | `seuauto@192.168.10.10`（Ubuntu 22.04 RT） | **网线必须插在 `enp1s0`**（`192.168.10.10/24`）；`enp2s0` 是 `192.168.1.10`，不要插错 |
| **算法机（新电脑）** | 固定有线网卡 IP **`192.168.10.20 / 255.255.255.0`** | 与工控机直连网线，验证 `ping 192.168.10.10` 延迟应为 `1~3 ms` |

### 工控机底层驱动 `test.out` 端口协议（`ESTUN_control/roscomm.cpp`）

| 端口 | 用途 | 连接特性与**必避大坑** |
| :--- | :--- | :--- |
| **`11000`** | 轨迹下发（152 字节 `msg_joint_data`） | **单客户端长连接**！`accept()` 后会强制 `sleep(5)`；内部有 `100` 点缓冲上限（下发务必 `≤ 85` 点）；且 `roscomm.cpp:219` 拆包循环无越界保护。<br>**最佳实践**：直接用官方 C++ 节点 `ros2 run s360eco_comm publish_sequence_to_controller` 保持长连接，通过 `/execute_trajectory` Action 下发轨迹，**不要**反复短连 `11000`！ |
| **`11002`** | 关节状态回传（60 字节，10 Hz） | **单客户端长连接**，`accept()` 后强制 `sleep(5)` 才发第一帧。用 `ros2 run s360eco_comm subscribe_joint_states_from_controller` 订阅。<br>**注意**：它发布的 `/joint_states` 顺序是乱序 `{"Joint2","Joint3","Joint1","Joint4","Joint5","Joint6",...}`，代码里**必须按 `msg.name` 映射**，严禁按索引取前 6 个！ |
| **`11004`** | Z-EFG-C50 夹爪 IO（1 字节 `uint8_t`） | 短连接。**实机已验证真实极性**：**`0` (`0x00`) = 张开（OPEN）**，**`1` (`0x01`) = 闭合（CLOSE）**（与旧版 `MEMORY.md` 注释相反！）。 |
| **`11005`** | 吸盘 / 扩展 IO（1 字节 `uint8_t`） | 短连接。 |

> ⚠️ **工控机启动铁律**：
> 1. 在工控机上**只运行 `sudo ./test.out`**（不要在工控机上同时开 MoveIt / RViz，否则工控机 MoveIt 会独占 `11000` 和 `11002`，导致新电脑连不上！）。
> 2. 确认终端打印 `1 1 1 1 1 1 1 1`（8 个 EtherCAT 从站全 OP）且 `shangdian` 伺服上电成功。
> 3. **按急停后解锁方法**：`test.out` 无远程解锁指令，必须先**顺时针旋起物理急停蘑菇头**，然后在工控机 `Ctrl+C` 重启 `sudo ./test.out`，同时在新电脑重启 `subscribe_joint_states_from_controller` 和 `publish_sequence_to_controller`。

---

## 2. 已完成的全部实机标定参数（直接复用，无需重标）

所有原始数据与结果保存在 `tcp_calibration/results/`，核心配置文件在 `grasp_pipeline/config/grasp_pipeline.yaml`：

- **TCP 标定（`link6 → link_e`，6 点法去 P1 后 5 点，RMS = `3.22 mm`）**：
  - `xyz_m`: `[0.028200, 0.008340, 0.256270]`
  - `rpy_rad`: `[0.0, 0.0, 0.0]`
- **手眼标定（Eye-in-Hand，`link6 → camera_color_optical_frame`，12 组 PARK 法）**：
  - `xyz_m`: `[-0.0454512, -0.0215481, 0.1744839]`
  - `quat_xyzw`: `[-0.0147316, 0.0357878, 0.7324535, 0.6797161]`
  - `rpy_rad`: `[0.0324851, 0.0702894, 1.6465938]`
  - 标定板位置一致性 RMS：`11.20 mm / 1.82°`；端到端 `id=8` 真值校验：`ΔX = -4.0 mm, ΔY = +30.8 mm, ΔZ = +1.7 mm`（*后续若抓小物体感觉 Y 方向偏移，可补采 15 组大角度手眼进一步压低 Y 误差*）。
- **相机内参（D435i `640×480`）**：
  - `fx = 606.800, fy = 607.085, cx = 324.093, cy = 239.823`
- **任务区与桌面安全平面（ChArUco 5×7 板，板厚 `6.0 mm`，平面度 `-0.44 mm`）**：
  - 标定桌面平均高度：`table_z_avg_m = -0.041915`（`-41.9 mm`）
  - 去桌面点云余量：`table_remove_margin_m = 0.012`（切掉 `Z ≤ -29.9 mm` 点云）
  - **硬安全防撞底面**：`safe_grasp_z_min_m = -0.033`（TCP 严禁低于 `-33.0 mm`）
  - 任务区 XY 范围：`x ∈ [-0.28, 0.12] m`，`y ∈ [0.38, 0.72] m`
- **GraspNet → ESTUN TCP 旋转矩阵（实机照片已验证）**：
  - `TCP +Z` = GraspNet `+X`（接近轴）
  - `TCP +Y` = GraspNet `+Y`（两指开合轴，沿 D435i 长边）
  - `TCP -X` = GraspNet `+Z`（法向）
  ```python
  R_GRASPNET_TO_TCP = [
      [ 0.0, 0.0, 1.0],
      [ 0.0, 1.0, 0.0],
      [-1.0, 0.0, 0.0],
  ]
  ```

---

## 3. 拷贝到新电脑的文件清单

请将当前工作区 `d:\埃斯顿比赛\ESTUN_ros_ws\` 下的以下目录/文件拷贝到新电脑（建议放到 `~/ESTUN_ros_ws/`）：

### 必须拷贝
1. **`src/`**（ROS 2 功能包：`s360eco_description`、`s360eco_moveit`、`s360eco_comm`、`estun_vision`、`estun_moveit_control`、`estun_handeye_calibration`、`comm_test`、`yellow_block_detector`）
2. **`grasp_pipeline/`**（完整抓取管线与 `8780` 综合操控网页：`grasp_core.py`、`graspnet_viz_node.py`、`dashboard_server.py`、`dashboard.html`、`config/grasp_pipeline.yaml`、`moveit_grasp_executor.py`、`test_grasp_core.py` 等）
3. **`tcp_calibration/`**（含 `kinematics.py` 供 `grasp_core.py` 复用，以及 `results/` 中全部已标定参数）
4. **`ESTUN_control/`**（工控机底层源码参考，含 `roscomm.cpp` / `general_6s.cpp` / `main.cpp`）
5. **`yoloPT(czx)/best(4).pt`**（当前使用的 YOLO 分割权重）
6. **`Graspnet/`**（含 `models/checkpoint-rs.tar` 等 GraspNet 权重与文档）
7. **`HANDOFF_PACKAGE/`**（本转接包：含 `HANDOFF_GUIDE.md`、`PROMPT_FOR_NEXT_AGENT.md`、`bootstrap_new_pc.sh`）

### 不需要拷贝（新电脑重装/重编即可）
- `build/`、`install/`、`log/`（跨电脑直接删掉重新 `colcon build`）
- WSL 里的 `~/venvs/*`（Python 虚拟环境不可跨机拷贝，新电脑按 `bootstrap_new_pc.sh` 重建）

### 可选外部模型权重下载链接
- **HGGD（THU-VCLab/HGGD）官方 RealSense 预训练权重（清华云盘）**：  
  `https://cloud.tsinghua.edu.cn/d/e3edfc2c8b114513b7eb/`

---

## 4. 新电脑部署步骤（推荐原生 Ubuntu 22.04；WSL2 同样适用）

1. **前置系统环境**：
   - Ubuntu 22.04 + NVIDIA 驱动 + CUDA 12.1（推荐 RTX 3060 / 4060 及以上）
   - ROS 2 Humble（`ros-humble-desktop`、`ros-humble-moveit`、`ros-humble-realsense2-camera`、`ros-humble-rmw-cyclonedds-cpp`）
2. **配置有线网卡**：
   - 静态 IP `192.168.10.20`，子网掩码 `255.255.255.0`，测试 `ping 192.168.10.10` 通畅。
3. **运行引导脚本**：
   ```bash
   chmod +x ~/ESTUN_ros_ws/HANDOFF_PACKAGE/bootstrap_new_pc.sh
   ~/ESTUN_ros_ws/HANDOFF_PACKAGE/bootstrap_new_pc.sh
   ```
   脚本会自动生成 `~/ESTUN_ros_ws/estun_env.sh`（`ROS_DOMAIN_ID=51`、`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`）并执行 `colcon build`。
4. **建独立 Python 虚拟环境**（互不污染）：
   - `~/venvs/estun_vision`：Ultralytics YOLO（CUDA）
   - `~/venvs/graspnet`：GraspNet-Baseline（CUDA `pointnet2` / `knn` 扩展）
   - `~/venvs/hggd`（可选）：`torch==2.1.2+cu121` + `pytorch3d==0.7.5` + `open3d` + `grasp_nms`（注意跳过 `cupoch`，用 Open3D 替代其 3 行体素降采样）
   - `~/venvs/curobo`（**下阶段重点**）：`NVlabs/curobo`（GPU 并行逆解 + B-Spline 轨迹优化）

---

## 5. 当前项目进度与下阶段重点（给新电脑 & 新 Agent）

### 已打通
- [x] 工控机以太网直连、8 从站 EtherCAT 通信、`11000 / 11002 / 11004` 全协议验证
- [x] TCP + 手眼 + 桌面任务区三项实机标定全部完成并固化
- [x] YOLO + GraspNet + MoveIt 2 + 网页综合操控平台（`http://127.0.0.1:8780/`）全链路打通
- [x] 修复 90° 夹爪开合轴映射、窄边优先排序、自适应前倾（`0°→15°→25°→35°`）、原路反向抬起防翻转，并切到官方 `/execute_trajectory` 长连接执行节点

### 下阶段核心优化方向（用户已明确意向）
1. **接入 NVIDIA cuRobo（最高优先级）**：
   - 解决当前 MoveIt 默认 KDL 逆解易报 `-31` 以及 OMPL 前三轴（J1~J3）轨迹不自然的问题；
   - 为 `s360eco.urdf` 编写 `s360eco.yml`（运动学 + 碰撞球 + 标定桌面碰撞盒），用 cuRobo 的 **Goalset 批量并行 IK + B-Spline 轨迹优化**直接替换/并联当前 MoveIt 规划器，并把输出的平滑轨迹（重采样 `≤ 85` 点）发给官方 `/execute_trajectory` 执行。
2. **接入 HGGD 替换/对比 GraspNet（可选）**：
   - 下载清华云盘 RealSense 权重后，在 `grasp_pipeline/` 中增加 `HGGDEngine` 后端，输出与 `adapt_graspnet_candidates` 完全兼容的 17 维抓姿数组。
3. **手眼 Y 轴精度微调（如需要）**：
   - 若实机夹取小物体发现 Y 方向偏 ~2~3 cm，可复用 `tcp_calibration/` 补采 15~20 组大角度手眼样本并更新 `grasp_pipeline/config/grasp_pipeline.yaml`。
