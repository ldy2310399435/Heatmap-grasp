# 2026-08-31 GraspNet 实时抓姿可视化开发计划

## 1. 今日目标

把已经验证的静态链路：

```text
WSL GraspNet 离线推理
  -> scene.ply + grasps.npy
  -> Windows 原生 Open3D 静态显示
```

升级为纯感知实时链路：

```text
RealSense D435i 对齐 RGB-D
  -> WSL GraspNet CUDA 推理
  -> 降采样点云 + Top-N 抓姿
  -> WSL TCP 服务 127.0.0.1:8767
  -> Windows 127.0.0.1:8767
  -> Windows 原生 Open3D 原地刷新
```

今日完成标准是“相机坐标系下的抓姿候选能够稳定实时显示”。今天不接 MoveIt、不做轨迹规划、不控制机械臂和夹爪。

## 2. 安全边界

本阶段所有新增程序必须满足：

- 不导入或调用 `s360eco_comm`、`estun_moveit_control`。
- 不发布 `/float_input`、轨迹、动作目标、夹爪、吸盘、伺服或控制柜 I/O。
- 不调用 MoveIt `Execute` 或 `Plan & Execute`。
- 不发布 `base_link` 下的抓姿；所有姿态明确标记为相机光学坐标系。
- 不启动工控机控制程序；工控机状态不属于本阶段测试条件。
- 程序断开、相机掉线或窗口关闭时，只停止感知与显示，不触发任何硬件动作。

## 3. 关键技术决策

### 3.1 网络方向

采用 WSL 作为 TCP 服务端、Windows 作为客户端：

```text
WSL bind 127.0.0.1:8767
Windows connect 127.0.0.1:8767
```

原因：Windows 访问 WSL 的 localhost 转发已经由 8765/8766 网页服务验证成功。反向让 WSL 连接 Windows 会受到 NAT 网关地址、代理提示和 Windows 防火墙影响。

服务只监听回环地址，不把实时相机点云暴露给局域网。

### 3.2 不使用逐帧 PLY/NPY

`scene.ply` 约 14 MB，不适合实时循环写盘。实时阶段直接发送内存中的二进制数组：

- 点坐标：`float32[N,3]`
- 点颜色：`uint8[N,3]`
- 抓姿：`float32[M,17]`
- 默认 `N=30000`，`M=20`

单帧约 0.45 MB，5 Hz 时约 2.3 MB/s，本机 TCP 可以承受。

### 3.3 最新帧优先

相机为 30 Hz，但 GraspNet 不应排队处理旧帧。采集和推理解耦，队列长度固定为 1：

- 新帧到达时覆盖尚未处理的旧帧。
- 推理完成后只发送最新结果。
- Windows 接收端也只保留最新完整数据包。

### 3.4 Windows 显示后端

继续使用已经验证的传统 GLFW `Visualizer`，不使用会卡在 Filament `FEngine` 的 `O3DVisualizer`。

实时窗口保持固定几何对象：

- 一个可更新点云。
- 一个相机坐标轴。
- 一个合并后的 Top-N 夹爪三角网格。

每次仅替换顶点、颜色和三角形并调用 `update_geometry`，不重复创建窗口，不重置用户视角。

## 4. 数据协议 V1

每个 TCP 消息采用“固定头 + 二进制载荷”：

```text
magic          4 bytes   "GNET"
version        uint16    1
flags          uint16
sequence       uint32
timestamp_ns   uint64
point_count    uint32
grasp_count    uint16
reserved       uint16
payload_bytes  uint32
crc32          uint32
payload:
  xyz          float32[point_count,3]
  rgb          uint8[point_count,3]
  grasps       float32[grasp_count,17]
```

接收端必须实现：

- `recv_exact()`，处理 TCP 拆包与短读。
- magic/version/长度上限检查。
- CRC32 校验。
- sequence 跳变统计。
- 超时与断线重连。
- 对异常包丢弃，不更新上一帧有效画面。

## 5. 计划新增文件

```text
new-chat-2/
├─ graspnet_stream_protocol.py
├─ wsl_graspnet_stream_server.py
├─ replay_graspnet_stream.py
└─ open3d_windows_viewer/
   ├─ realtime_viewer.py
   └─ start-realtime-viewer.ps1
```

职责：

- `graspnet_stream_protocol.py`：跨平台协议打包、解析、CRC和长度限制，不依赖 ROS/Open3D/PyTorch。
- `replay_graspnet_stream.py`：从现有 `scene.ply + grasps.npy` 循环发送，用于先验证 TCP 和动态窗口。
- `wsl_graspnet_stream_server.py`：接收 D435i ROS图像、运行 GraspNet和碰撞过滤、发送结果。
- `realtime_viewer.py`：Windows TCP 接收线程与 Open3D 更新循环。
- `start-realtime-viewer.ps1`：补齐 Pixi DLL 路径后启动实时查看器。

## 6. 分阶段实施与验收

### 阶段 A：开工只读预检

检查：

1. 确认没有遗留的 Open3D、GraspNet、相机或 8767 服务进程。
2. 确认 Windows Open3D 环境仍为 Python 3.11、Open3D 0.19、NumPy 1.26。
3. 确认 WSL GraspNet checkpoint 严格加载，CUDA可用。
4. 检查 GraspNet 虚拟环境在加载 ROS 2 环境后能否导入 `rclpy`、`cv_bridge`、`sensor_msgs`。
5. 检查 D435i 当前 BUSID，但在阶段 C 前不必启动相机。

验收：所有检查均为只读，不出现控制相关 ROS 发布者。

### 阶段 B：离线回放打通 TCP 和动态显示

先不接相机和模型，使用已验证文件：

```text
graspnet_browser_result/scene.ply
graspnet_browser_result/grasps.npy
```

实现回放服务以 2-5 Hz 发送同一帧，并在 Windows 查看器中动态刷新。

验收：

- Windows 能通过 `127.0.0.1:8767` 连接。
- 连续运行 10 分钟不崩溃、不积压。
- 窗口旋转/缩放后刷新不会重置视角。
- 接收 FPS、sequence、CRC 错误数可观察。
- 关闭服务后窗口保留最后一帧并显示断线状态；服务重启后自动重连。

### 阶段 C：实时 D435i 点云，不运行 GraspNet

启动 D435i 对齐彩色与深度流，使用 `camera_info` 内参生成点云，只发送降采样点云。

建议过滤：

- 无效深度剔除。
- 初始深度范围 `0.20-1.20 m`，现场再调整。
- 初始工作区使用图像中央 ROI或可配置三维范围。
- 随机/体素降采样到约 30000 点。

验收：

- Windows 窗口能实时反映相机运动和场景变化。
- 颜色与深度对齐，无明显重影和轴向颠倒。
- 连续 10 分钟无内存持续增长。
- 相机拔出后服务安全停止发送并报告错误，不产生控制消息。

### 阶段 D：接入 GraspNet CUDA 推理

流程：

1. 使用最新一帧点云构造 20000 点模型输入。
2. 只在启动时加载一次 checkpoint 并完成一次 GPU warm-up。
3. 推理后执行 model-free collision detection、NMS、score排序。
4. 最多发送 Top-20，保留原始相机坐标系姿态。
5. 将采集、预处理、推理、碰撞检测、发送耗时分别记录。

验收：

- 静止场景能持续输出非空候选。
- Top-1/Top-5 在短时间内不发生无规律大幅跳变。
- 接收端显示的夹爪位置与物体/点云空间关系合理。
- 程序运行 10 分钟无 CUDA OOM、无队列增长。
- 目标最低刷新率先定为 1 Hz；稳定后再优化到 2-5 Hz，不为追求帧率牺牲正确性。

### 阶段 E：记录基线

记录：

- RealSense 分辨率、帧率和序列号。
- 点云深度范围、ROI、模型输入点数、显示点数。
- Top-N、碰撞阈值、体素大小。
- 平均/95分位推理耗时和端到端延迟。
- 实际显示 FPS、丢帧数、CRC错误数和重连次数。
- 一组彩色图、深度图、点云和抓姿结果，用于下次回归。

## 7. 今日优先级与停止点

必须完成：

1. 阶段 A 环境预检。
2. 阶段 B 离线 TCP 回放与 Windows 动态窗口。
3. 阶段 C D435i 实时点云显示。

有时间再完成：

4. 阶段 D GraspNet 实时推理。
5. 阶段 E 性能基线。

如果阶段 B 尚不稳定，不进入相机和模型阶段；如果实时点云坐标/对齐不正确，不显示或使用 GraspNet 结果。

## 8. 后续但不属于今日范围

- 抓姿时间滤波、目标实例关联和同一物体候选聚类。
- YOLO分割 mask 与 GraspNet候选联合筛选。
- 手眼标定和 `camera -> base_link` 变换。
- 抓姿可达性、逆解、MoveIt碰撞规划。
- 预抓取、接近、夹持、抬升、放置状态机。
- 真实机械臂低速单步执行。

上述功能必须在手眼标定、轨迹安全验证、急停和底层停止机制完成后逐阶段开放。

## 9. 当日执行结果

已完成：

- Windows/WSL/ROS 2/CUDA/检查点/相机预检。
- TCP V1 协议、CRC、拆包重组和异常包测试，Windows 与 WSL 均通过。
- 离线点云回放：30000 点、20 抓姿、5 Hz、sequence gap 0、error 0。
- D435i 实时点云：彩色约 30 Hz、对齐深度约 23.8 Hz；输出 30000 点、2 Hz。
- GraspNet CUDA 实时推理：检查点 epoch 18；稳态约 0.26-0.55 秒/帧；每帧 20 个候选。
- 实时 GraspNet 连续运行超过 10 分钟、620 帧，无 CUDA OOM、USB 断开、TCP 错误或进程崩溃。
- 测试中 GPU 基线：RTX 4060 Laptop，显存约 1103/8188 MiB，GPU 利用率约 43%，温度 49°C。

未通过/禁止进入实抓：

- 单帧 top-1 会在多个候选区域间跳变，位置变化可超过 100 mm、姿态变化可超过 100°。
- 当前结果仍在相机光学坐标系，尚未完成手眼标定。
- 尚无目标实例分割、连续帧候选关联、稳定锁定、可达性和碰撞规划。

因此当前成果仅可用于实时感知和候选抓姿观察，不得直接驱动机械臂。下一步优先实现 YOLO/工作区掩膜与多帧抓姿跟踪器。
