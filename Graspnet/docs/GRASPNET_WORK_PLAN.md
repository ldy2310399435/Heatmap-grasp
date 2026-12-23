# ESTUN S3-60 + D435i + Z-EFG-C50 GraspNet 抓姿估计工作计划

更新日期：2026-08-29

## 1. 技术选型结论

采用官方经典模型 [graspnet/graspnet-baseline](https://github.com/graspnet/graspnet-baseline)，使用官方 RealSense 预训练权重 `checkpoint-rs.tar`。

本阶段只实现“抓姿感知与可视化”，不发送机械臂轨迹、夹爪、吸盘或伺服命令。

选择理由：

- 与教程路线一致，属于 GraspNet-1Billion 官方基线。
- 输入就是 RGB-D、深度内参、可选工作区 mask，适合 D435i。
- 输出包含抓取评分、夹爪宽度/高度/深度、3×3旋转矩阵、3D平移。
- 官方提供 RealSense 权重、NMS、Open3D 可视化和单视角模型自由碰撞过滤。
- 可与现有 YOLOv8-seg 结合：YOLO负责“抓哪个物体”，GraspNet负责“从哪个姿态抓”。

不选择 AnyGrasp 作为第一阶段：它不是本次“照搬经典官方基线”目标，而且授权、接口和复现路径不同。后续可以把它作为性能对照，不替代本阶段基线。

## 2. 当前系统评估

### 2.1 已满足

- WSL2 Ubuntu 22.04、Python 3.10、ROS 2 Humble。
- NVIDIA RTX 4060 Laptop GPU，显存 8188 MiB。
- NVIDIA 驱动 566.26；现有 PyTorch `2.5.1+cu121` 可识别 CUDA。
- D435i 的彩色、对齐深度、相机内参话题已经验证。
- YOLOv8-seg 已识别 10 类比赛物品，并能输出 mask、类别和相机坐标点。
- WSL 根文件系统约 942 GB 可用，足够放源码、CUDA工具链、权重和日志。
- 现有 `estun_vision` 已是纯感知节点，可作为 GraspNet 上游。

### 2.2 未满足/阻塞项

- WSL 当前没有 `nvcc`。官方基线需要编译 `pointnet2` 和 `knn` CUDA 扩展。
- `open3d`、`graspnetAPI` 尚未安装。
- 官方仓库 README 仍以 PyTorch 1.6 为基线，不能直接照抄到 RTX 4060/CUDA 12.1；需要现代环境兼容验证。
- 尚未下载官方 `checkpoint-rs.tar`。
- 相机到机器人 `base_link`/`link6` 的可信手眼变换尚未建立。
- URDF 中 `link_e` 仅是相对 `link6` 的固定偏移，SRDF 的 `<end_effector>` 被注释；真实 TCP 与夹爪碰撞几何尚未验证。
- Z-EFG-C50 实际最大开口约 50 mm，GraspNet 候选宽度必须按真实夹爪约束过滤。
- 今天开工时工控机有线网卡物理状态为 `Disconnected`、D435i 未连接；不影响离线安装和官方样例，但影响在线采集与实机验证。

### 2.3 兼容性策略

不修改现有 `~/venvs/estun_vision`，新建：

```text
虚拟环境：/home/lenovo/venvs/graspnet
上游源码：/home/lenovo/third_party/graspnet-baseline
API源码： /home/lenovo/third_party/graspnetAPI
权重：    /home/lenovo/models/graspnet/checkpoint-rs.tar
ROS封装： /home/lenovo/ESTUN_ros_ws/src/estun_graspnet
```

优先使用 PyTorch 2.1.x + CUDA 12.1 的隔离环境，并安装匹配的 CUDA Toolkit 12.1。若官方 CUDA 扩展编译失败，只对构建接口做最小兼容补丁，不改网络结构和权重格式。

所有大文件放 WSL `/home/lenovo`，不要放 `/mnt/c`；Windows C盘仅剩约21 GB。

## 3. 目标架构

```text
D435i RGB + aligned depth + CameraInfo
                  │
                  ├─────────────┐
                  ▼             ▼
           YOLOv8-seg      深度反投影点云
       类别/实例mask/ROI          │
                  └──────┬──────┘
                         ▼
               目标/料箱工作区点云
                         ▼
             GraspNet官方RealSense权重
                         ▼
       NMS → 分数阈值 → 碰撞过滤 → 宽度过滤
                         ▼
        camera frame 中的 Top-K 6D 抓姿候选
                         ▼
        RViz/浏览器/Open3D可视化（禁止执行）
                         ▼
              手眼标定与 TCP 修正
                         ▼
       base_link 抓姿 → MoveIt IK/碰撞/Plan-only
                         ▼
              安全门禁后的低速真机验证
```

抓姿到机器人目标的完整变换必须是：

```text
T_base_tcp = T_base_camera × T_camera_grasp × T_grasp_tcp_correction
```

在三个变换均经过验证前，禁止把候选位姿交给实机执行。

## 4. 分阶段任务与验收标准

### 阶段 A：官方环境和样例复现（0.5–2天）

任务：

1. 安装 CUDA Toolkit 12.1（仅WSL工具链，不安装/覆盖Windows显卡驱动）。
2. 创建独立 `graspnet` 虚拟环境。
3. 克隆官方 `graspnet-baseline` 和 `graspnetAPI`，记录固定 commit。
4. 安装 Open3D、SciPy、Pillow、tqdm 等依赖。
5. 编译并导入 `pointnet2`、`knn` CUDA扩展。
6. 下载官方 `checkpoint-rs.tar`。
7. 运行官方 `doc/example_data` demo。

验收：

- `nvcc --version` 与 PyTorch CUDA 主版本匹配。
- 两个自定义 CUDA 扩展可以 import。
- 官方示例能在 RTX 4060 上完成推理。
- 输出 Top-50 抓姿并能显示 Open3D 夹爪模型。
- 记录首次推理、稳定推理耗时和峰值显存；不预设实时性结论。

### 阶段 B：D435i 单帧离线适配（0.5–1天）

任务：

1. 保存一组真实 `color.png`、`depth.png`、内参和深度比例。
2. 将官方 demo 的文件读取改成 D435i 实测数据读取。
3. 使用对齐到彩色的深度，统一单位为米。
4. 加入深度有效性、范围、NaN/零值过滤。
5. 生成 `20000×3` 点云；点不足时按官方逻辑重复采样。
6. 对整个料箱工作区运行 GraspNet，并保存候选 `.npy`。

验收：

- 点云与RGB对齐，无明显镜像、轴交换或毫米/米错误。
- 候选平移落在真实点云附近。
- 候选接近方向和夹爪开口在Open3D中合理。
- 单帧重复运行无崩溃、无显存持续增长。

### 阶段 C：ROS 2 纯感知节点（1天）

新增包 `estun_graspnet`，订阅：

```text
/camera/camera/color/image_raw
/camera/camera/aligned_depth_to_color/image_raw
/camera/camera/color/camera_info
/estun/vision/detections
```

建议输出：

```text
/estun/graspnet/candidates_camera       候选位姿
/estun/graspnet/markers_camera          RViz夹爪/坐标轴
/estun/graspnet/debug_cloud             过滤后的点云
/estun/graspnet/status                  耗时、候选数、错误原因
```

建议新增接口包 `estun_interfaces`：

```text
GraspCandidate:
  Header header
  string label
  int32 class_id
  float32 score
  float32 width
  float32 height
  float32 depth
  geometry_msgs/Pose pose
  bool collision_free

GraspCandidateArray:
  Header header
  GraspCandidate[] candidates
```

验收：

- 节点断开相机、空深度、无目标时不会崩溃。
- 输出始终明确标注坐标系和时间戳。
- 默认只按请求或低频推理，避免无意义占满GPU。
- 节点中不存在轨迹、夹爪、吸盘或伺服发布器。

### 阶段 D：YOLO目标选择融合（1–2天）

任务：

1. YOLO mask 与深度图同步。
2. 由目标 mask 生成目标点云；必要时膨胀/腐蚀 mask。
3. 保留料箱工作区和目标附近环境点用于碰撞检测。
4. 将每个候选归属到最近目标实例，而不是相信 GraspNet `object_id`。
5. 支持按类别、置信度或比赛任务顺序选择目标。

原则：

- YOLO mask 用于目标选择，不应把所有环境点删掉；碰撞检测仍需料箱和邻近物体点云。
- 目标点云可用于候选归属，完整场景点云用于碰撞过滤。

验收：

- 两个相邻物体存在时，Top-K 候选归属到指定目标。
- 随机增加物体后无需改代码，只需改变任务目标。
- 目标短暂丢失时不输出旧抓姿作为新结果。

### 阶段 E：Z-EFG-C50几何适配（1–2天）

任务：

1. 实测最大/最小开口、指尖长度、厚度、高度、TCP和安装方向。
2. 第一版硬过滤：`0 < grasp_width <= 0.050 m`，随后加入安全余量。
3. 将官方虚拟夹爪碰撞几何替换/扩展为真实夹爪近似盒模型。
4. 计算 `T_grasp_tcp_correction`，统一 GraspNet 抓取坐标与机器人 `link_e/TCP`。
5. 为每个候选生成预抓取位姿：沿 approach 反向退出约定距离。
6. 加入料箱边缘、桌面和相机/线缆保守禁入区。

验收：

- 宽度超过真实夹爪能力的候选全部被拒绝。
- 可视化夹爪不穿过桌面、料箱壁、邻近物体或相机结构。
- TCP修正后，RViz夹爪模型与GraspNet虚拟夹爪方向一致。

### 阶段 F：手眼标定与坐标验证（1–2天）

由于相机安装在末端，按 eye-in-hand 路线标定 `T_link6_camera`（或明确的相机光学坐标系）。

任务：

1. 固化相机光学 frame 名称和机器人 TCP frame。
2. 采集多姿态标定数据，避免姿态共面或转角过小。
3. 求解并保存静态安装变换。
4. 用未参与求解的独立姿态验证，不以训练残差代替验证误差。
5. 发布 TF，但仍保持 `enable_hardware_output=false`。

建议准入指标（可根据现场标定板质量调整）：

- 固定目标的相机三维点重复标准差 ≤ 5 mm。
- 独立验证点转换到基座后的平移误差 ≤ 10 mm。
- 抓取坐标轴方向误差目标 ≤ 5°。

### 阶段 G：MoveIt Plan-only验证（1–2天）

任务：

1. 将 Top-K 从相机坐标变换到 `base_link`。
2. 为每个候选检查预抓取与抓取位姿的IK。
3. 先做静态场景碰撞，再做接近直线段碰撞。
4. 候选排序加入：GraspNet分数、碰撞、开口、IK、关节余量、路径长度。
5. 只发布规划请求和可视化结果，不执行。

验收：

- RViz中抓取位姿落在真实目标位置。
- 预抓取→抓取的接近方向符合夹爪和料箱空间。
- 不可达候选被过滤，并能说明原因。
- 首选候选连续多帧不发生大幅跳变。

### 阶段 H：低速真机抓取（2–4天起）

只有前述阶段全部通过后进行：

1. 空夹爪、无物体，验证预抓取位置。
2. 软质/轻质大物体，低速单步执行。
3. 接近→闭合→抬升→保持→放回，每一步人工确认。
4. 记录成功、滑落、碰撞、深度缺失和IK失败原因。
5. 最后扩展到随机物体和计时优化。

## 5. 比赛对象适配风险

| 对象类型 | GraspNet基线适配度 | 主要问题 | 处理方向 |
|---|---:|---|---|
| 不透明刚性盒、罐、杯 | 较高 | 遮挡、料箱壁碰撞 | YOLO mask + 完整场景碰撞 |
| 扳手、瓶装饮料等重物 | 中 | 抓姿不等于夹持力足够 | 夹爪反馈、夹持策略另行验证 |
| 透明玻璃杯 | 低 | D435i深度孔洞/错误 | 多视角、深度修复或专用回退策略 |
| 衣服、手套等柔性物体 | 低 | 基线假设刚性几何 | 边缘/最高点规则、专用模型或吸取策略 |
| 钉子、骰子等细小物体 | 中低 | 点云稀疏、20k全局采样淹没目标 | ROI加密采样、近距离视角、规则抓取 |
| 临时随机不透明刚体 | 中高 | 未见类别但几何可泛化 | 保留通用点云抓姿主链 |

结论：GraspNet适合作为“不透明刚性物体通用平行夹爪抓姿主模型”，但不能单独覆盖比赛全部物体。需要按物体属性设计回退策略。

## 6. 工作量与优先级评估

### 最小可演示成果

目标：D435i单帧 → GraspNet → Open3D/RViz显示Top-K，不控制机械臂。

预计：2–4个工作日。最大不确定性是旧CUDA扩展在PyTorch 2.x/CUDA 12.1下的编译。

### 可用于Plan-only的单目标链路

目标：YOLO指定物体 → 候选过滤 → 手眼变换 → MoveIt可达性和碰撞规划。

预计：7–12个工作日。

### 比赛级多物体稳定抓取

目标：覆盖随机物体、失败恢复、透明/柔性/小目标回退、连续计时运行。

预计：至少2–4周持续实机测试，不能只靠离线模型安装完成。

风险排序：

1. **高：坐标系/TCP/手眼误差。** 直接决定是否抓偏或碰撞。
2. **高：真实夹爪几何与官方虚拟夹爪不一致。** 必须做宽度和碰撞适配。
3. **中高：官方旧CUDA扩展兼容现代PyTorch。** 先独立复现，避免污染ROS环境。
4. **中高：透明、柔性和小物体的深度质量。** 需要回退方案。
5. **中：WSL USB/IP稳定性。** 相机重插后需要重新attach。
6. **中：推理时延和显存。** RTX4060推理硬件足够，但必须实测后才能定频率。

## 7. 今天建议执行的任务

今天只完成阶段A，最多开始阶段B：

1. 建立隔离目录和虚拟环境。
2. 安装匹配的CUDA Toolkit编译工具。
3. 克隆并固定官方仓库版本。
4. 编译CUDA扩展。
5. 下载RealSense权重。
6. 跑通官方样例并记录耗时、显存、候选数。
7. 若时间允许，保存一帧D435i RGB-D作为下一步输入。

今天不做：

- 不发布 `base_link` 抓姿。
- 不启动实机 MoveIt。
- 不点击 Execute。
- 不发送夹爪、吸盘或轨迹命令。
- 不用未标定的相机坐标驱动机械臂。

## 8. 阶段A完成判定

只有以下全部成立，才进入实时D435i适配：

- [ ] 独立 `graspnet` 环境创建成功。
- [ ] `nvcc`、PyTorch和CUDA扩展版本兼容。
- [ ] `pointnet2`、`knn`、`open3d`、`graspnetAPI` 均可import。
- [ ] `checkpoint-rs.tar`校验并成功加载。
- [ ] 官方样例推理完成且候选可视化方向合理。
- [ ] 已记录固定commit、包版本、耗时、显存和已做补丁。
- [ ] 整个阶段没有启动或控制实体机械臂。

