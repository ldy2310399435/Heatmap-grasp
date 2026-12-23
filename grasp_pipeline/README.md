# ESTUN S3-60 YOLO + GraspNet → MoveIt 抓取链路

基于 2026-12-21 实测标定参数（`tcp_calibration/results/calibration_params_final.yaml`）构建的端到端视觉抓取链路，包含：
- **去桌面点云 + 工作区裁剪**：利用标定出的桌面平面 `z_table = -41.91 mm`（+`6 mm` 余量）自动去除桌面点云；
- **YOLO 实例分割掩膜筛选**：只保留目标物体点云（`yoloPT(czx)/best(4).pt`）；
- **Z-EFG-C50 宽度 / 深度 / 轴向适配**：自动过滤超出 50 mm 行程的候选（`width <= 46 mm`）、对齐 GraspNet `+X` 接近轴到 TCP `+Z` 轴、支持深度偏置补偿；
- **多帧聚类防抖**：连续 3/5 帧位置和姿态一致才锁定抓姿（避免单帧 Top-1 跳变）；
- **防撞安全底面 + MoveIt 桌面碰撞盒**：硬限制指尖 `z_base >= -33.0 mm`，并自动向 MoveIt `/planning_scene` 注入 `calibrated_work_table` 碰撞体；
- **默认安全空跑（Plan-Only）**：必须显式传入 `--execute` 才会真机执行，且默认限速 `0.10`。

## 配置文件
- `config/grasp_pipeline.yaml`：集中管理 TCP、手眼外参、桌面高度、安全底面、Z-EFG-C50 行程与 `0=张开 / 1=闭合` 极性、放置点位。

## 启动顺序（WSL `Ubuntu-22.04`）

0. **硬件前置**：
   - 关闭本地 Windows 标定平台相机占用，并在管理员 PowerShell 执行 `usbipd attach --wsl Ubuntu-22.04 --busid 1-24`；
   - 启动 RealSense 相机节点（`640x480@15` FPS，开启 `align_depth.enable:=true`）；
   - 确保 MoveIt（`run_s360eco_demo.launch.py`）和 `/joint_states` 在线；
   - （可选）发布静态手眼 TF 以便 RViz 查看相机帧。

1. **终端 1 — 启动 YOLO 掩膜节点（`estun_vision` 虚拟环境）**：
   ```bash
   bash "/mnt/d/埃斯顿比赛/ESTUN_ros_ws/grasp_pipeline/launch_grasp_pipeline.sh" yolo
   # 指定类别示例：... yolo --target-class Mug
   ```

2. **终端 2 — 启动 GraspNet 规划节点（`graspnet` 虚拟环境）**：
   ```bash
   bash "/mnt/d/埃斯顿比赛/ESTUN_ros_ws/grasp_pipeline/launch_grasp_pipeline.sh" graspnet
   # 不使用 YOLO 掩膜（整桌去桌面点云直接抓）：... graspnet --no-yolo-mask
   ```

3. **终端 3 — 先做 Plan-Only 空跑验证（安全，不驱动实体）**：
   ```bash
   bash "/mnt/d/埃斯顿比赛/ESTUN_ros_ws/grasp_pipeline/launch_grasp_pipeline.sh" dryrun --once
   ```
   确认 RViz 中预抓取 → 接近 → 抬升 → 放置轨迹全部无碰撞且 `SUCCESS` 后，手持急停，再切真机低速执行：
   ```bash
   bash "/mnt/d/埃斯顿比赛/ESTUN_ros_ws/grasp_pipeline/launch_grasp_pipeline.sh" execute --once
   ```

## 单元测试

```powershell
python -m unittest discover -s "d:\埃斯顿比赛\ESTUN_ros_ws\grasp_pipeline" -p "test_*.py" -v
```
