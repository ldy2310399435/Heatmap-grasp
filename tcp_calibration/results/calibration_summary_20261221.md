# ESTUN S3-60 标定结果汇总（2026-12-21）

完整结构化数据见同目录：
- `calibration_bundle_final.json`（三项标定总包）
- `calibration_params_final.yaml`（ROS 2 / GraspNet 参数格式）
- `tcp_6pts_real.json`（TCP 原始 6 点采样）
- `handeye_12pts_real.json`（手眼原始 12 组采样与求解）

## 1. 末端 TCP 标定（`link6 -> link_e`）
- 推荐 5 点解（剔除最大残差 P1，RMS `3.22 mm`，条件数 `12.91`）：
  - `xyz_mm`: `[28.20, 8.34, 256.27]`
  - `xyz_m`: `[0.028200, 0.008340, 0.256270]`
  - `rpy_rad`: `[0.0, 0.0, 0.0]`
- 全部 6 点解（RMS `3.97 mm`，条件数 `13.73`）：
  - `xyz_mm`: `[26.3234, 9.9613, 257.3856]`

```xml
<joint name="Joint_e" type="fixed">
  <origin xyz="0.028200 0.008340 0.256270" rpy="0 0 0"/>
  <parent link="link6"/>
  <child link="link_e"/>
</joint>
```

## 2. 眼在手上标定（`link6 -> camera_color_optical_frame`，PARK）
- 自标定 D435i `640x480` 内参：`fx=606.80, fy=607.09, cx=324.09, cy=239.82`（重投影 `0.20 px`）
- `xyz_mm`: `[-45.4512, -21.5481, 174.4839]`
- `rpy_deg`: `[1.8613, 4.0273, 94.3429]`
- `quat_xyzw`: `[-0.0147316, 0.0357878, 0.7324535, 0.6797161]`
- 固定板一致性：位置 RMS `11.20 mm`，姿态 RMS `1.82°`，最大夹角 `27.66°`
- 端到端 `id=8` 检查：`ΔX=-4.01 mm, ΔY=+30.76 mm, ΔZ=+1.75 mm`（后续实抓前如发现 Y 偏置可补采 4~5 组大转角 J6 精修）

```bash
ros2 run tf2_ros static_transform_publisher \
  --x -0.045451 --y -0.021548 --z 0.174484 \
  --qx -0.014732 --qy 0.035788 --qz 0.732453 --qw 0.679716 \
  --frame-id link6 --child-frame-id camera_color_optical_frame
```

## 3. 任务区与桌面高度标定（ChArUco 5×7，板厚 `6.0 mm`）
- 触碰角点（`base_link`, mm）：
  - `O`: `[-149.57, 496.11, -39.77]`
  - `Px`: `[-58.80, 493.18, -40.29]`
  - `Py`: `[-161.75, 615.03, -31.55]`
  - `Pd`: `[-48.25, 619.98, -32.05]`
- 4 点平面度误差：`-0.44 mm`
- 任务区坐标系 `base_link -> task_frame`：
  - `origin_mm`: `[-149.57, 496.11, -39.77]`
  - `rpy_deg`: `[3.9251, 0.3281, -1.8488]`
- 扣除 `6 mm` 板厚后真实桌面高度：
  - 均值：`z_table = -41.91 mm`（`-0.04191 m`）
  - 范围：近端 `-46.0 mm` ~ 远端 `-37.8 mm`
  - **推荐抓取指尖最低保护高度**：`z_min = -33.0 mm`（`-0.033 m`）
