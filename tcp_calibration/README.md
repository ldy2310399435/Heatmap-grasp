# ESTUN S3-60 本地离线标定计算平台

职责划分明确：
- **工控机端**：完成示教触碰、读取关节角/法兰位姿、以及离线视觉点计算。
- **本机平台（`http://127.0.0.1:8775`）**：**不连接机械臂、不连接实时摄像头画面**，只负责接收数据（批量粘贴 / 上传文件 / 单条录入 / 可选 HTTP POST）、完成标定计算与误差报告导出。

## 启动方式（Windows）

```powershell
powershell -ExecutionPolicy Bypass -File "d:\埃斯顿比赛\ESTUN_ros_ws\tcp_calibration\start.ps1"
```

如需让工控机通过局域网直接 `POST /api/samples/add` 推送示教点，可改绑有线网卡 IP：

```powershell
python "d:\埃斯顿比赛\ESTUN_ros_ws\tcp_calibration\server.py" --host 192.168.10.20 --port 8775
```

## 四大功能页

1. **TCP 位置标定（四点 / 多点枢轴法）**：支持批量粘贴（空格/逗号/Tab、`P1: ...`、`ros2 topic echo /joint_states` YAML、JSON）、上传 `.csv/.txt/.json`、单条录入、离群点勾选剔除、3D 枢轴收敛可视化、残差柱状图、保存 JSON / 导出 CSV / 复制 URDF `Joint_e` XML。
2. **TCP 姿态标定（六点法，可选）**：输入示教参考法兰位姿及方向三点 `P0/P1/P2`，求解 `R(link6 → tcp)`。
3. **手眼外参无损换算**：将原基于 `link_e` 标定的手眼外参无损换算为 `link6 → camera_color_optical_frame`（推荐）与 `new_tcp → camera_color_optical_frame`，无需重拍标定板。
4. **任务区标定 & 离线视觉对比验收**：ChArUco 5×7 板（`100 × 140 mm`）建系及真实桌面高度计算 + 离线视觉点与工控机示教点误差对比报告。

## 单元测试

```powershell
python -m unittest discover -s "d:\埃斯顿比赛\ESTUN_ros_ws\tcp_calibration" -p "test_*.py" -v
```
