# ESTUN S3-60 手眼标定准备状态

更新日期：2026-10-27（路径与配置静态复核）

## 结论

软件侧准备已完成，采用眼在手上（Eye-in-Hand）方案：D435i固定在末端，ChArUco板固定在工作台。采集程序只读取图像、内参和机器人TF，不发送任何轨迹或末端I/O。

当前还不能直接开始求解，必须先打印并固定标定板，并在现场验证 `base_link -> link_e` 与真实机械臂姿态一致。

## 已完成

下列构建、测试和启动结果沿用此前记录；2026-10-27 本次未连接硬件或复跑 ROS。

- 新增ROS 2包：`src/estun_handeye_calibration`；
- 配置frame：`base_link`、`link_e`、`camera_color_optical_frame`；
- ChArUco识别、重投影误差检查、同步TF采样；
- 静止检查和相邻姿态差异检查；
- OpenCV TSAI/PARK/HORAUD/ANDREFF/DANIILIDIS多方法求解；
- 固定标定板在机器人基坐标系下的一致性误差计算；
- 独立新姿态验证服务；
- 默认 `publish_result_tf=false`，求解不会自动影响现有视觉TF；
- 合成数据单元测试：2项通过；
- WSL `colcon build`：通过；
- ROS节点启动冒烟测试：通过；
- A4标定板生成与检测自检：17个标记、24个ChArUco角点。

## 关键文件

- 使用说明：`src/estun_handeye_calibration/README.md`
- 参数配置：`src/estun_handeye_calibration/config/eye_in_hand.yaml`
- ROS启动：`src/estun_handeye_calibration/launch/eye_in_hand.launch.py`
- 当前打印板：`handeye_board/charuco_5x7_20mm_A4_300dpi.png`
- 当前打印板参数：`handeye_board/charuco_5x7_20mm_A4_300dpi.json`
- 原 30 mm 版本仅作备份；当前标定配置不可混用它。
- 节点、YAML 与打印板生成器的默认尺寸已统一为 20/15 mm。
- 单次采样脚本：`scripts/handeye_capture_safe.sh`，默认按脚本位置定位工作区，可用 `ESTUN_WORKSPACE` 指向其他已构建工作区。
- 调试图使用标准 `rqt_image_view` 查看，具体命令见使用说明。
- 采样数据位置：`~/ESTUN_ros_ws/handeye_data/session_日期_时间`

## 现场开始前必须完成

1. 打印标定板时选择100%/实际尺寸，关闭适合页面；
2. 实测多个方格边长均为20.0 mm；
3. 将打印纸完整贴合在刚性哑光平板上；
4. 把标定板牢固固定在工作台，全部采样与独立验证期间不得移动；
5. 确认D435i与末端安装刚性可靠、线缆不会拉动相机；
6. 确认急停、示教器手动低速模式和现场净空；
7. 确认工控机状态端口11002没有被其他ROS接收器占用；
8. 只启动 `rsp.launch.py` 和只读关节状态接收器，不启动轨迹发送器；
9. 检查 `/joint_states` 约10 Hz；
10. 检查 `tf2_echo base_link link_e` 随实机一致变化。

## 采样目标

- 建议18至25个姿态，最低12个；
- 需要明显的多轴旋转，不能只平移；
- 标定板占画面约30%至70%；
- 每次完全停止后再调用capture；
- 求解成功后用3至5个未参与求解的新姿态调用validate；
- 独立验证通过前，不写URDF、不发布静态TF、不启用 `publish_base_points`。

## 下一次操作入口

严格按照以下文档的“安全启动顺序”继续：

```text
C:\Users\Lenovo\Desktop\ESTUN_ros_ws\src\estun_handeye_calibration\README.md
```
