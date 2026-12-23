# GraspNet 文件与 WSL 运行环境说明

路径与启动说明更新：2026-10-27（Asia/Shanghai）

下述软件环境验证记录保留自2026-09-11；本次更新未重新运行相机、模型推理或网络服务。

## 1. Windows 整理目录

GraspNet 可迁移内容已复制到：

```text
C:\Users\Lenovo\Desktop\ESTUN_ros_ws\Graspnet
├─ source
│  ├─ graspnet-baseline
│  └─ graspnetAPI
├─ models
│  └─ checkpoint-rs.tar
├─ integration
│  ├─ graspnet_browser_demo.py
│  ├─ graspnet_stream_protocol.py
│  ├─ replay_graspnet_stream.py
│  ├─ test_graspnet_stream_protocol.py
│  └─ wsl_graspnet_stream_server.py
├─ viewer
│  ├─ pixi.toml
│  ├─ pixi.lock
│  ├─ viewer.py
│  ├─ realtime_viewer.py
│  ├─ start-viewer.ps1
│  └─ start-realtime-viewer.ps1
├─ results
├─ docs
└─ WSL_GRASPNET_ENVIRONMENT.md
```

这里保存源码、官方权重、集成脚本、查看器源码/配置和已有结果，适合查看、备份和版本管理。

## 2. 仍保留在 WSL 中的运行环境

以下目录没有移动，也不应直接拖到 Windows NTFS 目录：

```text
GraspNet Python环境： /home/lenovo/venvs/graspnet
运行用baseline：      /home/lenovo/third_party/graspnet-baseline
运行用API：           /home/lenovo/third_party/graspnetAPI
运行用权重：          /home/lenovo/models/graspnet/checkpoint-rs.tar
离线输出：            /home/lenovo/graspnet_browser_result
```

其中 `/home/lenovo/venvs/graspnet` 约 6.6 GB，包含Linux解释器路径、软链接、PyTorch CUDA库以及针对RTX 4060编译的CUDA扩展。直接移动到 `/mnt/c` 或Windows目录会破坏虚拟环境，且NTFS上的大量小文件访问速度明显较慢。

Windows目录中的文件是可迁移副本；当前已经验证过的GraspNet/CUDA推理仍从上述Linux路径运行。

## 3. 已验证的软件环境

```text
WSL发行版：       Ubuntu-22.04
Python：          3.10
PyTorch：         2.1.2+cu121
torchvision：     0.16.2
CUDA Toolkit：    12.1
nvcc：            12.1.105
GPU：             NVIDIA GeForce RTX 4060 Laptop GPU
计算能力：        8.9（sm_89）
NumPy：           1.26.4
SciPy：           1.11.4
OpenCV：          4.10.0
Open3D：          0.18.0
Matplotlib：      3.5.1
graspnetAPI：     1.2.11
```

已验证项目：

- `torch.cuda.is_available()` 为 `True`；
- `pointnet2` 与 `knn` CUDA自定义算子已针对 `sm_89` 编译并通过测试；
- `pip check` 返回 `No broken requirements found`；
- `checkpoint-rs.tar` 可以按 `strict=True` 完整加载；
- checkpoint epoch为18，`model_state_dict`包含162个张量；
- 模型设备为 `cuda:0`。

## 4. 每次进入GraspNet环境

在Ubuntu 22.04终端执行：

```bash
source ~/venvs/graspnet/bin/activate
export CUDA_HOME=/usr/local/cuda-12.1
export PATH="$CUDA_HOME/bin:$PATH"
export TORCH_CUDA_ARCH_LIST=8.9
cd ~/third_party/graspnet-baseline
```

确认环境：

```bash
which python
python -c "import torch; print(torch.__version__); print(torch.cuda.is_available()); print(torch.cuda.get_device_name(0))"
```

预期Python路径：

```text
/home/lenovo/venvs/graspnet/bin/python
```

## 5. 官方模型权重

当前运行权重：

```text
/home/lenovo/models/graspnet/checkpoint-rs.tar
```

Windows备份：

```text
C:\Users\Lenovo\Desktop\ESTUN_ros_ws\Graspnet\models\checkpoint-rs.tar
```

这是GraspNet-Baseline官方公开提供的RealSense预训练权重。当前权重已经过网络结构严格加载验证，不需要为基础抓姿推理重新训练。

## 6. Windows Open3D 查看器说明

先前记录中已验证的Windows Pixi运行环境位于：

```text
C:\Users\Lenovo\Documents\Codex\2026-08-27\new-chat-2\open3d_windows_viewer\.pixi
```

该环境约2.2 GB，没有直接复制到新位置，因为Python/Pixi运行环境可能包含原始目录前缀。当前 `viewer` 中保存源码、`pixi.toml` 和 `pixi.lock`，启动脚本使用当前目录下的 `.pixi\envs\default\python.exe`。

首次准备当前目录的查看器环境，在Windows PowerShell执行（需要已安装Pixi并加入PATH）：

```powershell
pixi install --manifest-path 'C:\Users\Lenovo\Desktop\ESTUN_ros_ws\Graspnet\viewer\pixi.toml'
```

准备完成后，打开已有离线结果：

```powershell
& 'C:\Users\Lenovo\Desktop\ESTUN_ros_ws\Graspnet\viewer\start-viewer.ps1'
```

静态查看器和 `integration/replay_graspnet_stream.py` 默认读取相对于脚本位置的 `Graspnet/results`，可用 `--result-dir` 指向其他结果目录。实时查看器入口为 `viewer/start-realtime-viewer.ps1`，连接地址可用 `--host`、`--port` 覆盖。两份启动脚本在环境缺失时只显示准备命令，不会自动安装或启动服务。

WSL离线导出脚本仍默认输出 `~/graspnet_browser_result`，可通过 `--output-dir` 覆盖；需要在Windows查看时，将生成的 `scene.ply`、`grasps.npy` 复制到本项目的 `Graspnet/results`，或给查看器传入相应的 `--result-dir`。WSL baseline和权重分别通过 `--baseline-dir`、`--checkpoint-path`（实时服务使用 `--checkpoint`）覆盖；无需移动现有Linux虚拟环境。

在确认新查看器环境重新安装并测试成功前，不要删除原来的 `.pixi` 目录。

## 7. 使用边界

当前GraspNet链路已经完成模型推理、候选抓姿生成和Windows三维显示，但抓姿仍处于相机坐标系。手眼标定、目标实例mask筛选、跨帧稳定、MoveIt可达性和碰撞检查完成前，不得把GraspNet单帧Top-1直接发送给机械臂。

