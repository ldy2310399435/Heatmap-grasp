# ESTUN 本地 IoU 评测平台

离线评测使用 `C:\Users\Lenovo\Desktop\estun_raw_data\single` 的 LabelMe 多边形标注。当前推理权重为 `C:\Users\Lenovo\Desktop\best.pt`。

## 启动

Windows PowerShell：

```powershell
& 'C:\Users\Lenovo\Desktop\ESTUN_ros_ws\iou_platform\start.ps1'
```

浏览器地址：<http://127.0.0.1:8772>。依赖复用已有 WSL Ubuntu-22.04 的 `/home/lenovo/venvs/estun_vision`，不需要安装新环境。`start.sh` 固定了本次数据集、权重和端口；迁移机器时修改该文件，或直接向 `server.py` 传入 `--data`、`--model`、`--port`。

## 使用

- 左侧按类别、评测状态或图片名筛选，再点击样本查看。
- 绿色是标准轮廓，蓝色是预测轮廓；可分别查看原图、标准、预测、叠加。
- 右侧可评测当前图或当前类别，顶部可评测整个数据集。
- 置信度默认0.25；改动后开始新评测会清除当前汇总，避免混合不同参数的结果。
- 顶部可导出 CSV 和完整 JSON；缓存保存在 `results/`，重启自动恢复默认置信度的评测结果。

## 实时摄像头

打开 <http://127.0.0.1:8772/live>，点击「开启摄像头」并在浏览器中授权。页面可选用浏览器识别到的摄像头。

实时页默认按模型识别类别从 `single` 自动匹配参考。将预测轮廓和同类参考轮廓中心对齐、等比例缩放，再取同类中 IoU 最高的样本。绿色轮廓为匹配的参考，表格列出类别、参考图片名、IoU 和置信度。自动分数表示对齐后的轮廓相似度，多实例时大分数显示已匹配实例的最低 IoU。

展开「手动指定参考（可选）」可选用库标注或定格绘制，按画面位置计算固定参考的重叠程度。点击「恢复自动匹配」即可返回自动模式。

页面约每 500 毫秒取一帧，上一帧处理完成后才提交下一帧。实时推理使用本机服务，置信度为 0.25。批量离线评测期间，实时页等待模型空闲。实时帧在内存中处理。

## 计算口径

- 分割预测采用 `imgsz=640`、NMS IoU=0.7；优先使用 CUDA，无 CUDA 时使用 CPU。NMS IoU 是预测过滤参数，与达标阈值0.75不同。
- 标准多边形和预测多边形均在原图尺寸上以四舍五入的整数像素栅格化。相同类别按 IoU 从高到低一对一匹配，正交集才匹配。
- 标准实例无匹配预测时 Mask IoU 记0；额外预测单独列出，不重复匹配标准实例。
- 同一类别且具有相同非空 LabelMe group_id 的多边形合并为一个实例；空 group_id 的各多边形分别计实例。
- 顶部平均 IoU 和达标率以已评测的**标准实例数**为分母，当前图大分数和左侧分数显示该图最低实例 IoU。未达标图片数与未达标实例数可以不同。
- Mask IoU≥0.75判定达标；BBox IoU另列供查看，不混入 Mask IoU 汇总。置信度不等于 IoU。
- 缓存键包含模型内容 SHA256、标注内容、图片大小及修改时间、推理置信度和实现版本。原始图片、标注和权重均不改写。

## 验证

```powershell
python -B -m unittest discover -s 'C:\Users\Lenovo\Desktop\ESTUN_ros_ws\iou_platform' -p test_scoring.py -v
```

首轮权重 `best(4).pt` 的逐实例结果保存在 `evaluation_report.json` 与 `evaluation_report.csv`。离线页面按当前模型的权重摘要读取缓存。
