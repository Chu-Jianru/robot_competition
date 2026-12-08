# 红块检测训练

使用 YOLOv8n 训练单类 `red_block`，导出 ONNX 到 `windows/models/red_block.onnx`。原图、标注与来源清单见 [数据索引](../windows/test_data/README.md)。

## 双击入口

- [红块采帧.cmd](红块采帧.cmd) 打开手机预览，按 S 保存照片。ONNX 可用时会预填候选框。
- [红块框选标注.cmd](红块框选标注.cmd) 打开日常训练标注，默认编辑 `frames/labels.json`。也可以拖入其他 `frames` 目录，或把同目录的标注 JSON 拖到脚本上。
- [复核ONNX预标注.cmd](复核ONNX预标注.cmd) 打开本次模型全量预标的 `frames/labels.onnx-review.json`，从第一张待复核的照片继续。
- [训练红块模型.cmd](训练红块模型.cmd) 从已保存的 `frames/labels.json` 重新导出，然后启动本机 GPU 训练。

## 当前数据与模型

截至 2026-12-08，训练标注有 294 张已确认照片、6,089 个框，导出为 237 张训练图和 57 张验证图。本机 `red_block.onnx` 与 `training/runs/red_block_20261208_1523/weights/best.onnx` 一致。该模型为全部 294 张原图生成了 6,178 个候选框，复核进度以标注窗口显示为准。

ONNX 复核会保存到单独的标注文件。当前训练脚本固定读取 `frames/labels.json`，复核结果需要经过合并确认后才会用于训练。编号划分可能把同一场景的连拍分到训练和验证两边。模型在新场景中的表现需用未参与训练的照片验证。

## 采集、标注与导出

在仓库根目录使用现有环境，逐项执行所需操作。

```powershell
$robotPython = 'E:\scrcpy\scrcpy-win64-v5.0.1\.venv\Scripts\python.exe'
& $robotPython .\windows\collect_red_frames.py --scrcpy-dir 'E:\scrcpy\scrcpy-win64-v5.0.1' --manual --out .\windows\test_data\red_train_20261110
& $robotPython .\windows\label_boxes.py .\windows\test_data\red_train_20261110\frames
& $robotPython .\windows\export_yolo.py .\windows\test_data\red_train_20261110 --val-every 5
```

采集会打开相机，S 存帧、Q 退出，默认按蓝黄地面自动确定朝向。每批改变块堆、光照和遮挡，补充空场、只有车和红轮的负样本。取流客户端同时只开一个。

标注时左键拖框、右键删框，按 V 或 Enter 确认并保存当前图，P 上一张，U 取消确认，Z 撤销，D 清空，S 保存，Q 退出，+/- 缩放。只框可见红块，空场可确认为零框。保存失败会停在当前照片，按 S 重试保存。重新打开时从第一张待复核照片继续。

手机直拍导入用 `import_photos.py --src <照片目录> --out <数据集目录>`，批次合并用 `merge_dataset.py`，中心点转框用 `import_points.py`。具体参数可用各脚本的 `--help` 查看。默认只导出已确认的训练标注。

## 本机 GPU 训练

本机 RTX 4060 Laptop 8 GB，已配置 conda `pytorch_stable`（torch 2.9.0+cu126）。训练仅在本机执行。

```powershell
& '.\training\训练红块模型.cmd'
```

`train_launcher.py` 依次探测 `pytorch_stable`、`pytorch_gpu` 和当前解释器，选择 CUDA 可用的环境，并在 `.deps` 检查会遮蔽 CUDA 版的 torch 包。缺失补充依赖时按入口逻辑安装。

双击 `训练红块模型.cmd` 即可导出并训练。每次启动都会按已保存的人工复核结果重新导出，移除已删除或取消复核的旧样本，清除标签缓存并记录数据集指纹。默认起点为 `training/yolov8n.pt`。训练权重保存在 `training/runs/<本次运行>/weights/best.pt`，结束后自动导出并复制 ONNX。权重、zip、运行目录与依赖环境均由 Git 忽略。

备用 Colab 流程为 `training/打包训练集.cmd` 生成 `training/red_train_yolo.zip`，按 [colab_train.ipynb](colab_train.ipynb) 上传并训练，下载 ONNX 后放回模型目录。
