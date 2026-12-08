# Windows 实机客户端

手机后置摄像头经 USB/scrcpy 取流，PyAV 解码，OpenCV/ONNX 识别场地、小车和红块，策略通过蓝牙 SPP 控制 ESP32。Python 3.12.2 与 scrcpy 5.0.1 的现有环境位于 `E:\scrcpy\scrcpy-win64-v5.0.1`。

日常使用双击 [日常工具](../tools/日常工具.cmd)。现场步骤、按键和故障处理统一见 [手机接入与自主清扫手册](../docs/手机接入与自主清扫手册.md)，终端调用见 [常用命令](../docs/常用命令.md)，进度见 [交接说明](../交接说明.md)。

## 模块

- [daily_tools.py](daily_tools.py) 组织菜单、USB 授权与取流占用检查。
- [usb_camera.py](usb_camera.py) 提供 scrcpy 采集，保留最新帧；[capture_hi.py](capture_hi.py) 提供预览、拍照和标定入口。
- [field_view.py](field_view.py) 保存四角透视标定；[pose_tag.py](pose_tag.py)、[tag_detector.py](tag_detector.py) 解码车顶标记并计算位置与朝向。
- [field_vision.py](field_vision.py) 负责地面分界、场内范围、红块归属和障碍提取；[calibrated_blocks.py](calibrated_blocks.py)、[red_blocks.py](red_blocks.py) 提供 HSV 检测。
- [onnx_blocks.py](onnx_blocks.py)、[detect_onnx.py](detect_onnx.py) 提供模型选择和推理；[block_tracks.py](block_tracks.py) 做重复合并、确认、平滑与短时保持。
- `run_task.py` 连接视觉、标定、策略与底盘。`sweep_policy.py` 实现默认开局、沿墙送出、逐群清扫及待机恢复，复用 `competition_policy.py` 的路径与安全逻辑。 [任务入口](run_task.py) · [策略源码](sweep_policy.py) · [策略说明](../docs/自主策略设计.md#windows-实机策略)
- [chassis_link.py](chassis_link.py) 负责握手、速度流、心跳与停车；[keyboard_drive.py](keyboard_drive.py)、[remote_view.py](remote_view.py) 提供遥控及检测窗口。
- [record_diag.py](record_diag.py)、[live_bench.py](live_bench.py) 记录连续帧与台架统计；[detect_field_batch.py](detect_field_batch.py)、[evaluate_field_batch.py](evaluate_field_batch.py) 处理照片批次。
- [verify_bench.py](verify_bench.py) 是换固件后的实车最小闭环：静止基线 → 前进脉冲 → 原地转向，只验「开环 `MECANUM_STREAM` 下 TLM 实测列有没有真实轮速」。注意开环时 TLM 的目标列和输出列恒为 0，只有实测列有意义。

## 配置与数据

- `field_calib.json` 为本机场地四角标定。菜单取流使用 `--rotate 90 --max-size 1280`，本机为 960×1280。机位、旋转、变焦或分辨率变化后重新标定。
- `task_drive.json` 可由菜单 11 生成。自主任务读取其中的端口和轮位，缺省为 COM6 / CBDA。
- `detection_flags.json` 保存菜单 14 的障碍开关，缺失时默认开启。
- `red_block_profile.json` 保存 HSV 配置。车顶 tag 默认读取 `tag_detector.TAG_ID`，当前为 `DICT_4X4_50`、ID 7、黑框 50 mm。
- [tags/aruco_4x4_50_50mm_A4.pdf](tags/aruco_4x4_50_50mm_A4.pdf) 为打印图纸，[make_tags.py](tags/make_tags.py) 为生成器。打印保持实际尺寸，标记上边朝车头，贴平并减少反光。
- [test_data/](test_data/README.md) 保存原图、标注与清单，[models/](models/README.md) 保存推理模型。`captures_hi/` 保存现场照片与诊断输出。

场地标定、运动参数、检测开关和新采集截图均为本机数据，由 Git 忽略。已有入库回归截图继续随仓库保存。

## 检测器

`onnx_blocks.build_detector()` 是任务、台架与连续帧诊断的共用选择入口。`--detector auto` 在模型文件存在时使用 ONNX，缺失时使用 HSV；`--detector hsv` 强制 HSV，`--detector onnx` 显式要求模型。`--onnx-device auto|gpu|cpu` 选择任务推理后端，启动日志显示实际后端。

场地模式经透视校正、围栏内沿裁剪、归属判断和重叠去重后交给策略。场地、Tag 和红块会分别显示。场地标定不可用时，显示原图上的像素识别。台架模式在 Tag 尺度可用时做毫米筛选。实时工具遇到 ONNX 初始化或推理错误会切换到 HSV。

**推送车道按堆取形心。** `sweep_policy.push_candidates()` 除了「贴着某一块」「两块之间」两类候选，还按 `clusters()` 分出的每一堆分别取横向形心（`_lateral_groups()`），并在评分里对「车道离这堆形心多远」给乘性奖励。车心（tag）走过的长带中央因此尽量穿过这一堆红块的中心。必须按堆分组取形心：对场地里全部块一起平均时，两小堆并排会让形心落在空档上，离每块 115–135 mm，一块都覆盖不到。

取图窗口在 USB 丢失时保留并后台重连。同一时间只启动一个相机客户端。菜单 13 的键盘遥控与相机分别运行。菜单 10 丢失可靠位姿或底盘连接时停车，待条件稳定后自动恢复并从当前位姿规划。自动恢复次数用尽后按空格手动恢复。默认不限时，传入 `--duration 90` 后暂停期间也继续计时。

校正图带 120 mm 边距（`FieldCalibration.margin_mm`，画布 1152×1152，场地仍为 960×960 居中）。车有高度，贴墙时车顶 tag、车身和贴墙红块会因视差越过标定出的地面四边形；裁剪到四边形内侧会把它们整块丢掉或把轮廓截短，使策略低估墙边那一堆。`warp()` 仍返回不带边距的场地视图供几何计算使用，`warp_bleed()` 返回带边距画布供 tag、红块和障碍检测使用。`pose_tag.detect` 的 `offset` 参数把画布像素换回场地坐标，`side_tol` 为 0.20（实测 tag 投影边长比标称值约大 9%–18%，车越靠边越大）。

模型训练、数据导入、标注与对比统一见 [训练说明](../training/README.md)。模型与 HSV 的正式对比和实机场景验收仍待完成。

## 依赖与离线检查

已有环境可直接使用。新环境安装 [requirements.txt](requirements.txt)，ONNX CPU 推理另装 `onnxruntime`；本机 GPU 配置见 [模型说明](models/README.md)。

在仓库根目录执行 Windows 离线测试，使用照片、合成输入与假串口。

```powershell
& 'E:\scrcpy\scrcpy-win64-v5.0.1\.venv\Scripts\python.exe' -B -m unittest discover -s windows -p 'test_*.py'
```

## 保留的联调工具

[nav_servo.py](nav_servo.py) 为定时 `MECANUM` 脉冲联调入口，含独立纯 Python `--sim` 模式。其 `mm_per_percent_second`、`deg_per_percent_second` 默认值仍需实测。[run_task.py](run_task.py) 通过 `MECANUM_STREAM` 直接发送策略生成的 PWM 占空比，[keyboard_drive.py](keyboard_drive.py) 通过 `MECANUM_MANUAL` 发送键盘选择的占空比。

自主清扫和键盘遥控移动时，混控后每个轮子的占空比绝对值须在 **60–100%**，停车时四轮归零。贴墙和微调为短驱动，可复用 250 ms 内的有效画面并重新检查净空。整体画面超出 350 ms 时停车。

ROS 适配位于 `src/`，Gazebo 模型位于 `competition_robot/`，h15 仿真保持暂停。现场标定与完整比赛能力的验收记录统一维护在根目录交接说明中。
