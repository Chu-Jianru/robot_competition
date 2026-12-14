# Windows 实机客户端

手机后置摄像头经 USB/scrcpy 取流，PyAV 解码，OpenCV/ONNX 识别场地、小车和红块，策略通过蓝牙 SPP 控制 ESP32。Python 3.12.2 与 scrcpy 5.0.1 的现有环境位于 `E:\scrcpy\scrcpy-win64-v5.0.1`。

日常使用双击 [日常工具](../tools/日常工具.cmd)。现场步骤、按键和故障处理统一见 [手机接入与自主清扫手册](../docs/手机接入与自主清扫手册.md)，终端调用见 [常用命令](../docs/常用命令.md)，进度见 [交接说明](../交接说明.md)。

## 模块

- [daily_tools.py](daily_tools.py) 组织菜单、USB 授权与取流占用检查。
- [usb_camera.py](usb_camera.py) 提供 scrcpy 采集，保留最新帧；[capture_hi.py](capture_hi.py) 提供预览、拍照和标定入口。
- [field_view.py](field_view.py) 保存四角透视标定并由四角单应性自动反推相机 3D 机位；[pose_tag.py](pose_tag.py)、[tag_detector.py](tag_detector.py) 解码车顶标记并计算位置与朝向。
- [field_vision.py](field_vision.py) 负责地面分界、场内范围、红块归属和障碍提取；[calibrated_blocks.py](calibrated_blocks.py)、[red_blocks.py](red_blocks.py) 提供红块检测的应急回退。
- [onnx_blocks.py](onnx_blocks.py)、[detect_onnx.py](detect_onnx.py) 提供模型选择、推理及低置信度暗影红块复核；[block_tracks.py](block_tracks.py) 做重复合并、3 帧确认、平滑与短时保持。
- `run_task.py` 连接视觉、3D 视差校正、三维车轮误检过滤、策略与底盘。`sweep_policy.py` 实现两侧收集、实时目标对准、车底估计达到 9 块后逐群推向对方底墙、满载直送、侧移避块、贴墙有界纠偏、障碍感知终盘停靠及脱困恢复，复用 `competition_policy.py` 的路径与安全逻辑。 [任务入口](run_task.py) · [策略源码](sweep_policy.py) · [策略说明](../docs/自主策略设计.md#windows-实机策略)
- [chassis_link.py](chassis_link.py) 负责握手、速度流、心跳与停车；[keyboard_drive.py](keyboard_drive.py)、[remote_view.py](remote_view.py) 提供遥控及检测窗口。
- [record_diag.py](record_diag.py)、[live_bench.py](live_bench.py) 记录连续帧与台架统计；[detect_field_batch.py](detect_field_batch.py)、[evaluate_field_batch.py](evaluate_field_batch.py) 处理照片批次。

## 配置与数据

- `field_calib.json` 保存本机的场地四角和实测蓝黄分界线。实时画面找不到分界，但仍能确认线两侧地面颜色时，会沿用标定线。菜单取流使用 `--rotate 90 --max-size 1280`，本机为 960×1280。机位、旋转、变焦或分辨率变化后重新标定。
- `task_drive.json` 可由 `tools/日常工具.cmd --action task-config` 生成。自主任务读取其中的端口和轮位，缺省为 COM6 / CBDA。
- `detection_flags.json` 保存主菜单 7 的障碍开关，缺失时默认开启。
- `red_block_profile.json` 保存 HSV 回退配置。车顶 tag 默认读取 `tag_detector.TAG_ID`，当前为 `DICT_4X4_50`、ID 7、黑框 50 mm。
- [tags/aruco_4x4_50_50mm_A4.pdf](tags/aruco_4x4_50_50mm_A4.pdf) 为打印图纸，[make_tags.py](tags/make_tags.py) 为生成器。打印保持实际尺寸，标记上边朝车头，贴平并减少反光。
- [test_data/](test_data/README.md) 保存原图、标注与清单，[models/](models/README.md) 保存推理模型。`captures_hi/` 保存现场照片与诊断输出。

场地标定、运动参数、检测开关和新采集截图均为本机数据，由 Git 忽略。已有入库回归截图继续随仓库保存。

## 检测器

`onnx_blocks.build_detector()` 是任务、台架与连续帧诊断的共用选择入口。默认 `--detector auto` 优先使用 ONNX（主阈值 `0.25`，对 `0.14–0.25` 候选框按 HSV 红色占比 ≥ 15% 复核挽回贴墙暗影块），模型缺失、加载失败或推理报错时启用 HSV。`--onnx-device auto|gpu|cpu` 选择任务推理后端，启动日志显示实际后端。

场地模式经透视校正、围栏筛选、归属判断和重叠去重后交给策略。贴墙块的投影中心和可见轮廓都靠近围栏内沿时会保留，并在最近的内沿附近取样判断归属。场地、Tag 和红块会分别显示。场地标定不可用时，显示原图上的像素识别。台架模式在 Tag 尺度可用时做毫米筛选。实时工具遇到 ONNX 初始化或推理错误会切换到 HSV。

**推送车道按堆取形心。** `sweep_policy.push_candidates()` 除了「贴着某一块」「两块之间」两类候选，还按 `clusters()` 分出的每一堆分别取横向形心（`_lateral_groups()`），并在评分里对「车道离这堆形心多远」给乘性奖励。车心（tag）走过的长带中央因此尽量穿过这一堆红块的中心。必须按堆分组取形心：对场地里全部块一起平均时，两小堆并排会让形心落在空档上，离每块 115–135 mm，一块都覆盖不到。

取图窗口在 USB 丢失时保留并后台重连。同一时间只启动一个相机客户端。主菜单 6 的键盘遥控与相机分别运行。自主任务在画面有效但瞬时超龄（`< 0.85 s`）时只停等新帧不丢路线，持续丢失定位或底盘连接时暂停停车，待条件稳定后持续自动恢复（超过 8 次改为 1.0 s 退避，不永久停死），并从当前位姿续跑。默认 90 秒，暂停时计时继续。最后 10 秒优先停靠对方半区（存在障碍、车在己方半区且估计载物 ≥ 5 块时提前至最后 13 秒触发），到时请求停车。调试可传 `--duration 0` 取消限时。

校正图带 120 mm 边距（`FieldCalibration.margin_mm`，画布 1152×1152，场地仍为 960×960 居中）。`FieldCalibration.camera_position()` 由四角地面单应性反推相机 3D 机位，结合默认 150 mm 车顶 Tag 离地高度（`--tag-height-mm`，传 `0` 自动估算）与红块半高（10 mm）将车顶和红块同步压回地面平面。`warp()` 仍返回不带边距的场地视图供几何计算使用，`warp_bleed()` 返回带边距画布供 tag、红块和障碍检测使用。`pose_tag.detect` 的 `offset` 参数把画布像素换回场地坐标，`side_tol` 为 0.20。

模型训练、数据导入和标注见 [训练说明](../training/README.md)。模型在独立场景的评估和实车验收仍待完成。

## 依赖与离线检查

已有环境可直接使用。新环境安装 [requirements.txt](requirements.txt)，ONNX CPU 推理另装 `onnxruntime`；本机 GPU 配置见 [模型说明](models/README.md)。

在仓库根目录执行 Windows 离线测试，使用照片、合成输入与假串口。

```powershell
& 'E:\scrcpy\scrcpy-win64-v5.0.1\.venv\Scripts\python.exe' -B -m unittest discover -s windows -p 'test_*.py'
```

## 保留的联调工具

[nav_servo.py](nav_servo.py) 为定时 `MECANUM` 脉冲联调入口，含独立纯 Python `--sim` 模式。其 `mm_per_percent_second`、`deg_per_percent_second` 默认值仍需实测。[run_task.py](run_task.py) 通过 `MECANUM_STREAM` 直接发送策略生成的 PWM 占空比，[keyboard_drive.py](keyboard_drive.py) 通过 `MECANUM_MANUAL` 发送键盘选择的占空比。

自主清扫和键盘遥控移动时，混控后每个轮子的占空比绝对值须在 **60–100%**，停车时四轮归零。贴墙微脉冲（`wall_pulse`）可复用 250 ms 内的有效画面并重新检查净空，常规短驱动在 350 ms 内连续平滑下发；整体画面超出 350 ms 时严格停发运动指令。

ROS 适配位于 `src/`，Gazebo 模型位于 `competition_robot/`，h15 仿真保持暂停。现场标定与完整比赛能力的验收记录统一维护在根目录交接说明中。
