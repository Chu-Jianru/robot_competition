"""高分辨率取图 + 实时识别（tag / 红块）。

三种用法：
1) 取图：S 存图。传入 --calibrate-out 后，S 存图并在同一窗口点四角。
2) 台架自检（--bench）：不需要场地，用 tag 自身 50 mm 反推 mm/px，
   实时统计红块数量与等效边长、到 tag 的距离。
3) 场地模式（--config）：四角校正后测 tag 位姿，另开 "field view" 窗口。

本脚本只读画面，不发任何底盘指令。

用法：
    & 'E:\\scrcpy\\scrcpy-win64-v5.0.1\\.venv\\Scripts\\python.exe' windows\\capture_hi.py ^
        --scrcpy-dir 'E:\\scrcpy\\scrcpy-win64-v5.0.1' --rotate 90 --max-size 1280 --bench

按键：S 存图，R 旋转，Q 退出。拍照标定模式下，Q 从照片返回直播，Esc 从直播退出。
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from field_view import calibrate_image, save_preview  # noqa: E402
from field_vision import floor_geometry               # noqa: E402
from tag_detector import TAG_ID                           # noqa: E402
from usb_camera import RetryingCamera, UsbCamera          # noqa: E402
from vision_status import show_status_title, vision_wait_reason  # noqa: E402

ROTATIONS = {90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180,
             270: cv2.ROTATE_90_COUNTERCLOCKWISE}


def rotate(frame, angle: int):
    return cv2.rotate(frame, ROTATIONS[angle]) if angle else frame


def wait_first_frame(camera, timeout_s: float) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if camera.error:
            print(f"  采集线程报错：{camera.error}")
            return False
        frame, _received_at, sequence = camera.latest.get()
        if sequence > 0 and frame is not None:
            print("  首帧到达")
            return True
        time.sleep(0.05)
    print(f"  {timeout_s:.0f} s 内没有收到任何一帧。服务端最后几行：")
    for line in list(camera.logs)[-8:]:
        print(f"    {line}")
    return False


def open_camera(scrcpy_dir: Path, serial, sizes, fps: int, timeout_s: float):
    for index, size in enumerate(sizes):
        print(f"[{index + 1}/{len(sizes)}] 尝试 max_size={size} fps={fps} …")
        camera = UsbCamera(scrcpy_dir, serial, max_size=size, camera_fps=fps)
        try:
            camera.start()
        except Exception as exc:                       # noqa: BLE001
            print(f"  启动失败：{exc}")
            camera.close()
            continue
        print("  服务端已就绪，等待首帧 …")
        if wait_first_frame(camera, timeout_s):
            return camera, size
        camera.close()
        print(f"  max_size={size} 无画面，换下一档。")
    return None, None


def review_capture(image: np.ndarray, config_path: Path, window: str) -> None:
    cv2.setWindowTitle(window, "Photo | Click 4 corners | Enter save | Q live")
    calib = calibrate_image(image, config_path, window)
    if calib is None:
        return
    view = save_preview(image, calib, config_path)
    side = min(view.shape[0], 720)
    cv2.resizeWindow(window, side, side)
    cv2.setWindowTitle(window, "Calibrated field | Q live")
    cv2.imshow(window, view)
    while cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) >= 1:
        if cv2.waitKey(20) & 0xFF in (ord("q"), ord("Q"), 27):
            break


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scrcpy-dir", type=Path, default=Path(__file__).resolve().parent)
    parser.add_argument("--serial")
    parser.add_argument("--rotate", type=int, choices=(0, 90, 180, 270), default=90)
    parser.add_argument("--max-size", type=int, default=1280)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--timeout", type=float, default=10.0)
    parser.add_argument("--no-fallback", action="store_true")
    parser.add_argument("--out", type=Path, default=Path(__file__).resolve().parent / "captures_hi")
    parser.add_argument("--config", type=Path, help="field_view 标定文件；给出时启用场地位姿")
    parser.add_argument("--calibrate-out", type=Path, help="按 S 存图并标定，Enter 保存到该路径")
    parser.add_argument("--bench", action="store_true",
                        help="无场地台架自检：tag 边长自换算 mm/px，同时统计红块")
    parser.add_argument("--profile", type=Path,
                        default=Path(__file__).resolve().with_name("red_block_profile.json"))
    parser.add_argument("--tag-mm", type=float, default=50.0)
    parser.add_argument("--tag-id", type=int, default=TAG_ID)
    parser.add_argument("--min-mm", type=float, default=12.0, help="红块等效边长下限")
    parser.add_argument("--max-mm", type=float, default=32.0, help="红块等效边长上限")
    parser.add_argument("--detect-hz", type=float, default=12.0, help="识别频率，预览不降频")
    parser.add_argument("--detector", choices=("auto", "hsv", "onnx"), default="auto",
                        help="台架模式的红块来源，与 run_task 同一规则：auto=有模型就用 onnx")
    parser.add_argument("--onnx-model", type=Path,
                        default=Path(__file__).resolve().with_name("models") / "red_block.onnx")
    parser.add_argument("--onnx-device", choices=("auto", "gpu", "cpu"), default="auto")
    args = parser.parse_args()
    if args.calibrate_out and (args.bench or args.config):
        parser.error("--calibrate-out 不能与 --bench 或 --config 同时使用")

    calib = None
    if args.config:
        from run_task import observe, optional_calibration
        calib = optional_calibration(args.config)
    if calib:
        print(f"场地模式：{args.config} -> {calib.size}x{calib.size}，{calib.mm_per_px:.3f} mm/px")

    find_tag = None
    annotate_bench = None
    red_config = None
    detect_hsv = None
    bench_detector = None
    if args.bench or args.config:
        from onnx_blocks import build_live_detector
        bench_detector, bench_label = build_live_detector(args.detector, args.onnx_model, args.onnx_device)
    if args.bench:
        from bench_check import annotate as annotate_bench, find_tag
        from red_blocks import detect_red_blocks, filter_by_size_mm, load_red_config
        # Same detector rule as the competition entry point (run_task): with a
        # trained model present, --bench must show what the real run sees,
        # not the bare HSV path.
        detect_hsv = detect_red_blocks
        size_filter = filter_by_size_mm
        try:
            red_config = load_red_config(args.profile)
        except (OSError, ValueError, TypeError) as error:
            print(f"红块配置不可用，使用默认 HSV：{error}", flush=True)
        print(f"台架模式：红块检测 {bench_label}；"
              f"配置 {args.profile} (exists={args.profile.exists()})；"
              f"用 tag {args.tag_mm:.0f} mm 边长自换算 mm/px；"
              f"毫米筛 {args.min_mm:.0f}–{args.max_mm:.0f} mm")

    sizes = [args.max_size]
    if not args.no_fallback:
        for candidate in (1280, 960):
            if candidate < args.max_size and candidate not in sizes:
                sizes.append(candidate)

    print(f"输出目录：{args.out}")
    camera = RetryingCamera(lambda n: UsbCamera(args.scrcpy_dir, args.serial,
                                                max_size=sizes[n % len(sizes)], camera_fps=args.fps),
                            first_frame_s=args.timeout)

    rotation = args.rotate
    window = ("Live | S photo | Esc menu" if args.calibrate_out
              else "raw | S save | R rotate | Q quit")
    exit_keys = (27,) if args.calibrate_out else (27, ord("q"), ord("Q"))
    field_window = "field view | calibrated"
    saved = 0
    last_sequence = 0
    last_report = time.monotonic()
    frames_since_report = 0
    last_detect = 0.0
    min_detect_dt = 1.0 / max(1.0, args.detect_hz)
    pose, reason = None, "not_run"
    recognition_notice = None
    bench_stats: dict[str, object] = {}
    canvas_extra = None

    try:
        cv2.namedWindow(window, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(window, 640, 480)
        blank = np.zeros((480, 640, 3), np.uint8)
        cv2.putText(blank, "Waiting for USB camera", (18, 36),
                    cv2.FONT_HERSHEY_SIMPLEX, .7, (255, 255, 255), 2)
        cv2.imshow(window, blank)
        waiting = None
        camera.start()
        while True:
            frame, received_at, sequence = camera.latest.get()
            now = time.monotonic()
            if frame is None or now - received_at > 3.0:
                message = camera.error or vision_wait_reason("waiting for camera")
                if waiting != message:
                    waiting = message
                    show_status_title(window, f"等待手机画面 | {message}")
                    cv2.imshow(window, blank)
                key = cv2.waitKey(20) & 0xFF
                if key in exit_keys or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                    break
                if key in (ord("s"), ord("S")):
                    print(f"暂不能拍照 · {message}。等画面恢复后再按 S。", flush=True)
                continue
            if waiting is not None:
                waiting = None
                recognition_notice = None
                canvas_extra = None
                cv2.setWindowTitle(window, window)
            if sequence == last_sequence:
                if (cv2.waitKey(1) & 0xFF in exit_keys
                        or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1):
                    break
                time.sleep(0.01)
                continue
            first_frame = last_sequence == 0
            last_sequence = sequence
            frames_since_report += 1

            image = rotate(frame.to_ndarray(format="bgr24"), rotation)
            height, width = image.shape[:2]

            if now - last_detect >= min_detect_dt:
                last_detect = now
                if args.bench:
                    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
                    tag_error = None
                    try:
                        tag_pts, tag_id, side_px = find_tag(gray, args.tag_id)
                    except (AttributeError, cv2.error) as error:
                        tag_pts = tag_id = side_px = None
                        tag_error = str(error)
                    scale = args.tag_mm / side_px if tag_pts is not None else None
                    # HSV 的 detect_red_blocks 要 (image, config)，ONNX 的 detect
                    # 只要 image；两种签名在这里分开调用。
                    candidates = bench_detector.detect(image) if bench_detector is not None else None
                    if candidates is None:
                        candidates = detect_hsv(image, red_config)
                    if scale:
                        kept, rejected = size_filter(candidates, scale, args.min_mm, args.max_mm)
                    else:
                        kept, rejected = candidates, []
                    tag_center = tag_pts.mean(axis=0) if tag_pts is not None else None
                    sides = [b["side_mm"] for b in kept] if scale else []
                    dists = ([math.hypot(b["center_px"][0] - tag_center[0],
                                         b["center_px"][1] - tag_center[1]) * scale for b in kept]
                             if scale and tag_center is not None else [])
                    bench_stats = {
                        "side_px": side_px, "scale": scale, "candidates": len(candidates),
                        "blocks": len(kept), "rejected": len(rejected),
                        "median_mm": float(np.median(sides)) if sides else None,
                        "min_mm": float(min(sides)) if sides else None,
                        "max_mm": float(max(sides)) if sides else None,
                        "median_d": float(np.median(dists)) if dists else None,
                    }
                    canvas_extra = annotate_bench(image, tag_pts, tag_id, side_px,
                                                  scale or 0.0, kept, tag_center,
                                                  rejected=rejected)
                    floor = floor_geometry(cv2.cvtColor(image, cv2.COLOR_BGR2HSV))
                    if floor is not None:
                        cv2.polylines(canvas_extra, [np.rint(floor[0]).astype(np.int32)],
                                      True, (255, 255, 0), 2)
                    bench_notice = (f"Tag 检测失败 · {tag_error}。红块按像素显示。" if tag_error else
                                    f"未识别到 ID {args.tag_id}，红块按像素显示。" if not scale else
                                    f"ID {args.tag_id} 已识别，正在使用毫米筛选。")
                    if bench_notice != recognition_notice:
                        print(f"台架检测 · {bench_notice}", flush=True)
                        show_status_title(window, f"台架检测 | {bench_notice}")
                        recognition_notice = bench_notice
                if args.config:
                    scene, field_canvas, reason = observe(image, calib, now, detector=bench_detector,
                                                          detect_obstacles=False, tag_id=args.tag_id,
                                                          tag_mm=args.tag_mm)
                    pose = scene.get("tag_pose_mm")
                    if pose is not None:
                        cv2.putText(field_canvas, "x=%.1f y=%.1f h=%.1f" % pose, (12, 26),
                                    cv2.FONT_HERSHEY_SIMPLEX, .55, (0, 255, 0), 2)
                    cv2.imshow(field_window, field_canvas)
                    pose_notice = vision_wait_reason(reason, scene) or "场地分界和车顶位姿已就绪。"
                    if pose_notice != recognition_notice:
                        print(f"场地检测 · {pose_notice}", flush=True)
                        show_status_title(field_window, f"场地检测 | {pose_notice}")
                        recognition_notice = pose_notice

            display = canvas_extra if canvas_extra is not None else image
            dheight, dwidth = display.shape[:2]
            scale_preview = min(1280 / dwidth, 720 / dheight, 1.0)
            preview = display.copy() if scale_preview >= 1.0 else cv2.resize(
                display, (int(dwidth * scale_preview), int(dheight * scale_preview)),
                interpolation=cv2.INTER_AREA)
            age_ms = (now - received_at) * 1000
            fps_now = frames_since_report / max(1e-6, now - last_report)
            cv2.putText(preview, f"{width}x{height} | {fps_now:4.1f} fps | age={age_ms:.0f} ms | saved={saved}",
                        (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            if args.calibrate_out and first_frame:
                cv2.resizeWindow(window, preview.shape[1], preview.shape[0])
            cv2.imshow(window, preview)

            if now - last_report >= 1.0:
                parts = [f"{width}x{height}", f"{fps_now:4.1f} fps",
                         f"PC age={age_ms:5.0f} ms", f"saved={saved}"]
                if args.bench:
                    if bench_stats.get("scale"):
                        parts.append(f"tag {bench_stats['side_px']:.1f}px -> {bench_stats['scale']:.3f} mm/px")
                        if bench_stats.get("median_mm"):
                            parts.append(f"blocks={bench_stats['blocks']}"
                                         f"(x{bench_stats['rejected']} of {bench_stats['candidates']}) "
                                         f"side={bench_stats['median_mm']:.1f}mm "
                                         f"[{bench_stats['min_mm']:.1f}-{bench_stats['max_mm']:.1f}]")
                            if bench_stats.get("median_d"):
                                parts.append(f"d~{bench_stats['median_d']:.0f}mm")
                        else:
                            parts.append(f"blocks=0 (x{bench_stats['rejected']} of {bench_stats['candidates']})")
                    else:
                        parts.append(f"tag: not found | red={bench_stats.get('blocks', 0)} (px)")
                if args.config and not args.bench:
                    parts.append("tag x=%.1f y=%.1f h=%.1f" % pose if pose else reason)
                print(" | ".join(parts))
                last_report = now
                frames_since_report = 0

            key = cv2.waitKey(1) & 0xFF
            if key in exit_keys or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                break
            if not args.calibrate_out and key in (ord("r"), ord("R")):
                rotation = (rotation + 90) % 360
            elif key in (ord("s"), ord("S")):
                stamp = time.strftime("%H%M%S") + f"_{time.time_ns() % 1000:03d}"
                raw_path = args.out / f"hi_{stamp}_{width}x{height}.png"
                ok, buf = cv2.imencode(".png", image)
                if not ok:
                    print("编码失败，未保存")
                    continue
                try:
                    args.out.mkdir(parents=True, exist_ok=True)
                    buf.tofile(str(raw_path))
                except OSError as error:
                    print(f"照片保存失败，预览继续：{error}", flush=True)
                    continue
                print(f"已保存 {raw_path}")
                if canvas_extra is not None:
                    marked_path = args.out / f"hi_{stamp}_marked.png"
                    ok, buf = cv2.imencode(".png", canvas_extra)
                    if ok:
                        try:
                            buf.tofile(str(marked_path))
                        except OSError as error:
                            print(f"标注图保存失败，预览继续：{error}", flush=True)
                        print(f"已保存 {marked_path}")
                saved += 1
                if args.calibrate_out:
                    try:
                        review_capture(image, args.calibrate_out, window)
                    except (OSError, ValueError, cv2.error) as error:
                        print(f"场地标定未保存，预览继续：{error}", flush=True)
                    if cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                        break
                    cv2.resizeWindow(window, preview.shape[1], preview.shape[0])
                    cv2.setWindowTitle(window, window)
                    last_report = time.monotonic()
                    frames_since_report = 0
        return 0
    finally:
        camera.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        pass
    except Exception as exc:                       # noqa: BLE001
        print(f"ERROR: {exc}", file=sys.stderr)
        raise SystemExit(1)
