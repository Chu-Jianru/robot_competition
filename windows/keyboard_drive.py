"""Windows 键盘遥控，直接设置 PWM 占空比。"""

from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import math
from pathlib import Path
import re
import time

from chassis_link import MIN_WHEEL_PWM, ChassisError, ChassisLink


DIRECTIONS = {
    "w": (1, 0, 0),
    "s": (-1, 0, 0),
    "a": (0, 0, 1),
    "d": (0, 0, -1),
    "q": (0, 1, 0),
    "e": (0, -1, 0),
}
PULSE_MS = 100
UPDATE_MS = 50
MAX_PERCENT = 100
PERCENT_STEP = 5
INITIAL_PERCENT = 80
CONNECT_TIMEOUT_S = 8.0
# 底盘失联后自动重连：固件的手动驱动租期只有 250 ms，链路一断车必定自己停，
# 所以主机可以放心反复重连；按键要重新按下才会再动，不会在重连瞬间窜车。
# 蓝牙断链后 Windows 重新建立 RFCOMM 常常要 10–30 s（尤其是底盘刚复位时），
# 所以给足次数，别一次连不上就放弃。
AUTO_RETRY_S = 3.0
AUTO_RETRIES = 8
# 每次失联记一行，便于事后按占空比/是否正在长按/连续掉线次数找规律。
DROP_LOG = Path(__file__).resolve().parent.parent / "log" / "keyboard_runs" / "drops.jsonl"


def log_drop(port, error, percent, holding, retries):
    """Append one JSON line per link loss; never let logging break control."""
    try:
        DROP_LOG.parent.mkdir(parents=True, exist_ok=True)
        record = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "port": port, "error": error,
                  "percent": percent, "holding": holding, "retries": retries}
        with DROP_LOG.open("a", encoding="utf-8") as handle:
            handle.write(json.dumps(record, ensure_ascii=False) + "\n")
    except OSError:
        pass


def control_window(link: ChassisLink, *, camera_args=None, reconnect=None) -> None:
    import tkinter as tk
    from tkinter import ttk

    root = tk.Tk()
    camera_worker = None
    camera_opening = None
    view = None
    connection_error = None
    reconnect_note = "按 R 重连底盘"
    connected = False
    connecting_at = time.monotonic()
    retry_at = None      # 下一次自动重连的时刻；None 表示没有安排重连。
    retries = 0          # 本轮连续自动重连次数，连上后清零。
    try:
        root.title("小车键盘遥控 · 直接 PWM")
        frame = ttk.Frame(root, padding=18)
        frame.pack(fill="both", expand=True)
        ttk.Label(frame, text="W / S  前进 / 后退     A / D  左转 / 右转").pack(anchor="w")
        ttk.Label(frame, text="Q / E  左移 / 右移     Z / X  提高 / 降低占空比").pack(anchor="w")
        ttk.Label(frame, text="短按点动，长按移动").pack(anchor="w", pady=(6, 0))
        ttk.Label(frame, text="空格停车 · R 重连底盘 · Esc 退出").pack(anchor="w")
        if camera_args is not None:
            camera_status = tk.StringVar(value="检测画面在后台启动")
            ttk.Label(frame, textvariable=camera_status).pack(anchor="w")
        status = tk.StringVar()
        ttk.Label(frame, textvariable=status, wraplength=530, justify="left").pack(anchor="w", pady=(12, 0))

        output_percent = INITIAL_PERCENT
        pressed = set()
        held_directions = {}  # Press time for each direction, in order.
        active_key = None
        manual_start_pending = False
        release_timer = None

        def cancel_tap():
            nonlocal release_timer
            if release_timer is not None:
                root.after_cancel(release_timer)
                release_timer = None

        def stop_motion():
            nonlocal active_key, manual_start_pending
            cancel_tap()
            active_key = None
            manual_start_pending = False
            held_directions.clear()
            if connected:
                link.stop()

        def send_target():
            return link.manual(*(output_percent * axis for axis in DIRECTIONS[active_key]))

        def start_motion(key):
            nonlocal active_key, manual_start_pending
            cancel_tap()
            active_key = key
            manual_start_pending = not send_target()

        def quit_window():
            stop_motion()
            root.quit()

        def press(event):
            nonlocal output_percent, link, connection_error, connecting_at, retry_at, retries
            key = event.keysym.lower()
            if key == "escape":
                quit_window()
                return "break"
            if key == "r":
                if key not in pressed and connection_error is not None and reconnect is not None:
                    link = reconnect()
                    connection_error = None
                    connecting_at = time.monotonic()
                    retry_at, retries = None, 0   # 手动重连优先，取消已排的队伍。
                pressed.add(key)
                return "break"
            if key in DIRECTIONS or key in ("z", "x", "space"):
                if key not in pressed:
                    pressed.add(key)
                    if not connected or not link.ready or link.error:
                        return "break"
                    if key == "space":
                        stop_motion()
                    elif key in DIRECTIONS:
                        if "space" not in pressed:
                            held_directions[key] = time.monotonic()
                            start_motion(key)
                    else:
                        step = PERCENT_STEP if key == "z" else -PERCENT_STEP
                        output_percent = max(MIN_WHEEL_PWM, min(MAX_PERCENT, output_percent + step))
                        if active_key in held_directions:
                            send_target()
                return "break"
            return None

        def release(event):
            nonlocal release_timer
            key = event.keysym.lower()
            pressed.discard(key)
            started_at = held_directions.pop(key, None)
            if key != active_key or started_at is None:
                return
            if held_directions:
                start_motion(next(reversed(held_directions)))
                return
            remaining = PULSE_MS - (time.monotonic() - started_at) * 1000
            if remaining > 0:
                release_timer = root.after(math.ceil(remaining), finish_tap)
            else:
                stop_motion()

        def finish_tap():
            nonlocal release_timer
            release_timer = None
            stop_motion()

        def lost_focus(_event):
            pressed.clear()
            stop_motion()

        def refresh_status():
            nonlocal manual_start_pending, connection_error, reconnect_note, connected
            nonlocal camera_opening, view, connecting_at, retry_at, retries, link
            if retry_at is not None and reconnect is not None and time.monotonic() >= retry_at:
                retry_at = None
                retries += 1
                connection_error = None
                connected = False
                connecting_at = time.monotonic()
                print(f"自动重连底盘（第 {retries}/{AUTO_RETRIES} 次）…", flush=True)
                link = reconnect()
            error, ready = link.error, link.ready
            if connection_error is None:
                if error or (not ready and connected):
                    connection_error = error or "底盘已断开或重启"
                elif not ready and time.monotonic() - connecting_at >= CONNECT_TIMEOUT_S:
                    connection_error = str(link.connection_timeout(CONNECT_TIMEOUT_S))
                elif ready and not connected and not link.supports_manual:
                    connection_error = "底盘固件缺少 CHASSIS_MANUAL，无法直接控制 PWM。"
                if connection_error is not None:
                    connection_error = connection_error.rstrip("。 ")
                    auto = reconnect is not None and "CHASSIS_MANUAL" not in connection_error
                    if auto and retries >= AUTO_RETRIES:
                        auto = False
                        reconnect_note = "自动重连已用尽 · 按 R 继续重连"
                    elif auto:
                        reconnect_note = f"按 R 立即重连 · {AUTO_RETRY_S:.0f} s 后自动重连"
                    else:
                        reconnect_note = ("核对底盘固件后按 R 重连" if "CHASSIS_MANUAL" in connection_error
                                          else "按 R 重连底盘")
                    effect = ("已请求停车，方向键已禁用" if connected else "方向键暂不可用")
                    holding = bool(held_directions) or active_key is not None
                    log_drop(link.port, connection_error, output_percent, holding, retries)
                    stop_motion()
                    connected = False
                    if auto:
                        retry_at = time.monotonic() + AUTO_RETRY_S
                    print(f"键盘遥控 {link.port} · {connection_error}。{effect}。{reconnect_note}。", flush=True)
                    if retries == 0:
                        hint = port_hint(connection_error)
                        if hint:
                            print(hint, flush=True)
            if camera_opening is not None and camera_opening.done():
                view = camera_opening.result()
                camera_opening = None
                if view is None:
                    camera_status.set("检测窗口未打开，键盘可单独使用")
                else:
                    try:
                        view.attach(root)
                    except Exception as error:
                        view.close()
                        view = None
                        camera_status.set("检测窗口显示失败，键盘可单独使用")
                        print(f"检测窗口显示失败：{error}", flush=True)
                    else:
                        camera_status.set("检测窗口只显示画面。按键前点一下本窗口")
                        print("检测窗口已打开。", flush=True)
            if connection_error or not ready:
                status.set(f"{link.port} · {connection_error}\n方向键已禁用 · {reconnect_note}" if connection_error
                           else f"正在连接 {link.port}…  ·  等握手完成后再按方向键")
                root.after(UPDATE_MS, refresh_status)
                return
            if not connected:
                connected = True
                retries = 0
                retry_at = None
                elapsed = time.monotonic() - connecting_at
                # 握手走的是「完整 CAPS」还是「缓存跳过 CAPS」，现场必须能分辨：
                # 前者说明缓存没生效，蓝牙一旦不稳就还会卡在同一条大回包上。
                via = ("跳过 CAPS 大回包（用缓存）" if link.caps_from_cache
                       else "完整 CAPS 查询")
                print(f"{link.port} 已就绪（{elapsed:.1f} 秒，握手：{via}），"
                      f"初始占空比 {INITIAL_PERCENT}%，范围 {MIN_WHEEL_PWM}–{MAX_PERCENT}%。", flush=True)
            if active_key is not None and not (link.manual_active or manual_start_pending):
                stop_motion()
            elif active_key in held_directions:
                if manual_start_pending:
                    # A new press can race the preceding STOP ack. Retry only while held.
                    manual_start_pending = not send_target()
                else:
                    link.renew_manual()
            state = ("长按控制中" if active_key in held_directions else
                     "点动中" if release_timer is not None else "可以操作")
            status.set(f"PWM 占空比 {output_percent}%   ·   {state}")
            root.after(UPDATE_MS, refresh_status)

        root.bind("<KeyPress>", press)
        root.bind("<KeyRelease>", release)
        root.bind("<FocusOut>", lost_focus)
        root.bind("<Button-1>", lambda _: root.focus_set())
        root.protocol("WM_DELETE_WINDOW", quit_window)
        if camera_args is not None:
            camera_worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="remote-view")
            camera_opening = camera_worker.submit(open_view, camera_args)
        root.after(0, refresh_status)
        root.mainloop()
    finally:
        try:
            if view is not None:
                view.close()
            elif camera_opening is not None:
                camera_opening.add_done_callback(close_unattached_view)
        finally:
            if camera_worker is not None:
                camera_worker.shutdown(wait=False)
            root.destroy()


def close_unattached_view(future):
    view = future.result()
    if view is not None:
        view.close()


def port_hint(message: str):
    """端口/链路失败时补一句可操作的排查提示。"""
    if "handshake" in message or "MODE/LAYOUT 握手" in message:
        if "一条回包都没收到" in message:
            return ("端口能打开但底盘一声不响：先确认底盘电池通电、ESP32 指示灯亮；"
                    "再在 Windows 蓝牙里断开 PushRobot-ESP32 后重新连接（必要时删除设备重新配对），"
                    "确认“传出”端口号没变；ESP32 插着 USB 时先拔掉只留蓝牙。")
        if "串口还没打开完成" in message:
            return ("Windows 还未打开蓝牙串口。关闭旧遥控、任务和轮速面板，确认底盘独立供电，"
                    "再重启 ESP32 并重连 PushRobot-ESP32；若端口变了，请用 --port 指定新的传出端口。")
        return ("底盘有回包但没走完握手：多半是回包卡在某个阶段（轮位或固件版本不符），"
                "先用菜单 9 的轮速面板连一次，核对 CAPS、LAYOUT 回读后再来。")
    if "设备超过" in message or "无应答" in message:
        return ("已连接的底盘停止回包，可能是蓝牙 SPP 掉线或底盘掉电。"
                "先检查供电并重连 PushRobot-ESP32；不用 --camera 可单独排查蓝牙。")
    if "could not open port" not in message and "PermissionError" not in message:
        return None
    return ("端口被占用或蓝牙串口还没释放：先关掉底盘工作台、轮速面板和任务/遥控窗口；"
            "仍不行就给 ESP32 断电重上，在 Windows 蓝牙里断开后重新连接再试；"
            "ESP32 插着 USB 时先拔掉只留蓝牙。")


def open_view(args):
    """打开检测视频窗口；取流或标定不可用时只报告原因，遥控照常可用。"""
    print("正在打开检测窗口（手机取流约需数秒）…", flush=True)
    try:
        from remote_view import RemoteView

        view = RemoteView.open(scrcpy_dir=args.scrcpy_dir, rotate=args.rotate,
                               calibration=args.calibration, detector=args.detector)
    except Exception as error:
        print(f"检测窗口未打开，仍可单独遥控：{error}", flush=True)
        return None
    return view


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM6", help="蓝牙传出串口（默认 COM6）")
    parser.add_argument("--layout", default="CBDA", help="左前、右前、左后、右后（默认 CBDA）")
    parser.add_argument("--pwm", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--camera", action="store_true",
                        help="同时打开检测视频窗口（需要手机 USB 和场地标定）")
    parser.add_argument("--scrcpy-dir", type=Path, help="scrcpy 5.0.1 目录（默认同任务入口）")
    parser.add_argument("--calibration", type=Path, help="场地标定（默认 windows/field_calib.json）")
    parser.add_argument("--rotate", default="90", choices=("0", "90", "180", "270", "auto"),
                        help="相机画面朝向；默认 90 与菜单 10/11/12 和现有场地标定一致，"
                             "auto 按蓝黄地面自动判断")
    parser.add_argument("--detector", choices=("auto", "hsv", "onnx"), default="auto",
                        help="红块来源；auto=有模型就用 onnx，否则 hsv")
    args = parser.parse_args()
    print("给车上电，关闭底盘工作台和自主任务后再连接。")
    port = args.port.strip().upper()
    if not re.fullmatch(r"COM[1-9]\d*", port):
        raise ValueError("请输入蓝牙传出端口，例如 COM6。")
    layout = args.layout.strip().upper()
    if sorted(layout) != list("ABCD"):
        raise ValueError("请按实物轮位输入 A、B、C、D 各一次。")

    link = None

    def connect():
        nonlocal link
        if link is not None:
            link.close()
        link = ChassisLink(port, layout=f"{layout} 1 1 1 1", strict=True, require_manual=True)
        print(f"正在连接 {port}，轮位 {layout}…", flush=True)
        link.start()
        return link

    try:
        control_window(connect(), camera_args=args if args.camera else None, reconnect=connect)
        return 0
    finally:
        if link is not None:
            link.close()


if __name__ == "__main__":
    from daily_tools import menu_text

    try:
        raise SystemExit(main())
    except (EOFError, KeyboardInterrupt):
        raise SystemExit(130)
    except (ChassisError, ValueError) as error:
        print(menu_text(str(error), 31), flush=True)
        hint = port_hint(str(error))
        if hint:
            print(menu_text(hint, 31), flush=True)
        raise SystemExit(1)
