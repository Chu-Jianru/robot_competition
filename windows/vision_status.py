"""User-facing explanations for live vision observations."""

import sys


WAIT_REASONS = {
    "vision stale": "画面已过期，等待实时新帧。",
    "vision frame failed": "当前帧处理失败，等待下一张画面。",
    "waiting for camera": "等待手机画面。检查 USB 数据线和手机调试授权。",
    "waiting for field orientation": "暂未确认场地方向。让蓝、黄两区同时入镜。",
    "field calibration unavailable": "缺少可用的四角标定。当前为像素识别，可用菜单 1 标定。",
    "frame size differs from calibration": "当前画面尺寸与标定不一致。核对画面旋转和分辨率，必要时用菜单 1 重做标定。",
    "field seam missing (yellow top, blue bottom)": "未找到可靠的蓝黄分界线。检查两区是否入镜、黄区是否在上方。",
    "tag outside field": "Tag 投影超出贴边视差范围，请核对取景和四角标定。",
    "waiting for selected home side": "等待按已选己方颜色处理的新画面。",
    "pose jump or gap": "位姿跳变或有效帧间隔过长。等待车辆停稳及连续新位姿。",
    "invalid scene geometry": "场地或车位数据未通过策略校验。请核对取景和标定。",
}

TAG_REASONS = {
    "no_marker": "未识别到车顶 Tag。检查取景、遮挡和反光。",
    "id_mismatch": "画面中的 Tag 编号与车顶编号不符。",
    "multiple_markers": "识别到多枚同编号 Tag，无法确定车位。",
    "side_mismatch": "已识别 Tag，投影尺寸超过标定容差。检查 Tag 尺寸和相机机位。",
    "tag detector unavailable": "Tag 检测器出错，场地和红块识别继续。",
}

# OpenCV 的 Win32 HighGUI 用 ANSI 接口设置标题，中文会变成 GBK 乱码；
# 这里按窗口名找到 HWND 后走 SetWindowTextW。句柄按窗口名缓存，
# 首次调用时标题还是创建时的 ASCII 名字，之后标题已经变了只能靠缓存。
_HANDLES = {}


def vision_wait_reason(label, scene=None):
    if not label or label == "vision ready":
        return ""
    marker, _, problem = label.partition(": ")
    if marker.startswith("ID ") and problem in TAG_REASONS:
        reason = f"{marker} · {TAG_REASONS[problem]}"
    else:
        reason = WAIT_REASONS.get(label, label)
    if scene and scene.get("frame_size") and scene.get("calibration_size"):
        observed = "×".join(map(str, scene["frame_size"]))
        expected = "×".join(map(str, scene["calibration_size"]))
        reason += f" 当前 {observed}，标定 {expected}。"
    if scene and scene.get("tag_error"):
        reason += f" Tag 检测错误 · {scene['tag_error']}"
    if scene and scene.get("vision_frame_error"):
        reason += f" {scene['vision_frame_error']}"
    return reason


def _native_handle(window):
    """Return the cached Win32 HWND of a HighGUI window, or None."""
    if sys.platform != "win32":
        return None
    handle = _HANDLES.get(window)
    try:
        import ctypes

        user32 = ctypes.windll.user32
        if handle and user32.IsWindow(handle):
            return handle
        handle = user32.FindWindowW(None, window) or None
    except Exception:                 # noqa: BLE001 - 没有 Win32 或窗口尚未创建
        return None
    if handle:
        _HANDLES[window] = handle
    return handle


def _set_native_title(handle, message):
    """Set an HWND title through the wide-character API."""
    import ctypes

    ctypes.windll.user32.SetWindowTextW(handle, message)


def show_status_title(window, message):
    """用 Unicode 接口设置窗口标题，避免中文经过 ANSI 代码页变成乱码。"""
    import cv2

    handle = _native_handle(window)
    if handle:
        try:
            _set_native_title(handle, message)
            return
        except Exception:             # noqa: BLE001 - 退回 OpenCV 设置标题
            _HANDLES.pop(window, None)
    try:
        cv2.setWindowTitle(window, message)
    except cv2.error:
        pass
