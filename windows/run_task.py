"""Run the competition policy on Windows using the phone and Bluetooth SPP."""
from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass
from enum import Enum
import json
import math
from pathlib import Path
import re
import sys
from tempfile import NamedTemporaryFile
import threading
import time

import cv2
import numpy as np

from calibrated_blocks import detect_calibrated_blocks
from block_tracks import BlockStabilizer
from capture_hi import rotate
from chassis_link import (ChassisLink, STREAM_MIN_MS, STREAM_SEND_MARGIN_S, SlipMonitor,
                          bluetooth_ports, channel_pwm, wheel_pwm)
from daily_tools import saved_text
from detection_flags import obstacles_enabled
from field_view import FieldCalibration
from field_vision import (HSV, _obstacles, find_seam, floor_geometry, image_to_world,
                          rectified_floor_border, supports_seam)
from orientation import apply_rotation, decide_rotation, field_rotation
from pose_tag import detect
from red_blocks import detect_red_blocks
from tag_detector import TAG_ID, Marker, detect_markers, draw_tag_heading
from usb_camera import RetryingCamera, UsbCamera
from vision_status import show_status_title, vision_wait_reason

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "src" / "sweep_robot"))
from sweep_robot.competition_policy import wrap
from sweep_policy import (COLLECT_TARGET, FENCE_INNER, MOTION_HORIZON_S, OUTLINE, SHORT_HORIZON_S, SHORT_LEASE_S,
                          WALL_HORIZON_S, WALL_PULSE_S, SweepPolicy, estimate_motion, local, world)

DURATION = 90.0
MAX_AGE = 0.35
STREAM_RESERVE = STREAM_MIN_MS / 1000 + STREAM_SEND_MARGIN_S
# 短驱动（贴墙、微调、接近航点）复用同一帧的上限。旧实现要求「必须是全新帧」，
# 但实测 frame_age_ms 平均 172 ms、20% 超过 200 ms，根本做不到每 150 ms 换帧：
# 一局 52 次 `short drive needs new frame`，反复空等或判 HOLD 发 STOP，形成
# 「停一下、动一下」的抖动，把蓝牙往返量抬高三成以上。
# 取 250 ms：仍明显严于 MAX_AGE(350 ms)，净空判据本身不放宽，只是允许
# 同一帧在还够新时再确认一次。
SHORT_REUSE_AGE_S = .250
# 非短驱动的运动指令最少要覆盖多久：固件租期上限 150 ms + 续期间隔 75 ms +
# 停止余量 40 ms，再按最慢的 4 Hz 画面留余量，取 340 ms。
#
# 背景：画面送达时已经过了 150–250 ms，按「最新画面 + MAX_AGE(350 ms)」算出来的
# 租期只剩 60–135 ms；续期 75 ms 才排一次，租期守卫在 30–50 ms 后就发 STOP，
# 于是每一帧都变成「发一条 STREAM → 30–50 ms 后 STOP → 下一帧再 STREAM」。
# 实机 2026-12-01 10:12 那局 400 条串口记录里有 104 条 STREAM、36 次守卫 STOP，
# 每次停车固件还要回 `STOPPED` 加四条 `ENC`，蓝牙回包队列就是这样被顶满的。
#
# 这只改「允许续期到什么时候」，不放松停车：固件租期仍封顶 150 ms，画面真的
# 停了会走 `fresh()` 的 HOLD 分支主动停车，链路断掉则最后一条租期到点自停。
MIN_STREAM_SPAN_S = .34
# 蓝牙掉线后自动重连：固件连续驱动租期只有 150 ms，链路一断车必定自己停，
# 所以主机可以放心反复重连。Windows 重建 RFCOMM 常常要 10–30 s，给足次数。
AUTO_RETRY_S = 3.0
AUTO_RETRIES = 8
# 端口打不开（Windows 错误 121「信号灯超时时间已到」）时翻倍退避：
# 那个状态下每 3 s 敲一次 open 只会把蓝牙栈越搅越乱。
RETRY_BACKOFF_MAX_S = 30.0
# --record 的上限：一局 90 s 按 0.4 s 一帧约 225 张，留足余量但不至于写满磁盘。
RECORD_MAX_FRAMES = 900
# 暂停后条件自行满足时自动恢复，不再等人工按空格；留一小段沉降时间，
# 避免刚恢复就抢在停车回执和稳定位姿之前发车。比赛期间绝不因恢复次数上限永久停机；
# 连续抖动超过 AUTO_RETRIES 次时改用更长沉降间隔（AUTO_RESUME_BACKOFF_S）温和退避。
AUTO_RESUME_DELAY_S = 0.5
AUTO_RESUME_BACKOFF_S = 1.0
# 画面本身有效且相机无报错时，短暂超过 MAX_AGE（如 vision_ms≈175 ms 导致
# frame_age_ms 偶发 355–380 ms）只通过 fresh() 保持停车等待下一帧，不立刻
# 触发任务暂停和丢弃路线；持续超过 STALE_PAUSE_S 才按真正断流暂停。
STALE_PAUSE_S = 0.85
# 恢复前要求连续稳定帧数。每帧约 33 ms（30 Hz）。它发生在停车冷却期内，
# 通常不单独拖长恢复时间；调小会在位姿抖动时带偏起步方向，不建议动。
STABLE_FRAMES = 3
# 90 秒到点后的收尾：显式停车并等回执，超时不阻塞退出。
FINISH_STOP_TIMEOUT_S = 1.5
# 一次「暂停 → 自动恢复」的固定时间成本（秒），仅供估算和日志，不参与判断。
# 真实链路里这些项是相互重叠的，取最长者而非求和：
#   停车冷却 cooldown_s(1.05)：固件要求 STOP 后至少隔这么久才接受新动作，期间
#     link.busy 为 True，ready 不可能成立 —— 这是真正的下限；
#   稳定帧 STABLE_FRAMES × 33 ms 与沉降 AUTO_RESUME_DELAY_S 都在冷却期内完成；
#   恢复后策略还要 retry_at(0.18) 才能重新选路，发生在恢复之后。
# 所以恢复到「可以重新出发」≈ 1.05 + 0.18 ≈ 1.23 s，再出第一条指令还要多几帧。
# 画面抖一次就花掉这么久；90 秒内每抖 5 次约损失 7% 比赛时间。
PAUSE_COST_S = 1.05 + .18
# 位姿跳变要连续这么多帧才停车：单帧误识别只丢一帧，不值得付一次暂停的代价
# （一次暂停至少 1.23 s，还可能触发蓝牙重连，实测吃过 17.6 s）。
POSE_JUMP_LIMIT = 2


class TaskState(str, Enum):
    """自主清扫任务的显式状态。

    以前这些状态只能从 ``started/paused/ready`` 等布尔量的组合里推出来，
    空转时无法从日志判断到底停在哪一步。现在每次转移都写进诊断日志。
    """
    WAITING = "waiting"          # 等画面、等稳定位姿、等底盘握手
    READY = "ready"              # 条件齐备，等空格发车
    STARTING = "starting"        # 已按空格，等新帧和停车回执把指令递出去
    RUNNING = "running"          # 正在按策略下发指令
    PAUSED = "paused"            # 已停车，等条件恢复（自动或按空格）
    FINISHED = "finished"        # 90 秒到时，已停车


BLOCK_OVERLAP_LIMIT = .70
WHEEL_OVERLAP_LIMIT = .80
WHEEL_PARALLAX_OVERLAP_LIMIT = .60
WHEEL_OUTER_PAD_M = .008
WHEEL_HEIGHT_M = .065
OPPONENT_WHEEL_CONTACT_MM = 5.
OPPONENT_WHEEL_CONTACT_FRACTION = .16
WINDOW = "Push Block Robot"
# 窗口标题只放英文短状态：中文长句会占满标题栏（Windows 上还会被截断），
# 详细原因留在画面顶栏和控制台里。
WINDOW_TITLE = "Push Block Robot"
TASK_LOG_DIR = HERE.parent / "log" / "task_runs"
DRIVE_CONFIG_PATH = HERE / "task_drive.json"
# 无明显放大时允许的 Tag 投影边界余量。
TAG_EDGE_TOLERANCE_MM = 60.0
SEAM_HOLD_S = .8
# 视差校正参数：车顶 Tag 离地较高，侧拍/端拍时会沿远离相机方向投影偏移；
# 用四角单应性反推的 3D 机位 + 车顶 Tag 实测离地高度（默认 150 mm，传 0 时自动按 Tag 放大率）压回地面坐标。
DEFAULT_TAG_HEIGHT_MM = 150.0
BLOCK_HALF_HEIGHT_M = .010
PARALLAX_RATIO_MAX = .35
TAG_SIDE_HISTORY_MAX = 15
# 贴墙块的投影中心和可见轮廓都须靠近围栏内沿。两项余量覆盖一个约 20 mm
# 红块的尺度，以及贴墙时的视差和遮挡。
BLOCK_WALL_CENTER_MM = 25.0
BLOCK_WALL_CONTOUR_MM = 12.0
# Roof tag sits ahead of chassis centre and right of its lateral midpoint.
# These outlines follow the observed real car in tag-relative metres (forward, left).
ROBOT_OUTLINE = np.array(OUTLINE)
# Wheels and bumpers sit below the tag plane and can project outside the template.
OBSTACLE_OUTLINE_PAD_MM = 18
OBSTACLE_OWN_RADIUS_MM = 1000 * np.linalg.norm(ROBOT_OUTLINE, axis=1).max() + OBSTACLE_OUTLINE_PAD_MM
ROBOT_WHEELS = (
    np.array([(-.014, .052), (-.014, .101), (-.144, .101), (-.144, .052)]),
    np.array([(-.014, -.071), (-.014, -.031), (-.144, -.031), (-.144, -.071)]),
    # Two exposed wheel regions measured from the Dec 1 wall-side captures.
    np.array([(.015, .085), (.015, .132), (-.036, .132), (-.036, .085)]),
    np.array([(-.043, .092), (-.043, .132), (-.087, .132), (-.087, .092)]),
)
# Symmetric wheel footprints in tag-relative (forward, left) metres for 3D
# parallax projection, keeping the central intake channel and front brush clear.
WHEEL_PRISMS = (
    np.array([(.002, .050), (.002, .113), (-.154, .113), (-.154, .050)], dtype=np.float64),
    np.array([(.002, -.089), (.002, -.031), (-.154, -.031), (-.154, -.089)], dtype=np.float64),
)


@dataclass(frozen=True)
class DriveConfig:
    port: str = "COM6"
    layout: str = "CBDA"

    def __post_init__(self):
        if not isinstance(self.port, str) or not re.fullmatch(r"COM[1-9]\d*", self.port):
            raise ValueError("请输入蓝牙传出串口，例如 COM6")
        if not isinstance(self.layout, str) or sorted(self.layout) != list("ABCD"):
            raise ValueError("轮位必须为本车实测的 FL/FR/RL/RR 四路顺序")

    @classmethod
    def load(cls, path=None):
        if path is None:
            if not DRIVE_CONFIG_PATH.is_file():
                return cls()
            path = DRIVE_CONFIG_PATH
        settings = json.loads(path.read_text(encoding="utf-8"))
        return cls(settings["port"], settings["layout"])


def configure(args, calib):
    from calibrate_drive import measure_drive

    port = input("蓝牙传出端口 [COM6]：").strip().upper() or "COM6"
    layout = input("已核对的 FL/FR/RL/RR 轮位 [CBDA]：").strip().upper() or "CBDA"
    if not re.fullmatch(r"COM[1-9]\d*", port) or sorted(layout) != list("ABCD"):
        raise ValueError("请核对蓝牙传出端口和四轮通道顺序")
    # 标定只在空场执行，检测开启时额外检查近车障碍。
    check_obstacles = args.obstacles
    vision = task_vision(args, calib, keep_source=check_obstacles, detect_obstacles=check_obstacles)
    vision.home_side = "blue"
    link = ChassisLink(port, layout=f"{layout} 1 1 1 1", strict=True,
                       require_speed_stream=True, stream_pipeline=True)
    measured = measure_drive(vision, link, layout, MAX_AGE, STREAM_RESERVE,
                             check_obstacles=check_obstacles)
    if measured is None:
        return 130
    gains, limit, signs = measured
    forward, left, turn = gains
    settings = dict(port=port, layout=layout, forward_counts_per_mm=forward,
                    left_counts_per_mm=left, turn_counts_per_deg=turn,
                    max_wheel_counts_per_s=limit, encoder_signs=signs)
    path = args.config or DRIVE_CONFIG_PATH
    pending = path.with_suffix(path.suffix + ".tmp")
    pending.write_text(json.dumps(settings, indent=2) + "\n", encoding="utf-8")
    pending.replace(path)
    print(saved_text(f"已保存 {path}"))
    return 0


def load_calibration(path):
    if not path.is_file():
        raise ValueError("缺少场地标定。选 1 按 S 拍完整场地，点四个地面内角后按回车保存")
    calib = FieldCalibration.load(path)
    corners = calib.corners
    if (calib.field_mm != 1200 or calib.size != 960 or not calib.source_size
            or len(calib.source_size) != 2 or corners.shape != (4, 2)
            or not np.isfinite(corners).all() or not cv2.isContourConvex(corners)
            or cv2.contourArea(corners, oriented=True) < 100
            or np.any(corners < 2) or np.any(corners >= np.array(calib.source_size) - 2)):
        raise ValueError("请选 1 按 S 拍完整的 1.2 m 场地，重新点四个地面内角后按回车保存")
    return calib


def optional_calibration(path):
    try:
        return load_calibration(path)
    except (OSError, ValueError, TypeError, KeyError, cv2.error) as error:
        print(f"场地标定不可用，继续独立识别：{error}", flush=True)
        return None


def project_robot_outline(points, pose, mm_per_px, *, offset=0.0, tag_mm=50.):
    yaw = math.radians(pose.heading_deg)
    c, s = math.cos(yaw), math.sin(yaw)
    # Image y increases downwards; the tag gives the local projected scale.
    pixels_per_metre = 1000 * pose.side_mm / (tag_mm * mm_per_px)
    center = np.asarray(pose.center_px, np.float32) + offset
    return np.float32(center + pixels_per_metre * (points @ [[c, -s], [-s, -c]]))


def project_wheel_prisms(pose, calib, tag_parallax, camera_pos, *, offset=0.0):
    """Project symmetric 3D wheel prisms spanning z in [0, WHEEL_HEIGHT_M] onto the canvas."""
    half = calib.field_mm / 2000.0
    metres = calib.mm_per_px / 1000.0
    cx, cy, cz = camera_pos
    tx_m = pose.x_mm / 1000.0 - half
    ty_m = pose.y_mm / 1000.0 - half
    gx = tx_m - tag_parallax * (tx_m - cx)
    gy = ty_m - tag_parallax * (ty_m - cy)
    yaw = math.radians(pose.heading_deg)
    c, s = math.cos(yaw), math.sin(yaw)
    polygons = []
    for prism in WHEEL_PRISMS:
        world_x = gx + prism[:, 0] * c - prism[:, 1] * s
        world_y = gy + prism[:, 0] * s + prism[:, 1] * c
        pts = []
        for z in (0.0, WHEEL_HEIGHT_M):
            scale = z / (cz - z)
            img_x = world_x + scale * (world_x - cx)
            img_y = world_y + scale * (world_y - cy)
            px = offset + (half + img_x) / metres
            py = offset + (half - img_y) / metres
            pts.append(np.column_stack([px, py]))
        hull = cv2.convexHull(np.vstack(pts).astype(np.float32)).reshape(-1, 2).astype(np.float32)
        polygons.append(hull)
    return polygons


def parallax_ratio(side_mm, tag_mm, camera_pos=None, tag_height_mm=None):
    """Return h / Cz contraction ratio for projecting an elevated roof tag onto z=0."""
    if camera_pos is None:
        return 0.0
    _cx, _cy, cz = camera_pos
    if tag_height_mm is not None and tag_height_mm > 0. and cz > .25:
        return min(PARALLAX_RATIO_MAX, max(0.0, (tag_height_mm / 1000.0) / cz))
    if side_mm is not None and tag_mm > 0. and side_mm > tag_mm * 1.005:
        return min(PARALLAX_RATIO_MAX, max(0.0, 1.0 - tag_mm / side_mm))
    return 0.0


def tag_ground_position(pose, calib, bias, tag_mm, *, tag_height_mm=None, side_mm=None):
    """Project an elevated roof tag back to its ground footprint (z=0)."""
    half = calib.field_mm / 2000
    x_proj, y_proj = pose.x_mm / 1000 - half, pose.y_mm / 1000 - half
    camera_pos = calib.camera_position() if hasattr(calib, "camera_position") else None
    eff_side = side_mm if side_mm is not None else pose.side_mm
    ratio = parallax_ratio(eff_side, tag_mm, camera_pos, tag_height_mm)
    if camera_pos is not None and ratio > 0.:
        cx, cy, _cz = camera_pos
        x = x_proj - ratio * (x_proj - cx)
        y = y_proj - ratio * (y_proj - cy)
    else:
        x, y = x_proj, y_proj
    raw_excess = max(abs(x_proj), abs(y_proj)) - half
    excess = max(abs(x), abs(y)) - half
    # An elevated tag also projects larger. Use its observed scale as evidence
    # for the additional edge allowance, bounded by the calibrated canvas.
    magnification = max(0., eff_side / tag_mm - 1.)
    allowance = max(TAG_EDGE_TOLERANCE_MM / 1000,
                    min(calib.margin_mm / 1000, half * magnification + .015))
    if excess >= allowance:
        return None, False
    if abs(x) > FENCE_INNER or abs(y) > FENCE_INNER:
        # Keep the display and wheel masks on the actual image projection.
        # Give the planner a wall-contact position strictly inside FENCE_INNER.
        x = math.copysign(FENCE_INNER, x) if abs(x) > FENCE_INNER else x
        y = math.copysign(FENCE_INNER, y) if abs(y) > FENCE_INNER else y
    return (x, y - bias, math.radians(pose.heading_deg)), (raw_excess > 0. or excess > 0.)


def is_wheel_detection(contour, center, wheels, *, overlap_limit=WHEEL_OVERLAP_LIMIT):
    """Check that wheels cover the candidate's center and most of its hull."""
    if not wheels or not any(cv2.pointPolygonTest(wheel, center, False) >= 0 for wheel in wheels):
        return False
    hull = cv2.convexHull(np.asarray(contour, np.float32))
    area = cv2.contourArea(hull)
    if area <= 0:
        return False
    if any(cv2.intersectConvexConvex(wheel, hull)[0] >= overlap_limit * area for wheel in wheels):
        return True
    if len(wheels) > 1:
        hull_int = np.rint(hull).astype(np.int32)
        x, y, width, height = cv2.boundingRect(hull_int)
        if width > 0 and height > 0:
            wheel_mask = np.zeros((height, width), np.uint8)
            for wheel in wheels:
                cv2.fillPoly(wheel_mask, [np.rint(wheel).astype(np.int32) - (x, y)], 255)
            cand_mask = np.zeros_like(wheel_mask)
            cv2.fillPoly(cand_mask, [hull_int - (x, y)], 255)
            cand_pixels = cv2.countNonZero(cand_mask)
            return (cand_pixels > 0
                    and cv2.countNonZero(cv2.bitwise_and(cand_mask, wheel_mask)) >= overlap_limit * cand_pixels)
    return False


def on_opponent_chassis(block, silhouettes, mm_per_px):
    """Use an independently detected body and local contact with its silhouette."""
    hull = cv2.convexHull(np.rint(block.contour).astype(np.int32))
    x, y, width, height = cv2.boundingRect(hull)
    pad = max(1, round(OPPONENT_WHEEL_CONTACT_MM / mm_per_px))
    origin = (x - pad, y - pad)
    size = (height + 2 * pad, width + 2 * pad)
    center = tuple(map(float, block.center))
    hull_float = hull.astype(np.float32)
    area = cv2.contourArea(hull_float)
    if area <= 0:
        return False
    for silhouette in silhouettes:
        envelope = cv2.convexHull(silhouette)
        if cv2.pointPolygonTest(envelope, center, True) < -pad - math.hypot(width, height) / 2:
            continue
        overlap = cv2.intersectConvexConvex(envelope.astype(np.float32), hull_float)[0]
        if overlap >= WHEEL_OVERLAP_LIMIT * area:
            return True
        nearby = np.zeros(size, np.uint8)
        cv2.drawContours(nearby, [silhouette], 0, 255, cv2.FILLED, offset=(-origin[0], -origin[1]))
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * pad + 1, 2 * pad + 1))
        nearby = cv2.dilate(nearby, kernel)
        candidate = np.zeros_like(nearby)
        cv2.drawContours(candidate, [hull], 0, 255, cv2.FILLED, offset=(-origin[0], -origin[1]))
        if (cv2.countNonZero(cv2.bitwise_and(candidate, nearby))
                >= OPPONENT_WHEEL_CONTACT_FRACTION * cv2.countNonZero(candidate)):
            return True
    return False


def block_floor_sample(center, contour, border, mm_per_px):
    """Return a floor-colour sample point for a plausible on-field block."""
    point = tuple(map(float, center))
    distance_mm = cv2.pointPolygonTest(border, point, True) * mm_per_px
    if distance_mm >= 0:
        return point
    if distance_mm < -BLOCK_WALL_CENTER_MM:
        return None
    contour_slack_px = BLOCK_WALL_CONTOUR_MM / mm_per_px
    if not any(cv2.pointPolygonTest(border, tuple(map(float, vertex)), True) >= -contour_slack_px
               for vertex in contour):
        return None

    # Sample at the nearest point on the fitted wall, where the ground is
    # visible, even if the candidate's entire projected contour is outside.
    edges = np.roll(border, -1, axis=0) - border
    along = ((center - border) * edges).sum(axis=1) / (edges * edges).sum(axis=1)
    points = border + np.clip(along, 0., 1.)[:, None] * edges
    return tuple(map(float, points[np.argmin(np.linalg.norm(points - center, axis=1))]))


@dataclass(frozen=True)
class ProjectedBlock:
    contour: np.ndarray
    center: tuple[float, float]
    floor_sample: tuple[float, float]
    bounds: tuple[float, float, float, float]
    priority: tuple[float, bool, float]


def overlapping_boxes(a, b):
    """Judge duplicate boxes by the fraction of the smaller box covered."""
    ax, ay, ar, ab = a
    bx, by, br, bb = b
    width = min(ar, br) - max(ax, bx)
    height = min(ab, bb) - max(ay, by)
    smaller_area = min((ar - ax) * (ab - ay), (br - bx) * (bb - by))
    return width > 0 and height > 0 and width * height > BLOCK_OVERLAP_LIMIT * smaller_area


# 路线按段着色：推送=橙、通行=青、原地转向=灰、退出接触=粉、换站位=绿。
ROUTE_COLORS = {
    'collect': (70, 215, 255),
    'scoop': (70, 235, 255),
    'push': (40, 190, 255),
    'transit': (230, 220, 30),
    'turn': (205, 205, 205),
    'retreat': (255, 170, 205),
    'reposition': (120, 230, 90),
    'park': (100, 240, 140),
}
ROUTE_LABELS = {'push': 'P', 'collect': 'C', 'scoop': 'C', 'transit': 'T', 'turn': 'N',
                'retreat': 'R', 'reposition': 'S', 'park': 'K'}
# 线一律垫一层深色描边：场地一半黄一半蓝，单色线在某一半上会糊掉。
ROUTE_SHADOW = (24, 22, 20)
GHOST_COLOR = (90, 255, 90)


def field_to_display(point, scene, origin, scale):
    """策略坐标（米）→ 预览画布像素。

    `observe` 对黄区起跑做了半转：`scene` 的 x/y 都乘过 `direction`，
    所以换回画布时也要乘同一个 `direction`；`seam_bias` 是分界线在策略
    坐标里的偏移，黄区时为负值，同样按 `direction` 折算。

    旧写法把 x 写成 `direction * (x + .6)`，黄区起跑时整条路线会左移 1.2 m
    （600 px）、几乎全在画布外，预览里看不到路线。
    """
    x, y = point
    direction = -1 if scene["home_side"] == "yellow" else 1
    return (round(origin + (.6 + direction * x) * scale),
            round(origin + (.6 - direction * (y + scene["seam_bias"])) * scale))


def smooth_path(points, *, radius=40., samples=6):
    """折线 → 圆角后的点列分段：`[(点列, 段序号), ...]`。

    每个内部顶点用二次贝塞尔替换：两个切点取在邻边上，控制点就是顶点本身。
    二次贝塞尔整段落在「切点—顶点—切点」三角形内，所以圆角**不会拱出折线**，
    路线仍然只走原来的通道，只是拐弯处不再是尖角。
    共线（几乎不转弯）和零长度段（原地转向）不切角，保留原顶点。
    """
    if len(points) < 2:
        return []
    if len(points) == 2:
        return [(list(points), 0)]
    cuts = {}
    for j in range(1, len(points) - 1):
        a, b, c = points[j - 1], points[j], points[j + 1]
        v1 = (b[0] - a[0], b[1] - a[1])
        v2 = (c[0] - b[0], c[1] - b[1])
        l1, l2 = math.hypot(*v1), math.hypot(*v2)
        if min(l1, l2) < 1.:
            continue
        if abs(v1[0] * v2[1] - v1[1] * v2[0]) / (l1 * l2) < .05:
            continue                       # 近乎共线，不需要圆角
        t = min(radius, .45 * l1, .45 * l2)
        cuts[j] = ((b[0] - v1[0] / l1 * t, b[1] - v1[1] / l1 * t),
                   (b[0] + v2[0] / l2 * t, b[1] + v2[1] / l2 * t), b)
    chunks = []
    for k in range(len(points) - 1):
        start = cuts[k][1] if k in cuts else points[k]
        end = cuts[k + 1][0] if (k + 1) in cuts else points[k + 1]
        chunks.append(([start, end], k))
        if (k + 1) in cuts:
            p1, p2, corner = cuts[k + 1]
            chunks.append(([((1 - u) ** 2 * p1[0] + 2 * (1 - u) * u * corner[0] + u ** 2 * p2[0],
                             (1 - u) ** 2 * p1[1] + 2 * (1 - u) * u * corner[1] + u ** 2 * p2[1])
                            for u in (i / samples for i in range(1, samples + 1))], k + 1))
    return chunks


def dashed_line(display, a, b, color, *, dash=8., gap=6., thickness=1):
    """短虚线：预测连线用它，和实线的执行路线区分开。"""
    length = math.hypot(b[0] - a[0], b[1] - a[1])
    if length < 1.:
        return
    ux, uy = (b[0] - a[0]) / length, (b[1] - a[1]) / length
    step = dash + gap
    distance = 0.
    while distance < length:
        end = min(distance + dash, length)
        cv2.line(display, (round(a[0] + ux * distance), round(a[1] + uy * distance)),
                 (round(a[0] + ux * end), round(a[1] + uy * end)), color, thickness, cv2.LINE_AA)
        distance += step


def arrow_head(display, tip, tail, color, *, size=10):
    if math.hypot(tip[0] - tail[0], tip[1] - tail[1]) < 1.:
        return
    angle = math.atan2(tip[1] - tail[1], tip[0] - tail[0])
    triangle = np.array([[tip[0], tip[1]],
                         [tip[0] - size * math.cos(angle - .40), tip[1] - size * math.sin(angle - .40)],
                         [tip[0] - size * math.cos(angle + .40), tip[1] - size * math.sin(angle + .40)]],
                        np.int32)
    cv2.fillConvexPoly(display, triangle, color, cv2.LINE_AA)
    cv2.polylines(display, [triangle], True, ROUTE_SHADOW, 1, cv2.LINE_AA)


def draw_route(display, route, leg_index, pose, to_pixel, *, horizon=None, radius=40.):
    """在预览窗上画「全局路线 + 当前一段 + 本帧预测落点」，相当于 RViz 的 global/local plan。

    全局：`leg_index` 之后的各段按动作着色、拐角做圆角、途经点标动作字母。
    局部：当前这一段加粗、末端画箭头，表示这一帧真正要执行的动作。
    `horizon` 给出按本帧指令外推的落点（虚线 + 绿圈），即「局部路径终点」。

    全部用 `LINE_AA` 画，每帧几十条短线段，开销在百微秒以内，相对一帧视觉
    70–140 ms 可以忽略。绘制出错不能影响控制，由调用方按帧忽略异常。
    """
    if route is None or not route.legs:
        return display
    legs = route.legs
    index = min(max(0, leg_index), len(legs) - 1)
    start = to_pixel(pose[:2])
    points = [start] + [to_pixel(leg.point) for leg in legs[index:]]
    # 1) 路线本体：圆角分段，当前段加粗，所有线都垫一层深色描边。
    for chunk, k in smooth_path(points, radius=radius):
        leg = legs[index + k]
        color = ROUTE_COLORS.get(leg.mode, (200, 200, 200))
        thick = k == 0
        stroke = np.int32([np.round(chunk)])
        cv2.polylines(display, stroke, False, ROUTE_SHADOW, 5 if thick else 3, cv2.LINE_AA)
        cv2.polylines(display, stroke, False, color, 3 if thick else 2, cv2.LINE_AA)
    # 2) 途经点：原地转向画圆弧，其余画圆点。当前段末端交给箭头，不再画点。
    for i in range(index + 2, len(legs)):
        leg = legs[i]
        goal = to_pixel(leg.point)
        color = ROUTE_COLORS.get(leg.mode, (200, 200, 200))
        if leg.mode == 'turn':
            cv2.ellipse(display, goal, (8, 8), 0, 20, 310, ROUTE_SHADOW, 3, cv2.LINE_AA)
            cv2.ellipse(display, goal, (8, 8), 0, 20, 310, color, 2, cv2.LINE_AA)
        else:
            cv2.circle(display, goal, 5, ROUTE_SHADOW, -1, cv2.LINE_AA)
            cv2.circle(display, goal, 4, color, -1, cv2.LINE_AA)
    # 3) 动作字母放在每段中点并朝左侧偏一点，避开途经点和箭头。
    for k, leg in enumerate(legs[index:]):
        a, b = points[k], points[k + 1]
        color = ROUTE_COLORS.get(leg.mode, (200, 200, 200))
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = math.hypot(dx, dy)
        if length > 24:
            anchor = (round((a[0] + b[0]) / 2 - dy / length * 15 - 4),
                      round((a[1] + b[1]) / 2 + dx / length * 15 + 5))
        else:
            anchor = (b[0] + 11, b[1] + 15)
        size = .46 if k == 0 else .38
        label = ROUTE_LABELS.get(leg.mode, '?')
        cv2.putText(display, label, anchor, cv2.FONT_HERSHEY_SIMPLEX, size, ROUTE_SHADOW, 3, cv2.LINE_AA)
        cv2.putText(display, label, anchor, cv2.FONT_HERSHEY_SIMPLEX, size, color, 1, cv2.LINE_AA)
    # 4) 车位、当前段箭头（压在前 3/4 处，目的地留给途经点标记）、预测落点。
    cv2.circle(display, start, 8, ROUTE_SHADOW, 3, cv2.LINE_AA)
    cv2.circle(display, start, 8, (240, 240, 240), 2, cv2.LINE_AA)
    if math.dist(points[0], points[1]) > 40:
        a, b = points[0], points[1]
        arrow_head(display,
                   (round(a[0] + (b[0] - a[0]) * .74), round(a[1] + (b[1] - a[1]) * .74)),
                   (round(a[0] + (b[0] - a[0]) * .40), round(a[1] + (b[1] - a[1]) * .40)),
                   ROUTE_COLORS.get(legs[index].mode, (200, 200, 200)))
    if horizon is not None:
        ghost = to_pixel(horizon[:2])
        dashed_line(display, start, ghost, GHOST_COLOR)
        cv2.circle(display, ghost, 7, ROUTE_SHADOW, 3, cv2.LINE_AA)
        cv2.circle(display, ghost, 7, GHOST_COLOR, 2, cv2.LINE_AA)
        cv2.circle(display, ghost, 1, GHOST_COLOR, -1, cv2.LINE_AA)
    return display


def distinct_blocks(blocks):
    kept = []
    for index in sorted(range(len(blocks)), key=lambda i: blocks[i].priority, reverse=True):
        if not any(overlapping_boxes(blocks[index].bounds, blocks[other].bounds) for other in kept):
            kept.append(index)
    return [blocks[index] for index in sorted(kept)]


def visible_tags(image, expected_id=TAG_ID):
    try:
        return detect_markers(image, expected_id), None
    except (AttributeError, cv2.error) as error:
        return [], str(error)


def _source_roi_markers(image, previous_corners, to_canvas, tag_id):
    """Decode current pixels near the last tag and return canvas coordinates."""
    low, high = previous_corners.min(axis=0), previous_corners.max(axis=0)
    # Leave room for movement of roughly two tag widths between observations.
    pad = 2 * (high - low).max()
    x0, y0 = np.maximum(0, np.floor(low - pad).astype(int))
    x1, y1 = np.minimum(image.shape[1::-1], np.ceil(high + pad).astype(int))
    if x0 >= x1 or y0 >= y1:
        return []
    markers, _ = visible_tags(image[y0:y1, x0:x1], tag_id)
    crop_origin = np.float32([x0, y0])
    return [Marker(image_to_world(to_canvas, marker.corners + crop_origin), marker.tag_id, marker.method)
            for marker in markers]


def observe_pixels(image, detector, scene, *, known_tags=(), tag_id=TAG_ID, known_floor=None):
    """Draw independent observations in image pixels without creating a robot pose."""
    marked = image.copy()
    if known_floor is None:
        floor = floor_geometry(cv2.cvtColor(image, cv2.COLOR_BGR2HSV))
        known_floor = floor[0] if floor is not None else None
    if known_floor is not None:
        cv2.polylines(marked, [np.rint(known_floor).astype(np.int32)], True, (255, 255, 0), 2)
    detections = detector.detect(image) if detector is not None else None
    if detections is None:
        detections = detect_red_blocks(image)
    for block in detections:
        cv2.polylines(marked, [np.rint(block["contour_px"]).astype(np.int32)], True, (0, 0, 255), 2)
    tags = known_tags
    if not tags and not scene.get("tag_error"):
        markers, error = visible_tags(image, tag_id)
        tags = [(marker.tag_id, marker.corners) for marker in markers]
        if error:
            scene["tag_error"] = error
    for marker_id, corners in tags:
        draw_tag_heading(marked, corners, f"ID {marker_id}")
    tag_ids = [marker_id for marker_id, _ in tags]
    scene.update(field_visible=known_floor is not None, tag_ids=tag_ids, red_count=len(detections))
    return marked


def observe(image, calib, stamp, stats=None, detector=None, *, home_side="blue", detect_obstacles=True,
            tag_id=TAG_ID, tag_mm=50., previous_scene=None, tag_height_mm=None, draw_blocks=True):
    """Warp one frame and return the scene the policy sees.

    `stats` is an optional dict that receives this frame's decision counters
    (reason, seam, tag, component/split counts) for diagnostics; it does not
    change the returned scene.
    A None home_side tracks the robot's current half while staging a run.
    The last valid scene can guide a retry on the current source image.
    """
    if stats is not None:
        stats.clear()
        stats.update(reason="", seam_px=None, tag_ok=False, candidates=0,
                     instance_area=None, splits=0, kept=0, dropped=0, overlap_dropped=0,
                     wheel_dropped=0, opponent_wheel_dropped=0)
    scene = {"stamp": stamp, "valid": False, "robot": None, "blocks": [], "obstacles": []}

    def fail(label, frame):
        if stats is not None:
            stats["reason"] = label
        return scene, frame, label

    def pixel_preview(label, known_tags=(), known_floor=None):
        marked = observe_pixels(image, detector, scene, known_tags=known_tags, tag_id=tag_id,
                                known_floor=known_floor)
        if stats is not None:
            stats.update(candidates=scene["red_count"], kept=scene["red_count"],
                         tag_ok=tag_id in scene["tag_ids"])
        return fail(label, marked)

    if calib is None:
        return pixel_preview("field calibration unavailable")
    if (image.shape[1], image.shape[0]) != calib.source_size:
        scene.update(frame_size=(image.shape[1], image.shape[0]), calibration_size=calib.source_size)
        return pixel_preview("frame size differs from calibration")
    # 带边距画布：贴墙的车顶 tag、车身和红块因车高视差会越过标定出的地面四边形，
    # 裁剪到四边形内侧会把它们的轮廓截掉。场地内部的几何计算仍在场地视图里做，
    # 这样 `find_seam` 和 `rectified_floor_border` 的“场地铺满整图”前提不变。
    view = calib.warp_bleed(image)
    off = calib.offset
    hsv = cv2.cvtColor(view, cv2.COLOR_BGR2HSV)
    off_i = int(round(off))
    aligned_floor = (abs(off - off_i) < 1e-6 and 0 <= off_i
                     and off_i + calib.size <= hsv.shape[0]
                     and off_i + calib.size <= hsv.shape[1])
    if aligned_floor:
        field_hsv = hsv[off_i:off_i + calib.size, off_i:off_i + calib.size]
    else:
        field_hsv = cv2.cvtColor(calib.warp(image), cv2.COLOR_BGR2HSV)
    blue = cv2.inRange(field_hsv, *HSV["blue"])
    yellow = cv2.inRange(field_hsv, *HSV["yellow"])
    seam = find_seam(blue, yellow)
    seam_measured_at = stamp
    seam_source = None
    # Farther from the calibrated line, both floor colours can still be visible
    # when a vehicle, glare or tape hides the transition itself.
    if seam is None and calib.seam_px is not None and supports_seam(blue, yellow, calib.seam_px,
                                                                  outer_fraction=.18):
        seam, seam_measured_at, seam_source = calib.seam_px, -math.inf, "calibration"
    if seam is None and previous_scene is not None and previous_scene.get("valid"):
        last_seam = previous_scene.get("seam_px")
        last_measurement = previous_scene.get("seam_measured_at", -math.inf)
        if (last_seam is not None and 0. < stamp - last_measurement <= SEAM_HOLD_S
                and supports_seam(blue, yellow, last_seam)):
            seam, seam_measured_at, seam_source = last_seam, last_measurement, "held"
    markers, tag_error = visible_tags(view, tag_id)
    if tag_error:
        scene["tag_error"] = tag_error
    pose, reason = detect(view, calib, tag_mm, tag_id, unique=True, offset=off, markers=markers)
    recovered_tag = False
    if (reason == "no_marker" and seam is not None and not tag_error and fresh(previous_scene, stamp)
            and previous_scene["stamp"] < stamp and tag_id in previous_scene.get("tag_ids", ())
            and previous_scene.get("tag_corners_px") is not None):
        markers = _source_roi_markers(image, previous_scene["tag_corners_px"], calib.canvas_homography(), tag_id)
        pose, reason = detect(view, calib, tag_mm, tag_id, unique=True, offset=off, markers=markers)
        recovered_tag = pose is not None
    if stats is not None:
        stats["tag_ok"] = pose is not None
    if seam is None:
        to_image = np.linalg.inv(calib.canvas_homography())
        tags = [(marker.tag_id, image_to_world(to_image, marker.corners)) for marker in markers]
        scene, marked, label = pixel_preview("field seam missing (yellow top, blue bottom)", tags,
                                             known_floor=calib.corners)
        return scene, calib.warp_bleed(marked), label
    if stats is not None:
        stats["seam_px"] = float(seam)
    metres = calib.mm_per_px / 1000
    # Detection scale remains fixed to the surveyed rectangle. The policy's
    # y=0 follows the observed colour seam, which must lie near the field centre.
    # `seam` is in field-view pixels; canvas pixels are shifted by `off`.
    centred = np.array([[metres, 0, -.6], [0, -metres, .6], [0, 0, 1]])
    homography = calib.homography()
    bias = .6 - metres * seam
    camera_pos = calib.camera_position() if hasattr(calib, "camera_position") else None
    side_history = ()
    smoothed_side_mm = None
    if pose is not None:
        prev_history = (previous_scene.get("tag_side_history", ())
                        if isinstance(previous_scene, dict) else ())
        side_history = (*prev_history, float(pose.side_mm))[-TAG_SIDE_HISTORY_MAX:]
        smoothed_side_mm = float(np.median(side_history))
    tag_parallax = parallax_ratio(smoothed_side_mm, tag_mm, camera_pos, tag_height_mm)
    block_parallax = (min(.05, BLOCK_HALF_HEIGHT_M / camera_pos[2])
                      if camera_pos is not None and camera_pos[2] > .25 and tag_parallax > .005
                      else 0.0)
    robot, wall_projection = (
        tag_ground_position(pose, calib, bias, tag_mm,
                            tag_height_mm=tag_height_mm, side_mm=smoothed_side_mm)
        if pose else (None, False)
    )
    tag_outside = pose is not None and robot is None
    if home_side is None and robot is not None and not tag_outside:
        home_side = "blue" if robot[1] < 0 else "yellow"
    direction = -1 if home_side == "yellow" else 1
    if stats is not None:
        stats["bias"] = bias
    tags = ([] if pose is None else
            [{"id": pose.tag_id, "corners_px": image_to_world(np.linalg.inv(homography), pose.corners_px)}])
    detections = detector.detect(image) if detector is not None else None
    if detections is None:
        block_stats = {}
        detections = detect_calibrated_blocks(image, centred @ homography, tags, stats=block_stats)
        if stats is not None:
            stats.update(block_stats)
    else:
        # Trained detector: same dict shape, still in original-image pixels, so
        # ownership, world coordinates and the policy stay unchanged.
        if stats is not None:
            stats.update(candidates=len(detections), kept=len(detections))
    marked = view.copy()
    cv2.line(marked, (0, round(seam + off)), (marked.shape[1] - 1, round(seam + off)),
             (255, 255, 0), 2)
    border = rectified_floor_border(field_hsv, blue, yellow)
    wheels = []
    wheel_overlap_limit = WHEEL_OVERLAP_LIMIT
    if pose is not None:
        if camera_pos is not None and camera_pos[2] > .25 and tag_parallax > .005:
            wheels = project_wheel_prisms(pose, calib, tag_parallax, camera_pos, offset=off)
            wheel_overlap_limit = WHEEL_PARALLAX_OVERLAP_LIMIT
        else:
            for wheel in ROBOT_WHEELS:
                padded = wheel.copy()
                outer = np.argmax(np.abs(wheel[:, 1]))
                side = wheel[outer, 1]
                padded[wheel[:, 1] == side, 1] += math.copysign(WHEEL_OUTER_PAD_M, side)
                wheels.append(project_robot_outline(padded, pose, calib.mm_per_px, offset=off, tag_mm=tag_mm))
    wheel_hits = 0
    projected = []
    for block in detections:
        field_contour = image_to_world(homography, block["contour_px"]).reshape(-1, 2)
        field_center = image_to_world(homography, [block["center_px"]])[0]
        floor_sample = block_floor_sample(field_center, field_contour, border, calib.mm_per_px)
        if floor_sample is None:
            continue
        contour = field_contour + off
        x, y = field_center + off
        # 轮区容许少量轮廓越界，范围留在各个轮子附近，刷前仍可见真块。
        if is_wheel_detection(contour, (float(x), float(y)), wheels, overlap_limit=wheel_overlap_limit):
            wheel_hits += 1
            continue
        low, high = contour.min(axis=0), contour.max(axis=0)
        priority = (float(block.get("score", 0.)), not block.get("size_inferred_seed", False),
                    cv2.contourArea(contour))
        projected.append(ProjectedBlock(contour, (x, y), floor_sample, (*low, *high), priority))
    unique = distinct_blocks(projected)
    overlap_dropped = len(projected) - len(unique)
    opponent_wheels = 0
    if detect_obstacles:
        outline, outline_pad, own_region = None, 0, None
        if pose is not None:
            outline = project_robot_outline(ROBOT_OUTLINE, pose, calib.mm_per_px,
                                            offset=off, tag_mm=tag_mm)
            pixels_per_mm = pose.side_mm / (tag_mm * calib.mm_per_px)
            outline_pad = math.ceil(OBSTACLE_OUTLINE_PAD_MM * pixels_per_mm)
            own_region = (tuple(map(round, np.asarray(pose.center_px) + off)),
                          math.ceil(OBSTACLE_OWN_RADIUS_MM * pixels_per_mm))
        # `hsv` 是画布像素，而 `centred` 吃的是场地像素，所以要先从画布换回场地。
        # 此前这里直接传「原图 -> 米」，障碍坐标会整体偏移，靠边的车和墙外结构
        # 尤其明显。
        canvas_to_field = calib.homography() @ np.linalg.inv(calib.canvas_homography())
        canvas_homography = centred @ canvas_to_field
        shapes, silhouettes = [], []
        floor_mask = cv2.bitwise_or(blue, yellow) if aligned_floor else None
        positions, extents = _obstacles(hsv, canvas_homography, np.rint(border + off), bias, robot,
                                        robot_outline_px=outline,
                                        robot_outline_pad_px=outline_pad,
                                        floor_seam_px=seam + off,
                                        own_evidence_region=own_region,
                                        block_contours=(block.contour for block in unique),
                                        shapes=shapes, silhouettes=silhouettes,
                                        precomputed_floor=floor_mask,
                                        precomputed_floor_offset=(off_i, off_i))
        if silhouettes:
            ground_blocks = [block for block in unique
                             if not on_opponent_chassis(block, silhouettes, calib.mm_per_px)]
            opponent_wheels = len(unique) - len(ground_blocks)
            unique = ground_blocks
        scene["obstacles"] = [(direction * x, direction * y, *extent)
                              for (x, y), extent in zip(positions, extents)]
        # 每个障碍的轮廓朝向与贴合半宽高，仅供绘制。坐标与 `obstacles` 采用同一
        # 约定（同样乘 direction），绘制端使用同一个换算公式。车体斜着停时用
        # 轴对齐框会明显偏离实际轮廓，绘制端改用这个旋转矩形。
        scene["obstacle_shapes"] = [
            (direction * x, direction * y, long_half, short_half, angle)
            for (x, y), (angle, long_half, short_half) in zip(positions, shapes)]
        if pose is None or tag_outside:
            scene["obstacle_count"] = len(positions)
            for (x, y), (angle, half_long, half_short) in zip(positions, shapes):
                center = (off + (.6 + x) / metres, off + (.6 - y - bias) / metres)
                box = cv2.boxPoints((center, (2 * half_long / metres, 2 * half_short / metres),
                                     -math.degrees(angle)))
                cv2.polylines(marked, [np.rint(box).astype(np.int32)], True, (255, 100, 0), 2)
    scene.update(wheel_dropped=wheel_hits, opponent_wheel_dropped=opponent_wheels)
    if stats is not None:
        stats["wheel_dropped"] = wheel_hits
        stats["opponent_wheel_dropped"] = opponent_wheels
        stats["overlap_dropped"] = overlap_dropped
        stats["dropped"] += wheel_hits + opponent_wheels + overlap_dropped
        stats["kept"] = len(unique)
    defer_block_draw = (not draw_blocks and pose is not None and not tag_outside and home_side is not None)
    for block in unique:
        contour = block.contour
        x, y = block.center
        dx, dy = np.max(np.abs(contour - [x, y]), axis=0) * metres
        radius = math.ceil(max(dx, dy) / metres + 10 / calib.mm_per_px)
        # 地面取样点已在无边距场地视图内。围栏拟合可能有亚像素误差。
        xx, yy = map(round, block.floor_sample)
        sx = min(max(0, xx), blue.shape[1] - 1)
        sy = min(max(0, yy), blue.shape[0] - 1)
        x0, x1 = max(0, sx - radius), min(blue.shape[1], sx + radius + 1)
        y0, y1 = max(0, sy - radius), min(blue.shape[0], sy + radius + 1)
        if x1 > x0 and y1 > y0:
            around = np.ones((y1 - y0, x1 - x0), dtype=np.uint8)
            cv2.fillPoly(around, [np.int32(contour - [x0 + off, y0 + off])], 0)
            b = np.count_nonzero(blue[y0:y1, x0:x1] & around.astype(bool))
            g = np.count_nonzero(yellow[y0:y1, x0:x1] & around.astype(bool))
        else:
            b = g = 0
        if home_side is None:
            color = (0, 0, 255)
        else:
            own = direction * (b - g) > 0
            bx_raw = (x - off) * metres - .6
            by_raw = .6 - (y - off) * metres
            if block_parallax > 0. and camera_pos is not None:
                bx_raw -= block_parallax * (bx_raw - camera_pos[0])
                by_raw -= block_parallax * (by_raw - camera_pos[1])
            scene["blocks"].append((direction * bx_raw, direction * (by_raw - bias),
                                    max(.005, dx), max(.005, dy), own))
            color = (0, 235, 0) if own else (0, 180, 255)
        if not defer_block_draw:
            cv2.polylines(marked, [np.int32(contour)], True, color, 2)
    scene.update(field_visible=True, red_count=len(unique))
    scene["tag_ids"] = [marker.tag_id for marker in markers]
    for marker in markers:
        draw_tag_heading(marked, marker.corners, f"ID {marker.tag_id}")
    if pose is None:
        if tag_error:
            reason = "tag detector unavailable"
        return fail(f"ID {tag_id}: {reason}", marked)
    if tag_outside:
        return fail("tag outside field", marked)
    scene["tag_pose_mm"] = (pose.x_mm, pose.y_mm, pose.heading_deg)
    # 预览叠加：若视差校正明显拉回了地面落点，画出车底真实地面落点与竖直投影连线。
    gx_px = (robot[0] + .6) / metres + off
    gy_px = (.6 - (robot[1] + bias)) / metres + off
    tx_px = pose.center_px[0] + off
    ty_px = pose.center_px[1] + off
    parallax_shift_px = math.hypot(gx_px - tx_px, gy_px - ty_px)
    if parallax_shift_px >= 2.:
        t_pt = (round(tx_px), round(ty_px))
        g_pt = (round(gx_px), round(gy_px))
        cv2.line(marked, t_pt, g_pt, (20, 20, 20), 4, cv2.LINE_AA)
        cv2.line(marked, t_pt, g_pt, (255, 240, 60), 2, cv2.LINE_AA)
        cv2.circle(marked, g_pt, 8, (20, 20, 20), -1, cv2.LINE_AA)
        cv2.circle(marked, g_pt, 6, (80, 255, 160), -1, cv2.LINE_AA)
    # The planner's negative-y half is always home. A half-turn preserves the
    # robot's local velocity axes for a yellow-side start.
    if direction == -1:
        robot = (-robot[0], -robot[1], wrap(robot[2] + math.pi))
    far_edge = (border[:2] if direction == 1 else border[2:]).astype(float)
    wall_x = direction * (far_edge[:, 0] * metres - .6)
    wall_y = direction * (.6 - far_edge[:, 1] * metres)
    wall_slope = float((wall_y[1] - wall_y[0]) / (wall_x[1] - wall_x[0]))
    opponent_wall_ground = float(wall_y.mean() - wall_slope * wall_x.mean())
    # 按策略坐标保存左右侧墙的地面直线 x = intercept + slope * (y + seam_bias)。
    side_walls = []
    for indices in ((0, 3), (1, 2)):
        edge = border[list(indices)].astype(float)
        xs = direction * (edge[:, 0] * metres - .6)
        ys = direction * (.6 - edge[:, 1] * metres)
        slope = float((xs[1] - xs[0]) / (ys[1] - ys[0]))
        side_walls.append((float(xs.mean() - slope * ys.mean()), slope))
    scene.update(valid=True, robot=robot, home_side=home_side, side_walls=tuple(sorted(side_walls)),
                 seam_bias=direction * bias, seam_px=seam, seam_measured_at=seam_measured_at,
                 opponent_wall_ground=opponent_wall_ground, opponent_wall_slope=wall_slope,
                 block_parallax=block_parallax,
                 tag_side_mm=pose.side_mm,
                 tag_side_history=side_history,
                 parallax_shift_mm=round(parallax_shift_px * calib.mm_per_px, 1),
                 tag_corners_px=tags[0]["corners_px"])
    if wall_projection:
        scene["tag_wall_projection"] = True
    if seam_source:
        scene["seam_source"] = seam_source
    if recovered_tag:
        scene["tag_source"] = "source_roi"
    return scene, marked, "vision ready"


def draw_confirmed_blocks(marked, scene, calib):
    """Draw multi-frame confirmed block boxes onto the preview canvas."""
    off = calib.offset
    metres = calib.mm_per_px / 1000.0
    direction = -1 if scene["home_side"] == "yellow" else 1
    seam_bias = float(scene.get("seam_bias", 0.0))
    block_parallax = float(scene.get("block_parallax", 0.0))
    camera_pos = calib.camera_position() if (block_parallax > 0. and hasattr(calib, "camera_position")) else None
    for bx, by, hx, hy, own in scene["blocks"]:
        fx = direction * bx
        fy = direction * (by + seam_bias)
        if camera_pos is not None and 0. < block_parallax < 1.:
            fx = (fx - block_parallax * camera_pos[0]) / (1.0 - block_parallax)
            fy = (fy - block_parallax * camera_pos[1]) / (1.0 - block_parallax)
        cx_px = off + (0.6 + fx) / metres
        cy_px = off + (0.6 - fy) / metres
        rx_px = max(2.0, hx / metres)
        ry_px = max(2.0, hy / metres)
        box = np.rint(np.float32([
            [cx_px - rx_px, cy_px - ry_px],
            [cx_px + rx_px, cy_px - ry_px],
            [cx_px + rx_px, cy_px + ry_px],
            [cx_px - rx_px, cy_px + ry_px],
        ])).astype(np.int32)
        cv2.polylines(marked, [box], True, (0, 235, 0) if own else (0, 180, 255), 2)


def latest_scene(new, held):
    """Serve the newest scene, or hold the last valid one inside MAX_AGE.

    One frame with a lost tag or a missing colour seam used to look like "no
    robot" to the main loop and ended the run. The freshness check in `fresh()`
    still bounds the hold to MAX_AGE, so a real vision loss aborts as before.
    """
    if new["valid"]:
        return new, new
    if held is not None and new["stamp"] - held["stamp"] <= MAX_AGE:
        return held, held
    return new, held


class VisionWorker:
    def __init__(self, camera, calib, rotation, stabilizer=None, detector=None, *,
                 keep_source=False, detect_obstacles=True, clock=time.monotonic,
                 tag_height_mm=None):
        self.camera, self.calib, self.rotation = camera, calib, rotation
        self.stabilizer = stabilizer
        self.detector = detector
        self.keep_source = keep_source
        self.detect_obstacles = detect_obstacles
        self.clock = clock
        self.tag_height_mm = tag_height_mm
        self.home_side = None
        self.latest = None
        self.display_latest = None
        self.held = None
        self.rejected_label = None
        self.error = None
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True, name="task-vision")

    def run(self):
        last = 0
        tracked_side = None
        auto_rotation = None
        votes = deque(maxlen=5)
        try:
            while not self.stop.is_set():
                frame, stamp, sequence = self.camera.latest.get()
                if frame is None or sequence == last:
                    self.stop.wait(.01)
                    continue
                last = sequence
                began = self.clock()
                try:
                    image = frame.to_ndarray(format="bgr24")
                    waiting_rotation = False
                    if self.rotation is not None:
                        image = rotate(image, self.rotation)
                    elif self.calib is not None:
                        if auto_rotation is None:
                            votes.append(field_rotation(image))
                            chosen = decide_rotation(votes)
                            if chosen is not None and votes.count(chosen) >= 3:
                                auto_rotation = chosen
                                print(f"自动判定朝向：逆时针 {chosen}°（黄区在上）", flush=True)
                        waiting_rotation = auto_rotation is None
                        if not waiting_rotation:
                            image = apply_rotation(image, auto_rotation)
                    scene, marked, label = observe(image, None if waiting_rotation else self.calib, stamp,
                                                   detector=self.detector, home_side=self.home_side,
                                                   detect_obstacles=self.detect_obstacles,
                                                   previous_scene=self.held,
                                                   tag_height_mm=self.tag_height_mm,
                                                   draw_blocks=(self.stabilizer is None))
                    if waiting_rotation:
                        label = "waiting for field orientation"
                    # Invalid frames do not advance the tracker.
                    if self.stabilizer is not None and scene["valid"]:
                        side = scene["home_side"]
                        if tracked_side != side:
                            self.stabilizer.reset()
                        tracked_side = None  # Reset on the next valid frame if the update fails.
                        scene["observed_blocks"] = scene["blocks"]
                        scene["blocks"] = self.stabilizer.update(scene["blocks"], stamp)
                        scene["red_count"] = len(scene["blocks"])
                        if self.calib is not None:
                            draw_confirmed_blocks(marked, scene, self.calib)
                        tracked_side = side
                    if self.keep_source:
                        scene["source_image"] = image
                except Exception as error:
                    # Keep the old image for display, with an invalid scene for this frame.
                    # A broken frame must neither terminate the worker nor extend the last pose.
                    label = "vision frame failed"
                    scene = dict(stamp=stamp, valid=False, robot=None, blocks=[], obstacles=[],
                                 vision_frame_error=f"{type(error).__name__}: {error}")
                    marked = (self.display_latest[1] if self.display_latest is not None
                              else np.zeros((720, 720, 3), np.uint8))
                scene["vision_timing_ms"] = (round(1000 * (began - stamp)),
                                             round(1000 * (self.clock() - began)))
                detail = scene.get("vision_frame_error")
                self.rejected_label = (f"{label}: {detail}" if detail else label) if not scene["valid"] else None
                self.display_latest = (scene, marked, label)
                selected, self.held = latest_scene(scene, self.held)
                # Hold the previous display together with its scene through a short vision gap.
                if selected is scene:
                    self.latest = self.display_latest
                self.stop.wait(max(0., .10 - (self.clock() - began)))
        except Exception as error:
            self.error = error


def motion_deadline(scene, after_plan, started, duration, *, short=False, wall_pulse=False, turn_cutoff=None):
    """这条运动指令的有效期截止时刻。

    **不能只按「最新画面 + MAX_AGE」算。** 实测画面送达时已经过了 0.15–0.25 s，
    再扣掉 `STREAM_SEND_MARGIN_S` 的停止余量，串口线程拿到的租期只剩 60–135 ms；
    而续期 75 ms 才排一次、守卫又在「租期 − 40 ms」处发 STOP，于是每一帧都变成
    「STREAM → 30–50 ms 后 STOP → 下一帧再 STREAM」。车只得到几十毫秒的脉冲，
    固件还要为每次停车回 `STOPPED` 加四条 `ENC`，把蓝牙回包队列顶满。

    这里保证常规驱动的一次下达至少覆盖 `MIN_STREAM_SPAN_S`：目标不变时由续期
    接力，画面真停了会走 `fresh()` 的 HOLD 分支主动停车。短驱动仍用
    `SHORT_LEASE_S`——贴墙、微调本来就要短租期。
    """
    end = min(max(scene["stamp"] + MAX_AGE, after_plan + MIN_STREAM_SPAN_S),
              started + duration)
    if short:
        lease = WALL_PULSE_S if wall_pulse else SHORT_LEASE_S
        end = min(end, after_plan + lease + STREAM_SEND_MARGIN_S)
    if turn_cutoff is not None:
        end = min(end, turn_cutoff + STREAM_SEND_MARGIN_S)
    return end


def fresh(scene, now):
    """画面是否足够新，可用于本轮的决策与续期。

    只设上限（不超过 MAX_AGE）。下界不能要求 `now - stamp >= 0`：主循环先取
    `now` 再读 `vision.latest`，视觉线程可能正好在这两步之间发布新帧，此时
    `scene["stamp"] > now` 是正常竞态，不是故障。旧代码把这种「刚生成的帧」
    判为失效，会打出 frame_age_ms=-203 这种负值并让任务以 vision stale 退出。
    """
    return scene is not None and scene["valid"] and now - scene["stamp"] <= MAX_AGE


def can_start(scene):
    # observe 把有视差的贴边 Tag 换成围栏接触位置，发车检查使用同一位姿。
    limit = .6 + TAG_EDGE_TOLERANCE_MM / 1000
    x, y, yaw = scene["robot"]
    return (math.isfinite(yaw) and abs(x) < limit
            and abs(y + scene.get("seam_bias", 0.)) < limit)


def pose_changed_too_fast(scene, previous, *, max_dt=MAX_AGE):
    dt = scene["stamp"] - previous["stamp"]
    if not 0 < dt <= max_dt:
        return True
    yaw = scene["robot"][2] - previous["robot"][2]
    return (math.dist(scene["robot"][:2], previous["robot"][:2]) > .025 + .5 * dt
            or abs(math.atan2(math.sin(yaw), math.cos(yaw))) > .20 + 3.6 * dt)


def task_vision(args, calib, *, keep_source=False, detect_obstacles=True, clock=time.monotonic):
    camera = RetryingCamera(lambda _: UsbCamera(args.scrcpy_dir, max_size=args.max_size, frame_clock=clock),
                            clock=clock)
    from onnx_blocks import build_live_detector
    detector, _label = build_live_detector(args.detector, args.onnx_model, args.onnx_device)
    return VisionWorker(camera, calib, args.rotate,
                        None if args.no_track else BlockStabilizer(), detector,
                        keep_source=keep_source, detect_obstacles=detect_obstacles, clock=clock,
                        tag_height_mm=getattr(args, "tag_height_mm", None))


class TaskDiagnostics:
    """Keep control-loop diagnostics in memory and write them after stopping."""

    def __init__(self, began):
        self.began = began
        self.last_status = None
        self.last_sample = began
        self.lines = deque(maxlen=4096)
        self.last_opening_frame = None

    def add(self, now, status, scene=None, *, command=None, rejected=None, detail=None, opening_leg=None):
        tag_source = scene.get("tag_source") if scene is not None else None
        seam_source = scene.get("seam_source") if scene is not None else None
        key = (status, rejected, detail, tag_source, seam_source)
        stamp = scene['stamp'] if scene is not None else None
        new_opening_frame = opening_leg is not None and stamp != self.last_opening_frame
        if key == self.last_status and now - self.last_sample < 1. and not new_opening_frame:
            return
        self.last_status, self.last_sample = key, now
        if opening_leg is not None:
            self.last_opening_frame = stamp
        fields = [f"{now - self.began:7.2f}s", status]
        if scene is not None:
            fields.append(f"frame_age_ms={round(1000 * (now - scene['stamp']))}")
            queue_ms, vision_ms = scene.get("vision_timing_ms", (None, None))
            if queue_ms is not None:
                fields.extend((f"frame_wait_ms={queue_ms}", f"vision_ms={vision_ms}"))
            if tag_source:
                fields.append(f"tag_source={tag_source}")
            if seam_source:
                fields.append(f"seam_source={seam_source}")
            if scene["valid"]:
                fields.extend((f"home_blocks={sum(b[4] for b in scene['blocks'])}",
                               f"obstacles={len(scene['obstacles'])}"))
                for counter in ('wheel_dropped', 'opponent_wheel_dropped'):
                    if scene.get(counter):
                        fields.append(f"{counter}={scene[counter]}")
                if scene.get('tag_wall_projection'):
                    fields.append('tag_wall_projection=1')
                pose = scene.get('robot')
                if pose is not None and opening_leg is not None:
                    x, y, yaw = pose
                    leg = opening_leg
                    _, lateral = local(leg.point[0] - x, leg.point[1] - y, leg.yaw)
                    fields.extend((f"frame_t={stamp - self.began:.3f}", f"leg={leg.mode}",
                                   f"tag_xy_mm=({x * 1000:.1f},{y * 1000:.1f})",
                                   f"tag_yaw_deg={math.degrees(yaw):.1f}",
                                   f"planned_yaw_deg={math.degrees(leg.yaw):.1f}",
                                   f"yaw_error_deg={math.degrees(wrap(leg.yaw - yaw)):.1f}",
                                   f"lane_error_mm={lateral * 1000:.1f}"))
                    if scene.get('tag_side_mm') is not None:
                        fields.append(f"tag_side_mm={scene['tag_side_mm']:.1f}")
        if command is not None:
            fields.append(f"target_pwm_percent={command}")
        if rejected is not None:
            fields.append(f"vision_rejection={rejected}")
        if detail:
            fields.append(f"detail={detail}")
        self.lines.append(" | ".join(fields))

    def save(self, stream_trace=()):
        try:
            TASK_LOG_DIR.mkdir(parents=True, exist_ok=True)
            with NamedTemporaryFile(mode="w", encoding="utf-8", dir=TASK_LOG_DIR, delete=False,
                                    prefix=time.strftime("task_%Y%m%d_%H%M%S_"), suffix=".log") as log:
                log.write("\n".join(self.lines) + "\n")
                if stream_trace:
                    log.write("\n最近底盘串口记录（PWM 指令最后一列为租期毫秒）\n")
                    for stamp, event in stream_trace:
                        log.write(f"{stamp - self.began:7.3f}s | {event}\n")
            print(saved_text(f"任务诊断日志已保存到 {log.name}"), flush=True)
        except OSError as error:
            print(f"无法保存任务诊断日志：{error}", file=sys.stderr, flush=True)


def stop_link(link, clock, *, timeout_s=FINISH_STOP_TIMEOUT_S):
    """请求停车并有界等待回执，返回可写进日志的结论。绝不抛异常。"""
    try:
        link.stop()
    except Exception as error:                   # noqa: BLE001 - 收尾阶段只记录
        return f"停车请求失败：{error}"
    deadline = clock() + timeout_s
    while clock() < deadline:
        if link.parked:
            return "已确认停车"
        if link.error:
            return f"停车回执未到：{link.error}"
        time.sleep(.02)
    return "停车回执超时（已尽力停车，退出时仍会再发 STOP）"


def make_recorder(target):
    """把预览画面按节流存成 jpg，便于事后回看现场到底发生了什么。

    设计约束：
    - **只读**：不改策略、不改指令，只在 `imshow` 之后顺手写一张图；
    - **不额外取流**：用的是主循环已经渲染好的 `display`，不会和任务抢相机；
    - **有上限**：总帧数、总字节都有硬上限，不会写满磁盘；
    - **默认关闭**：不传 `--record` 时返回 None，零开销。

    `target` 可以是目录（自动建 `frames/`）或 `.jpg` 路径前缀。
    """
    if not target:
        return None
    target = Path(target)
    root = target if target.suffix == "" else target.with_suffix("")
    root.mkdir(parents=True, exist_ok=True)
    index = [0]
    written = [0]
    last_at = [-math.inf]
    meta = []

    def record(now, display, scene, policy, label, motion_label):
        # 0.4 s 一帧：一局 90 s 约 225 张，足够看清趋势又不会太大。
        if now - last_at[0] < .4 or written[0] >= RECORD_MAX_FRAMES:
            return
        last_at[0] = now
        path = root / f"{index[0] + 1:05d}.jpg"
        try:
            if str(path).isascii():
                if not cv2.imwrite(str(path), display, [cv2.IMWRITE_JPEG_QUALITY, 80]):
                    return
            else:
                ok, encoded = cv2.imencode(".jpg", display, [cv2.IMWRITE_JPEG_QUALITY, 80])
                if not ok:
                    return
                path.write_bytes(encoded.tobytes())
        except (cv2.error, OSError):
            return
        written[0] += 1
        index[0] += 1
        route = getattr(policy, "route", None)
        meta.append({
            "frame": path.name,
            "t": round(now, 3),
            "label": label,
            "motion": motion_label.strip(" |"),
            "stage": getattr(policy, "stage", ""),
            "phase": getattr(policy, "phase", ""),
            "carrying": getattr(policy, "carrying", None),
            "carry_count": getattr(policy, "carry_count", None),
            "occluded_count": getattr(policy, "occluded_count", None),
            "estimated_cargo_count": getattr(policy, "estimated_cargo_count", None),
            "route_key": str(getattr(route, "key", "")) if route else "",
            "route_count": getattr(route, "count", None) if route else None,
            "route_legs": [leg.mode for leg in route.legs] if route else [],
            "leg_index": getattr(policy, "leg_index", None),
            "pose": [round(v, 4) for v in getattr(policy, "pose", ()) or ()],
            "blocks": len(getattr(policy, "blocks", ()) or ()),
        })

    def close():
        if meta:
            (root / "index.json").write_text(
                json.dumps(meta, ensure_ascii=False, indent=1), encoding="utf-8")
            print(saved_text(f"已录 {len(meta)} 帧到 {root}"), flush=True)
        else:
            print(f"已录 0 帧到 {root}", flush=True)

    record.close = close
    return record


def window_title(link, state, *, policy=None, paused=False, phase=''):
    """窗口标题：一行英文短状态，够看出「在跑 / 停了 / 为什么停」。

    以前标题里塞的是整句中文提示（「自主任务运行中 · 车内有物块，场地中间不许
    垂直分界线倒车（留在 clusters 阶段重试，…）」），Windows 标题栏根本显示不下，
    也没法一眼扫到关键信息。详细原因仍然在画面顶栏、控制台和日志里。
    """
    mode = 'RUN' if link else 'PREVIEW'
    if state is TaskState.FINISHED:
        return f"{WINDOW_TITLE} | {mode} | finished"
    if state is TaskState.PAUSED or paused:
        return f"{WINDOW_TITLE} | {mode} | paused"
    if state is TaskState.READY:
        return f"{WINDOW_TITLE} | {mode} | ready"
    if state is TaskState.STARTING:
        return f"{WINDOW_TITLE} | {mode} | starting"
    if state is TaskState.WAITING:
        return f"{WINDOW_TITLE} | {mode} | waiting"
    parts = [WINDOW_TITLE, mode]
    if policy is not None:
        if getattr(policy, 'carrying', False):
            parts.append('carrying')
        parts.append(phase or getattr(policy, 'phase', ''))
    return " | ".join(part for part in parts if part)


def chassis_wait_label(port, problem):
    if not problem:
        return f"WAIT: {port} chassis handshake"
    phase = re.search(r"(?:握手卡在|停在) ([A-Z_]+)", problem)
    if phase:
        return f"WAIT: {port} handshake {phase.group(1)}"
    if "could not open port" in problem or "串口还没打开完成" in problem:
        return f"WAIT: {port} serial port open failed"
    if "无应答" in problem or "一条回包都没收到" in problem:
        return f"WAIT: {port} chassis no reply"
    if "串口读取失败" in problem or "串口写入" in problem:
        return f"WAIT: {port} serial I/O failed"
    if "select MODE before control" in problem:
        return f"WAIT: {port} chassis mode lost"
    if "control_owned_by_other_port" in problem:
        return f"WAIT: {port} chassis owned by another port"
    if problem.startswith("FAULT"):
        return f"WAIT: {port} chassis fault"
    return f"WAIT: {port} chassis protocol error"


def port_candidates(configured):
    """配置端口优先，其后是其它蓝牙 SPP 串口。

    本机有两个蓝牙串口（COM6 传出、COM7 传入）。写死一个端口后，一旦 Windows
    拒绝打开它（错误 121「信号灯超时时间已到」），自动重连只会对着同一个坏端口
    反复 open，把蓝牙栈越搅越乱——上一局就这样卡了 200 多秒。
    """
    configured = (configured or "").strip().upper()
    try:
        others = [port for port in bluetooth_ports() if port.upper() != configured]
    except Exception:                 # noqa: BLE001 - 列不出端口就当没有备选
        others = []
    return [configured] + others if configured else others


def run(args, calib, drive):
    # 混合架构笔记本（P/E 核）上 OpenCV 默认按逻辑核数开到 20–32 个线程，反而抢占调度并放大抖动。
    if cv2.getNumThreads() > 8:
        cv2.setNumThreads(8)
    # Python 3.12 on this Windows host measures monotonic() in 15.6 ms ticks.
    # Share the finer clock across frame stamps, planning and serial deadlines.
    clock = time.perf_counter
    duration = getattr(args, "duration", DURATION) or math.inf
    start_stage = getattr(args, "start_stage", "collect")
    policy = SweepPolicy(duration=duration, start_stage=start_stage)
    vision = task_vision(args, calib, detect_obstacles=args.obstacles, clock=clock)
    camera = vision.camera
    stream_trace = deque(maxlen=400)
    # 端口候选：配置端口优先，其后是其它蓝牙 SPP 端口。Windows 对某个端口返回
    # 121（信号灯超时）时换下一个再试，而不是对着同一个坏端口反复 open。
    candidates = port_candidates(drive.port) if drive else []
    candidate_at = 0

    def make_link():
        """下一次要连的端口：按候选列表轮换，配置端口排第一。"""
        nonlocal candidate_at
        port = candidates[candidate_at % len(candidates)] if candidates else drive.port
        return ChassisLink(port, layout=f"{drive.layout} 1 1 1 1", strict=True,
                           require_full_pwm=True, stream_pipeline=True, renew_stream=True,
                           clock=clock, stream_trace=stream_trace, telemetry=True)

    link = make_link() if drive else None
    link_connect_deadline = None
    # 端口打不开时延长退避，继续使用配置中的底盘传出端口。
    retry_gap = AUTO_RETRY_S

    recorder = make_recorder(getattr(args, "record", None))
    started = None
    paused = False
    pause_reason = ""
    # 自动重连 / 自动恢复的进度，仅在本次暂停周期内有效。
    retry_at = None
    retries = 0
    resume_at = None
    auto_resumes = 0
    resumed_at = 0.0
    exhausted_notice = False
    # 暂停成本统计：次数、上次暂停时刻、累计停驶时长，写进控制台和诊断日志。
    pause_count = 0
    paused_at = 0.0
    paused_total = 0.0
    # 轮速观测：开环下固件也会测速，主机据此发现打滑/空转/被顶住。
    # 只做诊断，不参与控制决策——比赛策略仍然按视觉闭环走。
    slip = SlipMonitor()
    slip_note = ''
    slip_output, slip_since, slip_stamp = None, -math.inf, -math.inf
    state = TaskState.WAITING
    state_note = "等待画面与底盘"
    caps_notice_shown = False    # 本次会话是否已提示「握手跳过 CAPS」
    last_state = None
    snapshot_scene = [None]      # set_state 记录状态时需要最近一帧场景

    def set_state(new_state, note=None, scene=None):
        """记录状态转移；只在真的变化时写日志，避免每帧刷屏。"""
        nonlocal state, state_note, last_state
        changed = new_state != state
        state, state_note = new_state, note or state_note
        if changed:
            diagnostics.add(clock(), f"状态 {state.value}",
                            scene if scene is not None else snapshot_scene[0],
                            detail=state_note)
            last_state = state
    policy_side = None
    last_scene = None
    last_frame = None
    last_observed_stamp = None
    stable = 0
    jump_frames = 0            # 连续位姿跳变的帧数，见 POSE_JUMP_LIMIT
    had_transient_stale = False
    last_notice = None
    last_title = None
    queued_output = None
    queued_horizon = MOTION_HORIZON_S
    last_short_frame = None
    diagnostics = TaskDiagnostics(clock())
    mode = f"task {drive.port}/{drive.layout}" if link else "preview"
    backend = vision.detector.provider if vision.detector is not None else "HSV"
    diagnostics.add(diagnostics.began, f"{mode} | detector={backend} | obstacles={args.obstacles}")
    cam_pos = calib.camera_position() if calib is not None and hasattr(calib, "camera_position") else None
    if cam_pos is not None:
        tag_height = getattr(args, "tag_height_mm", None)
        height_note = (f"固定 Tag 高度 {tag_height:.0f} mm"
                       if tag_height is not None and tag_height > 0 else "自动按 Tag 投影尺度")
        cam_msg = (f"相机视差校正已启用：反推机位 ({cam_pos[0]:+.2f}, {cam_pos[1]:+.2f}, {cam_pos[2]:.2f}) m，"
                   f"{height_note}还原地面坐标")
        print(cam_msg, flush=True)
        diagnostics.add(diagnostics.began, cam_msg)
    try:
        if not args.obstacles:
            print("障碍检测开关关闭：不识别、也不避让对方车体（主菜单 7 可打开）。", flush=True)
        camera.start()
        vision.thread.start()
        if link:
            link.start()
            link_connect_deadline = clock() + link.connect_timeout_s
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(WINDOW, 720, 720)
        waiting = np.zeros((720, 720, 3), np.uint8)
        next_tick = clock()
        while True:
            now = clock()
            vision_problem = vision.error or camera.error
            link_problem = link.error if link else None
            # 原地重握手（看门狗停车后解锁）只有几十毫秒，不是链路故障：
            # 不暂停、不重连、不把 ready 当假。这里只标记「这一帧别下发指令」。
            # 用 `is True` 判断，避免测试里的 Mock 属性被当成真值。
            link_rearming = bool(link and getattr(link, "rearming", False) is True)
            if (link and not link.ready and not link_problem and not link_rearming and link.opening
                    and link_connect_deadline is not None and now >= link_connect_deadline):
                link_problem = str(link.connection_timeout(link.connect_timeout_s))
            if link and link.ready:
                link_connect_deadline = None
                retry_at, retries, retry_gap = None, 0, AUTO_RETRY_S
            snapshot = vision.display_latest
            scene, frame, label = snapshot if snapshot is not None else (None, waiting, "waiting for camera")
            snapshot_scene[0] = scene
            observed_stamp = scene["stamp"] if scene is not None else None
            new_observation = observed_stamp != last_observed_stamp
            last_observed_stamp = observed_stamp
            valid = not vision_problem and fresh(scene, now)
            if vision_problem:
                label = str(vision_problem)
            elif scene is not None and scene["valid"] and not valid:
                label = "vision stale"
            if (valid and vision.home_side is not None
                    and scene["home_side"] != vision.home_side):
                valid = False
                label = "waiting for selected home side"
            running = started is not None and not paused
            holding_scene = False
            if running and not vision_problem:
                gap_limit = STALE_PAUSE_S if had_transient_stale else MAX_AGE
                if (valid and last_scene is not None and scene is not last_scene
                        and pose_changed_too_fast(scene, last_scene, max_dt=gap_limit)):
                    # 主循环会多次读取同一相机帧，只在新帧上累计跳变。
                    jump_frames += int(new_observation)
                    valid = False
                    label = "pose jump or gap"
                    can_hold = jump_frames < POSE_JUMP_LIMIT
                else:
                    if new_observation:
                        jump_frames = 0
                    can_hold = scene is not None and not scene["valid"]
                if can_hold and fresh(last_scene, now):
                    # 只复用经过任务检查的场景，避免把上一张跳变帧用作定位。
                    scene, frame = last_scene, last_frame
                    valid = holding_scene = True
                if valid:
                    had_transient_stale = False
            else:
                jump_frames = 0
                had_transient_stale = False
            if valid and scene is not last_scene:
                side = scene["home_side"]
                if not running and policy_side != side:
                    policy = SweepPolicy(duration=duration, start_stage=start_stage)
                    policy_side = side
                if not running and can_start(scene):
                    # 视觉耗时偏高时（如平衡电源下 160–200 ms），两帧之间主循环时钟可能短暂
                    # 越过 MAX_AGE；只要相邻有效帧间隔仍在 STALE_PAUSE_S 内，就连续累计稳定帧。
                    contiguous = (last_scene is not None and last_scene.get("valid")
                                  and 0. < scene["stamp"] - last_scene["stamp"] <= STALE_PAUSE_S)
                    steady = (contiguous
                              and scene["home_side"] == last_scene["home_side"]
                              and math.dist(scene["robot"][:2], last_scene["robot"][:2]) < .01
                              and abs(wrap(scene["robot"][2] - last_scene["robot"][2])) < .10)
                    stable = stable + 1 if steady else 1
                elif not running:
                    stable = 0
                last_scene, last_frame = scene, frame
                policy.update(scene)
            if valid and not policy.valid:
                valid = False
                label = "invalid scene geometry"
            if vision.error:
                visual_detail = f"视觉线程异常 · {vision.error}。可保留窗口查看，重新打开菜单可重启检测。"
            elif camera.error:
                visual_detail = f"手机取流异常 · {camera.error}。正在自动重连。"
            else:
                visual_detail = "" if valid else vision_wait_reason(label, scene)
            visual_label = "WAIT: phone/camera" if vision_problem else label
            link_detail = (f"底盘 {link.port} 连接异常 · {link_problem.rstrip('。 ')}。" if link_problem
                           else "等待底盘握手。" if link and not link.ready else "")
            # 画面本身有效、相机与底盘均无报错时，偶发超过 MAX_AGE(350 ms) 但未到
            # STALE_PAUSE_S 的短暂抖动只停机等下一帧（fresh() 会拦下运动指令），
            # 不直接暂停并丢掉正在执行的整条路线，避免半路跳路径和累计无效暂停。
            transient_stale = (running and not valid and not vision_problem
                               and not (link and (link_problem or not link.ready))
                               and label == "vision stale"
                               and scene is not None and scene.get("valid")
                               and now - scene["stamp"] < STALE_PAUSE_S)
            if transient_stale:
                had_transient_stale = True
            if running and ((not valid and not transient_stale)
                            or (link and (link_problem or not link.ready))):
                if link:
                    link.stop()
                paused = True
                running = False
                stable = 0
                queued_output, queued_horizon, last_short_frame = None, MOTION_HORIZON_S, None
                # 只丢运动计划，保留 opening/wall/clusters 阶段、失败记忆和已选墙面：
                # 一次掉帧不该让车把已经推完的横推再做一遍。真正换己方半区时才重建策略。
                policy.drop_route(now, f"暂停保留 {policy.stage} 阶段，恢复后按新画面继续")
                pause_reason = " ".join(part for part in (visual_detail, link_detail) if part)
                event = "任务已暂停并请求停车" if link else "策略预览已暂停"
                pause_count += 1
                paused_at = now
                print(f"{event} · {pause_reason}（已保留 {policy.stage} 阶段，恢复时不重做；"
                      f"本次为第 {pause_count} 次暂停，恢复至少需 {PAUSE_COST_S:.2f} s）", flush=True)
                diagnostics.add(now, event, scene, rejected=vision.rejected_label,
                                detail=f"{pause_reason} | 第 {pause_count} 次暂停")
                # Require fresh observations after the stop before re-arming.
                last_scene, last_frame = scene, frame
                resume_at = None
                set_state(TaskState.PAUSED, pause_reason, scene)
            # 比赛期间无人干预：只要链路异常就持续按退避安排自动重连，绝不因次数用尽永久停死。
            if link and link_problem is not None and retry_at is None:
                retry_at = now + retry_gap
            if link_problem and link and retry_at is not None and now >= retry_at:
                retry_at = None
                retries += 1
                open_failed = ("could not open port" in link_problem
                               or "串口还没打开完成" in link_problem)
                # 写超时也按「端口层面不可用」处理：蓝牙串口能打开但写不进去，
                # 说明这个 COM 口背后没有可用设备（典型是空占位端口），
                # 换端口比对着它反复写更有意义，退避同样翻倍。
                write_failed = "Write timeout" in link_problem or "串口写入" in link_problem
                if open_failed or write_failed:
                    retry_gap = min(RETRY_BACKOFF_MAX_S, retry_gap * 2)
                else:
                    retry_gap = (min(RETRY_BACKOFF_MAX_S, AUTO_RETRY_S * 2)
                                 if retries >= AUTO_RETRIES else AUTO_RETRY_S)
                print(f"自动重连底盘 {link.port}（第 {retries} 次）…", flush=True)
                diagnostics.add(now, f"自动重连底盘（第 {retries} 次）",
                                scene, detail=link_problem)
                link.close()
                previous = link.port
                if (open_failed or write_failed) and len(candidates) > 1:
                    # 端口层面不可用才换：错误 121 是 Windows 蓝牙栈拒绝这个
                    # COM 口，写超时是端口背后没有可用设备（空占位端口）。
                    # 两种情况重开同一个都没意义。
                    candidate_at += 1
                link = make_link()
                if link.port != previous and (open_failed or write_failed):
                    print(f"端口 {previous} 不可用，改试 {link.port}", flush=True)
                    diagnostics.add(now, f"换端口重连 {link.port}", scene,
                                    detail=f"原端口 {previous}：{link_problem}")
                link.start()
                link_connect_deadline = clock() + link.connect_timeout_s
                link_problem = None
                link_detail = "等待底盘握手。"
            transient_prestart_stale = (not running and not valid and not vision_problem
                                        and label == "vision stale"
                                        and scene is not None and scene.get("valid")
                                        and now - scene["stamp"] < STALE_PAUSE_S)
            if not valid and not transient_prestart_stale:
                stable = 0
            usable = valid
            ready = usable and stable >= STABLE_FRAMES and (
                link is None or not link_problem and link.ready and not link.busy
                and not link_rearming)
            # 比赛期间无人干预：暂停后条件自行恢复就始终自动继续，绝不因次数用尽永久停死。
            # 连跑满 3 秒清零抖动计数；连续抖动超过 AUTO_RETRIES 次时延长沉降退避，而非停机。
            if running and started is not None and now - resumed_at > 3.:
                auto_resumes = 0
            if paused:
                delay = AUTO_RESUME_BACKOFF_S if auto_resumes >= AUTO_RETRIES else AUTO_RESUME_DELAY_S
                if resume_at is None:
                    resume_at = now + delay
                if ready and now >= resume_at and started + duration > now:
                    resume_at = None
                    paused = False
                    auto_resumes += 1
                    resumed_at = now
                    exhausted_notice = False
                    policy.start_time = started      # 原 90 秒计时继续，不重置
                    lost = now - paused_at
                    paused_total += lost
                    message = (f"自动恢复（第 {auto_resumes} 次）· 沿用 "
                               f"{policy.stage} 阶段，按当前位姿重新选路，原计时继续")
                    print(f"{message}。本次暂停 {lost:.2f} s"
                          f"（估算下限 {PAUSE_COST_S:.2f} s），累计暂停 {paused_total:.1f} s", flush=True)
                    diagnostics.add(now, message, scene, rejected=vision.rejected_label,
                                    detail=f"本次暂停 {lost:.2f}s，累计 {paused_total:.1f}s，"
                                           f"共 {pause_count} 次")
                    running = True
                    set_state(TaskState.STARTING, "自动恢复，等新帧递出指令", scene)
            else:
                resume_at = None
            command = None
            duty = None
            opening_leg = None
            motion_label = ""
            if not running:
                slip_note, slip_output = '', None
            if started is not None and math.isfinite(duration) and now >= started + duration:
                if paused and paused_at is not None:
                    paused_total += now - paused_at
                    paused_at = now
                # 到点：显式进入 FINISHED，主动停车并有界等待回执，
                # 不能只靠 finally 里 close() 写一句 STOP（链路已断时看不出是谁停的）。
                set_state(TaskState.FINISHED, f"{duration:.0f} 秒到时", scene)
                message = (f"{duration:.0f} 秒到时，停车 · 暂停 {pause_count} 次、"
                           f"累计停驶 {paused_total:.1f} s"
                           f"（占 {100 * paused_total / duration:.0f}%），"
                           f"每次估算下限 {PAUSE_COST_S:.2f} s")
                print(message, flush=True)
                diagnostics.add(now, message, scene,
                                detail=f"pause_count={pause_count} paused_total_s={paused_total:.2f}")
                if link:
                    verdict = stop_link(link, clock,
                                        timeout_s=min(FINISH_STOP_TIMEOUT_S,
                                                      max(0.2, duration)))
                    diagnostics.add(clock(), f"收尾 · {verdict}", scene)
                    print(f"收尾 · {verdict}", flush=True)
                return 0
            if link and link.ready and not link_problem and link.caps_from_cache:
                # 只提示一次：握手走缓存（跳过 CAPS 大回包），现场据此判断
                # 蓝牙是否还需要那条最容易丢的突发回包。
                if not caps_notice_shown:
                    caps_notice_shown = True
                    print(f"{link.port} 握手已跳过 CAPS 大回包（用缓存能力）。"
                          f"若仍频繁断连，问题不在 CAPS 突发。", flush=True)
                    diagnostics.add(now, "握手跳过 CAPS（缓存）", scene,
                                    detail=f"caps_cache=hit port={link.port}")
            if not running:
                if ready:
                    side = scene["home_side"].upper()
                    action = "SPACE resume" if paused else "SPACE start | B/Y change home"
                    label = f"{'READY' if link else 'PREVIEW'} | {side} home | {action}"
                    if not paused:
                        set_state(TaskState.READY, "条件齐备，等空格", scene)
                elif link_problem:
                    retry_hint = "auto retry" if retry_at is not None else "R reconnect"
                    label = f"{chassis_wait_label(link.port, link_problem)} | {retry_hint}"
                    if not paused:
                        set_state(TaskState.WAITING, f"底盘异常：{link_problem}", scene)
                elif valid:
                    if not usable:
                        label = "waiting for newer frames"
                    elif not can_start(scene):
                        label = "place robot inside the surveyed field"
                    elif stable < STABLE_FRAMES:
                        label = f"waiting for stable ID {TAG_ID}"
                    else:
                        label = chassis_wait_label(link.port, None) if link else "waiting to start"
                    if not paused:
                        set_state(TaskState.WAITING, label, scene)
                else:
                    if not paused:
                        set_state(TaskState.WAITING, label or "等待画面", scene)
            else:
                route = policy.route if getattr(policy, 'stage', None) == 'opening' else None
                if route is not None:
                    opening_leg = route.legs[policy.leg_index]
                if link_rearming:
                    queued_output = None
                    queued_horizon = MOTION_HORIZON_S
                    slip_note, slip_output = '', None
                    motion_label = " | WAIT: chassis rearm"
                else:
                    duty = policy.step(now)
                    if link:
                        command = duty
                        short = policy.short_motion
                        wall_pulse = getattr(policy, 'wall_pulse', False) is True
                        horizon = WALL_HORIZON_S if wall_pulse else (SHORT_HORIZON_S if short else MOTION_HORIZON_S)
                        after_plan = clock()
                        turn_cutoff = (getattr(policy, 'turn_pulse_until', None) if wall_pulse
                                       else getattr(policy, 'edge_turn_cutoff', None))
                        if not isinstance(turn_cutoff, (int, float)):
                            turn_cutoff = None
                        end = motion_deadline(scene, after_plan, started, duration, short=short, wall_pulse=wall_pulse,
                                              turn_cutoff=turn_cutoff)
                        if holding_scene:
                            end = min(end, scene["stamp"] + MAX_AGE)
                        active_outputs = set(link.stream_outputs)
                        if queued_output is not None:
                            active_outputs.add(queued_output)
                        active_horizon = queued_horizon
                        # 普通行驶切到常规短驱动（靠近航点/微调）时，只要新旧指令均通过
                        # policy.safe() 净空校验就直接覆盖目标，不先发 STOP 刹停导致一卡一卡；
                        # 仅切进最后贴墙微脉冲（wall_pulse）时才先停稳再点动。
                        changing_to_short = bool(active_outputs) and wall_pulse and horizon < active_horizon
                        frame_ready = (not camera.error and not vision.error
                                       and after_plan + STREAM_RESERVE < end and fresh(scene, after_plan)
                                       and scene["home_side"] == vision.home_side)
                        allowed = (frame_ready and any(command) and not changing_to_short
                                   and policy.safe(estimate_motion(command), after_plan, horizon=horizon)
                                   and all(policy.safe(estimate_motion(output), after_plan,
                                                       horizon=active_horizon) for output in active_outputs))
                        if not allowed:
                            if not frame_ready:
                                motion_label = " | HOLD: frame timing"
                            elif not any(command):
                                motion_label = " | HOLD: policy stop"
                            elif changing_to_short:
                                motion_label = " | HOLD: switching to short drive"
                            else:
                                motion_label = " | HOLD: motion safety"
                            if active_outputs:
                                # 策略周期性重判的 HOLD：已经停稳时不必重复发 STOP。
                                # 这里允许去重，是因为车本来就该停；键盘松键、
                                # 暂停、收尾那些一次性停车仍走默认（必须真发）。
                                link.stop(dedupe=True)
                                queued_output = None
                                queued_horizon = MOTION_HORIZON_S
                        elif vision.display_latest is not snapshot:
                            motion_label = " | WAIT: new scene"
                        elif (wall_pulse and scene["stamp"] == last_short_frame
                              and after_plan - scene["stamp"] > SHORT_REUSE_AGE_S):
                            # 仅贴墙微脉冲要求严格在 SHORT_REUSE_AGE_S 内复用同一帧；
                            # 常规短驱动已由 fresh() (< 350 ms) 与 policy.safe() 兜底，
                            # 不再在 250 ms 处空等断流导致频繁 lease guard STOP 顿挫。
                            motion_label = " | WAIT: short drive needs new frame"
                        else:
                            try:
                                accepted = link.stream(*command, valid_until=end)
                            except ValueError as error:
                                # 策略给出越界目标（非整数、超限、轮占空比不足）属于
                                # 本帧指令问题，降级为 HOLD 等下一帧重新规划；不能让它
                                # 冒到顶层异常把整局结束。若车仍在执行旧指令则同步停车。
                                accepted = False
                                motion_label = " | HOLD: invalid target"
                                if active_outputs:
                                    link.stop(dedupe=True)
                                    queued_output = None
                                    queued_horizon = MOTION_HORIZON_S
                                diagnostics.add(after_plan, f"指令被拒绝 | {command} | {error}", scene)
                                print(f"指令被拒绝，本帧按住不发 | {command} | {error}", flush=True)
                            if accepted:
                                queued_output = command
                                queued_horizon = horizon
                                if short:
                                    last_short_frame = scene["stamp"]
                            elif not motion_label:
                                motion_label = " | WAIT: PWM stream"
                        # Compare each telemetry sample only against the accepted command
                        # that was active when it arrived, and clear hints on a hold.
                        active = queued_output if allowed and queued_output == command else None
                        if active != slip_output:
                            slip_note, slip_output, slip_since = '', active, after_plan
                        sample = link.wheel_sample() if active else None
                        if isinstance(sample, tuple) and slip_since <= sample[0] <= after_plan and after_plan - sample[0] <= .25:
                            if sample[0] > slip_stamp:
                                slip_stamp, speeds = sample
                                slip_note = slip.describe(slip.update(channel_pwm(*active, link.layout), speeds, now=now))
                        else:
                            slip_note = ''
                # 已发出指令、预览运行中或已清空待机，都属于计时中的任务。
                if queued_output is not None or link is None or policy.stage == 'standby':
                    set_state(TaskState.RUNNING, f"{policy.stage}/{policy.phase}", scene)
                elif state is TaskState.STARTING:
                    state_note = motion_label.strip(" |") or "等新帧递出指令"
                timer = (f"{max(0., duration - (now - started)):.1f}s left"
                         if math.isfinite(duration) else f"{now-started:.1f}s")
                count = getattr(policy, 'estimated_cargo_count', 0)
                cargo_label = (f"cargo ~{count}/{COLLECT_TARGET}"
                               if getattr(policy, 'stage', '') == 'collect' else f"cargo ~{count}")
                label = f"{'RUN' if link else 'PREVIEW'} | {policy.phase} | {timer} | {cargo_label}{motion_label}"
            status = f"{policy.phase} | {policy.reason}{motion_label}" if running else label
            if running:
                notice = f"{'自主任务' if link else '策略预览'}运行中 · {policy.reason or policy.phase}"
                if policy.stage == 'standby':
                    notice = f"{'自主任务' if link else '策略预览'} · 已在对方半区停车待机"
                elif motion_label == " | HOLD: motion safety":
                    cargo = policy.blocked_by_cargo(estimate_motion(duty)) if duty else ''
                    notice += (f" · {cargo}，本帧按住不发。" if cargo
                               else " · 净空检查拦截了运动指令。")
                elif motion_label == " | HOLD: invalid target":
                    notice += " · 策略指令越界，本帧按住不发，下一帧重新规划。"
                elif policy.stage == 'collect' or count:
                    notice += f" · 估计车底共有 {count} 块"
                elif getattr(policy, "carrying", False):
                    notice += f" · {policy.carry_reason or '车底储存腔内有物块'}"
                if slip_note:
                    notice += f" · {slip_note}"
            elif ready:
                if paused:
                    readiness = "画面和底盘已就绪" if link else "画面已就绪"
                    notice = f"{readiness}。条件恢复后自动继续（也可按空格立即恢复），原计时继续。"
                else:
                    notice = "可以按空格发车。" if link else "可以按空格开始策略预览。"
            else:
                waiting_on = [part for part in (visual_detail, link_detail) if part]
                if not waiting_on and valid:
                    if not usable:
                        waiting_on.append("新帧剩余有效时间不足，等待新画面。")
                    elif not can_start(scene):
                        waiting_on.append("车顶 Tag 超出可发车范围，请核对车的位置。")
                    elif stable < STABLE_FRAMES:
                        waiting_on.append(f"等待连续 {STABLE_FRAMES} 帧稳定的 ID {TAG_ID} 位姿。")
                    elif link and link.busy:
                        waiting_on.append("底盘尚未完成停车确认或冷却。")
                if not waiting_on:
                    waiting_on.append(pause_reason or "等待启动条件满足。")
                prefix = "任务暂停" if paused and link else "策略预览暂停" if paused else "等待启动"
                notice = f"{prefix} · {' '.join(waiting_on)}"
            diagnostics.add(clock(), status, scene, command=command, rejected=vision.rejected_label,
                            opening_leg=opening_leg,
                            detail=" ".join(part for part in (visual_detail, link_detail, slip_note)
                                            if part))
            title = window_title(link, state, policy=policy if running else None, paused=paused,
                                 phase=policy.phase if running else '')
            if notice != last_notice or title != last_title:
                if notice != last_notice:
                    print(notice, flush=True)
                show_status_title(WINDOW, title)
                last_notice = notice
                last_title = title
            display = cv2.resize(frame, (720, 720), interpolation=cv2.INTER_AREA)
            if valid:
                # 画布覆盖「场地 + 两侧边距」，比例必须按整个画布算，否则路线和
                # 障碍框会整体朝左上偏移（边距 120 mm 时 1 米处偏约 100 px）。
                canvas_metres = calib.field_mm / 1000 + 2 * calib.margin_mm / 1000
                scale = display.shape[0] / canvas_metres
                # 场地左上角在画布中的像素，缩放到 display 后的偏移。
                origin = calib.offset * display.shape[0] / calib.canvas_size
                direction = -1 if scene["home_side"] == "yellow" else 1
                if running and policy.route is not None:
                    def route_pixel(point):
                        return field_to_display(point, scene, origin, scale)

                    horizon = None
                    # 绿圈只跟「真的递出去的那条指令」走：被 HOLD 住的帧不画，
                    # 否则会误以为车正按这个方向移动。
                    motion = duty if link is None else queued_output
                    if motion and any(motion):
                        vx, vy, wz = estimate_motion(motion)
                        step = (queued_horizon if link else
                                WALL_HORIZON_S if policy.wall_pulse else
                                SHORT_HORIZON_S if policy.short_motion else MOTION_HORIZON_S)
                        dx, dy = world(vx * step, vy * step, scene["robot"][2])
                        if math.hypot(dx, dy) >= .005:
                            horizon = (scene["robot"][0] + dx, scene["robot"][1] + dy,
                                       scene["robot"][2] + wz * step)
                    try:
                        draw_route(display, policy.route, policy.leg_index, scene["robot"],
                                   route_pixel, horizon=horizon, radius=.085 * scale)
                    except Exception:      # noqa: BLE001 - 画路线出错不影响控制
                        pass
                # 车体通常斜着停，轴对齐框会明显偏离轮廓。只画贴合轮廓的旋转矩形，
                # 不要叠加轴对齐框——两者同色同时画会看成「框还是正的」。
                # x/y 在 observe 里都乘过 direction，因此两个方向都要乘回 direction，
                # 与上面 policy.obstacles 的轴对齐框用同一个换算公式。
                for ox, oy, half_long, half_short, angle in scene.get("obstacle_shapes", ()):
                    cx = origin + (.6 + direction * ox) * scale
                    cy = origin + (.6 - direction * (oy + scene["seam_bias"])) * scale
                    # `angle` 与显示画布同属未翻转的场地坐标系（180° 旋转不改变矩形轴线方向）。
                    deg = -math.degrees(angle)
                    # `cv2.boxPoints` 的第一个尺寸沿 angle 方向，`angle` 是长边方向，
                    # 所以长边放第一分量。放反会让宽高互换，框缩成一半且方向偏 90°。
                    box = cv2.boxPoints(((cx, cy),
                                         (2 * half_long * scale, 2 * half_short * scale), deg))
                    cv2.polylines(display, [np.int32(box)], True, (255, 100, 0), 2)
            cv2.rectangle(display, (0, 0), (720, 34), (20, 20, 20), -1)
            header = visual_label if vision_problem and not link_problem else label
            if paused and started is not None and math.isfinite(duration):
                header = f"{max(0., duration - (now - started)):.1f}s left | {header}"
            cv2.putText(display, header, (8, 23), cv2.FONT_HERSHEY_SIMPLEX, .56, (240, 240, 240), 1)
            # Keep the detected objects visible while the action waits for its prerequisites.
            if not valid or link_problem:
                cv2.rectangle(display, (0, 34), (720, 74), (0, 0, 140), -1)
                note = visual_label if not valid else "vision ready"
                visible = scene or {}
                tags = ",".join(map(str, visible.get("tag_ids", ()))) or "-"
                message = (f"{note[:42]} | field {'yes' if visible.get('field_visible') else '-'}"
                           f" | red {visible.get('red_count', 0)} | tag {tags}")
                cv2.putText(display, message, (8, 60), cv2.FONT_HERSHEY_SIMPLEX,
                            .52, (255, 255, 255), 1)
            cv2.imshow(WINDOW, display)
            # 录帧：把带路线叠加的完整画面按节流存盘，便于事后（或由开发方）
            # 回看「当时画面到底长什么样、路线为什么那样选」。只写文件，不改任何
            # 决策，也不额外取流，所以不会和任务抢相机。
            if recorder is not None:
                recorder(now, display, scene, policy, label, motion_label)
            key = cv2.waitKey(1) & 0xff
            if key in (27, ord("q"), ord("Q")) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                diagnostics.add(clock(), "用户退出", scene)
                return 0
            if link_problem and key in (ord("r"), ord("R")):
                print(f"正在重新连接底盘 {link.port}。握手成功后仍需等待稳定画面。", flush=True)
                link.close()
                previous = link.port
                if len(candidates) > 1 and ("could not open port" in link_problem
                                            or "串口还没打开完成" in link_problem
                                            or "Write timeout" in link_problem
                                            or "串口写入" in link_problem):
                    candidate_at += 1        # 手动重连同样换端口，不重开坏端口
                link = make_link()
                if link.port != previous:
                    print(f"手动重连改试 {link.port}（原端口 {previous}）", flush=True)
                link.start()
                link_connect_deadline = clock() + link.connect_timeout_s
                link_problem = None
                link_detail = "等待底盘握手。"
                retry_at, retries, retry_gap = None, 0, AUTO_RETRY_S
            if started is None and key in (ord("b"), ord("B"), ord("y"), ord("Y")):
                vision.home_side = "blue" if key in (ord("b"), ord("B")) else "yellow"
                stable = 0
            if key == ord(" ") and not running:
                latest = vision.display_latest[0] if ready else None
                now = clock()
                if (not camera.error and not vision.error and (link is None or link.ready and not link.error)
                        and fresh(latest, now) and latest["home_side"] == scene["home_side"]
                        and can_start(latest)):
                    vision.home_side = scene["home_side"]
                    resuming = paused
                    started = now if started is None else started
                    paused = False
                    resume_at = None
                    # 人工恢复后重新给自动恢复次数配额，否则「用尽」后即使手动
                    # 救回来，下一次掉线也不会再自动继续。
                    auto_resumes = 0
                    resumed_at = now
                    exhausted_notice = False
                    policy.start_time = started
                    color = "蓝区" if vision.home_side == "blue" else "黄区"
                    mode = "任务" if link else "预览"
                    if resuming:
                        lost = now - paused_at
                        paused_total += lost
                        message = (f"{mode}手动恢复 · 沿用 {policy.stage} 阶段，按当前位姿重新选路，"
                                   f"原计时继续。本次暂停 {lost:.2f} s，"
                                   f"累计暂停 {paused_total:.1f} s（共 {pause_count} 次）")
                    else:
                        limit = (f"，{duration:.0f} 秒计时" if math.isfinite(duration) else "，不限时")
                        stage_label = {"collect": f"车底估计达到 {COLLECT_TARGET} 块后推块",
                                       "clusters": "直接逐群清扫",
                                       "opening": "从旧开局横推开始"}.get(start_stage, start_stage)
                        message = f"{mode}开始，己方为{color}{limit}，{stage_label}"
                    set_state(TaskState.STARTING, "已获准出发，等新帧递出指令", scene)
                else:
                    reason = "启动条件在按键后发生变化，等待稳定新画面及底盘就绪。" if ready else notice
                    action = "发车未接受" if link else "预览未开始"
                    message = f"{action} | {reason}"
                diagnostics.add(now, message, scene, rejected=vision.rejected_label)
                print(message, flush=True)
            next_tick = max(next_tick + 1/30, clock())
            time.sleep(max(0., next_tick - clock()))
    except KeyboardInterrupt:
        diagnostics.add(clock(), "用户中断（Ctrl+C）", snapshot_scene[0])
        raise
    except Exception as error:          # noqa: BLE001 - 顶层兜底：先停车再退出
        # 单帧异常不该把车留在运动状态。这里先尽力停车并等回执，把结论写进
        # 诊断日志，然后照常退出——退出码和以前一致，但现场能看出是谁停的车。
        detail = f"任务异常退出 | {type(error).__name__}: {error}"
        diagnostics.add(clock(), detail, snapshot_scene[0])
        print(f"{detail}。正在停车…", flush=True)
        if link:
            verdict = stop_link(link, clock)
            diagnostics.add(clock(), f"异常收尾 · {verdict}", snapshot_scene[0])
            print(f"异常收尾 · {verdict}", flush=True)
        raise
    finally:
        if link:
            link.close()
        vision.stop.set()
        camera.close()
        if vision.thread.is_alive():
            vision.thread.join(timeout=1.)
        cv2.destroyAllWindows()
        if recorder is not None:
            recorder.close()
        diagnostics.save(tuple(stream_trace))


def build_parser() -> argparse.ArgumentParser:
    """Task CLI; its defaults are also the detection defaults of menu 13's view."""
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--configure", action="store_true", help="用相机和四轮编码器自动标定车体运动")
    modes.add_argument("--preview", action="store_true", help="运行视觉与策略，禁用串口输出")
    parser.add_argument("--config", type=Path, help="底盘配置文件（默认 windows/task_drive.json）")
    parser.add_argument("--calibration", type=Path, default=HERE / "field_calib.json")
    parser.add_argument("--scrcpy-dir", type=Path, default=Path(r"E:\scrcpy\scrcpy-win64-v5.0.1"))
    parser.add_argument("--rotate", default="auto",
                        choices=("0", "90", "180", "270", "auto"),
                        help="auto 表示按蓝黄地面自动判断黄区朝上（推荐）")
    parser.add_argument("--max-size", type=int, default=1280)
    parser.add_argument("--no-track", action="store_true",
                        help="关闭块级合并/确认/平滑，回到逐帧原始列表")
    parser.add_argument("--detector", choices=("auto", "onnx"), default="auto",
                        help="优先使用 ONNX，出错时自动启用备选检测")
    parser.add_argument("--obstacles", dest="obstacles", action="store_true", default=None,
                        help="打开对方车体障碍检测（默认按 windows/detection_flags.json）")
    parser.add_argument("--no-obstacles", dest="obstacles", action="store_false",
                        help="关闭障碍检测")
    parser.add_argument("--onnx-model", type=Path,
                        default=HERE / "models" / "red_block.onnx")
    parser.add_argument("--onnx-device", choices=("auto", "gpu", "cpu"), default="auto",
                        help="ONNX 推理后端；auto 有 CUDA 就用 GPU")
    parser.add_argument("--duration", type=float, default=DURATION,
                        help="比赛默认 90 秒，调试时可传 0 不限时")
    parser.add_argument("--start-stage", choices=("collect", "opening", "clusters"), default="collect",
                        help=f"collect 车底估计达到 {COLLECT_TARGET} 块后推块（默认），clusters 直接逐群清扫，opening 旧开局横推")
    parser.add_argument("--tag-height-mm", type=float, default=DEFAULT_TAG_HEIGHT_MM,
                        help=f"车顶 Tag 离地高度（毫米，默认 {DEFAULT_TAG_HEIGHT_MM:.0f}；传 0 改用 Tag 投影放大率自动估算）")
    parser.add_argument("--record", type=Path, default=None,
                        help="把带路线叠加的画面按 0.4 s 一帧存成 jpg（默认关闭）；"
                             "传目录则在其下建 frames/，同时写 index.json 记录每帧的"
                             "阶段、路线、载物估计等，便于事后回看")
    return parser


def main():
    args = build_parser().parse_args()
    args.rotate = None if args.rotate == "auto" else int(args.rotate)
    if args.obstacles is None:
        args.obstacles = obstacles_enabled()
    try:
        calib = optional_calibration(args.calibration)
        if args.configure:
            return configure(args, calib)
        try:
            drive = None if args.preview else DriveConfig.load(args.config)
        except (OSError, ValueError, TypeError, KeyError) as error:
            print(f"底盘配置不可用，打开识别预览：{error}", flush=True)
            drive = None
        return run(args, calib, drive)
    except (RuntimeError, OSError, ValueError, TypeError, KeyError, cv2.error) as error:
        print(f"任务退出：{error}", file=sys.stderr)
        return 1
    except (KeyboardInterrupt, EOFError):
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
