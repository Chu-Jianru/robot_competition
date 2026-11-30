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
from chassis_link import ChassisLink, STREAM_MIN_MS, STREAM_SEND_MARGIN_S
from detection_flags import obstacles_enabled
from field_view import FieldCalibration
from field_vision import HSV, _obstacles, find_seam, floor_geometry, image_to_world, rectified_floor_border
from orientation import apply_rotation, decide_rotation, field_rotation
from pose_tag import detect
from red_blocks import detect_red_blocks
from tag_detector import TAG_ID, detect_markers, draw_tag_heading
from usb_camera import RetryingCamera, UsbCamera
from vision_status import show_status_title, vision_wait_reason

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "src" / "sweep_robot"))
from sweep_robot.competition_policy import wrap
from sweep_policy import MOTION_HORIZON_S, OUTLINE, SHORT_HORIZON_S, SHORT_LEASE_S, SweepPolicy, estimate_motion

DURATION = 90.0
MAX_AGE = 0.35
STREAM_RESERVE = STREAM_MIN_MS / 1000 + STREAM_SEND_MARGIN_S
# 蓝牙掉线后自动重连：固件连续驱动租期只有 150 ms，链路一断车必定自己停，
# 所以主机可以放心反复重连。Windows 重建 RFCOMM 常常要 10–30 s，给足次数。
AUTO_RETRY_S = 3.0
AUTO_RETRIES = 8
# 暂停后条件自行满足时自动恢复，不再等人工按空格；留一小段沉降时间，
# 避免刚恢复就抢在停车回执和稳定位姿之前发车。
AUTO_RESUME_DELAY_S = 0.5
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


class TaskState(str, Enum):
    """菜单 10 的显式状态。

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
WINDOW = "Sweep Robot | B/Y home | SPACE start | Q / Esc stop"
TASK_LOG_DIR = HERE.parent / "log" / "task_runs"
DRIVE_CONFIG_PATH = HERE / "task_drive.json"
# 车顶 tag 被视差推到标定四边形外的容差；超过这个距离仍判为离场。
TAG_EDGE_TOLERANCE_MM = 60.0
# 红块中心可越过场地边界的距离。贴墙块会因视差整体外移，但它仍算场内目标。
BLOCK_EDGE_TOLERANCE_MM = 80.0
# 画布边缘额外保留的像素，避免贴墙轮廓在画布边界上被二次截断。
EDGE_BLEED_PX = 8
# 车顶 tag 中心到车体红色部件（四个轮子）的外接半径。实测 23 张实拍图中，
# 最远的车轮距 tag 中心约 107 mm；地面红块到最近 tag 的 P25 是 280 mm。
# 取 140 mm：覆盖全部实测车轮，且离地面红块分布留出约 2 倍余量。
OWN_RED_RADIUS_MM = 140.0
# 命中上述半径、且轮廓面积小于该值才判为车轮。正在推的红块即便紧贴车身，
# 只要面积正常就仍然保留给规划器，避免把要扫的块一并丢掉。
OWN_RED_MAX_AREA_MM2 = 700.0

# Roof tag sits ahead of chassis centre and right of its lateral midpoint.
# These outlines follow the observed real car in tag-relative metres (forward, left).
ROBOT_OUTLINE = np.array(OUTLINE)
# Wheels and bumpers sit below the tag plane and can project outside the template.
OBSTACLE_OUTLINE_PAD_MM = 18
OBSTACLE_OWN_RADIUS_MM = 1000 * np.linalg.norm(ROBOT_OUTLINE, axis=1).max() + OBSTACLE_OUTLINE_PAD_MM
ROBOT_WHEELS = (
    np.array([(-.014, .052), (-.014, .101), (-.144, .101), (-.144, .052)]),
    np.array([(-.014, -.071), (-.014, -.031), (-.144, -.031), (-.144, -.071)]),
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
    print(f"已保存 {path}")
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


def project_robot_outline(points, pose, mm_per_px, *, offset=0.0):
    yaw = math.radians(pose.heading_deg)
    c, s = math.cos(yaw), math.sin(yaw)
    # Image y increases downwards; the 50 mm tag gives the local projected scale.
    pixels_per_metre = 1000 * pose.side_mm / (50 * mm_per_px)
    center = np.asarray(pose.center_px, np.float32) + offset
    return np.float32(center + pixels_per_metre * (points @ [[c, -s], [-s, -c]]))


@dataclass(frozen=True)
class ProjectedBlock:
    contour: np.ndarray
    center: tuple[float, float]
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


def observe_pixels(image, detector, scene, *, known_tags=(), tag_id=TAG_ID):
    """Draw independent observations in image pixels without creating a robot pose."""
    marked = image.copy()
    floor = floor_geometry(cv2.cvtColor(image, cv2.COLOR_BGR2HSV))
    if floor is not None:
        cv2.polylines(marked, [np.rint(floor[0]).astype(np.int32)], True, (255, 255, 0), 2)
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
    scene.update(field_visible=floor is not None, tag_ids=tag_ids, red_count=len(detections))
    return marked


def observe(image, calib, stamp, stats=None, detector=None, *, home_side="blue", detect_obstacles=True,
            tag_id=TAG_ID, tag_mm=50.):
    """Warp one frame and return the scene the policy sees.

    `stats` is an optional dict that receives this frame's decision counters
    (reason, seam, tag, component/split counts) for diagnostics; it does not
    change the returned scene.
    A None home_side tracks the robot's current half while staging a run.
    """
    if stats is not None:
        stats.clear()
        stats.update(reason="", seam_px=None, tag_ok=False, candidates=0,
                     instance_area=None, splits=0, kept=0, dropped=0, overlap_dropped=0)
    scene = {"stamp": stamp, "valid": False, "robot": None, "blocks": [], "obstacles": []}

    def fail(label, frame):
        if stats is not None:
            stats["reason"] = label
        return scene, frame, label

    def pixel_preview(label, known_tags=()):
        marked = observe_pixels(image, detector, scene, known_tags=known_tags, tag_id=tag_id)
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
    field_view = calib.warp(image)
    off = calib.offset
    hsv = cv2.cvtColor(view, cv2.COLOR_BGR2HSV)
    field_hsv = cv2.cvtColor(field_view, cv2.COLOR_BGR2HSV)
    blue = cv2.inRange(field_hsv, *HSV["blue"])
    yellow = cv2.inRange(field_hsv, *HSV["yellow"])
    seam = find_seam(blue, yellow)
    markers, tag_error = visible_tags(view, tag_id)
    if tag_error:
        scene["tag_error"] = tag_error
    pose, reason = detect(view, calib, tag_mm, tag_id, unique=True, offset=off, markers=markers)
    if stats is not None:
        stats["tag_ok"] = pose is not None
    if seam is None:
        to_image = np.linalg.inv(calib.canvas_homography())
        tags = [(marker.tag_id, image_to_world(to_image, marker.corners)) for marker in markers]
        return pixel_preview("field seam missing (yellow top, blue bottom)", tags)
    if stats is not None:
        stats["seam_px"] = float(seam)
    metres = calib.mm_per_px / 1000
    # Detection scale remains fixed to the surveyed rectangle. The policy's
    # y=0 follows the observed colour seam, which must lie near the field centre.
    # `seam` is in field-view pixels; canvas pixels are shifted by `off`.
    centred = np.array([[metres, 0, -.6], [0, -metres, .6], [0, 0, 1]])
    homography = calib.homography()
    bias = .6 - metres * seam
    robot = None if pose is None else (pose.x_mm / 1000 - .6, pose.y_mm / 1000 - .6 - bias,
                                       math.radians(pose.heading_deg))
    # 车高视差会把贴墙的车心投影推到四边形外侧一点；留一个小容差，更远仍判为离场。
    tolerance = TAG_EDGE_TOLERANCE_MM / 1000
    outside = robot is not None and not (-.6 - tolerance < robot[0] < .6 + tolerance
                                         and -.6 - tolerance < robot[1] + bias < .6 + tolerance)
    if home_side is None and robot is not None and not outside:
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
    # 画布比场地大一圈：贴墙的轮廓允许越过场地边界，只在场外留够余量后丢弃。
    low_edge, high_edge = off - EDGE_BLEED_PX, off + calib.size + EDGE_BLEED_PX
    wheels = ([] if pose is None else [project_robot_outline(wheel, pose, calib.mm_per_px, offset=off)
                                       for wheel in ROBOT_WHEELS])
    wheel_bounds = [(wheel.min(axis=0), wheel.max(axis=0)) for wheel in wheels]
    tag_center = None if pose is None else np.asarray(pose.center_px, np.float32) + off
    wheel_hits = 0
    projected = []
    for block in detections:
        contour = image_to_world(homography, block["contour_px"]).reshape(-1, 2) + off
        x, y = image_to_world(homography, [block["center_px"]])[0] + off
        if not (low_edge <= x < high_edge and low_edge <= y < high_edge):
            continue
        # 中心在场地外、但轮廓有相当部分压在场内的贴墙块要保留：此前它被整体
        # 丢弃，或者被边界截断后尺寸算小，策略因此低估墙边那一堆。
        if (x < off or x >= off + calib.size or y < off or y >= off + calib.size):
            outside = max(off - x, x - (off + calib.size), off - y, y - (off + calib.size))
            if outside > BLOCK_EDGE_TOLERANCE_MM / calib.mm_per_px:
                continue
        elif cv2.pointPolygonTest(border, (float(x - off), float(y - off)), False) < 0:
            continue
        # 自车轮子是红色，会被当成己方红块；对方车也有红轮，同样会误算成对方红块。
        # 车顶 tag 一定在车上，所以「紧贴 tag + 面积偏小」是自车/对方车红色部件的
        # 可靠特征：实测车轮距 tag 中心 76–107 mm，而地面红块到最近 tag 的 P25 是
        # 280 mm。这里只排除这一小片区域，且要求面积偏小——正在推的红块紧贴车身
        # 但面积正常，必须留给规划器。
        low, high = contour.min(axis=0), contour.max(axis=0)
        if any(np.all(low >= wheel_low) and np.all(high <= wheel_high)
               and all(cv2.pointPolygonTest(wheel, tuple(map(float, point)), False) >= 0 for point in contour)
               for wheel, (wheel_low, wheel_high) in zip(wheels, wheel_bounds)):
            continue
        if (tag_center is not None
                and np.hypot(x - tag_center[0], y - tag_center[1]) * calib.mm_per_px < OWN_RED_RADIUS_MM
                and cv2.contourArea(contour) * (calib.mm_per_px ** 2) < OWN_RED_MAX_AREA_MM2):
            wheel_hits += 1
            continue
        priority = (float(block.get("score", 0.)), not block.get("size_inferred_seed", False),
                    cv2.contourArea(contour))
        projected.append(ProjectedBlock(contour, (x, y), (*low, *high), priority))
    unique = distinct_blocks(projected)
    if stats is not None:
        stats["overlap_dropped"] = len(projected) - len(unique)
        stats["dropped"] += stats["overlap_dropped"]
        stats["kept"] = len(unique)
    for block in unique:
        contour = block.contour
        x, y = block.center
        dx, dy = np.max(np.abs(contour - [x, y]), axis=0) * metres
        radius = math.ceil(max(dx, dy) / metres + 10 / calib.mm_per_px)
        # `blue` / `yellow` 来自场地视图，取样要减回 offset。
        xx, yy = round(float(x - off)), round(float(y - off))
        x0, x1 = max(0, xx-radius), min(blue.shape[1], xx+radius+1)
        y0, y1 = max(0, yy-radius), min(blue.shape[0], yy+radius+1)
        around = np.ones((y1-y0, x1-x0), dtype=np.uint8)
        cv2.fillPoly(around, [np.int32(contour - [x0 + off, y0 + off])], 0)
        b = np.count_nonzero(blue[y0:y1, x0:x1] & around.astype(bool))
        g = np.count_nonzero(yellow[y0:y1, x0:x1] & around.astype(bool))
        if home_side is None:
            color = (0, 0, 255)
        else:
            own = direction * (b - g) > 0
            scene["blocks"].append((direction * ((x-off)*metres-.6), direction * (seam - (y-off))*metres,
                                    max(.005, dx), max(.005, dy), own))
            color = (0, 235, 0) if own else (0, 180, 255)
        cv2.polylines(marked, [np.int32(contour)], True, color, 2)
    scene.update(field_visible=True, red_count=len(unique))
    scene["tag_ids"] = [marker.tag_id for marker in markers]
    for marker in markers:
        draw_tag_heading(marked, marker.corners, f"ID {marker.tag_id}")
    if detect_obstacles:
        outline, outline_pad, own_region = None, 0, None
        if pose is not None:
            outline = project_robot_outline(ROBOT_OUTLINE, pose, calib.mm_per_px, offset=off)
            pixels_per_mm = pose.side_mm / (tag_mm * calib.mm_per_px)
            outline_pad = math.ceil(OBSTACLE_OUTLINE_PAD_MM * pixels_per_mm)
            own_region = (tuple(map(round, np.asarray(pose.center_px) + off)),
                          math.ceil(OBSTACLE_OWN_RADIUS_MM * pixels_per_mm))
        # `hsv` 是画布像素，而 `centred` 吃的是场地像素，所以要先从画布换回场地。
        # 此前这里直接传「原图 -> 米」，障碍坐标会整体偏移，靠边的车和墙外结构
        # 尤其明显。
        canvas_to_field = calib.homography() @ np.linalg.inv(calib.canvas_homography())
        canvas_homography = centred @ canvas_to_field
        shapes = []
        positions, extents = _obstacles(hsv, canvas_homography, np.rint(border + off), bias, robot,
                                        robot_outline_px=outline,
                                        robot_outline_pad_px=outline_pad,
                                        floor_seam_px=seam + off,
                                        own_evidence_region=own_region,
                                        block_contours=(block.contour for block in unique),
                                        shapes=shapes)
        scene["obstacles"] = [(direction * x, direction * y, *extent)
                              for (x, y), extent in zip(positions, extents)]
        # 每个障碍的轮廓朝向与贴合半宽高，仅供绘制。坐标与 `obstacles` 采用同一
        # 约定（同样乘 direction），绘制端使用同一个换算公式。车体斜着停时用
        # 轴对齐框会明显偏离实际轮廓，绘制端改用这个旋转矩形。
        scene["obstacle_shapes"] = [
            (direction * x, direction * y, long_half, short_half, angle)
            for (x, y), (angle, long_half, short_half) in zip(positions, shapes)]
        if pose is None or outside:
            scene["obstacle_count"] = len(positions)
            for (x, y), (angle, half_long, half_short) in zip(positions, shapes):
                center = (off + (.6 + x) / metres, off + (.6 - y - bias) / metres)
                box = cv2.boxPoints((center, (2 * half_long / metres, 2 * half_short / metres),
                                     -math.degrees(angle)))
                cv2.polylines(marked, [np.rint(box).astype(np.int32)], True, (255, 100, 0), 2)
    if pose is None:
        if tag_error:
            reason = "tag detector unavailable"
        return fail(f"ID {tag_id}: {reason}", marked)
    if outside:
        return fail("tag outside field", marked)
    scene["tag_pose_mm"] = (pose.x_mm, pose.y_mm, pose.heading_deg)
    # The planner's negative-y half is always home. A half-turn preserves the
    # robot's local velocity axes for a yellow-side start.
    if direction == -1:
        robot = (-robot[0], -robot[1], wrap(robot[2] + math.pi))
    scene.update(valid=True, robot=robot, home_side=home_side,
                 seam_bias=direction * bias, tag_side_mm=pose.side_mm)
    return scene, marked, "vision ready"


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
                 keep_source=False, detect_obstacles=True, clock=time.monotonic):
        self.camera, self.calib, self.rotation = camera, calib, rotation
        self.stabilizer = stabilizer
        self.detector = detector
        self.keep_source = keep_source
        self.detect_obstacles = detect_obstacles
        self.clock = clock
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
                                               detect_obstacles=self.detect_obstacles)
                if waiting_rotation:
                    label = "waiting for field orientation"
                scene["vision_timing_ms"] = (round(1000 * (began - stamp)),
                                             round(1000 * (self.clock() - began)))
                self.rejected_label = None if scene["valid"] else label
                # Merge over-split halves, drop one-frame ghosts and smooth the
                # centres. Invalid frames do not advance the tracker, so a short
                # vision gap does not erase blocks that are still there.
                if self.stabilizer is not None and scene["valid"]:
                    if tracked_side != scene["home_side"]:
                        self.stabilizer.reset()
                        tracked_side = scene["home_side"]
                    scene["blocks"] = self.stabilizer.update(scene["blocks"], stamp)
                if self.keep_source:
                    scene["source_image"] = image
                self.display_latest = (scene, marked, label)
                selected, self.held = latest_scene(scene, self.held)
                # Hold the previous display together with its scene through a short vision gap.
                if selected is scene:
                    self.latest = self.display_latest
                self.stop.wait(max(0., .10 - (self.clock() - began)))
        except Exception as error:
            self.error = error


def fresh(scene, now):
    """画面是否足够新，可用于本轮的决策与续期。

    只设上限（不超过 MAX_AGE）。下界不能要求 `now - stamp >= 0`：主循环先取
    `now` 再读 `vision.latest`，视觉线程可能正好在这两步之间发布新帧，此时
    `scene["stamp"] > now` 是正常竞态，不是故障。旧代码把这种「刚生成的帧」
    判为失效，会打出 frame_age_ms=-203 这种负值并让任务以 vision stale 退出。
    """
    return scene is not None and scene["valid"] and now - scene["stamp"] <= MAX_AGE


def can_start(scene):
    # 与 observe 的离场判定保持同一容差：车停在围栏边时，车顶 tag 因视差会被
    # 投影到标定四边形外一点。observe 判定有效却在这里被判「不在场内」，会让
    # 窗口一直停在 place robot inside the surveyed field，按空格也发不了车。
    # 容差只放宽到 tag 视差量（60 mm），不足以让真正在场外的车通过。
    limit = .6 + TAG_EDGE_TOLERANCE_MM / 1000
    x, y, yaw = scene["robot"]
    return (math.isfinite(yaw) and abs(x) < limit
            and abs(y + scene.get("seam_bias", 0.)) < limit)


def pose_changed_too_fast(scene, previous):
    dt = scene["stamp"] - previous["stamp"]
    if not 0 < dt <= MAX_AGE:
        return True
    yaw = scene["robot"][2] - previous["robot"][2]
    return (math.dist(scene["robot"][:2], previous["robot"][:2]) > .025 + .5 * dt
            or abs(math.atan2(math.sin(yaw), math.cos(yaw))) > .18 + 1.5 * dt)


def motion_safe(policy, scene, velocity, now, *, horizon=MOTION_HORIZON_S):
    # The policy centres y on the seam. Keep its north/south limits relative
    # to the surveyed walls as well when that seam is off centre.
    y = scene["robot"][1] + scene["seam_bias"]
    yaw = scene["robot"][2]
    vx, vy, _ = velocity
    next_y = y + (math.sin(yaw) * vx + math.cos(yaw) * vy) * min(.20, horizon)
    violation = max(0., -.548-y, y-.505)
    return max(0., -.548-next_y, next_y-.505) <= violation and policy.safe(velocity, now, horizon=horizon)


def task_vision(args, calib, *, keep_source=False, detect_obstacles=True, clock=time.monotonic):
    camera = RetryingCamera(lambda _: UsbCamera(args.scrcpy_dir, max_size=args.max_size, frame_clock=clock),
                            clock=clock)
    from onnx_blocks import build_live_detector
    detector, _label = build_live_detector(args.detector, args.onnx_model, args.onnx_device)
    return VisionWorker(camera, calib, args.rotate,
                        None if args.no_track else BlockStabilizer(), detector,
                        keep_source=keep_source, detect_obstacles=detect_obstacles, clock=clock)


class TaskDiagnostics:
    """Keep control-loop diagnostics in memory and write them after stopping."""

    def __init__(self, began):
        self.began = began
        self.last_status = None
        self.last_sample = began
        self.lines = deque(maxlen=4096)

    def add(self, now, status, scene=None, *, command=None, rejected=None, detail=None):
        key = (status, rejected, detail)
        if key == self.last_status and now - self.last_sample < 1.:
            return
        self.last_status, self.last_sample = key, now
        fields = [f"{now - self.began:7.2f}s", status]
        if scene is not None:
            fields.append(f"frame_age_ms={round(1000 * (now - scene['stamp']))}")
            queue_ms, vision_ms = scene.get("vision_timing_ms", (None, None))
            if queue_ms is not None:
                fields.extend((f"frame_wait_ms={queue_ms}", f"vision_ms={vision_ms}"))
            if scene["valid"]:
                fields.extend((f"home_blocks={sum(b[4] for b in scene['blocks'])}",
                               f"obstacles={len(scene['obstacles'])}"))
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
            print(f"任务诊断日志已保存到 {log.name}", flush=True)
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


def run(args, calib, drive):
    # Python 3.12 on this Windows host measures monotonic() in 15.6 ms ticks.
    # Share the finer clock across frame stamps, planning and serial deadlines.
    clock = time.perf_counter
    policy = SweepPolicy(duration=DURATION)
    vision = task_vision(args, calib, detect_obstacles=args.obstacles, clock=clock)
    camera = vision.camera
    def make_link():
        return ChassisLink(drive.port, layout=f"{drive.layout} 1 1 1 1", strict=True,
                           require_full_pwm=True, stream_pipeline=True, renew_stream=True, clock=clock)

    link = make_link() if drive else None
    link_connect_deadline = None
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
    state = TaskState.WAITING
    state_note = "等待画面与底盘"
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
    stable = 0
    last_notice = None
    queued_output = None
    queued_short = False
    last_short_frame = None
    diagnostics = TaskDiagnostics(clock())
    mode = f"task {drive.port}/{drive.layout}" if link else "preview"
    backend = vision.detector.provider if vision.detector is not None else "HSV"
    diagnostics.add(diagnostics.began, f"{mode} | detector={backend} | obstacles={args.obstacles}")
    try:
        if not args.obstacles:
            print("障碍检测开关关闭：不识别、也不避让对方车体（菜单 14 可打开）。", flush=True)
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
            if (link and not link.ready and not link_problem
                    and link_connect_deadline is not None and now >= link_connect_deadline):
                link_problem = str(link.connection_timeout(link.connect_timeout_s))
            if link and link.ready:
                link_connect_deadline = None
                retry_at, retries = None, 0
            snapshot = vision.display_latest
            scene, frame, label = snapshot if snapshot is not None else (None, waiting, "waiting for camera")
            snapshot_scene[0] = scene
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
            if running and valid and scene is not last_scene and pose_changed_too_fast(scene, last_scene):
                valid = False
                label = "pose jump or gap"
            if valid and scene is not last_scene:
                side = scene["home_side"]
                if not running and policy_side != side:
                    policy = SweepPolicy(duration=DURATION)
                    policy_side = side
                if not running and can_start(scene):
                    contiguous = fresh(last_scene, now)
                    steady = (contiguous
                              and scene["home_side"] == last_scene["home_side"]
                              and math.dist(scene["robot"][:2], last_scene["robot"][:2]) < .01
                              and abs(wrap(scene["robot"][2] - last_scene["robot"][2])) < .10)
                    stable = stable + 1 if steady else 1
                elif not running:
                    stable = 0
                last_scene = scene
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
            link_detail = (f"底盘 {link.port} 连接异常 · {link_problem.rstrip('。 ')}。" if link_problem
                           else "等待底盘蓝牙握手。" if link and not link.ready else "")
            if running and (not valid or (link and (link_problem or not link.ready))):
                if link:
                    link.stop()
                paused = True
                running = False
                stable = 0
                queued_output, queued_short, last_short_frame = None, False, None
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
                last_scene = scene
                resume_at = None
                set_state(TaskState.PAUSED, pause_reason, scene)
            # 比赛期间无人干预：只要链路异常就安排自动重连，不限于「刚暂停」那一帧
            # ——暂停后蓝牙才掉线、或握手还没完成就超时，同样要自己重连。
            if (link and link_problem is not None and retry_at is None
                    and retries < AUTO_RETRIES):
                retry_at = now + AUTO_RETRY_S
            if (link_problem and link and retry_at is not None and now >= retry_at
                    and retries < AUTO_RETRIES):
                retry_at = None
                retries += 1
                print(f"自动重连底盘 {link.port}（第 {retries}/{AUTO_RETRIES} 次）…", flush=True)
                diagnostics.add(now, f"自动重连底盘（第 {retries}/{AUTO_RETRIES} 次）",
                                scene, detail=link_problem)
                link.close()
                link = make_link()
                link.start()
                link_connect_deadline = clock() + link.connect_timeout_s
            if link_problem and link and retries >= AUTO_RETRIES:
                link_detail = f"{link_detail}自动重连已用尽，按 R 继续。"
            if not valid:
                stable = 0
            usable = valid and now - scene["stamp"] < MAX_AGE - STREAM_RESERVE
            ready = usable and stable >= STABLE_FRAMES and (link is None or not link_problem and link.ready and not link.busy)
            # 比赛期间无人干预：暂停后条件自行恢复就自己继续，不再等人工按空格。
            # auto_resumes 防止「恢复→再掉→再恢复」无限抖动；连跑满 3 秒才清零。
            if running and started is not None and now - resumed_at > 3.:
                auto_resumes = 0
            exhausted = auto_resumes >= AUTO_RETRIES
            # 沉降计时从「刚暂停」开始算，而不是等底盘就绪后才开始：
            # 停车后的冷却（1.05 s）本来就保证车已停稳，两者可以重叠，
            # 否则每次恢复都要多等 0.5 s，一局抖动几次就吃掉几秒。
            if paused and not exhausted:
                if resume_at is None:
                    resume_at = now + AUTO_RESUME_DELAY_S
                if ready and now >= resume_at and started + DURATION > now:
                    resume_at = None
                    paused = False
                    auto_resumes += 1
                    resumed_at = now
                    exhausted_notice = False
                    policy.start_time = started      # 原 90 秒计时继续，不重置
                    lost = now - paused_at
                    paused_total += lost
                    message = (f"自动恢复（第 {auto_resumes}/{AUTO_RETRIES} 次）· 沿用 "
                               f"{policy.stage} 阶段，按当前位姿重新选路，继续原 90 秒计时")
                    print(f"{message}。本次暂停 {lost:.2f} s"
                          f"（估算下限 {PAUSE_COST_S:.2f} s），累计暂停 {paused_total:.1f} s", flush=True)
                    diagnostics.add(now, message, scene, rejected=vision.rejected_label,
                                    detail=f"本次暂停 {lost:.2f}s，累计 {paused_total:.1f}s，"
                                           f"共 {pause_count} 次")
                    running = True
                    set_state(TaskState.STARTING, "自动恢复，等新帧递出指令", scene)
            elif not paused:
                resume_at = None
            elif exhausted and paused and not exhausted_notice:
                # 每个「用尽」周期只提示一次，避免每帧重复刷屏。
                exhausted_notice = True
                message = f"自动恢复已用尽（{AUTO_RETRIES} 次）：按空格手动恢复，原计时继续。"
                print(message, flush=True)
                diagnostics.add(now, message, scene, rejected=vision.rejected_label)
            command = None
            motion_label = ""
            if started is not None and now >= started + DURATION:
                # 90 秒到点：显式进入 FINISHED，主动停车并有界等待回执，
                # 不能只靠 finally 里 close() 写一句 STOP（链路已断时看不出是谁停的）。
                set_state(TaskState.FINISHED, "90 秒到时", scene)
                message = (f"90 秒到时，停车 · 暂停 {pause_count} 次、累计停驶 {paused_total:.1f} s"
                           f"（占 {100 * paused_total / DURATION:.0f}%），"
                           f"每次估算下限 {PAUSE_COST_S:.2f} s")
                print(message, flush=True)
                diagnostics.add(now, message, scene,
                                detail=f"pause_count={pause_count} paused_total_s={paused_total:.2f}")
                if link:
                    verdict = stop_link(link, clock,
                                        timeout_s=min(FINISH_STOP_TIMEOUT_S,
                                                      max(0.2, DURATION)))
                    diagnostics.add(clock(), f"90 秒收尾 · {verdict}", scene)
                    print(f"90 秒收尾 · {verdict}", flush=True)
                return 0
            if not running:
                if ready:
                    side = scene["home_side"].upper()
                    action = "SPACE resume" if paused else "SPACE start | B/Y change home"
                    label = f"{'READY' if link else 'PREVIEW'} | {side} home | {action}"
                    set_state(TaskState.READY, "条件齐备，等空格", scene)
                elif link_problem:
                    label = ("Bluetooth unavailable | auto retry" if retries < AUTO_RETRIES
                             and retry_at is not None else "Bluetooth unavailable | R reconnect")
                    set_state(TaskState.WAITING, f"底盘异常：{link_problem}", scene)
                elif valid:
                    if not usable:
                        label = "waiting for newer frames"
                    elif not can_start(scene):
                        label = "place robot inside the surveyed field"
                    elif stable < STABLE_FRAMES:
                        label = f"waiting for stable ID {TAG_ID}"
                    else:
                        label = "waiting for Bluetooth"
                    set_state(TaskState.WAITING, label, scene)
                else:
                    set_state(TaskState.WAITING, label or "等待画面", scene)
            else:
                duty = policy.step(now)
                if link:
                    command = duty
                    short = policy.short_motion
                    horizon = SHORT_HORIZON_S if short else MOTION_HORIZON_S
                    latest = vision.display_latest[0]
                    after_plan = clock()
                    end = min(scene["stamp"] + MAX_AGE, started + DURATION)
                    if short:
                        end = min(end, after_plan + SHORT_LEASE_S + STREAM_SEND_MARGIN_S)
                    active_outputs = set(link.stream_outputs)
                    if queued_output is not None:
                        active_outputs.add(queued_output)
                    active_horizon = SHORT_HORIZON_S if queued_short else MOTION_HORIZON_S
                    changing_to_short = short and bool(active_outputs) and not queued_short
                    frame_ready = (not camera.error and not vision.error
                                   and after_plan + STREAM_RESERVE < end and fresh(latest, after_plan)
                                   and latest["home_side"] == vision.home_side)
                    allowed = (frame_ready and any(command) and not changing_to_short
                               and motion_safe(policy, scene, estimate_motion(command), after_plan,
                                               horizon=horizon)
                               and all(motion_safe(policy, scene, estimate_motion(output), after_plan,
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
                            link.stop()
                            queued_output = None
                            queued_short = False
                    elif vision.display_latest[0] is not scene:
                        motion_label = " | WAIT: new scene"
                    elif short and scene["stamp"] == last_short_frame:
                        # A short drive can only continue when a new frame confirms clearance.
                        motion_label = " | WAIT: short drive needs new frame"
                    else:
                        try:
                            accepted = link.stream(*command, valid_until=end)
                        except ValueError as error:
                            # 策略给出越界目标（非整数、超限、轮占空比不足）属于
                            # 本帧指令问题，降级为 HOLD 等下一帧重新规划；不能让它
                            # 冒到顶层异常把整局结束。诊断日志保留原始指令和原因。
                            accepted = False
                            motion_label = " | HOLD: invalid target"
                            diagnostics.add(after_plan, f"指令被拒绝 | {command} | {error}", scene)
                            print(f"指令被拒绝，本帧按住不发 | {command} | {error}", flush=True)
                        if accepted:
                            queued_output = command
                            queued_short = short
                            if short:
                                last_short_frame = scene["stamp"]
                        elif not motion_label:
                            motion_label = " | WAIT: PWM stream"
                # STARTING 表示已获准出发但还没递出自己的指令；一旦真的下发就算运行。
                if queued_output is not None:
                    set_state(TaskState.RUNNING, f"{policy.stage}/{policy.phase}", scene)
                elif state is TaskState.STARTING:
                    state_note = motion_label.strip(" |") or "等新帧递出指令"
                label = f"{'RUN' if link else 'PREVIEW'} | {policy.phase} | {now-started:.1f}s{motion_label}"
            status = f"{policy.phase} | {policy.reason}{motion_label}" if running else label
            if running:
                notice = f"{'自主任务' if link else '策略预览'}运行中 · {policy.reason or policy.phase}"
                if policy.complete:
                    notice = (f"{'自主任务' if link else '策略预览'}· 己方红块已清完，"
                              f"停止清扫，等待 90 秒计时结束（Q / Esc 可提前结束）")
                elif motion_label == " | HOLD: motion safety":
                    notice += " · 净空检查拦截了运动指令。"
                elif motion_label == " | HOLD: invalid target":
                    notice += " · 策略指令越界，本帧按住不发，下一帧重新规划。"
            elif ready:
                if paused:
                    readiness = "画面和底盘已就绪" if link else "画面已就绪"
                    notice = (f"{readiness}。条件恢复后自动继续（也可按空格立即恢复），"
                              f"原计时继续。" if auto_resumes < AUTO_RETRIES else
                              f"{readiness}。自动恢复已用尽，按空格恢复，原计时继续。")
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
                            detail=" ".join(part for part in (visual_detail, link_detail) if part))
            if notice != last_notice:
                print(notice, flush=True)
                show_status_title(WINDOW, f"清扫机器人 | {notice}")
                last_notice = notice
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
                        x, y = point
                        return (round(origin + direction * (x + .6) * scale),
                                round(origin + (.6 - direction * (y + scene["seam_bias"])) * scale))

                    previous = route_pixel(scene["robot"][:2])
                    for leg in policy.route.legs[policy.leg_index:]:
                        goal = route_pixel(leg.point)
                        color = (40, 190, 255) if leg.mode == 'push' else (230, 220, 30)
                        cv2.line(display, previous, goal, color, 2)
                        previous = goal
                # 车体通常斜着停，轴对齐框会明显偏离轮廓。只画贴合轮廓的旋转矩形，
                # 不要叠加轴对齐框——两者同色同时画会看成「框还是正的」。
                # x/y 在 observe 里都乘过 direction，因此两个方向都要乘回 direction，
                # 与上面 policy.obstacles 的轴对齐框用同一个换算公式。
                for ox, oy, half_long, half_short, angle in scene.get("obstacle_shapes", ()):
                    cx = origin + (.6 + direction * ox) * scale
                    cy = origin + (.6 - direction * oy - scene["seam_bias"]) * scale
                    # 画布 x 随 direction 翻转，角度要在同一坐标系里镜像。
                    deg = -math.degrees(angle if direction > 0 else math.pi - angle)
                    # `cv2.boxPoints` 的第一个尺寸沿 angle 方向，`angle` 是长边方向，
                    # 所以长边放第一分量。放反会让宽高互换，框缩成一半且方向偏 90°。
                    box = cv2.boxPoints(((cx, cy),
                                         (2 * half_long * scale, 2 * half_short * scale), deg))
                    cv2.polylines(display, [np.int32(box)], True, (255, 100, 0), 2)
            cv2.rectangle(display, (0, 0), (720, 34), (20, 20, 20), -1)
            header = "WAIT: camera/vision issue (see title)" if vision_problem and not link_problem else label
            cv2.putText(display, header, (8, 23), cv2.FONT_HERSHEY_SIMPLEX, .56, (240, 240, 240), 1)
            # Keep the detected objects visible while the action waits for its prerequisites.
            if not valid or link_problem:
                cv2.rectangle(display, (0, 34), (720, 74), (0, 0, 140), -1)
                note = ("WAIT: phone/camera" if vision_problem else vision.rejected_label or label)
                visible = scene or {}
                tags = ",".join(map(str, visible.get("tag_ids", ()))) or "-"
                message = (f"{note[:42]} | field {'yes' if visible.get('field_visible') else '-'}"
                           f" | red {visible.get('red_count', 0)} | tag {tags}")
                cv2.putText(display, message, (8, 60), cv2.FONT_HERSHEY_SIMPLEX,
                            .52, (255, 255, 255), 1)
            cv2.imshow(WINDOW, display)
            key = cv2.waitKey(1) & 0xff
            if key in (27, ord("q"), ord("Q")) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                diagnostics.add(clock(), "用户退出", scene)
                return 0
            if link_problem and key in (ord("r"), ord("R")):
                print(f"正在重新连接底盘 {link.port}。握手成功后仍需等待稳定画面。", flush=True)
                link.close()
                link = make_link()
                link.start()
                link_connect_deadline = clock() + link.connect_timeout_s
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
                                   f"继续原 90 秒计时。本次暂停 {lost:.2f} s，"
                                   f"累计暂停 {paused_total:.1f} s（共 {pause_count} 次）")
                    else:
                        message = f"{mode}开始，己方为{color}，90 秒计时"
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
        diagnostics.save(link.stream_trace if link else ())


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
    parser.add_argument("--detector", choices=("auto", "hsv", "onnx"), default="auto",
                        help="红块来源：auto=有模型就用 onnx，否则 hsv")
    parser.add_argument("--obstacles", dest="obstacles", action="store_true", default=None,
                        help="打开对方车体障碍检测（默认按 windows/detection_flags.json）")
    parser.add_argument("--no-obstacles", dest="obstacles", action="store_false",
                        help="关闭障碍检测")
    parser.add_argument("--onnx-model", type=Path,
                        default=HERE / "models" / "red_block.onnx")
    parser.add_argument("--onnx-device", choices=("auto", "gpu", "cpu"), default="auto",
                        help="ONNX 推理后端；auto 有 CUDA 就用 GPU")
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
