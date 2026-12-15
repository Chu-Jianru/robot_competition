"""Windows 场地几何、障碍和车体色标；红块像素检测在 red_blocks.py。

不假设画面是正方形，也不假设场地铺满画面、边和图像轴对齐。
先用蓝/黄找到场地四角，再变到场地坐标（中心为原点，黄区为 +y）。
"""

from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

FIELD_HALF = 0.6
Point = Tuple[float, float]

# OpenCV 的 H 是 0–180。范围按 Gazebo 材质留了余量，现场灯光不对时再收紧。
HSV = {
    "blue": ((100, 80, 40), (130, 255, 255)),
    "yellow": ((15, 80, 40), (40, 255, 255)),
    "red_lo": ((0, 70, 40), (10, 255, 255)),
    "red_hi": ((170, 70, 40), (180, 255, 255)),
    "magenta": ((135, 80, 40), (170, 255, 255)),
    "cyan": ((80, 80, 40), (100, 255, 255)),
}


def find_seam(blue, yellow):
    """Require an observed, approximately horizontal blue/yellow transition.

    采样区避开画面最上方 1/6：车、工具和杂物通常停在那里，会把黄色地面盖住。
    原来在 `height//12 ~ height//4` 取样，几台车正好压住这段，逐列检查时
    这些列全部判失败，整张图就报「无法确认蓝黄分界线」——即使分界线本身
    清晰可见。实测该区黄占比只有 0.64，下移到 `height//4 ~ height//2` 后是 0.97。
    """
    height, width = blue.shape
    # 上方取样带去车辆遮挡；下方取蓝区中段，那里极少有东西。
    north_band = slice(height // 4, height // 2)
    south_band = slice(3 * height // 5, 4 * height // 5)
    seams = []
    sustained_seams = []
    run = max(3, round(height * .008)) | 1
    kernel = np.ones(run, dtype=np.int16)
    for x in np.linspace(.08, .92, 9) * width:
        half = max(1, width // 30)
        band = slice(int(x) - half, int(x) + half)
        b = (blue[:, band] > 0).mean(axis=1)
        y = (yellow[:, band] > 0).mean(axis=1)
        if y[north_band].mean() < .6 or b[south_band].mean() < .6:
            continue
        lo, hi = height * 2 // 5, height * 3 // 5
        south = np.flatnonzero(b[lo:hi] > .65)
        north = np.flatnonzero(y[lo:hi] > .65)
        if south.size and north.size and 0 < south[0] - north[-1] <= height * .03:
            measured = lo + (south[0] + north[-1]) / 2
            seams.append(measured)
            sustained_seams.append(measured)
            continue
        # The tape, a shadow or a few isolated pixels can interrupt the strict edge.
        # Use two sustained colour runs from this frame, still requiring the same ordering.
        south = np.flatnonzero(np.convolve(b[lo:hi] > .55, kernel, 'same') >= run)
        north = np.flatnonzero(np.convolve(y[lo:hi] > .55, kernel, 'same') >= run)
        if south.size and north.size and 0 < south[0] - north[-1] <= height * .060:
            sustained_seams.append(lo + (south[0] + north[-1]) / 2)
    if len(seams) < 5 or np.ptp(seams) > height * .025:
        seams = sustained_seams
    if len(seams) < 5 or np.ptp(seams) > height * .025:
        return None
    seam = float(np.median(seams))
    return seam if abs(seam - height / 2) <= height * .025 else None


def supports_seam(blue, yellow, seam, *, outer_fraction=.12):
    """Check current floor colours on both sides of a known seam."""
    height, width = blue.shape
    row = round(seam)
    inner, outer = round(height * .035), round(height * outer_fraction)
    if not outer <= row < height - outer:
        return False
    north, south = slice(row - outer, row - inner), slice(row + inner, row + outer)
    votes = 0
    half = max(1, width // 30)
    for x in np.linspace(.08, .92, 9) * width:
        band = slice(int(x) - half, int(x) + half)
        if ((yellow[north, band] != 0).mean() >= .55 and (blue[north, band] != 0).mean() <= .20
                and (blue[south, band] != 0).mean() >= .55 and (yellow[south, band] != 0).mean() <= .20):
            votes += 1
    return votes >= 5


def rectified_floor_border(hsv, blue, yellow):
    """Find supported inner wall edges near the calibrated square."""
    floor = cv2.bitwise_or(blue, yellow)
    size = floor.shape[0]
    samples = np.rint(np.linspace(.10, .90, 40) * (size - 1)).astype(int)
    depth = round(size / 12)  # Look within 100 mm of each calibrated edge.
    kernel = np.ones((1, 7), np.uint8)

    def edge(strips, colours):
        # Use the first sustained run of floor colour. Cars, blocks and glare
        # may hide the edge on individual scan lines. A wall may have the
        # right hue too, but usually has less chroma than the adjacent floor.
        chroma = colours[:, :, 1].astype(np.uint16) * colours[:, :, 2]
        floor_chroma = np.median(np.where(strips[:, depth:] != 0, chroma[:, depth:], 0), axis=1)
        coloured_floor = (strips[:, :depth] != 0) & (chroma[:, :depth] >= .62 * floor_chroma[:, None])
        runs = cv2.erode(coloured_floor.astype(np.uint8), kernel, anchor=(0, 0),
                         borderType=cv2.BORDER_CONSTANT, borderValue=0)
        seen = (floor_chroma > 0) & runs.any(axis=1)
        if np.count_nonzero(seen) < 24:
            return 0., 0.
        along = samples[seen]
        inside = runs[seen].argmax(axis=1)
        dx, dy, x, y = cv2.fitLine(np.float32(np.column_stack((along, inside))),
                                  cv2.DIST_WELSCH, 0, .01, .01).ravel()
        if abs(dy) > .12 * abs(dx):
            return 0., 0.
        slope = float(dy / dx)
        offset = float(y - slope * x)
        supporting = along[np.abs(inside - (slope * along + offset)) <= 5]
        if len(supporting) < 24 or np.ptp(supporting) < .60 * size:
            return 0., 0.
        return slope, offset

    width = 2 * depth
    left = edge(floor[samples, :width], hsv[samples, :width])
    top = edge(floor[:width, samples].T, hsv[:width, samples].transpose(1, 0, 2))
    slope, offset = edge(floor[samples, -width:][:, ::-1], hsv[samples, -width:][:, ::-1])
    right = (-slope, size - 1 - offset)
    slope, offset = edge(floor[-width:, samples][::-1, :].T,
                         hsv[-width:, samples][::-1, :].transpose(1, 0, 2))
    bottom = (-slope, size - 1 - offset)

    corners = []
    for (ax, bx), (ay, by) in ((left, top), (right, top), (right, bottom), (left, bottom)):
        y = (ay * bx + by) / (1 - ax * ay)
        corners.append((ax * y + bx, y))
    return np.float32(corners)


def _mask(hsv: np.ndarray, low: Sequence[int], high: Sequence[int]) -> np.ndarray:
    return cv2.inRange(hsv, np.array(low, np.uint8), np.array(high, np.uint8))


def _centroid(mask: np.ndarray) -> Optional[np.ndarray]:
    moments = cv2.moments(mask, binaryImage=True)
    if moments["m00"] < 1.0:
        return None
    return np.array(
        [moments["m10"] / moments["m00"], moments["m01"] / moments["m00"]],
        dtype=np.float32,
    )


def _field_quad(field_mask: np.ndarray) -> Optional[np.ndarray]:
    contours, _ = cv2.findContours(field_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not contours:
        return None
    contour = max(contours, key=cv2.contourArea)
    image_area = field_mask.shape[0] * field_mask.shape[1]
    if cv2.contourArea(contour) < 0.05 * image_area:
        return None
    hull = cv2.convexHull(contour)
    peri = cv2.arcLength(hull, True)
    for ratio in (0.01, 0.02, 0.035, 0.05, 0.08):
        approx = cv2.approxPolyDP(hull, ratio * peri, True)
        if len(approx) == 4:
            return _fit_field_edges(contour, approx.reshape(4, 2).astype(np.float32))
    rect = cv2.minAreaRect(hull)
    return cv2.boxPoints(rect).astype(np.float32)


def _fit_field_edges(contour: np.ndarray, quad: np.ndarray) -> np.ndarray:
    """由每条边中段的地面轮廓拟合直线，外推被车/块遮住的角。"""
    points = contour.reshape(-1, 2).astype(np.float32)
    lines = []
    for a, b in zip(quad, np.roll(quad, -1, axis=0)):
        edge = b - a
        length = float(np.linalg.norm(edge))
        if length < 20:
            return quad
        direction = edge / length
        rel = points - a
        along = rel @ direction
        distance = np.abs(rel[:, 0] * direction[1] - rel[:, 1] * direction[0])
        selected = points[(along > 0.15 * length) & (along < 0.85 * length) & (distance < max(5, 0.08 * length))]
        if len(selected) < 12:
            return quad
        vx, vy, x, y = cv2.fitLine(selected, cv2.DIST_WELSCH, 0, 0.01, 0.01).reshape(-1)
        lines.append((np.array([x, y]), np.array([vx, vy])))
    fitted = []
    for i in range(4):
        a, u = lines[i - 1]
        b, v = lines[i]
        matrix = np.column_stack((u, -v))
        if abs(float(np.linalg.det(matrix))) < 0.2:
            return quad
        fitted.append(a + np.linalg.solve(matrix, b - a)[0] * u)
    fitted = np.float32(fitted)
    if np.max(np.linalg.norm(fitted - quad, axis=1)) > 0.18 * np.sqrt(cv2.contourArea(quad)):
        return quad
    return fitted


def _axes_from_colors(blue_xy: np.ndarray, yellow_xy: np.ndarray) -> Optional[Tuple[np.ndarray, np.ndarray]]:
    y_axis = yellow_xy - blue_xy
    norm = float(np.linalg.norm(y_axis))
    if norm < 5.0:
        return None
    y_axis = y_axis / norm
    # 图像 y 向下。顺着黄区方向看，右侧才是场地 +x。
    x_axis = np.array([-y_axis[1], y_axis[0]], dtype=np.float32)
    return x_axis, y_axis


def _pair_corners(
    corners: np.ndarray,
    x_axis: np.ndarray,
    y_axis: np.ndarray,
    half: float = FIELD_HALF,
) -> Optional[Tuple[np.ndarray, np.ndarray]]:
    center = corners.mean(axis=0)
    rel = corners - center
    proj_x = rel @ x_axis
    proj_y = rel @ y_axis
    src = []
    dst = []
    used = set()
    # 按顺时针绕场地一周输出四角，避免自交领结序导致 fillConvexPoly/polylines 缺块。
    for sx, sy in ((1.0, 1.0), (1.0, -1.0), (-1.0, -1.0), (-1.0, 1.0)):
        score = sx * proj_x + sy * proj_y
        idx = int(np.argmax(score))
        if idx in used:
            return None
        used.add(idx)
        src.append(corners[idx])
        dst.append((sx * half, sy * half))
    return np.float32(src), np.float32(dst)


def image_to_world(homography: np.ndarray, points: Sequence[Sequence[float]]) -> np.ndarray:
    pts = np.asarray(points, dtype=np.float32).reshape(-1, 1, 2)
    return cv2.perspectiveTransform(pts, homography).reshape(-1, 2)


def _blobs(
    mask: np.ndarray,
    homography: np.ndarray,
    min_side: float,
    max_side: float,
    min_area_px: float = 4.0,
    long_only: bool = False,
    required_pixels: Optional[np.ndarray] = None,
) -> List[dict]:
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    found = []
    for contour in contours:
        if cv2.contourArea(contour) < min_area_px:
            continue
        moments = cv2.moments(contour)
        if moments["m00"] <= 0:
            continue
        px = moments["m10"] / moments["m00"]
        py = moments["m01"] / moments["m00"]
        box = cv2.boxPoints(cv2.minAreaRect(contour))
        world_box = image_to_world(homography, box)
        side_a = float(np.linalg.norm(world_box[0] - world_box[1]))
        side_b = float(np.linalg.norm(world_box[1] - world_box[2]))
        short, long = min(side_a, side_b), max(side_a, side_b)
        if long_only:
            if long < min_side or long > max_side:
                continue
        elif short < min_side or long > max_side:
            continue
        if required_pixels is not None:
            x, y, width, height = cv2.boundingRect(contour)
            core = required_pixels[y:y + height, x:x + width]
            if not core.any():
                continue
            region = np.zeros(core.shape, np.uint8)
            cv2.drawContours(region, [contour], 0, 255, cv2.FILLED, offset=(-x, -y))
            if not cv2.countNonZero(cv2.bitwise_and(region, core)):
                continue
        center = image_to_world(homography, [(px, py)])[0]
        if abs(float(center[0])) > FIELD_HALF + 0.02 or abs(float(center[1])) > FIELD_HALF + 0.05:
            continue
        # 轮廓在世界坐标里的真实朝向与真实半宽高。`box` 是源图里的最小外接
        # 旋转矩形，换到世界坐标后边长不变、但会被轴旋转。取较长边的方向作朝向，
        # 这样车体斜着停时画出来的框能贴合轮廓，而不是轴对齐的包围盒。
        edges = world_box[[1, 2], :] - world_box[[0, 1], :]
        lengths = np.linalg.norm(edges, axis=1)
        long_edge = edges[int(np.argmax(lengths))]
        angle = float(np.arctan2(long_edge[1], long_edge[0]))
        # 让 angle 落在 (-pi/2, pi/2]：矩形旋转 180° 等价。
        if angle > np.pi / 2:
            angle -= np.pi
        elif angle <= -np.pi / 2:
            angle += np.pi
        found.append(
            {
                "xy": (float(center[0]), float(center[1])),
                "px": (float(px), float(py)),
                "contour": contour,
                "side": long,
                "half": (
                    float(np.max(world_box[:, 0]) - np.min(world_box[:, 0])) / 2.0,
                    float(np.max(world_box[:, 1]) - np.min(world_box[:, 1])) / 2.0,
                ),
                # 沿轮廓自身两轴的半宽高，配合 `angle` 使用。`short` / `long` 是
                # world_box 的完整边长（不是半宽），这里才第一次取半值。
                "oriented_half": (float(short) / 2.0, float(long) / 2.0),
                "angle": angle,
            }
        )
    return found


def _boundary_y(blue: np.ndarray, yellow: np.ndarray, homography: np.ndarray) -> float:
    """蓝黄分界在当前单应性坐标里的 y。四边形几何中心不一定落在这条线上。"""
    # 直接采样实际相邻的蓝黄地面，避免整片地面的分位数随遮挡面积漂移。
    kernel = np.ones((5, 5), np.uint8)
    seam = cv2.bitwise_and(cv2.dilate(blue, kernel), cv2.dilate(yellow, kernel))
    yy, xx = np.where(seam > 0)
    if len(xx) >= 30:
        sample = np.column_stack((xx[::3], yy[::3])).astype(np.float32)
        return float(np.median(image_to_world(homography, sample)[:, 1]))
    step = 6
    blue_s = blue[::step, ::step] > 0
    yellow_s = yellow[::step, ::step] > 0
    ys, xs = np.where(blue_s | yellow_s)
    if len(xs) < 20:
        return 0.0
    pixels = np.stack((xs * step, ys * step), axis=1).astype(np.float32)
    world = image_to_world(homography, pixels)
    blue_y = world[blue_s[ys, xs], 1]
    yellow_y = world[yellow_s[ys, xs], 1]
    if blue_y.size < 10 or yellow_y.size < 10:
        return 0.0
    # 蓝区靠近分界的一侧，和黄区靠近分界的一侧。
    return float(np.percentile(blue_y, 92) + np.percentile(yellow_y, 8)) / 2.0


def _on_blue(blue: np.ndarray, yellow: np.ndarray, px: float, py: float) -> bool:
    """看红块周围的地面颜色。块本身盖住中心，外圈才是蓝或黄。"""
    x = int(round(px))
    y = int(round(py))
    radius = 16
    y0 = max(0, y - radius)
    y1 = min(blue.shape[0], y + radius + 1)
    x0 = max(0, x - radius)
    x1 = min(blue.shape[1], x + radius + 1)
    patch_b = blue[y0:y1, x0:x1]
    patch_y = yellow[y0:y1, x0:x1]
    if patch_b.size == 0:
        return False
    yy, xx = np.ogrid[y0:y1, x0:x1]
    ring = (xx - x) ** 2 + (yy - y) ** 2 >= 6 ** 2
    blue_count = int(patch_b[ring].sum() / 255) if ring.shape == patch_b.shape else int((patch_b > 0).sum())
    yellow_count = int(patch_y[ring].sum() / 255) if ring.shape == patch_y.shape else int((patch_y > 0).sum())
    return blue_count > yellow_count


class FieldLock:
    """跨帧稳住场地四角和蓝黄分界。

    俯视相机是固定的，四角不该跟着轮廓噪声跳。单应性一跳，车和红块的坐标就一起漂。
    同一把锁交给连续的 detect_field；单帧调用可以不传。
    """

    def __init__(self) -> None:
        self.corners: Optional[np.ndarray] = None
        self.corner_rejects = 0
        self.reference: Optional[np.ndarray] = None
        self.bias: Optional[float] = None
        self.bias_rejects = 0

    def corners_of(self, measured: np.ndarray) -> np.ndarray:
        measured = np.asarray(measured, dtype=np.float32).reshape(4, 2)
        if self.corners is None:
            self.corners = measured.copy()
            self.reference = measured.copy()
            return measured.copy()
        # 单角长期被遮挡不是相机搬动，不能过几帧就接受一个歪掉的场地。
        shifted = np.linalg.norm(measured - self.reference, axis=1) > 4.0
        if 0 < int(shifted.sum()) < 3:
            return self.corners.copy()
        jump = float(np.max(np.linalg.norm(measured - self.corners, axis=1)))
        if jump > 18.0:
            self.corner_rejects += 1
            if self.corner_rejects < 6:
                return self.corners.copy()
            self.corners = measured.copy()
            self.reference = measured.copy()
            self.corner_rejects = 0
            return measured.copy()
        self.corner_rejects = 0
        self.corners = 0.88 * self.corners + 0.12 * measured
        return self.corners.copy()

    def bias_of(self, measured: float) -> float:
        measured = float(measured)
        if self.bias is None:
            self.bias = measured
            return measured
        if abs(measured - self.bias) > 0.03:
            self.bias_rejects += 1
            if self.bias_rejects < 5:
                return self.bias
            self.bias = measured
            self.bias_rejects = 0
            return measured
        self.bias_rejects = 0
        self.bias = 0.85 * self.bias + 0.15 * measured
        return float(self.bias)


def floor_geometry(hsv, lock=None):
    """Find the visible two-colour floor independently of any marker or blocks."""
    blue = _mask(hsv, *HSV["blue"])
    yellow = _mask(hsv, *HSV["yellow"])
    field = cv2.bitwise_or(blue, yellow)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (21, 21))
    field = cv2.morphologyEx(field, cv2.MORPH_CLOSE, kernel)

    corners = _field_quad(field)
    blue_xy = _centroid(blue)
    yellow_xy = _centroid(yellow)
    if corners is None or blue_xy is None or yellow_xy is None:
        return None
    axes = _axes_from_colors(blue_xy, yellow_xy)
    if axes is None:
        return None
    paired = _pair_corners(corners, *axes)
    if paired is None:
        return None
    src, dst = paired
    if lock is not None:
        src = lock.corners_of(src)
    return src, cv2.getPerspectiveTransform(src, dst), blue, yellow


def detect_field(bgr: np.ndarray, lock: Optional[FieldLock] = None) -> Dict:
    """仅计算场地与车体；不检测红块，也不统计己方物块数量。"""
    empty = {
        "obstacles": [], "robot": None, "homography": None, "field_px": None,
        "robot_px": None, "obstacle_extents": [], "boundary_y": 0.0,
    }
    if bgr is None or bgr.size == 0:
        return empty
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    floor = floor_geometry(hsv, lock)
    if floor is None:
        return empty
    src, homography, blue, yellow = floor

    magenta = _mask(hsv, *HSV["magenta"])
    cyan = _mask(hsv, *HSV["cyan"])
    small = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    magenta = cv2.morphologyEx(magenta, cv2.MORPH_OPEN, small)

    markers = _blobs(magenta, homography, 0.012, 0.12)
    headings = _blobs(cyan, homography, 0.008, 0.12, min_area_px=4.0)
    bias = _boundary_y(blue, yellow, homography)
    if lock is not None:
        bias = lock.bias_of(bias)
    for marker in markers:
        x, y = marker["xy"]
        marker["xy"] = (x, y - bias)
    for heading in headings:
        x, y = heading["xy"]
        heading["xy"] = (x, y - bias)

    robot = None
    robot_px = None
    if markers and headings:
        front = _mean_point(markers, "xy")
        rear = _mean_point(headings, "xy")
        rx = (front[0] + rear[0]) / 2.0
        ry = (front[1] + rear[1]) / 2.0
        theta = float(np.arctan2(front[1] - rear[1], front[0] - rear[0]))
        robot = (rx, ry, theta)
        front_px = _mean_point(markers, "px")
        rear_px = _mean_point(headings, "px")
        robot_px = (
            ((front_px[0] + rear_px[0]) / 2.0, (front_px[1] + rear_px[1]) / 2.0),
            front_px,
        )

    obstacles, obstacle_extents = _obstacles(hsv, homography, src, bias, robot)
    return {
        "obstacles": obstacles,
        "obstacle_extents": obstacle_extents,
        "robot": robot,
        "homography": homography,
        "field_px": src,
        "robot_px": robot_px,
        "boundary_y": bias,
    }


def _component_slice(bounds, padding, shape):
    x, y, width, height = bounds[:4]
    return (slice(max(0, y - padding), min(shape[0], y + height + padding)),
            slice(max(0, x - padding), min(shape[1], x + width + padding)))


def _remove_floor_glare(hsv, unknown, seam_px, kernel, *, radius_px=None):
    """Remove floor-coloured halos while retaining solid, neutral regions."""
    highlight_mask = cv2.bitwise_and(unknown, _mask(hsv, (0, 0, 245), (180, 30, 255)))
    if not cv2.countNonZero(highlight_mask):
        return unknown
    highlight = highlight_mask != 0

    count, labels, stats, _ = cv2.connectedComponentsWithStats(unknown)
    area = stats[:, cv2.CC_STAT_AREA]
    highlight_pixels = np.bincount(labels[highlight], minlength=count)
    if radius_px is None:
        radius_px = 10 * min(hsv.shape[:2]) / 1200
    remaining = unknown
    for label in np.flatnonzero((highlight_pixels >= .04 * area) & (highlight_pixels >= 15)):
        roi = _component_slice(stats[label], kernel.shape[0] // 2, unknown.shape)
        patch = hsv[roi]
        region = labels[roi] == label
        rows = np.arange(roi[0].start, roi[0].stop)[:, None]
        blue = (_mask(patch, (95, 6, 150), (135, 79, 255)) != 0) & (rows >= seam_px - 5)
        yellow = (_mask(patch, (10, 6, 185), (42, 79, 255)) != 0) & (rows <= seam_px + 5)
        floor_tint = blue | yellow
        if np.count_nonzero(floor_tint & region) < .55 * area[label]:
            continue

        # Even a bent light streak can have a large bounding box. Only discard
        # very bright fragments with no interior 20 mm across. Solid objects stay.
        remnants = cv2.morphologyEx(np.uint8(region & ~floor_tint), cv2.MORPH_OPEN, kernel)
        size, fragments, fragment_stats, _ = cv2.connectedComponentsWithStats(remnants)
        thick = cv2.distanceTransform(remnants, cv2.DIST_L2, 5) >= radius_px
        bright = (_mask(patch, (0, 0, 200), (180, 40, 255)) != 0) & (remnants != 0)
        solid = np.bincount(fragments[thick], minlength=size) != 0
        bright_pixels = np.bincount(fragments[bright], minlength=size)
        thin_highlight = ~solid & (bright_pixels >= .90 * fragment_stats[:, cv2.CC_STAT_AREA])
        thin_highlight[0] = False
        remnants[thin_highlight[fragments]] = 0
        if remaining is unknown:
            remaining = unknown.copy()
        output_patch = remaining[roi]
        output_patch[region] = remnants[region] * 255
    return remaining


def _remove_specular_glare(hsv, unknown):
    """Suppress white highlights and washed-out patches of matching floor colour."""
    bright = _mask(hsv, (0, 0, 190), (180, 80, 255))
    bright_unknown = cv2.bitwise_and(bright, unknown)
    unknown_pixels = unknown != 0
    pale_blue = (_mask(hsv, (100, 12, 165), (130, 79, 255)) != 0) & unknown_pixels
    pale_yellow = (_mask(hsv, (15, 12, 185), (40, 79, 255)) != 0) & unknown_pixels
    if not (bright_unknown.any() or pale_blue.any() or pale_yellow.any()):
        return unknown
    blue_floor = _mask(hsv, (95, 40, 15), (135, 255, 255))
    yellow_floor = _mask(hsv, (10, 40, 15), (45, 255, 255))
    floor = cv2.bitwise_or(blue_floor, yellow_floor)
    ring_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (21, 21))
    count, labels, stats, _ = cv2.connectedComponentsWithStats(unknown)
    max_area = .0014 * unknown.shape[0] * unknown.shape[1]
    area = stats[:, cv2.CC_STAT_AREA]
    bright_pixels = np.bincount(labels[bright_unknown != 0], minlength=count)
    small_glare = (area <= max_area) & (bright_pixels >= .8 * area)
    saturation, value = hsv[:, :, 1], hsv[:, :, 2]
    clipped = (bright_unknown != 0) & (saturation <= 30) & (value >= 245)
    dark = unknown_pixels & (value < 145)
    clipped_pixels = np.bincount(labels[clipped], minlength=count)
    dark_pixels = np.bincount(labels[dark], minlength=count)
    no_dark_structure = dark_pixels <= .03 * area
    white_glare = (clipped_pixels >= .90 * area) & no_dark_structure
    # A reflected lamp may look pale blue or yellow without clipping to white.
    # Require a washed-out patch surrounded by the same floor hue.
    blue_glare = (np.bincount(labels[pale_blue], minlength=count) >= .90 * area) & no_dark_structure
    yellow_glare = (np.bincount(labels[pale_yellow], minlength=count) >= .90 * area) & no_dark_structure
    candidates = small_glare | white_glare | blue_glare | yellow_glare
    candidates[0] = False
    for label in np.flatnonzero(candidates):
        roi = _component_slice(stats[label], ring_kernel.shape[0] // 2, unknown.shape)
        component = labels[roi] == label
        # Look a little beyond the highlight: a lamp image sits inside a
        # larger bright streak, so the immediate border is not all floor.
        ring = cv2.dilate(component.astype(np.uint8), ring_kernel) > 0
        ring[component] = False
        ring_area = np.count_nonzero(ring)
        if small_glare[label] or white_glare[label]:
            surrounding_floor = floor
            floor_fraction = .45 if small_glare[label] else .70
        else:
            surrounding_floor = blue_floor if blue_glare[label] else yellow_floor
            floor_fraction = .85
        if ring_area == 0 or np.count_nonzero(surrounding_floor[roi] & ring) < floor_fraction * ring_area:
            continue
        output_patch = unknown[roi]
        output_patch[component] = 0
    return unknown


def _obstacles(hsv, homography, field_src, bias: float, robot_xy, *,
               robot_outline_px=None, robot_outline_pad_px=0,
               floor_seam_px=None, own_evidence_region=None,
               block_contours=(), shapes: Optional[List] = None,
               silhouettes: Optional[List] = None,
               precomputed_floor: Optional[np.ndarray] = None,
               precomputed_floor_offset: Tuple[int, int] = (0, 0),
               exclude_sim_markers: bool = True) -> Tuple[List[Point], List[Point]]:
    """场地里比物块大、又不是红块和己方色标的物体。车自己身上的绿色和灰铲不算。

    所有像素参数（`hsv`、`field_src`、`robot_outline_px`、`own_evidence_region`、
    `block_contours`、`floor_seam_px`）必须与 `homography` 属于同一像素坐标系，
    返回值始终是场地米坐标。

    传入 `shapes` 列表时会按同样顺序填入 `(angle, half_long, half_short)`——
    轮廓自身朝向与沿该朝向的半宽高，供可视化画贴合车体的旋转矩形使用。
    `silhouettes` 收集同一批已通过车体检查的原始轮廓，坐标仍为像素。
    """
    if shapes is not None:
        shapes.clear()
    if silhouettes is not None:
        silhouettes.clear()
    height, width = hsv.shape[:2]
    poly = np.asarray(field_src, np.int32)
    rx, ry, rw, rh = cv2.boundingRect(poly)
    rx0, ry0 = max(0, rx), max(0, ry)
    rx1, ry1 = min(width, rx + rw), min(height, ry + rh)
    if rx1 <= rx0 or ry1 <= ry0:
        return [], []
    roi_shift = np.array([rx0, ry0], np.int32)
    sub_hsv = hsv[ry0:ry1, rx0:rx1]
    sub_h, sub_w = sub_hsv.shape[:2]
    sub_homography = homography @ np.array([[1.0, 0.0, float(rx0)],
                                            [0.0, 1.0, float(ry0)],
                                            [0.0, 0.0, 1.0]], dtype=np.float64)
    inside = np.zeros((sub_h, sub_w), np.uint8)
    cv2.fillConvexPoly(inside, poly - roi_shift, 255)
    extra_colours = ("red_lo", "red_hi", "magenta", "cyan") if exclude_sim_markers else ("red_lo", "red_hi")
    ox, oy = precomputed_floor_offset
    if (precomputed_floor is not None
            and rx0 >= ox and ry0 >= oy
            and rx1 <= ox + precomputed_floor.shape[1]
            and ry1 <= oy + precomputed_floor.shape[0]):
        known = precomputed_floor[ry0 - oy:ry1 - oy, rx0 - ox:rx1 - ox].copy()
        for name in extra_colours:
            known = cv2.bitwise_or(known, _mask(sub_hsv, *HSV[name]))
    else:
        known = _mask(sub_hsv, *HSV["blue"])
        for name in ("yellow", *extra_colours):
            known = cv2.bitwise_or(known, _mask(sub_hsv, *HSV[name]))
    other = cv2.bitwise_and(inside, cv2.bitwise_not(known))
    for contour in block_contours:
        cv2.fillPoly(other, [np.rint(contour).astype(np.int32) - roi_shift], 0)
    if robot_outline_px is not None:
        outline = np.rint(robot_outline_px).astype(np.int32) - roi_shift
        cv2.fillPoly(other, [outline], 0)
        if robot_outline_pad_px:
            cv2.polylines(other, [outline], True, 0, 2 * robot_outline_pad_px)
    elif robot_xy is not None:
        # 仅擦掉自身投影，而不是把距车心16cm内的整个对手轮廓丢弃。
        rx_w, ry_w, yaw = robot_xy
        c, s = np.cos(yaw), np.sin(yaw)
        footprint = np.float32([(rx_w+c*fx-s*fy, ry_w+s*fx+c*fy+bias)
                                for fx, fy in [(-.065,-.090),(.100,-.090),(.100,.090),(-.065,.090)]])
        polygon = image_to_world(np.linalg.inv(sub_homography), footprint).astype(np.int32)
        cv2.fillConvexPoly(other, polygon, 0)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    other = cv2.morphologyEx(other, cv2.MORPH_OPEN, kernel)
    if not cv2.countNonZero(other):
        return [], []
    dark_core = None
    if floor_seam_px is not None:
        m_per_px = max(1e-9, float(np.hypot(sub_homography[0, 0], sub_homography[1, 0]))
                       / max(1e-9, abs(float(sub_homography[2, 2]))))
        other = _remove_floor_glare(sub_hsv, other, floor_seam_px - ry0, kernel, radius_px=.010 / m_per_px)
        if not cv2.countNonZero(other):
            return [], []
        # On the rectified field, a car has solid dark structure outside the
        # own-car mask. Glare, even where it crosses the seam or touches a
        # red block, rarely contains a dark patch 20 mm across.
        diameter = max(1, 2 * round(.010 / m_per_px) + 1)
        core_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (diameter, diameter))
        dark = cv2.bitwise_and(other, cv2.threshold(sub_hsv[:, :, 2], 144, 255, cv2.THRESH_BINARY_INV)[1])
        nz = cv2.findNonZero(dark)
        if nz is None:
            return [], []
        dark_core = np.zeros_like(dark)
        dx, dy, dw, dh = cv2.boundingRect(nz)
        pad = diameter // 2
        ex0, ey0 = max(0, dx - pad), max(0, dy - pad)
        ex1, ey1 = min(sub_w, dx + dw + pad), min(sub_h, dy + dh + pad)
        dark_core[ey0:ey1, ex0:ex1] = cv2.erode(
            dark[ey0:ey1, ex0:ex1], core_kernel, borderType=cv2.BORDER_CONSTANT, borderValue=0)
        if own_evidence_region is not None:
            # A residual wheel, chassis edge or its shadow can sit beyond the
            # oriented mask. Require independent evidence outside the tag's
            # reach before accepting a nearby candidate.
            center, radius = own_evidence_region
            cv2.circle(dark_core, (center[0] - rx0, center[1] - ry0), radius, 0, cv2.FILLED)
    else:
        other = _remove_specular_glare(sub_hsv, other)
    points = []
    extents = []
    angles = []
    contour_offset = np.array([[[rx0, ry0]]], dtype=np.int32)
    for blob in _blobs(other, sub_homography, 0.035, 0.40, min_area_px=45.0, required_pixels=dark_core):
        x, y = blob["xy"]
        y -= bias
        points.append((x, y))
        extents.append(blob["half"])
        # 轮廓自身朝向 & 沿该朝向的半宽高（短边, 长边），仅供可视化。
        short_half, long_half = blob["oriented_half"]
        angles.append((blob["angle"], long_half, short_half))
        # Narrow dark strips can be inner rails or shadows from the field edge.
        # Keep their obstacle status, but require a wider body before filtering red at its edge.
        if silhouettes is not None and short_half >= .0275:
            silhouettes.append(blob["contour"] + contour_offset if (rx0 or ry0) else blob["contour"])
    if shapes is not None:
        shapes.extend(angles)
    return points, extents


def _mean_point(blobs: Sequence[dict], key: str) -> Point:
    xs = [blob[key][0] for blob in blobs]
    ys = [blob[key][1] for blob in blobs]
    n = float(len(blobs))
    return sum(xs) / n, sum(ys) / n


def _dist(a: Point, b: Point) -> float:
    return float(np.hypot(a[0] - b[0], a[1] - b[1]))
