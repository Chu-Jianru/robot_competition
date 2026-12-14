"""Windows 实车的首轮沿墙清扫和红块集群清理。坐标以己方为 y < 0。"""

from copy import copy
from dataclasses import dataclass, replace
import math
import threading
import time

from sweep_robot.competition_policy import CompetitionPolicy, NORTH, Object, clamp, gap, plan_path, wrap
from chassis_link import MIN_WHEEL_PWM, wheel_pwm


# Fiducial-relative outline in (forward, left) metres, also used by vision.
OUTLINE = ((.058, -.053), (.058, .058), (-.012, .058), (-.012, .103),
           (-.155, .103), (-.155, -.077), (-.012, -.077), (-.012, -.053))
WALL_PLAN_SCALE = .50
WALL_CONTACT_DISTANCE = .025
OPPONENT_WALL_DONE_MARGIN = .045
EDGE_CONTACT_DISTANCE = .006
EDGE_DRIFT_LIMIT = .012
EDGE_ALIGN_TOLERANCE = .16
EDGE_INTO_WALL_LIMIT = .20
EDGE_YAW_LIMIT = .26
EDGE_PUSH_X = .475
WALL_CONTACT_SETTLE_S = .18
EDGE_STALL_SETTLE_S = .90
WALL_BLOCK_MARGIN = .020
FENCE_INNER = .594
BODY_FRONT = max(forward for forward, _ in OUTLINE)
BODY_REAR = min(forward for forward, _ in OUTLINE)
PUSH_WALL_MARGIN = .036
# Leave only rounding clearance beyond the half-size planning footprint.
OPENING_PUSH_FINISH = FENCE_INNER - WALL_PLAN_SCALE * BODY_FRONT - .001
OPENING_SIDE_X = .46
OPENING_CLEAR_Y = .20
OPENING_HEADING_TOLERANCE = .20
OPENING_ALIGN_RELEASE = .12
OPENING_TURN_PULSE_ANGLE = .45
OPENING_TURN_SETTLE_S = .06
OPENING_PUSH_LANE_LIMIT = .045  # Beyond this offset a nominally centered block may be under a wheel.
INTAKE_ALIGN_REACH = .16
INTAKE_MAX_HEADING_CHANGE = .24
SIDE_ENTRY_X = .46
SIDE_ALIGNMENT_X = .40
EDGE_BLOCK_X = .53
GROUP_MISS_LIMIT = 2
BRUSH_REACH = .067
PUSH_TAG_MARGIN = .005
NORTH_PUSH_FINISH = FENCE_INNER - PUSH_TAG_MARGIN
BRUSH_HALF = .067
# Tag 到左右轮内缘的距离，取自实拍轮区（车体坐标左为正）。
WHEEL_INNER_LEFT = .052
WHEEL_INNER_RIGHT = .031
WHEEL_GAP_CENTER = (WHEEL_INNER_LEFT - WHEEL_INNER_RIGHT) / 2
WHEEL_SWEEP = ((-.071, -WHEEL_INNER_RIGHT), (WHEEL_INNER_LEFT, .132))
CENTER_MARGIN = .004
INTAKE_LEFT_LIMIT = WHEEL_INNER_LEFT + .004
INTAKE_RIGHT_LIMIT = WHEEL_INNER_RIGHT + .004
INTAKE_COUNT_MARGIN = 0.
INTAKE_CROSS_FORWARD = .025
INTAKE_SLIDE_MARGIN = .025
BLOCK_FRAME_GATE = .045
INTAKE_LOST_REACH = .23
INTAKE_LOST_MAX_S = .65
INTAKE_RETURN_RADIUS = .075
INTAKE_PATH_SHIFT = .030
PUSH_LOOKAHEAD = .25
ZERO = (0, 0, 0)
TURN_TOLERANCE = .075
COLLECT_TURN_TOLERANCE = .14
SCOOP_TURN_TOLERANCE = .09
TURN_OVERSHOOT = .25
WAYPOINT_TOLERANCE = .030
COLLECT_WAYPOINT_TOLERANCE = .045
WALL_WAYPOINT_TOLERANCE = .035
# 推送前最后一段的到位容差。`WALL_WAYPOINT_TOLERANCE` 的 3.5 cm 会让车停在
# 物块**前方**一两厘米处，接着原地转向再往前推——推的是空气，物块不动，
# 而终点判据照样把这条路线记成「推送完成」。实测 2026-12-01 集成回放：
# 车停在 (-0.468,-0.133)，目标 (-0.484,-0.157)，差 1.6 cm 没退到位。
PUSH_ENTRY_TOLERANCE = .012
SCOOP_ENTRY_TOLERANCE = .022
WAYPOINT_OVERSHOOT = .060
REPOSITION_RETRY_S = 6.
REPOSITION_LIMIT = 2
# 贴墙原地转向时，车身四角会扫到 0.594 m 边界模型外约 12 mm（轮廓把 tag 板、
# 导板和 5 mm 皮肤都算进去了）。零容差等于「贴墙以后不许转身」，车会彻底卡死；
# 给 20 mm 余量，转角时车心不动，最多把角轻压到围栏上，车会被挡住而不会穿过去。
TURN_SWEEP_TOLERANCE = .020
# 长距离导航（≥ 半个场地）必须车头朝前，不允许蟹行：转不动就先短距离脱困再转。
# 阈值 .55 m 略小于场地一半（0.6 m），留一点转向余量；0.35 m 以上也先试着
# 脱困转身，转不了才允许（最多半米）的蟹行。
LONG_TRAVEL = .55
FORWARD_TRAVEL = .18
CRAB_TRAVEL = .35
LONG_TRAVEL_HEADING = .20

# ---------- 载物（车底球门状储存腔）----------
# 车底没有挡板：前进时物块被稳定压住，侧移较稳定，**后退会把物块倒出来**。
# 约束只针对「场地中间」：贴边时后退是必要的脱困动作，而且物块本来就在墙边，
# 倒出来也还在己方半区，所以边界附近不禁。
CARRY_SPAN = .38          # 车心离场地中线（y = 0）超过这个距离就算「贴边」，不再限制
CARRY_PERMIT_ANGLE = math.radians(50)   # 倒车方向与分界线夹角在此以内算「平行后退」，允许
DELIVERY_MIN_Y = .325

# ---------- 卸货后退（推到边缘之后把物块退出来）----------
# 车底是球门状储存腔：前方没有挡板，开口在车心 +.058（`OUTLINE` 前缘），
# 腔底在 -.155。物块被推进去以后落在车体投影下方，相机从上方**看不见**；
# 只有**倒车**才能让它相对车体往前滑、从开口退出来，退出来就自动露在车体前面。
#
# 历史：推送后的「退出接触」只退 .15 m，最深处（-.155）的物块退完还在车体下面
# （-.005），相机看不见，下一条路线就把它接着带走——使用方反馈的「本来应该
# 已经送达的物块还跟着走」正是这一段。
# 要把最深处的物块完全退到车体前缘之外，至少需要
#   .155 + .058 + 半个块 .01 ≈ .223 m；规划多留航点容差，取 .25 m。
UNLOAD_RETREAT = .25
GATE_RETREAT = .12
# 卸货后退专用的到位容差。通用航点容差 3 cm 会让车早停 3 cm，
# .25 - .03 = .22 又掉回「物块还压在车体前沿下面」，等于没卸货。
UNLOAD_TOLERANCE = .015
# 物块完全露出车体前沿时，相对车心的前置量（`OUTLINE` 前缘 + 半个块）。
UNLOAD_CLEAR = .058 + .01

# 目标团锁定：选中路线就锁定，失败后保留这么久，超时才允许换团。
# 否则失败记忆把本团车道封 3 s，车会改推另一端，3 s 后又解封回来，来回跑。
FOCUS_LOCK_S = 12.
FOCUS_RETRY_LIMIT = 3
# 分组（clusters）的容差。旧值 5.5 cm 空隙阈值对实测散布太严：块中心距 10 cm
# 就各自成组，于是每条车道只推一块，车身从缝里穿过去把两侧撞散。
# 横向放宽到 13 cm（≈刷宽，一条车道能罩住的宽度）；纵向仍收紧到 6 cm，
# 避免把前后两排合成一大团、逼车一次推两排。
CLUSTER_SPAN = .13
CLUSTER_ROW_SPAN = .06
# 一组的总跨度上限。逐块链式相连会让一组从场地一头连到另一头，
# 「团」就失去意义、`cluster_priority` 也会把全场算成一块。
# 取 0.36 m：一条推送车道刷宽 13.4 cm，推三趟能覆盖的宽度；再宽就该切开，
# 但 4 块中心距 10 cm（跨度 30 cm）这种常见的一排要能整组保留。
CLUSTER_MAX_SPAN = .36

# ---------- 卡住时的容错 ----------
# 判定「进度停滞」：只要还在缓慢挪动（> 1 cm）就会续期，不会误判慢推；
# 真顶死时 2.4 s / 4.0 s 即可触发强力脱困，不再在原地白等 5–7 秒浪费赛时。
STALL_TRANSIT_S = 2.4
STALL_PUSH_S = 4.0
RECOVER_LIMIT = 3        # 连续脱困这么多次还不动，才丢弃这条路线
RECOVER_DUTY = 76        # 脱困平移占空比：高于 60% 门槛以克服贴墙/压块静摩擦
RECOVER_TURN_DUTY = 72   # 脱困转向占空比
RECOVER_PULSE_S = .26    # 脱困持续时长：足够真正脱开卡点，避免短脉冲还没发完就到期

# 车道的失败记忆。固定 3 s 比「停滞判定 + 脱困」的一轮还短，于是判失败后
# 3 s 就解封、又选中同一条车道——实机上表现为「选定路线 → 进度停滞 → 再选定」
# 无限循环。改成按失败次数递增，同一条车道试过几次就退避得更久。
LANE_MEMORY_S = 3.
LANE_MEMORY_MAX_S = 20.
# 清扫阶段顺序。连续失败 STAGE_FAILURE_LIMIT 次才跳过本阶段。
# 己方红块暂时消失时，由视觉观察进入和退出 standby。
STAGES = ('opening', 'wall', 'clusters')
STAGE_FAILURE_LIMIT = 3
# 单向挡板保留已确认入车的物块。按累计估计数量切换，不按开局时间切换。
COLLECT_TARGET = 9
COLLECT_ROW_LIMIT = 14
COLLECT_WALL_LIMIT = .44
COLLECT_WALL_SCALE = .85
# 入场只缩短车尾的纵向投影，保留侧轮和车头余量。留出原地转向的后角扫掠空间。
COLLECT_REAR_SCALE = .70
COLLECT_PASS_PAST = .13
OPPONENT_PARK_Y = .28
OPPONENT_PARK_MIN_Y = .18
ENDGAME_PARK_S = 10.0
ENDGAME_OBSTACLE_MARGIN_S = 3.0

# 适当提高正常巡航与转向占空比（避开 60% 死区贴边慢蹭），拐角减速带收到 9 cm。
TRAVEL_DUTY = MIN_WHEEL_PWM + 14
TURN_DUTY = MIN_WHEEL_PWM + 10
TURN_SLOW_DUTY = MIN_WHEEL_PWM + 4
# 侧向占空比上限：主轴 80 时侧向最多 20（四轮 60/100），对应约 14° 的斜行。
# 这是「每轮 ≥60%」推出来的硬件极限，再大就落进 45° 附近的死区。
MAX_LATERAL_DUTY = 20
# 拐点减速：靠近航点/拐角时把主轴占空比压到最低可用值。
# 每轮 ≥60% 是硬下限，所以能减速的空间只有 65 → 60（约 8%），
# 但全向平移本身没有「转弯半径」，进弯前不降速就会冲过航点、再倒回来找，
# 观感是「到点顿一下」。用 CORNER_SLOW_SPAN 作为开始减速的距离。
CORNER_SLOW_SPAN = .09
CORNER_DUTY = MIN_WHEEL_PWM        # 60：四轮全部 60，仍满足下限
# 短驱动租期必须长到能真正起步：车静止时 60% 占空比还要先克服静摩擦，
# 而视觉一帧约 110 ms、固件 MECANUM_STREAM 单次租期上限 150 ms。
# 取 200 ms：链路在 50 ms 后续期同一目标（单次最多 150 ms），到期前 40 ms
# 才发 STOP，因此下一张新画面能赶在 STOP 之前顶替——一帧一次确认仍然成立。
# 旧值 80 ms 会让 STOP 在发车后约 30 ms 就落下，车只得到几十毫秒的脉冲。
SHORT_LEASE_S = .260
MOTION_HORIZON_S = .250
# 短驱动的安全预测覆盖一次固件租期（上限 150 ms）加少量滑行，与租期上限分开：
# 预测只看「这一条指令能走多远」，续期是否发生由画面时效决定。
SHORT_HORIZON_S = .180
WALL_PULSE_S = .105
WALL_HORIZON_S = .130


def estimate_motion(duty):
    """Approximate body velocity for the field clearance checks."""
    forward, left, turn = duty
    # 用历史最快轮速和车体运动标定估计满占空比速度，并向上取整。
    return forward * .0045, left * .0038, turn * .045


def correction(error, tolerance, duty):
    if abs(error) <= tolerance:
        return 0
    return duty if error > 0 else -duty


def merge_collinear(points, *, tolerance=.12):
    """把共线或近乎共线的连续段并成一段。

    L 形接近路线会给出 `起点 → (x, 目标y) → 目标` 这种折线，实际走起来就是
    「先侧移一段、再前向一段」，卡顿感明显。两段夹角很小时直接走斜线更顺，
    也不会多一次原地转向。只合并**几乎共线**的段：夹角超过 `tolerance`
    （默认约 7°）就保留拐点，避免把真正的拐弯抹平。
    """
    kept = list(points)
    index = 1
    while index < len(kept) - 1:
        a, b, c = kept[index - 1], kept[index], kept[index + 1]
        v1 = (b[0] - a[0], b[1] - a[1])
        v2 = (c[0] - b[0], c[1] - b[1])
        l1, l2 = math.hypot(*v1), math.hypot(*v2)
        if l1 < 1e-9 or l2 < 1e-9:
            kept.pop(index)
            continue
        cross = abs(v1[0] * v2[1] - v1[1] * v2[0]) / (l1 * l2)
        dot = (v1[0] * v2[0] + v1[1] * v2[1]) / (l1 * l2)
        if cross <= math.sin(tolerance) and dot > 0:
            kept.pop(index)          # 近乎共线，去掉中间点
        else:
            index += 1
    return tuple(kept)


def transit_duty(forward, left, turn_duty, *, forward_first, short, remaining=None):
    """全向通行混控：主轴走大方向，次轴尽量吃满硬件能给的侧移量。

    旧实现次轴只给 ±2（约 2°），车几乎只能沿轴向直着走，看起来就不像全向底盘。
    这里按四轮下限反推：不转时四轮是 `f±l`，每轮必须 ≥ `MIN_WHEEL_PWM` 且 ≤ 100，
    于是 **|f-l| ≥ 60**、**|f+l| ≤ 100**。主轴 65 时侧向最多 5；主轴抬到 80 时
    侧向能到 20（约 14°）。再大就是死区（45° 斜行物理上做不到），所以这里在
    可行范围内尽量贴着目标方向走，剩下的偏差由下一帧继续收敛。

    `remaining` 是离本段终点的距离：接近航点时按 `CORNER_SLOW_SPAN` 线性减速，
    避免全速冲过航点再倒回来找（观感是「到点顿一下」）。减速幅度受每轮 ≥60%
    限制，只能从 65 压到 60。
    """
    primary, secondary = (forward, left) if forward_first else (left, forward)
    speed = TRAVEL_DUTY
    if remaining is not None and remaining < CORNER_SLOW_SPAN:
        # 越接近航点越慢，最低到 CORNER_DUTY。
        span = max(.01, CORNER_SLOW_SPAN)
        ratio = max(0., min(1., remaining / span))
        speed = CORNER_DUTY + int(round((TRAVEL_DUTY - CORNER_DUTY) * ratio))
    if abs(primary) < 1e-9:
        lateral = 0
    else:
        # 目标方向相对主轴的倾角有多大，就要多少侧向占空比。
        lateral = int(round(abs(secondary) / abs(primary) * speed))
        lateral = min(lateral, MAX_LATERAL_DUTY)
    # 减速时侧移也要一起收：主轴必须 ≥ 60+|侧移|，侧移不降下来主轴就降不下去，
    # 「到点减速」就完全失效了（实测主轴被抬回 66）。这里把侧移压到
    # `speed - MIN_WHEEL_PWM` 以内，保证主轴能真的落到 speed。
    lateral = min(lateral, max(0, speed - MIN_WHEEL_PWM))
    lateral = min(lateral, MAX_LATERAL_DUTY - abs(turn_duty))
    lateral = lateral if secondary >= 0 else -lateral
    # 主轴必须同时满足「主轴-|侧向|-|转向| ≥ 60」和「主轴+|侧向|+|转向| ≤ 100」。
    main_duty = max(speed, MIN_WHEEL_PWM + abs(lateral) + abs(turn_duty))
    main_duty = min(main_duty, 100 - abs(lateral) - abs(turn_duty))
    main_duty = main_duty if primary > 0 else -main_duty
    translation = (main_duty, lateral) if forward_first else (lateral, main_duty)
    return (*translation, turn_duty)


def local(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return c * x + s * y, -s * x + c * y


def world(forward, left, yaw):
    return local(forward, left, -yaw)


def weight(block):
    return clamp(block.hx * block.hy / .0001, 1., 6.)


def block_pieces(block):
    """保守估算合并检测框对应的 20 mm 标准红块颗数，避免粘连双块只计 1 块。"""
    ratio = (block.hx * block.hy) / .0001
    if ratio < 1.8:
        return 1
    if ratio < 2.8:
        return 2
    return 3


def wheel_clearance(left, half_width):
    return min(WHEEL_INNER_LEFT - left, WHEEL_INNER_RIGHT + left) - half_width


def clusters(blocks):
    """把红块按「能不能一次推走」聚成组。

    旧实现用 5.5 cm 的空隙阈值，实测太严：物块中心距 10 cm、块宽约 2 cm 时
    空隙约 8 cm，超过阈值 → **一块一组**。而每组只推一块时，推送车道就贴着
    那一块走，车身从旁边的缝里穿过去，把两侧的块都撞散——使用方反馈的
    「从两排物块中间穿过去」就是这个。

    这里按「刷宽能不能同时罩住」来聚：横向（推北向时的 x）中心距在
    `CLUSTER_SPAN` 以内、纵向（y）差距也在同一排范围内的，算作一组。
    分组只是**给规划器一个优先目标**，真正的车道仍由 `push_candidates`
    按块的实际横向分布生成，所以组变大不会让车硬去撞中间的缝。
    """
    # 按 x 再按 y 排序，保证分组结果稳定（同样的输入永远同样的顺序）。
    remaining = sorted(blocks, key=lambda b: (round(b.x, 2), round(b.y, 2)))
    groups = []
    while remaining:
        group = [remaining.pop(0)]
        changed = True
        while changed:
            changed = False
            for candidate in remaining[:]:
                for member in group:
                    dx = abs(candidate.x - member.x) - candidate.hx - member.hx
                    dy = abs(candidate.y - member.y) - candidate.hy - member.hy
                    # 横向（同一排）放宽到 CLUSTER_SPAN，纵向仍要求贴得近，
                    # 避免把前后两排合成一大团、逼车一次推两排。
                    if dx <= CLUSTER_SPAN and dy <= CLUSTER_ROW_SPAN:
                        # 再限一次**整组跨度**：逐块链式相连会让一组从场地
                        # 一头连到另一头（紧排 + 紧排 + …），那样「团」就失去
                        # 意义，`cluster_priority` 也会把全场的块算成一块。
                        span_x = max(candidate.x, max(b.x for b in group)) - \
                            min(candidate.x, min(b.x for b in group))
                        if span_x > CLUSTER_MAX_SPAN:
                            continue
                        group.append(candidate)
                        remaining.remove(candidate)
                        changed = True
                        break
        groups.append(group)
    return groups


def cluster_priority(group):
    left = min(b.x - b.hx for b in group)
    right = max(b.x + b.hx for b in group)
    south = min(b.y - b.hy for b in group)
    north = max(b.y + b.hy for b in group)
    count = sum(map(weight, group))
    footprint = max(.04, right - left) * max(.04, north - south)
    return count * (1 + min(1., .0025 * count / footprint))


def travel_cost(pose, group):
    """走到这一团要花的时间成本（按场地尺度归一化）。"""
    return min(math.dist(pose[:2], (b.x, b.y)) for b in group) / .45


@dataclass(frozen=True)
class Leg:
    point: tuple[float, float]
    yaw: float
    mode: str
    wall_lane: float | None = None  # 横向抵墙前的计划车道，用于继续观察原来的墙边目标。
    edge: int = 0  # 横移到左侧或右侧围栏后再进入下一段。
    forward_only: bool = False
    collects: bool = False


@dataclass(frozen=True)
class WaypointProgress:
    stamp: float
    point: tuple[float, float]
    crossing_direction: float | None = None


def legal_duty(duty):
    """这条混控指令固件会不会收（三轴和 ≤ 100、混控后每轮 60–100）。

    固件的 `MECANUM_STREAM` 有两道硬约束，违反任意一条都会整条拒绝：
    1. 三轴绝对值之和 ≤ `MECHANUM` 上限（本车 100）；
    2. 混控后每个轮子的占空比落在 60–100（低于 60 转不动，高于 100 无效）。
    `stream()` 在主机侧同样校验，所以策略给出的任何指令都必须先过这一关，
    否则就是「指令被拒绝、本帧按住不发」——车一帧都不动。
    """
    total = sum(map(abs, duty))
    if not 0 < total <= 100:
        return False
    return all(MIN_WHEEL_PWM <= abs(wheel) <= 100 for wheel in wheel_pwm(*duty))


def clamp_duty(duty):
    """把不合法的指令收成一条能发出去的：优先保留转向，其次保留平移。

    策略里有些输出是「纠偏量」（±3、±12），单独当指令发出去会因为四轮低于
    60% 被整条拒绝。这里统一收口：不合法时按「有转就转、没转就退」的次序
    换成一条合法动作，保证车不会因为指令非法而完全不动。
    """
    if legal_duty(duty):
        return duty
    forward, left, turn = duty
    # 有转向意图：纯转身（四轮 ∓60，满足两条约束）。
    if abs(turn) > 1e-9:
        magnitude = TURN_DUTY
        return (0, 0, magnitude if turn > 0 else -magnitude)
    # 没有转向：纯平移，按主轴方向给最低可用占空比。
    if abs(forward) >= abs(left) and abs(forward) > 1e-9:
        magnitude = MIN_WHEEL_PWM if forward > 0 else -MIN_WHEEL_PWM
        return (magnitude, 0, 0)
    if abs(left) > 1e-9:
        magnitude = MIN_WHEEL_PWM if left > 0 else -MIN_WHEEL_PWM
        return (0, magnitude, 0)
    return ZERO


@dataclass(frozen=True)
class Route:
    legs: tuple[Leg, ...]
    key: tuple
    wall: int
    focus: tuple[tuple[float, float], ...]
    count: float
    targets: tuple[tuple[float, float], ...] = ()
    uses_cargo: bool = False


@dataclass(frozen=True)
class OccludedBlock:
    block: Object
    missing_since: float
    confirmed_at: float | None = None
    misses: int = 1
    crossed: bool = False
    pieces: int = 1


class SweepPolicy(CompetitionPolicy):
    def __init__(self, duration=90., *, start_stage='opening', one_way_gate=True):
        super().__init__(duration)
        self.start_stage = start_stage
        self.stage = start_stage
        self.one_way_gate = bool(one_way_gate)
        self.complete = False
        self.stage_failures = 0    # 本阶段连续失败次数
        self.route = None
        self.leg_index = 0
        self.wall = 0
        self.opening_wall_followup = None
        self.focus = ()
        self.last_key = None       # 上一版选中的路线键：重规划时优先沿用同一条，少跳变
        self.seam_bias = 0.
        self.opponent_wall_ground = FENCE_INNER
        self.opponent_wall_slope = 0.
        self.side_walls = ()
        self.after_scene = -math.inf
        self.retry_at = -math.inf
        self.job_started = None
        self.row_front_contact = False
        self.short_motion = False
        self.wall_pulse = False
        # 累计已确认入车的物块。单向挡板模式倒车后仍保留计数。
        self.carrying = False
        self.carry_count = 0
        self.delivery_done = False
        self.carry_reason = ''
        # 已锁定的目标团：选中路线时就写入，失败后保留，避免在两个端头之间跳变。
        self.focus_until = 0.
        self.focus_retries = 0
        # 卡住时的脱困状态，见 STALL_* / RECOVER_*
        self.recover_until = -math.inf
        self.recover_count = 0
        self.recover_duty = ZERO
        self.recover_wall_pulse = False
        self.recovery_sample = None
        # 每条车道失败过几次，用于递增退避（见 lane_memory）
        self.failure_hits = {}
        # 当前推送段起步时的车心位置（见 push_travel）
        self.push_start = None
        self.observed_blocks = ()
        self.occluded_blocks = ()
        self.empty_push_frames = 0
        self.push_observed_at = -math.inf
        self.unload_start = None
        self.wall_probe = None
        self.edge_turn = None
        self.edge_turn_cutoff = None
        self.waypoint_progress = None
        self.turn_progress = None
        self.turn_pulse_until = None
        self.turn_pulse_duty = ZERO
        self.intake_yaw = None
        self.opening_aligning = False
        self.deferred_blocks = ()
        self.route_misses = ()
        self.push_had_contact = False
        self.reposition_focus = ()
        self.reposition_count = 0
        self.field_vote = (None, -math.inf, 0)
        self.visible_count_history = []
        self.baseline_blocks = 0
        self.forward_travel = 0.
        self.deficit_cargo_floor = 0
        self.spill_recalib_frames = 0

    def update(self, scene):
        previous_time, previous_pose = self.scene_time, self.pose if self.valid else None
        previous_blocks = self.observed_blocks
        super().update(scene)
        if self.valid and scene['stamp'] == self.scene_time:
            self.seam_bias = scene.get('seam_bias', 0.)
            self.opponent_wall_ground = scene.get('opponent_wall_ground', FENCE_INNER)
            self.opponent_wall_slope = scene.get('opponent_wall_slope', 0.)
            self.side_walls = scene.get('side_walls', ())
            if self.scene_time > previous_time:
                if 'observed_blocks' in scene:
                    self.observed_blocks = tuple(Object(*values[:5]) for values in scene['observed_blocks'])
                else:
                    self.observed_blocks = tuple(block for block in self.blocks if block.stamp == self.scene_time)
                if self.one_way_gate:
                    if previous_pose is not None and self.scene_time - previous_time <= .35:
                        sf, sl = local(self.pose[0] - previous_pose[0],
                                       self.pose[1] - previous_pose[1], previous_pose[2])
                        if sf > .003 and abs(sl) <= .75 * sf:
                            self.forward_travel += sf
                    self.visible_count_history = (
                        self.visible_count_history + [sum(block_pieces(b) for b in self.observed_blocks)])[-5:]
                    if len(self.visible_count_history) == 5:
                        self.baseline_blocks = min(20, max(self.baseline_blocks, min(self.visible_count_history)))
                        if (self.stage in ('collect', 'clusters') and not self.obstacles
                                and self.baseline_blocks >= 6 and self.forward_travel >= .15):
                            observed_deficit = max(0, self.baseline_blocks - max(self.visible_count_history) - 1)
                            if observed_deficit > self.deficit_cargo_floor:
                                self.deficit_cargo_floor = observed_deficit
                                self.spill_recalib_frames = 0
                            elif (self.deficit_cargo_floor > 0
                                  and min(self.visible_count_history) >= self.baseline_blocks - self.deficit_cargo_floor + 2):
                                self.spill_recalib_frames += 1
                                if self.spill_recalib_frames >= 3:
                                    self.deficit_cargo_floor = max(
                                        0, self.baseline_blocks - min(self.visible_count_history))
                                    self.carry_count = min(self.carry_count, self.deficit_cargo_floor + 1)
                                    if self.deficit_cargo_floor == 0 and self.occluded_count == 0:
                                        self.carrying = False
                                    self.spill_recalib_frames = 0
                            else:
                                self.spill_recalib_frames = 0
                if self.push_start is not None and self.route is not None:
                    contiguous = previous_pose is not None and self.scene_time - previous_time <= .35
                    self.observe_occlusions(previous_pose if contiguous else None, previous_blocks,
                                            self.route.legs[self.leg_index])

    def observe_occlusions(self, previous_pose, previous_blocks, leg):
        """Estimate intake from fresh detections and the measured tag path."""
        observations = self.observed_blocks
        matched_old, matched_new = set(), set()
        step_forward = step_left = 0.
        mid_yaw = self.pose[2]
        steady_heading = False
        moving_forward = False
        progressing = False
        if previous_pose is not None and self.scene_time >= self.recover_until:
            yaw_delta = abs(wrap(self.pose[2] - previous_pose[2]))
            mid_yaw = previous_pose[2] + .5 * wrap(self.pose[2] - previous_pose[2])
            step_forward, step_left = local(self.pose[0] - previous_pose[0],
                                            self.pose[1] - previous_pose[1], mid_yaw)
            steady_heading = yaw_delta < .35
            moving_forward = step_forward > .003 and abs(step_left) <= .75 * step_forward
            progressing = moving_forward and steady_heading
        if previous_pose is not None:
            pairs = []
            for i, old in enumerate(previous_blocks):
                old_f = old_l = None
                if steady_heading and step_forward > .015:
                    old_f, old_l = local(old.x - previous_pose[0], old.y - previous_pose[1], previous_pose[2])
                for j, new in enumerate(observations):
                    distance = math.hypot(old.x - new.x, old.y - new.y)
                    if distance <= BLOCK_FRAME_GATE:
                        pairs.append((distance, i, j))
                    elif (old_f is not None and -.012 <= old_f <= INTAKE_LOST_REACH
                          and abs(old_l) <= BRUSH_HALF + .02):
                        df, dl = local(new.x - old.x, new.y - old.y, mid_yaw)
                        if 0. <= df <= step_forward + INTAKE_SLIDE_MARGIN and abs(dl) <= BLOCK_FRAME_GATE:
                            pairs.append((BLOCK_FRAME_GATE + math.hypot(df - step_forward, dl), i, j))
            pairs.sort()
            for _, i, j in pairs:
                if i not in matched_old and j not in matched_new:
                    matched_old.add(i)
                    matched_new.add(j)

        def relative(block, pose):
            return local(block.x - pose[0], block.y - pose[1], pose[2])

        def in_center(block, left, yaw):
            return -INTAKE_RIGHT_LIMIT <= left <= INTAKE_LEFT_LIMIT

        tracks = list(self.occluded_blocks)
        passive_leg = leg.mode in ('transit', 'park', 'reposition') and not leg.collects
        can_track = steady_heading and (not passive_leg or moving_forward)
        if previous_pose is not None and self.scene_time >= self.recover_until and can_track:
            for i, block in enumerate(previous_blocks):
                forward, left = relative(block, previous_pose)
                if (i not in matched_old and -.012 <= forward <= INTAKE_LOST_REACH
                        and in_center(block, left, previous_pose[2])
                        and all(math.hypot(block.x - track.block.x, block.y - track.block.y) > .012
                                for track in tracks)):
                    tracks.append(OccludedBlock(block, self.scene_time, pieces=block_pieces(block)))

        reappeared = []
        for i, track in enumerate(tracks):
            for j, seen in enumerate(observations):
                if j in matched_new:
                    continue  # A visible neighbour belongs to its own track.
                distance = math.hypot(seen.x - track.block.x, seen.y - track.block.y)
                seen_forward, seen_left = relative(seen, self.pose)
                near_carried_side = (track.confirmed_at is not None
                                     and self.scene_time - track.confirmed_at <= .45
                                     and -.155 <= seen_forward <= .07 and .025 < abs(seen_left) < .14)
                if distance <= INTAKE_RETURN_RADIUS or near_carried_side:
                    reappeared.append((distance, i, j))
        returned = set()
        for _, i, j in sorted(reappeared):
            if i not in returned and j not in matched_new:
                returned.add(i)
                matched_new.add(j)

        kept = []
        for i, track in enumerate(tracks):
            if i in returned:
                continue
            if track.confirmed_at is not None:
                kept.append(track)
                continue
            if (previous_pose is None or self.scene_time < self.recover_until
                    or self.scene_time - track.missing_since > INTAKE_LOST_MAX_S):
                continue
            block = track.block
            forward, left = relative(block, self.pose)
            old_forward, old_left = relative(block, previous_pose)
            crossed = track.crossed
            if (not crossed and progressing and old_forward >= -.012
                    and forward <= INTAKE_CROSS_FORWARD and old_forward > forward):
                # Evaluate where the front gate interior actually passed the block.
                ratio = clamp((old_forward - INTAKE_CROSS_FORWARD) / (old_forward - forward), 0., 1.)
                yaw = previous_pose[2] + ratio * wrap(self.pose[2] - previous_pose[2])
                crossed = (in_center(block, old_left + ratio * (left - old_left), yaw)
                           and in_center(block, left, self.pose[2]))
            if crossed or (forward > 0. and in_center(block, left, self.pose[2])):
                misses = track.misses + (track.missing_since < self.scene_time)
                confirmed_at = self.scene_time if misses >= 2 and crossed else None
                kept.append(replace(track, misses=misses, crossed=crossed, confirmed_at=confirmed_at))
        self.occluded_blocks = tuple(kept)

    @property
    def occluded_count(self):
        return sum(track.pieces for track in self.occluded_blocks if track.confirmed_at is not None)

    @property
    def estimated_cargo_count(self):
        return max(self.carry_count + self.occluded_count, self.deficit_cargo_floor)

    def remember_intake(self, *, keep_unconfirmed=False):
        if self.occluded_count:
            self.carry_count += self.occluded_count
            self.carrying = True
            self.carry_reason = f'按 Tag 轨迹估计车底约有 {self.estimated_cargo_count} 块'
        if keep_unconfirmed:
            self.occluded_blocks = tuple(track for track in self.occluded_blocks if track.confirmed_at is None)
            if self.pose is not None:
                self.push_start = self.pose[:2]
        else:
            self.occluded_blocks = ()
            self.push_start = None
        self.empty_push_frames = 0
        self.push_observed_at = -math.inf
        self.push_had_contact = False

    def pending(self):
        return [block for block in self.blocks if block.own]

    def actionable(self, block):
        # 归属来自地面颜色。对方底墙已送达（含双排贴底堆叠）的物块不再作为下一趟目标。
        wall = self.opponent_wall_y(block.x) - self.seam_bias
        return block.own or wall - block.y - block.hy > OPPONENT_WALL_DONE_MARGIN

    def route_targets(self):
        if self.stage == 'park':
            return []
        if self.stage == 'opening':
            if self.opening_wall_followup is not None:
                side, lane = self.opening_wall_followup
                return [block for block in self.observed_blocks
                        if self.at_opening_edge(block, side, lane)]
            return [block for block in self.blocks if not block.own and block.y >= .025]
        if self.stage in ('collect', 'clusters'):
            pending = [b for b in self.observed_blocks if self.actionable(b)]
            # 近车只认可见块，避免把刚吞入的残影当成新目标。远处保留短时跟踪。
            pending.extend(b for b in self.blocks if self.actionable(b)
                           and math.dist((b.x, b.y), self.pose[:2]) > .18
                           and all(math.hypot(b.x - v.x, b.y - v.y) > .035 for v in pending))
        else:
            pending = self.pending()
        if not self.deferred_blocks:
            return pending
        active = [block for block in pending
                  if all(math.dist((block.x, block.y), point) > .045 for point in self.deferred_blocks)]
        # 对方还有目标时也要恢复最后一组暂留的己方块。
        if any(b.own for b in pending) and not any(b.own for b in active):
            return pending
        return active or pending

    @staticmethod
    def at_opening_edge(block, side, lane):
        return (not block.own and block.y >= .025 and side * block.x >= EDGE_BLOCK_X
                and abs(block.y - lane) <= BRUSH_HALF + block.hy)

    def focus_matches(self, group):
        """这一团是不是当前锁定的目标。

        只要团里还有一块落在上次锁定时的位置附近，就认作同一团——物块会被推着
        慢慢移动，不能要求坐标完全一致。锁定有超时与重试上限，防止死守一团。
        """
        if not self.focus:
            return False
        return any(math.dist((b.x, b.y), seed) < .085 for b in group for seed in self.focus)

    def lock_focus(self, points, now):
        """选中路线时立刻锁定这一团（不必等推送成功）。

        `points` 是 `(x, y)` 序列；空序列表示没有目标团（例如换站位路线）。
        只有**换到另一团**才清零失败计数：同一团反复重试时计数要继续累加，
        否则每选中一次就清零，`FOCUS_RETRY_LIMIT` 永远触发不了，车会死守
        一个推不动的团。
        """
        points = tuple(points)
        if self.stage not in ('collect', 'clusters') or not points:
            return
        same = self.focus_matches_from(points)
        self.focus = points
        self.focus_until = now + FOCUS_LOCK_S
        if not same:
            self.focus_retries = 0

    def focus_matches_from(self, points):
        """这两组坐标是不是同一团（按最近点距离判断）。"""
        if not self.focus or not points:
            return False
        return any(math.dist(a, b) < .085 for a in points for b in self.focus)

    def focus_expired(self, now):
        return now >= self.focus_until

    def lane_memory(self, key):
        """这条车道的退避时长：失败次数越多退避越久，避免反复选中同一条。

        第一次失败按 `LANE_MEMORY_S`，之后每次翻一倍（`3 → 6 → 9 …`），
        上限 `LANE_MEMORY_MAX_S`。
        """
        hits = self.failure_hits.get(key, 0)
        return min(LANE_MEMORY_MAX_S, LANE_MEMORY_S * max(1, hits))

    def start_recovery(self, now):
        leg = self.route.legs[self.leg_index] if self.route is not None else None
        if (self.stage == 'opening' and self.opening_cargo()) or (leg is not None and leg.mode == 'collect'):
            self.abort(now, '开局收块路线停滞，停车后重新规划')
            return ZERO
        self.recover_count += 1
        if self.recover_count > RECOVER_LIMIT:
            self.abort(now, '\u5de6\u53f3\u8131\u56f0\u65e0\u6548\uff0c\u505c\u8f66\u540e\u91cd\u65b0\u9009\u8def')
            return ZERO
        turn = RECOVER_TURN_DUTY if self.recover_count % 2 else -RECOVER_TURN_DUTY
        rev = (-RECOVER_DUTY, 0, 0)
        # 靠墙顶死或原地转向停滞时，优先沿车体纵轴退离墙面（麦轮前后牵引力强于纯横移）；
        # 场地中段卡住（压块/顶对方车）在单向挡板模式下第 3 次直接强力短退脱开。
        self.recovery_sample = (self.scene_time, self.pose)
        inward_f, inward_l = local(-self.pose[0], -self.pose[1] - self.seam_bias, self.pose[2])
        if abs(inward_f) >= .45 * abs(inward_l):
            escape_move = (RECOVER_DUTY if inward_f >= 0 else -RECOVER_DUTY, 0, 0)
            alt_escape = (0, RECOVER_DUTY if inward_l >= 0 else -RECOVER_DUTY, 0)
        else:
            escape_move = (0, RECOVER_DUTY if inward_l >= 0 else -RECOVER_DUTY, 0)
            alt_escape = (RECOVER_DUTY if inward_f >= 0 else -RECOVER_DUTY, 0, 0)
        near_wall = min(self.wall_distances(self.pose)) < .060
        dx_f, dy_f = world(.05, 0., self.pose[2])
        front_step = (self.pose[0] + dx_f, self.pose[1] + dy_f, self.pose[2])
        front_wall_blocked = any(
            after < .025 and after < before - .005
            for before, after in zip(self.wall_distances(self.pose), self.wall_distances(front_step)))
        if front_wall_blocked and escape_move[0] > 0:
            escape_move = rev
        prefer_escape = near_wall or (leg is not None and leg.mode == 'turn')
        if leg is not None and leg.forward_only and escape_move[0] < 0:
            prefer_escape = False
        attempts = ((0, 0, turn), (0, 0, -turn))
        if leg is None or not leg.forward_only:
            if prefer_escape:
                if self.recover_count == 1:
                    attempts = (escape_move, rev, (0, 0, turn), alt_escape, (0, 0, -turn))
                elif self.recover_count == 2:
                    attempts = ((0, 0, turn), rev, alt_escape, escape_move, (0, 0, -turn))
                else:
                    attempts = (rev, (0, 0, -turn), alt_escape, escape_move, (0, 0, turn))
            elif self.one_way_gate:
                if self.recover_count in (1, 2):
                    attempts = (((0, 0, turn), escape_move, (0, 0, -turn), rev)
                                if self.carrying_blocks() and not near_wall
                                else ((0, 0, turn), rev, escape_move, (0, 0, -turn)))
                else:
                    attempts = (rev, escape_move, (0, 0, turn), (0, 0, -turn))
            else:
                attempts += (escape_move, rev)
        elif prefer_escape:
            attempts = (escape_move,) + attempts if self.recover_count % 2 else attempts + (escape_move,)
        seen_attempts = []
        for duty in attempts:
            if front_wall_blocked and duty[0] > 0:
                continue
            if duty not in seen_attempts:
                seen_attempts.append(duty)
        for use_wall_pulse, horizon in ((False, SHORT_HORIZON_S), (True, WALL_HORIZON_S)):
            for duty in seen_attempts:
                if self.safe(estimate_motion(duty), now, horizon=horizon):
                    self.recover_duty = duty
                    self.recover_wall_pulse = use_wall_pulse
                    self.recover_until = now + (WALL_PULSE_S if use_wall_pulse else RECOVER_PULSE_S)
                    self.short_motion = True
                    self.wall_pulse = use_wall_pulse
                    self.wall_probe = self.waypoint_progress = self.turn_progress = None
                    self.turn_pulse_until = None
                    self.turn_pulse_duty = ZERO
                    self.intake_yaw = None
                    self.opening_aligning = False
                    direction = ('\u5de6\u8f6c' if duty[2] > 0 else '\u53f3\u8f6c' if duty[2] < 0
                                 else '\u77ed\u9000' if duty[0] < 0 else '\u524d\u79fb' if duty[0] > 0
                                 else '\u4fa7\u79fb')
                    self.event(now, f'\u8def\u7ebf\u8fdb\u5ea6\u505c\u6ede\uff0c{direction}\u8131\u56f0\uff08\u7b2c {self.recover_count}/{RECOVER_LIMIT} \u6b21\uff09')
                    return duty
        self.abort(now, '\u8131\u56f0\u52a8\u4f5c\u51c0\u7a7a\u4e0d\u8db3\uff0c\u505c\u8f66\u540e\u91cd\u65b0\u9009\u8def')
        return ZERO

    def continue_recovery(self, now):
        if self.recovery_sample is None:
            return None
        if now < self.recover_until:
            self.short_motion = True
            self.wall_pulse = self.recover_wall_pulse
            return self.recover_duty
        stamp, pose = self.recovery_sample
        if self.scene_time <= max(stamp, self.recover_until):
            return ZERO
        if math.dist(self.pose[:2], pose[:2]) < .012 and abs(wrap(self.pose[2] - pose[2])) < .08:
            return self.start_recovery(now)
        self.recovery_sample = None
        self.recover_wall_pulse = False
        self.progress_pose, self.progress_time = self.pose, now
        return None

    def carrying_blocks(self):
        """车底可能有物块时启用载物限制。"""
        return self.carrying or self.occluded_count > 0 or self.deficit_cargo_floor > 0

    def opening_cargo(self):
        return (self.carrying_blocks() and self.route is not None
                and self.route.uses_cargo and not self.unloading())

    def needs_opening_alignment(self, leg):
        checks_heading = (leg.mode == 'collect'
                          or (self.stage == 'opening' and (leg.forward_only or leg.mode == 'push' or leg.edge)))
        limit = OPENING_ALIGN_RELEASE if self.opening_aligning else OPENING_HEADING_TOLERANCE
        if leg.mode == 'collect':
            limit = min(limit, TURN_TOLERANCE)
        return checks_heading and abs(wrap(leg.yaw - self.pose[2])) > limit

    def opening_turn_pulse(self, now, error):
        """Near the target, turn once and wait for an image taken after stopping."""
        if self.turn_pulse_until is None:
            self.turn_pulse_until = now + WALL_PULSE_S
            self.turn_pulse_duty = (0, 0, MIN_WHEEL_PWM if error > 0 else -MIN_WHEEL_PWM)
        if now < self.turn_pulse_until and error * self.turn_pulse_duty[2] > 0:
            self.short_motion = self.wall_pulse = True
            return self.turn_pulse_duty
        return ZERO

    def mid_field(self, pose=None):
        """车心是否在场地中间（离中线足够远才算贴边，那里后退不受限）。"""
        x, y, _yaw = pose or self.pose
        return abs(y + self.seam_bias) < CARRY_SPAN

    def delivering(self, pose=None):
        """车是否已经到了「把物块卸在对方半区底部」的位置。

        卸货动作必须后退：物块在车底球门腔里、前方没有挡板，只有把车倒回来
        才能把它留在原地。而在对方半区靠墙处后退正是**想要的**结果——物块被
        退出来就贴在对方墙根，既不容易被收走，也挡在对方再往己方推的路上。

        """
        x, y, _yaw = pose or self.pose
        return y + self.seam_bias >= DELIVERY_MIN_Y

    def unloading(self):
        """当前这一段是不是「推送之后的倒车卸货」。

        车底腔前方没有挡板：推送到边缘后倒车，物块留在原地（墙根），车退开
        以后它就自动露在车体前面。这一步是**想要的**动作，不能被「载物时
        不许垂直分界线倒车」拦下来——拦下来车就退不出去，只能带着已经送达
        的物块去下一条路线。

        判据只看路线结构（推送段后面紧跟一段后退），不看车退到了哪里：
        退出 .25 m 之后车心会离开 `delivering()` 的 0.18 m 窗口，但卸货还在
        进行中，仍然要放行。
        """
        if self.route is None or not 0 < self.leg_index < len(self.route.legs):
            return False
        return (self.route.legs[self.leg_index].mode == 'retreat'
                and self.route.legs[self.leg_index - 1].mode == 'push')

    def unload_point(self, end, yaw):
        """推送终点沿推送航向倒车卸货的落点。

        正常退 `UNLOAD_RETREAT`（.25 m，够把最深处 -.155 的物块退到车体前面）；
        单向挡板收集模式（`start_stage == 'collect'` 且 `one_way_gate`）下仅退 `GATE_RETREAT`（.12 m），
        避免在对手半区倒拖过远；场地边界占掉一部分时逐步缩短，退不了就返回 None。
        """
        distances = ((GATE_RETREAT, .09, .06)
                     if (self.one_way_gate and self.start_stage == 'collect')
                     else (UNLOAD_RETREAT, .18, .12, .06))
        for distance in distances:
            dx, dy = world(-distance, 0., yaw)
            point = (end[0] + dx, end[1] + dy)
            if not self.wall_violation((*point, yaw)):
                return point
        return None

    def reverse_unsafe(self, duty, pose=None):
        """载物时这次后退会不会把物块倒出来。

        只有「场地中间 + 有载物 + 正在后退 + 后退方向与分界线近乎垂直」才不安全：
        分界线在策略坐标里是 y 轴（东西向），后退方向与世界 y 轴夹角小 → 垂直于
        分界线 → 物块会沿斜坡滚出球门腔。平行（东西向）后退只是横移换位，安全，
        也是下一步「把整堆物块一起推到场地底部」所需要的动作。

        **例外：已经在对方半区底部卸货时，垂直后退是允许的。** 见 `delivering()`。
        """
        if self.one_way_gate or not self.carrying_blocks() or self.pose is None:
            return False
        pose = pose or self.pose
        if self.unloading():
            return False                      # 倒车卸货：物块就是要退到墙根的
        if self.delivering(pose):
            return False                      # 卸货后退：物块留在对方墙根，正是想要的
        if not self.mid_field(pose):
            return False                      # 贴边后退是脱困动作，物块本就靠墙
        forward, left, _turn = duty
        x, y, yaw = pose
        vx, vy = world(forward, left, yaw)
        speed = math.hypot(vx, vy)
        if speed < .02:
            return False                      # 没在平移
        # 车头朝向决定「后退」；后退方向 = -车头方向。
        heading = math.atan2(vy, vx)
        moving_back = forward < 0 and abs(forward) >= abs(left)
        if not moving_back:
            return False
        # 后退方向与世界 y 轴的夹角，折到 [0°, 90°]：0° = 正对分界线（垂直，危险），
        # 90° = 平行分界线（安全）。`wrap` 返回 ±180°，必须再折一次。
        back = abs(wrap(heading - math.pi / 2))
        if back > math.pi / 2:
            back = math.pi - back
        return back < (math.pi / 2 - CARRY_PERMIT_ANGLE)

    def blocked_by_cargo(self, duty, pose=None):
        """给日志和窗口用的一句话原因。"""
        if not self.reverse_unsafe(duty, pose):
            return ''
        return '车内有物块，场地中间不许垂直分界线倒车'

    def unload_done(self, now, yaw):
        if self.unload_start is not None and not self.one_way_gate:
            forward, _ = local(self.unload_start[0] - self.pose[0],
                               self.unload_start[1] - self.pose[1], yaw)
            if forward >= -min(point[0] for point in OUTLINE) + UNLOAD_CLEAR:
                self.carrying = False
                self.carry_count = 0
                self.carry_reason = ''
        self.unload_start = None
        self.event(now, '\u5df2\u5b8c\u6210\u5012\u8f66\u5378\u8d27\u6bb5')

    def in_opponent_half(self, pose=None):
        """车身（含车底储存腔）是否已整体位于对方半区。"""
        _x, y, yaw = pose or self.pose
        return y >= OPPONENT_PARK_MIN_Y and all(
            y + world(f, l, yaw)[1] >= .01 for f, l in OUTLINE)

    def opponent_wall_y(self, x):
        # 近机位围栏可能遮挡对方底墙地面。拟合线可补足外侧余量，不能因遮挡提前内缩墙线。
        return clamp(self.opponent_wall_ground + self.opponent_wall_slope * x, FENCE_INNER, .60)

    def wall_distances(self, pose, scale=1., *, rear_scale=None):
        """Signed clearances from the outline to +x, -x, +y, -y fences."""
        x, y, yaw = pose
        y += self.seam_bias
        north = self.opponent_wall_y(x) - y
        if not scale:
            return FENCE_INNER - x, FENCE_INNER + x, north, FENCE_INNER + y
        rear_scale = scale if rear_scale is None else rear_scale
        corners = [world((rear_scale if forward < 0. else scale) * forward, scale * left, yaw)
                   for forward, left in OUTLINE]
        return (FENCE_INNER - x - max(dx for dx, _ in corners),
                FENCE_INNER + x + min(dx for dx, _ in corners),
                min(self.opponent_wall_y(x + dx) - (y + dy) for dx, dy in corners),
                FENCE_INNER + y + min(dy for _, dy in corners))

    def wall_violation(self, pose, *, scale=WALL_PLAN_SCALE):
        return max(0., -min(self.wall_distances(pose, scale)))

    def lane_limits(self, yaw, scale):
        origin = local(0., -self.seam_bias, yaw)[1]
        offsets = [left for _, left in OUTLINE]
        return (origin - FENCE_INNER - min(offsets) * scale,
                origin + FENCE_INNER - max(offsets) * scale)

    def side_edge(self, side):
        low, high = self.lane_limits(NORTH, WALL_PLAN_SCALE)
        return -high + .002 if side < 0 else -low - .002

    def wall_contact_x(self, side):
        reach = max(-side * left for _, left in OUTLINE)
        return side * (FENCE_INNER - reach)

    def side_gap(self, side):
        # 用平行于墙的车身宽度判贴合，避免仅一个斜角靠近就提前纵推。
        x, y, _ = self.pose
        wall = FENCE_INNER
        if self.side_walls:
            offset, slope = self.side_walls[int(side > 0)]
            # 近机位围栏可能遮住地面。拟合线可补足外侧余量，不能因遮挡提前判到墙。
            wall = clamp(side * (offset + slope * (y + self.seam_bias)), FENCE_INNER, .60)
        reach = max(-side * left for _, left in OUTLINE)
        return wall - side * x - reach

    def occupied_gap(self, pose, obstacles):
        return min((gap(pose[:2], o, .105, .105) for o in obstacles), default=1.)

    def side_blocked(self, start, end, yaw, *, edge=0):
        """检查侧移方向的车轮扫过区域，覆盖斜移时先后执行主、次轴以及较大横移时的尾随侧轮区。"""
        advance, shift = local(end[0] - start[0], end[1] - start[1], yaw)
        if abs(shift) < 1e-6:
            return False
        side = 1 if shift > 0 else -1
        inner = WHEEL_INNER_LEFT if side > 0 else WHEEL_INNER_RIGHT
        opp_inner = WHEEL_INNER_RIGHT if side > 0 else WHEEL_INNER_LEFT
        outer = max(side * left for _, left in OUTLINE)
        c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
        shift_mag = abs(shift)
        check_trailing = shift_mag > opp_inner and shift_mag > .35 * abs(advance)
        for block in (*self.observed_blocks, *self.blocks):
            f, l = local(block.x - start[0], block.y - start[1], yaw)
            hf = c * block.hx + s * block.hy + CENTER_MARGIN
            if not (min(0., advance) + BODY_REAR - hf <= f <= max(0., advance) + BODY_FRONT + hf):
                continue
            # 只放行贴墙方向、刷前已选定的墙边块。车身旁新出现的块仍须停车换道。
            if (edge and side == -edge and f >= BODY_FRONT - hf and edge * block.x >= EDGE_PUSH_X
                    and self.route is not None and any(math.dist((block.x, block.y), target) <= BLOCK_FRAME_GATE
                                                       for target in self.route.targets)):
                continue
            hl = s * block.hx + c * block.hy + CENTER_MARGIN
            sl = side * l
            if sl + hl >= inner and sl - hl <= outer + shift_mag:
                return True
            if check_trailing and sl + hl >= -opp_inner and sl - hl <= -opp_inner + shift_mag:
                return True
        return False

    def transit_clear(self, start, end, yaw, obstacles, *, allow_exit=False):
        if self.side_blocked(start, end, yaw):
            return False
        first = (*start, yaw)
        initial_clearance = self.wall_distances(first, WALL_PLAN_SCALE)
        old_obstacle = self.occupied_gap(first, obstacles)
        steps = max(1, math.ceil(math.dist(start, end) / .035))
        for i in range(1, steps + 1):
            t = i / steps
            pose = (start[0] + t * (end[0] - start[0]), start[1] + t * (end[1] - start[1]), yaw)
            clearance_by_wall = self.wall_distances(pose, WALL_PLAN_SCALE)
            if any(clearance < (min(0., initial) if allow_exit else 0.) - 1e-9
                   for clearance, initial in zip(clearance_by_wall, initial_clearance)):
                return False
            clearance = self.occupied_gap(pose, obstacles)
            if clearance < .006 and (not allow_exit or clearance <= old_obstacle):
                return False
        return True

    def turn_clear(self, point, old_yaw, yaw, obstacles, *, tolerance=None):
        """原地转向的净空判据。

        旧版要求转向过程中每个角度都「零越界」，可是 `OUTLINE` 已经把 tag 板、
        导板和 5 mm 皮肤都算了进去，贴墙停车时车身四角本来就在 0.594 m 的边界
        模型外几毫米；而绕中心转 90° 时四角会扫出约 12 mm。结果就是「贴墙以后
        永远不许转身」，一局里所有路线都在第一段 turn 上被判「围栏限制转向」。
        这里改成「不比现在更糟，且最多再多 `tolerance`」：转角时车心不动，最多
        把角轻轻压到围栏上，车会被围栏挡住而不会穿过去。已经明显越界时仍然先
        退开。

        `tolerance` 默认取 `TURN_SWEEP_TOLERANCE`。**规划阶段用默认值（保守），
        执行阶段可以放宽一点**：规划时按目标点算通过，实车到位后可能偏了几厘米，
        同一判据就会翻脸——那正是实机里「围栏限制转向」反复 abort 的来源。
        """
        error = wrap(yaw - old_yaw)
        if abs(error) < TURN_TOLERANCE:
            return True
        explicit_tol = tolerance is not None
        tolerance = TURN_SWEEP_TOLERANCE if tolerance is None else tolerance
        if self.occupied_gap((*point, yaw), obstacles) < .015:
            return False
        base = max(0., self.wall_violation((*point, old_yaw)))
        if base > tolerance:
            return False
        steps = math.ceil(abs(error) / .16)
        if not all(self.wall_violation((*point, old_yaw + error * i / steps))
                   <= base + tolerance for i in range(steps + 1)):
            return False
        if explicit_tol:
            return True
        if self.stage == 'collect' and abs(error) >= .70:
            at_robot = self.pose is not None and math.dist(point, self.pose[:2]) <= .03
            tight = at_robot and min(self.wall_distances((*point, old_yaw), scale=1.0)) < .030
            phys_scale = 1.0 if tight else .68
            base_phys = max(0., self.wall_violation((*point, old_yaw), scale=phys_scale))
            return all(self.wall_violation((*point, old_yaw + error * i / steps), scale=phys_scale)
                       <= base_phys + TURN_SWEEP_TOLERANCE for i in range(steps + 1))
        return True

    def escape_turn(self, point, target, current, obstacles):
        """转不了身（贴墙、窄缝）时，找一个能转过来的短距离脱困点。

        只用于「长距离导航必须车头朝前」的场合：先短距离蹭出去一点（蟹行距离
        ≤ 22 cm），在那里把头转过来，再直着走完剩下的路程。
        """
        base = self.wall_violation((*point, current))
        offsets = ((0., math.pi / 2, -math.pi / 2, math.pi / 4, -math.pi / 4,
                    math.pi, 3 * math.pi / 4, -3 * math.pi / 4)
                   if self.carrying_blocks() else
                   (0., math.pi, math.pi / 2, -math.pi / 2,
                    math.pi / 4, -math.pi / 4, 3 * math.pi / 4, -3 * math.pi / 4))
        for distance in (.10, .18, .26):
            # 载物时先试前进与侧向脱困，最后才试后退，降低漏块几率。
            for offset in offsets:
                angle = current + offset
                hop = (point[0] + distance * math.cos(angle), point[1] + distance * math.sin(angle))
                if self.wall_violation((*hop, current)) > base:
                    continue
                if not self.transit_clear(point, hop, current, obstacles, allow_exit=True):
                    continue
                if self.turn_clear(hop, current, target, obstacles):
                    return hop
        return None

    def path_legs(self, points, yaw, obstacles, start, *, align_forward=False):
        """混合通行：短距离全向平移，长距离车头朝前。

        Mecanum 底盘能侧移，短程就该像 SLAM 里的全向底盘——**车头朝哪不影响往哪
        走**，`transit_duty` 把目标方向拆成「主轴 + 侧向」一起下发，不用为每一小段
        转身。但**超过半个场地的长距离仍然要求车头朝前**：
        - 侧移时四轮是 `f±l` 对打，长距离侧移等于四个电机互相较劲，效率低、轮子
          磨损大，也更容易被地面纹理带偏；
        - 长距离侧移撞到东西时车身是「横着」接触，导板和滚刷都不在受力方向。

        所以：`length >= LONG_TRAVEL` 先转到行进方向再走（转不动就短距离脱困），
        更短的段仅在侧向轮区无块时保持车头平移，否则先转向再直走。推送前照旧由 `approach_legs` 的 `align()`
        补一个对正转向。
        """
        points = merge_collinear(points)
        legs = []
        current = self.pose[2]
        last = len(points) - 2
        for index_, (a, b) in enumerate(zip(points, points[1:])):
            if a == b:
                continue
            length = math.dist(a, b)
            heading = math.atan2(b[1] - a[1], b[0] - a[0])
            obstructed = self.side_blocked(a, b, current)
            if align_forward or obstructed:
                if obstructed or abs(wrap(heading - current)) > OPENING_HEADING_TOLERANCE:
                    if not self.turn_clear(a, current, heading, obstacles):
                        hop = self.escape_turn(a, heading, current, obstacles)
                        if hop is None:
                            return None
                        # Face the actual next segment after moving away from the fence.
                        heading = math.atan2(b[1] - hop[1], b[0] - hop[0])
                        if not self.turn_clear(hop, current, heading, obstacles):
                            return None
                        legs.append(Leg(hop, current, 'transit'))
                        a = hop
                    legs.append(Leg(a, heading, 'turn'))
                    current = heading
                if not self.transit_clear(a, b, current, obstacles, allow_exit=a == start):
                    return None
                legs.append(Leg(b, heading, 'transit', forward_only=True, collects=True))
                continue
            if self.stage in ('collect', 'clusters', 'park') and length >= FORWARD_TRAVEL:
                if abs(wrap(heading - current)) <= OPENING_HEADING_TOLERANCE:
                    if self.transit_clear(a, b, heading, obstacles, allow_exit=a == start):
                        legs.append(Leg(b, heading, 'transit', forward_only=True, collects=True))
                        current = heading
                        continue
                else:
                    if self.turn_clear(a, current, heading, obstacles):
                        if self.transit_clear(a, b, heading, obstacles, allow_exit=a == start):
                            legs.append(Leg(a, heading, 'turn'))
                            legs.append(Leg(b, heading, 'transit', forward_only=True, collects=True))
                            current = heading
                            continue
                    else:
                        hop = self.escape_turn(a, heading, current, obstacles)
                        if hop is not None:
                            turn_heading = math.atan2(b[1] - hop[1], b[0] - hop[0])
                            if (self.turn_clear(hop, current, turn_heading, obstacles)
                                    and self.transit_clear(hop, b, turn_heading, obstacles, allow_exit=False)):
                                legs.append(Leg(hop, current, 'transit'))
                                legs.append(Leg(hop, turn_heading, 'turn'))
                                legs.append(Leg(b, turn_heading, 'transit', forward_only=True, collects=True))
                                current = turn_heading
                                continue
                if length >= LONG_TRAVEL:
                    return None
            # 最后一段尽量直接用推送航向收尾，省掉「贴到预推位置再原地转身」。
            # 但只有行进方向与推送航向大致同向（±75°）时才这么做，否则就成了倒车。
            target = heading
            if index_ == last and abs(wrap(yaw - heading)) <= math.radians(75):
                target = yaw
            error = abs(wrap(target - current))
            # 载物或收集阶段不轻易倒着走（即使有单向挡板，倒车仍有几率漏块），偏差超过 ~95° 先掉头正走。
            # 空载且非收集时短距离直接倒过去更省事：多插一个转向就多一次 `turn_clear` 失败机会。
            turned_forward = False
            if error > math.radians(95) and (self.carrying_blocks() or self.stage == 'collect'):
                if not self.turn_clear(a, current, target, obstacles):
                    hop = self.escape_turn(a, target, current, obstacles)
                    if hop is None or not self.transit_clear(a, hop, current, obstacles, allow_exit=True):
                        return None
                    legs.append(Leg(hop, current, 'transit'))
                    a = hop
                    if not self.turn_clear(a, current, target, obstacles):
                        return None
                legs.append(Leg(a, target, 'turn'))
                current = target
                turned_forward = abs(wrap(heading - current)) <= OPENING_HEADING_TOLERANCE
            elif length >= LONG_TRAVEL and error >= LONG_TRAVEL_HEADING:
                if not self.turn_clear(a, current, target, obstacles):
                    hop = self.escape_turn(a, target, current, obstacles)
                    if hop is None or not self.transit_clear(a, hop, current, obstacles, allow_exit=True):
                        return None
                    legs.append(Leg(hop, current, 'transit'))
                    a = hop
                    if not self.turn_clear(a, current, target, obstacles):
                        return None
                legs.append(Leg(a, target, 'turn'))
                current = target
            if not self.transit_clear(a, b, current, obstacles, allow_exit=a == start):
                return None
            advance, lateral = local(b[0] - a[0], b[1] - a[1], current)
            collects = advance > .02 and abs(lateral) <= .017
            legs.append(Leg(b, current, 'transit', forward_only=turned_forward, collects=collects or turned_forward))
        return legs

    def crossing_legs(self, start, cross, entry, yaw, obstacles):
        """Use the forward intake gap for blocks near the direct crossing line."""
        crossing_y = cross[1]
        along_crossing = [block for block in self.observed_blocks
                          if start[1] + BRUSH_REACH < block.y < crossing_y - .020
                          and abs(block.x - cross[0]) < .15]

        def preference(x):
            centered = sum(wheel_clearance(x - block.x, block.hx) >= CENTER_MARGIN for block in along_crossing)
            wheel_hits = sum(any(low < x - block.x + block.hx and x - block.x - block.hx < high
                                 for low, high in WHEEL_SWEEP) for block in along_crossing)
            return (wheel_hits - 2 * centered, abs(x - cross[0]))

        lanes = {cross[0], *(block.x for block in along_crossing if abs(block.x - cross[0]) <= INTAKE_PATH_SHIFT)}
        for x in sorted(lanes, key=preference):
            legs = self.path_legs((start, (x, start[1]), (x, crossing_y),
                                   (entry[0], crossing_y), entry), yaw, obstacles, start,
                                  align_forward=True)
            if legs is not None:
                return legs
        return None

    def block_disturbance(self, start, legs):
        """Estimate where a turn or a sideways approach can scatter visible blocks."""
        point = start
        exposed = set()
        for leg in legs:
            if leg.mode == 'turn':
                for i, block in enumerate(self.observed_blocks):
                    if math.hypot(block.x - point[0], block.y - point[1]) <= .145:
                        exposed.add(i)
            elif self.stage == 'clusters' or not leg.collects:
                length = math.dist(point, leg.point)
                if length > .005:
                    direction = math.atan2(leg.point[1] - point[1], leg.point[0] - point[0])
                    for i, block in enumerate(self.observed_blocks):
                        advance, left = local(block.x - point[0], block.y - point[1], direction)
                        if 0. < advance < length and abs(left) < .105:
                            exposed.add(i)
            point = leg.point
        return len(exposed)

    def approach_legs(self, point, yaw, obstacles, deadline):
        x, y, old_yaw = self.pose
        start = (x, y)
        stages = [start, (clamp(x, -.40, .40), clamp(y, -.40, .40))]
        stages.extend((x + dx, y + dy) for distance in (.14, .23)
                      for dx, dy in ((distance, 0.), (-distance, 0.), (0., distance), (0., -distance)))
        stages = sorted(set(stages), key=lambda p: (math.dist(start, p) + math.dist(p, point), p != start))
        eligible = None

        def align(legs):
            """到点后转到推送航向；转不动就算这组点不可用。"""
            current = legs[-1].yaw if legs else old_yaw
            turn_tol = SCOOP_TURN_TOLERANCE if self.stage == 'collect' else TURN_TOLERANCE
            if abs(wrap(yaw - current)) < turn_tol:
                return legs
            if not self.turn_clear(point, current, yaw, obstacles):
                return None
            return legs + [Leg(point, yaw, 'turn')]

        if (self.stage != 'opening' and math.dist(start, point) <= WAYPOINT_TOLERANCE
                and not (self.stage != 'collect' and yaw == NORTH and abs(point[0]) >= SIDE_ENTRY_X)
                and not self.wall_violation((*start, yaw))):
            if (direct_align := align([])) is not None:
                return direct_align

        if self.stage == 'opening' and yaw != NORTH and y < .025:
            # A straight crossing from the present lane is the shortest entry.
            # Keep the side approach as an option when its geometry works better.
            cross_y = clamp(point[1] - .075, .025, .12) if point[1] >= .10 else point[1] + .09
            if abs(wrap(NORTH - old_yaw)) <= .45 and abs(x) <= .46:
                direct = self.crossing_legs(start, (x, cross_y), point, yaw, obstacles)
                if direct is not None and (aligned := align(direct)) is not None:
                    return aligned
            side_y = y if abs(y) >= OPENING_CLEAR_Y else math.copysign(OPENING_CLEAR_Y, y)
            side = -1 if point[0] < 0. else 1
            edge_x = self.side_edge(side)
            staging_x = x if side * x >= SIDE_ALIGNMENT_X and abs(wrap(NORTH - old_yaw)) < TURN_TOLERANCE \
                else side * SIDE_ALIGNMENT_X
            staging = (staging_x, side_y)
            entry, across = (edge_x, side_y), (edge_x, point[1])
            side_start = (x, side_y) if abs(side_y - y) > WAYPOINT_TOLERANCE else start
            legs = self.path_legs((start, side_start, staging), NORTH, obstacles, start, align_forward=True)
            if legs is not None:
                heading = legs[-1].yaw if legs else old_yaw
                if (self.turn_clear(staging, heading, NORTH, obstacles)
                        and all(self.transit_clear(a, b, NORTH, obstacles, allow_exit=a == staging)
                                for a, b in zip((staging, entry, across), (entry, across, point)))):
                    if abs(wrap(NORTH - heading)) >= TURN_TOLERANCE:
                        legs.append(Leg(staging, NORTH, 'turn'))
                    legs.extend((Leg(entry, NORTH, 'transit', edge=side),
                                 Leg(across, NORTH, 'transit', forward_only=across[1] >= entry[1],
                                     collects=across[1] > entry[1])))
                    if across != point:
                        legs.append(Leg(point, NORTH, 'transit'))
                    aligned = align(legs)
                    if aligned is not None:
                        return aligned
            # Cross the seam through the interior and collect along the way.
            for cross_x in (clamp(x, -.38, .38), side * .37, 0.):
                legs = self.crossing_legs(start, (cross_x, cross_y), point, yaw, obstacles)
                if legs is not None and (aligned := align(legs)) is not None:
                    return aligned
            return None

        if self.stage != 'collect' and yaw == NORTH and abs(point[0]) >= SIDE_ENTRY_X:
            side = -1 if point[0] < 0. else 1
            contact_x = self.wall_contact_x(side)
            wants_edge = (abs(point[0] - self.side_edge(side)) <= .004
                          or side * point[0] >= side * contact_x - .008)
            edge = side if wants_edge else 0
            target_x = self.side_edge(side) if edge else point[0]
            target = (target_x, point[1])
            near_side = (x * point[0] > 0. and abs(x) >= SIDE_ALIGNMENT_X - .02
                         and abs(wrap(yaw - old_yaw)) <= .45)
            y_candidates = [point[1]]
            if edge:
                min_y = -FENCE_INNER - self.seam_bias - WALL_PLAN_SCALE * BODY_REAR + .01
                for step_back in (.14, .26):
                    alt_y = point[1] - step_back
                    if alt_y >= min_y:
                        y_candidates.append(alt_y)
            default_align_x = math.copysign(SIDE_ALIGNMENT_X, point[0])
            align_xs = [x, default_align_x] if (near_side and abs(x - default_align_x) > .01) else [
                x if near_side else default_align_x
            ]
            for entry_y in y_candidates:
                for align_x in align_xs:
                    use_near = near_side and align_x == x
                    alignment = (align_x, entry_y)
                    edge_point = (target_x, entry_y)
                    if not self.transit_clear(alignment, edge_point, yaw, obstacles, allow_exit=use_near):
                        continue
                    if entry_y != point[1] and not self.transit_clear(edge_point, target, yaw, obstacles, allow_exit=True):
                        continue
                    if use_near:
                        legs = self.path_legs((start, alignment), yaw, obstacles, start)
                        if legs is not None:
                            heading = legs[-1].yaw if legs else old_yaw
                            if abs(wrap(yaw - heading)) >= TURN_TOLERANCE:
                                if not self.turn_clear(alignment, heading, yaw, obstacles):
                                    continue
                                legs.append(Leg(alignment, yaw, 'turn'))
                    else:
                        legs = self.approach_legs(alignment, yaw, obstacles, deadline)
                    if legs is None:
                        continue
                    extra = []
                    if alignment != edge_point or edge:
                        extra.append(Leg(edge_point, yaw, 'transit', edge=edge))
                    if entry_y != point[1]:
                        extra.append(Leg(target, yaw, 'transit', wall_lane=-target_x if edge else None,
                                         forward_only=True, collects=True))
                    return legs + extra
            return None

        # 最优先：先绕到「推送方向后方 12 cm」再对正直推，进场那一段就是前向，
        # 不用横着蹭进车道。其余两种 L 形和直连作为备选。
        behind_x, behind_y = world(-.12, 0., yaw)
        behind = (point[0] + behind_x, point[1] + behind_y)
        # **但车已经在绕行点前方时，这个绕行点是纯粹的倒退**：旧实现无条件把它
        # 放在第一个候选，于是车明明已经站在车道正后方（甚至在物块与绕行点之间），
        # 路线第一段还是「先倒退 7 cm、再前进 12 cm」，白跑一趟；载物时这一退
        # 还会被「不许垂直分界线倒车」拦掉。按车的实际位置判断，已经够靠前就
        # 不再绕。
        car_forward, car_left = local(self.pose[0] - point[0], self.pose[1] - point[1], yaw)
        detour_first = self.stage != 'collect' and car_forward < -.14 and abs(car_left) > .08

        def approach_cost(legs):
            disturbance = self.block_disturbance(start, legs)
            travel = 0.
            turns = 0
            turn_angle = 0.
            crab = 0.
            transit_legs = 0
            prev = start
            prev_yaw = old_yaw
            for leg in legs:
                if leg.mode == 'turn':
                    turns += 1
                    turn_angle += abs(wrap(leg.yaw - prev_yaw))
                    prev_yaw = leg.yaw
                else:
                    transit_legs += 1
                    seg = math.dist(prev, leg.point)
                    travel += seg
                    if not leg.forward_only and seg > .03:
                        adv, lat = local(leg.point[0] - prev[0], leg.point[1] - prev[1], prev_yaw)
                        if adv <= 0. or abs(lat) > .03:
                            crab += seg
                    prev = leg.point
                    prev_yaw = leg.yaw
            disturb_weight = .18 if self.stage == 'collect' else .45
            total = (disturb_weight * disturbance + travel + .12 * turns + .08 * turn_angle
                     + .35 * crab + .08 * max(0, transit_legs - 1))
            return (total, disturbance, len(legs), travel), disturbance, crab

        best = None
        for stage in stages:
            if time.monotonic() >= deadline:
                break
            middles = [(), ((stage[0], point[1]),), ((point[0], stage[1]),)]
            if detour_first:
                middles.append((behind,))
            for middle in middles:
                points = (start, stage, *middle, point) if stage != start else (start, *middle, point)
                legs = self.path_legs(points, yaw, obstacles, start, align_forward=self.stage == 'opening')
                if legs is None:
                    continue
                if eligible is None:
                    eligible = points
                aligned = align(legs)
                if aligned is not None:
                    cost, disturbance, crab = approach_cost(aligned)
                    if stage == start and middle == () and disturbance == 0 and crab <= .04:
                        return aligned
                    if best is None or cost < best[0]:
                        best = (cost, aligned)
        if best is not None:
            return best[1]
        budget = min(.022, deadline - time.monotonic())
        if eligible is not None and budget > 0:
            stage = eligible[1]
            path = plan_path(stage, point, obstacles, budget=budget)
            if path:
                legs = self.path_legs((start, stage, *path), yaw, obstacles, start,
                                      align_forward=self.stage == 'opening')
                if legs is not None:
                    aligned = align(legs)
                    if aligned is not None:
                        return aligned
        return None

    def _lateral_groups(self, group, yaw):
        """把这一团的块按推送航向下的横向位置分成「几堆」，返回每堆的横向坐标。

        直接用全局的 `clusters()` 分组：它已经按「刷宽能不能同时罩住」把块聚成
        堆（横向 `CLUSTER_SPAN`、纵向 `CLUSTER_ROW_SPAN`、整堆跨度上限
        `CLUSTER_MAX_SPAN`），语义正是「一次能推走的一堆」。这里只把每一堆投影到
        推送航向的横向上，给 `push_candidates` 取形心用。

        这样规划和评分用的是同一套分组口径，不会出现「评分按一堆算、候选却按
        另一堆的形心生成」的不一致。
        """
        for pile in clusters(group):
            yield [local(block.x, block.y, yaw)[1] for block in pile]

    def push_candidates(self, group, yaw, now, *, wall=0):
        projected = []
        c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
        for block in group:
            forward, left = local(block.x, block.y, yaw)
            projected.append((block, forward, left, c * block.hx + s * block.hy,
                              s * block.hx + c * block.hy))
        scene_blocks = []
        for block in self.blocks:
            forward, left = local(block.x, block.y, yaw)
            scene_blocks.append((forward, left, c * block.hx + s * block.hy,
                                 s * block.hx + c * block.hy))
        lateral = [entry[2] for entry in projected]
        low, high = self.lane_limits(yaw, WALL_PLAN_SCALE)
        # Shrink by one millimetre before rounding, so a boundary lane stays inside.
        low, high = low + .001, high - .001
        lanes = {round(clamp(left + offset, low, high), 3) for left in lateral
                 for offset in (0., -.032, .032)}
        lanes.update(round((a + b) / 2, 3) for a in lateral for b in lateral
                     if abs(a - b) < .125 and low <= (a + b) / 2 <= high)
        for pile in self._lateral_groups(group, yaw):
            centroid = sum(pile) / len(pile)
            lanes.add(round(clamp(centroid, low, high), 3))
        if yaw == NORTH:
            for side in (-1, 1):
                if any(side * b.x >= EDGE_PUSH_X for b in group):
                    lanes.add(-self.side_edge(side))
        northward = abs(wrap(yaw - NORTH)) <= .40
        if wall and yaw == NORTH:
            wall_lane = high if wall < 0 else low
            lanes.update((wall_lane, wall_lane + wall * .025))
        for lane in lanes:
            if not northward:
                lane_y = world(0., lane, yaw)[1]
                if (self.stage == 'opening' and lane_y < .025) or (self.stage != 'opening' and lane_y > -.025):
                    continue
            lane_x = world(0., lane, yaw)[0]
            if not northward:
                finish = (OPENING_PUSH_FINISH if self.stage == 'opening'
                          else FENCE_INNER - WALL_PLAN_SCALE * BODY_FRONT - PUSH_WALL_MARGIN)
            elif yaw == NORTH:
                finish = self.opponent_wall_y(lane_x) - self.seam_bias - PUSH_TAG_MARGIN
            else:
                def tilted_exit_ok(s):
                    ep = world(s, lane, yaw)
                    if ep[1] > self.opponent_wall_y(ep[0]) - self.seam_bias - PUSH_TAG_MARGIN:
                        return False
                    if abs(ep[0]) > FENCE_INNER - WALL_PLAN_SCALE * .10 - .02:
                        return False
                    ec = self.wall_distances((*ep, yaw), WALL_PLAN_SCALE)
                    tc = self.wall_distances((*ep, yaw), scale=0.)[2]
                    return min(ec[0], ec[1], tc, ec[3]) >= -1e-9

                s_lo = max((forward + hf for _, forward, _, hf, _ in projected), default=0.)
                s_hi = 1.15
                if not tilted_exit_ok(s_lo):
                    continue
                for _ in range(18):
                    mid = .5 * (s_lo + s_hi)
                    if tilted_exit_ok(mid):
                        s_lo = mid
                    else:
                        s_hi = mid
                finish = s_lo
                if world(finish, lane, yaw)[1] < OPPONENT_PARK_Y:
                    continue
            covered = [(b, forward - hf, left - lane, hl, overlap)
                       for b, forward, left, hf, hl in projected
                       if forward <= finish + .075 and (overlap :=
                           (min(lane + BRUSH_HALF, left + hl) - max(lane - BRUSH_HALF, left - hl))
                           / max(.005, 2 * hl)) >= .40]
            earliest = -math.inf
            if self.stage == 'opening':
                # A wall-side block can sit behind every legal brush starting point.
                # Leave it for the next stage and keep the rest of the row eligible.
                earliest = -FENCE_INNER - WALL_PLAN_SCALE * BODY_REAR + PUSH_TAG_MARGIN
                covered = [entry for entry in covered if entry[1] >= earliest + BRUSH_REACH]
            if not covered:
                continue
            if yaw == NORTH and all(abs(block.x) >= EDGE_PUSH_X for block, *_ in covered):
                side = -1 if lane_x < 0. else 1
                if abs(lane_x - self.side_edge(side)) > .004:
                    continue
            # 推送起点 = 刷前那串物块的后沿再退 11.2 cm（助跑距离）。
            # 收紧方向必须是往前且上限为物块后沿（避免越过物块推空气或无意义倒退）。
            rear = min(edge for _, edge, _, _, _ in covered)
            start = max(rear - .112, earliest)
            forward_of_car, _lateral_of_car = local(self.pose[0], self.pose[1], yaw)
            if forward_of_car > start:
                # 车已经够靠前：只补够用的助跑，且**绝不越过物块后沿**。
                start = max(start, min(forward_of_car, rear - BRUSH_REACH))
            if self.stage == 'clusters' and northward and forward_of_car > rear + BRUSH_REACH:
                # 从目标北面回到起推点，给车尾转向留出空间。靠近底墙时保留可达的最长助跑。
                for lead in (.19, .15, .125):
                    if not self.wall_violation((*world(rear - lead, lane, yaw), yaw)):
                        start = rear - lead
                        break
            if self.stage == 'opening' and self.opening_wall_followup is None:
                start = min(start, -OPENING_SIDE_X)
            entry, exit_point = world(start, lane, yaw), world(finish, lane, yaw)
            exit_clearance = self.wall_distances((*exit_point, yaw), WALL_PLAN_SCALE)
            if northward:
                # The last forward waypoint denotes contact at the ground line.
                # The half outline still controls entry, both sides and turns.
                tag_clearance = self.wall_distances((*exit_point, yaw), scale=0.)[2]
                exit_clearance = (*exit_clearance[:2], tag_clearance, exit_clearance[3])
            if start + .08 > finish or self.wall_violation((*entry, yaw)) or min(exit_clearance) < -1e-9:
                continue
            benefit = 0.
            centered_count = 0
            for block, _, offset, half_width, overlap in covered:
                clearance = wheel_clearance(offset, half_width)
                centered_count += clearance >= CENTER_MARGIN
                centered = max(0., 1. - (offset / .050) ** 2)
                # 擦到刷子边缘只给少量收益。贴墙没有居中路线时仍可尝试。
                grip = clamp((clearance + .008) / .018, 0., 1.)
                benefit += weight(block) * (.08 * overlap ** 2 + centered * grip)
            key = (self.stage, wall, round(yaw, 2), round(lane / .065))
            if now - self.failures.get(key, -math.inf) < self.lane_memory(key):
                continue
            cost = .5 * math.dist(self.pose[:2], entry) + .15 * (finish - start)
            # 也给车轮会扫到的非目标块计代价，避免主目标居中但顺路挤开其他块。
            wheel_overlap = sum(
                max(0., min(high, left - lane + hl) - max(low, left - lane - hl)) / (2 * hl)
                for forward, left, hf, hl in scene_blocks
                if start - .144 - hf <= forward <= finish + .015 + hf
                for low, high in WHEEL_SWEEP)
            score = benefit / (1 + .25 * wheel_overlap)
            score /= 1 + cost
            if key == self.last_key:
                # 视线抖动或重新规划时，同样的收益下沿用上一条车道，画面不会
                # 每次规划都跳到另一条线上。
                score *= 1.15
            targets = tuple((block.x, block.y) for block, *_ in covered)
            yield (round(score, 3), -cost), centered_count, key, entry, exit_point, yaw, wall, targets

    def push_clear(self, start, end, yaw, obstacles):
        length, _ = local(end[0] - start[0], end[1] - start[1], yaw)
        steps = max(1, math.ceil(length / .037))
        for i in range(steps + 1):
            dx, dy = world(length * i / steps, 0., yaw)
            pose = (start[0] + dx, start[1] + dy, yaw)
            if self.occupied_gap(pose, obstacles) < .012:
                return False
        return True

    def opening_forward(self, now, obstacles):
        """Prefer the current intake lane when it has a centered block ahead."""
        if self.opening_wall_followup is not None:
            return None
        start = self.pose[:2]
        heading = self.pose[2]

        def centered(point, yaw, reach):
            c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
            for block in self.observed_blocks:
                forward, left = local(block.x - point[0], block.y - point[1], yaw)
                if (c * block.hx + s * block.hy < forward <= reach
                        and wheel_clearance(left, s * block.hx + c * block.hy) >= CENTER_MARGIN):
                    yield forward, (block.x, block.y)

        def horizontal(point, yaw, intake=(), from_yaw=heading):
            wall = 1 if yaw == 0. else -1
            forward, lane = local(*point, yaw)
            finish = OPENING_PUSH_FINISH
            key = ('opening_forward', wall, round(point[1] / .06))
            if (point[1] < .025 or finish - forward < .011
                    or now - self.failures.get(key, -math.inf) < self.lane_memory(key)):
                return None
            covered = tuple(centered(point, yaw, finish - forward + BRUSH_REACH))
            uses_cargo = bool(intake) or self.carrying
            if not uses_cargo and not any(advance <= PUSH_LOOKAHEAD for advance, _ in covered):
                return None
            end = world(finish, lane, yaw)
            back = self.unload_point(end, yaw)
            if (back is None or not self.transit_clear(point, end, yaw, obstacles)
                    or not self.transit_clear(end, back, yaw, obstacles)):
                return None
            prefix = ()
            if abs(wrap(yaw - from_yaw)) >= TURN_TOLERANCE:
                if not self.turn_clear(point, from_yaw, yaw, obstacles):
                    return None
                prefix = (Leg(point, yaw, 'turn'),)
            legs = (*prefix, Leg(end, yaw, 'push'), Leg(back, yaw, 'retreat'))
            ahead = tuple(target for _, target in covered)
            return Route(legs, key, wall, intake + ahead, len(intake) + len(ahead), ahead, uses_cargo)

        headings = (0., math.pi)
        for yaw in headings:
            if abs(wrap(yaw - heading)) <= OPENING_HEADING_TOLERANCE:
                route = horizontal(start, yaw)
                if route is not None:
                    return route

        if self.carrying and start[1] >= .025:
            choices = [route for yaw in headings if (route := horizontal(start, yaw)) is not None]
            if choices:
                return min(choices, key=lambda route: abs(wrap(route.legs[-2].yaw - heading)))
        intake_headings = {heading}
        for block in self.observed_blocks:
            dx, dy = block.x - start[0], block.y - start[1]
            aim = math.atan2(dy, dx)
            if .07 <= math.hypot(dx, dy) <= .32 and abs(wrap(aim - heading)) <= .45:
                intake_headings.add(aim)
        options = set()
        for aim in intake_headings:
            for advance, target in centered(start, aim, .32):
                if advance >= .025:
                    target_offset = local(target[0] - start[0], target[1] - start[1], aim)[1]
                    options.add((math.dist(start, target), abs(target_offset),
                                 abs(wrap(aim - heading)), advance, aim))
        for _, _, _, advance, aim in sorted(options):
            dx, dy = world(advance + .035, 0., aim)
            point = (start[0] + dx, start[1] + dy)
            if (point[1] < .035 or not self.turn_clear(start, heading, aim, obstacles)
                    or not self.transit_clear(start, point, aim, obstacles, allow_exit=True)):
                continue
            intake = tuple(block_point for _, block_point in centered(start, aim, advance + .002))
            choices = [route for yaw in headings if (route := horizontal(point, yaw, intake, aim)) is not None]
            if choices:
                route = max(choices, key=lambda route: (route.count, -math.dist(point, route.legs[-2].point)))
                return replace(route, legs=(Leg(point, aim, 'collect'), *route.legs))
        if start[1] < .025 and abs(wrap(heading - NORTH)) <= .45:
            # A long opening can collect the row on the way across the seam.
            # Keep the collection segment straight, then turn in the opponent half.
            for cross_y in (.12, .20, .28):
                advance = cross_y - start[1]
                intake = tuple(target for _, target in centered(start, NORTH, advance - .030))
                point = (start[0], cross_y)
                if (not intake or not self.turn_clear(start, heading, NORTH, obstacles)
                        or not self.transit_clear(start, point, NORTH, obstacles, allow_exit=True)):
                    continue
                choices = [route for yaw in headings if (route := horizontal(point, yaw, intake, NORTH)) is not None]
                if choices:
                    route = max(choices, key=lambda route: (route.count, -math.dist(point, route.legs[-2].point)))
                    across = Leg(point, NORTH, 'transit', forward_only=True, collects=True)
                    return replace(route, legs=(across, *route.legs))
        return None

    def collect_candidates(self, group, now, *, row_span=None, lane_pool=None):
        """两侧都可收集，只越过目标群让物块进入车底单向挡板。"""
        pool = lane_pool if lane_pool else group
        gx = sum(b.x for b in group) / len(group)
        gy = sum(b.y for b in group) / len(group)
        headings = [NORTH, 0., math.pi, -NORTH]
        if math.hypot(gx - self.pose[0], gy - self.pose[1]) > .06:
            headings.append(math.atan2(gy - self.pose[1], gx - self.pose[0]))
        low_cache = {}
        for yaw in headings:
            c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
            projected = []
            for block in group:
                forward, left = local(block.x, block.y, yaw)
                projected.append((block, forward, left, c * block.hx + s * block.hy,
                                  s * block.hx + c * block.hy))
            if pool is group:
                pool_projected = projected
            else:
                pool_projected = []
                for block in pool:
                    forward, left = local(block.x, block.y, yaw)
                    pool_projected.append((block, forward, left, c * block.hx + s * block.hy,
                                           s * block.hx + c * block.hy))
            scene_blocks = []
            for block in self.blocks:
                forward, left = local(block.x, block.y, yaw)
                scene_blocks.append((forward, left, c * block.hx + s * block.hy,
                                     s * block.hx + c * block.hy))
            key_yaw = round(yaw, 2)
            if key_yaw not in low_cache:
                low, high = self.lane_limits(yaw, COLLECT_WALL_SCALE)
                low_cache[key_yaw] = (low + .001, high - .001)
            low, high = low_cache[key_yaw]
            lateral = [entry[2] for entry in projected]
            centroid = sum(lateral) / len(lateral)
            lanes = {round(clamp(centroid, low, high), 3),
                     round(clamp(centroid - WHEEL_GAP_CENTER, low, high), 3)}
            lanes.update(round(clamp(left, low, high), 3) for left in lateral)
            lanes.update(round(clamp(left - WHEEL_GAP_CENTER, low, high), 3) for left in lateral)
            if pool is not group:
                row_lateral = [entry[2] for entry in pool_projected if abs(entry[2] - centroid) <= .075]
                if len(row_lateral) > len(lateral):
                    row_mid = sum(row_lateral) / len(row_lateral)
                    lanes.add(round(clamp(row_mid - WHEEL_GAP_CENTER, low, high), 3))
                    lanes.add(round(clamp(row_mid, low, high), 3))
            forward_of_car, _ = local(self.pose[0], self.pose[1], yaw)
            for lane in lanes:
                group_covered = [(b, forward - hf, forward + hf, left - lane, hl, overlap)
                                 for b, forward, left, hf, hl in projected
                                 if (overlap := (min(lane + INTAKE_LEFT_LIMIT, left + hl)
                                                 - max(lane - INTAKE_RIGHT_LIMIT, left - hl))
                                     / max(.005, 2 * hl)) >= .40]
                if not group_covered:
                    continue
                if pool is group:
                    pool_covered = group_covered
                else:
                    pool_covered = [(b, forward - hf, forward + hf, left - lane, hl, overlap)
                                    for b, forward, left, hf, hl in pool_projected
                                    if (overlap := (min(lane + INTAKE_LEFT_LIMIT, left + hl)
                                                    - max(lane - INTAKE_RIGHT_LIMIT, left - hl))
                                        / max(.005, 2 * hl)) >= .40]
                covered_sets = ((pool_covered, group_covered)
                                if len(pool_covered) > len(group_covered) else (group_covered,))
                for covered in covered_sets:
                    if not any(wheel_clearance(offset, hl) >= -.008 for _, _, _, offset, hl, _ in covered):
                        continue
                    rear = min(entry[1] for entry in covered)
                    front = max(entry[2] for entry in covered)
                    start = None
                    for lead in (.085, .060, .045):
                        candidate_start = rear - lead
                        if forward_of_car > candidate_start:
                            candidate_start = max(candidate_start, min(forward_of_car, rear - BRUSH_REACH))
                        candidate_entry = world(candidate_start, lane, yaw)
                        if min(self.wall_distances((*candidate_entry, yaw), COLLECT_WALL_SCALE,
                                                   rear_scale=COLLECT_REAR_SCALE)) >= -1e-9:
                            start = candidate_start
                            entry = candidate_entry
                            break
                    if start is None:
                        continue
                    # 终点只需越过最前红块约 13 cm，让最后一块穿过前方单向挡板进入车底即可；
                    # 贴墙单块允许收尾在合法墙距内，避免为了凑固定余量被迫多转 90°。
                    finish = None
                    for past in (COLLECT_PASS_PAST, .10, .07, .04, .015, 0.):
                        candidate_finish = front + past
                        if candidate_finish < start + .035:
                            continue
                        candidate_end = world(candidate_finish, lane, yaw)
                        if not self.wall_violation((*candidate_end, yaw), scale=COLLECT_WALL_SCALE):
                            finish = candidate_finish
                            exit_point = candidate_end
                            break
                    if finish is None:
                        continue
                    benefit = 0.
                    for b, _, _, offset, hl, overlap in covered:
                        clearance = wheel_clearance(offset, hl)
                        centered = max(0., 1. - ((offset - WHEEL_GAP_CENTER) / .050) ** 2)
                        grip = clamp((clearance + .008) / .018, 0., 1.)
                        benefit += weight(b) * (.15 * overlap ** 2 + centered * grip)
                    key = ('collect', key_yaw, round(lane / .065))
                    if now - self.failures.get(key, -math.inf) < self.lane_memory(key):
                        continue
                    entry_dist = math.dist(self.pose[:2], entry)
                    if entry_dist > .15:
                        travel_yaw = math.atan2(entry[1] - self.pose[1], entry[0] - self.pose[0])
                        turn_angle = abs(wrap(travel_yaw - self.pose[2])) + abs(wrap(yaw - travel_yaw))
                    else:
                        turn_angle = abs(wrap(yaw - self.pose[2]))
                    turn_cost = .24 * turn_angle
                    cost = 1.15 * entry_dist + .12 * (finish - start) + turn_cost
                    wheel_overlap = sum(
                        max(0., min(high_w, left - lane + hl) - max(low_w, left - lane - hl)) / (2 * hl)
                        for forward, left, hf, hl in scene_blocks
                        if start - .144 - hf <= forward <= finish + .015 + hf
                        for low_w, high_w in WHEEL_SWEEP)
                    target_set = {(b.x, b.y) for b, *_ in covered}
                    entry_crowding = sum(
                        1 for b in self.blocks
                        if (b.x, b.y) not in target_set and math.dist((b.x, b.y), entry) < .15)
                    score = benefit / (1 + .25 * wheel_overlap + .35 * entry_crowding) / (1 + cost)
                    if row_span is not None and row_span[1] - row_span[0] >= .25:
                        row_min, row_max = row_span
                        from_left = entry[0] <= row_min + .02 and math.cos(yaw) > .5
                        from_right = entry[0] >= row_max - .02 and math.cos(yaw) < -.5
                        if from_left or from_right:
                            score *= 1.65
                        elif row_min + .08 < entry[0] < row_max - .08 and abs(entry[1] - gy) < .14:
                            score *= .65
                    if key == self.last_key:
                        score *= 1.15
                    targets = tuple((b.x, b.y) for b, *_ in covered)
                    yield (score, -cost), len(covered), key, entry, exit_point, yaw, targets

    def plan_collect(self, now, focus_groups, obstacles, deadline, *, row_spans=None,
                     lane_pools=None, tiers=None):
        tiered = {}
        for group in focus_groups:
            tier = tiers.get(id(group), 0) if tiers else 0
            tiered.setdefault(tier, []).append(group)
        for tier in sorted(tiered, reverse=True):
            seen = set()
            best = None
            for group in tiered[tier]:
                if time.monotonic() >= deadline:
                    break
                row_span = row_spans.get(id(group)) if row_spans else None
                lane_pool = lane_pools.get(id(group)) if lane_pools else None
                options = sorted(self.collect_candidates(group, now, row_span=row_span, lane_pool=lane_pool),
                                 reverse=True)
                for (cand_score, neg_cost), count, key, start, end, yaw, targets in options:
                    if time.monotonic() >= deadline:
                        break
                    sig = (key, targets)
                    if sig in seen:
                        continue
                    seen.add(sig)
                    # 初筛按直线估算，到这里用可执行路径替换估算。直线距离和净转角给出代价下界。
                    value = cand_score * (1. - neg_cost)
                    scoop_cost = .12 * math.dist(start, end)
                    lower_bound = scoop_cost + .24 * abs(wrap(yaw - self.pose[2]))
                    entry_distance = math.dist(self.pose[:2], start)
                    if entry_distance > WAYPOINT_TOLERANCE:
                        lower_bound += 1.15 * entry_distance
                    if best is not None and round(value / (1. + lower_bound), 4) < best[0][0]:
                        continue
                    if obstacles and not self.push_clear(start, end, yaw, obstacles):
                        continue
                    legs = self.approach_legs(start, yaw, obstacles, deadline)
                    if legs is None:
                        continue
                    if yaw == NORTH and legs and (legs[-1].edge or legs[-1].wall_lane is not None):
                        end = (legs[-1].point[0], end[1])
                    cost = scoop_cost
                    prev, heading = self.pose[:2], self.pose[2]
                    for leg in legs:
                        cost += 1.15 * math.dist(prev, leg.point) + .24 * abs(wrap(leg.yaw - heading))
                        if leg.mode == 'turn':
                            cost += .10
                        prev, heading = leg.point, leg.yaw
                    cost += .24 * abs(wrap(yaw - heading))
                    effective = value / (1. + cost)
                    route = Route((*legs, Leg(end, yaw, 'scoop', collects=True)), key, 0,
                                  tuple((b.x, b.y) for b in group), count, targets)
                    rank = (round(effective, 4), cand_score, neg_cost)
                    if best is None or rank > best[0]:
                        best = (rank, route)
            if best is not None:
                return best[1]
        return None

    def plan_park(self, now, obstacles, deadline):
        """开往对方半区安全位置停靠，使车底储存腔里的红块投影全部落入对方半区。"""
        start = self.pose[:2]
        if self.in_opponent_half():
            return None
        goals = []
        if abs(start[0]) <= .52 and not self.wall_violation((start[0], OPPONENT_PARK_Y, NORTH)):
            goals.append((start[0], OPPONENT_PARK_Y))
        for candidate in (
            (clamp(start[0], -.38, .38), OPPONENT_PARK_Y),
            (0., OPPONENT_PARK_Y),
            (-.28, OPPONENT_PARK_Y),
            (.28, OPPONENT_PARK_Y),
            (clamp(start[0], -.38, .38), OPPONENT_PARK_MIN_Y + .05),
        ):
            if candidate not in goals:
                goals.append(candidate)
        for obs in (obstacles, ()) if obstacles else ((),):
            for goal in goals:
                if time.monotonic() >= deadline:
                    break
                for points in ((start, goal), (start, (start[0], goal[1]), goal), (start, (goal[0], start[1]), goal)):
                    legs = self.path_legs(points, NORTH, obs, start)
                    if legs is None or not legs:
                        continue
                    final_legs = (*legs[:-1], replace(legs[-1], mode='park'))
                    key = ('park', round(goal[0] / .10), round(goal[1] / .10))
                    return Route(final_legs, key, 0, (), 0.)
                if obs:
                    budget = min(.02, max(0., deadline - time.monotonic()))
                    if budget > 0.:
                        path = plan_path(start, goal, obs, budget=budget)
                        if path:
                            legs = self.path_legs((start, *path), NORTH, obs, start)
                            if legs:
                                final_legs = (*legs[:-1], replace(legs[-1], mode='park'))
                                key = ('park', round(goal[0] / .10), round(goal[1] / .10))
                                return Route(final_legs, key, 0, (), 0.)
        if self.endgame(now):
            for goal in ((clamp(start[0], -.45, .45), OPPONENT_PARK_Y), (0., OPPONENT_PARK_Y)):
                legs = self.path_legs((start, goal), NORTH, (), start, align_forward=True)
                if legs:
                    final_legs = (*legs[:-1], replace(legs[-1], mode='park'))
                    key = ('park', round(goal[0] / .10), round(goal[1] / .10))
                    return Route(final_legs, key, 0, (), 0.)
        return None

    def delivery_due(self):
        return (self.stage == 'clusters' and self.start_stage == 'collect'
                and not self.delivery_done and self.estimated_cargo_count >= COLLECT_TARGET
                and self.pose[1] > 0. and not self.delivering())

    def plan_delivery(self, now, obstacles):
        """满载已越线，先沿当前纵向车道送到底墙，避免为擦边块折回己方。"""
        key = ('delivery',)
        if not self.delivery_due() or now - self.failures.get(key, -math.inf) < self.lane_memory(key):
            return None
        x, y, yaw = self.pose
        if (self.wall_violation((x, y, NORTH))
                or not self.turn_clear((x, y), yaw, NORTH, obstacles)):
            return None
        end = (x, self.opponent_wall_y(x) - self.seam_bias - PUSH_TAG_MARGIN)
        back = self.unload_point(end, NORTH)
        if back is None or not self.push_clear((x, y), end, NORTH, obstacles):
            return None
        legs = [] if abs(wrap(NORTH - yaw)) < TURN_TOLERANCE else [Leg((x, y), NORTH, 'turn')]
        legs.extend((Leg(end, NORTH, 'push'), Leg(back, NORTH, 'retreat')))
        return Route(tuple(legs), key, 0, (), 0, uses_cargo=True)

    def plan(self, now):
        obstacles = self.forecast_obstacles()
        started = time.monotonic()
        if self.stage == 'park':
            return self.plan_park(now, obstacles, started + .16)
        pending = self.route_targets()
        if not pending:
            if self.delivery_due():
                return self.plan_delivery(now, obstacles)
            if self.stage == 'opening' and self.carrying:
                return self.opening_forward(now, obstacles)
            return None
        focus_groups = [pending]
        if self.stage in ('collect', 'clusters'):
            # 己方优先，两侧分组以免跨线近邻混成同一团。
            groups = [group for own in (True, False)
                      for group in clusters([b for b in pending if b.own == own])]
        if self.stage == 'collect':
            locked = not self.focus_expired(now)
            # 先收红块密度大的区域；同级内区优先于零散贴墙块，且从同一排两端外侧切入顺扫。
            def is_wall_block(block):
                return abs(block.x) >= COLLECT_WALL_LIMIT or abs(block.y + self.seam_bias) >= COLLECT_WALL_LIMIT

            groups = [group for wall_flag in (False, True) for own in (True, False)
                      for group in clusters([b for b in pending if b.own == own and is_wall_block(b) == wall_flag])]
            tier_groups = {}
            for g in groups:
                key_tier = (is_wall_block(g[0]), g[0].own)
                tier_groups.setdefault(key_tier, []).append(g)
            tier_span = {
                k: (min(b.x for g in gs for b in g), max(b.x for g in gs for b in g))
                for k, gs in tier_groups.items()
            }
            row_spans = {id(g): tier_span[(is_wall_block(g[0]), g[0].own)] for g in groups}

            def is_end(group):
                key_tier = (is_wall_block(group[0]), group[0].own)
                if len(tier_groups[key_tier]) <= 1:
                    return True
                min_x, max_x = tier_span[key_tier]
                g_min, g_max = min(b.x for b in group), max(b.x for b in group)
                return g_min <= min_x + .08 or g_max >= max_x - .08

            def group_area_density(group):
                cx = sum(b.x for b in group) / len(group)
                cy = sum(b.y for b in group) / len(group)
                return sum(block_pieces(b) for b in pending if math.hypot(b.x - cx, b.y - cy) <= .24)

            def group_tier(group):
                wall_flag = is_wall_block(group[0])
                pieces = sum(block_pieces(b) for b in group)
                area_density = group_area_density(group)
                if group[0].own:
                    return 3 if (not wall_flag or pieces >= 3) else 1
                return 2 if (not wall_flag or area_density >= 3) else 0

            def collect_group_score(group):
                wall_flag = is_wall_block(group[0])
                pieces = sum(block_pieces(b) for b in group)
                area_density = group_area_density(group)
                gy = sum(b.y for b in group) / len(group)
                density_factor = 1. + .35 * max(0, area_density - 1)
                own_factor = 1.45 if group[0].own else 1.0
                wall_factor = .55 if (wall_flag and pieces <= 2 and area_density <= 2) else 1.0
                end_factor = 1.25 if (not wall_flag and is_end(group)) else 1.0
                same_row_factor = 1.25 if (not wall_flag and abs(gy - self.pose[1]) <= .14) else 1.0
                lock_factor = 1.15 if (locked and self.focus_matches(group)) else 1.0
                base = (cluster_priority(group) * density_factor * own_factor
                        * wall_factor * end_factor * same_row_factor * lock_factor)
                return (group_tier(group), base / (1. + 1.8 * travel_cost(self.pose, group)),
                        group[0].own, -travel_cost(self.pose, group))

            tiers = {id(g): group_tier(g) for g in groups}
            lane_pools = {
                id(g): ([b for b in pending if b.own == g[0].own and not is_wall_block(b)]
                        if not is_wall_block(g[0]) else
                        [b for b in pending if b.own == g[0].own])
                for g in groups
            }
            focus_groups = sorted(groups, key=collect_group_score, reverse=True)
            if obstacles:
                route = self.plan_collect(now, focus_groups, obstacles, started + .14,
                                          row_spans=row_spans, lane_pools=lane_pools, tiers=tiers)
                if route is not None:
                    return route
            route = self.plan_collect(now, focus_groups, [], started + .28,
                                      row_spans=row_spans, lane_pools=lane_pools, tiers=tiers)
            if route is not None:
                return route
            if all(is_wall_block(b) for b in pending):
                for obs in (obstacles, ()) if obstacles else ((),):
                    route = self.plan_route(now, focus_groups, obs, started + .36)
                    if route is not None:
                        return route
            return self.plan_reposition(now, focus_groups[0], obstacles)
        if self.stage == 'clusters':
            # 团的选择要带滞回：一旦锁定了一团，下一轮还应优先它，否则
            # 「A 失败 → 失败记忆封住 A 的车道 → 改推 B → 3 s 后 A 解封 → 又回 A」
            # 会让车在两个端头之间来回跑。锁定在选中路线时就写入（见
            # raw_command），失败后仍保留；只有超时或连续失败到上限才放手。
            locked = not self.focus_expired(now)
            focus_groups = sorted(groups, key=lambda group: (
                group[0].own,
                locked and self.focus_matches(group),
                cluster_priority(group) / (1 + travel_cost(self.pose, group)),
                cluster_priority(group)), reverse=True)
        route = self.plan_route(now, focus_groups, obstacles, started + (.14 if obstacles else .28))
        if self.delivery_due() and (route is None or not route.count):
            route = self.plan_delivery(now, obstacles) or route
        if route is None and obstacles:
            route = self.plan_route(now, focus_groups, [], started + .28)
        if route is not None or self.stage != 'clusters':
            return route
        if obstacles:
            reposition = self.plan_reposition(now, focus_groups[0], obstacles)
            if reposition is not None:
                return reposition
        # 横向兜底：推不过中线时不必绕到固定的角上，从就近一侧沿横排推也行。
        # 只在本阶段的正规路线完全规划不出来时使用，成功率优先于收益。
        route = self.plan_route(now, focus_groups, [], started + .40, lateral=True)
        if route is not None:
            return route
        return self.plan_reposition(now, focus_groups[0], obstacles)

    def plan_reposition(self, now, group, obstacles):
        """Change approach when the current position cannot start any push."""
        if self.reposition_count >= REPOSITION_LIMIT and any(
                math.dist((block.x, block.y), point) < .085
                for block in group for point in self.reposition_focus):
            return None
        x, y, yaw = self.pose
        start = (x, y)
        target = min(group, key=lambda block: math.dist(start, (block.x, block.y)))
        approach = (clamp(target.x, -.39, .39), clamp(target.y - .14, -.36, .36))
        goals = {(clamp(x + dx, -.39, .39), clamp(y + dy, -.36, .36))
                 for dx in (-.18, 0., .18) for dy in (-.18, 0., .18) if dx or dy}
        choices = []
        for point in goals:
            key = ('reposition', round(point[0] / .09), round(point[1] / .09))
            if math.dist(start, point) < .09 or now - self.failures.get(key, -math.inf) < REPOSITION_RETRY_S:
                continue
            if self.transit_clear(start, point, yaw, (), allow_exit=True):
                clear = self.transit_clear(start, point, yaw, obstacles, allow_exit=True)
                choices.append((not clear, math.dist(point, approach), point, key))
        if not choices:
            # 靠墙时所有向中央的横移都可能压块，先沿纵轴离开夹缝。
            for distance in (.14, -.14):
                dx, dy = world(distance, 0., yaw)
                point = (x + dx, y + dy)
                key = ('reposition', round(point[0] / .09), round(point[1] / .09))
                if (now - self.failures.get(key, -math.inf) >= REPOSITION_RETRY_S
                        and self.transit_clear(start, point, yaw, obstacles, allow_exit=True)):
                    choices.append((False, math.dist(point, approach), point, key))
        if not choices or min(choices)[0]:
            focus = tuple((block.x, block.y) for block in group)
            for obs in (obstacles, ()) if obstacles else ((),):
                if choices and not obs:
                    break
                for point in sorted(goals, key=lambda p: math.dist(p, approach)):
                    key = ('reposition', round(point[0] / .09), round(point[1] / .09))
                    if math.dist(start, point) < .09 or now - self.failures.get(key, -math.inf) < REPOSITION_RETRY_S:
                        continue
                    legs = self.path_legs((start, point), yaw, obs, start, align_forward=True)
                    if legs:
                        final_legs = (*legs[:-1], replace(legs[-1], mode='reposition'))
                        return Route(final_legs, key, 0, focus, 0.)
        if not choices:
            return None
        _, _, point, key = min(choices)
        focus = tuple((block.x, block.y) for block in group)
        return Route((Leg(point, yaw, 'reposition'),), key, 0, focus, 0.)

    def plan_route(self, now, focus_groups, obstacles, deadline, *, lateral=False):
        if self.stage == 'opening':
            route = self.opening_forward(now, obstacles)
            if route is not None:
                return route
        compare_clusters = self.stage == 'clusters' and not lateral
        tiered_groups = [focus_groups]
        if compare_clusters:
            tiered_groups = [
                [g for g in focus_groups if g[0].own == own_flag]
                for own_flag in (True, False)
            ]
        for tier_list in tiered_groups:
            if not tier_list:
                continue
            best_cluster = None
            for group in tier_list:
                if self.stage == 'opening':
                    headings = ((0., 1), (math.pi, -1))
                    if self.opening_wall_followup is not None:
                        side, _ = self.opening_wall_followup
                        headings = ((0. if side > 0 else math.pi, side),)
                elif self.stage == 'wall':
                    headings = ((NORTH, self.wall),) if self.wall else ((NORTH, -1), (NORTH, 1))
                elif lateral:
                    if not group[0].own:
                        continue
                    # 与 opening 同一套横推几何：沿红块所在横排朝一侧墙推过去，
                    # 车道仍限制在己方半区（world(0, lane, yaw)[1] <= -.025）。
                    headings = ((0., -1), (math.pi, 1))
                else:
                    headings = ((NORTH, 0),)
                    if compare_clusters and all(abs(b.x) < EDGE_PUSH_X for b in group):
                        gx = sum(b.x for b in group) / len(group)
                        gy = sum(b.y for b in group) / len(group)
                        aim = math.atan2(gy - self.pose[1], gx - self.pose[0])
                        if math.hypot(gx - self.pose[0], gy - self.pose[1]) >= .08 and .08 <= abs(wrap(aim - NORTH)) <= .32:
                            headings = ((NORTH, 0), (aim, 0))
                options = [entry for yaw, wall in headings for entry in self.push_candidates(group, yaw, now, wall=wall)]
                if self.stage == 'opening' and options:
                    best_coverage = max(option[1] for option in options)
                    # A comparable pass from the near side avoids a full-width detour.
                    options.sort(key=lambda option: (option[1] >= best_coverage - GROUP_MISS_LIMIT,
                                                     -abs(self.pose[0] - math.copysign(OPENING_SIDE_X, option[3][0])),
                                                     option[0]), reverse=True)
                else:
                    options.sort(reverse=True)
                for (cand_score, neg_cost), centered_count, key, start, end, yaw, wall, targets in options:
                    if time.monotonic() >= deadline:
                        return best_cluster[1] if best_cluster is not None else None
                    if obstacles and not self.push_clear(start, end, yaw, obstacles):
                        continue
                    approach_obstacles = obstacles
                    if compare_clusters:
                        # 南下进场时不能把待推块当成顺路收集。仅在进场阶段保护该组，
                        # 即使动态障碍绕行失败重试也保留，北推时恢复正常接触。
                        protected = [b for b in group if (b.x, b.y) in targets
                                     and local(self.pose[0] - b.x, self.pose[1] - b.y, yaw)[0]
                                     > BRUSH_REACH - b.hy]
                        if protected:
                            approach_obstacles = [*obstacles, *protected]
                    legs = self.approach_legs(start, yaw, approach_obstacles, deadline)
                    if legs is None:
                        continue
                    if yaw == NORTH and legs and (legs[-1].edge or legs[-1].wall_lane is not None):
                        push_x = legs[-1].point[0]
                        end = (push_x, self.opponent_wall_y(push_x) - self.seam_bias - PUSH_TAG_MARGIN)
                    approach_travel = 0.
                    approach_turns = 0
                    approach_transits = 0
                    prev = self.pose[:2]
                    for leg in legs:
                        if leg.mode == 'turn':
                            approach_turns += 1
                        else:
                            approach_transits += 1
                            approach_travel += math.dist(prev, leg.point)
                            prev = leg.point
                    legs.append(Leg(end, yaw, 'push'))
                    # 推送后的卸货后退：沿推送航向倒车，把车底腔里的物块退到车体前面。
                    # 边界占掉一部分时按 `unload_point()` 缩短；退不了就不加这一段。
                    back = self.unload_point(end, yaw)
                    if back is not None:
                        legs.append(Leg(back, yaw, 'retreat'))
                    route = Route(tuple(legs), key, wall, tuple((b.x, b.y) for b in group), centered_count, targets)
                    if not compare_clusters:
                        return route
                    focus_bonus = 1.25 if (not self.focus_expired(now) and self.focus_matches(group)) else 1.0
                    group_value = (max(cand_score, .55 * len(targets))
                                   if (centered_count > 0 or cand_score >= .25) else cand_score)
                    effective = (group_value * focus_bonus
                                 / (1. + .28 * approach_travel + .08 * approach_turns + .05 * max(0, approach_transits - 1)))
                    rank = (round(effective, 4), cand_score, neg_cost)
                    if best_cluster is None or rank > best_cluster[0]:
                        best_cluster = (rank, route)
                    break
            if best_cluster is not None:
                return best_cluster[1]
        return None

    def start_search(self, now):
        snapshot = copy(self)
        snapshot.failures = self.failures.copy()
        snapshot.failure_hits = self.failure_hits.copy()
        self.planning_token += 1
        token = self.planning_token
        self.planning_result = None
        self.job_started = now
        self.phase = self.stage + '_planning'

        def search():
            route = snapshot.plan(now)
            if self.planning_token == token:
                self.planning_result = (route,)

        threading.Thread(target=search, daemon=True).start()

    def finish(self, now, reason, *, failed=False, blame_lane=True, advance=True):
        """结束当前路线，在下一张新画面上决定是否继续。"""
        if self.route is not None:
            if failed or self.route.legs[-1].mode == 'reposition':
                self.failures[self.route.key] = now
                self.failure_hits[self.route.key] = self.failure_hits.get(self.route.key, 0) + 1
                # 目标团在失败后仍然保留，但累计失败到上限就放手，避免死守一团。
                # 计时在这里续期：一条路线可能跑十几秒，若只在选中时计时，
                # 结束时锁早就过期，下一次规划又能自由换团——跳变就是这么来的。
                # 问题不在车道本身（车头偏了、贴墙转不过去）时不封车道：
                # 一封，规划器下一轮就必然换一条，看起来就是「走完一个点又换路线」。
                if not blame_lane:
                    self.failures.pop(self.route.key, None)
                    self.failure_hits.pop(self.route.key, None)
                self.focus_retries += 1
                if self.focus_retries > FOCUS_RETRY_LIMIT:
                    self.focus = ()
                    self.focus_until = 0.
                    self.focus_retries = 0
                    # 连败到上限：连上一条车道的粘性也一并清掉，否则同一条车道
                    # 靠 15% 加分还会被选回来，形成「选定 → 停滞 → 再选定」。
                    self.last_key = None
                elif self.focus:
                    self.focus_until = now + FOCUS_LOCK_S
            else:
                self.stage_failures = 0
                if self.stage == 'opening':
                    self.wall = self.route.wall
                elif self.stage in ('collect', 'clusters'):
                    # 成功也锁一次，把计时续上；目标团位置以最新一帧为准。
                    self.focus = self.route.focus
                    self.focus_until = now + FOCUS_LOCK_S
                    self.focus_retries = 0
                    self.reposition_focus, self.reposition_count = (), 0
        if failed:
            # 规划不出路线同样算本阶段失败，不能因为 route 是 None 就漏计。
            self.stage_failures += 1
        leaving = self.stage
        advanced = False
        if not failed:
            if self.stage == 'park':
                if self.in_opponent_half():
                    self.stage = self.phase = 'standby'
                    self.event(now, '已停靠在对方半区待机，观察两侧红块')
            elif self.stage == 'collect':
                advanced = self.estimated_cargo_count >= COLLECT_TARGET
                if advanced:
                    self.stage = 'clusters'
                    self.stage_failures = 0
                    self.focus = ()
            else:
                advanced = advance and self._advance_stage(now)
        elif self.stage_failures >= STAGE_FAILURE_LIMIT:
            # 失败到上限只允许「跳过本阶段」；`done` 不是可跳过的阶段，
            # 否则连推不动三次就把没清完的 clusters 当成清完，停到 90 秒结束。
            advanced = self._advance_stage(now)
            self.stage_failures = 0 if advanced else STAGE_FAILURE_LIMIT
        self.remember_intake()
        self.route_misses = ()
        self.recovery_sample = None
        self.wall_probe = None
        self.waypoint_progress = None
        self.turn_progress = None
        self.turn_pulse_until = None
        self.turn_pulse_duty = ZERO
        self.opening_aligning = False
        self.intake_yaw = None
        self.unload_start = None
        self.route = None
        self.leg_index = 0
        if self.stage != 'standby':
            self.phase = 'done' if self.complete else 'observe'
        self.after_scene = self.scene_time
        # 最后一阶段反复失败时退一步再选，别以 0.18 s 的周期刷屏重试。
        self.retry_at = now + (.8 if failed and not advanced and self.stage in ('clusters', 'collect') else .18)
        self.blocked_since = None
        if advanced:
            self.event(now, f"{reason}（{leaving} → {self.stage}）")
        elif failed:
            self.event(now, f"{reason}（留在 {leaving} 阶段重试，"
                            f"连续失败 {self.stage_failures}/{STAGE_FAILURE_LIMIT}）")
        else:
            self.event(now, reason)

    def _advance_stage(self, now):
        """Advance the planned sweep stages; field clearance is verified separately."""
        try:
            index = STAGES.index(self.stage) + 1
        except ValueError:
            return False
        if index >= len(STAGES):
            return False          # 已在终态，没有下一阶段
        self.stage = STAGES[index]
        self.opening_wall_followup = None
        return True

    def endgame(self, now):
        margin = ENDGAME_PARK_S
        if (self.obstacles and self.pose is not None and not self.in_opponent_half()
                and self.estimated_cargo_count >= 5):
            margin += ENDGAME_OBSTACLE_MARGIN_S
        return (math.isfinite(self.duration) and self.start_time is not None
                and self.duration - (now - self.start_time) <= margin)

    def watch_targets(self, now):
        # 只有新画面的真实检测能唤醒待机，短时跟踪缓存不参与投票。
        visible = any(self.actionable(block) for block in self.observed_blocks)
        last, stamp, count = self.field_vote
        if self.scene_time > stamp:
            count = count + 1 if last == visible and self.scene_time - stamp <= .35 else 1
            self.field_vote = (visible, self.scene_time, count)
        if self.stage == 'standby' and visible and count >= 2 and not self.endgame(now):
            collecting = self.start_stage == 'collect' and self.estimated_cargo_count < COLLECT_TARGET
            self.stage, self.phase = ('collect' if collecting else 'clusters'), 'observe'
            self.event(now, '连续画面确认有可处理红块，重新选路')
        elif self.stage in ('collect', 'clusters') and not visible and count >= 3:
            if self.pose is not None and not self.in_opponent_half():
                self.stage, self.phase = 'park', 'observe'
                self.field_vote = (None, -math.inf, 0)
                self.after_scene = -math.inf
                self.retry_at = now
                self.event(now, '连续画面未见可处理红块，开往对方半区停靠')
            else:
                self.stage = self.phase = 'standby'
                self.event(now, '连续画面未见可处理红块，已在对方半区停车待机')

    def abort(self, now, reason, *, blame_lane=True):
        """丢弃当前路线。

        `blame_lane=False` 用于「问题不在车道本身」的中断：车头偏了、贴墙转不过去、
        暂停恢复等。这类失败如果也去封车道，规划器下一轮就必然换一条车道，
        实机上看起来就是「走完一个点又换一条路线」。只有「这条车道确实推不动 /
        确实被挡住」才该封它。
        """
        self.finish(now, reason, failed=True, blame_lane=blame_lane)

    def drop_route(self, now, reason='暂停后按新画面重新规划'):
        """放弃当前路线，但保留清扫阶段与已学到的进度。

        暂停（画面抖动、链路断开）不该把 opening → wall → clusters 的进度、
        失败记忆和已选定的墙/群目标一起清掉：那会让恢复后的车重做一遍已经
        完成的横推。这里只丢弃运动计划，规划器会在恢复后的新画面上重新选路。
        """
        self.planning_token += 1        # 让还在跑的后台规划结果作废
        self.planning_result = None
        self.planning_job = None
        self.job_started = None
        self.remember_intake()
        self.route_misses = ()
        self.recovery_sample = None
        self.wall_probe = None
        self.waypoint_progress = None
        self.turn_progress = None
        self.turn_pulse_until = None
        self.turn_pulse_duty = ZERO
        self.opening_aligning = False
        self.intake_yaw = None
        self.unload_start = None
        self.route = None
        self.leg_index = 0
        self.blocked_since = None
        self.short_motion = False
        self.row_front_contact = False
        self.progress_pose, self.progress_time = self.pose, now
        self.field_vote = (None, -math.inf, 0)
        # 恢复后必须等一张比暂停时更新的画面再规划。
        self.after_scene = self.scene_time
        self.phase = 'observe'
        self.event(now, reason)

    def safe(self, cmd, now, escape_push=False, *, horizon=MOTION_HORIZON_S):
        # 平移通过 Tag 中心检查场地。转向另外检查规划轮廓的角点。
        if not super().safe(cmd, now, escape_push=escape_push, check_obstacles=False,
                            check_blocks=False, horizon=horizon, check_bounds=False):
            return False
        if not any(cmd):
            return True
        # 车底储存腔没有挡板：场地中间垂直分界线倒车会把物块倒出来。
        if self.reverse_unsafe(cmd):
            return False
        x, y, yaw = self.pose
        vx, vy, wz = cmd
        leg = (self.route.legs[self.leg_index]
               if self.route is not None and self.leg_index < len(self.route.legs) else None)
        if (leg is not None and math.hypot(vx, vy) > .02
                and (self.needs_opening_alignment(leg) or self.turn_pulse_until is not None)):
            return False
        dx, dy = world(vx, vy, yaw)
        wall_push_hug = (leg is not None and leg.mode == 'push' and leg.wall_lane is not None
                         and vx > 0. and abs(vx) > abs(vy))
        scoop_center = (leg is not None and leg.mode == 'scoop' and vx > 0.
                        and abs(vx) > abs(vy) and abs(vy) <= .10)
        edge = leg.edge if leg is not None and self.stage != 'opening' else 0
        if (vy and not wall_push_hug and not scoop_center
                and self.side_blocked((x, y), (x + dx * horizon, y + dy * horizon), yaw, edge=edge)):
            return False
        pivot = math.hypot(vx, vy) < .02 and abs(wz) > .12
        aligning_pivot = (pivot and self.stage != 'opening' and leg is not None
                          and wz * wrap(leg.yaw - yaw) > 0.)
        scale = 0. if aligning_pivot else (WALL_PLAN_SCALE if pivot else 0.)
        allowance = TURN_SWEEP_TOLERANCE if pivot else 0.
        previous = self.wall_distances(self.pose, scale)
        if pivot and min(previous) < -allowance:
            return False
        if pivot:
            # 转向的预测范围收到「还没转完的那点角度」以内。否则 0.25 s ×
            # 2.79 rad/s = 40° 的扫掠会把转到位之后的姿态也算成越界：贴墙时
            # 第一帧就被拦下，一局里反复回到「预测净空不足」。
            if (leg is not None and (leg.mode == 'turn' or self.opening_aligning)
                    and self.recovery_sample is None):
                remaining = abs(wrap(leg.yaw - yaw))
                if remaining > 0:
                    horizon = min(horizon, max(.06, remaining / abs(wz)))
        for t in (horizon / 3, 2 * horizon / 3, horizon):
            pose = (x + dx * t, y + dy * t, yaw + wz * t)
            if any(after < min(0., before) - allowance - 1e-9 for before, after in zip(
                    previous, self.wall_distances(pose, scale))):
                return False
        return True

    def push_travel(self, leg):
        """这条推送段已经往前走了多远（沿推送航向）。"""
        if self.push_start is None:
            return 0.
        return local(self.pose[0] - self.push_start[0],
                     self.pose[1] - self.push_start[1], leg.yaw)[0]

    def group_passed(self, leg):
        return (len(self.route.targets) > GROUP_MISS_LIMIT and self.push_had_contact
                and self.push_travel(leg) > .10
                and all(local(x - self.pose[0], y - self.pose[1], leg.yaw)[0] <= BRUSH_REACH
                        for x, y in self.route.targets))

    def missed_group_blocks(self, leg):
        if not self.group_passed(leg):
            return ()
        trailing = [block for block in self.observed_blocks
                    if local(block.x - self.pose[0], block.y - self.pose[1], leg.yaw)[0] < -.035]
        remaining = list(self.route.targets)
        missed = []
        for block in trailing:
            if not remaining:
                break
            point = (block.x, block.y)
            closest = min(remaining, key=lambda target: math.dist(point, target))
            if math.dist(point, closest) <= .065:
                remaining.remove(closest)
                missed.append(block)
        return tuple(missed)

    def finish_sweep(self, now, reason):
        missed = len(self.route_misses)
        if missed > GROUP_MISS_LIMIT:
            self.finish(now, f'归拢后仍有 {missed} 块遗漏，按新位置重规划', failed=True, blame_lane=False)
            return
        if missed:
            if self.stage != 'opening':
                self.deferred_blocks += tuple((block.x, block.y) for block in self.route_misses if block.own)
            reason = f'归拢完成，暂留 {missed} 块漏块，继续下一趟'
        if self.stage == 'opening' and self.opening_wall_followup is None and self.route.wall:
            push = next((leg for leg in self.route.legs if leg.mode == 'push'), None)
            if push is not None:
                side, lane = -self.route.wall, push.point[1]
                # A block behind the entry cannot be collected in the first push direction.
                if any(self.at_opening_edge(block, side, lane)
                       and all(math.dist((block.x, block.y), target) > .035 for target in self.route.targets)
                       for block in self.observed_blocks):
                    self.opening_wall_followup = (side, lane)
                    self.finish(now, '开局起点一侧仍有墙边红块，补推一次', advance=False)
                    return
        self.finish(now, reason)

    def next_push_index(self):
        """当前段之后、最近的推送段下标；没有推送段则返回 None。

        实际路线常是 `transit → turn → push`，中间夹一个原地转向。判断
        「这一段是不是通往推送的进场段」不能只看下一段，必须往后找。
        """
        if self.route is None:
            return None
        for index in range(self.leg_index + 1, len(self.route.legs)):
            if self.route.legs[index].mode == 'push':
                return index
        return None

    def waypoint_crossing(self, delta, tolerance):
        """Hold on the first observed crossing and confirm with the next camera frame."""
        progress = self.waypoint_progress
        point = self.pose[:2]
        if progress is None or self.scene_time - progress.stamp > .35:
            self.waypoint_progress = WaypointProgress(self.scene_time, point)
            return None
        if self.scene_time <= progress.stamp:
            return False if progress.crossing_direction is not None else None
        # The mecanum controller can switch its primary axis near a waypoint.
        # Use the measured motion of the crossing, including lateral travel.
        corridor = max(tolerance, WAYPOINT_TOLERANCE)
        self.waypoint_progress = WaypointProgress(self.scene_time, point)
        if progress.crossing_direction is not None:
            remaining, sideways = local(*delta, progress.crossing_direction)
            return True if abs(sideways) <= corridor and -WAYPOINT_OVERSHOOT <= remaining <= .003 else None
        dx, dy = (point[0] - progress.point[0], point[1] - progress.point[1])
        travel = math.hypot(dx, dy)
        if travel < .005:
            return None
        direction = math.atan2(dy, dx)
        remaining, sideways = local(*delta, direction)
        if abs(sideways) <= corridor and max(-travel, -WAYPOINT_OVERSHOOT) < remaining <= 0.:
            self.waypoint_progress = WaypointProgress(self.scene_time, point, direction)
            return False
        return None

    def can_continue_after_waypoint(self, push_entry):
        next_index = self.leg_index + 1
        if next_index >= len(self.route.legs):
            return True
        following = self.route.legs[next_index]
        if following.mode == 'turn' and not self.turn_clear(self.pose[:2], self.pose[2], following.yaw, ()):
            return False
        if following.mode in ('transit', 'reposition', 'retreat'):
            return self.transit_clear(self.pose[:2], following.point, following.yaw, (), allow_exit=True)
        return (push_entry is None or self.opening_cargo()
                or self.blocks_in_front(self.route.legs[push_entry], ahead_only=True))

    def turn_crossing(self, error):
        """Hold a small angular overshoot for confirmation, ignoring wrap at ±π."""
        previous = self.turn_progress
        if previous is not None and previous[0] == self.scene_time:
            return False if previous[2] else None
        self.turn_progress = (self.scene_time, error, False)
        if previous is None or not 0. < self.scene_time - previous[0] <= .35:
            return None
        _, old_error, crossed = previous
        if crossed and old_error * error >= 0. and abs(error) <= TURN_OVERSHOOT:
            return True
        if old_error * error < 0. and abs(old_error) <= .45 and abs(error) <= TURN_OVERSHOOT:
            self.turn_progress = (self.scene_time, error, True)
            return False
        return None

    def edge_correction(self, leg, error, now):
        """贴墙纠偏只发一段有截止时间的慢转。停稳后的画面才能触发下一次纠偏。"""
        if not self.turn_clear(self.pose[:2], self.pose[2], leg.yaw, self.forecast_obstacles(),
                               tolerance=TURN_SWEEP_TOLERANCE * 3.):
            self.abort(now, '贴墙偏角受阻，停车后重新规划')
            return ZERO
        sign = 1 if error > 0 else -1
        self.edge_turn_cutoff = now + WALL_PULSE_S
        self.edge_turn = (leg, self.edge_turn_cutoff, sign)
        self.short_motion = True
        return (0, 0, sign * TURN_SLOW_DUTY)

    def wall_arrival(self, leg, tolerance, now):
        """Accept a stopped tag at a fence and drop the remaining outward error."""
        delta = (leg.point[0] - self.pose[0], leg.point[1] - self.pose[1])
        current, goal = self.wall_distances(self.pose), self.wall_distances((*leg.point, leg.yaw))
        candidates = [(abs(offset), axis, 2 * axis + (offset < 0.)) for axis, offset in enumerate(delta)]
        if leg.edge:
            candidates = [(abs(delta[0]), 0, int(leg.edge < 0))]
        settle_s = WALL_CONTACT_SETTLE_S
        for error, axis, face in sorted(candidates, reverse=True):
            if leg.edge:
                yaw_error = wrap(leg.yaw - self.pose[2])
                into_wall = leg.edge * yaw_error
                if into_wall >= EDGE_INTO_WALL_LIMIT - 1e-9 or abs(yaw_error) > EDGE_YAW_LIMIT:
                    continue
                gap_to_wall = self.side_gap(leg.edge)
                if gap_to_wall > .020 + 1e-9 or max(current[face], goal[face]) > WALL_CONTACT_DISTANCE:
                    continue
                if gap_to_wall > EDGE_CONTACT_DISTANCE + 1e-9 or max(current[face], goal[face]) > EDGE_CONTACT_DISTANCE:
                    settle_s = EDGE_STALL_SETTLE_S
                break
            if error > .006 and max(current[face], goal[face]) <= WALL_CONTACT_DISTANCE:
                break
        else:
            self.wall_probe = None
            return None

        coordinate = self.pose[axis]
        probe = self.wall_probe
        if leg.edge or math.hypot(*delta) >= tolerance:
            if (probe is None or probe[0] != face or abs(coordinate - probe[1]) > .006
                    or self.scene_time - probe[3] > .35):
                self.wall_probe = (face, coordinate, self.scene_time, self.scene_time)
                return None
            self.wall_probe = (*probe[:3], self.scene_time)
            if self.scene_time - probe[2] + 1e-9 < settle_s:
                return None

        # Continue along the same wall at the measured tag position. Stop rebasing
        # when the route leaves this lane, and keep later destinations as planned.
        legs = list(self.route.legs)
        outward = -1 if face % 2 else 1
        for index in range(self.leg_index, len(legs)):
            next_leg = legs[index]
            if (abs(next_leg.point[axis] - leg.point[axis]) > .025
                    and not (leg.edge and next_leg.wall_lane is not None)
                    and (not leg.edge or outward * (next_leg.point[axis] - coordinate) < 0.)):
                break
            point = list(next_leg.point)
            point[axis] = coordinate
            wall_lane = next_leg.wall_lane
            if self.stage != 'collect' and next_leg.mode in ('push', 'scoop') and wall_lane is None:
                heading = world(1., 0., next_leg.yaw)
                if abs(heading[axis]) < .20:
                    wall_lane = local(*next_leg.point, next_leg.yaw)[1]
            legs[index] = replace(next_leg, point=tuple(point), wall_lane=wall_lane, edge=0)
        self.route = replace(self.route, legs=tuple(legs))
        self.wall_probe = None
        self.event(now, '贴边方向已停，按 Tag 实测位置继续')
        return legs[self.leg_index]

    def blocks_in_front(self, leg, *, ahead_only=False, targets=None):
        c, s = abs(math.cos(leg.yaw)), abs(math.sin(leg.yaw))
        _, actual_lane = local(*self.pose[:2], leg.yaw)
        wall_offset = 0.
        if leg.wall_lane is not None:
            # 仅对已接触的一侧保留小量观测余量。收进车底的判定仍使用实际轮间净宽。
            _, rebased_lane = local(*leg.point, leg.yaw)
            outward = leg.wall_lane - rebased_lane
            outward_x, outward_y = world(0., outward, leg.yaw)
            axis = 0 if abs(outward_x) >= abs(outward_y) else 1
            face = 2 * axis + ((outward_x, outward_y)[axis] < 0.)
            if self.wall_distances(self.pose)[face] <= WALL_CONTACT_DISTANCE:
                wall_offset = outward
        for block in self.observed_blocks:
            forward, left = local(block.x - self.pose[0], block.y - self.pose[1], leg.yaw)
            half_length = c * block.hx + s * block.hy
            half_width = s * block.hx + c * block.hy
            minimum = half_length if ahead_only else -half_length
            if not minimum <= forward <= PUSH_LOOKAHEAD + half_length:
                continue
            if targets is not None and not any(
                    math.dist((block.x, block.y), target) <= BLOCK_FRAME_GATE for target in targets):
                continue
            reach = BRUSH_HALF + half_width
            if abs(left) <= reach:
                return True
            if (left * wall_offset > 0. and abs(left) <= reach + WALL_BLOCK_MARGIN
                    and abs(actual_lane + left - leg.wall_lane) <= reach):
                return True
        return False

    def scoop_target(self, leg, planned_left):
        """Return (forward, left) of the closest visible block along a scoop lane."""
        choices = []
        for block in self.observed_blocks:
            blk_f, blk_l = local(block.x - self.pose[0], block.y - self.pose[1], leg.yaw)
            if .020 <= blk_f <= .30 and abs(blk_l - planned_left) <= .055:
                choices.append((blk_f, blk_l))
        return min(choices) if choices else None

    def nearby_intake(self, leg):
        """Return the closest visible candidate in the planned intake strip."""
        c, s = abs(math.cos(leg.yaw)), abs(math.sin(leg.yaw))
        _, travel_lane = local(leg.point[0] - self.pose[0], leg.point[1] - self.pose[1], leg.yaw)
        choices = []
        for block in self.observed_blocks:
            dx, dy = block.x - self.pose[0], block.y - self.pose[1]
            forward, left = local(dx, dy, leg.yaw)
            width = s * block.hx + c * block.hy
            if (-.012 <= forward <= INTAKE_ALIGN_REACH and
                    wheel_clearance(left - travel_lane, width) >= CENTER_MARGIN):
                choices.append((forward, dx, dy, block))
        return min(choices, key=lambda choice: choice[0]) if choices else None

    def intake_command(self, now, leg, target):
        _, dx, dy, block = target
        yaw = self.pose[2]
        along, sideways = local(dx, dy, yaw)
        width = abs(math.sin(yaw)) * block.hx + abs(math.cos(yaw)) * block.hy
        if along >= -.012 and wheel_clearance(sideways, width) >= CENTER_MARGIN:
            self.short_motion = True
            return (MIN_WHEEL_PWM, 0, 0)
        if leg.wall_lane is not None or leg.mode == 'scoop':
            return None
        aim = math.atan2(dy, dx)
        aim_error = wrap(aim - yaw)
        limit = OPENING_HEADING_TOLERANCE if self.stage == 'opening' else INTAKE_MAX_HEADING_CHANGE
        if (along >= .025 and abs(wrap(aim - leg.yaw)) <= limit and abs(aim_error) > TURN_TOLERANCE
                and self.turn_clear(self.pose[:2], yaw, aim, self.forecast_obstacles())):
            self.intake_yaw = aim
            self.phase = self.stage + '_turn'
            return self.opening_turn_pulse(now, aim_error)
        # 红块仍在刷宽范围内时交由正常推送纠偏顺势收入，避免轻微偏位就整条路线重规划。
        if self.one_way_gate and along >= -.012 and abs(sideways) <= BRUSH_HALF:
            return None
        self.abort(now, '红块偏出轮间通道，停车后从正后方重新进场')
        return ZERO

    def pile_clearance(self, leg):
        # Only a visible train of blocks can provide evidence of pile-to-fence contact.
        front, lane = local(*self.pose[:2], leg.yaw)
        intervals = []
        c, s = abs(math.cos(leg.yaw)), abs(math.sin(leg.yaw))
        for block in self.observed_blocks:
            forward, left = local(block.x, block.y, leg.yaw)
            if abs(lane - left) < BRUSH_HALF and forward >= front:
                half_length = c * block.hx + s * block.hy
                intervals.append((forward - half_length, forward + half_length))
        reach = front + .075
        contact = None
        for low, high in sorted(intervals):
            # During opening, a loose block ahead does not prove the brush is in contact.
            gap_limit = .005 if contact is None and self.stage == 'opening' else .021
            if low > reach + gap_limit:
                break
            reach = max(reach, high)
            contact = high if contact is None else max(contact, high)
        if contact is None:
            return math.inf
        wall = FENCE_INNER
        if leg.yaw == NORTH:
            wall = self.opponent_wall_y(self.pose[0]) - self.seam_bias
        return wall - contact

    def retreat_from_contact(self, leg):
        """推送停稳后，把卸货后退的落点改成「从**实际**停下的位置往后退」。

        规划时的落点是按规划终点算的；实车常常在终点前几厘米就因物块顶到墙
        停下。卸货距离必须从真实位置算，否则要么退不够、要么退过头。
        """
        if self.leg_index + 1 == len(self.route.legs):
            return
        next_leg = self.route.legs[self.leg_index + 1]
        if next_leg.mode != 'retreat':
            return
        self.unload_start = self.pose[:2]
        goal = self.unload_point(self.pose[:2], leg.yaw)
        if goal is not None:
            legs = (*self.route.legs[:self.leg_index + 1], replace(next_leg, point=goal))
            self.route = replace(self.route, legs=legs)

    def step(self, now):
        self.short_motion = False
        self.wall_pulse = False
        self.edge_turn_cutoff = None
        if self.start_time is None:
            self.start_time = now
        if now - self.start_time >= self.duration:
            if self.phase != 'ended':
                self.phase = 'ended'
                limit = '限时' if math.isfinite(self.duration) else '手动结束'
                self.event(now, f'{limit}：禁止继续移动')
            return ZERO
        if (self.phase == 'ended' or self.complete or not self.valid or self.pose is None
                or now - self.scene_time > .35):
            return ZERO
        duty = self.raw_command(now)
        # 最后一道兜底：任何不合法的混控指令都在这里收成一条能发出去的。
        # `stream()` 会拒绝三轴和超限或四轮低于 60% 的指令，被拒的帧车一帧
        # 都不动，随后又停滞、又发同一条被拒指令——2026-12-01 07:18 那局
        # 320 次「指令被拒绝」、1152 次脱困就是这个死循环。
        duty = clamp_duty(duty)
        velocity = estimate_motion(duty)
        leg = (self.route.legs[self.leg_index]
               if self.route is not None and self.leg_index < len(self.route.legs) else None)
        wall_push_hug = (leg is not None and leg.mode == 'push' and leg.wall_lane is not None
                         and duty[0] > 0 and abs(duty[0]) > abs(duty[1]))
        scoop_center = (leg is not None and leg.mode == 'scoop' and duty[0] > 0
                        and abs(duty[0]) > abs(duty[1]) and abs(duty[1]) <= 12)
        edge = leg.edge if leg is not None and self.stage != 'opening' else 0
        if duty[1] and not wall_push_hug and not scoop_center:
            # 新帧可能出现规划时没有的块。以实际下发方向复查，不能靠缩短预测绕过。
            dx, dy = world(velocity[0] * SHORT_LEASE_S, velocity[1] * SHORT_LEASE_S, self.pose[2])
            x, y, yaw = self.pose
            leg_side_blocked = (abs(duty[0]) <= abs(duty[1]) and leg is not None and not leg.edge
                                and leg.mode in ('transit', 'reposition', 'park')
                                and self.side_blocked((x, y), leg.point, yaw))
            if self.side_blocked((x, y), (x + dx, y + dy), yaw, edge=edge) or leg_side_blocked:
                if abs(duty[0]) <= abs(duty[1]):
                    if edge:
                        self.abort(now, '贴墙侧移受阻，暂避当前车道')
                    else:
                        self.drop_route(now, '侧移方向有红块，停车后重新规划前向路线')
                    return ZERO
                duty = clamp_duty((duty[0], 0, duty[2]))
                velocity = estimate_motion(duty)
        if self.wall_pulse:
            if self.safe(velocity, now, horizon=WALL_HORIZON_S):
                self.blocked_since = None
                return duty
            if self.turn_pulse_until is None:
                return ZERO
            if self.blocked_since is None:
                self.blocked_since = now
            elif now - self.blocked_since > .65:
                self.abort(now, '转向脉冲净空不足，停车后重新规划')
            return ZERO
        dx, dy = world(velocity[0] * SHORT_HORIZON_S, velocity[1] * SHORT_HORIZON_S, self.pose[2])
        if math.hypot(dx, dy) > .005:
            projected = (self.pose[0] + dx, self.pose[1] + dy, self.pose[2])
            if any(after < .010 and after < before - .004 for before, after in zip(
                    self.wall_distances(self.pose), self.wall_distances(projected))):
                self.short_motion = True
        if not self.short_motion and self.safe(velocity, now):
            self.blocked_since = None
            return duty
        if self.safe(velocity, now, horizon=SHORT_HORIZON_S):
            self.short_motion = True
            self.blocked_since = None
            return duty
        leg = self.route.legs[self.leg_index] if self.route is not None else None
        if (leg is not None and (leg.edge or (leg.mode == 'push' and velocity[0] > 0.
                                             and (leg.yaw == NORTH or self.stage == 'opening')
                                             and self.wall_distances(self.pose, scale=0.)[
                                                 2 if leg.yaw == NORTH else int(math.cos(leg.yaw) < 0.)] < .09))
                and self.safe(velocity, now, horizon=WALL_HORIZON_S)):
            self.short_motion = self.wall_pulse = True
            self.blocked_since = None
            return duty
        if self.blocked_since is None:
            self.blocked_since = now
        if now - self.blocked_since > .65:
            # 载物倒车被拦和净空不足要分开报：前者是策略约束，不是视觉或边界问题。
            reason = (self.blocked_by_cargo(velocity)
                      or '预测净空不足，停车后重新规划')
            self.abort(now, reason)
        return ZERO

    def raw_command(self, now, _depth=0):
        self.row_front_contact = False
        # 终盘优先级最高。取消旧路线及后台规划，已停靠后不再因红块回流离开。
        if self.endgame(now) and self.pose is not None:
            if self.in_opponent_half():
                if self.stage != 'standby':
                    self.drop_route(now, '终盘已进入对方半区，停车至比赛结束')
                    self.stage = self.phase = 'standby'
                return ZERO
            if self.stage != 'park':
                self.drop_route(now, '临近结束，开往对方半区停靠')
                self.stage = 'park'
                self.after_scene = -math.inf
                self.retry_at = now
        if self.stage == 'standby':
            self.watch_targets(now)
            return ZERO
        if self.estimated_cargo_count < COLLECT_TARGET:
            self.delivery_done = False
        if self.stage == 'collect' and self.estimated_cargo_count >= COLLECT_TARGET:
            active_leg = (self.route.legs[self.leg_index]
                          if self.route is not None and self.leg_index < len(self.route.legs) else None)
            finish_active_row = (active_leg is not None and active_leg.mode == 'scoop'
                                 and self.estimated_cargo_count < COLLECT_ROW_LIMIT
                                 and abs(wrap(active_leg.yaw - self.pose[2])) <= .35
                                 and self.blocks_in_front(active_leg, ahead_only=True, targets=self.route.targets))
            if not finish_active_row:
                self.drop_route(now, f'车底估计已有 {self.estimated_cargo_count} 块，切换逐群推块')
                self.stage = 'clusters'
                self.stage_failures = 0
                self.focus = ()
                self.retry_at = now
        if self.route is None:
            if self.job_started is not None:
                if self.planning_result is None and now - self.job_started < 1.0:
                    return ZERO
                self.planning_token += 1
                self.job_started = None
                self.route = self.planning_result[0] if self.planning_result else None
                if self.route is not None:
                    self.last_key = self.route.key
                    self.lock_focus(self.route.focus, now)
                if self.route is None:
                    if self.delivery_due() and not self.route_targets():
                        # 直送通道受阻且场上已无可处理目标，沿用连续空场确认和停靠逻辑。
                        self.watch_targets(now)
                        return ZERO
                    if self.stage == 'park':
                        if self.in_opponent_half():
                            self.stage = self.phase = 'standby'
                            self.event(now, '已在对方半区，停车待机')
                        else:
                            self.retry_at = now + .25
                        return ZERO
                    # 规划不出路线属于失败：不能当成「本阶段已完成」而推进阶段，
                    # 否则没推到的块会被算作已处理。连续失败到上限才跳过。
                    self.finish(now, '当前无可达推送路线，刷新分布后再选', failed=True)
                    return ZERO
                self.leg_index = 0
                self.waypoint_progress = None
                self.turn_progress = None
                self.turn_pulse_until = None
                self.turn_pulse_duty = ZERO
                self.intake_yaw = None
                self.opening_aligning = False
                self.progress_pose = self.pose
                self.progress_time = now
                self.recover_count, self.recover_until = 0, -math.inf
                self.field_vote = (None, -math.inf, 0)
                if self.route.legs[-1].mode == 'reposition':
                    same = any(math.dist(a, b) < .085 for a in self.route.focus for b in self.reposition_focus)
                    self.reposition_count = self.reposition_count + 1 if same else 1
                    self.reposition_focus = self.route.focus
                    self.event(now, '当前无可达推送路线，先换站位再规划')
                elif self.stage == 'park':
                    self.event(now, '已规划停靠对方半区路线')
                elif self.stage == 'collect':
                    self.event(now, f'收集阶段选定路线，预计收集 {self.route.count:g} 块')
                elif self.stage == 'clusters' and self.route.uses_cargo:
                    self.event(now, '已满载过线，先沿当前车道送至对方底墙')
                else:
                    self.event(now, f'{self.stage} 选定路线，预计居中覆盖 {self.route.count:g} 块')
            elif now >= self.retry_at and self.scene_time > self.after_scene:
                if self.stage not in ('opening', 'park') and self.deferred_blocks:
                    pending = self.pending()
                    if not pending or all(
                            any(math.dist((block.x, block.y), point) <= .045 for point in self.deferred_blocks)
                            for block in pending):
                        self.deferred_blocks = ()
                if self.complete:
                    self.phase = 'done'
                elif self.stage == 'park':
                    if self.in_opponent_half():
                        self.stage = self.phase = 'standby'
                        self.event(now, '已位于对方半区，停车待机')
                    else:
                        self.start_search(now)
                elif (self.route_targets() or self.delivery_due()
                      or (self.stage == 'opening' and self.carrying and self.opening_wall_followup is None)):
                    self.start_search(now)
                elif self.stage == 'opening' and self.opening_wall_followup is not None:
                    self.finish(now, '起点一侧已无墙边红块，进入沿墙纵推')
                elif self.stage == 'opening' and self.pending():
                    self.finish(now, '对方半区未见可横推目标，进入己方纵推清扫')
                elif self.stage in ('collect', 'clusters'):
                    self.watch_targets(now)
                else:
                    self.field_vote = (None, -math.inf, 0)
                    self.phase = 'guard'
            return ZERO

        leg = self.route.legs[self.leg_index]
        self.phase = self.stage + '_' + leg.mode
        pushing = leg.mode == 'push'
        collecting = leg.mode == 'collect'
        scooping = leg.mode == 'scoop'
        parking = leg.mode == 'park'
        recovery = self.continue_recovery(now)
        if recovery is not None:
            return recovery
        error = wrap(leg.yaw - self.pose[2])
        if self.edge_turn is not None:
            prior_leg, until, sign = self.edge_turn
            if prior_leg is leg:
                if now < until and sign * error > EDGE_ALIGN_TOLERANCE:
                    self.short_motion = True
                    self.edge_turn_cutoff = until
                    return (0, 0, sign * TURN_SLOW_DUTY)
                if self.scene_time < until + OPENING_TURN_SETTLE_S:
                    return ZERO
            self.edge_turn = None
        delta = (leg.point[0] - self.pose[0], leg.point[1] - self.pose[1])
        distance = math.hypot(*delta)
        forward, left = local(*delta, leg.yaw)
        settled_crossing = False
        if (self.turn_pulse_until is None and self.turn_pulse_duty != ZERO
                and (abs(error) <= OPENING_TURN_PULSE_ANGLE or error * self.turn_pulse_duty[2] < 0.)):
            # A continuous turn can reach the target between frames. Let it stop
            # and measure the residual angle before deciding on a shorter pulse.
            self.turn_pulse_until = now
        if self.turn_pulse_until is not None:
            self.phase = self.stage + '_turn'
            turn_error = error if self.intake_yaw is None else wrap(self.intake_yaw - self.pose[2])
            if self.scene_time >= self.turn_pulse_until + OPENING_TURN_SETTLE_S:
                settled_crossing = (self.intake_yaw is None and error * self.turn_pulse_duty[2] <= 0.
                                    and abs(error) <= OPENING_HEADING_TOLERANCE)
                self.turn_pulse_until = None
                self.turn_pulse_duty = ZERO
                self.intake_yaw = None
            elif (now < self.turn_pulse_until and abs(turn_error) > TURN_TOLERANCE
                  and turn_error * self.turn_pulse_duty[2] > 0.):
                return self.opening_turn_pulse(now, turn_error)
            else:
                return ZERO

        if settled_crossing:
            self.opening_aligning = False
        if self.needs_opening_alignment(leg):
            self.opening_aligning = True
            if self.progress_pose is None or abs(wrap(leg.yaw - self.progress_pose[2])) - abs(error) > .05:
                self.progress_pose, self.progress_time = self.pose, now
            if (not self.turn_clear(self.pose[:2], self.pose[2], leg.yaw, self.forecast_obstacles())
                    or now - self.progress_time > STALL_TRANSIT_S):
                self.abort(now, '开局航向未对准，停车后重新规划')
                return ZERO
            self.phase = self.stage + '_turn'
            if abs(error) <= OPENING_TURN_PULSE_ANGLE:
                return self.opening_turn_pulse(now, error)
            self.short_motion = True
            self.turn_pulse_duty = (0, 0, MIN_WHEEL_PWM if error > 0 else -MIN_WHEEL_PWM)
            return self.turn_pulse_duty
        self.opening_aligning = False
        tracking_intake = (pushing or collecting or scooping or leg.collects
                           or leg.mode in ('transit', 'park', 'reposition'))
        if tracking_intake and self.push_start is None:
            self.push_start = self.pose[:2]
        elif not tracking_intake:
            self.push_start = None
        # 推送段都要看「刷前那串物块离墙还有多远」：贴到墙就停，不许继续顶。
        # 以前只对 `opening` 生效，北向推送没有收敛条件。
        wall_space = self.pile_clearance(leg) if pushing else math.inf
        turn_settled = False
        if leg.mode == 'turn':
            next_mode = (self.route.legs[self.leg_index + 1].mode
                         if self.leg_index + 1 < len(self.route.legs) else None)
            tolerance = (OPENING_ALIGN_RELEASE if self.stage == 'opening'
                         else TURN_TOLERANCE if next_mode == 'push'
                         else SCOOP_TURN_TOLERANCE if next_mode == 'scoop'
                         else COLLECT_TURN_TOLERANCE)
            complete = abs(error) < tolerance
            if settled_crossing and not complete:
                if not self.can_continue_after_waypoint(self.next_push_index()):
                    self.abort(now, '转向越过目标角度，从实测位置重新规划', blame_lane=False)
                    return ZERO
                complete = True
                turn_settled = True
            if not complete:
                crossed = self.turn_crossing(error)
                if crossed is False:
                    return ZERO
                if crossed is True:
                    push_entry = self.next_push_index()
                    if not self.can_continue_after_waypoint(push_entry):
                        self.abort(now, '转向越过目标角度，从实测位置重新规划', blame_lane=False)
                        return ZERO
                    complete = self.stage != 'opening' or abs(error) <= OPENING_HEADING_TOLERANCE
                    turn_settled = complete
        elif collecting:
            complete = forward < .011
            if complete and not self.occluded_count:
                if self.scene_time > self.push_observed_at:
                    self.empty_push_frames += 1
                    self.push_observed_at = self.scene_time
                if self.empty_push_frames >= 2:
                    self.abort(now, '未确认红块收进车底，按新位置重新规划')
                return ZERO
            if complete:
                push, retreat = self.route.legs[-2:]
                point = self.pose[:2]
                yaw = push.yaw
                _, lane = local(*point, yaw)
                finish, _ = local(*push.point, yaw)
                end = world(finish, lane, yaw)
                back = self.unload_point(end, yaw)
                obstacles = self.forecast_obstacles()
                if (point[1] < .025 or abs(left) > .025 or back is None
                        or not self.turn_clear(point, self.pose[2], yaw, obstacles)
                        or not self.transit_clear(point, end, yaw, obstacles)
                        or not self.transit_clear(end, back, yaw, obstacles)):
                    self.abort(now, '收块后当前位置无法转向，停车后重新规划')
                    return ZERO
                prefix = (leg,)
                if abs(wrap(yaw - self.pose[2])) >= TURN_TOLERANCE:
                    prefix += (Leg(point, yaw, 'turn'),)
                self.route = replace(self.route, legs=(*prefix, replace(push, point=end), replace(retreat, point=back)))
        elif scooping:
            complete = forward < .025
            if not complete:
                adjusted = self.wall_arrival(leg, .025, now)
                if adjusted is not None:
                    leg = adjusted
                    delta = (leg.point[0] - self.pose[0], leg.point[1] - self.pose[1])
                    forward, left = local(*delta, leg.yaw)
                    complete = forward < .025
        elif parking:
            adjusted = self.wall_arrival(leg, WAYPOINT_TOLERANCE, now)
            if adjusted is not None:
                leg = adjusted
                delta = (leg.point[0] - self.pose[0], leg.point[1] - self.pose[1])
                distance = math.hypot(*delta)
            complete = self.in_opponent_half() and (self.pose[1] >= OPPONENT_PARK_MIN_Y + .04
                                                    or distance < WAYPOINT_TOLERANCE)
        elif pushing:
            if self.stage == 'opening' and forward >= .055 and abs(left) > OPENING_PUSH_LANE_LIMIT:
                self.abort(now, '开局横推偏离车道，停车后按红块位置重新规划')
                return ZERO
            complete = forward < .011 or wall_space <= .008
            if (.011 <= forward < .055 and self.leg_index + 1 < len(self.route.legs)
                    and self.route.legs[self.leg_index + 1].mode == 'retreat'
                    and leg.yaw != NORTH
                    and not self.safe(estimate_motion((MIN_WHEEL_PWM, 0, 0)), now,
                                      horizon=WALL_HORIZON_S if self.stage == 'opening' else SHORT_HORIZON_S)):
                # 已接近围栏，最低前进占空比也没有足够净空。从实测位置开始卸货。
                complete = True
            if not complete:
                adjusted = self.wall_arrival(leg, .011, now)
                if adjusted is not None:
                    leg = adjusted
                    delta = (leg.point[0] - self.pose[0], leg.point[1] - self.pose[1])
                    forward, left = local(*delta, leg.yaw)
                    complete = forward < .011
            visible_contact = self.blocks_in_front(leg)
            # 前方加装单向挡板后，已有载物在车底储存腔时红块会被车体遮挡不可见；
            # 此时视作仍在推送中，不因看不见块而半路丢弃路线跳去执行另一条路径。
            gate_retained = self.one_way_gate and self.carrying
            in_contact = visible_contact or self.opening_cargo() or gate_retained or any(
                track.crossed or not complete for track in self.occluded_blocks)
            if in_contact and self.push_travel(leg) > .04:
                self.push_had_contact = True
            group_passed = (complete or not in_contact) and self.group_passed(leg)
            if self.scene_time > self.push_observed_at:
                self.empty_push_frames = 0 if in_contact else self.empty_push_frames + 1
                self.push_observed_at = self.scene_time
            if not in_contact and (complete or self.push_travel(leg) > .06) and not group_passed:
                if self.empty_push_frames >= 2:
                    blame_lane = (leg.wall_lane is not None or
                                  (leg.yaw == NORTH and abs(leg.point[0]) >= SIDE_ENTRY_X))
                    self.abort(now, '\u8f66\u9053\u5185\u65e0\u53ef\u6536\u7ea2\u5757\uff0c\u6309\u65b0\u4f4d\u7f6e\u91cd\u65b0\u9009\u8def', blame_lane=blame_lane)
                return ZERO
            if complete and not (visible_contact or self.occluded_count or self.opening_cargo() or gate_retained or group_passed):
                return ZERO
        else:
            wall_approach = self.stage == 'wall' and leg.mode == 'transit'
            tolerance = WALL_WAYPOINT_TOLERANCE if wall_approach else WAYPOINT_TOLERANCE
            push_entry = self.next_push_index()
            if push_entry is not None and any(
                    following.mode != 'turn' for following in self.route.legs[self.leg_index + 1:push_entry]):
                push_entry = None
            scoop_entry = None
            for index in range(self.leg_index + 1, len(self.route.legs)):
                if self.route.legs[index].mode == 'scoop':
                    if all(following.mode == 'turn' for following in self.route.legs[self.leg_index + 1:index]):
                        scoop_entry = index
                    break
            scoop_has_turn = (scoop_entry is not None
                              and self.route.legs[self.leg_index + 1].mode == 'turn')
            if push_entry is not None:
                tolerance = PUSH_ENTRY_TOLERANCE
            elif scoop_entry is not None:
                tolerance = SCOOP_ENTRY_TOLERANCE
            elif (self.stage in ('collect', 'clusters') and leg.mode == 'transit'
                    and not leg.edge and min(self.wall_distances(self.pose)) > .04):
                tolerance = max(tolerance, COLLECT_WAYPOINT_TOLERANCE)
            if self.unloading():
                # 卸货后退必须真的退够：通用的 3 cm 航点容差会让车早停 3 cm，
                # `.25 - .03 = .22` 又掉回「物块还压在车体前沿下面」，等于没卸货。
                unload_tol = (.025 if (self.one_way_gate and self.start_stage == 'collect')
                              else UNLOAD_TOLERANCE)
                tolerance = min(tolerance, unload_tol)
            adjusted = self.wall_arrival(leg, tolerance, now)
            if adjusted is not None:
                self.waypoint_progress = None
                leg = adjusted
                delta = (leg.point[0] - self.pose[0], leg.point[1] - self.pose[1])
                distance = math.hypot(*delta)
                forward, left = local(*delta, leg.yaw)
            complete = distance < tolerance and not leg.edge
            if (not complete and self.stage != 'opening' and leg.mode == 'transit' and not leg.edge
                    and self.leg_index + 1 < len(self.route.legs)):
                if (not scoop_has_turn and leg.forward_only and forward <= .005 and abs(left) <= .08
                        and self.can_continue_after_waypoint(push_entry)):
                    complete = True
                elif (scoop_entry is None and push_entry is None and forward <= .015 and abs(left) <= .14
                        and self.can_continue_after_waypoint(None)):
                    complete = True
                elif self.leg_index + 2 < len(self.route.legs):
                    nxt = self.route.legs[self.leg_index + 1]
                    after = self.route.legs[self.leg_index + 2]
                    if nxt.mode == 'turn' and self.turn_clear(self.pose[:2], self.pose[2], nxt.yaw, (),
                                                              tolerance=TURN_SWEEP_TOLERANCE * 1.5):
                        if after.mode == 'transit' and forward <= .02 and abs(left) <= .18:
                            complete = True
                        elif after.mode == 'scoop':
                            scoop_lat = local(after.point[0] - self.pose[0],
                                              after.point[1] - self.pose[1], after.yaw)[1]
                            scoop_along = local(leg.point[0] - self.pose[0],
                                                leg.point[1] - self.pose[1], after.yaw)[0]
                            if ((forward <= .04 or abs(scoop_along) <= .065)
                                    and abs(scoop_lat) <= .024 and abs(scoop_along) <= .070
                                    and all(local(tx - self.pose[0], ty - self.pose[1], after.yaw)[0]
                                            >= BRUSH_REACH * .5 for tx, ty in self.route.targets)):
                                complete = True
            if complete and leg.mode == 'transit' and self.leg_index + 1 < len(self.route.legs):
                # 提前 3 cm 切入下一段可能让轮子横扫旁边的块，先纵向走出危险区。
                following = self.route.legs[self.leg_index + 1]
                if (following.mode == 'transit' and distance > .003
                        and self.side_blocked(self.pose[:2], following.point, self.pose[2])):
                    complete = False
                    tolerance = .003
            if leg.edge and distance < tolerance and not (self.stage != 'opening' and abs(error) > EDGE_ALIGN_TOLERANCE):
                return ZERO
            if not complete and leg.mode in ('transit', 'reposition') and not leg.edge:
                crossed = self.waypoint_crossing(delta, tolerance)
                if crossed is False:
                    return ZERO
                if crossed is True:
                    if not self.can_continue_after_waypoint(push_entry):
                        self.abort(now, '已越过航点，从实测位置重新规划', blame_lane=False)
                        return ZERO
                    complete = True
        if complete:
            if tracking_intake and (pushing or leg.collects) and any(
                    track.crossed and track.confirmed_at is None for track in self.occluded_blocks):
                return ZERO
            self.wall_probe = None
            self.waypoint_progress = None
            self.turn_progress = None
            self.turn_pulse_until = None
            self.turn_pulse_duty = ZERO
            self.intake_yaw = None
            self.opening_aligning = False
            unloading = self.unloading()
            if pushing:
                if self.stage == 'clusters' and leg.yaw == NORTH and self.delivering():
                    self.delivery_done = True
                self.route_misses = self.missed_group_blocks(leg)
                self.retreat_from_contact(leg)
            if tracking_intake:
                same_intake = False
                if self.leg_index + 1 < len(self.route.legs):
                    next_leg = self.route.legs[self.leg_index + 1]
                    next_tracks = (next_leg.mode in ('push', 'collect', 'scoop', 'transit', 'park', 'reposition')
                                   or next_leg.collects)
                    same_intake = next_tracks and abs(wrap(next_leg.yaw - leg.yaw)) < .25
                self.remember_intake(keep_unconfirmed=same_intake)
            self.leg_index += 1
            self.progress_pose, self.progress_time = self.pose, now
            self.recover_count, self.recover_until = 0, -math.inf
            if unloading:
                # 倒车卸货段走完：物块已经被退到车体前面（墙根）。
                self.unload_done(now, leg.yaw)
            if self.leg_index == len(self.route.legs):
                if parking:
                    reason = '已开往对方半区停靠'
                elif scooping:
                    if (self.route.targets and self.occluded_count == 0
                            and all(any(math.dist((block.x, block.y), target) <= .040
                                        for block in self.observed_blocks)
                                    for target in self.route.targets)):
                        self.failures[self.route.key] = now
                        self.failure_hits[self.route.key] = self.failure_hits.get(self.route.key, 0) + 1
                        self.last_key = None
                        self.finish(now, '本串未收起目标红块，换路再试')
                        self.focus = ()
                        self.focus_until = 0.
                        return ZERO
                    reason = '本串收集完成，复查两侧红块'
                elif leg.mode == 'reposition':
                    reason = '已换站位，按新画面规划'
                else:
                    reason = '推送结束，按新画面复查剩余红块'
                self.finish_sweep(now, reason)
                return ZERO
            # 路线尚未结束且非开局细微停稳：转向接推送/收集/贴边时留 1 帧刹停沉降避免带着角动量冲歪；其余平滑衔接。
            next_is_action = (self.leg_index < len(self.route.legs)
                              and (self.route.legs[self.leg_index].mode in ('scoop', 'push')
                                   or bool(self.route.legs[self.leg_index].edge)))
            if self.stage != 'opening' and _depth < 2 and not (leg.mode == 'turn' and next_is_action and not turn_settled):
                return self.raw_command(now, _depth + 1)
            return ZERO
        turn_duty = correction(error, .03, 3)
        # 卡住的判据要宽：车只要还在动就别判死。机器人被块堆、围栏轻微顶住是
        # 常态，2.6 s / 2.5 cm 这种门槛会把「慢但确实在挪」的情况也判成失败。
        if pushing or collecting or scooping:
            progress, _ = local(self.pose[0] - self.progress_pose[0], self.pose[1] - self.progress_pose[1], leg.yaw)
            moved = progress > .010
        elif leg.mode == 'turn':
            moved = abs(wrap(leg.yaw - self.progress_pose[2])) - abs(error) > .05
        else:
            moved = math.dist(self.progress_pose[:2], leg.point) - distance > .012
        if moved:
            if self.recover_count > 0 and (
                    math.dist(self.pose[:2], self.progress_pose[:2]) > .035
                    or abs(wrap(self.pose[2] - self.progress_pose[2])) > .25):
                self.recover_count = 0
            self.progress_pose, self.progress_time = self.pose, now
        elif now - self.progress_time > (STALL_PUSH_S if (pushing or scooping) else STALL_TRANSIT_S):
            return self.start_recovery(now)
        if leg.mode == 'turn':
            # 执行阶段比规划阶段多给 50% 余量：规划是按目标点算过的，实车到位
            # 后可能偏几厘米，同一判据翻脸就会把已经在转的车又停下重来。
            exec_tol = TURN_SWEEP_TOLERANCE * (1.5 if self.stage == 'opening' else 3.0)
            if not self.turn_clear(self.pose[:2], self.pose[2], leg.yaw, (),
                                   tolerance=exec_tol):
                self.abort(now, '围栏限制转向，换站位后重新选择', blame_lane=False)
                return ZERO
            if self.stage == 'opening' and abs(error) <= OPENING_TURN_PULSE_ANGLE:
                return self.opening_turn_pulse(now, error)
            # 快转到位时减速，避免转过头来回摆：误差 < 0.35 rad 用最低占空比，
            # 否则用 TURN_DUTY。全向底盘原地转的角速度约 2.8 rad/s，不减速就会
            # 「转过去 → 转回来」来回抖。
            self.short_motion = abs(error) < .45
            slow_duty = MIN_WHEEL_PWM if self.stage == 'opening' else TURN_SLOW_DUTY
            duty = slow_duty if self.short_motion else TURN_DUTY
            command = (0, 0, duty if error > 0 else -duty)
            if self.stage == 'opening':
                self.turn_pulse_duty = command
            return command
        if pushing or collecting or scooping:
            wall_hug_side = 0
            wall_hug_gap = 0.
            if self.stage != 'collect' and leg.wall_lane is not None and leg.yaw == NORTH and abs(leg.wall_lane) >= SIDE_ENTRY_X:
                side = -1 if leg.wall_lane > 0 else 1
                wall_gap = self.side_gap(side)
                drift = min(wall_gap, side * (leg.point[0] - self.pose[0]))
                if drift > EDGE_DRIFT_LIMIT or wall_gap > .024:
                    # 横向漂开时先重新贴边，沿用原推送目标。侧边有块则让规划器换进场路线。
                    edge = Leg((self.side_edge(side), self.pose[1]), NORTH, 'transit', edge=side)
                    if not self.transit_clear(self.pose[:2], edge.point, NORTH, self.forecast_obstacles(),
                                              allow_exit=True):
                        self.abort(now, '沿墙偏离且侧面有阻挡，重新选路')
                        return ZERO
                    self.remember_intake()
                    legs = self.route.legs
                    self.route = replace(self.route, legs=(*legs[:self.leg_index], edge, *legs[self.leg_index:]))
                    self.progress_pose, self.progress_time = self.pose, now
                    return ZERO
                wall_hug_side = side
                wall_hug_gap = wall_gap
            self.row_front_contact = True
            if not scooping:
                target = self.nearby_intake(leg)
                if target is not None and (duty := self.intake_command(now, leg, target)) is not None:
                    return duty
            if collecting:
                self.short_motion = True
                return (MIN_WHEEL_PWM, 0, 0)
            # 航向偏了先纠正，不要丢弃整条路线。以前偏 0.34 rad（19°）就 abort，
            # 而修正量只给 ±3，等于「偏一点就把整条路线扔掉重规划」——实机上就
            # 表现为「走完一个点又换一条路线」。现在把转向量按偏差放大到 ±12，
            # 只有偏到 40° 以上（这条推送真的走歪了）才重规划。
            if scooping and abs(error) > .35:
                if abs(error) <= .85 and self.turn_clear(self.pose[:2], self.pose[2], leg.yaw, (),
                                                         tolerance=TURN_SWEEP_TOLERANCE * 1.5):
                    self.short_motion = True
                    return (0, 0, TURN_SLOW_DUTY if error > 0 else -TURN_SLOW_DUTY)
                self.abort(now, '收集航向偏离过大，停车并重新选择', blame_lane=False)
                return ZERO
            if not scooping and abs(error) > .70:
                self.abort(now, '推送航向偏离过大，停车并重新选择', blame_lane=False)
                return ZERO
            near_wall_side = wall_hug_side
            if not near_wall_side and leg.yaw == NORTH:
                for side in (-1, 1):
                    if self.side_gap(side) < .040:
                        near_wall_side = side
                        break
            into_wall = near_wall_side * error if near_wall_side else 0.
            if near_wall_side and self.stage != 'opening' and (
                    into_wall > EDGE_ALIGN_TOLERANCE or (wall_hug_side and abs(error) > EDGE_YAW_LIMIT)):
                return self.edge_correction(leg, error, now)
            mild_tilt = near_wall_side and self.stage != 'opening' and into_wall > .04
            live_target = self.scoop_target(leg, left) if scooping else None
            if live_target is not None:
                blk_f, blk_l = live_target
                desired_left = clamp(blk_l - WHEEL_GAP_CENTER, left - .045, left + .045)
                aim_nudge = (clamp(math.atan2(desired_left, max(.12, blk_f)), -.18, .18)
                             if abs(desired_left) > .006 else 0.)
                steer_error = wrap(error + aim_nudge)
                turn_duty = correction(steer_error, .025, min(14, max(4, int(abs(steer_error) * 45))))
                left_error = desired_left if abs(desired_left) > .008 else 0.
            else:
                turn_duty = correction(error, .03, min(12, max(3, int(abs(error) * 30))))
                left_error = left if abs(left) > .004 else 0.
            if mild_tilt:
                turn_duty = correction(error, .02, min(16, max(8, int(abs(error) * 80))))
            elif wall_hug_side and self.stage != 'opening':
                turn_duty = correction(error, .025, min(16, max(6, int(abs(error) * 60))))
            # 抵消车头偏角造成的横漂，再收回 Tag 到计划中心线的距离。
            lateral_limit = (min(12, MAX_LATERAL_DUTY - abs(turn_duty))
                             if scooping else MAX_LATERAL_DUTY - abs(turn_duty))
            if wall_hug_side and self.stage != 'opening' and wall_hug_gap > .004 and not mild_tilt:
                hug = -wall_hug_side * max(0., wall_hug_gap - .002)
                if left_error * (-wall_hug_side) < abs(hug):
                    left_error = hug
            left_speed = left_error * 1.3 + .27 * math.sin(error)
            if self.stage == 'opening':
                turn_duty = correction(error, .06, 3)
                lateral_limit = 12
                left_error = left if abs(left) > .008 else 0.
                left_speed = left_error * .9 + .27 * math.sin(error)
            left_duty = round(clamp(left_speed / .0038, -lateral_limit, lateral_limit))
            if mild_tilt:
                if left_duty * near_wall_side < 0:
                    left_duty = 0
            elif wall_hug_side and self.stage != 'opening' and wall_hug_gap > .005:
                min_hug = min(lateral_limit, 10 if wall_hug_gap > .010 else 8)
                hug_cap = min(lateral_limit, 14)
                if left_duty * (-wall_hug_side) < min_hug:
                    left_duty = -wall_hug_side * max(min_hug, min(hug_cap, abs(left_duty)))
            if scooping and not wall_hug_side and not mild_tilt and forward >= .08:
                base = MIN_WHEEL_PWM + 8 if (live_target is not None and abs(left_error) > .022) else TRAVEL_DUTY
            else:
                base = MIN_WHEEL_PWM
            duty = min(100 - abs(left_duty) - abs(turn_duty),
                       max(base, MIN_WHEEL_PWM + abs(left_duty) + abs(turn_duty)))
            self.short_motion = min(forward, wall_space) < .06
            return (duty, left_duty, turn_duty)
        forward, left = local(*delta, self.pose[2])
        self.short_motion = distance < .08
        if self.stage == 'opening' and leg.forward_only and forward <= 0.:
            self.abort(now, '已偏离开局直行航点，按实测位置重新规划', blame_lane=False)
            return ZERO
        if (self.stage == 'opening' and leg.collects and forward > 0.
                and (target := self.nearby_intake(leg)) is not None):
            if (duty := self.intake_command(now, leg, target)) is not None:
                return duty
        if leg.forward_only and self.stage != 'opening':
            aim = math.atan2(delta[1], delta[0])
            aim_error = wrap(aim - self.pose[2])
            if (forward <= 0. and abs(aim_error) > math.pi / 2
                    and self.leg_index + 1 < len(self.route.legs) and not leg.edge):
                self.drop_route(now, '已越过中间航点，按当前位置重新规划')
                return ZERO
            need_pivot = (forward <= 0. and abs(aim_error) > .48) or (distance >= .14 and abs(aim_error) > .65)
            if need_pivot:
                if not self.turn_clear(self.pose[:2], self.pose[2], aim, (),
                                       tolerance=TURN_SWEEP_TOLERANCE * 1.5):
                    self.abort(now, '前向通行受阻，重新规划', blame_lane=False)
                    return ZERO
                self.short_motion = abs(aim_error) < .75
                duty = TURN_SLOW_DUTY if self.short_motion else TURN_DUTY
                return (0, 0, duty if aim_error > 0 else -duty)
            steer_error = aim_error if distance >= .14 else wrap(leg.yaw - self.pose[2]) * .5 + aim_error * .5
            steer = correction(steer_error, .04, min(16, max(5, int(abs(steer_error) * 34))))
            speed = TRAVEL_DUTY
            if distance < CORNER_SLOW_SPAN:
                ratio = max(0., min(1., distance / max(.01, CORNER_SLOW_SPAN)))
                speed = CORNER_DUTY + int(round((TRAVEL_DUTY - CORNER_DUTY) * ratio))
            main = min(100 - abs(steer), max(speed, MIN_WHEEL_PWM + abs(steer)))
            return (main, 0, steer)
        if leg.edge and self.stage != 'opening':
            into_wall = leg.edge * error
            if (into_wall >= EDGE_INTO_WALL_LIMIT - 1e-9 or abs(error) > EDGE_YAW_LIMIT
                    or (distance < tolerance and abs(error) > EDGE_ALIGN_TOLERANCE)):
                return self.edge_correction(leg, error, now)
            turn_duty = correction(error, .025, min(16, max(8, int(abs(error) * 75))))
        if (not leg.forward_only and not leg.edge and self.stage != 'opening'
                and not self.unloading() and not self.delivering()
                and self.carrying_blocks() and forward < -.02 and abs(forward) >= abs(left)):
            aim = math.atan2(delta[1], delta[0])
            aim_error = wrap(aim - self.pose[2])
            if self.turn_clear(self.pose[:2], self.pose[2], aim, (),
                               tolerance=TURN_SWEEP_TOLERANCE * 1.5):
                self.short_motion = abs(aim_error) <= .45
                duty = TURN_SLOW_DUTY if self.short_motion else TURN_DUTY
                return (0, 0, duty if aim_error > 0 else -duty)
        forward_first = leg.forward_only or abs(forward) >= abs(left)
        # 靠近航点（或拐角）时减速：全向平移没有转弯半径，全速冲过去就会越过
        # 航点再倒回来找，观感是「到点顿一下」。`distance` 是本段剩余距离；
        # 如果下一段是转向，拐点前也该慢下来，所以再看一眼下一段。
        remaining = distance
        if self.leg_index + 1 < len(self.route.legs):
            nxt = self.route.legs[self.leg_index + 1]
            if nxt.mode == 'turn':
                remaining = min(remaining, distance)
        duty = transit_duty(forward, left, turn_duty, forward_first=forward_first,
                            short=self.short_motion, remaining=remaining)
        if (not leg.forward_only and min(abs(forward), abs(left)) > .012
                and not self.side_blocked(self.pose[:2], leg.point, self.pose[2])
                and not self.safe(estimate_motion(duty), now, horizon=SHORT_HORIZON_S)):
            self.short_motion = True
            # 载物时不许「换主轴蟹行」凑合：那正是把物块倒出来的动作。先原地转头，
            # 让下一帧变成正着走或正着退。
            if self.carrying and self.reverse_unsafe(estimate_motion(
                    transit_duty(forward, left, turn_duty, forward_first=not forward_first, short=True))):
                if abs(turn_duty) < 1e-9:
                    heading = math.atan2(delta[1], delta[0])
                    error_to_heading = wrap(heading - self.pose[2])
                    # 这里必须给**能转动的**占空比：`turn_duty` 来自
                    # `correction(error, .03, 3)`，最大只有 ±3，直接返回
                    # `(0, 0, 3)` 混控后四轮只有 ±3，低于 60% 下限，
                    # `stream()` 会整条拒绝——2026-12-01 07:18 那局
                    # 210 次「指令被拒绝 | (0, 0, 3)」就是这个。
                    duty_turn = TURN_DUTY if abs(error_to_heading) > .06 else 0
                    return (0, 0, duty_turn if error_to_heading > 0 else -duty_turn)
                # 同理：`turn_duty` 是纠偏量（±3 或 ±12），不能单独当转向指令发。
                # 用它的**方向**决定往哪转，占空比取 TURN_DUTY。
                magnitude = TURN_DUTY if abs(turn_duty) > 1e-9 else 0
                return (0, 0, magnitude if turn_duty > 0 else -magnitude)
            return transit_duty(forward, left, turn_duty, forward_first=not forward_first, short=True)
        return duty
