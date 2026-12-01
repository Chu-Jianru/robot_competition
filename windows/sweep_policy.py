"""Windows 实车的首轮沿墙清扫和红块集群清理。坐标以己方为 y < 0。"""

from copy import copy
from dataclasses import dataclass, replace
import math
import threading
import time

from sweep_robot.competition_policy import CompetitionPolicy, NORTH, clamp, gap, plan_path, wrap
from chassis_link import MIN_WHEEL_PWM, wheel_pwm


# Fiducial-relative outline in (forward, left) metres, also used by vision.
OUTLINE = ((.058, -.053), (.058, .058), (-.012, .058), (-.012, .103),
           (-.155, .103), (-.155, -.077), (-.012, -.077), (-.012, -.053))
WALL_LANES = {-1: -.487, 1: .505}
# 北墙位置，与 `wall_violation` 里的 `y - .505` 同源。注意这是对**车心**的限制。
NORTH_WALL_Y = .505
# 围栏内沿到场地中心的距离，与 `wall_violation` 里的 `limit = .594` 同源。
#
# 这个值和 `NORTH_WALL_Y` 是**两个不同的东西**：`.505` 限制车心，`.594` 限制车体
# 角点、也是物块真正能顶到的位置。历史上 `pile_clearance` 把 `.505` 当成物块前沿
# 的目标线，结果物块停在离围栏 3.8 cm 的地方、车心只到 +.469（见问题四十一）。
FENCE_INNER = .594
# 推送终点离墙留的余量，与东西向 `abs(WALL_LANES[wall]) - .036` 用同一个值。
PUSH_WALL_MARGIN = .036
# 北向推送的车心终点。
#
# 历史：旧实现硬编码 .26，车心只到对方半区正中，滚刷前沿约 +.335，离北墙
# 还有二十多厘米——物块被丢在半区中间，对方一伸手就能收回去。
#
# 现在推到「tag 几乎贴到场地边缘」：车心(tag) 直接压到 `NORTH_WALL_Y` 减去
# 一个很小的安全余量。`wall_violation` 里 `y - .505` 这一条就是对**车心**
# 的限制，所以车心最大就是 .505；再减去 `PUSH_TAG_MARGIN` 留出控制误差，
# 取 +.500。
#
# 刷子前沿会到 +.500 + .067 = +.567，物块被顶到围栏内沿（0.594）附近，
# 完全贴到对方墙根，对方既不容易收走、也挡在对方再往己方推的路上。
#
# 注意 `wall_violation` 还有一条 corner 判据（0.594 边界），车心 +.500 时
# 角点最远到 +.558，仍在 0.594 以内，不会越界。
BRUSH_REACH = .067
PUSH_TAG_MARGIN = .005
NORTH_PUSH_FINISH = NORTH_WALL_Y - PUSH_TAG_MARGIN                  # +.500
BRUSH_HALF = .067
ZERO = (0, 0, 0)
TURN_TOLERANCE = .075
WAYPOINT_TOLERANCE = .030
WALL_WAYPOINT_TOLERANCE = .035
# 推送前最后一段的到位容差。`WALL_WAYPOINT_TOLERANCE` 的 3.5 cm 会让车停在
# 物块**前方**一两厘米处，接着原地转向再往前推——推的是空气，物块不动，
# 而终点判据照样把这条路线记成「推送完成」。实测 2026-12-01 集成回放：
# 车停在 (-0.468,-0.133)，目标 (-0.484,-0.157)，差 1.6 cm 没退到位。
PUSH_ENTRY_TOLERANCE = .012
REPOSITION_RETRY_S = 6.
# 贴墙原地转向时，车身四角会扫到 0.594 m 边界模型外约 12 mm（轮廓把 tag 板、
# 导板和 5 mm 皮肤都算进去了）。零容差等于「贴墙以后不许转身」，车会彻底卡死；
# 给 20 mm 余量，转角时车心不动，最多把角轻压到围栏上，车会被挡住而不会穿过去。
TURN_SWEEP_TOLERANCE = .020
# 长距离导航（≥ 半个场地）必须车头朝前，不允许蟹行：转不动就先短距离脱困再转。
# 阈值 .55 m 略小于场地一半（0.6 m），留一点转向余量；0.35 m 以上也先试着
# 脱困转身，转不了才允许（最多半米）的蟹行。
LONG_TRAVEL = .55
CRAB_TRAVEL = .35
LONG_TRAVEL_HEADING = .20

# ---------- 载物（车底球门状储存腔）----------
# 车底没有挡板：前进时物块被稳定压住，侧移较稳定，**后退会把物块倒出来**。
# 约束只针对「场地中间」：贴边时后退是必要的脱困动作，而且物块本来就在墙边，
# 倒出来也还在己方半区，所以边界附近不禁。
CARRY_SPAN = .38          # 车心离场地中线（y = 0）超过这个距离就算「贴边」，不再限制
CARRY_CAP = 8             # 储存腔估计上限，防止一条路线覆盖很多块时估得离谱
CARRY_PERMIT_ANGLE = math.radians(50)   # 倒车方向与分界线夹角在此以内算「平行后退」，允许
# 卸货后退：车心进到离北墙这个距离以内，就认为已经「把物块送到对方半区底部」，
# 此时垂直分界线后退是**想要的**动作——物块被退出来正好贴在对方墙根。
# 取 0.18 m：比推送终点（+0.469）留出的车身长度还宽，覆盖「车心到了、物块还
# 卡在腔里」那一小段；再深就没意义了，因为那时车已经顶到墙。
DELIVER_SPAN = .18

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
# 判定「进度停滞」的门槛要宽：车只要还在动就别判死。被块堆或围栏轻微顶住是
# 常态，太紧的门槛会把「慢但确实在挪」也判成失败，然后重选同一条路线 →
# 一局里反复「选定路线 → 进度停滞 → 再选定」。
STALL_TRANSIT_S = 4.5
STALL_PUSH_S = 7.0
RECOVER_S = 1.2          # 每次脱困动作持续多久
RECOVER_LIMIT = 3        # 连续脱困这么多次还不动，才丢弃这条路线

# 车道的失败记忆。固定 3 s 比「停滞判定 + 脱困」的一轮还短，于是判失败后
# 3 s 就解封、又选中同一条车道——实机上表现为「选定路线 → 进度停滞 → 再选定」
# 无限循环。改成按失败次数递增，同一条车道试过几次就退避得更久。
LANE_MEMORY_S = 3.
LANE_MEMORY_MAX_S = 20.
# 清扫阶段顺序；`done` 是终态，进去就不再规划。阶段只在成功完成时前进，
# 连续失败 STAGE_FAILURE_LIMIT 次才跳过本阶段。
STAGES = ('opening', 'wall', 'clusters', 'done')
STAGE_FAILURE_LIMIT = 3

# 混控时主轴预留 5 个百分点，供横向和转向纠偏使用。
TRAVEL_DUTY = MIN_WHEEL_PWM + 5
TURN_DUTY = MIN_WHEEL_PWM + 2
# 侧向占空比上限：主轴 80 时侧向最多 20（四轮 60/100），对应约 14° 的斜行。
# 这是「每轮 ≥60%」推出来的硬件极限，再大就落进 45° 附近的死区。
MAX_LATERAL_DUTY = 20
# 拐点减速：靠近航点/拐角时把主轴占空比压到最低可用值。
# 每轮 ≥60% 是硬下限，所以能减速的空间只有 65 → 60（约 8%），
# 但全向平移本身没有「转弯半径」，进弯前不降速就会冲过航点、再倒回来找，
# 观感是「到点顿一下」。用 CORNER_SLOW_SPAN 作为开始减速的距离。
CORNER_SLOW_SPAN = .16
CORNER_DUTY = MIN_WHEEL_PWM        # 60：四轮全部 60，仍满足下限
# 短驱动租期必须长到能真正起步：车静止时 60% 占空比还要先克服静摩擦，
# 而视觉一帧约 110 ms、固件 MECANUM_STREAM 单次租期上限 150 ms。
# 取 200 ms：链路在 50 ms 后续期同一目标（单次最多 150 ms），到期前 40 ms
# 才发 STOP，因此下一张新画面能赶在 STOP 之前顶替——一帧一次确认仍然成立。
# 旧值 80 ms 会让 STOP 在发车后约 30 ms 就落下，车只得到几十毫秒的脉冲。
SHORT_LEASE_S = .200
MOTION_HORIZON_S = .250
# 短驱动的安全预测覆盖一次固件租期（上限 150 ms）加少量滑行，与租期上限分开：
# 预测只看「这一条指令能走多远」，续期是否发生由画面时效决定。
SHORT_HORIZON_S = .180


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


class SweepPolicy(CompetitionPolicy):
    def __init__(self, duration=90.):
        super().__init__(duration)
        self.stage = 'opening'
        self.complete = False      # 进入 done 终态后为 True，不再规划
        self.stage_failures = 0    # 本阶段连续失败次数
        self.route = None
        self.leg_index = 0
        self.wall = 0
        self.focus = ()
        self.last_key = None       # 上一版选中的路线键：重规划时优先沿用同一条，少跳变
        self.seam_bias = 0.
        self.after_scene = -math.inf
        self.retry_at = -math.inf
        self.job_started = None
        self.row_front_contact = False
        self.short_motion = False
        # 车底储存腔里是否有物块。推送段推过中线后置 False；
        # 横推结束于侧墙时保守地按「腔里还有块」处理，见 update_carry_estimate()。
        self.carrying = False
        self.carry_count = 0       # 粗略估计腔里有几块，见 update_carry_estimate()
        self.carry_reason = ''
        # 已锁定的目标团：选中路线时就写入，失败后保留，避免在两个端头之间跳变。
        self.focus_until = 0.
        self.focus_retries = 0
        # 卡住时的脱困状态，见 STALL_* / RECOVER_*
        self.recover_until = -math.inf
        self.recover_count = 0
        self.recover_duty = ZERO
        # 每条车道失败过几次，用于递增退避（见 lane_memory）
        self.failure_hits = {}
        # 当前推送段起步时的车心位置（见 push_travel）
        self.push_start = None

    def update(self, scene):
        super().update(scene)
        if self.valid and scene['stamp'] == self.scene_time:
            self.seam_bias = scene.get('seam_bias', 0.)

    def pending(self):
        return [block for block in self.blocks if block.own]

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
        if self.stage != 'clusters' or not points:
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

    def recovery_duty(self, pushing):
        """卡住时的原地脱困动作：小幅后退 + 转身，换个接触点再试。

        后退会被载物约束拦（场地中间垂直分界线倒车会把物块倒出来），
        那就只转身——转身至少能改变受力方向，比原地干等强。
        奇偶交替转向，避免总是往同一侧蹭、原地打转。

        **脱困指令必须满足固件的混控约束**，否则 `stream()` 会直接拒绝，
        车一帧都动不了，然后再次停滞、再发同一条被拒的指令——2026-12-01
        07:18 那局 1152 次脱困、320 次指令被拒就是这么来的。

        约束有两条：三轴绝对值之和 ≤ 100；混控后每轮 60–100。
        `-TRAVEL_DUTY + TURN_DUTY` 直接相加是 127，超限；而且后退与转向
        混控后四轮会变成 `(-122, 2, -122, 2)`，既超 100 又低于 60。
        所以**不能把后退和转向叠在一起**，只能二选一：
        要转身就纯转身（`(0, 0, ±60)`，四轮 `∓60`），要后退就纯后退
        （`(∓60, 0, 0)`，四轮同向 60）。
        """
        turn = TURN_DUTY if self.recover_count % 2 else -TURN_DUTY
        back = (-TRAVEL_DUTY, 0, 0) if pushing else (-MIN_WHEEL_PWM, 0, 0)
        # 后退是首选（能真正脱离接触）；被载物约束拦下时退化成纯转身。
        return back if not self.reverse_unsafe(back) else (0, 0, turn)

    # ---------- 载物状态 ----------

    def carrying_blocks(self):
        """车底储存腔里还有没有物块。

        车底是球门状空腔、没有挡板：推进去的物块靠前进方向的挤压留在里面。
        这里不追求精确计数（相机从上方看不进车底），只用「最近一次推送是否
        真把物块推走了」和「己方场上是否还有未处理的块」两个可观测量来判。
        """
        return bool(self.carrying)

    def mid_field(self, pose=None):
        """车心是否在场地中间（离中线足够远才算贴边，那里后退不受限）。"""
        x, y, _yaw = pose or self.pose
        return abs(y + self.seam_bias) < CARRY_SPAN

    def delivering(self, pose=None):
        """车是否已经到了「把物块卸在对方半区底部」的位置。

        卸货动作必须后退：物块在车底球门腔里、前方没有挡板，只有把车倒回来
        才能把它留在原地。而在对方半区靠墙处后退正是**想要的**结果——物块被
        退出来就贴在对方墙根，既不容易被收走，也挡在对方再往己方推的路上。

        判据：车心已过中线、且离北墙足够近（`DELIVER_SPAN` 以内）。只认北向，
        因为对方半区底部就是北墙那一侧。
        """
        x, y, _yaw = pose or self.pose
        return y + self.seam_bias >= NORTH_WALL_Y - DELIVER_SPAN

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
        场地边界占掉一部分时逐步缩短，退不了就返回 None（这条路线不带卸货后退，
        按旧行为收尾）。
        """
        for distance in (UNLOAD_RETREAT, .18, .12, .06):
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
        if not self.carrying or self.pose is None:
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

    def update_carry_estimate(self):
        """粗略估计车底储存腔里现在有没有物块、大概几块。

        相机从上方看不进车底，只能按「推了多少」和「推没推过中线」估：
        - 推送段把红块扫进腔里 → 估计 += 这条路线覆盖的块数（至少 1）；
        - 推送终点越过中线 → 物块留在对方半区，腔里清空；
        - 换站位路线（没有推送段）不改变估计。
        这是**估计值**，只用于决定要不要受「不许垂直分界线倒车」的约束，
        不参与计分，也不要求精确。它故意保持保守：横推（东西向）结束于己方
        半区的侧墙，物块还留在己方，按「腔里可能还有块」处理。

        卸货后退（`unloading()`）**不**在这里清空估计：物块被退到墙根是物理
        事实，但估计是按路线是否推过中线算的，两处各写一次会互相打架。
        """
        if self.route is None:
            return
        pushes = [leg for leg in self.route.legs if leg.mode == 'push']
        if not pushes:
            return
        if pushes[-1].point[1] > .03:
            # 推过中线：块留在对方半区，储存腔空了。
            self.carry_count = 0
            self.carrying = False
            self.carry_reason = '推送越过中线，储存腔视为清空'
            return
        gained = max(1, int(round(self.route.count)))
        self.carry_count = min(CARRY_CAP, self.carry_count + gained)
        self.carrying = self.carry_count > 0
        self.carry_reason = f'估计储存腔内约 {self.carry_count} 块'

    def unload_done(self, now):
        """倒车卸货段走完：物块已经被退到车体前面，记一条事件给现场看。

        使用方要求：推送到边缘 → 先倒车把物块退出来 → 再去下一条路线。
        这里只记事件，不动载物估计（见 `update_carry_estimate()` 的说明）。
        """
        self.event(now, '倒车卸货：车底腔里的物块退到墙根')

    def wall_violation(self, pose):
        x, y, yaw = pose
        limit = FENCE_INNER
        corners = (world(forward, left, yaw) for forward, left in OUTLINE)
        return max(0., abs(x) - .515, -.548 - y, y - NORTH_WALL_Y,
                   *(max(abs(x + dx), abs(y + self.seam_bias + dy)) - limit for dx, dy in corners))

    def occupied_gap(self, pose, obstacles):
        return min((gap(pose[:2], o, .105, .105) for o in obstacles), default=1.)

    def transit_clear(self, start, end, yaw, obstacles, *, allow_exit=False):
        first = (*start, yaw)
        wall = self.wall_violation(first)
        old_obstacle = self.occupied_gap(first, obstacles)
        steps = max(1, math.ceil(math.dist(start, end) / .035))
        for i in range(1, steps + 1):
            t = i / steps
            pose = (start[0] + t * (end[0] - start[0]), start[1] + t * (end[1] - start[1]), yaw)
            margin = self.wall_violation(pose)
            if margin > 0 and (not allow_exit or margin >= wall):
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
        tolerance = TURN_SWEEP_TOLERANCE if tolerance is None else tolerance
        if self.occupied_gap((*point, yaw), obstacles) < .015:
            return False
        base = max(0., self.wall_violation((*point, old_yaw)))
        if base > tolerance:
            return False
        steps = math.ceil(abs(error) / .16)
        return all(self.wall_violation((*point, old_yaw + error * i / steps))
                   <= base + tolerance for i in range(steps + 1))

    def escape_turn(self, point, target, current, obstacles):
        """转不了身（贴墙、窄缝）时，找一个能转过来的短距离脱困点。

        只用于「长距离导航必须车头朝前」的场合：先短距离蹭出去一点（蟹行距离
        ≤ 22 cm），在那里把头转过来，再直着走完剩下的路程。
        """
        base = self.wall_violation((*point, current))
        for distance in (.10, .18, .26):
            # 先试「原地前后退」（航向不变，不算蟹行），再试侧向和斜向。
            for offset in (0., math.pi, math.pi / 2, -math.pi / 2,
                           math.pi / 4, -math.pi / 4, 3 * math.pi / 4, -3 * math.pi / 4):
                angle = current + offset
                hop = (point[0] + distance * math.cos(angle), point[1] + distance * math.sin(angle))
                if not (-.52 <= hop[0] <= .52 and -.53 <= hop[1] <= .49):
                    continue
                if self.wall_violation((*hop, current)) > base:
                    continue
                if not self.transit_clear(point, hop, current, obstacles, allow_exit=True):
                    continue
                if self.turn_clear(hop, current, target, obstacles):
                    return hop
        return None

    def path_legs(self, points, yaw, obstacles, start):
        """混合通行：短距离全向平移，长距离车头朝前。

        Mecanum 底盘能侧移，短程就该像 SLAM 里的全向底盘——**车头朝哪不影响往哪
        走**，`transit_duty` 把目标方向拆成「主轴 + 侧向」一起下发，不用为每一小段
        转身。但**超过半个场地的长距离仍然要求车头朝前**：
        - 侧移时四轮是 `f±l` 对打，长距离侧移等于四个电机互相较劲，效率低、轮子
          磨损大，也更容易被地面纹理带偏；
        - 长距离侧移撞到东西时车身是「横着」接触，导板和滚刷都不在受力方向。

        所以：`length >= LONG_TRAVEL` 先转到行进方向再走（转不动就短距离脱困），
        更短的段直接保持车头平移过去。推送前照旧由 `approach_legs` 的 `align()`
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
            # 最后一段尽量直接用推送航向收尾，省掉「贴到预推位置再原地转身」。
            # 但只有行进方向与推送航向大致同向（±75°）时才这么做，否则就成了倒车。
            target = heading
            if index_ == last and abs(wrap(yaw - heading)) <= math.radians(75):
                target = yaw
            error = abs(wrap(target - current))
            # 载物时不许倒着走（倒车会把物块倒出来），偏差超过 ~90° 就先掉头。
            # 空载时短距离直接倒过去更省事：多插一个转向就多一次
            # `turn_clear` 失败的机会，失败就等于整条路线被丢弃重规划。
            if error > math.radians(95) and self.carrying:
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
            legs.append(Leg(b, current, 'transit'))
        return legs

    def approach_legs(self, point, yaw, obstacles, deadline):
        x, y, old_yaw = self.pose
        start = (x, y)
        stages = [start, (clamp(x, -.40, .40), clamp(y, -.40, .40)), point]
        stages.extend((x + dx, y + dy) for distance in (.14, .23)
                      for dx, dy in ((distance, 0.), (-distance, 0.), (0., distance), (0., -distance)))
        stages = sorted(set(stages), key=lambda p: (math.dist(start, p) + math.dist(p, point), p != start))
        eligible = None

        def align(legs):
            """到点后转到推送航向；转不动就算这组点不可用。"""
            current = legs[-1].yaw if legs else old_yaw
            if abs(wrap(yaw - current)) < TURN_TOLERANCE:
                return legs
            if not self.turn_clear(point, current, yaw, obstacles):
                return None
            return legs + [Leg(point, yaw, 'turn')]

        # 最优先：先绕到「推送方向后方 12 cm」再对正直推，进场那一段就是前向，
        # 不用横着蹭进车道。其余两种 L 形和直连作为备选。
        behind_x, behind_y = world(-.12, 0., yaw)
        behind = (point[0] + behind_x, point[1] + behind_y)
        # **但车已经在绕行点前方时，这个绕行点是纯粹的倒退**：旧实现无条件把它
        # 放在第一个候选，于是车明明已经站在车道正后方（甚至在物块与绕行点之间），
        # 路线第一段还是「先倒退 7 cm、再前进 12 cm」，白跑一趟；载物时这一退
        # 还会被「不许垂直分界线倒车」拦掉。按车的实际位置判断，已经够靠前就
        # 不再绕。
        car_forward = local(self.pose[0] - point[0], self.pose[1] - point[1], yaw)[0]
        detour_first = car_forward < -.12
        for stage in stages:
            if time.monotonic() >= deadline:
                break
            middles = [(), ((stage[0], point[1]),), ((point[0], stage[1]),)]
            if detour_first:
                middles.insert(0, (behind,))
            for middle in middles:
                points = (start, stage, *middle, point) if stage != start else (start, *middle, point)
                legs = self.path_legs(points, yaw, obstacles, start)
                if legs is None:
                    continue
                if eligible is None:
                    eligible = points
                aligned = align(legs)
                if aligned is not None:
                    return aligned
        budget = min(.022, deadline - time.monotonic())
        if eligible is not None and budget > 0:
            stage = eligible[1]
            path = plan_path(stage, point, obstacles, budget=budget)
            if path:
                legs = self.path_legs((start, stage, *path), yaw, obstacles, start)
                if legs is not None:
                    aligned = align(legs)
                    if aligned is not None:
                        return aligned
        return None

    def push_candidates(self, group, yaw, now, *, wall=0):
        projected = []
        c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
        for block in group:
            forward, left = local(block.x, block.y, yaw)
            projected.append((block, forward, left, c * block.hx + s * block.hy,
                              s * block.hx + c * block.hy))
        lateral = [entry[2] for entry in projected]
        lanes = {round(clamp(left + offset, -.505, .487), 3) for left in lateral
                 for offset in (0., -.032, .032)}
        lanes.update(round((a + b) / 2, 3) for a in lateral for b in lateral
                     if abs(a - b) < .125 and -.505 <= (a + b) / 2 <= .487)
        if wall and yaw == NORTH:
            # `wall` 阶段的推送车道：优先贴侧墙那条，但**不能只给这一条**。
            # 旧实现把车道集合整个替换成 `{-WALL_LANES[wall], ...}`，于是只要
            # 剩下的红块不在贴墙那条线上（`clusters` 之后的常态），
            # `covered` 就是空集，`push_candidates` 一个候选都给不出——日志里
            # 表现为「当前无可达推送路线」，连续 3 次就把 `wall` 阶段跳过。
            # 贴墙车道排在前面（优先），其余按红块实际横向分布补上。
            wall_lane = -WALL_LANES[wall]
            lanes = {wall_lane, wall_lane + wall * .025} | lanes
        for lane in lanes:
            if yaw != NORTH and world(0., lane, yaw)[1] > -.025:
                continue
            # 东西向推到侧墙前留 36 mm；北向同样推到北墙前 36 mm（车心 +.469），
            # 而不是停在对方半区正中。见 NORTH_PUSH_FINISH 的说明。
            finish = NORTH_PUSH_FINISH if yaw == NORTH else abs(WALL_LANES[wall]) - PUSH_WALL_MARGIN
            covered = [(b, forward - hf, overlap) for b, forward, left, hf, hl in projected
                       if forward <= finish + .075 and (overlap :=
                           (min(lane + BRUSH_HALF, left + hl) - max(lane - BRUSH_HALF, left - hl))
                           / max(.005, 2 * hl)) >= .40]
            if not covered:
                continue
            # 推送起点 = 刷前那串物块的后沿再退 11.2 cm（助跑距离）。
            # **但不能为了凑固定助跑距离把车往后退**：旧实现无条件把起点定在
            # 「物块后沿 - 11.2 cm」，车明明已经站在车道正后方（甚至在物块与
            # 起点之间）时，路线第一段仍是「先倒退 7 cm、再前进 12 cm」，白跑
            # 一趟，载物时这一退还会被「不许垂直分界线倒车」拦掉。
            #
            # 收紧的方向必须是**往前**（起点变大），而且上限是「物块后沿」：
            # 起点一旦越过物块，车就从物块前面起步，全程推空气。
            rear = min(edge for _, edge, _ in covered)
            start = rear - .112
            if yaw == NORTH:
                start = min(start, -.135)
            forward_of_car, _lateral_of_car = local(self.pose[0], self.pose[1], yaw)
            if forward_of_car > start:
                # 车已经够靠前：只补够用的助跑，且**绝不越过物块后沿**。
                start = max(start, min(forward_of_car - .02, rear))
            entry, exit_point = world(start, lane, yaw), world(finish, lane, yaw)
            if start + .08 > finish or self.wall_violation((*entry, yaw)) or self.wall_violation((*exit_point, yaw)):
                continue
            benefit = sum(weight(block) * overlap ** 2 for block, _, overlap in covered)
            # **漏掉的块要计入代价。** 旧评分只看被覆盖块的权重和，于是
            # 「窄缝里只推到 2 块、但离车近」会赢过「宽车道推 6 块、要绕一下」——
            # 实机上就是车从两排物块**中间穿过去**：只擦到两侧各一块，
            # 剩下的被车身撞散，而且车自己容易被卡住。
            #
            # 这里按「这一团里有多少块没被这条车道覆盖」扣分：漏得越多扣越狠。
            # 权重用同一条 `weight()`，与收益同口径，避免大小块混算时失真。
            covered_ids = {id(block) for block, _, _ in covered}
            missed = sum(weight(block) for block in group if id(block) not in covered_ids)
            total = sum(weight(block) for block in group)
            # 覆盖率越低扣得越狠：全漏掉时 `benefit` 会被扣到 0 附近，
            # 只漏一两块的小幅扣分，不会把本来正确的车道否掉。
            coverage = 1. - (missed / total) if total > 0 else 1.
            key = (self.stage, wall, round(yaw, 2), round(lane / .065))
            if now - self.failures.get(key, -math.inf) < self.lane_memory(key):
                continue
            cost = .5 * math.dist(self.pose[:2], entry) + .15 * (finish - start)
            # 覆盖率平方：漏一半块 → 只剩 25% 收益，不足以赢过覆盖更全的车道。
            score = benefit * coverage ** 2 if self.stage == 'opening' else \
                benefit * coverage ** 2 / (1 + cost)
            if key == self.last_key:
                # 视线抖动或重新规划时，同样的收益下沿用上一条车道，画面不会
                # 每次规划都跳到另一条线上。
                score *= 1.15
            yield (round(score, 3), -cost), benefit, key, entry, exit_point, yaw, wall

    def push_clear(self, start, end, yaw, obstacles):
        length, _ = local(end[0] - start[0], end[1] - start[1], yaw)
        steps = max(1, math.ceil(length / .037))
        for i in range(steps + 1):
            dx, dy = world(length * i / steps, 0., yaw)
            pose = (start[0] + dx, start[1] + dy, yaw)
            if self.occupied_gap(pose, obstacles) < .012:
                return False
        return True

    def plan(self, now):
        pending = self.pending()
        if not pending:
            return None
        started = time.monotonic()
        obstacles = self.forecast_obstacles()
        focus_groups = [pending]
        if self.stage == 'clusters':
            # 团的选择要带滞回：一旦锁定了一团，下一轮还应优先它，否则
            # 「A 失败 → 失败记忆封住 A 的车道 → 改推 B → 3 s 后 A 解封 → 又回 A」
            # 会让车在两个端头之间来回跑。锁定在选中路线时就写入（见
            # raw_command），失败后仍保留；只有超时或连续失败到上限才放手。
            locked = not self.focus_expired(now)
            focus_groups = sorted(clusters(pending), key=lambda group: (
                locked and self.focus_matches(group),
                cluster_priority(group) / (1 + travel_cost(self.pose, group)),
                cluster_priority(group)), reverse=True)
        if obstacles:
            route = self.plan_route(now, focus_groups, obstacles, started + .14)
            if route is not None:
                return route
        route = self.plan_route(now, focus_groups, [], started + .28)
        if route is not None or self.stage != 'clusters':
            return route
        # 横向兜底：推不过中线时不必绕到固定的角上，从就近一侧沿横排推也行。
        # 只在本阶段的正规路线完全规划不出来时使用，成功率优先于收益。
        route = self.plan_route(now, focus_groups, [], started + .40, lateral=True)
        if route is not None:
            return route
        return self.plan_reposition(now, focus_groups[0], obstacles)

    def plan_reposition(self, now, group, obstacles):
        """Change approach when the current position cannot start any push."""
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
            return None
        _, _, point, key = min(choices)
        return Route((Leg(point, yaw, 'reposition'),), key, 0, (), 0.)

    def plan_route(self, now, focus_groups, obstacles, deadline, *, lateral=False):
        for group in focus_groups:
            if self.stage == 'opening':
                headings = ((0., 1), (math.pi, -1))
            elif self.stage == 'wall':
                headings = ((NORTH, self.wall),) if self.wall else ((NORTH, -1), (NORTH, 1))
            elif lateral:
                # 与 opening 同一套横推几何：沿红块所在横排朝一侧墙推过去，
                # 车道仍限制在己方半区（world(0, lane, yaw)[1] <= -.025）。
                headings = ((0., -1), (math.pi, 1))
            else:
                headings = ((NORTH, 0),)
            options = [entry for yaw, wall in headings for entry in self.push_candidates(group, yaw, now, wall=wall)]
            for _, benefit, key, start, end, yaw, wall in sorted(options, reverse=True):
                if time.monotonic() >= deadline:
                    return None
                if obstacles and not self.push_clear(start, end, yaw, obstacles):
                    continue
                legs = self.approach_legs(start, yaw, obstacles, deadline)
                if legs is None:
                    continue
                legs.append(Leg(end, yaw, 'push'))
                # 推送后的卸货后退：沿推送航向倒车 .25 m，把车底腔里的物块退到车体前面。
                #
                # 旧实现只退 .15 m，而且载物约束一拦就改成「沿推送方向横移」——
                # 横移根本不卸货，物块继续躺在腔里，下一条路线就把它带走。
                # 现在这一段是**专用卸货动作**，`reverse_unsafe()` 对
                # `unloading()` 一律放行（见那里的说明）。
                #
                # 边界占掉一部分时按 `unload_point()` 缩短；连 .06 m 都退不了
                # 就不加这一段，路线照常收尾（下一帧重新规划）。
                back = self.unload_point(end, yaw)
                if back is not None:
                    legs.append(Leg(back, yaw, 'retreat'))
                return Route(tuple(legs), key, wall, tuple((b.x, b.y) for b in group), benefit)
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

    def finish(self, now, reason, *, failed=False, blame_lane=True):
        """结束当前路线。

        阶段只在「成功完成」时前进；失败时留在本阶段重试，连续失败
        `STAGE_FAILURE_LIMIT` 次才跳过，避免一次 abort 就被当成完成、
        把没推的块算作已处理。`clusters` 清完后进入终态 `done`。
        """
        if self.route is not None:
            if failed or self.route.legs[0].mode == 'reposition':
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
                elif self.stage == 'clusters':
                    # 成功也锁一次，把计时续上；目标团位置以最新一帧为准。
                    self.focus = self.route.focus
                    self.focus_until = now + FOCUS_LOCK_S
                    self.focus_retries = 0
        if failed:
            # 规划不出路线同样算本阶段失败，不能因为 route 是 None 就漏计。
            self.stage_failures += 1
        leaving = self.stage
        advanced = False
        if not failed:
            advanced = self._advance_stage(now)
        elif self.stage_failures >= STAGE_FAILURE_LIMIT:
            # 失败到上限只允许「跳过本阶段」；`done` 不是可跳过的阶段，
            # 否则连推不动三次就把没清完的 clusters 当成清完，停到 90 秒结束。
            advanced = self._advance_stage(now, completed=False)
            self.stage_failures = 0 if advanced else STAGE_FAILURE_LIMIT
        self.route = None
        self.leg_index = 0
        self.phase = 'done' if self.complete else 'observe'
        self.after_scene = self.scene_time
        # 最后一阶段反复失败时退一步再选，别以 0.18 s 的周期刷屏重试。
        self.retry_at = now + (.8 if failed and not advanced and self.stage == 'clusters' else .18)
        self.blocked_since = None
        if advanced:
            self.event(now, f"{reason}（{leaving} → {self.stage}）")
        elif failed:
            self.event(now, f"{reason}（留在 {leaving} 阶段重试，"
                            f"连续失败 {self.stage_failures}/{STAGE_FAILURE_LIMIT}）")
        else:
            self.event(now, reason)

    def _advance_stage(self, now, *, completed=True):
        """按 opening → wall → clusters → done 推进；返回是否真的换了阶段。

        `completed=False` 表示这次是「连续失败、跳过本阶段」。`done` 是
        「己方红块已清完」的终态：失败跳不过去，推完一条路线但场上还有己方
        红块时也不能进——否则第一铲成功就整局停住，剩下七十秒全浪费。
        """
        try:
            index = STAGES.index(self.stage) + 1
        except ValueError:
            return False
        if index >= len(STAGES):
            return False          # 已在终态，没有下一阶段
        if STAGES[index] == 'done' and (not completed or self.pending()):
            return False
        self.stage = STAGES[index]
        if self.stage == 'done':
            self.complete = True
        return True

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
        self.route = None
        self.leg_index = 0
        self.blocked_since = None
        self.short_motion = False
        self.row_front_contact = False
        self.progress_pose, self.progress_time = self.pose, now
        # 恢复后必须等一张比暂停时更新的画面再规划。
        self.after_scene = self.scene_time
        self.phase = 'observe'
        self.event(now, reason)

    def safe(self, cmd, now, escape_push=False, *, horizon=MOTION_HORIZON_S):
        # 红块和对方车体允许接触，场地边界仍检查车身和转动后的投影。
        # horizon 必须传下去：父类默认按速度估出 0.325 s，65% 占空比就是 9.5 cm，
        # 贴墙时任何朝墙的指令都会被判「越界」，长距离导航因此反复 abort。
        # 父类的车心轴对齐框在这里关掉：本类已用 OUTLINE 角点模型判边界，
        # 两套模型并存时车心框更粗，会在贴墙和斜向移动时误拦。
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
        dx, dy = world(vx, vy, yaw)
        old_wall = self.wall_violation(self.pose)
        # 原地转向不改车心位置，允许四角扫出一点点（见 turn_clear）；平移仍按
        # 「不得比现在更靠墙」判。
        pivot = math.hypot(vx, vy) < .02 and abs(wz) > .12
        if pivot:
            # 转向的预测范围收到「还没转完的那点角度」以内。否则 0.25 s ×
            # 2.79 rad/s = 40° 的扫掠会把转到位之后的姿态也算成越界：贴墙时
            # 第一帧就被拦下，一局里反复回到「预测净空不足」。
            leg = None if self.route is None or self.leg_index >= len(self.route.legs) \
                else self.route.legs[self.leg_index]
            if leg is not None and leg.mode == 'turn':
                remaining = abs(wrap(leg.yaw - yaw))
                if remaining > 0:
                    horizon = min(horizon, max(.06, remaining / abs(wz)))
        limit = old_wall + (TURN_SWEEP_TOLERANCE if pivot else 0.)
        for t in (horizon / 3, 2 * horizon / 3, horizon):
            pose = (x + dx * t, y + dy * t, yaw + wz * t)
            margin = self.wall_violation(pose)
            if margin > 0 and margin > limit:
                return False
        return True

    def push_travel(self, leg):
        """这条推送段已经往前走了多远（沿推送航向）。"""
        if self.push_start is None:
            return 0.
        return local(self.pose[0] - self.push_start[0],
                     self.pose[1] - self.push_start[1], leg.yaw)[0]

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

    def blocks_in_front(self, leg, *, reach=.11, lateral=None, behind=None):
        """刷前（`reach` 以内、横向在刷宽内）有没有物块。

        推送段用来区分「确实在推块」和「推空气」：接近段的航点容差会让车越过
        目标物块几厘米，此时再往前推什么都推不到，但终点判据仍会把它当成功。

        `lateral` 可放宽横向判据：物块被推着走时会左右散开，用严格刷宽
        （13.4 cm）去判会频繁误报「刷前无块」，把正在进行的推送打断。

        **`reach` 必须足够大。** 物块被推着走时会滑到车前面，实测推送速度
        292 mm/s、帧间隔 172 ms，一帧就差 50 mm，间距很容易累积到 12 cm
        以上。旧实现用 11 cm（窗口上限 = reach + hx = 12 cm），一旦物块领先
        超过 12 cm 就判「刷前无块」，把正在进行的推送整条丢掉。

        **`behind` 允许把「已经收进车底腔」也算作有效推送。** 车底是球门状
        储存腔、前方没有挡板，物块被推进去之后就落到车体投影下方
        （`forward` 变成负数），相机从上方**看不到它**。这时如果仍要求
        「刷前必须看得见块」，就会在物块刚好被收进腔里的那一刻判「推空气」、
        丢掉整条路线——而这恰恰是推送成功的中间状态。
        2026-12-01 09:01 那局的证据：262.40s 还有 4 块，262.90s 只剩 1 块，
        263.10s 立刻 abort「刷前无物块」；整局 `retreat` 一次没执行。
        """
        span = BRUSH_HALF + .01 if lateral is None else lateral
        # `behind` 是「允许物块落在车心后方多远仍算有效」。默认 0 表示只认
        # 刷前（保持旧行为）；推送段传一个正值，把车底腔也算进来。
        back = 0. if behind is None else behind
        for block in self.blocks:
            forward, left = local(block.x - self.pose[0], block.y - self.pose[1], leg.yaw)
            if -back <= forward <= reach + block.hx and abs(left) <= span + block.hy:
                return True
        return False

    def pile_clearance(self, leg):
        """刷前那串物块的前沿离墙还有多远（负数为已经顶到墙）。

        以前只在 `opening` 阶段按**侧墙**算，北向推送（`wall` / `clusters`）根本
        不走这个判据，于是「物块已经贴到北墙、车还在往前顶」没有任何收敛条件。
        现在按推送航向选墙：北向看北墙，东西向看对应侧墙，`opening` 和北向
        用同一套「贴到墙前就停」的语义。
        """
        front, lane = local(*self.pose[:2], leg.yaw)
        intervals = []
        for block in self.blocks:
            forward, left = local(block.x, block.y, leg.yaw)
            if abs(lane - left) < BRUSH_HALF and forward >= front:
                intervals.append((forward - block.hx, forward + block.hx))
        reach = front + .075
        for low, high in sorted(intervals):
            if low > reach + .021:
                break
            reach = max(reach, high)
        if leg.yaw == NORTH:
            # 北向：墙在车体前方，`reach` 就是物块前沿的世界 y。
            wall = FENCE_INNER
        else:
            # 东西向横推：墙在侧向，物块被推到 |x| = 围栏内沿。
            wall = FENCE_INNER
        # 返回「物块前沿离围栏内沿还有多远」，所以就是围栏减去前沿。
        #
        # 历史写法是 `abs(WALL_LANES[wall]) + BRUSH_HALF - .008 - reach`：那串
        # 补偿量是为了把「车心车道位置」换算成「物块前沿位置」，在东西向刚好
        # 抵消成 .564（离围栏 3 cm，勉强能用）。但北向直接套用 `.505` 就错了——
        # 那是**车心**上限，物块前沿只到 .556，`wall_space` 先归零就把车停住，
        # 车心停在 +.47x，规划写的 +.500 永远到不了（问题四十一）。
        # 统一按围栏内沿算，两个方向语义一致，也不再有隐藏的补偿常数。
        return wall - reach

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
        goal = self.unload_point(self.pose[:2], leg.yaw)
        if goal is not None:
            legs = (*self.route.legs[:self.leg_index + 1], replace(next_leg, point=goal))
            self.route = replace(self.route, legs=legs)

    def step(self, now):
        self.short_motion = False
        if self.start_time is None:
            self.start_time = now
        if now - self.start_time >= self.duration:
            if self.phase != 'ended':
                self.phase = 'ended'
                limit = '限时' if math.isfinite(self.duration) else '手动结束'
                self.event(now, f'{limit}：禁止继续移动')
            return ZERO
        if (self.phase == 'ended' or self.complete or not self.valid or self.pose is None
                or not (-.02 <= now - self.scene_time <= .35)):
            return ZERO
        duty = self.raw_command(now)
        # 最后一道兜底：任何不合法的混控指令都在这里收成一条能发出去的。
        # `stream()` 会拒绝三轴和超限或四轮低于 60% 的指令，被拒的帧车一帧
        # 都不动，随后又停滞、又发同一条被拒指令——2026-12-01 07:18 那局
        # 320 次「指令被拒绝」、1152 次脱困就是这个死循环。
        duty = clamp_duty(duty)
        velocity = estimate_motion(duty)
        if not self.short_motion and self.safe(velocity, now):
            self.blocked_since = None
            return duty
        if self.safe(velocity, now, horizon=SHORT_HORIZON_S):
            self.short_motion = True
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

    def raw_command(self, now):
        self.row_front_contact = False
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
                    # 规划不出路线属于失败：不能当成「本阶段已完成」而推进阶段，
                    # 否则没推到的块会被算作已处理。连续失败到上限才跳过。
                    self.finish(now, '当前无可达推送路线，刷新分布后再选', failed=True)
                    return ZERO
                self.leg_index = 0
                self.progress_pose = self.pose
                self.progress_time = now
                self.recover_count, self.recover_until = 0, -math.inf
                if self.route.legs[0].mode == 'reposition':
                    self.event(now, '当前无可达推送路线，先换站位再规划')
                else:
                    self.event(now, f'{self.stage} 选定路线，预计覆盖 {self.route.count:.1f} 块')
            elif now >= self.retry_at and self.scene_time > self.after_scene:
                if self.complete:
                    self.phase = 'done'
                elif self.pending():
                    self.start_search(now)
                elif self.stage == 'clusters':
                    # 己方红块清完：进入终态，不再反复规划到 90 秒。
                    self.finish(now, '己方红块已清完')
                else:
                    self.phase = 'guard'
            return ZERO

        leg = self.route.legs[self.leg_index]
        self.phase = self.stage + '_' + leg.mode
        pushing = leg.mode == 'push'
        if pushing and self.push_start is None:
            self.push_start = self.pose[:2]
        elif not pushing:
            self.push_start = None
        # 正在脱困：先把这一小段脱困动作走完，不打断它。
        if now < self.recover_until:
            return self.recover_duty
        error = wrap(leg.yaw - self.pose[2])
        delta = (leg.point[0] - self.pose[0], leg.point[1] - self.pose[1])
        distance = math.hypot(*delta)
        forward, left = local(*delta, leg.yaw)
        # 推送段都要看「刷前那串物块离墙还有多远」：贴到墙就停，不许继续顶。
        # 以前只对 `opening` 生效，北向推送没有收敛条件。
        wall_space = self.pile_clearance(leg) if pushing else math.inf
        if leg.mode == 'turn':
            complete = abs(error) < TURN_TOLERANCE
        elif pushing:
            complete = forward < .011 or wall_space <= .008
            # 推送段刚起步却离最近的块还很远，说明车压根没退到物块后方——
            # 这是「推空气」的另一种形态：接近段用 3.5 cm 的航点容差停在物块
            # 前方，接着原地转向、往前推，物块留在原地，而终点判据照样把这条
            # 路线记成「推送完成」。实测 2026-12-01 集成回放就是这样。
            #
            # 判据放在「已经走过 6 cm」之后：`opening` 的第一段推送本来就从
            # 较远处起推（实测起点距最近物块 12 cm），起步瞬间没块是正常的。
            #
            # 横向 18 cm、纵向前伸 25 cm、纵向后伸 16 cm：
            #   - 物块被推着走会左右散开、也会滑到车前面（一帧就差 5 cm）；
            #   - 更关键的是**物块被收进车底腔后就看不见了**（`forward` 变负），
            #     而这正是推送成功的中间状态。旧实现要求 forward >= -1 cm，
            #     物块一进腔就判「刷前无块」、丢弃整条路线。
            # 09:01 那局的直接证据：262.40s 还有 4 块、pwm=(66,-3,-3) 正在推；
            # 262.90s 只剩 1 块；263.10s 立刻 abort「刷前无物块」。
            # `retreat` 全程 0 次。
            # 后伸取 16 cm：车体投影 rear 是 -155 mm，刚好覆盖车底腔；
            # 再大就会把「车远远推过去、物块落在身后」也当成有块。
            if (not complete and self.push_travel(leg) > .06
                    and not self.blocks_in_front(leg, reach=.25, lateral=.18, behind=.16)):
                self.abort(now, '刷前无物块，已越过目标块，重新选路', blame_lane=False)
                return ZERO
        else:
            wall_approach = self.stage == 'wall' and leg.mode == 'transit'
            tolerance = WALL_WAYPOINT_TOLERANCE if wall_approach else WAYPOINT_TOLERANCE
            # 推送前的最后一段不能容忍「差几厘米没到位」：3.5 cm 的航点容差
            # 会让车停在物块**前方** 1–3 cm 处，接着原地转向、然后往前推——
            # 推的全是空气，物块留在原地，而终点判据照样把这条路线记成成功。
            # 这正是「刚越过分界线就规划下一条路线、根本没推到墙根」的成因。
            #
            # 注意两件事：
            # 1. 中间可能夹一个 `turn`：实际路线是 `transit → turn → push`，
            #    所以要往后找有没有 push，不能只看下一段；
            # 2. 必须**覆盖**掉 `wall_approach` 的 3.5 cm，而不是只在
            #    「尚未判到位」时才收紧——否则 `wall` 阶段永远用宽容差，
            #    判据等于没写（实测车停在 2.97 cm 处就转进 turn 了）。
            if self.next_push_index() is not None:
                tolerance = min(tolerance, PUSH_ENTRY_TOLERANCE)
            if self.unloading():
                # 卸货后退必须真的退够：通用的 3 cm 航点容差会让车早停 3 cm，
                # `.25 - .03 = .22` 又掉回「物块还压在车体前沿下面」，等于没卸货。
                tolerance = min(tolerance, UNLOAD_TOLERANCE)
            complete = distance < tolerance
        if complete:
            unloading = self.unloading()
            if pushing:
                self.retreat_from_contact(leg)
            self.leg_index += 1
            self.progress_pose, self.progress_time = self.pose, now
            self.recover_count, self.recover_until = 0, -math.inf
            if unloading:
                # 倒车卸货段走完：物块已经被退到车体前面（墙根）。
                self.unload_done(now)
            if self.leg_index == len(self.route.legs):
                reason = '已换站位，按新画面规划' if leg.mode == 'reposition' else '推送结束，按新画面复查剩余红块'
                self.update_carry_estimate()
                self.finish(now, reason)
            return ZERO
        turn_duty = correction(error, .03, 3)
        # 卡住的判据要宽：车只要还在动就别判死。机器人被块堆、围栏轻微顶住是
        # 常态，2.6 s / 2.5 cm 这种门槛会把「慢但确实在挪」的情况也判成失败。
        if pushing:
            progress, _ = local(self.pose[0] - self.progress_pose[0], self.pose[1] - self.progress_pose[1], leg.yaw)
            moved = progress > .010
        else:
            moved = (math.dist(self.pose[:2], self.progress_pose[:2]) > .015 or
                     abs(wrap(self.pose[2] - self.progress_pose[2])) > .05)
        if moved:
            self.progress_pose, self.progress_time = self.pose, now
        elif now - self.progress_time > (STALL_PUSH_S if pushing else STALL_TRANSIT_S):
            # 先脱困再判死：原地小幅后退/转身换个接触点，同一路线继续试。
            # 只有连续脱困 RECOVER_LIMIT 次仍然不动，才丢弃这条路线。
            self.recover_count += 1
            if self.recover_count > RECOVER_LIMIT:
                self.recover_count = 0
                self.abort(now, '路线进度停滞，停车并重新选择')
                return ZERO
            self.recover_until = now + RECOVER_S
            self.recover_duty = self.recovery_duty(pushing)
            self.progress_pose, self.progress_time = self.pose, now
            self.event(now, f'路线进度停滞，原地脱困（第 {self.recover_count}/{RECOVER_LIMIT} 次）')
            return self.recover_duty
        if leg.mode == 'turn':
            # 执行阶段比规划阶段多给 50% 余量：规划是按目标点算过的，实车到位
            # 后可能偏几厘米，同一判据翻脸就会把已经在转的车又停下重来。
            if not self.turn_clear(self.pose[:2], self.pose[2], leg.yaw, (),
                                   tolerance=TURN_SWEEP_TOLERANCE * 1.5):
                self.abort(now, '围栏限制转向，换站位后重新选择', blame_lane=False)
                return ZERO
            # 快转到位时减速，避免转过头来回摆：误差 < 0.35 rad 用最低占空比，
            # 否则用 TURN_DUTY。全向底盘原地转的角速度约 2.8 rad/s，不减速就会
            # 「转过去 → 转回来」来回抖。
            self.short_motion = abs(error) < .35
            duty = MIN_WHEEL_PWM if self.short_motion else TURN_DUTY
            return (0, 0, duty if error > 0 else -duty)
        if pushing:
            # 航向偏了先纠正，不要丢弃整条路线。以前偏 0.34 rad（19°）就 abort，
            # 而修正量只给 ±3，等于「偏一点就把整条路线扔掉重规划」——实机上就
            # 表现为「走完一个点又换一条路线」。现在把转向量按偏差放大到 ±12，
            # 只有偏到 40° 以上（这条推送真的走歪了）才重规划。
            if abs(error) > .70:
                self.abort(now, '推送航向偏离过大，停车并重新选择', blame_lane=False)
                return ZERO
            turn_duty = correction(error, .03, min(12, max(3, int(abs(error) * 30))))
            self.row_front_contact = True
            left_duty = correction(left, .01, 3)
            duty = MIN_WHEEL_PWM + abs(left_duty) + abs(turn_duty)
            self.short_motion = min(forward, wall_space) < .06
            return (duty, left_duty, turn_duty)
        forward, left = local(*delta, self.pose[2])
        self.short_motion = distance < .08
        forward_first = abs(forward) >= abs(left)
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
        if (min(abs(forward), abs(left)) > .012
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
