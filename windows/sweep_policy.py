"""Windows 实车的首轮沿墙清扫和红块集群清理。坐标以己方为 y < 0。"""

from copy import copy
from dataclasses import dataclass, replace
import math
import threading
import time

from sweep_robot.competition_policy import CompetitionPolicy, NORTH, clamp, gap, plan_path, wrap
from chassis_link import MIN_WHEEL_PWM


# Fiducial-relative outline in (forward, left) metres, also used by vision.
OUTLINE = ((.058, -.053), (.058, .058), (-.012, .058), (-.012, .103),
           (-.155, .103), (-.155, -.077), (-.012, -.077), (-.012, -.053))
WALL_LANES = {-1: -.487, 1: .505}
BRUSH_HALF = .067
ZERO = (0, 0, 0)
TURN_TOLERANCE = .075
WAYPOINT_TOLERANCE = .030
WALL_WAYPOINT_TOLERANCE = .035
REPOSITION_RETRY_S = 6.
# 清扫阶段顺序；`done` 是终态，进去就不再规划。阶段只在成功完成时前进，
# 连续失败 STAGE_FAILURE_LIMIT 次才跳过本阶段。
STAGES = ('opening', 'wall', 'clusters', 'done')
STAGE_FAILURE_LIMIT = 3

# 混控时主轴预留 5 个百分点，供横向和转向纠偏使用。
TRAVEL_DUTY = MIN_WHEEL_PWM + 5
TURN_DUTY = MIN_WHEEL_PWM + 2
SHORT_LEASE_S = .080
MOTION_HORIZON_S = .250
SHORT_HORIZON_S = SHORT_LEASE_S + .100  # 与常规 150 ms 租期使用相同的滑行余量。


def estimate_motion(duty):
    """Approximate body velocity for the field clearance checks."""
    forward, left, turn = duty
    # 用历史最快轮速和车体运动标定估计满占空比速度，并向上取整。
    return forward * .0045, left * .0038, turn * .045


def correction(error, tolerance, duty):
    if abs(error) <= tolerance:
        return 0
    return duty if error > 0 else -duty


def transit_duty(forward, left, turn_duty, *, forward_first, short):
    primary, secondary = (forward, left) if forward_first else (left, forward)
    correction_duty = correction(secondary, .012, 2)
    main_duty = MIN_WHEEL_PWM + abs(correction_duty) + abs(turn_duty) if short else TRAVEL_DUTY
    main_duty = main_duty if primary > 0 else -main_duty
    translation = (main_duty, correction_duty) if forward_first else (correction_duty, main_duty)
    return (*translation, turn_duty)


def local(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return c * x + s * y, -s * x + c * y


def world(forward, left, yaw):
    return local(forward, left, -yaw)


def weight(block):
    return clamp(block.hx * block.hy / .0001, 1., 6.)


def clusters(blocks):
    """Group connected red regions by the gap between their bounding boxes."""
    remaining = list(blocks)
    groups = []
    while remaining:
        group = [remaining.pop(0)]
        for a in group:
            for b in remaining[:]:
                dx = max(0., abs(a.x - b.x) - a.hx - b.hx)
                dy = max(0., abs(a.y - b.y) - a.hy - b.hy)
                if math.hypot(dx, dy) <= .055:
                    group.append(b)
                    remaining.remove(b)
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


@dataclass(frozen=True)
class Leg:
    point: tuple[float, float]
    yaw: float
    mode: str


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
        self.seam_bias = 0.
        self.after_scene = -math.inf
        self.retry_at = -math.inf
        self.job_started = None
        self.row_front_contact = False
        self.short_motion = False

    def update(self, scene):
        super().update(scene)
        if self.valid and scene['stamp'] == self.scene_time:
            self.seam_bias = scene.get('seam_bias', 0.)

    def pending(self):
        return [block for block in self.blocks if block.own]

    def wall_violation(self, pose):
        x, y, yaw = pose
        limit = .594
        corners = (world(forward, left, yaw) for forward, left in OUTLINE)
        return max(0., abs(x) - .515, -.548 - y, y - .505,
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

    def turn_clear(self, point, old_yaw, yaw, obstacles):
        error = wrap(yaw - old_yaw)
        if abs(error) < TURN_TOLERANCE:
            return True
        if self.occupied_gap((*point, yaw), obstacles) < .015:
            return False
        steps = math.ceil(abs(error) / .16)
        return all(self.wall_violation((*point, old_yaw + error * i / steps)) == 0
                   for i in range(steps + 1))

    def approach_legs(self, point, yaw, obstacles, deadline):
        x, y, old_yaw = self.pose
        start = (x, y)
        stages = [start, (clamp(x, -.40, .40), clamp(y, -.40, .40)), point]
        stages.extend((x + dx, y + dy) for distance in (.14, .23)
                      for dx, dy in ((distance, 0.), (-distance, 0.), (0., distance), (0., -distance)))
        stages = sorted(set(stages), key=lambda p: (math.dist(start, p) + math.dist(p, point), p != start))
        eligible = None
        for stage in stages:
            if time.monotonic() >= deadline:
                break
            if not self.turn_clear(stage, old_yaw, yaw, obstacles):
                continue
            if stage != start and not self.transit_clear(start, stage, old_yaw, obstacles, allow_exit=True):
                continue
            entry = [Leg(stage, old_yaw, 'transit')] if stage != start else []
            if abs(wrap(yaw - old_yaw)) >= TURN_TOLERANCE:
                entry.append(Leg(stage, yaw, 'turn'))
            if eligible is None:
                eligible = stage, entry
            approaches = [(), ((stage[0], point[1]),), ((point[0], stage[1]),)]
            for middle in approaches:
                points = (stage, *middle, point)
                legs = self.path_legs(points, yaw, obstacles, start)
                if legs is not None:
                    return entry + legs
        budget = min(.022, deadline - time.monotonic())
        if eligible is not None and budget > 0:
            stage, entry = eligible
            path = plan_path(stage, point, obstacles, budget=budget)
            if path:
                legs = self.path_legs((stage, *path), yaw, obstacles, start)
                if legs is not None:
                    return entry + legs
        return None

    def path_legs(self, points, yaw, obstacles, start):
        legs = []
        for a, b in zip(points, points[1:]):
            if a != b:
                if not self.transit_clear(a, b, yaw, obstacles, allow_exit=a == start):
                    return None
                legs.append(Leg(b, yaw, 'transit'))
        return legs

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
            lanes = {-WALL_LANES[wall], -WALL_LANES[wall] + wall * .025}
        for lane in lanes:
            if yaw != NORTH and world(0., lane, yaw)[1] > -.025:
                continue
            finish = .26 if yaw == NORTH else abs(WALL_LANES[wall]) - .036
            covered = [(b, forward - hf, overlap) for b, forward, left, hf, hl in projected
                       if forward <= finish + .075 and (overlap :=
                           (min(lane + BRUSH_HALF, left + hl) - max(lane - BRUSH_HALF, left - hl))
                           / max(.005, 2 * hl)) >= .40]
            if not covered:
                continue
            start = min(edge for _, edge, _ in covered) - .112
            if yaw == NORTH:
                start = min(start, -.135)
            entry, exit_point = world(start, lane, yaw), world(finish, lane, yaw)
            if start + .08 > finish or self.wall_violation((*entry, yaw)) or self.wall_violation((*exit_point, yaw)):
                continue
            benefit = sum(weight(block) * overlap ** 2 for block, _, overlap in covered)
            key = (self.stage, wall, round(yaw, 2), round(lane / .065))
            if now - self.failures.get(key, -math.inf) < 3.:
                continue
            cost = .5 * math.dist(self.pose[:2], entry) + .15 * (finish - start)
            score = benefit if self.stage == 'opening' else benefit / (1 + cost)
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
            focus_groups = sorted(clusters(pending), key=lambda group: (
                any(math.dist((b.x, b.y), seed) < .085 for b in group for seed in self.focus),
                cluster_priority(group), -min(math.dist(self.pose[:2], (b.x, b.y)) for b in group)), reverse=True)
        if obstacles:
            route = self.plan_route(now, focus_groups, obstacles, started + .14)
            if route is not None:
                return route
        route = self.plan_route(now, focus_groups, [], started + .28)
        if route is not None or self.stage != 'clusters':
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

    def plan_route(self, now, focus_groups, obstacles, deadline):
        for group in focus_groups:
            if self.stage == 'opening':
                headings = ((0., 1), (math.pi, -1))
            elif self.stage == 'wall':
                headings = ((NORTH, self.wall),) if self.wall else ((NORTH, -1), (NORTH, 1))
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
                dx, dy = world(-.15, 0., yaw)
                back = (end[0] + dx, end[1] + dy)
                if not self.wall_violation((*back, yaw)):
                    legs.append(Leg(back, yaw, 'retreat'))
                return Route(tuple(legs), key, wall, tuple((b.x, b.y) for b in group), benefit)
        return None

    def start_search(self, now):
        snapshot = copy(self)
        snapshot.failures = self.failures.copy()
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

    def finish(self, now, reason, *, failed=False):
        """结束当前路线。

        阶段只在「成功完成」时前进；失败时留在本阶段重试，连续失败
        `STAGE_FAILURE_LIMIT` 次才跳过，避免一次 abort 就被当成完成、
        把没推的块算作已处理。`clusters` 清完后进入终态 `done`。
        """
        if self.route is not None:
            if failed or self.route.legs[0].mode == 'reposition':
                self.failures[self.route.key] = now
            else:
                self.stage_failures = 0
                if self.stage == 'opening':
                    self.wall = self.route.wall
                elif self.stage == 'clusters':
                    self.focus = self.route.focus
        if failed:
            # 规划不出路线同样算本阶段失败，不能因为 route 是 None 就漏计。
            self.stage_failures += 1
        leaving = self.stage
        advanced = False
        if not failed:
            advanced = self._advance_stage(now)
        elif self.stage_failures >= STAGE_FAILURE_LIMIT:
            advanced = self._advance_stage(now)
            self.stage_failures = 0
        self.route = None
        self.leg_index = 0
        self.phase = 'done' if self.complete else 'observe'
        self.after_scene = self.scene_time
        self.retry_at = now + .18
        self.blocked_since = None
        if advanced:
            self.event(now, f"{reason}（{leaving} → {self.stage}）")
        elif failed:
            self.event(now, f"{reason}（留在 {leaving} 阶段重试，"
                            f"连续失败 {self.stage_failures}/{STAGE_FAILURE_LIMIT}）")
        else:
            self.event(now, reason)

    def _advance_stage(self, now):
        """按 opening → wall → clusters → done 推进；返回是否真的换了阶段。"""
        try:
            index = STAGES.index(self.stage) + 1
        except ValueError:
            return False
        if index >= len(STAGES):
            return False          # 已在终态，没有下一阶段
        self.stage = STAGES[index]
        if self.stage == 'done':
            self.complete = True
        return True

    def abort(self, now, reason):
        self.finish(now, reason, failed=True)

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
        if not super().safe(cmd, now, escape_push=escape_push, check_obstacles=False, check_blocks=False):
            return False
        if not any(cmd):
            return True
        x, y, yaw = self.pose
        vx, vy, wz = cmd
        dx, dy = world(vx, vy, yaw)
        old_wall = self.wall_violation(self.pose)
        for t in (horizon / 3, 2 * horizon / 3, horizon):
            pose = (x + dx * t, y + dy * t, yaw + wz * t)
            margin = self.wall_violation(pose)
            if margin > 0 and (margin >= old_wall or abs(wz) > .12):
                return False
        return True

    def pile_clearance(self, leg):
        """Distance to the wall for the train of blocks connected to the brush."""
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
        # Keep the leading edge within the northbound brush's reach at this wall.
        return abs(WALL_LANES[self.route.wall]) + BRUSH_HALF - .008 - reach

    def retreat_from_contact(self, leg):
        if self.leg_index + 1 == len(self.route.legs):
            return
        next_leg = self.route.legs[self.leg_index + 1]
        if next_leg.mode != 'retreat':
            return
        dx, dy = world(-.15, 0., leg.yaw)
        goal = (self.pose[0] + dx, self.pose[1] + dy)
        if not self.wall_violation((*goal, leg.yaw)):
            legs = (*self.route.legs[:self.leg_index + 1], replace(next_leg, point=goal))
            self.route = replace(self.route, legs=legs)

    def step(self, now):
        self.short_motion = False
        if self.start_time is None:
            self.start_time = now
        if now - self.start_time >= self.duration:
            if self.phase != 'ended':
                self.phase = 'ended'
                self.event(now, '90 秒比赛结束，禁止继续移动')
            return ZERO
        if (self.phase == 'ended' or self.complete or not self.valid or self.pose is None
                or not (-.02 <= now - self.scene_time <= .35)):
            return ZERO
        duty = self.raw_command(now)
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
            self.abort(now, '预测净空不足，停车后重新规划')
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
                if self.route is None:
                    # 规划不出路线属于失败：不能当成「本阶段已完成」而推进阶段，
                    # 否则没推到的块会被算作已处理。连续失败到上限才跳过。
                    self.finish(now, '当前无可达推送路线，刷新分布后再选', failed=True)
                    return ZERO
                self.leg_index = 0
                self.progress_pose = self.pose
                self.progress_time = now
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
        error = wrap(leg.yaw - self.pose[2])
        delta = (leg.point[0] - self.pose[0], leg.point[1] - self.pose[1])
        distance = math.hypot(*delta)
        forward, left = local(*delta, leg.yaw)
        wall_space = self.pile_clearance(leg) if self.stage == 'opening' and pushing else math.inf
        if leg.mode == 'turn':
            complete = abs(error) < TURN_TOLERANCE
        elif pushing:
            complete = forward < .011 or wall_space <= .008
        else:
            wall_approach = self.stage == 'wall' and leg.mode == 'transit'
            tolerance = WALL_WAYPOINT_TOLERANCE if wall_approach else WAYPOINT_TOLERANCE
            complete = distance < tolerance
        if complete:
            if pushing:
                self.retreat_from_contact(leg)
            self.leg_index += 1
            self.progress_pose, self.progress_time = self.pose, now
            if self.leg_index == len(self.route.legs):
                reason = '已换站位，按新画面规划' if leg.mode == 'reposition' else '推送结束，按新画面复查剩余红块'
                self.finish(now, reason)
            return ZERO
        turn_duty = correction(error, .03, 3)
        if pushing:
            progress, _ = local(self.pose[0] - self.progress_pose[0], self.pose[1] - self.progress_pose[1], leg.yaw)
            moved = progress > .015
        else:
            moved = (math.dist(self.pose[:2], self.progress_pose[:2]) > .025 or
                     abs(wrap(self.pose[2] - self.progress_pose[2])) > .09)
        if moved:
            self.progress_pose, self.progress_time = self.pose, now
        elif now - self.progress_time > (4. if pushing else 2.6):
            self.abort(now, '路线进度停滞，停车并重新选择')
            return ZERO
        if leg.mode == 'turn':
            if not self.turn_clear(self.pose[:2], self.pose[2], leg.yaw, ()):
                self.abort(now, '围栏限制转向，换站位后重新选择')
                return ZERO
            self.short_motion = abs(error) < .22
            duty = MIN_WHEEL_PWM if self.short_motion else TURN_DUTY
            return (0, 0, duty if error > 0 else -duty)
        if pushing:
            if abs(error) > .34:
                self.abort(now, '推送航向偏离，停车并重新选择')
                return ZERO
            self.row_front_contact = True
            left_duty = correction(left, .01, 3)
            duty = MIN_WHEEL_PWM + abs(left_duty) + abs(turn_duty)
            self.short_motion = min(forward, wall_space) < .06
            return (duty, left_duty, turn_duty)
        forward, left = local(*delta, self.pose[2])
        self.short_motion = distance < .08
        forward_first = abs(forward) >= abs(left)
        duty = transit_duty(forward, left, turn_duty, forward_first=forward_first, short=self.short_motion)
        if (min(abs(forward), abs(left)) > .012
                and not self.safe(estimate_motion(duty), now, horizon=SHORT_HORIZON_S)):
            self.short_motion = True
            return transit_duty(forward, left, turn_duty, forward_first=not forward_first, short=True)
        return duty
