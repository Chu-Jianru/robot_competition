"""Offline route selection and front-push execution for the Windows task."""

import math
import unittest
from unittest import mock

from chassis_link import STREAM_SEND_MARGIN_S, wheel_pwm
from run_task import SweepPolicy, can_start
from sweep_policy import (BRUSH_HALF, BRUSH_REACH, CLUSTER_MAX_SPAN, CORNER_DUTY,
                          DELIVERY_MIN_Y, FENCE_INNER, FOCUS_RETRY_LIMIT, LANE_MEMORY_MAX_S, LANE_MEMORY_S,
                          MIN_WHEEL_PWM, NORTH, NORTH_PUSH_FINISH, OPENING_PUSH_FINISH, OUTLINE,
                          PUSH_ENTRY_TOLERANCE, RECOVER_LIMIT, SHORT_LEASE_S,
                          TRAVEL_DUTY, TURN_DUTY, TURN_SWEEP_TOLERANCE, UNLOAD_CLEAR,
                          UNLOAD_RETREAT, UNLOAD_TOLERANCE, WALL_PLAN_SCALE, WALL_WAYPOINT_TOLERANCE,
                          ZERO, Leg, Route, clamp_duty, cluster_priority, clusters,
                          estimate_motion, legal_duty, local, merge_collinear, transit_duty,
                          travel_cost, world, wrap)
from sweep_robot.competition_policy import Object


def scene(pose, blocks, stamp=0., obstacles=(), seam_bias=0.):
    return dict(valid=True, robot=pose, stamp=stamp, seam_bias=seam_bias,
                blocks=[(x, y, .01, .01, y < 0.) for x, y in blocks], obstacles=obstacles)


class SynchronousSweep(SweepPolicy):
    def start_search(self, now):
        self.job_started = now
        self.planning_result = (self.plan(now),)


class SweepPolicyTest(unittest.TestCase):
    def test_pause_drops_the_route_but_keeps_the_sweep_stage(self):
        """暂停只丢运动计划；阶段、墙面、群目标和失败记忆都要留着。"""
        policy = SynchronousSweep(duration=90.)
        policy.update(scene((0., -.2, 0.), [(0., -.3)], stamp=1.))
        policy.stage, policy.wall, policy.focus = 'wall', 2, ((.1, -.1),)
        policy.failures = {('k',): 4.2}
        policy.planning_token = 3
        policy.route = Route(legs=(Leg((0., -.4), 0., 'push'),), key=('k',), wall=2,
                             focus=(), count=2.)
        policy.phase = 'wall_push'
        policy.drop_route(2.0, '测试暂停')
        self.assertIsNone(policy.route)
        self.assertEqual(policy.leg_index, 0)
        self.assertEqual(policy.phase, 'observe')
        self.assertEqual(policy.stage, 'wall')
        self.assertEqual(policy.wall, 2)
        self.assertEqual(policy.focus, ((.1, -.1),))
        self.assertEqual(policy.failures, {('k',): 4.2})
        self.assertGreater(policy.planning_token, 3)
        self.assertEqual(policy.after_scene, policy.scene_time)
        self.assertIn('测试暂停', policy.reason)

    def test_start_accepts_either_half_and_any_heading_inside_survey(self):
        for pose in ((-.50, -.05, -NORTH), (.25, .24, -1.), (.02, 0., math.pi)):
            self.assertTrue(can_start(scene(pose, [])))
        # 明确在场外（超出 tag 视差容差）时仍拒绝发车。
        self.assertFalse(can_start(scene((0., .80, 0.), [], seam_bias=.02)))
        self.assertFalse(can_start(scene((.75, 0., 0.), [], seam_bias=.0)))

    def test_start_tolerates_the_roof_tag_parallax_at_the_wall(self):
        """贴墙时 tag 会被投影到四边形外一点，不能因此拒绝发车。"""
        # 刚越过边界 30 mm：属于视差，可以发车。
        self.assertTrue(can_start(scene((0., .63, 0.), [])))
        self.assertTrue(can_start(scene((0., 0., 0.), [], seam_bias=-.03)))
        # 超出 60 mm 视差容差就不再接受。
        self.assertFalse(can_start(scene((0., .67, 0.), [])))

    def test_compact_group_outweighs_equal_count_spread_group(self):
        tight = [Object(-.26, -.15), Object(-.24, -.16), Object(-.22, -.17)]
        loose = [Object(.19, -.15), Object(.24, -.18), Object(.29, -.21)]
        self.assertEqual(clusters(tight + loose), [tight, loose])
        self.assertGreater(cluster_priority(tight), cluster_priority(loose))

    def test_dense_group_has_priority_until_its_push_corridor_is_blocked(self):
        p = SweepPolicy()
        p.stage = 'clusters'
        blocks = [(-.25, -.12), (-.23, -.155), (-.205, -.18), (.21, -.15)]
        p.update(scene((.32, -.23, 0.), blocks))
        route = p.plan(0.)
        self.assertEqual(set(route.focus), set(blocks[:3]))
        self.assertGreater(next(leg for leg in route.legs if leg.mode == 'push').point[1], .15)
        p.update(scene((.32, -.23, 0.), blocks, 1., [(-.22, .15, .07, .08)]))
        alternative = p.plan(1.)
        self.assertEqual(alternative.focus, (blocks[-1],))

    def test_plans_a_push_when_the_only_corridor_contains_an_obstacle(self):
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((.32, -.23, 0.), [(-.23, -.15)], obstacles=[(-.23, .10, .07, .08)]))
        self.assertIsNone(p.plan_route(0., [p.pending()], p.forecast_obstacles(), math.inf))
        route = p.plan(0.)
        self.assertEqual(route.focus, ((-.23, -.15),))

    def test_new_obstacle_allows_turn_and_motion_but_wall_still_limits_motion(self):
        p = SweepPolicy()
        p.update(scene((0., -.22, 0.), [], obstacles=[(.07, -.22, .06, .07)]))
        p.route = Route((Leg(p.pose[:2], NORTH, 'turn'),), (), 0, (), 1.)
        p.progress_pose, p.progress_time = p.pose, 0.
        self.assertGreater(p.step(0.)[2], 0.)
        self.assertTrue(p.safe((.2, 0., 0.), 0.))
        p.update(scene((.56, -.22, 0.), [], stamp=.1))
        self.assertFalse(p.safe((.2, 0., 0.), .1))

    def test_turn_near_red_blocks_is_allowed_but_wall_still_blocks_it(self):
        p = SweepPolicy()
        p.update(scene((.55, -.25, NORTH), [(.05, -.14)]))
        self.assertFalse(p.turn_clear(p.pose[:2], NORTH, math.pi, []))
        p.update(scene((.03, -.24, NORTH), [(.05, -.14)], stamp=.1))
        self.assertTrue(p.turn_clear(p.pose[:2], NORTH, 0., []))
        p.stage = 'clusters'
        p.route = Route((Leg(p.pose[:2], 0., 'turn'),), (), 0, (), 1.)
        p.progress_pose, p.progress_time = p.pose, .1
        self.assertLess(p.step(.1)[2], 0.)

    def test_transit_allows_contact_with_blocks_and_still_checks_walls(self):
        p = SweepPolicy()
        p.update(scene((0., -.25, 0.), [(.12, -.25)]))
        self.assertTrue(p.transit_clear(p.pose[:2], (.25, -.25), 0., []))
        self.assertTrue(p.safe((.24, 0., 0.), 0.))
        p.update(scene((.55, -.25, 0.), [], stamp=.1))
        self.assertFalse(p.safe((.24, 0., 0.), .1))
        self.assertTrue(p.safe((-.24, 0., 0.), .1))

    def test_a_parked_car_can_pivot_away_from_the_wall(self):
        """贴墙停车时轮廓模型已越界几毫米，不能因此禁止原地转向，否则车永远卡住。

        2026-12-01 02:37 的实机日志就是这种情况：每条路线都在第一段 turn 上报
        「围栏限制转向 / 预测净空不足」，一局 90 秒反复重试。
        """
        p = SweepPolicy()
        p.update(scene((-.42, -.412, 0.), []))
        # 起步姿态本身没有越界，但转向途中四角会扫出约 12 mm（30° 附近）。
        sweep = max(p.wall_violation((-.42, -.412, math.radians(d)), scale=1.) for d in range(0, 91, 5))
        self.assertGreater(sweep, .008)
        self.assertLess(sweep, TURN_SWEEP_TOLERANCE)
        self.assertTrue(p.turn_clear(p.pose[:2], 0., NORTH, ()))
        p.stage = 'clusters'
        p.route = Route((Leg(p.pose[:2], NORTH, 'turn'),), ('k',), 0, (), 1.)
        p.progress_pose, p.progress_time = p.pose, 0.
        self.assertNotEqual(p.step(0.)[2], 0.)                    # 转向真的发得出去

    def test_a_deep_boundary_violation_still_refuses_to_turn(self):
        p = SweepPolicy()
        p.update(scene((-.55, -.52, 0.), []))
        self.assertGreater(p.wall_violation(p.pose), TURN_SWEEP_TOLERANCE)
        self.assertFalse(p.turn_clear(p.pose[:2], 0., NORTH, ()))
        self.assertFalse(p.safe((0., 0., 2.79), 0.))

    def test_safety_uses_the_given_horizon_not_a_speed_estimate(self):
        """父类按速度估出 0.325 s，65% 占空比就是 9.5 cm；贴墙时会误拦合法前向。

        2026-12-01 现场就是被这一条卡住：`clusters_transit` 里明明有净空，
        却每 0.7 s 报一次「预测净空不足」。
        """
        p = SweepPolicy()
        p.update(scene((-.55, -.36, -2.28), []))
        velocity = estimate_motion((65, 2, 0))
        self.assertFalse(p.safe(velocity, 0.))                      # 0.25 s 预测
        self.assertTrue(p.safe(velocity, 0., horizon=.18))          # 实际租期内的行程

    def test_translation_can_contact_the_fence_before_the_tag_limit(self):
        p = SweepPolicy()
        p.update(scene((.52, -.25, 0.), []))
        self.assertGreater(p.wall_violation((.55, -.25, 0.), scale=1.), 0.)
        self.assertEqual(p.wall_violation((.55, -.25, 0.)), 0.)
        self.assertTrue(p.safe((.24, 0., 0.), 0.))
        p.update(scene((.55, -.25, 0.), [], stamp=.1))
        self.assertFalse(p.safe((.24, 0., 0.), .1))
        self.assertTrue(p.safe((-.24, 0., 0.), .1))

    def test_long_travel_never_crabs_sideways(self):
        """超过半个场地的长距离必须车头朝前：转不动就先短距离脱困，不许横着挪过去。"""
        p = SweepPolicy()
        p.update(scene((.48, -.20, NORTH), []))
        legs = p.path_legs(((.48, -.20), (-.12, -.20)), 0., [], (.48, -.20))
        self.assertIsNotNone(legs)
        # 要么原地先转（turn→transit），要么先短距离脱困再转（transit→turn→transit）。
        self.assertIn([leg.mode for leg in legs],
                      (['turn', 'transit'], ['transit', 'turn', 'transit']))
        long_leg = legs[-1]
        self.assertAlmostEqual(abs(long_leg.yaw), math.pi, places=3)   # 车头朝西，正着走
        if legs[0].mode == 'transit':
            self.assertLessEqual(math.dist((.48, -.20), legs[0].point), .27)   # 脱困段很短

    def test_a_short_leg_may_still_crab_when_turning_is_blocked(self):
        """短段转不动时允许蟹行兜底，不能因此把整条接近路线判死。"""
        p = SweepPolicy()
        p.update(scene((.55, -.42, NORTH), []))
        self.assertFalse(p.turn_clear(p.pose[:2], NORTH, math.pi, ()))
        legs = p.path_legs(((.55, -.42), (.42, -.42)), math.pi, [], (.55, -.42))
        self.assertIsNotNone(legs)

    def test_long_leg_gives_up_rather_than_crabbing(self):
        """顶在死角、连脱困点都找不到时，长距离段宁可判不可达，也不横着蹭。"""
        p = SweepPolicy()
        p.update(scene((.50, -.52, NORTH), []))
        # 让所有脱困点都转不动：把整个场地判成越界。
        with mock.patch.object(p, "turn_clear", return_value=False):
            legs = p.path_legs(((.50, -.52), (-.10, -.30)), 0., [], (.50, -.52))
        self.assertIsNone(legs)

    def test_a_failing_lane_is_backed_off_progressively(self):
        """同一条车道反复失败要退避递增，否则会「选定 → 停滞 → 再选定」死循环。

        实机现象：固定 3 s 的记忆比「停滞判定 + 脱困」一轮还短，判失败后马上
        解封又选中同一条车道，一局里反复刷「预计覆盖 2.4 块」。
        """
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((0., -.30, NORTH), [(-.30, -.14), (-.22, -.14), (-.14, -.14), (.20, -.14)]))
        first = p.plan(0.)
        self.assertIsNotNone(first)
        memory = []
        for attempt in range(4):
            p.route = first
            p.abort(attempt * .1, '测试失败')
            memory.append(p.lane_memory(first.key))
        self.assertEqual(memory[0], LANE_MEMORY_S)
        self.assertEqual(memory, sorted(memory))          # 单调递增
        self.assertGreater(memory[-1], memory[0])
        self.assertIsNone(p.last_key)                     # 连败到上限后不再粘同一条

    def test_lane_backoff_is_capped(self):
        p = SweepPolicy()
        key = ('clusters', 0, 0., 1)
        p.failure_hits[key] = 100
        self.assertEqual(p.lane_memory(key), LANE_MEMORY_MAX_S)

    def test_a_heading_abort_does_not_blacklist_the_lane(self):
        """问题不在车道本身（车头偏了/贴墙转不过去）就不许封车道。

        一封，规划器下一轮必然换一条车道——实机上看起来就是「走完一个点又换
        一条路线」。
        """
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((0., -.30, NORTH), [(-.20, -.14), (-.11, -.14)]))
        route = p.plan(0.)
        self.assertIsNotNone(route)
        p.route = route
        p.abort(.1, '推送航向偏离过大，停车并重新选择', blame_lane=False)
        self.assertNotIn(route.key, p.failures)
        self.assertNotIn(route.key, p.failure_hits)

    def test_a_stall_does_blacklist_the_lane(self):
        """真正推不动/被挡住才封车道。"""
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((0., -.30, NORTH), [(-.20, -.14), (-.11, -.14)]))
        route = p.plan(0.)
        self.assertIsNotNone(route)
        p.route = route
        p.abort(.1, '路线进度停滞，停车并重新选择')
        self.assertIn(route.key, p.failures)
        self.assertEqual(p.failure_hits[route.key], 1)

    def test_carrying_transit_never_reverses(self):
        """载物时目标在正后方要先掉头：倒车会把物块倒出来。"""
        p = SweepPolicy()
        p.update(scene((0., -.30, NORTH), []))
        p.carrying = True
        legs = p.path_legs(((0., -.30), (0., -.40)), NORTH, [], (0., -.30))
        self.assertIsNotNone(legs)
        self.assertEqual([leg.mode for leg in legs][0], 'turn')

    def test_empty_transit_may_reverse_instead_of_turning(self):
        """空载时短距离直接倒过去更省事：多插一个转向就多一次转向失败的机会。"""
        p = SweepPolicy()
        p.update(scene((0., -.30, NORTH), []))
        p.carrying = False
        legs = p.path_legs(((0., -.30), (0., -.40)), NORTH, [], (0., -.30))
        self.assertIsNotNone(legs)
        self.assertEqual([leg.mode for leg in legs], ['transit'])

    def test_short_transit_legs_strafe_without_turning(self):
        """短程像全向底盘：车头不动，直接侧移+前向合成过去，不为每小段转身。"""
        p = SweepPolicy()
        p.update(scene((0., -.30, NORTH), []))
        legs = p.path_legs(((0., -.30), (.20, -.30)), NORTH, [], (0., -.30))
        self.assertIsNotNone(legs)
        self.assertEqual([leg.mode for leg in legs], ['transit'])
        self.assertAlmostEqual(legs[0].yaw, NORTH)       # 车头保持朝北，横着过去

    def test_long_transit_legs_still_turn_to_face_travel(self):
        """长距离（≥ 半个场地）仍要求车头朝前：侧移四轮对打、撞了也是横向受力。"""
        p = SweepPolicy()
        p.update(scene((.48, -.20, NORTH), []))
        legs = p.path_legs(((.48, -.20), (-.12, -.20)), 0., [], (.48, -.20))
        self.assertIsNotNone(legs)
        self.assertIn([leg.mode for leg in legs],
                      (['turn', 'transit'], ['transit', 'turn', 'transit']))
        self.assertAlmostEqual(abs(legs[-1].yaw), math.pi, places=3)   # 朝西正着走

    def test_the_previous_lane_stays_selected_when_benefits_are_equal(self):
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((0., -.40, NORTH), [(-.30, -.14), (.30, -.14)]))
        options = sorted(p.push_candidates(p.pending(), NORTH, 0.), reverse=True)
        first, other = [option for option in options if abs(abs(option[3][0]) - .30) < .001]
        self.assertNotEqual(first[2], other[2])
        p.last_key = other[2]
        sticky = sorted(p.push_candidates(p.pending(), NORTH, 0.), reverse=True)
        self.assertEqual(sticky[0][2], p.last_key)

    def test_an_unchanged_last_target_cannot_trigger_endless_repositioning(self):
        policy = SweepPolicy()
        policy.stage = 'clusters'
        policy.update(scene((.49, -.23, NORTH), [(.56, -.06)]))
        policy.reposition_count = 2
        policy.reposition_focus = ((.56, -.06),)
        self.assertIsNone(policy.plan_reposition(20., policy.pending(), []))
        policy.update(scene((.49, -.23, NORTH), [(.36, -.27)], stamp=20.))
        self.assertIsNotNone(policy.plan_reposition(20., policy.pending(), []))

    def test_no_push_route_falls_back_to_reposition_instead_of_staying_still(self):
        """所有推送路线都选不出来时换站位，而不是原地不动。"""
        p = SynchronousSweep()
        p.stage = 'clusters'
        start = (.49, -.23, NORTH)
        blocks = [(.35, -.50)]
        p.update(scene(start, blocks))
        route = p.plan_reposition(0., p.pending(), [])
        leg, = route.legs
        self.assertEqual(leg.mode, 'reposition')
        self.assertLess(abs(leg.point[0]), abs(start[0]))
        self.assertFalse(p.wall_violation((*leg.point, NORTH)))
        # 真实的 step 流程里，这一步之后必须给出可执行指令，不能一直站着。
        self.assertEqual(p.step(0.), ZERO)
        self.assertEqual(p.step(.05), ZERO)
        self.assertIsNotNone(p.route)
        self.assertNotEqual(p.step(.10), ZERO)

    def test_near_collinear_points_merge_so_there_is_no_lateral_then_forward_stutter(self):
        """L 形接近路线给出的「先侧移再前向」若近乎共线，应并成一段斜线直接走。"""
        merged = merge_collinear(((0., 0.), (.30, .10), (.60, .21)))
        self.assertEqual(merged, ((0., 0.), (.60, .21)))
        # 真正的直角拐弯必须保留。
        self.assertEqual(merge_collinear(((0., 0.), (.30, 0.), (.30, .30))),
                         ((0., 0.), (.30, 0.), (.30, .30)))
        # 反向折返（掉头）不能被抹平。
        self.assertEqual(merge_collinear(((0., 0.), (.30, 0.), (.10, 0.))),
                         ((0., 0.), (.30, 0.), (.10, 0.)))
        # 重复点去掉。
        self.assertEqual(merge_collinear(((0., 0.), (0., 0.), (.30, 0.))),
                         ((0., 0.), (.30, 0.)))

    def test_the_locked_cluster_is_kept_across_failures(self):
        """选中的团要锁住：否则失败记忆封住本团车道后会改推另一端，3 s 后又回来。"""
        blocks = [(-.42, -.12), (-.36, -.14), (.30, -.12), (.36, -.14)]
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((0., -.35, NORTH), blocks))
        route = p.plan(0.)
        self.assertIsNotNone(route)
        p.lock_focus(route.focus, 0.)
        locked = p.focus
        # 连续失败（间隔 5 s，远超失败记忆的 3 s）仍应选同一团。
        for step in range(1, 4):
            now = step * 5.
            p.update(scene((0., -.35, NORTH), blocks, stamp=now))
            again = p.plan(now)
            self.assertIsNotNone(again)
            self.assertTrue(any(p.focus_matches([b]) for b in
                                [type('B', (), {'x': x, 'y': y})() for x, y in again.focus]))
            p.route = again
            p.abort(now + 4., '测试失败')
        self.assertEqual(p.focus, locked)

    def test_the_lock_releases_after_repeated_failures(self):
        """死守不放手同样不行：连续失败到上限要允许换团。"""
        blocks = [(-.42, -.12), (-.36, -.14), (.30, -.12), (.36, -.14)]
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((0., -.35, NORTH), blocks))
        p.lock_focus(((-.42, -.12),), 0.)
        for step in range(FOCUS_RETRY_LIMIT + 1):
            p.route = Route((Leg((0., -.4), NORTH, 'push'),), ('k', step), 0, (), 1.)
            p.abort(step * .1, '失败')
        self.assertFalse(p.focus)

    def test_far_cluster_is_penalised_by_travel_cost(self):
        """两个团大小一样时优先近的，避免为了同样的收益横穿场地。"""
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((-.40, -.35, NORTH), [(-.42, -.12), (-.36, -.14), (.30, -.12), (.36, -.14)]))
        route = p.plan(0.)
        self.assertIsNotNone(route)
        self.assertLess(route.focus[0][0], 0.)        # 选了左手边表示近的那团

    def test_execution_gets_more_turn_margin_than_planning(self):
        """执行阶段比规划阶段多给余量：到位偏几厘米不该把已经在转的车又停下。

        实机里 16 次「围栏限制转向」正是这么来的——规划按目标点算过，实车到位
        后同一判据翻脸。
        """
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((0., -.25, NORTH), [(0., -.17)]))
        p.route = Route((Leg((0., .25), NORTH + 1.2, 'turn'),), ('k',), 0, (), 1.)
        p.progress_pose, p.progress_time = p.pose, 0.
        seen = {}
        p.turn_clear = lambda point, old_yaw, yaw, obstacles, *, tolerance=None: (
            seen.setdefault('tolerance', tolerance) or True) and tolerance is not None \
            and tolerance > TURN_SWEEP_TOLERANCE
        duty = p.raw_command(0.)
        self.assertIsNotNone(seen.get('tolerance'))
        self.assertGreater(seen['tolerance'], TURN_SWEEP_TOLERANCE)
        self.assertNotEqual(duty[2], 0)          # 没有 abort，而是继续转
        self.assertIsNotNone(p.route)

    def test_planning_still_uses_the_strict_turn_margin(self):
        """规划阶段不能被放宽：否则会规划出真的转不过去的路线。"""
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((.59, -.52, NORTH), []))
        # 明显越界时，即使放宽 1.5 倍也必须拒绝。
        self.assertFalse(p.turn_clear(p.pose[:2], NORTH, 0., (),
                                      tolerance=TURN_SWEEP_TOLERANCE * 1.5))

    def test_transit_slows_down_near_a_waypoint(self):
        """靠近航点要减速：全向平移没有转弯半径，全速冲过去会越过再倒回来找。"""
        far = transit_duty(60, 6, 0, forward_first=True, short=False, remaining=.50)
        near = transit_duty(60, 6, 0, forward_first=True, short=False, remaining=.02)
        self.assertEqual(abs(far[0]), TRAVEL_DUTY)
        self.assertLess(abs(near[0]), abs(far[0]))
        self.assertGreaterEqual(abs(near[0]), MIN_WHEEL_PWM)

    def test_corner_slowdown_never_breaks_the_wheel_floor(self):
        """减速不能把任何一轮压到 60% 以下——那是硬下限，否则指令会被拒。"""
        for remaining in (0., .01, .05, .1, .16, .2):
            for left in (-20, -5, 0, 5, 20):
                for turn in (-12, -3, 0, 3, 12):
                    duty = transit_duty(70, left, turn, forward_first=True, short=False,
                                        remaining=remaining)
                    for pwm in wheel_pwm(*duty):
                        self.assertLessEqual(MIN_WHEEL_PWM, abs(pwm), duty)
                        self.assertLessEqual(abs(pwm), 100, duty)

    def test_transit_speed_recovers_far_from_the_waypoint(self):
        duty = transit_duty(60, 0, 0, forward_first=True, short=False, remaining=1.0)
        self.assertEqual(abs(duty[0]), TRAVEL_DUTY)

    def test_cargo_blocks_reverse_perpendicular_to_the_seam_mid_field(self):
        """车底储存腔没有挡板：场地中间垂直分界线倒车会把物块倒出来。"""
        p = SweepPolicy()
        p.update(scene((0., -.20, NORTH), []))
        p.carrying = True
        self.assertTrue(p.reverse_unsafe((-65, 0, 0)))
        self.assertIn('物块', p.blocked_by_cargo((-65, 0, 0)))
        self.assertFalse(p.safe(estimate_motion((-65, 0, 0)), 0.))
        # 前进、侧移、空车都不受影响。
        self.assertFalse(p.reverse_unsafe((65, 0, 0)))
        self.assertFalse(p.reverse_unsafe((0, -65, 0)))
        self.assertTrue(p.safe(estimate_motion((65, 0, 0)), 0.))

    def test_cargo_allows_reverse_parallel_to_the_seam(self):
        """平行分界线的后退只是横移换位，是「把整堆物块推到场地底部」需要的动作。"""
        p = SweepPolicy()
        p.update(scene((0., -.20, 0.), []))          # 车头朝东，后退朝西 = 平行分界线
        p.carrying = True
        self.assertFalse(p.reverse_unsafe((-65, 0, 0)))
        self.assertTrue(p.safe(estimate_motion((-65, 0, 0)), 0.))

    def test_cargo_reverse_is_allowed_near_the_boundary(self):
        """贴边后退是脱困动作，物块本来就在墙边，倒出来也还在己方半区。

        这里只验证载物规则本身放行；`safe()` 在贴墙时仍会因边界拦下朝墙的后退，
        那是另一套约束，不能混在一起断言。
        """
        p = SweepPolicy()
        p.update(scene((0., -.50, NORTH), []))
        p.carrying = True
        self.assertFalse(p.reverse_unsafe((-65, 0, 0)))
        self.assertEqual(p.blocked_by_cargo((-65, 0, 0)), '')
        # 同一个指令在场地中间就会被载物规则拦下。
        p.update(scene((0., -.20, NORTH), [], stamp=.1))
        self.assertTrue(p.reverse_unsafe((-65, 0, 0)))

    def test_cargo_angle_folds_correctly_at_every_heading(self):
        """`wrap` 返回 ±180°，角度必须折到 [0°, 90°] 再判，否则 0° 和 180° 会混淆。"""
        expected = {0: False, 30: False, 45: False, 60: True, 90: True}
        for yaw_deg, unsafe in expected.items():
            p = SweepPolicy()
            p.update(scene((0., -.20, math.radians(yaw_deg)), []))
            p.carrying = True
            with self.subTest(yaw=yaw_deg):
                self.assertEqual(p.reverse_unsafe((-65, 0, 0)), unsafe)

    def test_a_finished_push_keeps_the_estimate_from_the_tag_crossing(self):
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((0., -.26, NORTH), [(0., -.17)]))
        p.route = Route((Leg((0., -.08), NORTH, 'push'),), ('k',), 0, (), 2.)
        p.progress_pose, p.progress_time = p.pose, 0.
        p.raw_command(0.)
        p.update(scene((0., -.22, NORTH), [], stamp=.1))
        p.raw_command(.1)
        p.update(scene((0., -.16, NORTH), [], stamp=.2))
        p.raw_command(.2)
        p.update(scene((0., -.08, NORTH), [], stamp=.3))
        p.raw_command(.3)
        self.assertTrue(p.carrying)
        self.assertEqual(p.carry_count, 1)

    def test_cargo_persists_past_the_seam_until_a_full_unload(self):
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((0., .21, NORTH), [(0., .29)]))
        p.carrying, p.carry_count = True, 3
        p.route = Route((Leg((0., .25), NORTH, 'push'), Leg((0., 0.), NORTH, 'retreat')),
                        ('k',), 0, (), 3.)
        p.progress_pose, p.progress_time = p.pose, 0.
        p.update(scene((0., .25, NORTH), [(0., .32)], stamp=.1))
        p.raw_command(.1)
        self.assertTrue(p.carrying)
        self.assertEqual(p.carry_count, 3)
        p.update(scene((0., 0., NORTH), [(0., .32)], stamp=.2))
        p.raw_command(.2)
        self.assertFalse(p.carrying)
        self.assertEqual(p.carry_count, 0)

    def test_a_reposition_route_does_not_change_the_carry_estimate(self):
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((0., -.25, NORTH), [(0., -.17)]))
        p.carrying, p.carry_count = True, 2
        p.route = Route((Leg((0., -.30), NORTH, 'reposition'),), ('k',), 0, (), 0.)
        p.progress_pose, p.progress_time = p.pose, 0.
        p.update(scene((0., -.30, NORTH), [(0., -.17)], stamp=.1))
        p.raw_command(.1)
        self.assertTrue(p.carrying)
        self.assertEqual(p.carry_count, 2)

    def test_northbound_push_reaches_the_opponent_wall_not_the_middle(self):
        """北向推送要推到对方半区**底部**，不能停在半区正中。

        旧实现把终点硬编码成车心 y=+0.26，滚刷前沿只到 +0.335，离北墙还有
        二十多厘米：物块被丢在对方半区中间，对方一伸手就能收回去，也挡不住
        对方再往己方推。现在和东西向横推同一套「贴到墙前留 36 mm」。
        """
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((0., -.30, NORTH), [(0., -.20)]))
        push = next(leg for leg in p.plan(0.).legs if leg.mode == 'push')
        self.assertAlmostEqual(push.yaw, NORTH)
        self.assertAlmostEqual(push.point[1], NORTH_PUSH_FINISH, places=3)
        # 滚刷前沿必须已经贴到北墙附近（不再停在半区中间）。
        self.assertGreater(push.point[1] + BRUSH_HALF, .44)
        self.assertGreater(push.point[1], .38)
        # 车心仍不得越界。
        self.assertEqual(p.wall_violation((*push.point, NORTH), scale=0.), 0.)

    def test_north_endpoint_follows_the_observed_ground_edge_and_seam(self):
        self.assertEqual(WALL_PLAN_SCALE, .50)
        self.assertAlmostEqual(NORTH_PUSH_FINISH, FENCE_INNER - .005)
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((.24, -.32, NORTH), [(.24, -.18)], seam_bias=.013)
                 | {'opponent_wall_ground': .592, 'opponent_wall_slope': .02})
        push = next(leg for leg in p.plan(0.).legs if leg.mode == 'push')
        self.assertAlmostEqual(push.point[1], .592 + .02 * push.point[0] - .013 - .005)

    def test_hidden_blocks_do_not_create_a_fake_pile_at_the_north_wall(self):
        p = SweepPolicy()
        p.update(scene((0., .52, NORTH), []))
        push = Leg((0., NORTH_PUSH_FINISH), NORTH, 'push')
        self.assertEqual(p.pile_clearance(push), math.inf)

    def test_the_push_stops_once_the_block_train_touches_the_north_wall(self):
        """物块顶到**围栏内沿**就停，不许继续往前顶（否则只会把物块压进围栏）。

        判据的目标线是 `FENCE_INNER`（.594），不是 `NORTH_WALL_Y`（.505）——
        后者限制的是**车心**。混用会让物块停在离围栏 3.8 cm 处、车心只到
        +.469，规划写的 +.500 永远到不了（问题四十一）。
        """
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((0., -.30, NORTH), [(0., -.20)]))
        p.route = p.plan(0.)
        push = next(leg for leg in p.route.legs if leg.mode == 'push')
        # 物块还在半路：有净空，继续推。
        p.update(scene((0., .10, NORTH), [(0., .19)], stamp=.1))
        self.assertGreater(p.pile_clearance(push), .05)
        # 物块前沿离围栏还有 3.9 cm：仍有净空，必须继续推（这正是旧实现误停的点）。
        p.update(scene((0., .45, NORTH), [(0., .545)], stamp=.2))
        self.assertGreater(p.pile_clearance(push), .03)
        # 物块前沿抵到围栏内沿：净空归零，推送判据停车。
        p.update(scene((0., .48, NORTH), [(0., .583)], stamp=.3))
        self.assertLessEqual(p.pile_clearance(push), .01)
        # 再往前就是压围栏了，必须转负。
        p.update(scene((0., .50, NORTH), [(0., .590)], stamp=.4))
        self.assertLess(p.pile_clearance(push), 0.)

    def test_a_carrying_robot_may_reverse_to_unload_at_the_opponent_wall(self):
        """已经在对方半区底部卸货时，垂直分界线后退是**想要的**动作。

        物块在车底球门腔里、前方没挡板，只有倒车才能把它留在原地；倒出来正好
        贴在对方墙根，既不容易被收走，也挡在对方再往己方推的路上。
        """
        p = SweepPolicy()
        p.carrying = True
        # 对方半区底部（推送终点）：允许垂直后退。
        p.update(scene((0., NORTH_PUSH_FINISH, NORTH), []))
        self.assertTrue(p.delivering())
        self.assertFalse(p.reverse_unsafe((-65, 0, 0)))
        self.assertTrue(p.safe(estimate_motion((-65, 0, 0)), 0.))
        self.assertEqual(p.blocked_by_cargo((-65, 0, 0)), '')
        # 刚过中线、还在对方半区中部：仍不许垂直后退。
        p.update(scene((0., .20, NORTH), [], stamp=.1))
        self.assertFalse(p.delivering())
        self.assertTrue(p.reverse_unsafe((-65, 0, 0)))
        # 己方半区中部：同样不许。
        p.update(scene((0., -.20, NORTH), [], stamp=.2))
        self.assertTrue(p.reverse_unsafe((-65, 0, 0)))

    def test_unloading_does_not_license_reverse_in_our_own_half(self):
        """卸货例外只认对方半区底部，不能变成「载物随便倒车」。

        己方半区**中部**（离中线 `CARRY_SPAN` 以内）仍按原规则禁止垂直后退；
        贴墙后退本来就是放行的（脱困动作），那是另一条规则，不在这里断言。
        """
        p = SweepPolicy()
        p.carrying = True
        for y in (-.30, -.20, -.10, 0., .10, .20):
            p.update(scene((0., y, NORTH), [], stamp=y + 1.))
            with self.subTest(y=y):
                self.assertTrue(p.mid_field())
                self.assertFalse(p.delivering())
                self.assertTrue(p.reverse_unsafe((-65, 0, 0)))

    def test_a_push_is_followed_by_a_full_unload_reverse(self):
        """推到边缘之后必须先倒车把物块退出来，不能只退一点点就去下一条路线。

        旧实现只退 .15 m：最深处（-.155）的物块退完仍在车体下面，相机看不见，
        下一条路线就把它接着带走——使用方要求「先倒车让物块暴露出来」。
        """
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((0., -.30, NORTH), [(0., -.20)]))
        route = p.plan(0.)
        self.assertIsNotNone(route)
        modes = [leg.mode for leg in route.legs]
        self.assertEqual(modes[-2:], ['push', 'retreat'])
        push = route.legs[-2]
        retreat = route.legs[-1]
        self.assertAlmostEqual(push.yaw, retreat.yaw)
        self.assertAlmostEqual(math.dist(push.point, retreat.point), UNLOAD_RETREAT, places=6)
        # 后退方向必须沿着推送航向往回（不是横移：横移根本不卸货）。
        self.assertAlmostEqual(retreat.point[0], push.point[0], places=6)
        self.assertLess(retreat.point[1], push.point[1])
        # 落点仍在场内。
        self.assertEqual(p.wall_violation((*retreat.point, retreat.yaw)), 0.)

    def test_the_unload_reverse_is_long_enough_to_clear_the_under_car_cavity(self):
        """退距必须把最深处的物块退到车体前沿之外。

        车底是球门状储存腔：后端在车心 `min(OUTLINE 前后)` = -.155，开口在
        车体前沿 +.058，物块半宽 .01。物块最深可以到 -.155，要让它完全露到
        车体前面至少得退 `-rear + front + .01 ≈ .223`；再扣掉到位容差仍要够。
        """
        rear = min(forward for forward, _ in OUTLINE)
        front = max(forward for forward, _ in OUTLINE)
        self.assertAlmostEqual(UNLOAD_CLEAR, front + .01, places=6)
        need = -rear + UNLOAD_CLEAR
        self.assertGreaterEqual(UNLOAD_RETREAT - UNLOAD_TOLERANCE, need)
        # 旧的 .15 m「退出接触」本来就不够，这条用例把回归钉住。
        self.assertGreater(need, .15)

    def test_the_unload_reverse_survives_leaving_the_delivery_window(self):
        """退出 .25 m 后车心会离开 `delivering()` 的 0.18 m 窗口，卸货仍要继续。

        旧实现只按「车心还在对方半区底部」放行；一旦退过 +.325 的边界，
        `reverse_unsafe()` 就会把这一段判成「载物时垂直分界线倒车」，
        `step()` 拦 0.65 s 后 abort 整条路线——车退不出去，物块又留在腔里。
        """
        p = SweepPolicy()
        p.carrying = True
        y = DELIVERY_MIN_Y - .025         # +.30：已在窗口之外
        p.update(scene((0., y, NORTH), []))
        self.assertFalse(p.delivering())
        p.route = Route(legs=(Leg((0., NORTH_PUSH_FINISH), NORTH, 'push'),
                              Leg((0., y - UNLOAD_RETREAT), NORTH, 'retreat')),
                        key=('k',), wall=0, focus=(), count=1.)
        p.leg_index = 1
        self.assertTrue(p.unloading())
        self.assertFalse(p.reverse_unsafe((-65, 0, 0)))
        self.assertEqual(p.blocked_by_cargo((-65, 0, 0)), '')
        self.assertTrue(p.safe(estimate_motion((-65, 0, 0)), 0.))
        # 同样位置、但不是卸货后退时，仍然禁止垂直分界线倒车。
        p.route = Route(legs=(Leg((0., y), NORTH, 'transit'),),
                        key=('k',), wall=0, focus=(), count=1.)
        p.leg_index = 0
        self.assertFalse(p.unloading())
        self.assertTrue(p.reverse_unsafe((-65, 0, 0)))

    def test_the_unload_reverse_is_not_shortened_by_the_generic_waypoint_tolerance(self):
        """卸货后退不能按 3 cm 航点容差提前收工，否则又退回「物块压在车底」。"""
        p = SweepPolicy()
        p.carrying = True
        p.update(scene((0., .40, NORTH), []))
        p.route = Route(legs=(Leg((0., NORTH_PUSH_FINISH), NORTH, 'push'),
                              Leg((0., .40 - UNLOAD_RETREAT), NORTH, 'retreat')),
                        key=('k',), wall=0, focus=(), count=1.)
        p.leg_index = 1
        p.progress_pose, p.progress_time = p.pose, 0.
        # 离落点还有 2.5 cm：通用容差会判「到位」，卸货后退必须继续退。
        self.assertAlmostEqual(math.dist(p.pose[:2], (0., .40 - UNLOAD_RETREAT)), .25, places=6)
        p.update(scene((0., .40 - UNLOAD_RETREAT + .025, NORTH), [], stamp=.1))
        p.raw_command(.1)
        self.assertEqual(p.leg_index, 1)
        self.assertNotEqual(p.raw_command(.1), ZERO)
        # 退到 1.5 cm 内才允许收工。
        p.update(scene((0., .40 - UNLOAD_RETREAT + .014, NORTH), [], stamp=.2))
        p.raw_command(.2)
        self.assertIsNone(p.route)

    def test_lateral_fallback_plans_a_sideways_push(self):
        """推不过中线时不必绕到固定的角上：从就近一侧沿横排推也算一条路线。"""
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((0., -.30, NORTH), [(-.20, -.14), (-.11, -.14), (-.02, -.14)]))
        route = p.plan_route(0., [p.pending()], [], math.inf, lateral=True)
        self.assertIsNotNone(route)
        push = next(leg for leg in route.legs if leg.mode == 'push')
        self.assertIn(round(push.yaw, 2), (0., round(math.pi, 2)))
        # 横推的车道必须留在己方半区，不能把红块往中线外送。
        self.assertLess(push.point[1], -.025)
        # 默认（不横向兜底）仍然是朝北推。
        default = p.plan_route(0., [p.pending()], [], math.inf)
        self.assertIsNotNone(default)
        self.assertAlmostEqual(next(leg for leg in default.legs if leg.mode == 'push').yaw, NORTH)

    def test_push_tolerates_small_progress_and_recovers_before_aborting(self):
        """卡住先脱困、别急着丢弃路线：能动就继续动，连脱困都无效才判死。"""
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((0., -.25, NORTH - .24), [(0., -.17)]))
        p.route = Route((Leg((0., .25), NORTH, 'push'),), ('test-push',), 0, (), 1.)
        p.progress_pose, p.progress_time = p.pose, 0.
        self.assertGreater(p.raw_command(0.)[0], 0.)
        # 只挪了 1.7 cm 也算「在动」，不重置成停滞。
        p.update(scene((0., -.233, NORTH - .24), [(0., -.16)], stamp=3.))
        self.assertGreater(p.raw_command(3.)[0], 0.)
        self.assertEqual(p.progress_time, 3.)
        # 7 s 内毫无进度：先原地脱困，路线保留。
        self.assertGreater(p.raw_command(6.)[0], 0.)
        pose = p.pose
        blocks = [(0., -.16)]
        p.update(scene(pose, blocks, stamp=10.2))
        self.assertGreater(p.raw_command(10.2)[2], 0)
        self.assertEqual(p.recover_count, 1)
        self.assertEqual(p.raw_command(10.35), ZERO)
        p.update(scene(pose, blocks, stamp=10.4))
        self.assertLess(p.raw_command(10.4)[2], 0)
        p.update(scene(pose, blocks, stamp=10.6))
        self.assertGreater(p.raw_command(10.6)[2], 0)
        self.assertEqual(p.recover_count, RECOVER_LIMIT)
        p.update(scene(pose, blocks, stamp=10.8))
        self.assertEqual(p.raw_command(10.8), ZERO)
        self.assertIsNone(p.route)

    def test_stale_pose_and_match_timeout_stop_an_active_route(self):
        p = SynchronousSweep(duration=1.)
        p.stage = 'clusters'
        data = scene((.1, -.30, 0.), [(-.3, -.14), (-.22, -.14)])
        p.update(data)
        p.step(0.)
        p.step(.05)
        self.assertIsNotNone(p.route)
        self.assertNotEqual(p.step(.1), ZERO)
        self.assertEqual(p.step(.36), ZERO)
        p.update({**data, 'stamp': 1.})
        self.assertEqual(p.step(1.), ZERO)
        self.assertEqual(p.phase, 'ended')

    def test_front_push_stages_from_other_half_with_scattered_blocks(self):
        p = SynchronousSweep()
        pose = (.25, .24, -1.)
        blocks = [(-.30, -.14), (-.23, -.14), (-.15, -.14), (-.09, -.14),
                  (.21, -.28), (.235, -.30), (.218, -.27)]
        pushes = []
        dt = .05
        for tick in range(900):
            now = tick * dt
            p.update(scene(pose, blocks, now))
            duty = p.step(now)
            self.assertTrue(all(type(axis) is int for axis in duty))
            if any(duty):
                for pwm in wheel_pwm(*duty):
                    self.assertLessEqual(60, abs(pwm))
                    self.assertLessEqual(abs(pwm), 100)
            drive_time = min(dt, SHORT_LEASE_S - STREAM_SEND_MARGIN_S) if p.short_motion else dt
            vx, vy, wz = estimate_motion(duty)
            dx, dy = world(vx * drive_time, vy * drive_time, pose[2])
            if p.row_front_contact and vx > 0:
                if not pushes or p.phase != pushes[-1]:
                    pushes.append(p.phase)
                if p.stage == 'wall':
                    # `wall` 阶段优先沿贴侧墙那条车道推，但红块不在那条线上时
                    # 会按实际横向分布选车道（旧实现只给贴墙车道，于是剩下的块
                    # 一散开就「当前无可达推送路线」，连续 3 次把本阶段跳过）。
                    # 这里只要求车道落在场内、且确实覆盖到红块。
                    self.assertLess(abs(pose[0]), FENCE_INNER)
                    projected_lane = [local(x - pose[0], y - pose[1], pose[2])[1]
                                      for x, y in blocks]
                    self.assertTrue(any(abs(lane) < BRUSH_HALF for lane in projected_lane))
                # Ideal front contact model. Move only the train touching the brush.
                projected = [(*local(x - pose[0], y - pose[1], pose[2]), i)
                             for i, (x, y) in enumerate(blocks)]
                reach = .09 + vx * drive_time
                for forward, _, i in sorted(v for v in projected if v[0] >= 0. and abs(v[1]) < .068):
                    if forward > reach:
                        break
                    blocks[i] = (blocks[i][0] + dx, blocks[i][1] + dy)
                    reach = max(reach, forward + .024)
            pose = (pose[0] + dx, pose[1] + dy, wrap(pose[2] + wz * drive_time))
            if all(y > .38 for _, y in blocks):
                break
        self.assertEqual(pushes, ['wall_push', 'clusters_push'])
        # 推送必须真的把物块送到**对方半区靠墙的底部**，不能只推到半区中间。
        # 判定用「多数物块越过了对方半区中段（y > +0.30）」：剩下的一两块可能
        # 被推到侧墙极限位置、需要换站位再追，那属于下一轮的事。
        delivered = [y for _, y in blocks if y > .30]
        self.assertGreaterEqual(len(delivered), 5, blocks)
        # 且越过的物块要贴到北墙附近，不是停在中间。
        self.assertGreater(min(delivered), .38, blocks)
        # 一块都不许留在己方半区里「原地没动」超过两块（模拟器把块推到侧墙
        # 极限后会散开，实际实车靠换站位再追）。
        untouched = [y for _, y in blocks if y < 0.]
        self.assertLessEqual(len(untouched), 2, blocks)


class LegalDutyTest(unittest.TestCase):
    """策略给出的每一条指令都必须能被固件接受。

    2026-12-01 07:18 那局：320 次「指令被拒绝，本帧按住不发」，其中
    110 次是脱困指令 `(-60, 0, ±62)`（三轴和 122，超上限 100），
    210 次是 `(0, 0, ±3)`（混控后四轮只有 ±3，低于 60% 下限）。
    被拒的帧车一帧都不动，于是再次停滞、再发同一条被拒指令——
    1152 次脱困的死循环就是这么来的。
    """

    def assert_legal(self, duty, note=''):
        self.assertTrue(all(type(v) is int for v in duty), f'{note} 非整数 {duty}')
        total = sum(map(abs, duty))
        self.assertLessEqual(total, 100, f'{note} 三轴和 {total} 超上限: {duty}')
        if total:
            for wheel in wheel_pwm(*duty):
                self.assertGreaterEqual(abs(wheel), MIN_WHEEL_PWM,
                                        f'{note} 四轮低于下限: {duty} -> {wheel_pwm(*duty)}')
                self.assertLessEqual(abs(wheel), 100,
                                     f'{note} 四轮超上限: {duty} -> {wheel_pwm(*duty)}')

    def test_the_recovery_command_satisfies_both_mixing_limits(self):
        p = SweepPolicy()
        p.carrying = True
        p.update(scene((0., -.20, NORTH), []))
        for index in range(RECOVER_LIMIT):
            duty = p.start_recovery(index * .2)
            self.assertEqual(duty[:2], (0, 0))
            self.assertEqual(duty[2], MIN_WHEEL_PWM if index % 2 == 0 else -MIN_WHEEL_PWM)
            self.assert_legal(duty, 'recovery-carrying')

    def test_clamp_turns_a_correction_amount_into_a_movable_command(self):
        """`(0, 0, 3)` 这种纠偏量不能直接当指令发，否则四轮只有 ±3。"""
        for duty, expected in (((0, 0, 3), (0, 0, TURN_DUTY)),
                               ((0, 0, -3), (0, 0, -TURN_DUTY)),
                               ((-60, 0, 62), (0, 0, TURN_DUTY)),
                               ((200, 0, 0), (MIN_WHEEL_PWM, 0, 0))):
            with self.subTest(duty=duty):
                clamped = clamp_duty(duty)
                self.assertEqual(clamped, expected)
                self.assert_legal(clamped, 'clamped')
        # 本来就合法的原样返回。
        for duty in ((0, 0, 62), (-65, 0, 0), (65, 5, 0)):
            self.assertEqual(clamp_duty(duty), duty)

    def test_a_full_run_never_emits_an_illegal_command(self):
        """整局回放：每一步的指令都必须合法（这是这次事故的直接回归）。"""
        p = SynchronousSweep()
        pose = (.25, .24, -1.)
        blocks = [(-.30, -.14), (-.23, -.14), (-.15, -.14), (-.09, -.14),
                  (.21, -.28), (.235, -.30), (.218, -.27)]
        dt = .05
        for tick in range(600):
            now = tick * dt
            p.update(scene(pose, blocks, now))
            duty = p.step(now)
            with self.subTest(tick=tick, phase=p.phase):
                self.assert_legal(duty, f'{p.phase}')
            drive_time = min(dt, SHORT_LEASE_S - STREAM_SEND_MARGIN_S) if p.short_motion else dt
            vx, vy, wz = estimate_motion(duty)
            dx, dy = world(vx * drive_time, vy * drive_time, pose[2])
            if p.row_front_contact and vx > 0:
                projected = [(*local(x - pose[0], y - pose[1], pose[2]), i)
                             for i, (x, y) in enumerate(blocks)]
                reach = .09 + vx * drive_time
                for forward, _, i in sorted(v for v in projected if v[0] >= 0. and abs(v[1]) < .068):
                    if forward > reach:
                        break
                    blocks[i] = (blocks[i][0] + dx, blocks[i][1] + dy)
                    reach = max(reach, forward + .024)
            pose = (pose[0] + dx, pose[1] + dy, wrap(pose[2] + wz * drive_time))


    def test_the_push_entry_is_reached_before_turning_even_with_a_turn_between(self):
        """推送前的进场段必须真的走到位，否则车停在物块前面、全程推空气。

        实际路线常是 `transit → turn → push`，中间夹一个原地转向。旧判据只看
        `leg_index + 1` 是不是 push，有 turn 时完全不生效；而且 `wall` 阶段用
        3.5 cm 的宽容差，判据被「已经判到位」短路掉。实测车停在距目标 2.97 cm
        处就转进 turn，随后推的是空气——这就是「刚越过分界线就重规划、根本没
        推到墙根」的直接成因。
        """
        p = SweepPolicy()
        p.stage = 'wall'
        p.wall = 1
        p.update(scene((-0.470, -0.140, NORTH), [(-.53, -.14), (-.48, -.15)]))
        p.route = Route(legs=(Leg((-0.484, -0.157), NORTH, 'transit'),
                              Leg((-0.484, -0.157), NORTH, 'turn'),
                              Leg((-0.484, NORTH_PUSH_FINISH), NORTH, 'push'),
                              Leg((-0.484, .252), NORTH, 'retreat')),
                        key=('k',), wall=1, focus=(), count=4.)
        p.leg_index = 0
        p.progress_pose, p.progress_time = p.pose, 0.
        # 距目标约 2.3 cm：宽容差下会判到位，收紧后必须继续走。
        gap = math.dist(p.pose[:2], (-0.484, -0.157))
        self.assertGreater(gap, PUSH_ENTRY_TOLERANCE)
        self.assertLess(gap, WALL_WAYPOINT_TOLERANCE)
        p.step(0.)
        self.assertEqual(p.leg_index, 0)          # 仍在进场段，没有提前转进 turn
        # 走到 1 cm 内才允许进入下一段。
        p.update(scene((-0.480, -0.152, NORTH), [(-.53, -.14), (-.48, -.15)], stamp=.1))
        p.step(.1)
        self.assertGreaterEqual(p.leg_index, 1)

    def test_next_push_index_looks_past_an_intervening_turn(self):
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((0., -.3, NORTH), [(0., -.2)]))
        p.route = Route(legs=(Leg((0., -.3), NORTH, 'transit'),
                              Leg((0., -.3), NORTH, 'turn'),
                              Leg((0., NORTH_PUSH_FINISH), NORTH, 'push')),
                        key=('k',), wall=0, focus=(), count=1.)
        p.leg_index = 0
        self.assertEqual(p.next_push_index(), 2)
        p.leg_index = 1
        self.assertEqual(p.next_push_index(), 2)
        p.leg_index = 2
        self.assertIsNone(p.next_push_index())

    def test_a_full_run_pushes_blocks_to_the_opponent_wall_and_executes_the_retreat(self):
        """整局回放：物块要推到对方底部，粉色的退出接触段要真的执行。

        改前：`wall_push` 只持续 0.25 s 就 abort，物块停在 y≈-0.14 没动，
        `retreat` 段一次都没执行（一推送完就重规划下一条路线）。
        """
        p = SynchronousSweep()
        pose = (.25, .24, -1.)
        blocks = [(-.30, -.14), (-.23, -.14), (-.15, -.14), (-.09, -.14),
                  (.21, -.28), (.235, -.30), (.218, -.27)]
        retreats = 0
        retreat_start = None
        retreat_moves = []
        previous = None
        deepest = -math.inf
        dt = .05
        for tick in range(900):
            now = tick * dt
            p.update(scene(pose, blocks, now))
            duty = p.step(now)
            if p.phase != previous:
                if previous and 'retreat' in previous and retreat_start is not None:
                    retreat_moves.append(math.dist(pose[:2], retreat_start))
                if 'retreat' in p.phase:
                    retreats += 1
                    retreat_start = pose[:2]
                previous = p.phase
            if 'push' in p.phase:
                deepest = max(deepest, pose[1])
            drive_time = min(dt, SHORT_LEASE_S - STREAM_SEND_MARGIN_S) if p.short_motion else dt
            vx, vy, wz = estimate_motion(duty)
            dx, dy = world(vx * drive_time, vy * drive_time, pose[2])
            if p.row_front_contact and vx > 0:
                projected = [(*local(x - pose[0], y - pose[1], pose[2]), i)
                             for i, (x, y) in enumerate(blocks)]
                reach = .09 + vx * drive_time
                for forward, _, i in sorted(v for v in projected if v[0] >= 0. and abs(v[1]) < .068):
                    if forward > reach:
                        break
                    blocks[i] = (blocks[i][0] + dx, blocks[i][1] + dy)
                    reach = max(reach, forward + .024)
            pose = (pose[0] + dx, pose[1] + dy, wrap(pose[2] + wz * drive_time))
        # 推送要真的推到对方底部（不是停在分界线附近）。
        self.assertGreater(deepest, .35, f'推送最深只到 y={deepest:.3f}')
        # 粉色退出接触段必须真的执行过，而且必须退够「把车底腔里的物块退出来」。
        self.assertGreaterEqual(retreats, 1, 'retreat 段一次都没执行')
        self.assertGreaterEqual(max(retreat_moves or [0.]), UNLOAD_RETREAT - .02,
                                f'卸货后退只退了 {retreat_moves}')
        # 物块要落在对方半区底部。
        delivered = [y for _, y in blocks if y > .35]
        self.assertGreaterEqual(len(delivered), 5, blocks)


class LaneCoverageTest(unittest.TestCase):
    """车道不能从物块群中间穿过去。

    2026-12-01 08:05 那局：`clusters()` 用 5.5 cm 空隙阈值，物块中心距 10 cm
    就各自成组 → 一块一组 → 每条车道只贴一块走，车身从缝里穿过去，把两侧的
    块都撞散（`home_blocks` 从 10 掉到 3）。使用方反馈「从两排物块中间穿过去」。
    """

    def test_blocks_in_one_row_group_together(self):
        """同一排、中心距 10 cm 的块要聚成一组，不能一块一组。"""
        blocks = [Object(-.20, -.20), Object(-.10, -.20), Object(0., -.20), Object(.10, -.20)]
        groups = clusters(blocks)
        self.assertEqual(len(groups), 1, [len(g) for g in groups])
        self.assertEqual(len(groups[0]), 4)

    def test_two_rows_stay_separate(self):
        """前后两排不能合成一大团，否则会逼车一次推两排。"""
        row_a = [Object(-.15, -.20), Object(-.05, -.20)]
        row_b = [Object(-.15, -.28), Object(-.05, -.28)]
        groups = clusters(row_a + row_b)
        self.assertEqual(len(groups), 2, [len(g) for g in groups])

    def test_a_long_row_is_split_so_one_lane_can_cover_it(self):
        """一排跨度超过车道能推的宽度时切开，而不是硬塞成一组。"""
        long_row = [Object(x * .10, -.20) for x in range(6)]     # 跨度 50 cm
        groups = clusters(long_row)
        self.assertGreater(len(groups), 1, '一整排 50 cm 不该只算一组')
        for group in groups:
            span = max(b.x for b in group) - min(b.x for b in group)
            self.assertLessEqual(span, CLUSTER_MAX_SPAN + .05)

    def test_the_lane_centers_a_tight_pile(self):
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((0., -.45, NORTH),
                       [(-.015, -.20), (0., -.23), (.015, -.20), (0., -.27)]))
        best = max(p.push_candidates(p.pending(), NORTH, 0.))
        self.assertAlmostEqual(best[3][0], 0., delta=.010)
        self.assertEqual(best[1], 4)

    def test_a_single_off_centre_block_still_uses_its_own_centre(self):
        """单块时形心就是它自己，车道要正对它。"""
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((0., -.45, NORTH), [(.05, -.20)]))
        options = sorted(p.push_candidates(p.pending(), NORTH, 0.), reverse=True)
        lane = -options[0][3][0]
        self.assertLess(abs(lane - -.05), .002, f'单块偏右时车道 left={lane:+.4f}')

    def test_two_separate_piles_get_their_own_centroids_not_the_gap(self):
        """两小堆必须各取各的形心，不能对全部块一起平均。

        全部块一起取平均时，形心会落在两堆之间的**空档**上：实测「两小堆并排」
        的全体平均离每一块都有 115–135 mm，一块都覆盖不到。`clusters()` 早就把
        它们正确地分成了两组，按组分才干净。
        """
        points = [(-.30, -.20), (-.28, -.20), (-.05, -.22), (-.03, -.20)]
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((0., -.45, NORTH), points))
        piles = clusters(p.pending())
        self.assertEqual(2, len(piles), '两小堆应分成两组')
        centroids = [sum(local(b.x, b.y, NORTH)[1] for b in pile) / len(pile)
                     for pile in piles]
        # 全体平均（错误做法）会落在两堆之间，离每个按堆取的形心都很远。
        overall = sum(local(b.x, b.y, NORTH)[1] for b in p.pending()) / len(p.pending())
        for value in centroids:
            self.assertGreater(abs(value - overall), .05,
                               f'按堆取的形心 {value:+.3f} 不该等于全体平均 {overall:+.3f}')
        # 每一堆的形心都能覆盖该堆全部块。
        for pile, value in zip(piles, centroids):
            covered = [b for b in pile
                       if abs(local(b.x, b.y, NORTH)[1] - value) <= BRUSH_HALF + b.hy]
            self.assertEqual(len(pile), len(covered),
                             f'形心 {value:+.3f} 没覆盖该堆全部 {len(pile)} 块')

    def test_wide_group_prefers_centering_some_blocks_over_grazing_all(self):
        blocks = [(-.30, -.20), (-.20, -.20), (-.10, -.20), (0., -.20),
                  (-.30, -.28), (-.20, -.28), (-.10, -.28), (0., -.28)]
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((0., -.45, NORTH), blocks))
        route = p.plan(0.)
        push = next(leg for leg in route.legs if leg.mode == 'push')
        self.assertLess(min(abs(x - push.point[0]) for x, _ in blocks), .002)
        self.assertGreaterEqual(route.count, 1)

    def test_planning_penalizes_other_blocks_in_the_wheel_paths(self):
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((0., -.45, NORTH), [(-.20, -.20), (.20, -.20), (.13, .05)]))
        best = max(p.push_candidates(p.pending(), NORTH, 0.))
        self.assertAlmostEqual(best[3][0], -.20, delta=.002)


class WallContactTest(unittest.TestCase):
    def test_plans_a_normal_north_push_close_to_either_side_wall(self):
        for side in (-1, 1):
            with self.subTest(side=side):
                p = SweepPolicy()
                p.stage = 'clusters'
                p.update(scene((0., -.35, NORTH), [(side * .57, -.16)]))
                route = p.plan(0.)
                push = next(leg for leg in route.legs if leg.mode == 'push')
                self.assertEqual(push.yaw, NORTH)
                self.assertGreater(side * push.point[0], .53)
                self.assertEqual(p.wall_violation((*push.point, push.yaw), scale=0.), 0.)

    def test_contact_accepts_normal_error_then_drives_along_the_wall(self):
        cases = (
            (0,  .517,  .561,  1),
            (0, -.439, -.511, -1),
            (1,  .491,  .540,  1),
            (1, -.517, -.550, -1),
        )
        for axis, contact, goal, sign in cases:
            with self.subTest(axis=axis, sign=sign):
                p = SweepPolicy()
                position, entry, along = [0., 0.], [0., 0.], [0., 0.]
                position[axis], entry[axis], along[axis] = contact, goal, goal
                along[1 - axis] = .20
                p.update(scene((*position, 0.), []))
                p.route = Route((Leg(tuple(entry), 0., 'transit'),
                                 Leg(tuple(along), 0., 'transit')), ('wall',), 0, (), 0.)
                p.progress_pose, p.progress_time = p.pose, 0.
                self.assertGreater(p.step(0.)[axis] * sign, 0.)
                self.assertTrue(p.short_motion)
                self.assertGreater(p.step(.20)[axis] * sign, 0.)
                self.assertEqual(p.leg_index, 0)
                p.update(scene((*position, 0.), [], stamp=.20))
                self.assertEqual(p.step(.20), ZERO)
                self.assertEqual(p.leg_index, 1)
                self.assertEqual(p.route.legs[1].point[axis], contact)
                p.update(scene((*position, 0.), [], stamp=.25))
                duty = p.step(.25)
                self.assertEqual(duty[axis], 0)
                self.assertGreater(duty[1 - axis], 0.)

    def test_diagonal_leg_continues_along_wall_when_its_normal_motion_stops(self):
        p = SweepPolicy()
        p.update(scene((.52, -.24, 0.), []))
        p.route = Route((Leg((.561, -.17), 0., 'transit'),), ('wall',), 0, (), 0.)
        p.progress_pose, p.progress_time = p.pose, 0.
        p.step(0.)
        p.update(scene((.52, -.23, 0.), [], stamp=.20))
        duty = p.step(.20)
        self.assertIsNotNone(p.route)
        self.assertEqual(p.route.legs[0].point, (.52, -.17))
        self.assertEqual(duty[0], 0)
        self.assertGreater(duty[1], 0)

    def test_keeps_the_wall_route_after_rebasing_to_the_measured_tag_lane(self):
        p = SynchronousSweep()
        p.stage = 'clusters'
        target = (-.57, -.16)
        other = (.31, -.16)
        p.update(scene((-.49, -.29, NORTH), [target, other]))
        p.route = Route((Leg((-.541, -.29), NORTH, 'transit'),
                         Leg((-.541, .56), NORTH, 'push')), ('wall',), 0, (target,), 1.)
        p.progress_pose, p.progress_time = p.pose, 0.
        p.step(0.)
        for stamp in (.17, .34):
            p.update(scene((-.49, -.29, NORTH), [target, other], stamp))
            p.step(stamp)
        push = p.route.legs[p.leg_index]
        self.assertEqual(push.mode, 'push')
        self.assertAlmostEqual(push.point[0], -.49)

        for stamp, y in ((.51, -.27), (.68, -.24), (.85, -.20)):
            p.update(scene((-.49, y, NORTH), [target, other], stamp))
            self.assertGreater(p.step(stamp)[0], 0.)
            self.assertEqual(p.route.key, ('wall',))
            self.assertEqual(p.occluded_count, 0)

        # Still abandon the lane if the last wall target falls behind the car.
        for stamp in (1.02, 1.19):
            p.update(scene((-.49, -.13, NORTH), [target, other], stamp))
            self.assertEqual(p.step(stamp), ZERO)
        self.assertIsNone(p.route)
        self.assertIn(('wall',), p.failures)

    def test_stalled_in_the_middle_does_not_count_as_fence_contact(self):
        p = SweepPolicy()
        p.update(scene((0., -.25, 0.), []))
        p.route = Route((Leg((.561, -.25), 0., 'transit'),), ('wall',), 0, (), 0.)
        p.progress_pose, p.progress_time = p.pose, 0.
        self.assertGreater(p.step(0.)[0], 0.)
        p.update(scene((0., -.25, 0.), [], stamp=.20))
        self.assertGreater(p.step(.20)[0], 0.)
        self.assertIsNotNone(p.route)

    def test_north_push_gets_past_the_old_tag_limit_and_unloads_from_contact(self):
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((0., .529, NORTH), [(0., .56)]))
        p.route = Route((Leg((0., NORTH_PUSH_FINISH), NORTH, 'push'),
                         Leg((0., NORTH_PUSH_FINISH - UNLOAD_RETREAT), NORTH, 'retreat')),
                        ('wall',), 0, (), 1.)
        p.progress_pose, p.progress_time = p.pose, 0.
        self.assertGreater(p.step(0.)[0], 0.)
        p.update(scene((0., .529, NORTH), [(0., .56)], stamp=.20))
        self.assertEqual(p.step(.20), ZERO)
        self.assertEqual(p.leg_index, 1)
        self.assertAlmostEqual(p.route.legs[1].point[1], .529 - UNLOAD_RETREAT)
        self.assertLess(p.step(.21)[0], 0.)

    def test_north_push_uses_a_bounded_final_pulse_instead_of_early_unload(self):
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((0., .551, NORTH), [(0., .570)]))
        p.route = Route((Leg((0., NORTH_PUSH_FINISH), NORTH, 'push'),
                         Leg((0., NORTH_PUSH_FINISH - UNLOAD_RETREAT), NORTH, 'retreat')),
                        ('wall',), 0, (), 1.)
        p.progress_pose, p.progress_time = p.pose, 0.
        self.assertGreater(p.step(0.)[0], 0.)
        self.assertTrue(p.wall_pulse)
        self.assertEqual(p.leg_index, 0)
        p.update(scene((0., .551, NORTH), [(0., .570)], stamp=.2))
        self.assertEqual(p.step(.2), ZERO)
        self.assertTrue(p.unloading())
        self.assertAlmostEqual(p.route.legs[1].point[1], .551 - UNLOAD_RETREAT)


class OpeningAndWaypointTest(unittest.TestCase):
    def test_opening_wall_target_is_approached_before_unloading_on_either_side(self):
        for side, yaw in ((-1, math.pi), (1, 0.)):
            with self.subTest(side=side):
                p = SweepPolicy()
                target = (side * (FENCE_INNER - .010), .18)
                p.update(scene((side * .493, .18, yaw), [target]))
                p.route = p.plan(0.)
                self.assertIn(target, p.route.targets)
                self.assertAlmostEqual(p.route.legs[0].point[0], side * OPENING_PUSH_FINISH)
                p.progress_pose, p.progress_time = p.pose, 0.
                p.update(scene((side * .493, .18, yaw), [target], .1))
                self.assertGreater(p.step(.1)[0], 0.)
                self.assertEqual(p.leg_index, 0)
                p.update(scene((side * .535, .18, yaw), [target], .3))
                self.assertEqual(p.step(.3), ZERO)
                self.assertTrue(p.unloading())
                self.assertAlmostEqual(p.route.legs[1].point[0], side * (.535 - UNLOAD_RETREAT))

    def test_opening_pushes_the_missed_entry_wall_block_in_the_opposite_direction_once(self):
        for side, yaw in ((-1, math.pi), (1, 0.)):
            with self.subTest(side=side):
                p = SweepPolicy()
                entry = (-side * .58, .18)
                far = (side * .58, .18)
                row = [entry, (-side * .2, .18), (side * .2, .18), far]
                p.update(scene((-side * .35, .18, yaw), row))
                p.route = p.plan(0.)
                self.assertEqual(p.route.wall, side)
                self.assertIn(far, p.route.targets)
                self.assertNotIn(entry, p.route.targets)
                p.leg_index = len(p.route.legs) - 1
                p.unload_start = p.route.legs[-2].point
                unload_end = p.route.legs[-1].point
                p.update(scene((*unload_end, yaw), [entry, far, (-side * .58, .4)], .5))
                self.assertEqual(p.step(.5), ZERO)
                self.assertEqual(p.stage, 'opening')
                p.route = p.plan(.8)
                self.assertEqual(p.route.wall, -side)
                self.assertEqual(p.route.targets, (entry,))
                self.assertTrue(p.transit_clear(p.route.legs[-2].point, p.route.legs[-1].point,
                                                p.route.legs[-1].yaw, ()))
                p.finish_sweep(2., 'finished follow-up')
                self.assertEqual(p.stage, 'wall')

    def test_opening_push_does_not_reverse_its_turn_on_an_unsettled_frame(self):
        p = SweepPolicy()
        blocks = [(.18, .12), (.30, .12)]
        p.update(scene((0., .12, -.22), blocks))
        p.route = Route((Leg((.44, .12), 0., 'push'),), ('row',), 1, (), 2.)
        p.progress_pose, p.progress_time = p.pose, 0.

        first = p.step(0.)
        self.assertEqual(first, (0, 0, MIN_WHEEL_PWM))
        self.assertTrue(p.wall_pulse)
        cutoff = p.turn_pulse_until
        self.assertEqual(p.step(.05), first)
        self.assertEqual(p.turn_pulse_until, cutoff)

        # A frame arriving after cutoff was still taken while the car was turning.
        p.update(scene((0., .12, .23), blocks, .10))
        self.assertEqual(p.step(.18), ZERO)
        self.assertFalse(p.safe(estimate_motion((MIN_WHEEL_PWM, 0, 0)), .18))
        p.update(scene((0., .12, .15), blocks, .18))
        drive = p.step(.28)
        self.assertGreater(drive[0], 0)
        self.assertLessEqual(abs(drive[1]), 12)
        self.assertIsNone(p.turn_pulse_until)

    def test_opening_push_stops_before_sweeping_a_row_with_a_wheel(self):
        p = SweepPolicy()
        p.update(scene((0., .17, 0.), [(.18, .12), (.30, .12)]))
        p.route = Route((Leg((.44, .12), 0., 'push'),), ('row',), 1, (), 2.)
        p.progress_pose, p.progress_time = p.pose, 0.
        self.assertEqual(p.step(0.), ZERO)
        self.assertIsNone(p.route)
        self.assertIn('横推偏离车道', p.reason)

    def test_opening_aligns_before_driving_toward_its_first_waypoint(self):
        p = SweepPolicy()
        p.update(scene((0., -.40, 0.), [(0., .12)]))
        p.route = p.plan(0.)
        self.assertIsNotNone(p.route)
        turn, transit = p.route.legs[:2]
        self.assertEqual((turn.mode, transit.mode), ('turn', 'transit'))
        self.assertTrue(transit.forward_only)
        self.assertAlmostEqual(transit.yaw, math.atan2(transit.point[1] - p.pose[1],
                                                      transit.point[0] - p.pose[0]))
        p.progress_pose, p.progress_time = p.pose, 0.
        first = p.step(0.)
        self.assertEqual(first[:2], (0, 0))
        self.assertNotEqual(first[2], 0)
        self.assertEqual(p.leg_index, 0)
        # Even if the turn was marked complete, an observed drift must block drive.
        p.leg_index = 1
        p.update(scene((0., -.40, transit.yaw - .65), [(0., .12)], .17))
        correction = p.step(.17)
        self.assertEqual(correction[:2], (0, 0))
        self.assertGreater(correction[2], 0)
        self.assertFalse(p.safe(estimate_motion((MIN_WHEEL_PWM, 0, 0)), .17))
        p.update(scene((0., -.40, transit.yaw - .09), [(0., .12)], .34))
        self.assertEqual(p.step(.34), ZERO)
        p.update(scene((0., -.40, transit.yaw - .09), [(0., .12)], .51))
        self.assertGreater(p.step(.51)[0], 0)

    def test_already_facing_centered_opponent_row_skips_side_entry(self):
        p = SweepPolicy()
        p.update(scene((.28, .11, math.pi), [(.02, .11), (.10, .11), (-.10, .10)]))
        p.route = p.plan(0.)
        self.assertEqual([leg.mode for leg in p.route.legs], ['push', 'retreat'])
        self.assertAlmostEqual(p.route.legs[0].point[1], .11)
        self.assertEqual(p.route.count, 3)
        p.progress_pose, p.progress_time = p.pose, 0.
        self.assertGreater(p.step(0.)[0], 0)

    def test_opening_collects_then_pivots_and_pushes_with_inferred_cargo(self):
        p = SweepPolicy()
        p.update(scene((0., -.05, NORTH), [(0., .05)]))
        p.route = p.plan(0.)
        self.assertEqual([leg.mode for leg in p.route.legs], ['collect', 'turn', 'push', 'retreat'])
        p.progress_pose, p.progress_time = p.pose, 0.
        self.assertGreater(p.step(0.)[0], 0)
        p.update(scene((0., -.01, NORTH), [], .17))
        self.assertGreater(p.step(.17)[0], 0)
        p.update(scene((0., .09, NORTH), [], .34))
        self.assertEqual(p.step(.34), ZERO)
        self.assertEqual(p.carry_count, 1)
        self.assertEqual(p.leg_index, 1)
        self.assertEqual(p.route.legs[1].point, p.pose[:2])
        self.assertAlmostEqual(p.route.legs[2].point[1], p.pose[1])
        yaw = p.route.legs[1].yaw
        pivot = p.step(.35)
        self.assertEqual(pivot[:2], (0, 0))
        self.assertNotEqual(pivot[2], 0)
        p.update(scene((0., .09, yaw), [], .51))
        self.assertEqual(p.step(.51), ZERO)
        self.assertEqual(p.leg_index, 1)
        p.update(scene((0., .09, yaw), [], .68))
        self.assertEqual(p.step(.68), ZERO)
        self.assertGreater(p.step(.69)[0], 0)

    def test_opening_aims_at_a_block_just_outside_its_initial_wheel_gap(self):
        p = SweepPolicy()
        blocks = [(.035, .065)]
        p.update(scene((0., -.05, NORTH), blocks))
        p.route = p.plan(0.)
        self.assertIsNotNone(p.route)
        collect = p.route.legs[0]
        self.assertEqual(collect.mode, 'collect')
        self.assertAlmostEqual(collect.yaw, math.atan2(.115, .035))
        p.progress_pose, p.progress_time = p.pose, 0.
        self.assertEqual(p.step(0.), (0, 0, -MIN_WHEEL_PWM))
        p.update(scene((0., -.05, collect.yaw), blocks, .18))
        self.assertEqual(p.step(.24), (MIN_WHEEL_PWM, 0, 0))

    def test_opening_stops_at_collect_waypoint_when_block_slips_sideways(self):
        p = SweepPolicy()
        p.update(scene((0., -.05, NORTH), [(0., .05)]))
        p.route = p.plan(0.)
        p.progress_pose, p.progress_time = p.pose, 0.
        p.step(0.)
        for stamp in (.17, .34):
            p.update(scene((0., .09, NORTH), [(.075, .05)], stamp))
            self.assertEqual(p.step(stamp), ZERO)
        self.assertFalse(p.carrying)
        self.assertIsNone(p.route)

    def test_opening_waits_for_side_contact_before_crossing_the_seam(self):
        p = SweepPolicy()
        p.update(scene((-.46, -.30, NORTH), []))
        edge = p.side_edge(-1)
        p.route = Route((Leg((edge, -.30), NORTH, 'transit', edge=-1),
                         Leg((edge, .09), NORTH, 'transit'),
                         Leg((-.46, .09), 0., 'turn')), ('edge',), 0, (), 1.)
        p.progress_pose, p.progress_time = p.pose, 0.
        for stamp, x in ((0., -.46), (.20, -.46), (.35, -.49)):
            p.update(scene((x, -.30, NORTH), [], stamp))
            duty = p.step(stamp)
            self.assertEqual(duty[:1], (0,))
            self.assertGreater(duty[1], 0.)
            self.assertEqual(p.leg_index, 0)
        p.update(scene((-.49, -.30, NORTH), [], .55))
        self.assertEqual(p.step(.55), ZERO)
        self.assertEqual(p.leg_index, 1)
        self.assertAlmostEqual(p.route.legs[1].point[0], -.49)
        duty = p.step(.56)
        self.assertGreater(duty[0], 0.)
        self.assertEqual(duty[1:], (0, 0))

    def test_opening_can_cross_interior_when_both_wall_entries_are_unavailable(self):
        p = SweepPolicy()
        start = (.49, -.51, math.pi)
        p.update(scene(start, [(x, .09) for x in (-.43, -.30, -.20, 0., .20, .30, .43)]))
        transit_clear = p.transit_clear

        def wall_entry_blocked(a, b, yaw, obstacles, **kwargs):
            crosses_near_wall = a[1] < 0. < b[1] and max(abs(a[0]), abs(b[0])) > .47
            return not crosses_near_wall and transit_clear(a, b, yaw, obstacles, **kwargs)

        with mock.patch.object(p, 'transit_clear', side_effect=wall_entry_blocked):
            route = p.plan(0.)
        self.assertIsNotNone(route)
        self.assertFalse(any(leg.edge for leg in route.legs))
        push = next(leg for leg in route.legs if leg.mode == 'push')
        self.assertGreater(push.point[1], 0.)
        self.assertAlmostEqual(math.sin(push.yaw), 0.)

    def test_opening_collects_along_direct_crossing_then_reaches_horizontal_push(self):
        p = SynchronousSweep()
        pose = (.419, -.452, 1.602)
        blocks = [(-.563, .092), (-.434, .072), (-.320, .073), (-.213, .084),
                  (-.072, .056), (.103, .079), (.226, .086), (.307, .084),
                  (.406, .083), (.542, .083), (-.42, -.10), (.32, -.10)]
        p.update(scene(pose, blocks))
        route = p.plan(0.)
        self.assertIsNotNone(route)
        source = pose[:2]
        crossed_seam = False
        for leg in route.legs:
            if leg.mode == 'transit' and source[1] < 0. < leg.point[1]:
                crossed_seam = True
                self.assertTrue(leg.collects)
                self.assertAlmostEqual(source[0], leg.point[0])
            if leg.mode == 'push':
                self.assertGreater(leg.point[1], 0.)
            source = leg.point
        self.assertTrue(crossed_seam)
        self.assertTrue(all(y > 0. for _, y in route.targets))
        dt = .17
        for tick in range(65):
            stamp = tick * dt
            if p.route is not None and p.route.uses_cargo:
                blocks = [block for block in blocks
                          if not (abs(block[0] - pose[0]) < .018 and 0. < pose[1] - block[1] < .15)]
            p.update(scene(pose, blocks, stamp))
            duty = p.step(stamp)
            if p.phase == 'opening_push' and duty[0] > 0:
                self.assertGreater(p.carry_count, 0)
                push = p.route.legs[p.leg_index]
                self.assertAlmostEqual(math.sin(push.yaw), 0.)
                return
            drive = min(dt, SHORT_LEASE_S - STREAM_SEND_MARGIN_S) if p.short_motion else dt
            vx, vy, wz = estimate_motion(duty)
            dx, dy = world(vx * drive, vy * drive, pose[2])
            pose = (pose[0] + dx, pose[1] + dy, wrap(pose[2] + wz * drive))
        self.fail((pose, p.phase, p.reason))

    def test_side_approach_ends_with_a_pure_lateral_leg_on_both_sides(self):
        for side, contact_x in ((-1, -.49), (1, .518)):
            with self.subTest(side=side):
                p = SweepPolicy()
                p.stage = 'clusters'
                target = (side * .569, -.16)
                p.update(scene((0., -.35, NORTH), [target]))
                p.route = p.plan(0.)
                push_index = next(i for i, leg in enumerate(p.route.legs) if leg.mode == 'push')
                alignment, entry = p.route.legs[push_index - 2:push_index]
                self.assertEqual(alignment.yaw, NORTH)
                self.assertEqual(entry.yaw, NORTH)
                self.assertAlmostEqual(alignment.point[1], entry.point[1])
                self.assertLess(abs(alignment.point[0]), abs(entry.point[0]))
                p.leg_index = push_index - 1
                pose = (contact_x, entry.point[1], NORTH)
                p.update(scene(pose, [target], .05))
                p.progress_pose, p.progress_time = p.pose, .05
                duty = p.step(.05)
                self.assertEqual(duty[0], 0)
                self.assertLess(duty[1] * side, 0.)
                p.update(scene(pose, [target], .25))
                self.assertEqual(p.step(.25), ZERO)
                self.assertEqual(p.leg_index, push_index)
                self.assertGreater(p.step(.26)[0], 0.)
                self.assertAlmostEqual(p.route.legs[push_index].point[0], contact_x)

    def test_group_misses_defer_one_or_two_and_replan_for_three(self):
        targets = ((0., -.26), (0., -.22), (0., -.18), (0., -.14))
        other = (.30, -.12)
        for missed in (1, 2, 3):
            with self.subTest(missed=missed):
                p = SweepPolicy()
                p.stage = 'clusters'
                p.update(scene((0., -.40, NORTH), [*targets, other]))
                p.route = Route((Leg((0., .46), NORTH, 'push'),), ('group',), 0, targets, 4., targets)
                p.progress_pose, p.progress_time = p.pose, 0.
                p.step(0.)
                p.update(scene((0., -.31, NORTH), [*targets, other], .17))
                self.assertGreater(p.step(.17)[0], 0.)
                p.update(scene((0., .16, NORTH), [*targets[:missed], other], .34))
                self.assertGreater(p.step(.34)[0], 0.)
                p.update(scene((0., .46, NORTH), [*targets[:missed], other], .68))
                self.assertEqual(p.step(.68), ZERO)
                self.assertIsNone(p.route)
                self.assertEqual(len(p.pending()), missed + 1)
                self.assertEqual(len(p.route_targets()), 1 if missed <= 2 else missed + 1)
                self.assertEqual(p.stage_failures, int(missed > 2))

    def test_middle_waypoints_keep_normal_tolerance_on_a_push_route(self):
        p = SweepPolicy()
        p.update(scene((0., -.374, NORTH), [(0., -.19)]))
        p.route = Route((Leg((0., -.35), NORTH, 'transit'),
                         Leg((0., -.29), NORTH, 'transit'),
                         Leg((0., .50), NORTH, 'push')), ('north',), 0, (), 1.)
        self.assertEqual(p.step(0.), ZERO)
        self.assertEqual(p.leg_index, 1)

    def test_crossed_push_entry_waits_for_a_fresh_view_instead_of_reversing(self):
        for target_ahead in (True, False):
            with self.subTest(target_ahead=target_ahead):
                p = SweepPolicy()
                p.update(scene((0., -.325, NORTH), [(0., -.20)]))
                p.route = Route((Leg((0., -.30), NORTH, 'transit'),
                                 Leg((0., .50), NORTH, 'push')), ('north',), 0, (), 1.)
                p.progress_pose, p.progress_time = p.pose, 0.
                self.assertGreater(p.step(0.)[0], 0.)
                blocks = [(0., -.20)] if target_ahead else [(0., -.31)]
                p.update(scene((0., -.275, NORTH), blocks, .17))
                self.assertEqual(p.step(.17), ZERO)
                self.assertEqual(p.step(.20), ZERO)
                self.assertEqual(p.leg_index, 0)
                p.update(scene((0., -.275, NORTH), blocks, .34))
                self.assertEqual(p.step(.34), ZERO)
                if target_ahead:
                    self.assertEqual(p.leg_index, 1)
                    self.assertGreater(p.step(.35)[0], 0.)
                else:
                    self.assertIsNone(p.route)


class PushEvidenceTest(unittest.TestCase):
    def start_push(self, x=0., *, yaw=NORTH, car_x=0., end=.45):
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((car_x, -.26, yaw), [(x, -.17)]))
        p.route = Route((Leg((0., end), NORTH, 'push'),), ('k',), 0, (), 1.)
        p.progress_pose, p.progress_time = p.pose, 0.
        self.assertGreater(p.raw_command(0.)[0], 0)
        return p

    def test_centered_block_stays_inferred_after_visual_tracks_expire(self):
        p = self.start_push()
        for i, y in enumerate((-.22, -.16, -.11, -.06, -.01, .04, .09), start=1):
            stamp = i * .17
            # The vision stabilizer can still report the old position.
            p.update(scene((0., y, NORTH), [(0., -.17)] if i <= 3 else [], stamp)
                     | {'observed_blocks': []})
            self.assertGreater(p.raw_command(stamp)[0], 0)
            self.assertEqual(p.occluded_count, int(i > 1))
        self.assertFalse(p.blocks)

    def test_transit_counts_multiple_blocks_that_disappear_before_reaching_the_tag(self):
        p = SweepPolicy()
        blocks = [(0., -.12), (0., -.09), (.045, -.08)]
        p.update(scene((0., -.25, NORTH), blocks))
        p.route = Route((Leg((0., .12), NORTH, 'transit', forward_only=True, collects=True),
                         Leg((0., .12), 0., 'turn')), ('across',), 0, (), 0.)
        p.progress_pose, p.progress_time = p.pose, 0.
        self.assertEqual(p.step(0.), (MIN_WHEEL_PWM, 0, 0))
        p.update(scene((0., -.21, NORTH), [(.045, -.08)], .10))
        p.step(.10)
        p.update(scene((0., -.15, NORTH), [], .20))
        p.step(.20)
        self.assertEqual(p.estimated_cargo_count, 0)
        p.update(scene((0., -.07, NORTH), [], .32))
        self.assertEqual(p.estimated_cargo_count, 2)
        p.step(.32)
        p.update(scene((0., .12, NORTH), [], .48))
        self.assertEqual(p.step(.48), ZERO)
        self.assertEqual(p.estimated_cargo_count, 2)
        self.assertEqual(p.carry_count, 2)
        self.assertEqual(p.occluded_count, 0)

    def test_returned_block_is_removed_without_revoking_other_piece(self):
        p = self.start_push()
        p.update(scene((0., -.24, NORTH), [(0., -.17), (0., -.14)], .07))
        p.update(scene((0., -.19, NORTH), [], .17))
        p.update(scene((0., -.13, NORTH), [(0., -.166)], .29))
        self.assertEqual(p.occluded_count, 1)
        self.assertAlmostEqual(p.occluded_blocks[0].block.y, -.14)

    def test_cargo_estimate_accumulates_beyond_the_old_eight_block_limit(self):
        p = self.start_push()
        p.carry_count, p.carrying = 8, True
        p.update(scene((0., -.22, NORTH), [], .10))
        p.update(scene((0., -.16, NORTH), [], .20))
        self.assertEqual(p.estimated_cargo_count, 9)
        p.remember_intake()
        self.assertEqual(p.carry_count, 9)

    def test_edge_disappearance_and_side_reappearance_trigger_replanning(self):
        p = self.start_push(.055)
        p.update(scene((0., -.22, NORTH), [], .17))
        p.raw_command(.17)
        self.assertEqual(p.occluded_count, 0)
        p.update(scene((0., -.16, NORTH), [(.12, -.16)], .34))
        self.assertEqual(p.raw_command(.34), ZERO)
        self.assertIsNone(p.route)
        self.assertFalse(p.carrying)
        self.assertEqual(len(p.observed_blocks), 1)

    def test_side_reappearance_revokes_an_inferred_capture(self):
        p = self.start_push()
        p.update(scene((0., -.22, NORTH), [], .17))
        p.raw_command(.17)
        p.update(scene((0., -.16, NORTH), [], .34))
        p.raw_command(.34)
        self.assertEqual(p.occluded_count, 1)
        p.update(scene((0., -.10, NORTH), [(.12, -.10)], .51))
        self.assertEqual(p.raw_command(.51), ZERO)
        self.assertIsNotNone(p.route)
        self.assertEqual(p.occluded_count, 0)
        self.assertEqual(p.raw_command(.53), ZERO)
        self.assertIsNotNone(p.route)
        p.update(scene((0., -.10, NORTH), [(.12, -.10)], .68))
        self.assertEqual(p.raw_command(.68), ZERO)
        self.assertIsNone(p.route)

    def test_centerline_drift_cannot_turn_a_dropout_into_capture(self):
        p = self.start_push()
        p.update(scene((0., -.22, NORTH), [], .17))
        p.raw_command(.17)
        p.update(scene((-.045, -.16, NORTH), [], .34))
        self.assertEqual(p.raw_command(.34), ZERO)
        self.assertEqual(p.occluded_count, 0)
        self.assertFalse(p.occluded_blocks)

    def test_a_gap_between_frames_cannot_confirm_capture(self):
        p = self.start_push()
        p.update(scene((0., -.22, NORTH), [], .17))
        p.raw_command(.17)
        p.update(scene((0., -.16, NORTH), [], .60))
        self.assertEqual(p.raw_command(.60), ZERO)
        self.assertEqual(p.occluded_count, 0)
        self.assertFalse(p.occluded_blocks)

    def test_crossing_can_be_confirmed_on_a_second_frame_at_rest(self):
        p = self.start_push(end=-.16)
        p.update(scene((0., -.16, NORTH), [], .17))
        self.assertEqual(p.raw_command(.17), ZERO)
        self.assertIsNotNone(p.route)
        self.assertEqual(p.occluded_count, 0)
        p.update(scene((0., -.16, NORTH), [], .34))
        self.assertEqual(p.raw_command(.34), ZERO)
        self.assertIsNone(p.route)
        self.assertEqual(p.carry_count, 1)

    def test_a_block_ahead_is_evidence_but_a_block_behind_is_not(self):
        p = self.start_push()
        p.update(scene((0., -.20, NORTH), [(0., -.26), (0., .04)], .17))
        self.assertTrue(p.blocks_in_front(p.route.legs[0]))
        p.update(scene((0., -.20, NORTH), [(0., -.26)], .34))
        self.assertFalse(p.blocks_in_front(p.route.legs[0]))

    def test_push_turns_in_place_then_drives_straight_at_a_close_block(self):
        p = SweepPolicy()
        p.stage = 'clusters'
        blocks = [(0., -.17)]
        p.update(scene((0., -.26, NORTH + .30), blocks))
        p.route = Route((Leg((0., .45), NORTH, 'push'),), ('k',), 0, (), 1.)
        p.progress_pose, p.progress_time = p.pose, 0.
        self.assertEqual(p.step(0.), (0, 0, -MIN_WHEEL_PWM))
        p.update(scene((0., -.26, NORTH), blocks, .10))
        self.assertEqual(p.step(.15), ZERO)
        p.update(scene((0., -.26, NORTH), blocks, .18))
        self.assertEqual(p.step(.26), (MIN_WHEEL_PWM, 0, 0))

    def test_already_centered_close_block_gets_no_lateral_or_rotation_pwm(self):
        p = self.start_push(yaw=NORTH - .12, car_x=.02)
        self.assertEqual(p.raw_command(0.), (MIN_WHEEL_PWM, 0, 0))


class SweepStageTest(unittest.TestCase):
    """阶段推进与终态：abort 不等于完成，clusters 清完后进 done。"""

    def make(self, stage='opening'):
        policy = SynchronousSweep(duration=90.)
        policy.update(scene((0., -.2, 0.), [(0., -.3)], stamp=1.))
        policy.stage = stage
        return policy

    @staticmethod
    def route(key=('k',), mode='push'):
        return Route(legs=(Leg((0., -.4), 0., mode),), key=key, wall=2, focus=(), count=2.)

    def test_successful_route_advances_the_stage(self):
        policy = self.make('opening')
        policy.route = self.route()
        policy.finish(2.0, '推送结束')
        self.assertEqual(policy.stage, 'wall')
        self.assertEqual(policy.stage_failures, 0)
        self.assertFalse(policy.complete)
        self.assertIn('opening → wall', policy.reason)

    def test_failure_keeps_the_stage_and_counts_up(self):
        policy = self.make('wall')
        policy.route = self.route()
        policy.abort(2.0, '路线进度停滞')
        self.assertEqual(policy.stage, 'wall')          # 失败不推进
        self.assertEqual(policy.stage_failures, 1)
        self.assertFalse(policy.complete)
        self.assertIn('连续失败 1/3', policy.reason)

    def test_stage_is_skipped_only_after_three_consecutive_failures(self):
        policy = self.make('wall')
        for attempt in range(2):
            policy.route = self.route(key=('k', attempt))
            policy.abort(2.0 + attempt, '路线进度停滞')
            self.assertEqual(policy.stage, 'wall')
        policy.route = self.route(key=('k', 'last'))
        policy.abort(4.0, '路线进度停滞')
        self.assertEqual(policy.stage, 'clusters')
        self.assertEqual(policy.stage_failures, 0)
        self.assertIn('wall → clusters', policy.reason)

    def test_success_resets_the_consecutive_failure_count(self):
        policy = self.make('wall')
        policy.route = self.route(key=('k', 1))
        policy.abort(2.0, '停滞')
        policy.route = self.route(key=('k', 2))
        policy.finish(3.0, '推送结束')
        self.assertEqual(policy.stage, 'clusters')
        self.assertEqual(policy.stage_failures, 0)

    def test_clusters_wait_for_fresh_empty_frames_and_resume_for_returned_blocks(self):
        policy = self.make('clusters')
        policy.update(scene((0., -.2, 0.), [], stamp=2.))
        policy.route = self.route()
        policy.finish(2., 'push finished')
        self.assertEqual(policy.stage, 'clusters')
        for stamp in (2.2, 2.35):
            policy.update(scene((0., -.2, 0.), [], stamp=stamp))
            self.assertEqual(policy.step(stamp), ZERO)
            self.assertEqual(policy.stage, 'clusters')
        policy.update(scene((0., -.2, 0.), [], stamp=2.5))
        self.assertEqual(policy.step(2.5), ZERO)
        self.assertEqual(policy.stage, 'standby')
        self.assertFalse(policy.complete)
        policy.update(scene((0., -.2, 0.), [(0., -.3)], stamp=2.65))
        self.assertEqual(policy.step(2.65), ZERO)
        self.assertEqual(policy.step(2.68), ZERO)
        self.assertEqual(policy.stage, 'standby')
        policy.update(scene((0., -.2, 0.), [(0., -.3)], stamp=2.8))
        self.assertEqual(policy.step(2.8), ZERO)
        self.assertEqual(policy.stage, 'clusters')

    def test_successful_push_with_blocks_left_keeps_sweeping(self):
        """还有己方红块时推完一条不能进终态，否则第一铲成功就停住整局。"""
        policy = self.make('clusters')
        policy.route = self.route()
        policy.finish(2.0, '推送结束')
        self.assertEqual(policy.stage, 'clusters')
        self.assertFalse(policy.complete)
        self.assertNotEqual(policy.phase, 'done')

    def test_terminal_stage_does_not_advance_past_done(self):
        policy = self.make('done')
        policy.complete = True
        policy.route = self.route()
        policy.finish(2.0, '推送结束')
        self.assertEqual(policy.stage, 'done')
        self.assertTrue(policy.complete)

    def test_one_empty_frame_cannot_stop_the_sweep_permanently(self):
        policy = self.make('clusters')
        policy.update(scene((0., -.2, 0.), [], stamp=2.))
        self.assertEqual(policy.step(2.1), ZERO)
        self.assertEqual(policy.step(2.2), ZERO)
        self.assertEqual(policy.stage, 'clusters')
        self.assertFalse(policy.complete)

    def test_unplannable_route_is_a_failure_not_a_completed_stage(self):
        policy = self.make('opening')
        policy.route = None
        policy.finish(2.0, '当前无可达推送路线', failed=True)
        self.assertEqual(policy.stage, 'opening')
        self.assertEqual(policy.stage_failures, 1)

    def test_repeated_cluster_failures_never_complete_the_match(self):
        """最后一段推不动只能继续重试，不能当成「已清完」停到 90 秒结束。"""
        policy = self.make('clusters')
        for attempt in range(5):
            policy.route = self.route(key=('k', attempt))
            policy.abort(2.0 + attempt, '路线进度停滞')
            self.assertEqual(policy.stage, 'clusters')
            self.assertFalse(policy.complete)
            self.assertEqual(policy.phase, 'observe')
        self.assertEqual(policy.stage_failures, 3)
        self.assertIn('留在 clusters 阶段重试', policy.reason)
        # 最后一阶段反复失败时退一步再选，而不是 0.18 s 一次刷屏重试。
        self.assertAlmostEqual(policy.retry_at - 6.0, .8)

    def test_deferred_blocks_resume_once_no_other_own_blocks_remain(self):
        """暂留漏块只用于先清其余红块；只剩暂留块时不能永久卡在 guard。"""
        policy = self.make('clusters')
        policy.deferred_blocks = ((.10, -.20),)
        # 同时还有另一块时，优先只规划非暂留块。
        policy.update(scene((0., -.40, NORTH), [(.10, -.20), (-.25, -.20)], stamp=2.0))
        targets = policy.route_targets()
        self.assertEqual(len(targets), 1)
        self.assertAlmostEqual(targets[0].x, -.25)

        # 其余红块清完、只剩暂留块时，必须恢复清扫并清空 deferred_blocks。
        policy.update(scene((0., -.40, NORTH), [(.10, -.20)], stamp=3.0))
        policy.after_scene = 2.0
        policy.retry_at = 2.5
        self.assertEqual(len(policy.route_targets()), 1)
        policy.raw_command(3.0)
        self.assertEqual(policy.deferred_blocks, ())
        self.assertNotEqual(policy.phase, 'guard')
        self.assertIsNotNone(policy.job_started)
        self.assertIsNotNone(policy.planning_result)
        self.assertIsNotNone(policy.planning_result[0])
        policy.raw_command(3.05)
        self.assertIsNotNone(policy.route)

    def test_turn_pulse_duty_resets_across_finish_drop_recovery_and_leg_advance(self):
        """残留的 turn_pulse_duty 不能跨路线或跨段污染下一段运动。"""
        policy = self.make('opening')
        policy.turn_pulse_duty = (0, 0, MIN_WHEEL_PWM)
        policy.finish(2.0, '中止', failed=True)
        self.assertEqual(policy.turn_pulse_duty, ZERO)

        policy.turn_pulse_duty = (0, 0, MIN_WHEEL_PWM)
        policy.drop_route(2.5)
        self.assertEqual(policy.turn_pulse_duty, ZERO)

        # 路线推进到下一段时也必须清掉旧 turn_pulse_duty，不能把新段误锁进 _turn 等待态。
        policy = SweepPolicy(start_stage='clusters')
        policy.route = Route(
            (Leg((0., .12), 0., 'transit'), Leg((.44, .12), 0., 'push')),
            ('row',), 1, (), 1.,
        )
        policy.update(scene((0., .12, -0.50), [(.24, .12)], stamp=1.4))
        policy.progress_pose, policy.progress_time = policy.pose, 1.4
        policy.turn_pulse_duty = (0, 0, MIN_WHEEL_PWM)
        self.assertEqual(policy.raw_command(1.4), ZERO)
        self.assertEqual(policy.leg_index, 1)
        self.assertEqual(policy.turn_pulse_duty, ZERO)
        self.assertIsNone(policy.turn_pulse_until)

        # start_recovery 同样必须清零 turn_pulse_duty。
        policy.turn_pulse_duty = (0, 0, MIN_WHEEL_PWM)
        policy.start_recovery(2.0)
        self.assertEqual(policy.turn_pulse_duty, ZERO)


if __name__ == '__main__':
    unittest.main()
