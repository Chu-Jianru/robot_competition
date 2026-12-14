"""Offline route selection and front-push execution for the Windows task."""

import math
import time
import unittest
from unittest import mock

from chassis_link import STREAM_SEND_MARGIN_S, wheel_pwm
from run_task import SweepPolicy, can_start
from sweep_policy import (BRUSH_HALF, BRUSH_REACH, CLUSTER_MAX_SPAN, COLLECT_TARGET,
                          COLLECT_PASS_PAST, COLLECT_WALL_LIMIT, CORNER_DUTY, DELIVERY_MIN_Y,
                          ENDGAME_PARK_S, FENCE_INNER, FOCUS_RETRY_LIMIT, GATE_RETREAT, LANE_MEMORY_MAX_S,
                          LANE_MEMORY_S, MIN_WHEEL_PWM, NORTH, NORTH_PUSH_FINISH,
                          OPENING_PUSH_FINISH, OPPONENT_PARK_MIN_Y, OUTLINE, PUSH_ENTRY_TOLERANCE,
                          RECOVER_DUTY, RECOVER_LIMIT, RECOVER_PULSE_S, RECOVER_TURN_DUTY,
                          REPOSITION_LIMIT, SHORT_LEASE_S, TRAVEL_DUTY, TURN_DUTY, TURN_SLOW_DUTY,
                          TURN_SWEEP_TOLERANCE, UNLOAD_CLEAR, UNLOAD_RETREAT, UNLOAD_TOLERANCE,
                          WALL_PLAN_SCALE, WALL_WAYPOINT_TOLERANCE, WAYPOINT_TOLERANCE,
                          WHEEL_GAP_CENTER, ZERO, Leg, Route, clamp_duty, cluster_priority,
                          clusters, estimate_motion, legal_duty, local, merge_collinear,
                          transit_duty, travel_cost, world, wrap)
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
        """无单向挡板时，载物且目标在正后方要先掉头：倒车会把物块倒出来。"""
        p = SweepPolicy(one_way_gate=False)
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
        p = SweepPolicy(one_way_gate=False)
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
        p = SweepPolicy(one_way_gate=False)
        p.update(scene((0., -.20, 0.), []))          # 车头朝东，后退朝西 = 平行分界线
        p.carrying = True
        self.assertFalse(p.reverse_unsafe((-65, 0, 0)))
        self.assertTrue(p.safe(estimate_motion((-65, 0, 0)), 0.))

    def test_cargo_reverse_is_allowed_near_the_boundary(self):
        """贴边后退是脱困动作，物块本来就在墙边，倒出来也还在己方半区。

        这里只验证载物规则本身放行；`safe()` 在贴墙时仍会因边界拦下朝墙的后退，
        那是另一套约束，不能混在一起断言。
        """
        p = SweepPolicy(one_way_gate=False)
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
            p = SweepPolicy(one_way_gate=False)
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
        p = SweepPolicy(one_way_gate=False)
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
        p = SweepPolicy(one_way_gate=False)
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
        p = SweepPolicy(one_way_gate=False)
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
        p = SweepPolicy(one_way_gate=False)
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
        # 4 s 内毫无进度：先强力脱困，路线保留；单向挡板模式下第 3 次升级为短退脱开障碍。
        self.assertGreater(p.raw_command(6.)[0], 0.)
        pose = p.pose
        blocks = [(0., -.16)]
        p.update(scene(pose, blocks, stamp=7.2))
        self.assertGreater(p.raw_command(7.2)[2], 0)
        self.assertEqual(p.recover_count, 1)
        self.assertEqual(p.raw_command(7.2 + RECOVER_PULSE_S + .02), ZERO)
        p.update(scene(pose, blocks, stamp=7.6))
        self.assertLess(p.raw_command(7.6)[2], 0)
        p.update(scene(pose, blocks, stamp=8.0))
        self.assertLess(p.raw_command(8.0)[0], 0)
        self.assertEqual(p.recover_count, RECOVER_LIMIT)
        p.update(scene(pose, blocks, stamp=8.4))
        self.assertEqual(p.raw_command(8.4), ZERO)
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
        p = SweepPolicy(one_way_gate=False)
        p.carrying = True
        p.update(scene((0., -.20, NORTH), []))
        for index in range(RECOVER_LIMIT):
            duty = p.start_recovery(index * .3)
            self.assertEqual(duty[:2], (0, 0))
            self.assertEqual(duty[2], RECOVER_TURN_DUTY if index % 2 == 0 else -RECOVER_TURN_DUTY)
            self.assert_legal(duty, 'recovery-carrying')

        # 单向挡板模式下，全部脱困动作（含强力短退）同样必须严格合法。
        p_gate = SweepPolicy(one_way_gate=True)
        p_gate.carrying = True
        p_gate.update(scene((0., -.20, NORTH), []))
        duties = [p_gate.start_recovery(index * .3) for index in range(RECOVER_LIMIT)]
        for duty in duties:
            self.assert_legal(duty, 'recovery-one-way-gate')
        self.assertEqual(duties[-1], (-RECOVER_DUTY, 0, 0))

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
        self.assertLess(p.step(.20)[0], 0.)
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
        self.assertLess(p.step(.2)[0], 0.)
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
                self.assertGreater(p.step(.25)[0], 0.)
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
        policy.update(scene((0., .25, 0.), [], stamp=2.))
        policy.route = self.route()
        policy.finish(2., 'push finished')
        self.assertEqual(policy.stage, 'clusters')
        for stamp in (2.2, 2.35):
            policy.update(scene((0., .25, 0.), [], stamp=stamp))
            self.assertEqual(policy.step(stamp), ZERO)
            self.assertEqual(policy.stage, 'clusters')
        policy.update(scene((0., .25, 0.), [], stamp=2.5))
        self.assertEqual(policy.step(2.5), ZERO)
        self.assertEqual(policy.stage, 'standby')
        self.assertFalse(policy.complete)
        policy.update(scene((0., .25, 0.), [(0., -.3)], stamp=2.65))
        self.assertEqual(policy.step(2.65), ZERO)
        self.assertEqual(policy.step(2.68), ZERO)
        self.assertEqual(policy.stage, 'standby')
        policy.update(scene((0., .25, 0.), [(0., -.3)], stamp=2.8))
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
        self.assertGreater(policy.raw_command(1.4)[0], 0)
        self.assertEqual(policy.leg_index, 1)
        self.assertEqual(policy.turn_pulse_duty, ZERO)
        self.assertIsNone(policy.turn_pulse_until)

        # start_recovery 同样必须清零 turn_pulse_duty。
        policy.turn_pulse_duty = (0, 0, MIN_WHEEL_PWM)
        policy.start_recovery(2.0)
        self.assertEqual(policy.turn_pulse_duty, ZERO)

    def test_one_way_gate_allows_reverse_and_keeps_cargo_across_retreat(self):
        """加装前方单向挡板后：场地中间载物倒车安全、倒车卸货不清空车底物块、推途中不因挡板遮挡丢路线。"""
        p = SweepPolicy()
        self.assertTrue(p.one_way_gate)
        p.stage = 'clusters'
        p.carrying, p.carry_count = True, 3
        p.update(scene((0., -.20, NORTH), []))
        self.assertFalse(p.reverse_unsafe((-65, 0, 0)))
        self.assertTrue(p.safe(estimate_motion((-65, 0, 0)), 0.))
        legs = p.path_legs(((0., -.20), (0., -.32)), NORTH, [], (0., -.20))
        self.assertEqual([leg.mode for leg in legs], ['turn', 'transit'])
        self.assertTrue(legs[-1].forward_only)
        # 倒车段结束后车底仍有物块（被单向挡板留在腔内）。
        p.unload_done(.5, NORTH)
        self.assertTrue(p.carrying)
        self.assertEqual(p.carry_count, 3)
        # 载物推送时红块被车底遮挡不可见，也不会触发「车道内无可收红块」中途跳路。
        p.route = Route((Leg((0., .45), NORTH, 'push'),), ('k',), 0, (), 1.)
        p.progress_pose, p.progress_time = p.pose, 0.
        for stamp, y in ((.6, -.10), (.8, .02), (1.0, .14)):
            p.update(scene((0., y, NORTH), [], stamp=stamp))
            self.assertGreater(p.raw_command(stamp)[0], 0)
            self.assertIsNotNone(p.route)

    def test_collect_stage_switches_only_at_nine_even_after_twenty_seconds(self):
        """优先收集己方红块，按车底数量切换推送阶段。"""
        p = SynchronousSweep(duration=90., start_stage='collect')
        # 场内同时有己方块 (y < 0) 和对方块 (y > 0)
        blocks = [(.0, -.20), (.0, -.16), (.0, .25)]
        p.update(scene((0., -.42, NORTH), blocks, stamp=0.))
        p.step(0.)
        route = p.plan(0.)
        self.assertIsNotNone(route)
        self.assertEqual(route.legs[-1].mode, 'scoop')
        # 收集终点只越过己方目标块约 COLLECT_PASS_PAST，不推到对方北墙也不附带 retreat。
        self.assertLess(route.legs[-1].point[1], .10)
        self.assertNotIn('retreat', [leg.mode for leg in route.legs])
        # 所有目标必须都是己方半区红块。
        self.assertTrue(all(y < 0. for _, y in route.targets))
        p.carry_count = 8
        p.update(scene((0., -.42, NORTH), blocks, stamp=30.))
        p.step(30.)
        self.assertEqual(p.stage, 'collect')
        self.assertEqual(COLLECT_TARGET, 9)
        p.carry_count = 9
        p.step(30.01)
        self.assertEqual(p.stage, 'clusters')
        self.assertIsNone(p.route)
        self.assertIsNone(p.job_started)

    def test_clearing_own_half_from_home_side_parks_in_opponent_half(self):
        """己方半区清空而车仍在己方半区时，自动进入 park 阶段开往对方半区停靠。"""
        p = SynchronousSweep(duration=90., start_stage='clusters')
        p.update(scene((0., -.20, NORTH), [], stamp=1.0))
        p.step(1.0)
        for stamp in (1.2, 1.4, 1.6):
            p.update(scene((0., -.20, NORTH), [], stamp=stamp))
            p.step(stamp)
        self.assertEqual(p.stage, 'park')
        route = p.plan(1.6)
        self.assertIsNotNone(route)
        self.assertEqual(route.legs[-1].mode, 'park')
        self.assertGreaterEqual(route.legs[-1].point[1], OPPONENT_PARK_MIN_Y)
        # 开进对方半区到位后进入 standby。
        p.route = route
        p.leg_index = len(route.legs) - 1
        p.progress_pose, p.progress_time = p.pose, 1.6
        p.update(scene((route.legs[-1].point[0], OPPONENT_PARK_MIN_Y + .06, NORTH), [], stamp=2.0))
        p.step(2.0)
        self.assertEqual(p.stage, 'standby')

    def test_endgame_forces_park_into_opponent_half(self):
        """限时赛最后 ENDGAME_PARK_S 秒车仍在己方半区时，立刻切入 park 开往对方半区。"""
        p = SynchronousSweep(duration=90., start_stage='clusters')
        p.update(scene((0., -.25, 0.), [(0., -.15)], stamp=0.))
        p.step(0.)
        p.route = Route((Leg((.30, -.25), 0., 'transit'),), ('t',), 0, (), 0.)
        p.progress_pose, p.progress_time = p.pose, 0.
        now = 90. - ENDGAME_PARK_S + 1.0
        p.update(scene((0., -.25, 0.), [(0., -.15)], stamp=now))
        p.step(now)
        self.assertEqual(p.stage, 'park')
        self.assertIsNone(p.route)

    def test_wall_jammed_recovery_moves_away_from_wall_instead_of_spinning(self):
        """贴墙顶死（如南墙 -0.555 m 车头朝南）时，脱困第 1 次直接退离墙面而非原地死拧。"""
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((-.43, -.555, -NORTH), []))
        p.route = Route((Leg((-.43, -.555), NORTH, 'turn'),), ('k',), 0, (), 0.)
        duty1 = p.start_recovery(1.0)
        # 车头朝南顶住南墙，退离墙面即倒车（vx < 0）进入场地内部。
        self.assertLess(duty1[0], 0)
        self.assertEqual(duty1[2], 0)
        self.assertEqual(abs(duty1[0]), RECOVER_DUTY)
        # 净空足够时不设 wall_pulse，避免主循环先发刹车 STOP 吃掉脱困脉冲。
        self.assertFalse(p.wall_pulse)
        # 若第 1 次未动，第 2 次换动作不死循环同一指令。
        duty2 = p.start_recovery(1.3)
        self.assertNotEqual(duty2, duty1)

    def test_collect_ignores_swallowed_ghost_block_under_chassis_and_scoops_wall_block_directly(self):
        """刚收进车底的残影块不能触发回头去蓝区空地，贴东墙单块直接顺向收集。"""
        p = SynchronousSweep(duration=90., start_stage='collect')
        # 先看到两块：车底正下方将要消失的 (.25, -.09) 和最右侧贴东墙的 (.52, -.09)
        p.update(scene((.25, -.01, 0.), [(.25, -.09), (.52, -.09)], stamp=1.0))
        # 下一帧 (.25, -.09) 已被车压住消失，但记忆中仍在 self.blocks 里；
        # 只有 (.52, -.09) 留在 observed_blocks 中。
        p.update(scene((.25, -.01, 0.), [(.52, -.09)], stamp=1.1))
        route = p.plan(1.1)
        self.assertIsNotNone(route)
        scoop = route.legs[-1]
        self.assertEqual(scoop.mode, 'scoop')
        # 必须瞄准可见的东墙红块，而不是朝正南拐向 (.25, -.22) 空地。
        self.assertTrue(all(x > .45 for x, _ in route.targets))
        self.assertAlmostEqual(scoop.yaw, 0., places=2)
        self.assertGreater(scoop.point[0], .52)

    def test_recovery_count_resets_after_sustained_progress(self):
        """脱困成功并继续推进后重置计数，避免同一段后半程再次遇阻时直接弃路。"""
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((0., -.30, NORTH), [(0., -.10)], stamp=0.))
        p.route = Route((Leg((0., .45), NORTH, 'push'),), ('k',), 0, (), 1.)
        p.progress_pose, p.progress_time = p.pose, 0.
        p.recover_count = 2
        p.update(scene((0., -.24, NORTH), [(0., -.10)], stamp=.2))
        p.raw_command(.2)
        self.assertEqual(p.recover_count, 0)


class MatchPolicyTest(unittest.TestCase):
    def test_wide_row_uses_near_end_with_room_to_pivot_on_both_sides(self):
        # 00:43:16 录屏开局近似位置。两端各留一块贴墙块，内排八块。
        row = [(-.53, -.09), (-.42, -.10), (-.33, -.11), (-.20, -.09), (-.11, -.11),
               (0., -.12), (.10, -.12), (.26, -.13), (.39, -.12), (.50, -.11)]
        for mirror in (1, -1):
            with self.subTest(mirror=mirror):
                p = SynchronousSweep(start_stage='collect')
                blocks = [(x * mirror, y) for x, y in row]
                p.update(scene((-.43 * mirror, -.48, NORTH), blocks + [(x, .075) for x, _ in blocks]))
                route = p.plan(0.)
                pivot, scoop = route.legs[-2:]
                self.assertEqual((pivot.mode, scoop.mode), ('turn', 'scoop'))
                self.assertLess(pivot.point[0] * mirror, -.46)
                self.assertGreater(math.cos(scoop.yaw) * mirror, .99)
                self.assertEqual(set(route.targets), set(blocks[1:-1]))
                self.assertTrue(p.turn_clear(pivot.point, route.legs[-3].yaw, pivot.yaw, ()))

    def test_single_block_uses_near_approach_without_a_second_u_turn(self):
        p = SynchronousSweep(start_stage='collect')
        p.carry_count, p.carrying = 4, True
        p.update(scene((.50, -.14, 0.), [(-.34, -.12), (-.58, -.09), (.50, -.10)]))
        route = p.plan(0.)
        self.assertEqual(route.targets, ((-.34, -.12),))
        self.assertLess(math.cos(route.legs[-1].yaw), -.95)
        self.assertTrue(all(leg.point[0] > -.34 for leg in route.legs[:-1]))
        self.assertEqual(sum(leg.mode == 'turn' for leg in route.legs), 1)

    def test_cluster_southbound_approach_keeps_push_target_clear(self):
        target = (.10, -.01)
        for x in (-.30, .10, .35):
            with self.subTest(x=x):
                p = SynchronousSweep(start_stage='clusters')
                p.update(scene((x, .40, -NORTH), [target]))
                route = p.plan(0.)
                self.assertEqual(route.targets, (target,))
                prev = p.pose[:2]
                for leg in route.legs:
                    if leg.mode == 'push':
                        break
                    if leg.mode == 'transit':
                        dx, dy = leg.point[0] - prev[0], leg.point[1] - prev[1]
                        along, lateral = local(target[0] - prev[0], target[1] - prev[1], math.atan2(dy, dx))
                        if 0. <= along <= math.hypot(dx, dy):
                            self.assertGreater(abs(lateral), .105)
                        prev = leg.point
                self.assertEqual(leg.mode, 'push')
                self.assertLess(prev[1], target[1] - .15)

    def test_loaded_scoop_only_continues_for_remaining_inline_targets(self):
        target = (.18, .08)
        for count, visible, keep in ((9, target, True), (14, target, False), (9, (.06, .08), False)):
            with self.subTest(count=count, visible=visible):
                p = SynchronousSweep(start_stage='collect')
                p.carry_count, p.carrying = count, True
                p.update(scene((0., .08, 0.), [visible]))
                p.route = Route((Leg((.32, .08), 0., 'scoop', collects=True),), ('c',), 0, (), 1, (target,))
                p.progress_pose, p.progress_time = p.pose, 0.
                self.assertEqual(p.step(0.)[0] > 0, keep)
                self.assertEqual(p.stage, 'collect' if keep else 'clusters')

    def test_full_load_is_delivered_once_before_zero_centered_wall_run(self):
        p = SynchronousSweep(start_stage='collect')
        p.carry_count, p.carrying = 10, True
        blocks = [(-.58, -.07), (-.58, -.10), (.58, -.10)]
        p.update(scene((-.02, .07, NORTH), blocks))
        self.assertEqual(p.step(0.), ZERO)
        self.assertEqual(p.stage, 'clusters')
        p.route = p.plan(0.)
        self.assertTrue(p.route.uses_cargo)
        push, retreat = p.route.legs
        self.assertEqual((push.mode, retreat.mode), ('push', 'retreat'))
        self.assertAlmostEqual(push.point[1], NORTH_PUSH_FINISH)
        p.progress_pose, p.progress_time = p.pose, 0.
        self.assertGreater(p.step(.01)[0], 0)
        p.update(scene((*push.point, NORTH), blocks, .20))
        self.assertLess(p.step(.20)[0], 0)
        p.update(scene((*retreat.point, NORTH), blocks, .40))
        p.step(.40)
        self.assertTrue(p.delivery_done)
        self.assertEqual(p.estimated_cargo_count, 10)
        p.update(scene((-.02, .07, NORTH), blocks, .60))
        self.assertFalse(p.plan(.60).uses_cargo)

    def test_delivery_respects_centered_home_push_and_blocked_empty_field(self):
        p = SynchronousSweep(start_stage='collect')
        p.stage = 'clusters'
        p.carry_count, p.carrying = 10, True
        p.update(scene((0., .08, NORTH), [(-.25, -.10), (-.58, -.10)]))
        route = p.plan(0.)
        self.assertFalse(route.uses_cargo)
        self.assertIn((-.25, -.10), route.targets)

        p = SynchronousSweep(start_stage='collect')
        p.stage = 'clusters'
        p.carry_count, p.carrying = 10, True
        for i in range(6):
            now = i * .10
            p.update(scene((0., .22, NORTH), [], now, obstacles=[(0., .45, .05, .05)]))
            self.assertEqual(p.step(now), ZERO)
        self.assertEqual(p.stage, 'standby')

    def test_edge_alignment_waits_for_post_stop_pose_before_reversing(self):
        p = SynchronousSweep(start_stage='clusters')
        edge = Leg((-.54, -.22), NORTH, 'transit', edge=-1)
        p.route = Route((edge,), ('edge',), 0, (), 0)
        p.update(scene((-.43, -.22, NORTH + .32), []))
        p.progress_pose, p.progress_time = p.pose, 0.
        self.assertEqual(p.step(.14), (0, 0, -TURN_SLOW_DUTY))
        cutoff = p.edge_turn_cutoff
        self.assertLess(cutoff, .14 + SHORT_LEASE_S)
        self.assertEqual(p.step(.18), (0, 0, -TURN_SLOW_DUTY))
        self.assertEqual(p.edge_turn_cutoff, cutoff)
        p.update(scene((-.43, -.22, NORTH - .36), [], .15))
        self.assertEqual(p.step(.30), ZERO)
        self.assertEqual(p.step(.40), ZERO)
        p.update(scene((-.43, -.22, NORTH - .08), [], .35))
        self.assertGreater(p.step(.48)[1], 0)

    def test_edge_hug_exempts_only_planned_front_block_and_remembers_side_hit(self):
        target = (-.54, -.14)
        p = SynchronousSweep(start_stage='clusters')
        edge = Leg((-.54, -.20), NORTH, 'transit', edge=-1)
        p.route = Route((edge,), ('edge',), 0, (target,), 0, (target,))
        p.update(scene((-.43, -.20, NORTH), [target]))
        p.progress_pose, p.progress_time = p.pose, 0.
        duty = p.step(0.)
        self.assertGreater(duty[1], 0)
        self.assertTrue(p.safe(estimate_motion(duty), 0.))
        p.update(scene(p.pose, [target, (-.51, -.25)], .10))
        self.assertFalse(p.safe(estimate_motion(duty), .10))
        self.assertEqual(p.step(.10), ZERO)
        self.assertIsNone(p.route)
        self.assertEqual(p.failure_hits[('edge',)], 1)

    def test_scoop_heading_correction_does_not_start_opening_pulse(self):
        p = SynchronousSweep(start_stage='collect')
        p.update(scene((0., -.1, .40), [(.18, -.1)]))
        p.route = Route((Leg((.36, -.1), 0., 'scoop', collects=True),), ('s',), 0, (), 1)
        p.progress_pose, p.progress_time = p.pose, 0.
        self.assertEqual(p.step(0.), (0, 0, -TURN_SLOW_DUTY))
        self.assertIsNone(p.turn_pulse_until)
        self.assertFalse(p.wall_pulse)

    def test_ninth_confirmed_intake_preempts_active_scoop(self):
        p = SynchronousSweep(start_stage='collect')
        p.carry_count, p.carrying = 8, True
        p.update(scene((0., -.28, NORTH), [(0., -.17)]))
        p.route = Route((Leg((0., -.04), NORTH, 'scoop', collects=True),), ('c',), 0, (), 1.)
        p.progress_pose, p.progress_time = p.pose, 0.
        p.step(0.)
        p.update(scene((0., -.22, NORTH), [], .10))
        p.step(.10)
        self.assertEqual((p.stage, p.estimated_cargo_count), ('collect', 8))
        p.update(scene((0., -.16, NORTH), [], .20))
        self.assertEqual(p.step(.20), ZERO)
        self.assertEqual((p.stage, p.estimated_cargo_count), ('clusters', 9))
        self.assertIsNone(p.route)
        p.drop_route(.21)
        self.assertEqual(p.estimated_cargo_count, 9)

    def test_opponent_only_is_collected_or_pushed_from_its_own_side(self):
        for stage in ('collect', 'clusters'):
            p = SynchronousSweep(start_stage=stage)
            p.update(scene((.04, -.25, NORTH), [(.04, .24), (.04, .58)]))
            route = p.plan(0.)
            self.assertEqual(route.targets, ((.04, .24),))
            if stage == 'collect':
                self.assertEqual(route.legs[-1].mode, 'scoop')
                self.assertLess(route.legs[-1].point[1], .42)
            else:
                entry, push, back = route.legs[-3:]
                self.assertGreater(entry.point[1], 0.)
                self.assertEqual((push.mode, push.yaw, push.point[1]), ('push', NORTH, NORTH_PUSH_FINISH))
                self.assertEqual(back.mode, 'retreat')

    def test_only_unfinished_opponent_blocks_wake_standby(self):
        for count, stage in ((8, 'collect'), (9, 'clusters')):
            p = SynchronousSweep(start_stage='collect')
            p.carry_count = count
            p.stage = p.phase = 'standby'
            for stamp in (0., .15, .30):
                p.update(scene((0., .30, NORTH), [(.08, .58)], stamp))
                p.step(stamp)
            self.assertEqual(p.stage, 'standby')
            for stamp in (.45, .60):
                p.update(scene((0., .30, NORTH), [(.08, .18)], stamp))
                p.step(stamp)
            self.assertEqual(p.stage, stage)

    def test_both_sides_reject_swept_wheel_path_and_turn_first(self):
        for side in (-1, 1):
            p = SweepPolicy(start_stage='collect')
            start, end = (0., -.2), (side * .32, -.2)
            p.update(scene((*start, NORTH), [(side * .21, -.30)]))
            self.assertFalse(p.transit_clear(start, end, NORTH, []))
            self.assertTrue(p.transit_clear(start, (-end[0], end[1]), NORTH, []))
            legs = p.path_legs((start, end), NORTH, [], start)
            self.assertEqual([leg.mode for leg in legs], ['turn', 'transit'])
            self.assertTrue(legs[-1].forward_only)
            self.assertAlmostEqual(math.cos(legs[-1].yaw), side)
            self.assertTrue(p.transit_clear(start, end, legs[-1].yaw, []))

    def test_new_block_stops_lateral_motion_even_in_obstacle_fallback(self):
        p = SynchronousSweep(start_stage='collect')
        p.update(scene((0., -.2, NORTH), []))
        p.route = Route((Leg((.3, -.2), NORTH, 'transit'),), ('t',), 0, (), 0.)
        p.progress_pose, p.progress_time = p.pose, 0.
        self.assertLess(p.step(0.)[1], 0)
        p.update(scene((0., -.2, NORTH), [(.12, -.23)], .12))
        self.assertFalse(p.safe((0., -.24, 0.), .12))
        self.assertEqual(p.step(.12), ZERO)
        self.assertIsNone(p.route)

    def test_edge_push_waits_for_contact_and_reacquires_after_drift(self):
        for side, contact in ((-1, -.497), (1, .523)):
            p = SynchronousSweep(start_stage='clusters')
            blocks = [(side * .51, -.12)]
            def frame(x, stamp):
                return scene((x, -.242, NORTH), blocks, stamp) | {'side_walls': ((-.6, 0.), (.6, 0.))}
            p.update(frame(0., 0.))
            p.route = p.plan(0.)
            p.leg_index = next(i for i, leg in enumerate(p.route.legs) if leg.edge == side)
            p.progress_pose, p.progress_time = p.pose, 0.
            for stamp, gap in ((.1, .009), (.32, .009), (.45, 0.)):
                p.update(frame(contact - side * gap, stamp))
                duty = p.step(stamp)
                self.assertEqual(duty[0], 0)
                self.assertLess(side * duty[1], 0)
            p.update(frame(contact, .65))
            self.assertGreater(p.step(.65)[0], 0)
            p.update(frame(contact - side * .02, .8))
            self.assertEqual(p.step(.8), ZERO)
            self.assertEqual(p.route.legs[p.leg_index].edge, side)
            self.assertLess(side * p.step(.81)[1], 0.)

    def test_endgame_cancels_pending_plan_and_never_leaves_opponent_half(self):
        p = SynchronousSweep(start_stage='collect')
        p.start_time = 0.
        p.update(scene((0., -.3, NORTH), [(0., -.1)], 79.9))
        p.step(79.9)
        self.assertIsNotNone(p.planning_result)
        p.update(scene((0., -.3, NORTH), [(0., -.1)], 80.))
        p.step(80.)
        self.assertEqual(p.stage, 'park')
        self.assertEqual(p.planning_result[0].legs[-1].mode, 'park')
        p.step(80.01)
        self.assertGreater(p.step(80.02)[0], 0)
        p.update(scene((0., .26, NORTH), [(0., -.1)], 84.))
        self.assertEqual(p.step(84.), ZERO)
        self.assertEqual(p.stage, 'standby')
        for stamp in (84.1, 84.2, 89.99, 90.):
            p.update(scene((0., .26, NORTH), [(0., -.1), (.3, .13)], stamp))
            self.assertEqual(p.step(stamp), ZERO)
            self.assertIsNone(p.route)
        self.assertEqual(p.phase, 'ended')

    def test_endgame_interrupts_retreat_and_accounts_for_rear_corner(self):
        p = SweepPolicy(start_stage='clusters')
        p.start_time = 0.
        self.assertFalse(p.in_opponent_half((0., .18, 1.0)))
        p.update(scene((0., .26, NORTH), [(0., -.1)], 81.))
        p.route = Route((Leg((0., .09), NORTH, 'retreat'),), ('t',), 0, (), 0.)
        self.assertEqual(p.step(81.), ZERO)
        self.assertIsNone(p.route)
        self.assertEqual(p.stage, 'standby')

    def test_seamless_intake_transition_preserves_unconfirmed_occlusion_and_collect_centers_wheel_gap(self):
        p = SynchronousSweep(start_stage='collect')
        # 收集选路应优先对准轮间中心（Tag 右偏 +WHEEL_GAP_CENTER，使左/右轮内缘居中包住物块）。
        p.update(scene((0., -.45, NORTH), [(0., -.18)], stamp=0.))
        route = p.plan(0.)
        self.assertIsNotNone(route)
        scoop_leg = route.legs[-1]
        self.assertAlmostEqual(scoop_leg.point[0], WHEEL_GAP_CENTER, places=3)

        # 同向从 transit(collects=True) 无缝切到 scoop(collects=True) 时，未确认的遮挡轨迹应保留并在越过 Tag 后计入。
        p.update(scene((0., -.30, NORTH), [(0., -.20)], stamp=.10))
        p.route = Route(
            (Leg((0., -.24), NORTH, 'transit', collects=True),
             Leg((0., -.07), NORTH, 'scoop', collects=True)),
            ('collect',), 0, (), 1.,
        )
        p.progress_pose, p.progress_time = p.pose, .10
        p.push_start = (0., -.30)
        p.update(scene((0., -.235, NORTH), [], stamp=.22))
        self.assertEqual(len(p.occluded_blocks), 1)
        self.assertIsNone(p.occluded_blocks[0].confirmed_at)
        p.step(.22)
        self.assertEqual(p.leg_index, 1)
        self.assertEqual(len(p.occluded_blocks), 1)
        p.update(scene((0., -.18, NORTH), [], stamp=.34))
        self.assertEqual(p.estimated_cargo_count, 1)

    def test_side_blocked_catches_trailing_wheel_sweep_and_step_stops_on_far_leg_block(self):
        p = SweepPolicy(start_stage='collect')
        # 车居中且轮区前方范围内有块 (-0.15, -0.25)，从 (-0.15, -0.28) 纯向右横移到 (+0.15, -0.28) 时，
        # 尾随左轮会横扫过 (-0.15, -0.25)，side_blocked 必须拦下；小幅微调 (0.01 m) 不误报。
        p.update(scene((-.15, -.28, NORTH), [(-.15, -.25)], stamp=0.))
        self.assertTrue(p.side_blocked((-.15, -.28), (.15, -.28), NORTH))
        self.assertFalse(p.side_blocked((-.15, -.28), (-.14, -.28), NORTH))

        # 执行纯侧移段途中在稍远处（15 cm 外）新出现红块时，step() 应停机丢弃路线以便重规划为先转向。
        p.update(scene((0., -.20, NORTH), [], stamp=.10))
        p.route = Route((Leg((.30, -.20), NORTH, 'transit'),), ('t',), 0, (), 0.)
        p.progress_pose, p.progress_time = p.pose, .10
        self.assertLess(p.step(.10)[1], 0)
        p.update(scene((0., -.20, NORTH), [(.15, -.23)], stamp=.22))
        self.assertEqual(p.step(.22), ZERO)
        self.assertIsNone(p.route)

    def test_reposition_turns_forward_when_lateral_moves_are_blocked_by_blocks(self):
        p = SweepPolicy(start_stage='clusters')
        # 车贴东墙车头朝东，前方顶墙、后方直退路径上有对手车体阻挡，侧向直移又有红块挡路时，
        # plan_reposition 应规划出先转向再前向绕行的路线，而不是直接倒车撞障碍或横扫物块。
        blocks = [(.48, .35), (.48, .08)]
        p.update(scene((.48, .22, 0.), blocks, stamp=0., obstacles=[(.20, .22, .04, .04)]))
        route = p.plan_reposition(0., [Object(.30, .04, .01, .01, False)], p.forecast_obstacles())
        self.assertIsNotNone(route)
        self.assertEqual(route.legs[0].mode, 'turn')
        self.assertEqual(route.legs[-1].mode, 'reposition')
        self.assertTrue(route.legs[-1].forward_only)

    def test_mixed_west_wall_cluster_forces_edge_hugging_and_steps_back_around_side_block(self):
        p = SynchronousSweep(start_stage='clusters')
        # 近机位西墙混杂团：一块贴墙 (-0.51)，另一块稍微靠内 (-0.46)，且进场横移处有块挡路 (-0.45, -0.26)。
        blocks = [(-.51, -.08), (-.46, -.10), (-.45, -.26)]
        p.update(scene((-.30, -.40, NORTH), blocks, stamp=0.)
                 | {'side_walls': ((-.6, 0.), (.6, 0.)), 'opponent_wall_ground': .594, 'opponent_wall_slope': 0.})
        route = p.plan(0.)
        self.assertIsNotNone(route)
        edge_legs = [leg for leg in route.legs if leg.edge == -1]
        self.assertTrue(edge_legs)
        # 应自动退到更后方无块空区先贴西墙，再沿西墙北上进入推送。
        self.assertLess(edge_legs[0].point[1], -.26)
        push_leg = next(leg for leg in route.legs if leg.mode == 'push')
        self.assertAlmostEqual(push_leg.point[0], p.side_edge(-1), places=3)

    def test_edge_physical_stall_settles_without_reacquire_loop_and_hugs_wall_during_push(self):
        p = SynchronousSweep(start_stage='clusters')
        blocks = [(-.51, -.12)]
        contact = -.479  # 距西墙物理贴边读数尚差 ~12–18 mm（如近机位围栏/导板顶住），停住不前。
        p.update(scene((0., -.242, NORTH), blocks, 0.) | {'side_walls': ((-.60, 0.), (.6, 0.))})
        p.route = p.plan(0.)
        p.leg_index = next(i for i, leg in enumerate(p.route.legs) if leg.edge == -1)
        edge_y = p.route.legs[p.leg_index].point[1]
        p.progress_pose, p.progress_time = (0., edge_y, NORTH), 0.
        def frame(x, stamp, y=edge_y):
            return scene((x, y, NORTH), blocks, stamp) | {'side_walls': ((-.60, 0.), (.6, 0.))}
        for stamp in (.10, .35, .60, .85):
            p.update(frame(contact, stamp))
            duty = p.step(stamp)
            self.assertEqual(duty[0], 0)
            self.assertGreater(duty[1], 0)
        # 连续停留在物理墙面满 EDGE_STALL_SETTLE_S (0.90 s) 后应确认贴边并无缝切入北推，不再 2.4 s 报卡死或死循环重插 edge。
        p.update(frame(contact, 1.05))
        duty = p.step(1.05)
        self.assertEqual(p.route.legs[p.leg_index].mode, 'push')
        self.assertGreater(duty[0], 0)
        # 推向稍前方块（超出近距离对齐窗口）时，沿墙偏置会持续向西墙轻压。
        p.update(frame(contact, 1.15, y=-.32))
        duty = p.step(1.15)
        self.assertEqual(p.route.legs[p.leg_index].mode, 'push')
        self.assertGreater(duty[0], 0)
        self.assertGreater(duty[1], 0)

    def test_endgame_park_drives_straight_north_from_side_wall_and_requires_full_outline_across_seam(self):
        p = SynchronousSweep(start_stage='clusters', duration=90.)
        p.start_time = 0.
        # 80s 终盘时车在西墙边 (-0.49, -0.35)，且内侧 (-0.34, -0.35) 有块阻挡向中央横移。
        p.update(scene((-.49, -.35, NORTH), [(-.34, -.35)], stamp=80.))
        p.step(80.)
        self.assertEqual(p.stage, 'park')
        route = p.planning_result[0]
        self.assertIsNotNone(route)
        self.assertEqual(route.legs[-1].mode, 'park')
        # 应直接沿当前西墙直线北上过线，不尝试向内侧横移撞块。
        self.assertAlmostEqual(route.legs[-1].point[0], -.49, places=3)
        self.assertGreaterEqual(route.legs[-1].point[1], OPPONENT_PARK_MIN_Y)

        # 车心虽到 y=+0.22，但斜着导致车尾仍有一角未过中线（y < 0.01）时，parking 不能判完成。
        # 用 yaw = 0.0 时后缘在 -0.155，所以先测试斜着 (y = 0.145, yaw = NORTH) 后缘在 -0.010 未完全过线：
        p.route = Route((Leg((0., .22), NORTH, 'park'),), ('park',), 0, (), 0.)
        p.leg_index = 0
        p.progress_pose, p.progress_time = p.pose, 80.
        p.update(scene((0., .145, NORTH), [], stamp=81.))
        self.assertFalse(p.in_opponent_half())
        p.step(81.)
        self.assertEqual(p.stage, 'park')

        # 整车轮廓完全过线后进入 standby。
        p.update(scene((0., .24, NORTH), [], stamp=82.))
        self.assertTrue(p.in_opponent_half())
        self.assertEqual(p.step(82.), ZERO)
        self.assertEqual(p.stage, 'standby')

    def test_delivered_two_deep_opponent_wall_pile_is_not_retargeted(self):
        p = SynchronousSweep(start_stage='clusters')
        # 对方北底墙 (.594) 处已有两排顶到底墙的块：前排 (.580) 与后排 (.555)。
        p.update(scene((0., .20, NORTH), [(0., .580), (0., .555)], stamp=0.))
        self.assertEqual(p.route_targets(), [])
        self.assertFalse(any(p.actionable(b) for b in p.observed_blocks))
        # 但尚未顶到墙的对方半区红块 (.450) 仍应继续推到底墙。
        p.update(scene((0., .20, NORTH), [(0., .580), (0., .555), (.20, .450)], stamp=.20))
        targets = p.route_targets()
        self.assertEqual(len(targets), 1)
        self.assertAlmostEqual(targets[0].x, .20)

    def test_fresh_frame_stamped_slightly_after_loop_clock_does_not_stop_motion(self):
        p = SynchronousSweep(start_stage='clusters')
        p.update(scene((0., -.30, NORTH), [(0., .10)], stamp=1.05))
        p.route = Route((Leg((0., .45), NORTH, 'push'),), ('k',), 0, (), 1.)
        p.progress_pose, p.progress_time = p.pose, 1.00
        self.assertGreater(p.step(1.00)[0], 0)

    def test_camera_near_opponent_wall_occlusion_cannot_pull_back_north_push_or_drop_blocks(self):
        p = SynchronousSweep(start_stage='clusters')
        # 当相机架在对方底边时，10 cm 围栏会遮挡靠墙地面，导致拟合出的 opponent_wall_ground 内缩到 ~0.55 m。
        p.update(scene((0., -.25, NORTH), [(0., .52)], stamp=0.)
                 | {'opponent_wall_ground': .550, 'opponent_wall_slope': 0.})
        # 距真实底墙 (0.594) 还有 7.4 cm 的对方块绝不能被判作已送达。
        self.assertTrue(p.actionable(p.observed_blocks[0]))
        self.assertGreater(p.wall_distances((0., .56, NORTH), scale=0.)[2], .03)
        route = p.plan(0.)
        self.assertIsNotNone(route)
        push = next(leg for leg in route.legs if leg.mode == 'push')
        self.assertAlmostEqual(push.point[1], NORTH_PUSH_FINISH)
        p.update(scene((0., .45, NORTH), [(0., .54)], stamp=.10)
                 | {'opponent_wall_ground': .550, 'opponent_wall_slope': 0.})
        # 物块前沿在 0.55 m，距真实底墙仍有 4.4 cm，pile_clearance 不得用被遮挡的 0.550 提前判停。
        self.assertGreater(p.pile_clearance(push), .03)

    def test_pushed_block_sliding_faster_than_frame_gate_is_not_double_counted(self):
        p = SweepPolicy(start_stage='clusters')
        # 车一帧前进 6 cm、刷前红块顺向滑行 6.5 cm（超出固定 4.5 cm 门限），仍属同一可见块，不能误计入车底。
        p.update(scene((0., -.24, NORTH), [(0., -.12)], .05))
        p.route = Route((Leg((0., .45), NORTH, 'push'),), ('k',), 0, (), 1.)
        p.progress_pose, p.progress_time = p.pose, .05
        p.push_start = (0., -.24)
        p.update(scene((0., -.18, NORTH), [(0., -.055)], .22))
        self.assertEqual(p.occluded_blocks, ())
        p.update(scene((0., -.12, NORTH), [(0., .010)], .39))
        self.assertEqual(p.estimated_cargo_count, 0)

    def test_wall_scoop_entering_gate_and_near_inner_wheel_edge_is_counted(self):
        p = SweepPolicy(start_stage='collect')
        # 紧贴右轮内缘（left = -0.020，余量 +1 mm < CENTER_MARGIN 4 mm）且停在单向挡板内侧 (+0.015 m) 处也应计入。
        p.update(scene((0., -.25, NORTH), [(.020, -.16)], .00))
        p.route = Route((Leg((0., -.175), NORTH, 'scoop', collects=True),), ('c',), 0, (), 1.)
        p.progress_pose, p.progress_time = p.pose, 0.
        p.push_start = (0., -.25)
        p.update(scene((0., -.19, NORTH), [], .12))
        p.update(scene((0., -.175, NORTH), [], .24))
        self.assertEqual(p.occluded_count, 1)

    def test_merged_two_block_box_counts_two_pieces_and_forward_transit_counts_intake(self):
        p = SweepPolicy(start_stage='collect')
        # 粘连双块大框（20x40 mm -> hx=0.010, hy=0.020）经普通前向 transit（collects=False）吸入应按 2 块计。
        p.update(dict(valid=True, robot=(0., -.30, NORTH), stamp=0., seam_bias=0.,
                      blocks=[(0., -.20, .010, .020, True)], obstacles=()))
        p.route = Route((Leg((0., -.10), NORTH, 'transit'),), ('t',), 0, (), 0.)
        p.progress_pose, p.progress_time = p.pose, 0.
        p.push_start = (0., -.30)
        p.update(scene((0., -.22, NORTH), [], .12))
        p.update(scene((0., -.16, NORTH), [], .24))
        self.assertEqual(p.estimated_cargo_count, 2)

        # 横向蟹行 transit（collects=False）不应把侧滑消失的块误计成入车。
        p2 = SweepPolicy(start_stage='collect')
        p2.update(scene((-.20, -.25, NORTH), [(-.20, -.18)], 0.))
        p2.route = Route((Leg((.10, -.25), NORTH, 'transit'),), ('t2',), 0, (), 0.)
        p2.progress_pose, p2.progress_time = p2.pose, 0.
        p2.push_start = (-.20, -.25)
        p2.update(scene((-.10, -.25, NORTH), [], .12))
        p2.update(scene((.00, -.25, NORTH), [], .24))
        self.assertEqual(p2.estimated_cargo_count, 0)

    def test_turn_first_reposition_increments_count_and_records_failure(self):
        p = SynchronousSweep(start_stage='clusters')
        blocks = [(.48, .35), (.48, .08)]
        obstacles = [(.20, .22, .04, .04)]
        p.update(scene((.48, .22, 0.), blocks, stamp=0., obstacles=obstacles))
        route = p.plan_reposition(0., [Object(.30, .04, .01, .01, False)], p.forecast_obstacles())
        self.assertIsNotNone(route)
        self.assertEqual(route.legs[0].mode, 'turn')
        self.assertEqual(route.legs[-1].mode, 'reposition')

        for attempt in range(1, REPOSITION_LIMIT + 1):
            t = float(attempt)
            p.update(scene((.48, .22, 0.), blocks, stamp=t, obstacles=obstacles))
            p.job_started = t
            p.planning_result = (route,)
            p.raw_command(t)
            self.assertEqual(p.reposition_count, attempt)
            self.assertEqual(p.reposition_focus, route.focus)
            self.assertIn('先换站位', p.reason)
            key = route.key
            p.finish(t + .1, '已换站位，按新画面规划')
            self.assertIn(key, p.failures)
            self.assertEqual(p.reposition_count, attempt)
            if attempt < REPOSITION_LIMIT:
                route = p.plan_reposition(t + 7., [Object(.30, .04, .01, .01, False)], p.forecast_obstacles())
                self.assertIsNotNone(route)
        self.assertIsNone(p.plan_reposition(20., [Object(.30, .04, .01, .01, False)], p.forecast_obstacles()))

    def test_north_push_against_two_deep_wall_pile_retreats_with_occluded_cargo(self):
        p = SweepPolicy(start_stage='clusters')
        pile = [(0., .580), (0., .555)]
        p.update(scene((0., .38, NORTH), [(0., .43), *pile], stamp=0.))
        p.route = Route((Leg((0., NORTH_PUSH_FINISH), NORTH, 'push'),
                         Leg((0., NORTH_PUSH_FINISH - UNLOAD_RETREAT), NORTH, 'retreat')),
                        ('pile',), 0, (), 2.)
        p.progress_pose, p.progress_time = p.pose, 0.
        p.push_start = (0., .38)
        p.update(scene((0., .42, NORTH), pile, stamp=.10))
        self.assertGreater(p.step(.10)[0], 0)
        p.update(scene((0., .48, NORTH), pile, stamp=.20))
        cmd = p.step(.20)
        self.assertLess(cmd[0], 0)
        self.assertEqual(p.leg_index, 1)
        self.assertTrue(p.unloading())
        self.assertEqual(p.carry_count, 1)

    def test_collect_forward_transit_steers_smoothly_without_pulse_stutter_or_overshoot_abort(self):
        p = SweepPolicy(start_stage='collect')
        p.update(scene((0., -.35, NORTH - .31), [], stamp=0.))
        p.route = Route((Leg((0., -.10), NORTH, 'transit', forward_only=True),
                         Leg((0., .05), NORTH, 'scoop', collects=True)),
                        ('c',), 0, (), 1.)
        p.progress_pose, p.progress_time = p.pose, 0.
        cmd = p.step(0.)
        self.assertFalse(p.wall_pulse)
        self.assertGreater(cmd[0], 0)
        self.assertEqual(cmd[1], 0)
        self.assertNotEqual(cmd[2], 0)

        # Overshooting longitudinally with moderate lateral offset must advance smoothly to scoop instead of aborting.
        p.update(scene((-.06, -.08, NORTH - .10), [], stamp=.20))
        cmd2 = p.step(.20)
        self.assertIsNotNone(p.route)
        self.assertEqual(p.leg_index, 1)
        self.assertGreater(cmd2[0], 0)

    def test_observe_occlusions_counts_during_curving_scoop_and_wider_mouth(self):
        p = SweepPolicy(start_stage='collect')
        # Block at left = -0.028 relative to body heading while pose yaw differs from leg.yaw by 0.40 rad.
        body_yaw = NORTH - .40
        dx, dy = world(.08, -.028, body_yaw)
        bx, by = dx, -.25 + dy
        p.update(scene((0., -.25, body_yaw), [(bx, by)], stamp=0.))
        p.route = Route((Leg((0., 0.), NORTH, 'scoop', collects=True),), ('c',), 0, (), 1.)
        p.progress_pose, p.progress_time = p.pose, 0.
        p.push_start = (0., -.25)
        fx, fy = world(.065, 0., body_yaw)
        p.update(scene((fx, -.25 + fy, body_yaw), [], stamp=.12))
        self.assertEqual(len(p.occluded_blocks), 1)
        fx2, fy2 = world(.11, 0., body_yaw)
        p.update(scene((fx2, -.25 + fy2, body_yaw), [], stamp=.24))
        self.assertEqual(p.occluded_count, 1)

    def test_global_deficit_floor_catches_missed_intake_and_freezes_with_obstacles(self):
        p = SynchronousSweep(start_stage='collect')
        sixteen = [(-.45 + .06 * i, -.12 if i < 10 else .20) for i in range(16)]
        for idx in range(5):
            p.update(scene((0., -.40, NORTH), sixteen, stamp=idx * .10))
        self.assertEqual(p.baseline_blocks, 16)
        self.assertEqual(p.deficit_cargo_floor, 0)

        # Single-frame drop cannot raise deficit floor.
        p.update(scene((0., -.30, NORTH), sixteen[:6], stamp=.50))
        self.assertEqual(p.deficit_cargo_floor, 0)

        # Opponent obstacle freezes deficit floor updates even during sustained low count.
        for idx in range(5):
            p.update(scene((0., -.25 + .04 * idx, NORTH), sixteen[:6],
                           stamp=.60 + idx * .10, obstacles=[(.30, .20, .06, .06)]))
        self.assertEqual(p.deficit_cargo_floor, 0)

        # After driving forward >= 0.15 m with no obstacles (past the 0.7 s obstacle hold window),
        # 5 frames at 6 blocks (16 -> 6, margin 1 = 9) triggers switch to clusters.
        for idx in range(5):
            p.update(scene((0., -.18 + .04 * idx, NORTH), sixteen[:6], stamp=1.80 + idx * .10))
        self.assertEqual(p.deficit_cargo_floor, 9)
        self.assertEqual(p.estimated_cargo_count, 9)
        p.step(2.20)
        self.assertEqual(p.stage, 'clusters')

    def test_collect_prefers_outer_end_of_row_over_middle_group(self):
        p = SynchronousSweep(start_stage='collect')
        row = [(-.50 + .11 * i, -.08) for i in range(10)]
        p.update(scene((0., -.45, NORTH), row, stamp=0.))
        route = p.plan(0.)
        self.assertIsNotNone(route)
        self.assertEqual(route.legs[-1].mode, 'scoop')
        self.assertTrue(all(abs(x) < COLLECT_WALL_LIMIT for x, _ in route.targets))
        self.assertGreaterEqual(len(route.targets), 6)
        entry = route.legs[-2].point if len(route.legs) >= 2 else p.pose[:2]
        self.assertGreater(abs(entry[0]), .35)
        self.assertLess(entry[0] * math.cos(route.legs[-1].yaw), 0.)

    def test_collect_prioritizes_interior_blocks_over_wall_blocks(self):
        p = SynchronousSweep(start_stage='collect')
        p.update(scene((-.45, -.35, NORTH), [(-.50, -.10), (-.20, -.10), (.10, -.10)], stamp=0.))
        route = p.plan(0.)
        self.assertIsNotNone(route)
        self.assertEqual(route.legs[-1].mode, 'scoop')
        self.assertTrue(all(abs(x) < COLLECT_WALL_LIMIT for x, _ in route.targets))

    def test_wall_push_pauses_forward_and_straightens_when_nose_angles_into_wall(self):
        p = SweepPolicy(start_stage='clusters')
        p.update(scene((-.49, -.20, NORTH + .20), [(-.50, .10)], stamp=0.))
        p.route = Route((Leg((-.49, NORTH_PUSH_FINISH), NORTH, 'push', wall_lane=.49),),
                        ('p',), 0, ((-.50, .10),), 1.)
        p.progress_pose, p.progress_time = p.pose, 0.
        cmd = p.step(0.)
        self.assertEqual(cmd, (0, 0, -TURN_SLOW_DUTY))
        self.assertFalse(p.wall_pulse)

    def test_edge_approach_straightens_parallel_before_hugging_and_wall_arrival_rejects_tilted_contact(self):
        p = SweepPolicy(start_stage='clusters')
        p.update(scene((-.489, -.25, NORTH + .20), [(-.50, .10)], stamp=0.)
                 | {'side_walls': ((-.60, 0.), (.6, 0.))})
        edge_leg = Leg((-.489, -.25), NORTH, 'transit', edge=-1)
        p.route = Route((edge_leg, Leg((-.489, NORTH_PUSH_FINISH), NORTH, 'push', wall_lane=.489)),
                        ('e',), 0, ((-.50, .10),), 1.)
        p.progress_pose, p.progress_time = p.pose, 0.
        self.assertIsNone(p.wall_arrival(edge_leg, WAYPOINT_TOLERANCE, 0.))
        cmd = p.step(0.)
        self.assertEqual(cmd, (0, 0, -TURN_SLOW_DUTY))
        self.assertFalse(p.wall_pulse)

        # After settling within EDGE_ALIGN_TOLERANCE, resume lateral wall hug without oscillation.
        p.update(scene((-.475, -.25, NORTH + .10), [(-.50, .10)], stamp=.20)
                 | {'side_walls': ((-.60, 0.), (.6, 0.))})
        cmd2 = p.step(.20)
        self.assertGreater(cmd2[1], 0)

    def test_wall_push_reacquires_wall_when_real_gap_exceeds_limit_and_applies_effective_hug_duty(self):
        p = SweepPolicy(start_stage='clusters')
        p.update(scene((-.470, -.20, NORTH), [(-.50, .10)], stamp=0.)
                 | {'side_walls': ((-.60, 0.), (.6, 0.))})
        p.route = Route((Leg((-.470, NORTH_PUSH_FINISH), NORTH, 'push', wall_lane=.49),),
                        ('w',), 0, ((-.50, .10),), 1.)
        p.progress_pose, p.progress_time = p.pose, 0.
        cmd = p.step(0.)
        self.assertEqual(cmd, ZERO)
        self.assertEqual(p.route.legs[p.leg_index].edge, -1)

        p2 = SweepPolicy(start_stage='clusters')
        p2.update(scene((-.482, -.20, NORTH), [(-.50, .10)], stamp=0.)
                  | {'side_walls': ((-.60, 0.), (.6, 0.))})
        p2.route = Route((Leg((-.482, NORTH_PUSH_FINISH), NORTH, 'push', wall_lane=.49),),
                         ('w',), 0, ((-.50, .10),), 1.)
        p2.progress_pose, p2.progress_time = p2.pose, 0.
        cmd2 = p2.step(0.)
        self.assertGreater(cmd2[0], 0)
        self.assertGreaterEqual(cmd2[1], 8)

    def test_collect_side_wall_block_approaches_directly_without_edge_hugging(self):
        p = SynchronousSweep(start_stage='collect')
        p.update(scene((0., -.45, NORTH), [(.49, -.10), (.49, -.05)], stamp=0.))
        route = p.plan(0.)
        self.assertIsNotNone(route)
        self.assertEqual(route.legs[-1].mode, 'scoop')
        self.assertFalse(any(leg.edge for leg in route.legs))

    def test_collect_approach_prefers_direct_forward_over_long_detour(self):
        p = SweepPolicy(start_stage='collect')
        p.update(scene((0., -.42, NORTH), [(0., -.24)], stamp=0.))
        legs = p.approach_legs((0., -.10), NORTH, (), time.monotonic() + .2)
        self.assertIsNotNone(legs)
        self.assertEqual([leg.mode for leg in legs], ['transit'])
        self.assertAlmostEqual(legs[0].point[0], 0.)
        self.assertAlmostEqual(legs[0].point[1], -.10)

    def test_medium_distance_collect_and_clusters_legs_turn_forward_instead_of_crabbing(self):
        for stage in ('collect', 'clusters'):
            p = SweepPolicy(start_stage=stage)
            p.update(scene((0., -.30, NORTH), [], stamp=0.))
            legs = p.path_legs(((0., -.30), (.30, -.30)), NORTH, [], (0., -.30))
            self.assertEqual([leg.mode for leg in legs], ['turn', 'transit'])
            self.assertTrue(legs[-1].forward_only)

            p.update(scene((0., -.20, NORTH), [], stamp=.1))
            legs_rev = p.path_legs(((0., -.20), (0., -.50)), NORTH, [], (0., -.20))
            self.assertEqual([leg.mode for leg in legs_rev], ['turn', 'transit'])
            self.assertTrue(legs_rev[-1].forward_only)

            p.update(scene((0., -.30, NORTH), [], stamp=.2))
            legs_short = p.path_legs(((0., -.30), (.12, -.30)), NORTH, [], (0., -.30))
            self.assertEqual([leg.mode for leg in legs_short], ['transit'])
            self.assertFalse(legs_short[0].forward_only)

    def test_forward_only_near_waypoint_steers_smoothly_instead_of_spinning_in_place(self):
        p = SweepPolicy(start_stage='collect')
        p.update(scene((-.055, -.158, NORTH), [], stamp=0.))
        p.route = Route((Leg((0., -.10), NORTH, 'transit', forward_only=True),
                         Leg((0., .05), NORTH, 'scoop', collects=True)),
                        ('c',), 0, (), 1.)
        p.progress_pose, p.progress_time = p.pose, 0.
        cmd = p.step(0.)
        self.assertGreater(cmd[0], 0)
        self.assertEqual(cmd[1], 0)

    def test_carrying_one_way_gate_turns_instead_of_reversing_on_mid_field_transit(self):
        p = SweepPolicy(start_stage='collect', one_way_gate=True)
        p.carrying, p.carry_count = True, 7
        p.update(scene((.40, 0., math.pi), [], stamp=0.))
        p.route = Route((Leg((.50, 0.), math.pi, 'transit'),), ('t',), 0, (), 0.)
        p.progress_pose, p.progress_time = p.pose, 0.
        cmd = p.step(0.)
        self.assertEqual(cmd[0], 0)
        self.assertNotEqual(cmd[2], 0)

    def test_collect_prioritizes_dense_cluster_region_over_isolated_wall_block(self):
        p = SynchronousSweep(start_stage='collect')
        p.carry_count = 7
        dense_pile = [(-.46, .04), (-.42, .05), (-.46, .09), (-.42, .10),
                      (-.38, .05), (-.38, .10), (-.45, .14)]
        p.update(scene((.46, -.03, math.pi), [(.49, -.05), (.49, .06), *dense_pile], stamp=0.))
        route = p.plan(0.)
        self.assertIsNotNone(route)
        self.assertEqual(route.legs[-1].mode, 'scoop')
        self.assertTrue(all(x < -.25 for x, _ in route.targets))
        self.assertGreater(len(route.targets), 1)

    def test_missed_scoop_puts_lane_in_backoff_without_tripping_stage_failure(self):
        p = SynchronousSweep(start_stage='collect')
        target = (.49, -.05)
        p.update(scene((.49, .10, -NORTH), [target], stamp=0.))
        route = p.plan(0.)
        self.assertIsNotNone(route)
        p.route = route
        p.leg_index = len(route.legs) - 1
        scoop_end = route.legs[-1].point
        p.progress_pose, p.progress_time = p.pose, 0.
        p.update(scene((*scoop_end, -NORTH), [target], stamp=.5))
        p.step(.5)
        self.assertEqual(p.stage, 'collect')
        self.assertEqual(p.stage_failures, 0)
        self.assertIn(route.key, p.failures)

    def test_collect_enters_from_nearest_end_of_row_and_sweeps_entire_row(self):
        own_row = [(-.50 + .11 * i, -.08) for i in range(10)]
        opp_row = [(-.50 + .11 * i, .08) for i in range(10)]
        all_blocks = own_row + opp_row

        p_right = SynchronousSweep(start_stage='collect')
        p_right.update(scene((.22, -.45, NORTH), all_blocks, stamp=0.))
        route_r = p_right.plan(0.)
        self.assertIsNotNone(route_r)
        self.assertEqual(route_r.legs[-1].mode, 'scoop')
        entry_r = route_r.legs[-2].point if len(route_r.legs) >= 2 else p_right.pose[:2]
        self.assertGreater(entry_r[0], .35)
        self.assertAlmostEqual(abs(wrap(route_r.legs[-1].yaw - math.pi)), 0., delta=.15)
        self.assertGreaterEqual(len(route_r.targets), 6)
        self.assertTrue(all(y < 0. for _, y in route_r.targets))

        p_left = SynchronousSweep(start_stage='collect')
        p_left.update(scene((-.22, -.45, NORTH), all_blocks, stamp=0.))
        route_l = p_left.plan(0.)
        self.assertIsNotNone(route_l)
        self.assertEqual(route_l.legs[-1].mode, 'scoop')
        entry_l = route_l.legs[-2].point if len(route_l.legs) >= 2 else p_left.pose[:2]
        self.assertLess(entry_l[0], -.35)
        self.assertAlmostEqual(abs(wrap(route_l.legs[-1].yaw - 0.)), 0., delta=.15)
        self.assertGreaterEqual(len(route_l.targets), 6)
        self.assertTrue(all(y < 0. for _, y in route_l.targets))

    def test_collect_finishes_remaining_own_row_before_jumping_to_opponent_row(self):
        p = SynchronousSweep(start_stage='collect')
        own_remaining = [(.15, -.08), (.25, -.08), (.35, -.08)]
        opp_row = [(-.50 + .11 * i, .08) for i in range(10)]
        p.update(scene((0., -.08, 0.), own_remaining + opp_row, stamp=0.))
        route = p.plan(0.)
        self.assertIsNotNone(route)
        self.assertEqual(route.legs[-1].mode, 'scoop')
        self.assertTrue(all(y < 0. for _, y in route.targets))
        self.assertEqual(len(route.targets), 3)

    def test_overshot_intermediate_transit_waypoint_advances_or_replans_without_u_turn(self):
        # Moderate lateral offset after passing intermediate transit corner advances smoothly to turn.
        p = SweepPolicy(start_stage='collect')
        p.update(scene((.05, -.15, 0.), [], stamp=0.))
        p.route = Route((Leg((0., -.20), 0., 'transit', forward_only=True),
                         Leg((0., -.20), NORTH, 'turn'),
                         Leg((0., .05), NORTH, 'transit', forward_only=True)),
                        ('w',), 0, (), 0.)
        p.progress_pose, p.progress_time = p.pose, 0.
        cmd = p.step(0.)
        self.assertIsNotNone(p.route)
        self.assertEqual(p.leg_index, 1)
        self.assertNotEqual(cmd[2], 0)
        self.assertEqual(p.stage_failures, 0)

        # Far lateral offset past intermediate waypoint behind robot drops/replans instead of 180° U-turn.
        p2 = SweepPolicy(start_stage='collect')
        p2.update(scene((.25, .05, 0.), [], stamp=0.))
        p2.route = Route((Leg((0., -.20), 0., 'transit', forward_only=True),
                          Leg((0., -.20), NORTH, 'turn'),
                          Leg((0., .05), NORTH, 'transit', forward_only=True)),
                         ('w2',), 0, (), 0.)
        p2.progress_pose, p2.progress_time = p2.pose, 0.
        cmd2 = p2.step(0.)
        self.assertEqual(cmd2, ZERO)
        self.assertIsNone(p2.route)
        self.assertEqual(p2.stage_failures, 0)

    def test_collect_skips_redundant_tiny_entry_transit_when_already_at_entry(self):
        p = SweepPolicy(start_stage='collect')
        p.update(scene((.40, -.08, NORTH), [(.30, -.08), (.20, -.08)], stamp=0.))
        legs = p.approach_legs((.385, -.08), math.pi, (), time.monotonic() + .2)
        self.assertIsNotNone(legs)
        self.assertTrue(all(leg.mode == 'turn' for leg in legs))
        self.assertEqual(len(legs), 1)

        p.update(scene((.39, -.08, math.pi), [(.30, -.08), (.20, -.08)], stamp=.1))
        legs_aligned = p.approach_legs((.385, -.08), math.pi, (), time.monotonic() + .2)
        self.assertEqual(legs_aligned, [])

    def test_wall_turn_allows_fence_contact_when_aligning_parallel(self):
        p = SweepPolicy(start_stage='clusters')
        p.update(scene((-.495, -.25, NORTH - .30), [(-.50, .10)], stamp=0.)
                 | {'side_walls': ((-.60, 0.), (.6, 0.))})
        edge_leg = Leg((-.489, -.25), NORTH, 'transit', edge=-1)
        p.route = Route((edge_leg, Leg((-.489, NORTH_PUSH_FINISH), NORTH, 'push', wall_lane=.489)),
                        ('e',), 0, ((-.50, .10),), 1.)
        p.progress_pose, p.progress_time = p.pose, 0.
        cmd = p.step(0.)
        self.assertEqual(cmd, (0, 0, TURN_SLOW_DUTY))
        self.assertFalse(p.wall_pulse)
        self.assertIsNotNone(p.route)

    def test_edge_approach_hugs_and_squares_when_angled_slightly_outward(self):
        p = SweepPolicy(start_stage='clusters')
        p.update(scene((-.465, -.25, NORTH - .18), [(-.50, .10)], stamp=0.)
                 | {'side_walls': ((-.60, 0.), (.6, 0.))})
        edge_leg = Leg((-.489, -.25), NORTH, 'transit', edge=-1)
        p.route = Route((edge_leg, Leg((-.489, NORTH_PUSH_FINISH), NORTH, 'push', wall_lane=.489)),
                        ('e',), 0, ((-.50, .10),), 1.)
        p.progress_pose, p.progress_time = p.pose, 0.
        cmd = p.step(0.)
        self.assertGreater(cmd[1], 0)
        self.assertGreaterEqual(cmd[2], 8)
        self.assertIsNotNone(p.route)

    def test_wall_push_keeps_wall_hug_when_target_block_sits_ahead_on_wall(self):
        p = SweepPolicy(start_stage='clusters')
        p.update(scene((-.482, -.20, NORTH), [(-.54, -.05)], stamp=0.)
                 | {'side_walls': ((-.60, 0.), (.6, 0.))})
        p.route = Route((Leg((-.482, NORTH_PUSH_FINISH), NORTH, 'push', wall_lane=.49),),
                        ('w',), 0, ((-.54, -.05),), 1.)
        p.progress_pose, p.progress_time = p.pose, 0.
        cmd = p.step(0.)
        self.assertGreater(cmd[0], 0)
        self.assertGreater(cmd[1], 0)
        self.assertIsNotNone(p.route)

    def test_collect_ignores_wall_flush_uncollectable_block_and_backs_off_wall_before_large_turn(self):
        p = SynchronousSweep(start_stage='collect', one_way_gate=True)
        p.carry_count = 7
        p.carrying = True
        blocks = [
            (-.57, .08), (-.57, -.09),
            (.47, -.09), (.51, -.09), (.53, -.07), (.55, -.03), (.56, -.06), (.56, -.09), (.56, -.11),
        ]
        p.update(scene((-.52, -.01, math.pi), blocks, stamp=1.0, obstacles=[(-.26, -.35)]))
        route = p.plan(1.0)
        self.assertIsNotNone(route)
        self.assertNotEqual(route.targets, ((-.57, .08),))
        self.assertTrue(all(x > .40 for x, _ in route.targets))
        self.assertEqual(route.legs[-1].mode, 'scoop')
        self.assertLessEqual(route.legs[-1].point[0], .535)
        self.assertNotEqual(route.legs[0].mode, 'turn')

    def test_collect_wall_flush_only_blocks_fall_back_to_wall_push_instead_of_deadlock(self):
        p = SynchronousSweep(start_stage='collect', one_way_gate=True)
        p.update(scene((-.30, -.30, NORTH), [(-.575, -.08), (-.575, .08)], stamp=1.0))
        route = p.plan(1.0)
        self.assertIsNotNone(route)
        self.assertEqual(route.legs[-2].mode, 'push')
        self.assertEqual(route.legs[-1].mode, 'retreat')

    def test_one_way_gate_collect_mode_uses_short_gate_retreat(self):
        p_collect = SweepPolicy(start_stage='collect', one_way_gate=True)
        point = p_collect.unload_point((0., .589), NORTH)
        self.assertIsNotNone(point)
        self.assertAlmostEqual(.589 - point[1], GATE_RETREAT, places=3)

        p_opening = SweepPolicy()
        legacy = p_opening.unload_point((0., .589), NORTH)
        self.assertIsNotNone(legacy)
        self.assertAlmostEqual(.589 - legacy[1], UNLOAD_RETREAT, places=3)

    def test_deficit_cargo_floor_recalibrates_down_when_spilled_blocks_reappear(self):
        p = SweepPolicy(start_stage='collect', one_way_gate=True)
        all_ten = [(-.40 + .08 * i, -.12) for i in range(10)]
        for i in range(5):
            p.update(scene((0., -.40, NORTH), all_ten, stamp=float(i) * .1))
        self.assertEqual(p.baseline_blocks, 10)
        p.carry_count = 9
        p.carrying = True
        for i in range(6):
            p.update(scene((0., -.40 + .04 * (i + 1), NORTH), all_ten[:1], stamp=1.0 + i * .1))
        self.assertGreaterEqual(p.deficit_cargo_floor, 8)
        for i in range(7):
            p.update(scene((0., -.10, NORTH), all_ten, stamp=2.0 + i * .1))
        self.assertEqual(p.deficit_cargo_floor, 0)
        self.assertEqual(p.carry_count, 1)

    def test_start_recovery_skips_forward_push_when_nose_faces_wall(self):
        p = SweepPolicy(start_stage='clusters', one_way_gate=True)
        p.update(scene((-.52, -.01, math.pi), [(.30, -.10)], stamp=1.0))
        p.route = Route((Leg((-.52, .40), NORTH, 'turn'),), ('r',), 0, ((.30, -.10),), 1.)
        duty = p.start_recovery(1.0)
        self.assertNotEqual(duty, ZERO)
        self.assertLessEqual(duty[0], 0)

    def test_clusters_allows_slight_angle_direct_push_and_prefers_nearby_cluster(self):
        p_near = SynchronousSweep(start_stage='clusters', one_way_gate=True)
        near_and_far = [(-.15, -.15), (-.11, -.15), (.35, -.15), (.39, -.15)]
        p_near.update(scene((-.13, -.35, NORTH), near_and_far, stamp=0.))
        route = p_near.plan(0.)
        self.assertIsNotNone(route)
        self.assertTrue(all(x < 0. for x, _ in route.targets))

        p_tilt = SynchronousSweep(start_stage='clusters', one_way_gate=True)
        p_tilt.update(scene((-.08, -.30, NORTH - .20), [(0., .10)], stamp=0.))
        route_t = p_tilt.plan(0.)
        self.assertIsNotNone(route_t)
        push_leg = next(leg for leg in route_t.legs if leg.mode == 'push')
        self.assertGreater(abs(wrap(push_leg.yaw - NORTH)), .08)
        self.assertGreaterEqual(push_leg.point[1], OPPONENT_PARK_MIN_Y)

    def test_clusters_side_entry_near_wall_does_not_detour_back_to_alignment_x(self):
        p = SweepPolicy(start_stage='clusters', one_way_gate=True)
        p.update(scene((-.47, -.36, NORTH - .18), [(-.51, -.08)], stamp=0.))
        legs = p.approach_legs((-.51, -.22), NORTH, (), time.monotonic() + .2)
        self.assertIsNotNone(legs)
        self.assertFalse(any(abs(leg.point[0] + .40) < .01 for leg in legs))

    def test_scoop_entry_transit_does_not_skip_ahead_with_large_lateral_offset(self):
        p = SweepPolicy(start_stage='collect', one_way_gate=True)
        p.update(scene((-.35, -.12, NORTH), [(-.25, -.08)], stamp=0.))
        p.route = Route((Leg((-.35, -.20), NORTH, 'transit', forward_only=False),
                         Leg((-.35, -.20), 0., 'turn'),
                         Leg((-.10, -.20), 0., 'scoop', collects=True)),
                        ('s',), 0, ((-.25, -.08),), 1.)
        p.progress_pose, p.progress_time = p.pose, 0.
        p.step(0.)
        self.assertEqual(p.leg_index, 0)

        p.update(scene((-.35, -.19, NORTH), [(-.25, -.08)], stamp=.10))
        p.step(.10)
        self.assertEqual(p.leg_index, 1)

    def test_turn_before_scoop_requires_tight_alignment_instead_of_eight_degrees(self):
        p = SweepPolicy(start_stage='collect', one_way_gate=True)
        p.update(scene((-.35, -.20, -.12), [(-.25, -.20)], stamp=0.))
        p.route = Route((Leg((-.35, -.20), 0., 'turn'),
                         Leg((-.10, -.20), 0., 'scoop', collects=True)),
                        ('s',), 0, ((-.25, -.20),), 1.)
        p.progress_pose, p.progress_time = p.pose, 0.
        cmd = p.step(0.)
        self.assertEqual(p.leg_index, 0)
        self.assertGreater(cmd[2], 0)

    def test_collect_candidates_excludes_right_wheel_grazing_block_and_centers_wavy_row(self):
        p = SweepPolicy(start_stage='collect', one_way_gate=True)
        p.update(scene((-.40, -.20, 0.), [(0., -.045)], stamp=0.))
        cands_wheel = [c for c in p.collect_candidates(p.observed_blocks, 0.)
                       if abs(c[5]) < .1 and abs(c[3][1] - 0.) <= .002]
        self.assertEqual(cands_wheel, [])

        p_row = SweepPolicy(start_stage='collect', one_way_gate=True)
        wavy = [(-.20, -.08), (-.08, -.08), (.05, -.105), (.18, -.11), (.30, -.11)]
        p_row.update(scene((-.40, -.40, NORTH), wavy, stamp=0.))
        sub = [b for b in p_row.observed_blocks if b.x <= -.05]
        pool = list(p_row.observed_blocks)
        cands = sorted(p_row.collect_candidates(sub, 0., lane_pool=pool), reverse=True)
        full_row_lanes = [c[3][1] for c in cands if c[1] == 5 and abs(c[5]) < .1]
        self.assertTrue(full_row_lanes)
        row_mid = sum(y for _, y in wavy) / len(wavy)
        self.assertTrue(any(abs(ly - (row_mid - WHEEL_GAP_CENTER)) <= .005 for ly in full_row_lanes))

    def test_scoop_actively_steers_wheel_gap_onto_offset_front_block_without_side_blocked_hold(self):
        p = SweepPolicy(start_stage='collect', one_way_gate=True)
        # Robot facing NORTH on planned x=0, while real block ahead sits at x=-0.025 (left=+0.025).
        p.update(scene((0., -.20, NORTH), [(-.025, 0.)], stamp=0.))
        p.route = Route((Leg((0., .15), NORTH, 'scoop', collects=True),),
                        ('c',), 0, ((-.025, 0.),), 1., ((-.025, 0.),))
        p.progress_pose, p.progress_time = p.pose, 0.
        cmd = p.step(0.)
        self.assertIsNotNone(p.route)
        self.assertGreater(cmd[0], 0)
        self.assertTrue(cmd[1] > 0 or cmd[2] > 0)

    def test_delivery_push_stall_runs_normal_recovery_instead_of_opening_abort(self):
        p = SweepPolicy(start_stage='collect', one_way_gate=True)
        p.stage = 'clusters'
        p.carry_count = 9
        p.carrying = True
        p.update(scene((0., .15, NORTH), [], stamp=0.))
        route = p.plan_delivery(0., ())
        self.assertIsNotNone(route)
        self.assertTrue(route.uses_cargo)
        p.route = route
        p.progress_pose, p.progress_time = p.pose, 0.
        duty = p.start_recovery(0.)
        self.assertNotEqual(duty, ZERO)
        self.assertIsNotNone(p.route)

    def test_scoop_entry_accepts_small_along_lane_drift_when_cross_lane_is_centered(self):
        p = SweepPolicy(start_stage='collect', one_way_gate=True)
        route = Route((Leg((-.35, -.20), NORTH, 'transit', forward_only=True),
                       Leg((-.35, -.20), 0., 'turn'),
                       Leg((.10, -.20), 0., 'scoop', collects=True)),
                      ('s',), 0, ((-.20, -.20),), 1., ((-.20, -.20),))
        # Within 1.5 cm cross-lane and 4.5 cm along-scoop drift with target ahead -> advances smoothly to turn.
        p.update(scene((-.305, -.185, NORTH), [(-.20, -.20)], stamp=0.))
        p.route = route
        p.progress_pose, p.progress_time = p.pose, 0.
        cmd = p.step(0.)
        self.assertEqual(p.leg_index, 1)
        self.assertLess(cmd[2], 0)

        # 6 cm cross-lane offset must NOT skip ahead.
        p2 = SweepPolicy(start_stage='collect', one_way_gate=True)
        p2.update(scene((-.305, -.140, NORTH), [(-.20, -.20)], stamp=0.))
        p2.route = route
        p2.progress_pose, p2.progress_time = p2.pose, 0.
        p2.step(0.)
        self.assertEqual(p2.leg_index, 0)

    def test_turn_settled_by_crossing_transitions_directly_to_scoop_without_double_stop(self):
        p = SweepPolicy(start_stage='collect', one_way_gate=True)
        route = Route((Leg((-.35, -.20), 0., 'turn'),
                       Leg((.10, -.20), 0., 'scoop', collects=True)),
                      ('s',), 0, ((-.20, -.20),), 1., ((-.20, -.20),))
        p.update(scene((-.35, -.20, -.12), [(-.20, -.20)], stamp=0.))
        p.route = route
        p.progress_pose, p.progress_time = p.pose, 0.
        p.step(0.)
        p.update(scene((-.35, -.20, +.10), [(-.20, -.20)], stamp=.10))
        self.assertEqual(p.step(.10), ZERO)  # 1 settle frame on crossing
        p.update(scene((-.35, -.20, +.11), [(-.20, -.20)], stamp=.20))
        cmd = p.step(.20)
        self.assertEqual(p.leg_index, 1)
        self.assertGreater(cmd[0], 0)

    def test_scoop_keeps_full_cruise_speed_when_front_block_is_already_centered(self):
        p = SweepPolicy(start_stage='collect', one_way_gate=True)
        # Front block sits at left = WHEEL_GAP_CENTER + 0.004 (well centered in wheel gap).
        bx = -.004 - WHEEL_GAP_CENTER
        p.update(scene((0., -.20, NORTH), [(bx, 0.)], stamp=0.))
        p.route = Route((Leg((0., .15), NORTH, 'scoop', collects=True),),
                        ('c',), 0, ((bx, 0.),), 1., ((bx, 0.),))
        p.progress_pose, p.progress_time = p.pose, 0.
        cmd = p.step(0.)
        self.assertEqual(cmd, (TRAVEL_DUTY, 0, 0))


if __name__ == '__main__':
    unittest.main()
