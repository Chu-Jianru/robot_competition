"""Offline route selection and front-push execution for the Windows task."""

import math
import unittest

from chassis_link import STREAM_SEND_MARGIN_S, wheel_pwm
from run_task import SweepPolicy, can_start
from sweep_policy import (NORTH, SHORT_LEASE_S, WALL_LANES, WALL_WAYPOINT_TOLERANCE, ZERO,
                          Leg, Route, cluster_priority, clusters, estimate_motion, local, world, wrap)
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
        p.update(scene((.505, -.22, 0.), [], stamp=.1))
        self.assertFalse(p.safe((.2, 0., 0.), .1))

    def test_turn_near_red_blocks_is_allowed_but_wall_still_blocks_it(self):
        p = SweepPolicy()
        p.update(scene((.50, -.25, NORTH), [(.05, -.14)]))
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
        p.update(scene((.50, -.25, 0.), [], stamp=.1))
        self.assertFalse(p.safe((.24, 0., 0.), .1))
        self.assertTrue(p.safe((-.24, 0., 0.), .1))

    def test_no_push_route_causes_reposition_instead_of_staying_still(self):
        p = SynchronousSweep()
        p.stage = 'clusters'
        start = (.49, -.23, NORTH)
        blocks = [(.35, -.50)]
        p.update(scene(start, blocks))
        self.assertEqual(p.step(0.), ZERO)
        self.assertEqual(p.step(.05), ZERO)
        leg, = p.route.legs
        self.assertEqual(leg.mode, 'reposition')
        self.assertLess(abs(leg.point[0]), abs(start[0]))
        self.assertFalse(p.wall_violation((*leg.point, NORTH)))
        self.assertNotEqual(p.step(.10), ZERO)
        key = p.route.key
        p.update(scene((*leg.point, NORTH), blocks, stamp=.6))
        self.assertEqual(p.step(.6), ZERO)
        self.assertIn(key, p.failures)
        self.assertIsNone(p.route)

    def test_push_tolerates_small_progress_and_stops_after_a_sustained_stall(self):
        p = SweepPolicy()
        p.stage = 'clusters'
        p.update(scene((0., -.25, NORTH - .24), [(0., -.17)]))
        p.route = Route((Leg((0., .25), NORTH, 'push'),), ('test-push',), 0, (), 1.)
        p.progress_pose, p.progress_time = p.pose, 0.
        self.assertGreater(p.raw_command(0.)[0], 0.)
        p.update(scene((0., -.233, NORTH - .24), [(0., -.16)], stamp=3.))
        self.assertGreater(p.raw_command(3.)[0], 0.)
        self.assertEqual(p.progress_time, 3.)
        self.assertGreater(p.raw_command(6.)[0], 0.)
        self.assertEqual(p.raw_command(7.1), ZERO)
        self.assertIsNone(p.route)

    def test_stale_pose_and_match_timeout_stop_an_active_route(self):
        p = SynchronousSweep(duration=1.)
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
                    self.assertLess(abs(pose[0] - WALL_LANES[p.wall]), WALL_WAYPOINT_TOLERANCE)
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
            if all(y > .04 for _, y in blocks):
                break
        self.assertEqual(pushes, ['opening_push', 'wall_push', 'clusters_push'])
        self.assertTrue(all(y > .04 for _, y in blocks), blocks)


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

    def test_clusters_complete_into_a_terminal_stage(self):
        policy = self.make('clusters')
        policy.route = self.route()
        policy.finish(2.0, '推送结束')
        self.assertEqual(policy.stage, 'done')
        self.assertTrue(policy.complete)
        self.assertEqual(policy.phase, 'done')
        # 终态之后 step() 必须恒为零速度，不再规划。
        policy.update(scene((0., -.2, 0.), [], stamp=2.))
        self.assertEqual(policy.step(2.1), ZERO)

    def test_terminal_stage_does_not_advance_past_done(self):
        policy = self.make('done')
        policy.complete = True
        policy.route = self.route()
        policy.finish(2.0, '推送结束')
        self.assertEqual(policy.stage, 'done')
        self.assertTrue(policy.complete)

    def test_empty_field_in_clusters_enters_the_terminal_stage(self):
        policy = self.make('clusters')
        policy.update(scene((0., -.2, 0.), [], stamp=2.))
        policy.retry_at = -math.inf
        policy.step(2.1)
        self.assertEqual(policy.stage, 'done')
        self.assertTrue(policy.complete)

    def test_unplannable_route_is_a_failure_not_a_completed_stage(self):
        policy = self.make('opening')
        policy.route = None
        policy.finish(2.0, '当前无可达推送路线', failed=True)
        self.assertEqual(policy.stage, 'opening')
        self.assertEqual(policy.stage_failures, 1)


if __name__ == '__main__':
    unittest.main()
