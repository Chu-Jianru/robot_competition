"""Offline checks for the Windows task adapter and expiring Bluetooth pulses."""
import math
import unittest
from collections import deque
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import Mock, patch

import cv2
import numpy as np

from block_tracks import BlockStabilizer
from chassis_link import (CHASSIS_CAPS, FULL_PWM_STREAM_CAPS, STREAM_CAPS, STREAM_SEND_MARGIN_S,
                          ChassisLink, SlipMonitor, channel_pwm)
from calibrate_drive import (ObstacleGate, Pose, fit_gains, measure_drive, motion_fits, obstacles_near_car,
                             save_obstacle_images, stable_pose, trial_gain)
from field_view import FieldCalibration
from pose_tag import detect
from run_task import (AUTO_RETRIES, MIN_STREAM_SPAN_S, RECORD_MAX_FRAMES, DriveConfig, MAX_AGE,
                      ROUTE_COLORS, SHORT_REUSE_AGE_S, SweepPolicy,
                      TaskDiagnostics, TaskState, VisionWorker, arrow_head, build_parser, can_start, chassis_wait_label,
                      dashed_line, draw_route, field_to_display, fresh, latest_scene, make_recorder,
                      motion_deadline, observe, overlapping_boxes, port_candidates, pose_changed_too_fast, run,
                      smooth_path, window_title)
from sweep_policy import SHORT_LEASE_S, Leg, Route
from tag_detector import TAG_ID, TAG_OVERLAY_COLOR
from test_chassis_link import FakeFirmware
from vision_status import vision_wait_reason


class TaskDiagnosticsTest(unittest.TestCase):
    def test_opening_logs_each_new_pose_with_its_route_error(self):
        diagnostics = TaskDiagnostics(10.)
        leg = Leg((.45, .15), 0., 'push')
        scene = dict(stamp=10.1, valid=True, robot=(.10, .12, math.radians(-9)),
                     tag_side_mm=56., blocks=[], obstacles=[])
        diagnostics.add(10.2, 'opening_push', scene, opening_leg=leg)
        diagnostics.add(10.23, 'opening_push', scene, opening_leg=leg)
        diagnostics.add(10.34, 'opening_push', scene | {'stamp': 10.24}, opening_leg=leg)
        self.assertEqual(len(diagnostics.lines), 2)
        self.assertIn('tag_xy_mm=(100.0,120.0)', diagnostics.lines[0])
        self.assertIn('yaw_error_deg=9.0', diagnostics.lines[0])
        self.assertIn('lane_error_mm=30.0', diagnostics.lines[0])
        self.assertIn('tag_side_mm=56.0', diagnostics.lines[0])
        self.assertIn('frame_t=0.240', diagnostics.lines[1])


class HoldVisionTest(unittest.TestCase):
    @staticmethod
    def scene(stamp, valid):
        return {"stamp": stamp, "valid": valid, "robot": None, "blocks": []}

    def test_invalid_frame_holds_the_last_valid_scene(self):
        held = self.scene(1.0, True)
        latest, held_after = latest_scene(self.scene(1.05, False), held)
        self.assertIs(latest, held)
        self.assertIs(held_after, held)

    def test_hold_expires_after_max_age(self):
        held = self.scene(1.0, True)
        stale = self.scene(1.0 + MAX_AGE + 0.01, False)
        latest, _ = latest_scene(stale, held)
        self.assertIs(latest, stale)

    def test_valid_frame_replaces_the_held_scene(self):
        held = self.scene(1.0, True)
        fresh_scene = self.scene(1.05, True)
        latest, held_after = latest_scene(fresh_scene, held)
        self.assertIs(latest, fresh_scene)
        self.assertIs(held_after, fresh_scene)

    def test_invalid_first_frame_is_still_reported(self):
        first = self.scene(1.0, False)
        latest, held_after = latest_scene(first, None)
        self.assertIs(latest, first)
        self.assertIsNone(held_after)

    def test_worker_publishes_scene_with_its_frame_and_label(self):
        camera = SimpleNamespace()
        worker = VisionWorker(camera, None, 0)
        image = np.zeros((8, 8, 3), np.uint8)
        valid_frame, invalid_frame = image.copy(), image.copy()
        observations = [
            (self.scene(1., True), valid_frame, "vision ready"),
            (self.scene(1.1, False), invalid_frame, "tag lost"),
            (self.scene(1.4, False), invalid_frame, "tag lost"),
        ]
        published = []

        def get_frame():
            published.append(worker.latest)
            sequence = len(published)
            if sequence == len(observations):
                worker.stop.set()
            return SimpleNamespace(to_ndarray=lambda **_: image), observations[sequence-1][0]["stamp"], sequence

        camera.latest = SimpleNamespace(get=get_frame)
        with patch("run_task.observe", side_effect=observations) as observe_frame:
            worker.run()

        self.assertIsNone(worker.error)
        self.assertIsNone(observe_frame.call_args_list[0].kwargs["previous_scene"])
        self.assertTrue(all(call.kwargs["previous_scene"] is observations[0][0]
                            for call in observe_frame.call_args_list[1:]))
        scene, frame, label = published[1]
        self.assertIs(scene, observations[0][0])
        self.assertIs(frame, valid_frame)
        self.assertEqual(label, "vision ready")
        self.assertIs(published[2], published[1])
        scene, frame, label = worker.latest
        self.assertIs(scene, observations[2][0])
        self.assertIs(frame, invalid_frame)
        self.assertEqual(label, "tag lost")

    def test_worker_reports_processing_failures_and_publishes_later_frames(self):
        image = np.zeros((8, 8, 3), np.uint8)
        normal = Mock()
        normal.to_ndarray.return_value = image
        corrupt = Mock()
        corrupt.to_ndarray.side_effect = ValueError("invalid video frame")
        frames = iter(((normal, 1., 1), (corrupt, 1.1, 2), (normal, 1.4, 3), (normal, 1.5, 4)))
        published = []
        camera = SimpleNamespace(latest=Mock())
        worker = VisionWorker(camera, None, 0, clock=lambda: 1.5)

        def get_frame():
            published.append((worker.latest, worker.display_latest, worker.rejected_label))
            frame = next(frames)
            if frame[2] == 4:
                worker.stop.set()
            return frame

        camera.latest.get.side_effect = get_frame
        worker.stop.wait = Mock()
        first, last = self.scene(1., True), self.scene(1.5, True)
        with patch("run_task.observe", side_effect=[
            (first, image, "vision ready"), cv2.error("malformed image"), (last, image, "vision ready"),
        ]) as observe_frame:
            worker.run()

        held, rejected, detail = published[2]
        self.assertEqual(held[0], first)
        self.assertEqual(rejected[0]["stamp"], 1.1)
        self.assertFalse(rejected[0]["valid"])
        self.assertIn("invalid video frame", detail)
        self.assertIs(rejected[1], image)
        latest, rejected, detail = published[3]
        self.assertIs(latest, rejected)
        self.assertEqual(latest[0]["stamp"], 1.4)
        self.assertFalse(latest[0]["valid"])
        self.assertIn("malformed image", detail)
        self.assertIs(observe_frame.call_args.kwargs["previous_scene"], first)
        self.assertIs(worker.latest[0], last)
        self.assertIsNone(worker.rejected_label)
        self.assertIsNone(worker.error)


class TaskSceneTest(unittest.TestCase):
    def test_direct_clusters_entry_survives_initial_side_selection(self):
        self.run_with_pwm_target(short=False, start_stage='clusters')
        self.assertGreaterEqual(self.policy_cls.call_count, 2)
        self.assertTrue(all(call.kwargs['start_stage'] == 'clusters'
                            for call in self.policy_cls.call_args_list))
        args = build_parser().parse_args(['--start-stage', 'clusters'])
        policy = SweepPolicy(start_stage=args.start_stage)
        self.assertEqual(policy.stage, 'clusters')

    def setUp(self):
        self.calib = FieldCalibration(
            np.float32([[20, 20], [980, 20], [980, 980], [20, 980]]),
            source_size=(1000, 1000),
        )
        self.image = np.zeros((1000, 1000, 3), np.uint8)
        # The colour seam is 15 mm south of the geometric centre.
        self.image[20:512, 20:980] = (10, 230, 240)
        self.image[512:980, 20:980] = (230, 50, 30)
        self.image[370:386, 500:516] = (0, 0, 220)
        self.image[620:636, 500:516] = (0, 0, 220)
        self.image[740:800, 460:520] = (255, 255, 255)
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        marker = cv2.aruco.generateImageMarker(dictionary, TAG_ID, 40)
        self.image[750:790, 470:510] = marker[:, :, None]

    def test_rectified_scene_feeds_sweep_policy(self):
        scene, _, reason = observe(self.image, self.calib, 4.)
        self.assertTrue(scene["valid"], reason)
        self.assertTrue(can_start(scene))
        self.assertAlmostEqual(scene["robot"][2], math.pi / 2, delta=.04)
        self.assertAlmostEqual(scene["seam_bias"], -.015, delta=.002)
        self.assertEqual(sorted(block[4] for block in scene["blocks"]), [False, True])
        policy = SweepPolicy()
        policy.update(scene)
        self.assertTrue(policy.valid)
        self.assertEqual(len(policy.pending()), 1)
        self.assertTrue(fresh(scene, 4.34))
        self.assertFalse(fresh(scene, 4.36))

    def test_a_frame_published_after_the_loop_read_the_clock_is_still_fresh(self):
        """主循环先取 now、后读 vision.latest 的竞态不能判成视觉失效。

        现场故障：日志出现 frame_age_ms=-203，随后以「任务终止，视觉失效：
        vision stale」退出。原因是视觉线程在主循环两次读取之间发布了新帧，
        旧代码要求 now - stamp >= 0，把这个刚生成的帧判成无效。
        """
        scene = dict(valid=True, robot=(0., 0., 0.), stamp=5.0, seam_bias=0.,
                     blocks=[], obstacles=[])
        # 新帧比本轮取到的 now 还晚 0.203 s，属于正常竞态。
        self.assertTrue(fresh(scene, 4.797))
        # 上限仍然生效：超过 MAX_AGE 就失效。
        self.assertFalse(fresh(scene, 5.0 + MAX_AGE + .01))

    def test_missing_colour_boundary_blocks_policy(self):
        self.image[512:980, 20:980] = (10, 230, 240)
        scene, _, _ = observe(self.image, self.calib, 4.)
        self.assertFalse(scene["valid"])

    def test_measures_the_seam_across_a_wider_discoloured_strip(self):
        self.image[492:532, 20:980] = (100, 100, 100)
        scene, _, reason = observe(self.image, self.calib, 4.)
        self.assertTrue(scene["valid"], reason)
        self.assertAlmostEqual(scene["seam_bias"], -.015, delta=.003)
        self.assertNotIn("seam_source", scene)

    def test_brief_seam_loss_uses_a_current_tag_and_expires_at_the_original_measurement(self):
        baseline, _, _ = observe(self.image, self.calib, 4.)
        image = self.image.copy()
        image[473:551, 20:980] = (100, 100, 100)
        tag = image[740:800, 460:520].copy()
        image[740:800, 460:520] = (230, 50, 30)
        image[740:800, 475:535] = tag
        held, marked, reason = observe(image, self.calib, 4.3, previous_scene=baseline)
        self.assertTrue(held["valid"], reason)
        self.assertEqual(held["seam_source"], "held")
        self.assertEqual(held["seam_measured_at"], 4.)
        self.assertGreater(held["robot"][0], baseline["robot"][0])
        paused, paused_preview, reason = observe(image, self.calib, 4.9, previous_scene=held)
        self.assertFalse(paused["valid"])
        self.assertIn("seam missing", reason)
        self.assertEqual(paused_preview.shape, marked.shape)

    def test_calibrated_seam_can_be_used_at_startup_and_after_long_occlusion(self):
        self.calib.seam_px = 491.5
        self.image[452:572, 20:980] = (100, 100, 100)
        scene, _, reason = observe(self.image, self.calib, 4.)
        self.assertTrue(scene["valid"], reason)
        self.assertEqual(scene["seam_source"], "calibration")
        self.assertEqual(scene["seam_px"], 491.5)
        tag = self.image[740:800, 460:520].copy()
        self.image[740:800, 460:520] = (230, 50, 30)
        self.image[740:800, 475:535] = tag
        later, _, reason = observe(self.image, self.calib, 9., previous_scene=scene)
        self.assertTrue(later["valid"], reason)
        self.assertEqual(later["seam_source"], "calibration")
        self.assertGreater(later["robot"][0], scene["robot"][0])
        self.image[740:800, 475:535] = (230, 50, 30)
        invalid, _, reason = observe(self.image, self.calib, 10., previous_scene=later)
        self.assertFalse(invalid["valid"])
        self.assertIn("no_marker", reason)

    def test_calibrated_seam_requires_matching_colours_and_yields_to_live_measurement(self):
        self.calib.seam_px = 480.
        scene, _, reason = observe(self.image, self.calib, 4.)
        self.assertTrue(scene["valid"], reason)
        self.assertNotIn("seam_source", scene)
        self.assertAlmostEqual(scene["seam_px"], 491.5, delta=1.)
        self.image[512:980, 20:980] = (10, 230, 240)
        invalid, _, reason = observe(self.image, self.calib, 5., previous_scene=scene)
        self.assertFalse(invalid["valid"])
        self.assertIn("seam missing", reason)

    def test_fit_reports_the_opponent_wall_for_either_home_side(self):
        fitted = np.float32([[0, 8], [960, 16], [960, 930], [0, 944]])
        with patch("run_task.rectified_floor_border", return_value=fitted):
            blue, _, _ = observe(self.image, self.calib, 4., home_side="blue")
            yellow, _, _ = observe(self.image, self.calib, 4., home_side="yellow")
        self.assertAlmostEqual(blue["opponent_wall_ground"], .6 - 12 * .00125)
        self.assertAlmostEqual(yellow["opponent_wall_ground"], 937 * .00125 - .6)
        self.assertAlmostEqual(blue["opponent_wall_slope"], -.010 / 1.2)
        self.assertAlmostEqual(yellow["opponent_wall_slope"], .0175 / 1.2)

    def test_wall_side_block_does_not_change_the_tag_boundary_check(self):
        image = cv2.copyMakeBorder(self.image, 0, 0, 100, 100, cv2.BORDER_CONSTANT)
        calib = FieldCalibration(self.calib.corners + (100, 0), source_size=(1200, 1000))
        tag_patch = image[740:800, 560:620].copy()
        image[740:800, 560:620] = (230, 50, 30)
        contour = np.float32([[105, 610], [123, 610], [123, 628], [105, 628]])
        detector = SimpleNamespace(detect=lambda _: [
            dict(contour_px=contour, center_px=contour.mean(axis=0), score=.9)
        ])

        for x, expected in ((98, "vision ready"), (56, "tag outside field")):
            with self.subTest(tag_center_x=x):
                frame = image.copy()
                frame[300:360, x-30:x+30] = tag_patch
                scene, _, reason = observe(frame, calib, 4., detector=detector,
                                            home_side=None, detect_obstacles=False)
                self.assertEqual(reason, expected)
                self.assertEqual(scene["tag_ids"], [TAG_ID])
                self.assertEqual(scene["red_count"], 1)
                if expected == "vision ready":
                    self.assertTrue(scene["valid"])
                    self.assertTrue(can_start(scene))
                    self.assertEqual(scene["home_side"], "yellow")
                else:
                    self.assertFalse(scene["valid"])

    def test_magnified_roof_tag_projects_outside_corner_but_keeps_valid_wall_pose(self):
        from sweep_policy import FENCE_INNER
        image = cv2.copyMakeBorder(self.image, 90, 90, 90, 90, cv2.BORDER_CONSTANT)
        calib = FieldCalibration(self.calib.corners + (90, 90), source_size=(1180, 1180))
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        marker = cv2.aruco.generateImageMarker(dictionary, TAG_ID, 46)
        for x, y in ((1135, 1135), (45, 45)):
            frame = image.copy()
            frame[830:890, 550:610] = (230, 50, 30)
            frame[y-30:y+30, x-30:x+30] = 255
            frame[y-23:y+23, x-23:x+23] = marker[:, :, None]
            for home_side in ('blue', 'yellow'):
                with self.subTest(center=(x, y), home_side=home_side):
                    scene, _, reason = observe(frame, calib, 4., home_side=home_side,
                                               detect_obstacles=False)
                    self.assertTrue(scene['valid'], reason)
                    self.assertTrue(scene['tag_wall_projection'])
                    self.assertTrue(can_start(scene))
                    self.assertAlmostEqual(abs(scene['robot'][0]), FENCE_INNER)
                    self.assertAlmostEqual(abs(scene['robot'][1] + scene['seam_bias']), FENCE_INNER)
                    self.assertGreater(abs(scene['tag_pose_mm'][0] - 600.), 660.)

    def test_camera_position_recovers_side_end_corner_and_overhead_placements(self):
        """相机架在侧边、两端、四角或正上方时，四角单应性都能准确反推 3D 机位。"""
        w, h, focal = 960, 1280, 1150.
        K = np.array([[focal, 0., w / 2], [0., focal, h / 2], [0., 0., 1.]], dtype=np.float64)
        world_corners = np.array([[-.6, .6, 0.], [.6, .6, 0.], [.6, -.6, 0.], [-.6, -.6, 0.]])
        placements = (
            ("west_side", (-.90, .0, 1.65)),
            ("east_side", (.92, -.05, 1.60)),
            ("south_end", (.02, -.95, 1.65)),
            ("north_end", (-.04, .90, 1.65)),
            ("nw_corner", (-.80, .80, 1.60)),
            ("overhead", (.0, .0, 1.70)),
        )
        for name, c_true in placements:
            with self.subTest(placement=name):
                cam = np.array(c_true, dtype=np.float64)
                z_cam = -cam / np.linalg.norm(cam)
                up_hint = np.array([0., 1., 0.]) if abs(z_cam[1]) < .9 else np.array([1., 0., 0.])
                x_cam = np.cross(up_hint, z_cam)
                x_cam /= np.linalg.norm(x_cam)
                y_cam = np.cross(z_cam, x_cam)
                rot = np.vstack([x_cam, y_cam, z_cam])
                t_vec = -rot @ cam
                img_corners = np.array(
                    [(K @ (rot @ p + t_vec))[:2] / (K @ (rot @ p + t_vec))[2] for p in world_corners],
                    dtype=np.float32,
                )
                calib = FieldCalibration(img_corners, source_size=(w, h))
                est = calib.camera_position()
                self.assertIsNotNone(est)
                self.assertAlmostEqual(est[0], c_true[0], delta=.05)
                self.assertAlmostEqual(est[1], c_true[1], delta=.05)
                if name != "overhead":
                    self.assertAlmostEqual(est[2], c_true[2], delta=.08)

    def test_parallax_correction_aligns_robot_and_far_edge_block_from_any_camera_side(self):
        """相机架在任意一侧时，对面场边车顶 Tag 自动压回地面坐标并与红块对齐。"""
        from pose_tag import TagPose
        from run_task import tag_ground_position
        w, h, focal = 960, 1280, 1150.
        K = np.array([[focal, 0., w / 2], [0., focal, h / 2], [0., 0., 1.]], dtype=np.float64)
        world_corners = np.array([[-.6, .6, 0.], [.6, .6, 0.], [.6, -.6, 0.], [-.6, -.6, 0.]])
        world_2d = world_corners[:, :2].astype(np.float32)
        tag_h = .160
        cases = (
            ("west_cam_east_edge", (-.88, .0, 1.68), (.50, -.18)),
            ("east_cam_west_edge", (.90, .05, 1.60), (-.48, -.22)),
            ("south_cam_north_edge", (.0, -.92, 1.65), (.15, .48)),
            ("ne_cam_sw_edge", (.82, .82, 1.60), (-.46, -.46)),
        )
        for name, c_true, true_xy in cases:
            with self.subTest(case=name):
                cam = np.array(c_true, dtype=np.float64)
                z_cam = -cam / np.linalg.norm(cam)
                up_hint = np.array([0., 1., 0.]) if abs(z_cam[1]) < .9 else np.array([1., 0., 0.])
                x_cam = np.cross(up_hint, z_cam)
                x_cam /= np.linalg.norm(x_cam)
                y_cam = np.cross(z_cam, x_cam)
                rot = np.vstack([x_cam, y_cam, z_cam])
                t_vec = -rot @ cam
                img_corners = np.array(
                    [(K @ (rot @ p + t_vec))[:2] / (K @ (rot @ p + t_vec))[2] for p in world_corners],
                    dtype=np.float32,
                )
                calib = FieldCalibration(img_corners, source_size=(w, h))
                to_world = cv2.getPerspectiveTransform(img_corners, world_2d).astype(np.float64)
                tx, ty = true_xy
                sq = np.array([[tx - .025, ty + .025, tag_h], [tx + .025, ty + .025, tag_h],
                               [tx + .025, ty - .025, tag_h], [tx - .025, ty - .025, tag_h]])
                img_sq = np.array([(K @ (rot @ p + t_vec))[:2] / (K @ (rot @ p + t_vec))[2] for p in sq],
                                  dtype=np.float32)
                ground_sq = cv2.perspectiveTransform(img_sq.reshape(1, -1, 2), to_world)[0]
                side_mm = float(np.mean([np.linalg.norm(ground_sq[i] - ground_sq[(i + 1) % 4])
                                         for i in range(4)])) * 1000.
                proj_x, proj_y = ground_sq.mean(axis=0)
                # 未校正前视差超过 100 mm，足以让红块漏出 67 mm 轮间通道。
                self.assertGreater(math.hypot(proj_x - tx, proj_y - ty), .10)
                pose = TagPose(
                    x_mm=(proj_x + .6) * 1000.,
                    y_mm=(proj_y + .6) * 1000.,
                    heading_deg=90.,
                    side_mm=side_mm,
                    tag_id=TAG_ID,
                    center_px=(0., 0.),
                )
                robot, _ = tag_ground_position(pose, calib, 0., 50.)
                self.assertIsNotNone(robot)
                # 自动视差校正后误差回到毫米级（< 5 mm）。
                self.assertLess(math.hypot(robot[0] - tx, robot[1] - ty), .005)
                # 显式传入真实高度同样精确。
                robot_fixed, _ = tag_ground_position(pose, calib, 0., 50., tag_height_mm=tag_h * 1000.)
                self.assertIsNotNone(robot_fixed)
                self.assertLess(math.hypot(robot_fixed[0] - tx, robot_fixed[1] - ty), .005)

    def test_parallax_smooths_tag_side_with_median_history(self):
        """单帧 Tag 边长偶发抖动时，用多帧中位值抑制视差校正抖动。"""
        from run_task import parallax_ratio
        cam = (-.88, 0., 1.68)
        # 无抖动基准：55.3 mm -> ratio ≈ 0.0958
        base = parallax_ratio(55.3, 50., cam)
        self.assertAlmostEqual(base, 1. - 50. / 55.3, places=5)
        # 显式指定高度优先于边长估计；CLI 默认 150 mm，传 0 回退自动估算。
        fixed = parallax_ratio(58.0, 50., cam, tag_height_mm=150.)
        self.assertAlmostEqual(fixed, 0.150 / 1.68, places=5)
        self.assertAlmostEqual(parallax_ratio(55.3, 50., cam, tag_height_mm=0.), base, places=5)
        self.assertEqual(build_parser().parse_args([]).tag_height_mm, 150.0)
        # 平面合成测试（side_mm == 50.0）不引入虚假视差偏移。
        self.assertEqual(parallax_ratio(50.0, 50., cam), 0.0)

    def test_tag_outline_and_arrow_follow_the_decoded_tag_for_either_home_side(self):
        for sign, side in ((-1, "blue"), (1, "yellow")):
            with self.subTest(side=side):
                image = self.image.copy()
                if sign > 0:
                    image[750:790, 470:510] = np.rot90(self.image[750:790, 470:510], 2)
                pose, reason = detect(self.calib.warp(image), self.calib)
                self.assertIsNotNone(pose, reason)
                cx, cy = map(round, pose.center_px)
                corner_x, corner_y = map(round, pose.corners_px[0])
                scene, marked, reason = observe(image, self.calib, 4., home_side=side,
                                                detect_obstacles=False)
                self.assertTrue(scene["valid"], reason)
                # `marked` 是带边距画布，tag 覆盖层也画在画布坐标上。
                off = round(self.calib.offset)
                self.assertEqual(tuple(marked[corner_y + off, corner_x + off]), TAG_OVERLAY_COLOR)
                self.assertEqual(tuple(marked[cy + sign * 45 + off, cx + off]), TAG_OVERLAY_COLOR)
                self.assertNotEqual(tuple(marked[cy - sign * 45 + off, cx + off]), TAG_OVERLAY_COLOR)

    def test_tag_overlay_is_still_visible_when_seam_is_missing(self):
        self.image[512:740, 20:980] = (10, 230, 240)
        self.image[800:980, 20:980] = (10, 230, 240)
        stats = {}
        scene, marked, label = observe(self.image, self.calib, 4., stats)
        self.assertIn("seam missing", label)
        self.assertFalse(scene["valid"])
        self.assertTrue(stats["tag_ok"])
        self.assertTrue(np.any(np.all(marked == TAG_OVERLAY_COLOR, axis=2)))

    def test_missing_tag_keeps_the_field_seam_and_red_blocks_visible(self):
        self.image[735:805, 455:525] = (230, 50, 30)
        scene, marked, label = observe(self.image, self.calib, 4., home_side=None)
        self.assertFalse(scene["valid"])
        self.assertIn("no_marker", label)
        self.assertTrue(scene["field_visible"])
        self.assertEqual(scene["red_count"], 2)
        self.assertEqual(scene["tag_ids"], [])
        self.assertTrue(np.any(np.all(marked == (255, 255, 0), axis=2)))

    def test_source_tag_retry_recovers_current_pose_after_rectified_miss(self):
        previous, _, reason = observe(self.image, self.calib, 4., detect_obstacles=False)
        self.assertTrue(previous["valid"], reason)
        image = self.image.copy()
        tag = image[740:800, 460:520].copy()
        image[740:800, 460:520] = (230, 50, 30)
        missed = self.calib.warp_bleed(image)
        image[752:812, 495:555] = tag
        expected, _, reason = observe(image, self.calib, 4.2, detect_obstacles=False)
        self.assertTrue(expected["valid"], reason)

        with patch.object(FieldCalibration, "warp_bleed", return_value=missed):
            result, _, reason = observe(image, self.calib, 4.2, previous_scene=previous,
                                        detect_obstacles=False)
        self.assertTrue(result["valid"], reason)
        self.assertEqual(result["tag_source"], "source_roi")
        self.assertEqual(result["stamp"], 4.2)
        np.testing.assert_allclose(result["robot"], expected["robot"], atol=.003)
        self.assertGreater(result["robot"][0] - previous["robot"][0], .03)
        self.assertFalse(fresh(result, 4.2 + MAX_AGE + .01))

    def test_source_tag_retry_requires_a_recent_hint_and_a_valid_current_marker(self):
        previous, _, _ = observe(self.image, self.calib, 4., detect_obstacles=False)
        blank = self.image.copy()
        blank[740:800, 460:520] = (230, 50, 30)
        missed = self.calib.warp_bleed(blank)
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        wrong = self.image.copy()
        wrong[750:790, 470:510] = cv2.aruco.generateImageMarker(dictionary, (TAG_ID + 1) % 50, 40)[:, :, None]
        too_small = blank.copy()
        too_small[750:790, 470:510] = 255
        too_small[758:782, 478:502] = cv2.aruco.generateImageMarker(dictionary, TAG_ID, 24)[:, :, None]
        duplicate = self.image.copy()
        duplicate[720:780, 520:580] = self.image[740:800, 460:520]
        cases = ((blank, 4.2, "no_marker"), (wrong, 4.2, "id_mismatch"),
                 (too_small, 4.2, "side_mismatch"), (duplicate, 4.2, "multiple_markers"),
                 (self.image, 4. + MAX_AGE + .01, "no_marker"))
        with patch.object(FieldCalibration, "warp_bleed", return_value=missed):
            for image, stamp, rejection in cases:
                with self.subTest(rejection=rejection, stamp=stamp):
                    result, _, reason = observe(image, self.calib, stamp, previous_scene=previous,
                                                detect_obstacles=False)
                    self.assertEqual(reason, f"ID {TAG_ID}: {rejection}")
                    self.assertIsNone(result["robot"])
                    self.assertFalse(fresh(result, stamp))

    def test_uncalibrated_inputs_show_only_the_observations_present(self):
        blank = np.zeros_like(self.image)
        cases = {
            "field": (self.image.copy(), True, 0, []),
            "red": (blank.copy(), False, 1, []),
            "tag": (blank.copy(), False, 0, [TAG_ID]),
        }
        floor = cases["field"][0]
        floor[350:410, 480:530] = (10, 230, 240)
        floor[600:655, 480:530] = (230, 50, 30)
        floor[735:805, 455:525] = (230, 50, 30)
        cases["red"][0][120:146, 130:156] = (0, 0, 220)
        cases["tag"][0][730:810, 450:530] = self.image[730:810, 450:530]
        for name, (image, field, red, tags) in cases.items():
            with self.subTest(name=name):
                scene, _, _ = observe(image, None, 4.)
                self.assertFalse(scene["valid"])
                self.assertIsNone(scene["robot"])
                self.assertEqual((scene["field_visible"], scene["red_count"], scene["tag_ids"]),
                                 (field, red, tags))

    def test_size_mismatch_still_detects_red_in_original_pixels(self):
        image = np.zeros((300, 400, 3), np.uint8)
        image[120:146, 130:156] = (0, 0, 220)
        scene, _, label = observe(image, self.calib, 4.)
        self.assertEqual(label, "frame size differs from calibration")
        self.assertFalse(scene["valid"])
        self.assertEqual(scene["red_count"], 1)
        message = vision_wait_reason(label, scene)
        self.assertIn("当前 400×300", message)
        self.assertIn("标定 1000×1000", message)

    def test_tag_detector_error_is_reported_without_losing_field_or_red_blocks(self):
        with patch("run_task.detect_markers", side_effect=AttributeError("ArUco unavailable")):
            scene, _, label = observe(self.image, self.calib, 4.)
        self.assertFalse(scene["valid"])
        self.assertTrue(scene["field_visible"])
        self.assertGreaterEqual(scene["red_count"], 2)
        self.assertIn("Tag 检测器出错", vision_wait_reason(label, scene))
        self.assertIn("ArUco unavailable", vision_wait_reason(label, scene))

    def test_overlap_of_exactly_seventy_percent_keeps_both_boxes(self):
        a = (0, 0, 20, 20)
        self.assertFalse(overlapping_boxes(a, (6, 0, 26, 20)))
        self.assertTrue(overlapping_boxes(a, (5, 0, 25, 20)))
        self.assertTrue(overlapping_boxes(a, (2, 2, 12, 12)))

    def test_four_detections_near_two_blocks_draw_and_report_only_the_best_two(self):
        detections = []
        for y, x, score in ((620, 493, .35), (620, 490, .90),
                            (641, 493, .40), (639, 490, .85)):
            contour = np.float32([[x, y], [x + 20, y], [x + 20, y + 20], [x, y + 20]])
            detections.append(dict(contour_px=contour, center_px=contour.mean(axis=0), score=score))
        stats = {}
        detector = SimpleNamespace(detect=lambda _: detections)
        scene, marked, reason = observe(self.image, self.calib, 4., stats, detector,
                                        detect_obstacles=False)
        self.assertTrue(scene["valid"], reason)
        self.assertEqual(stats["overlap_dropped"], 2)
        self.assertEqual(len(scene["blocks"]), 2)
        self.assertTrue(all(abs(block[0]) < .001 for block in scene["blocks"]))
        # `marked` 是带边距画布，比场地视图多出一圈 offset。
        off = round(self.calib.offset)
        for y in (610, 630):
            self.assertEqual(tuple(marked[y + off, 490 + off]), (0, 235, 0))
            self.assertNotEqual(tuple(marked[y + off, 493 + off]), (0, 235, 0))

    def test_empty_field_mode_skips_obstacle_vision_but_keeps_pose_and_blocks(self):
        with patch("run_task._obstacles") as obstacle_detector:
            scene, _, reason = observe(self.image, self.calib, 4., detect_obstacles=False)
        obstacle_detector.assert_not_called()
        self.assertTrue(scene["valid"], reason)
        self.assertIsNotNone(scene["robot"])
        self.assertEqual(len(scene["blocks"]), 2)
        self.assertEqual(scene["obstacles"], [])

    def test_oriented_box_keeps_long_side_along_the_detected_angle(self):
        """`cv2.boxPoints` 的尺寸参数是 (沿 angle+90° 的边长, 沿 angle 的边长)。

        `angle` 是长边方向，所以长边必须放在第二个分量。放反会让宽高互换，
        画出来的框缩成一半并朝错方向——现场表现为「框比车小一圈」。
        这里直接按绘制端的公式重建四角，断言长边确实落在 angle 方向。
        """
        # 斜放 30°、长边 200、短边 100 的矩形。
        cv2.fillPoly(self.image, [np.int32(cv2.boxPoints(((620, 400), (200, 100), -30)))],
                     (35, 40, 45))
        scene, _, reason = observe(self.image, self.calib, 4.)
        self.assertTrue(scene["valid"], reason)
        (_, _, long_half, short_half, angle), = scene["obstacle_shapes"]
        self.assertGreater(long_half, short_half)
        # 复刻绘制端：长边放第一分量，角度取 -angle（画布 y 轴朝下）。
        deg = -math.degrees(angle)
        corners = cv2.boxPoints(((0, 0), (2 * long_half, 2 * short_half), deg))
        edges = [np.linalg.norm(corners[(i + 1) % 4] - corners[i]) for i in range(4)]
        # 长边必须真是一条边，长度等于 2*long_half。
        self.assertAlmostEqual(max(edges), 2 * long_half, delta=.002)
        self.assertAlmostEqual(min(edges), 2 * short_half, delta=.002)
        # 长边方向应与 -angle 一致（画布 y 轴朝下，角度取镜像）。
        long_edge = max(range(4), key=lambda i: edges[i])
        direction = math.degrees(math.atan2(
            (corners[(long_edge + 1) % 4] - corners[long_edge])[1],
            (corners[(long_edge + 1) % 4] - corners[long_edge])[0]))
        diff = abs((direction + math.degrees(angle) + 90) % 180 - 90)
        self.assertLess(diff, 1.5)

    def test_obstacle_shape_follows_the_rotated_contour_not_the_axis_aligned_box(self):
        """车体斜停时，可视化要用贴合轮廓的旋转矩形。

        轴对齐包围盒（hx/hy）会把斜放的矩形放大，画出来明显背离轮廓。
        `obstacle_shapes` 保存轮廓自身朝向与沿该朝向的半宽高。
        """
        # 一个斜放 30° 的深色矩形，模拟斜停的车体。
        box = ((620, 400), (180, 90), -30)
        cv2.fillPoly(self.image, [np.int32(cv2.boxPoints(box))], (35, 40, 45))
        scene, _, reason = observe(self.image, self.calib, 4.)
        self.assertTrue(scene["valid"], reason)
        self.assertEqual(len(scene["obstacles"]), 1)
        (ax, ay, ahx, ahy), = scene["obstacles"]
        (ox, oy, long_half, short_half, angle), = scene["obstacle_shapes"]
        # 旋转框与轴对齐框描述同一个物体，中心一致。
        self.assertAlmostEqual(ox, ax, delta=.005)
        self.assertAlmostEqual(oy, ay, delta=.005)
        # 源图绕着 -30°，世界坐标 y 轴朝上，角度应镜像为 +30° 左右。
        self.assertAlmostEqual(math.degrees(angle), 30., delta=8.)
        # 旋转框更贴合：长边明显长于短边，且短边小于轴对齐框的较大半宽。
        self.assertGreater(long_half, short_half)
        self.assertGreater(long_half / short_half, 1.4)
        self.assertLess(short_half, max(ahx, ahy))

    def test_obstacle_shape_coordinates_match_obstacles_in_both_home_directions(self):
        """两种起跑侧下，旋转框与轴对齐框必须落在同一处。

        `obstacle_shapes` 的 x/y 在 observe 里乘过 direction，绘制端必须用与
        `obstacles` 相同的公式把 direction 乘回去。曾漏乘一次，导致黄区起跑
        （direction=-1）时旋转框整体镜像到对面半区，看起来像凭空多出障碍。
        """
        box = ((620, 400), (180, 90), -30)
        cv2.fillPoly(self.image, [np.int32(cv2.boxPoints(box))], (35, 40, 45))
        for side in ("blue", "yellow"):
            with self.subTest(side=side):
                image = self.image.copy()
                if side == "yellow":
                    # 黄区起跑：把场地上下翻转，使 home_side 变成 yellow。
                    image = cv2.rotate(image, cv2.ROTATE_180)
                    blue = np.all(image == (230, 50, 30), axis=2)
                    yellow = np.all(image == (10, 230, 240), axis=2)
                    image[blue] = (10, 230, 240)
                    image[yellow] = (230, 50, 30)
                scene, _, reason = observe(image, self.calib, 4., home_side=side)
                self.assertTrue(scene["valid"], reason)
                self.assertEqual(scene["home_side"], side)
                self.assertEqual(len(scene["obstacles"]), 1)
                (ax, ay, _, _), = scene["obstacles"]
                (ox, oy, _, _, _), = scene["obstacle_shapes"]
                self.assertAlmostEqual(ox, ax, delta=.005)
                self.assertAlmostEqual(oy, ay, delta=.005)

    def test_wall_outside_visible_field_cannot_merge_with_wall_side_blocks(self):
        # The rectified square includes a tinted strip outside the inner wall.
        # Its lower section is dark and touches several red blocks.
        for y in range(20, 980):
            left = round(66 - .018 * (y - 20))
            self.image[y, 20:left] = (175, 75, 60) if y >= 512 else (35, 85, 112)
            if 550 <= y < 760:
                self.image[y, 20:left] = (75, 62, 58)
        # Keep an obstacle that extends into the playable floor at the wall.
        self.image[280:357, 35:123] = (32, 35, 40)
        detections = []
        for x, y in ((35, 580), (59, 612), (60, 646), (59, 715)):
            self.image[y-8:y+8, x-8:x+8] = (0, 0, 190)
            contour = np.float32([[x-8, y-8], [x+8, y-8], [x+8, y+8], [x-8, y+8]])
            detections.append(dict(center_px=(x, y), contour_px=contour))
        detector = SimpleNamespace(detect=lambda _: detections)
        square = np.float32([[0, 0], [959, 0], [959, 959], [0, 959]])
        with patch("run_task.rectified_floor_border", return_value=square):
            unrestricted, _, label = observe(self.image, self.calib, 4., detector=detector)
        self.assertTrue(unrestricted["valid"], label)
        self.assertEqual(len(unrestricted["blocks"]), 4)
        self.assertEqual(len(unrestricted["obstacles"]), 2)

        scene, _, label = observe(self.image, self.calib, 4., detector=detector)
        self.assertTrue(scene["valid"], label)
        self.assertEqual(len(scene["blocks"]), 3)
        (_, y, _, _), = scene["obstacles"]
        self.assertGreater(y, 0.)

    def test_recognized_red_block_contour_breaks_up_a_dark_obstacle_candidate(self):
        self.image[590:671, 610:648] = (40, 42, 45)
        contour = np.float32([[610, 618], [648, 618], [648, 642], [610, 642]])
        block = dict(center_px=contour.mean(axis=0), contour_px=contour)
        detector = SimpleNamespace(detect=lambda _: [block])
        scene, _, label = observe(self.image, self.calib, 4., detector=detector)
        self.assertTrue(scene["valid"], label)
        self.assertEqual(len(scene["blocks"]), 1)
        self.assertEqual(scene["obstacles"], [])

    def test_excludes_the_wheel_contour_and_keeps_the_adjacent_block(self):
        pose, _ = detect(self.calib.warp(self.image), self.calib)
        cx, cy = pose.center_px
        # The synthetic tag faces north. Above is forward and left is x-negative.
        # The first contour is over the rear left wheel. The second extends
        # outside the wheel strip and is a potential block next to the chassis.
        contours = [np.float32([[cx-64, cy+87], [cx-55, cy+87], [cx-55, cy+102], [cx-64, cy+102]]),
                    np.float32([[cx-92, cy+87], [cx-70, cy+87], [cx-70, cy+102], [cx-92, cy+102]])]
        inverse = np.linalg.inv(self.calib.homography())
        contours = [cv2.perspectiveTransform(c.reshape(1, 4, 2), inverse)[0] for c in contours]
        detections = [{"center_px": c.mean(axis=0), "contour_px": c} for c in contours]
        detector = SimpleNamespace(detect=lambda _: detections)
        scene, _, reason = observe(self.image, self.calib, 4., detector=detector)
        self.assertTrue(scene["valid"], reason)
        self.assertEqual(len(scene["blocks"]), 1)
        self.assertLess(scene["blocks"][0][0], (cx - 75) * self.calib.mm_per_px / 1000 - .6)

    def test_wall_side_wheels_with_contours_crossing_the_projected_edge(self):
        # Move the north-facing tag next to the right wall on the home half.
        tag = self.image[740:800, 460:520].copy()
        self.image[740:800, 460:520] = (230, 50, 30)
        self.image[740:800, 919:979] = tag
        pose, _ = detect(self.calib.warp(self.image), self.calib)
        inverse = np.linalg.inv(self.calib.homography())
        center = np.asarray(pose.center_px)
        px_per_mm = pose.side_mm / (50 * self.calib.mm_per_px)

        def candidate(forward, left):
            # The tag is north-facing, so forward and left decrease y and x.
            front, back = forward
            far, near = left
            corners = np.float32([[-far, -front], [-near, -front],
                                  [-near, -back], [-far, -back]])
            box = cv2.perspectiveTransform((center + corners * px_per_mm).reshape(1, 4, 2), inverse)[0]
            return {"center_px": box.mean(axis=0), "contour_px": box}

        # Bounds measured from the two exposed wheels in a wall-side capture.
        wheels = [candidate((13, -11), (112, 82)), candidate((-71, -86), (122, 100)),
                  candidate((-90, -113), (112, 93))]
        # This 20 mm block crosses a wheel edge, with most of its area outside.
        block = candidate((23, 3), (130, 110))
        for adjacent in ([], [block]):
            for detector in (None, SimpleNamespace(detect=lambda _: wheels + adjacent)):
                with self.subTest(adjacent=bool(adjacent), hsv=detector is None):
                    stats = {}
                    with patch("run_task.detect_calibrated_blocks", return_value=wheels + adjacent):
                        scene, _, reason = observe(self.image, self.calib, 4., stats=stats,
                                                   detector=detector, detect_obstacles=False)
                    self.assertTrue(scene["valid"], reason)
                    self.assertEqual(scene["red_count"], len(adjacent))
                    self.assertEqual([item[4] for item in scene["blocks"]], [True] * len(adjacent))
                    self.assertEqual(stats["wheel_dropped"], len(wheels))

    def test_retains_wall_blocks_on_both_halves_and_rejects_outside_candidates(self):
        image = cv2.copyMakeBorder(self.image, 0, 0, 60, 60, cv2.BORDER_CONSTANT)
        calib = FieldCalibration(self.calib.corners + (60, 0), source_size=(1120, 1000))
        # The right inner wall is inset from the surveyed rectangle.
        image[20:980, 1010:1040] = (75, 62, 58)
        detections = []
        for x0, y0, x1, y1 in (
            (51, 360, 71, 374),      # Left yellow block projects wholly beyond the survey edge.
            (1007, 620, 1025, 636),  # Right blue block straddles the fitted inner wall.
            (1022, 674, 1036, 690),  # Close centre but no contour within reach of the floor.
            (28, 426, 82, 442),     # Contour reaches the floor but centre is far outside.
        ):
            image[y0:y1, x0:x1] = (0, 0, 220)
            contour = np.float32([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])
            detections.append(dict(center_px=contour.mean(axis=0), contour_px=contour))
        detector = SimpleNamespace(detect=lambda _: detections)

        scene, _, reason = observe(image, calib, 4., detector=detector, home_side="yellow",
                                    detect_obstacles=False)
        self.assertTrue(scene["valid"], reason)
        self.assertEqual(len(scene["blocks"]), 2)
        opponent, own = sorted(scene["blocks"], key=lambda block: block[0])
        self.assertLess(opponent[0], -.55)
        self.assertFalse(opponent[4])
        self.assertGreater(own[0], .55)
        self.assertTrue(own[4])

    def test_opponent_red_wheel_is_filtered_but_nearby_ground_block_is_kept(self):
        self.image[265:350, 655:765] = (36, 40, 44)
        detections = []
        for x, y in ((765, 280), (790, 280), (680, 290)):
            self.image[y:y+16, x:x+16] = (0, 0, 215)
            box = np.float32([[x, y], [x+15, y], [x+15, y+15], [x, y+15]])
            detections.append(dict(center_px=box.mean(axis=0), contour_px=box))
        for detector in (None, SimpleNamespace(detect=lambda _: detections)):
            for enabled in (True, False):
                with self.subTest(hsv=detector is None, enabled=enabled):
                    stats = {}
                    with patch('run_task.detect_calibrated_blocks', return_value=detections):
                        result, _, reason = observe(self.image, self.calib, 4., stats=stats,
                                                    detector=detector, detect_obstacles=enabled)
                    self.assertTrue(result['valid'], reason)
                    self.assertEqual(len(result['obstacles']), int(enabled))
                    self.assertEqual(stats['opponent_wheel_dropped'], 2 if enabled else 0)
                    self.assertEqual(len(result['blocks']), 1 if enabled else 3)
                    self.assertTrue(any(block[0] > .36 for block in result['blocks']))

    def test_a_block_in_the_push_zone_is_not_mistaken_for_a_wheel(self):
        """刷子正前方的物块必须保留，不能被当成自车红轮排掉。

        2026-12-01 08:05 那局：除轮子多边形外，还有一道「以 tag 为圆心、半径
        140 mm 的圆 + 面积 < 700 mm²」的判据。轮子全在 tag 后方
        （forward -14 ~ -144 mm），刷子在 tag 前方（+58 mm），而那个圆把前方
        也罩住了。推送时物块恰恰要在刷前 0~110 mm——于是物块一进入推送位置
        就从视野消失，策略看到「刷前无物块」，判定推空气、丢弃路线，下一帧
        物块又出现、再选同一条车道，来回循环。粉色退出段因此永不执行。
        标准红块 20 mm 见方 = 400 mm²，远小于 700 mm² 阈值，挡不住。
        """
        pose, _ = detect(self.calib.warp(self.image), self.calib)
        cx, cy = pose.center_px
        # tag 朝北：画面上方是车头方向。刷前 70~110 mm 处放一块标准 20 mm 红块。
        # 按 mm_per_px 换算成像素偏移，确保它落在推送区而不是轮子多边形内。
        scale = self.calib.mm_per_px
        for offset_mm in (70, 90, 110):
            with self.subTest(offset_mm=offset_mm):
                half = 10. / scale                      # 20 mm 见方的一半
                top = cy - offset_mm / scale - half     # 车头方向 = 画面上方
                bottom = top + 2 * half
                contour = np.float32([[cx - half, top], [cx + half, top],
                                      [cx + half, bottom], [cx - half, bottom]])
                inverse = np.linalg.inv(self.calib.homography())
                contour = cv2.perspectiveTransform(contour.reshape(1, 4, 2), inverse)[0]
                detections = [{"center_px": contour.mean(axis=0), "contour_px": contour}]
                detector = SimpleNamespace(detect=lambda _: detections)
                scene, _, reason = observe(self.image, self.calib, 4., detector=detector)
                self.assertTrue(scene["valid"], reason)
                self.assertEqual(len(scene["blocks"]), 1,
                                 f'刷前 {offset_mm} mm 的物块被误当成车轮排掉了')

    def test_a_contour_inside_a_wheel_polygon_is_still_excluded(self):
        """删掉圆形判据后，轮子多边形排除仍必须有效（不能把红轮算成红块）。"""
        pose, _ = detect(self.calib.warp(self.image), self.calib)
        cx, cy = pose.center_px
        # 后左轮多边形在 tag 后方；画面上方是车头，所以轮子在 cy 下方。
        contours = [np.float32([[cx-64, cy+87], [cx-55, cy+87], [cx-55, cy+102], [cx-64, cy+102]])]
        inverse = np.linalg.inv(self.calib.homography())
        contours = [cv2.perspectiveTransform(c.reshape(1, 4, 2), inverse)[0] for c in contours]
        detections = [{"center_px": c.mean(axis=0), "contour_px": c} for c in contours]
        detector = SimpleNamespace(detect=lambda _: detections)
        scene, _, reason = observe(self.image, self.calib, 4., detector=detector)
        self.assertTrue(scene["valid"], reason)
        self.assertEqual(len(scene["blocks"]), 0, '轮子被当成红块计入了')

    def test_parallax_wheel_mask_drops_both_sides_at_far_edge_and_keeps_push_zone_blocks(self):
        """倾斜机位下，对侧边远端车辆左右四轮应随 3D 视差整体屏蔽，同时不误伤刷前/吸口真红块。"""
        w, h, focal = 960, 1280, 1150.
        K = np.array([[focal, 0., w / 2], [0., focal, h / 2], [0., 0., 1.]], dtype=np.float64)
        world_corners = np.array([[-.6, .6, 0.], [.6, .6, 0.], [.6, -.6, 0.], [-.6, -.6, 0.]])
        cam = np.array([-.78, .07, 1.58], dtype=np.float64)
        z_cam = -cam / np.linalg.norm(cam)
        x_cam = np.cross(np.array([0., 1., 0.]), z_cam)
        x_cam /= np.linalg.norm(x_cam)
        y_cam = np.cross(z_cam, x_cam)
        rot = np.vstack([x_cam, y_cam, z_cam])
        t_vec = -rot @ cam

        def proj(pt3):
            p = K @ (rot @ np.asarray(pt3, dtype=np.float64) + t_vec)
            return p[:2] / p[2]

        img_corners = np.array([proj(p) for p in world_corners], dtype=np.float32)
        calib = FieldCalibration(img_corners, source_size=(w, h))
        canonical = np.zeros((calib.size, calib.size, 3), np.uint8)
        canonical[:calib.size // 2, :] = (10, 230, 240)
        canonical[calib.size // 2:, :] = (230, 50, 30)
        to_source = np.linalg.inv(calib.homography())

        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        marker = cv2.aruco.generateImageMarker(dictionary, TAG_ID, 40)
        tag_tile = np.full((64, 64, 3), 255, np.uint8)
        tag_tile[12:52, 12:52] = marker[:, :, None]
        tag_h = .150
        tx, ty = .40, -.10
        # 车顶白色 Tag 底板（80 mm 见方，内含 50 mm ArUco）。
        board_pts = np.array([[tx - .040, ty + .040, tag_h], [tx + .040, ty + .040, tag_h],
                              [tx + .040, ty - .040, tag_h], [tx - .040, ty - .040, tag_h]])
        board_img = np.array([proj(p) for p in board_pts], dtype=np.float32)
        tile_src = np.float32([[0, 0], [64, 0], [64, 64], [0, 64]])

        for heading_name, yaw in (("north", math.pi / 2), ("south", -math.pi / 2)):
            with self.subTest(heading=heading_name):
                img = cv2.warpPerspective(canonical, to_source, (w, h))
                tile = tag_tile if yaw > 0 else cv2.rotate(tag_tile, cv2.ROTATE_180)
                cv2.warpPerspective(tile, cv2.getPerspectiveTransform(tile_src, board_img), (w, h),
                                   dst=img, borderMode=cv2.BORDER_TRANSPARENT)
                c, s = math.cos(yaw), math.sin(yaw)

                def box_at(forward, left, z_m, half_m=.010):
                    corners = []
                    for df, dl in ((half_m, half_m), (half_m, -half_m),
                                   (-half_m, -half_m), (-half_m, half_m)):
                        wx = tx + (forward + df) * c - (left + dl) * s
                        wy = ty + (forward + df) * s + (left + dl) * c
                        corners.append(proj((wx, wy, z_m)))
                    contour = np.float32(corners)
                    return {"center_px": contour.mean(axis=0), "contour_px": contour}

                wheel_blobs = [
                    box_at(-.015, .092, .030, .012),
                    box_at(-.115, .092, .030, .012),
                    box_at(-.015, -.068, .030, .012),
                    box_at(-.115, -.068, .030, .012),
                ]
                real_blocks = [
                    box_at(.085, .005, .010),     # 刷子前方真块
                    box_at(.020, .008, .010),     # 前吸口内侧真块
                    box_at(-.080, .180, .010),    # 轮外侧真实红块（避开 3D 车轮投影阴影）
                ]
                stats = {}
                detector = SimpleNamespace(detect=lambda _: wheel_blobs + real_blocks)
                scene, _, reason = observe(img, calib, 4., stats=stats, detector=detector,
                                           detect_obstacles=False, tag_height_mm=150.)
                self.assertTrue(scene["valid"], reason)
                self.assertEqual(stats["wheel_dropped"], len(wheel_blobs))
                self.assertEqual(len(scene["blocks"]), len(real_blocks))

    def test_worker_preview_draws_only_three_frame_confirmed_blocks(self):
        """开启跟踪时，识别窗口也同步只绘制三帧及以上确认后的红块框。"""
        a = np.float32([[496, 370], [516, 370], [516, 390], [496, 390]])
        b = np.float32([[640, 610], [660, 610], [660, 630], [640, 630]])
        det_a = dict(contour_px=a, center_px=a.mean(axis=0), score=.9)
        det_b = dict(contour_px=b, center_px=b.mean(axis=0), score=.9)
        per_frame = [[det_a], [det_a, det_b], [det_a, det_b], [det_a, det_b]]
        index = [0]
        detector = SimpleNamespace(detect=lambda _: per_frame[index[0]])
        camera = SimpleNamespace()
        worker = VisionWorker(camera, self.calib, 0, stabilizer=BlockStabilizer(),
                              detector=detector, detect_obstacles=False)
        worker.stop.wait = Mock()
        frames = iter(enumerate(per_frame, start=1))

        def get_frame():
            seq, _ = next(frames)
            index[0] = seq - 1
            if seq == len(per_frame):
                worker.stop.set()
            return SimpleNamespace(to_ndarray=lambda **_: self.image.copy()), float(seq), seq

        published = []
        original_latest = latest_scene

        def capture_latest(new, held):
            published.append((new, worker.display_latest[1].copy()))
            return original_latest(new, held)

        camera.latest = SimpleNamespace(get=get_frame)
        with patch("run_task.latest_scene", side_effect=capture_latest):
            worker.run()

        self.assertIsNone(worker.error)
        self.assertEqual(len(published), 4)
        off = round(self.calib.offset)
        # B 的确认框中心应在 (650, 620) 周围约 ±10 px，绿色 BGR = (0, 235, 0)。
        b_roi = slice(605 + off, 635 + off), slice(635 + off, 665 + off)
        for frame_idx, expected_blocks, expect_b_box in ((0, 1, False), (1, 1, False),
                                                          (2, 1, False), (3, 2, True)):
            scene, marked = published[frame_idx]
            self.assertEqual(len(scene["blocks"]), expected_blocks)
            self.assertEqual(scene["red_count"], expected_blocks)
            has_green_box = bool(np.any(np.all(marked[b_roi] == (0, 235, 0), axis=2)))
            self.assertEqual(has_green_box, expect_b_box, f"frame {frame_idx + 1}")

    def test_strips_floor_coloured_reflection_and_keeps_solid_obstacles(self):
        # A bent white highlight can make a large rectangle despite being thin.
        tint = tuple(map(int, cv2.cvtColor(np.uint8([[[112, 40, 200]]]), cv2.COLOR_HSV2BGR)[0, 0]))
        cv2.rectangle(self.image, (315, 558), (409, 652), tint, -1)
        cv2.rectangle(self.image, (348, 564), (358, 627), (255, 255, 255), -1)
        cv2.rectangle(self.image, (348, 620), (391, 630), (255, 255, 255), -1)
        scene, _, reason = observe(self.image, self.calib, 1.)
        self.assertTrue(scene["valid"], reason)
        self.assertEqual(scene["obstacles"], [])

        # A bright roof with a solid dark chassis is still detected.
        cv2.rectangle(self.image, (342, 582), (395, 634), (215, 215, 215), -1)
        cv2.rectangle(self.image, (351, 594), (381, 625), (28, 28, 28), -1)
        scene, _, reason = observe(self.image, self.calib, 1.)
        self.assertTrue(scene["valid"], reason)
        self.assertEqual(len(obstacles_near_car(scene)), 1)

    def test_small_specular_dot_on_floor_is_ignored(self):
        cv2.rectangle(self.image, (600, 240), (627, 267), (255, 255, 255), -1)
        scene, _, reason = observe(self.image, self.calib, 4.)
        self.assertTrue(scene["valid"], reason)
        self.assertEqual(scene["obstacles"], [])

    def test_ignores_large_white_floor_reflections_and_keeps_a_tagged_dark_robot(self):
        cv2.rectangle(self.image, (600, 560), (700, 630), (250, 251, 253), -1)
        cv2.rectangle(self.image, (340, 390), (440, 470), (255, 255, 255), -1)
        scene, _, reason = observe(self.image, self.calib, 4.)
        self.assertTrue(scene["valid"], reason)
        self.assertEqual(scene["obstacles"], [])

        cv2.rectangle(self.image, (300, 550), (425, 675), (35, 40, 45), -1)
        self.image[570:628, 326:384] = 255
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        marker = cv2.aruco.generateImageMarker(dictionary, (TAG_ID + 1) % 50, 40)
        self.image[579:619, 335:375] = marker[:, :, None]
        scene, _, reason = observe(self.image, self.calib, 4.)
        self.assertTrue(scene["valid"], reason)
        self.assertEqual(len(scene["obstacles"]), 1)
        (x, _, hx, hy), = obstacles_near_car(scene)
        self.assertLess(x, scene["robot"][0])
        self.assertGreater(min(hx, hy), .065)

    def test_filters_pale_blue_reflection_on_both_halves(self):
        pale_blue = cv2.cvtColor(np.uint8([[[114, 51, 202]]]), cv2.COLOR_HSV2BGR)[0, 0]
        self.image[570:645, 315:375] = pale_blue
        self.image[390:465, 315:375] = pale_blue
        scene, _, reason = observe(self.image, self.calib, 4.)
        self.assertTrue(scene["valid"], reason)
        self.assertEqual(scene["obstacles"], [])

    def test_filters_unclipped_glare_across_seam_with_red_block_and_shadow(self):
        # An unclipped lamp spans the seam and catches the edge of a red block.
        cv2.ellipse(self.image, (650, 510), (45, 48), 0, 0, 360, (220, 225, 228), -1)
        self.image[529:547, 649:661] = (45, 58, 60)
        self.image[535:550, 658:673] = (0, 0, 205)
        scene, _, reason = observe(self.image, self.calib, 4.)
        self.assertTrue(scene["valid"], reason)
        self.assertEqual(scene["obstacles"], [])

    def test_masks_own_chassis_edge_without_dropping_an_adjacent_robot(self):
        # A projected wheel/bottom edge protrudes beyond the roof-tag outline.
        self.image[792:865, 551:585] = (40, 45, 50)
        with (patch("run_task.OBSTACLE_OUTLINE_PAD_MM", 0),
              patch("run_task.OBSTACLE_OWN_RADIUS_MM", 0)):
            scene, _, reason = observe(self.image, self.calib, 4.)
        self.assertTrue(scene["valid"], reason)
        self.assertEqual(len(scene["obstacles"]), 1)

        scene, _, reason = observe(self.image, self.calib, 4.)
        self.assertTrue(scene["valid"], reason)
        self.assertEqual(scene["obstacles"], [])

        # A dark opponent meets the residual edge but extends well beyond it.
        self.image[802:880, 581:661] = (30, 35, 40)
        scene, _, reason = observe(self.image, self.calib, 4.)
        self.assertTrue(scene["valid"], reason)
        (x, _, hx, _), = scene["obstacles"]
        self.assertGreater(x, scene["robot"][0])
        self.assertGreater(hx, .045)

    def test_ignores_own_dark_edge_joined_to_glare_beyond_oriented_mask(self):
        cv2.rectangle(self.image, (595, 748), (631, 799), (40, 45, 50), -1)
        cv2.rectangle(self.image, (629, 745), (697, 795), (225, 225, 225), -1)
        with patch("run_task.OBSTACLE_OWN_RADIUS_MM", 0):
            scene, _, reason = observe(self.image, self.calib, 4.)
            self.assertTrue(scene["valid"], reason)
            self.assertEqual(len(scene["obstacles"]), 1)

        scene, _, reason = observe(self.image, self.calib, 4.)
        self.assertTrue(scene["valid"], reason)
        self.assertEqual(scene["obstacles"], [])

    def test_obstacles_precomputed_floor_matches_full_scan_and_preserves_silhouette_coords(self):
        """ROI 裁剪与复用蓝黄底板掩膜必须输出完全一致的障碍物位置、方向与全画布轮廓。"""
        from field_vision import HSV, _obstacles, find_seam, rectified_floor_border
        cv2.rectangle(self.image, (600, 380), (700, 460), (35, 40, 45), -1)
        view = self.calib.warp_bleed(self.image)
        hsv = cv2.cvtColor(view, cv2.COLOR_BGR2HSV)
        off = self.calib.offset
        off_i = int(round(off))
        field_hsv = hsv[off_i:off_i + self.calib.size, off_i:off_i + self.calib.size]
        blue = cv2.inRange(field_hsv, *HSV["blue"])
        yellow = cv2.inRange(field_hsv, *HSV["yellow"])
        seam = find_seam(blue, yellow) or self.calib.seam_px
        border = rectified_floor_border(field_hsv, blue, yellow)
        metres = self.calib.mm_per_px / 1000.
        centred = np.array([[metres, 0., -.6], [0., -metres, .6], [0., 0., 1.]])
        homography = centred @ (self.calib.homography() @ np.linalg.inv(self.calib.canvas_homography()))
        floor_src = np.rint(border + off)
        floor_mask = cv2.bitwise_or(blue, yellow)

        shapes_full, sil_full = [], []
        pts_full, ext_full = _obstacles(
            hsv, homography, floor_src, 0., (0., -.2, 0.),
            floor_seam_px=seam + off, shapes=shapes_full, silhouettes=sil_full,
        )
        shapes_fast, sil_fast = [], []
        pts_fast, ext_fast = _obstacles(
            hsv, homography, floor_src, 0., (0., -.2, 0.),
            floor_seam_px=seam + off, shapes=shapes_fast, silhouettes=sil_fast,
            precomputed_floor=floor_mask, precomputed_floor_offset=(off_i, off_i),
        )
        self.assertEqual(pts_fast, pts_full)
        self.assertEqual(ext_fast, ext_full)
        self.assertEqual(shapes_fast, shapes_full)
        self.assertEqual(len(sil_fast), len(sil_full))
        self.assertGreater(len(sil_full), 0)
        for full_contour, fast_contour in zip(sil_full, sil_fast):
            self.assertEqual(fast_contour.dtype, full_contour.dtype)
            self.assertTrue(np.array_equal(fast_contour, full_contour))

    def test_yellow_start_maps_to_the_same_planner_orientation(self):
        blue_start, _, _ = observe(self.image, self.calib, 4., home_side=None)
        self.assertEqual(blue_start["home_side"], "blue")
        image = cv2.rotate(self.image, cv2.ROTATE_180)
        blue = np.all(image == (230, 50, 30), axis=2)
        yellow = np.all(image == (10, 230, 240), axis=2)
        image[blue] = (10, 230, 240)
        image[yellow] = (230, 50, 30)
        yellow_start, _, reason = observe(image, self.calib, 4., home_side=None)
        self.assertTrue(yellow_start["valid"], reason)
        self.assertEqual(yellow_start["home_side"], "yellow")
        self.assertTrue(can_start(yellow_start))
        np.testing.assert_allclose(yellow_start["robot"], blue_start["robot"], atol=.003)
        self.assertAlmostEqual(yellow_start["seam_bias"], blue_start["seam_bias"], delta=.003)
        policy = SweepPolicy()
        policy.update(yellow_start)
        self.assertTrue(policy.valid)
        self.assertEqual(len(policy.pending()), 1)

    def test_side_wall_lines_rotate_with_home_side(self):
        border = np.float32([[0, 0], [952, 0], [956, 959], [12, 959]])
        with patch("run_task.rectified_floor_border", return_value=border):
            blue, _, _ = observe(self.image, self.calib, 4., home_side="blue")
            yellow, _, _ = observe(self.image, self.calib, 4., home_side="yellow")
        for (x, slope), (other_x, other_slope) in zip(blue["side_walls"], reversed(yellow["side_walls"])):
            self.assertAlmostEqual(x, -other_x)
            self.assertAlmostEqual(slope, other_slope)
        self.assertLess(blue["side_walls"][0][1], 0)

    def test_locked_yellow_ownership_persists_after_robot_crosses(self):
        scene, _, reason = observe(self.image, self.calib, 4., home_side="yellow")
        self.assertTrue(scene["valid"], reason)
        self.assertEqual(scene["home_side"], "yellow")
        self.assertGreater(scene["robot"][1], 0)
        self.assertEqual([(y < 0, own) for _, y, _, _, own in sorted(scene["blocks"], key=lambda b: b[1])],
                         [(True, True), (False, False)])

    def test_pwm_task_uses_only_port_and_layout_from_saved_calibration(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / "task_drive.json"
            with patch("run_task.DRIVE_CONFIG_PATH", path):
                self.assertEqual(DriveConfig.load(), DriveConfig("COM6", "CBDA"))
                path.write_text('{"port":"COM8","layout":"CBAD","max_wheel_counts_per_s":2500}',
                                encoding="utf-8")
                self.assertEqual(DriveConfig.load(), DriveConfig("COM8", "CBAD"))
            path.write_text('{"port":"COM8","layout":"AAAA"}', encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "轮位"):
                DriveConfig.load(path)

    def test_task_sends_policy_duty_unchanged_with_a_vision_deadline(self):
        link = self.run_with_pwm_target(short=False)
        link.stream.assert_called_once()
        self.assertEqual(link.stream.call_args.args, (67, 3, -4))
        self.assertAlmostEqual(link.stream.call_args.kwargs["valid_until"], 1.09 + MAX_AGE)

    def test_live_task_uses_the_tag_boundary_past_the_old_north_limit(self):
        robot_pose = (0., .525, math.pi / 2)
        boundary = SweepPolicy()
        boundary.update(dict(valid=True, robot=robot_pose, stamp=1.))
        policy = Mock(valid=True, phase="wall_push", reason="", route=None,
                      short_motion=True, occluded_count=0, safe=boundary.safe)
        link = self.run_with_pwm_target(short=True, policy=policy, robot_pose=robot_pose)
        self.assertGreaterEqual(link.stream.call_count, 1)

    def test_live_task_sends_the_shorter_final_wall_pulse(self):
        robot_pose = (0., .548, math.pi / 2)
        boundary = SweepPolicy()
        boundary.update(dict(valid=True, robot=robot_pose, stamp=1.))
        policy = Mock(valid=True, phase="wall_push", reason="", route=None, short_motion=True,
                      wall_pulse=True, occluded_count=0, carrying=False, safe=boundary.safe)
        link = self.run_with_pwm_target(short=True, policy=policy, robot_pose=robot_pose)
        link.stream.assert_called()
        self.assertAlmostEqual(link.stream.call_args_list[0].kwargs['valid_until'], 1.09 + .105 + .04)

    def test_edge_turn_does_not_extend_its_cutoff_when_reusing_a_frame(self):
        cutoff = 1.09 + .105
        policy = Mock(valid=True, phase="clusters_transit", reason="", route=None, short_motion=True,
                      wall_pulse=False, edge_turn_cutoff=cutoff)
        link = self.run_with_pwm_target(short=True, policy=policy)
        self.assertGreaterEqual(link.stream.call_count, 2)
        for call in link.stream.call_args_list:
            self.assertAlmostEqual(call.kwargs['valid_until'], cutoff + STREAM_SEND_MARGIN_S)

    def test_short_task_command_may_reuse_a_frame_that_is_still_fresh(self):
        """短驱动不再要求「必须是全新帧」，只要这一帧还够新就允许继续。

        旧规则要求 stamp 严格变化，但实测 `frame_age_ms` 平均 172 ms、20%
        超过 200 ms，根本做不到每 150 ms 换帧：一局 52 次
        `short drive needs new frame`，反复空等或判 HOLD 发 STOP，形成
        「停一下、动一下」的抖动（45 条 STOP / 34 次紧跟 STREAM），
        把蓝牙往返量抬高三成以上，最终断连。
        """
        link = self.run_with_pwm_target(short=True)
        # 同一帧在 250 ms 内可以继续确认，因此这条短驱动会被持续下发。
        self.assertGreaterEqual(link.stream.call_count, 2)
        for attempt in link.stream.call_args_list:
            self.assertEqual(attempt.args, (67, 3, -4))

    def test_the_frame_reuse_window_stays_stricter_than_the_hard_stale_limit(self):
        """复用窗口必须明显严于 MAX_AGE：不能把「画面过期」也放进来。"""
        self.assertLess(SHORT_REUSE_AGE_S, MAX_AGE)
        self.assertGreater(SHORT_REUSE_AGE_S, 0.)

    def test_one_missing_frame_keeps_the_task_running_on_the_last_accepted_pose(self):
        policy = Mock(valid=True, phase="wall_push", reason="", route=None, short_motion=False,
                      stage="wall")
        with patch("run_task.print"):
            link = self.run_with_pwm_target(short=False, vision_loss_s=.03, policy=policy, run_for=1.22)
        link.stop.assert_not_called()
        policy.drop_route.assert_not_called()
        self.assertTrue(all(call.args[0]["valid"] for call in policy.update.call_args_list))
        leases = [call.kwargs["valid_until"] for call in link.stream.call_args_list]
        self.assertGreaterEqual(len(leases), 3)
        self.assertAlmostEqual(leases[1], leases[0])
        self.assertGreater(leases[2], leases[1])

    def test_task_stops_when_no_fresh_pose_remains_and_can_resume_with_space(self):
        with patch("run_task.print") as report:
            link = self.run_with_pwm_target(short=False, vision_loss_s=.45)
        actions = [event for event in link.method_calls if event[0] in ("stop", "stream")]
        self.assertEqual(actions[0][0], "stream")
        self.assertEqual(actions[-1][0], "stream")
        first_pause = next(i for i, event in enumerate(actions) if event[0] == "stop" and not event.kwargs)
        self.assertTrue(all(event.kwargs["valid_until"] <= 1.09 + MAX_AGE + 1e-9
                            for event in actions[:first_pause] if event[0] == "stream"))
        messages = [event.args[0] for event in report.call_args_list]
        loss = [message for message in messages if "任务已暂停并请求停车" in message]
        self.assertEqual(len(loss), 1)
        self.assertIn("未识别到车顶 Tag", loss[0])
        # 画面恢复后既提示会自动继续，也保留手动按空格立即恢复的入口。
        self.assertTrue(any("条件恢复后自动继续" in message and "按空格立即恢复" in message
                            for message in messages))

    def test_paused_task_resumes_by_itself_once_the_frame_returns(self):
        """断帧暂停后不按空格：条件恢复并沉降后自己继续，且沿用原 90 秒计时。"""
        policy = Mock(valid=True, phase="wall_push", reason="", route=None, short_motion=False,
                      stage="clusters")
        policy.step.return_value = (67, 3, -4)
        with patch("run_task.print") as report:
            link = self.run_with_pwm_target(short=False, vision_loss_s=.45, policy=policy,
                                            auto_resume=True, vision_frame_error="ValueError: invalid video frame")
        messages = [event.args[0] for event in report.call_args_list]
        resumed = [message for message in messages if "自动恢复（第 1 次）" in message]
        self.assertEqual(len(resumed), 1)
        self.assertIn("clusters", resumed[0])
        self.assertIn("原计时继续", resumed[0])
        self.assertTrue(any("任务已暂停并请求停车" in message and "当前帧处理失败" in message
                            and "invalid video frame" in message for message in messages))
        # 自动恢复后车必须真的又发出指令，不能只是把状态标成运行。
        actions = [event for event in link.method_calls if event[0] == "stream"]
        self.assertGreaterEqual(len(actions), 2)

    def test_auto_resume_keeps_retrying_with_backoff_instead_of_stopping_permanently(self):
        """比赛全程无人干预：反复抖动恢复后不能永久停死，超过阈值后放慢退避继续自动恢复。"""
        policy = Mock(valid=True, phase="wall_push", reason="", route=None, short_motion=False,
                      stage="wall")
        policy.step.return_value = (67, 3, -4)
        with patch("run_task.print") as report:
            self.run_with_pwm_target(short=False, policy=policy, flapping=True)
        messages = [event.args[0] for event in report.call_args_list]
        resumes = [message for message in messages if "自动恢复（第" in message]
        self.assertGreater(len(resumes), AUTO_RETRIES)
        self.assertEqual([m for m in messages if "已用尽（" in m], [])

    def test_link_drop_reconnects_by_itself_and_then_resumes(self):
        """掉线后不等按 R：自动重连，重连成功后自动恢复，原 90 秒计时继续。"""
        policy = Mock(valid=True, phase="wall_push", reason="", route=None, short_motion=False,
                      stage="wall")
        policy.step.return_value = (67, 3, -4)
        dropped, fresh = (Mock(ready=True, error=None, busy=False, stream_outputs=(),
                               connect_timeout_s=8.) for _ in range(2))
        with patch("run_task.print") as report:
            self.run_with_pwm_target(short=False, policy=policy, links=(dropped, fresh),
                                     link_drop_at=2.0)
        messages = [event.args[0] for event in report.call_args_list]
        self.assertTrue(any("自动重连底盘" in message for message in messages))
        self.assertTrue(any("自动恢复（第 1 次）" in message for message in messages))
        self.assertFalse(any("按 R 继续" in message for message in messages))
        dropped.close.assert_called_once()   # 重连前先把旧链路关掉
        fresh.start.assert_called_once()     # 新链路重新握手
        self.assertTrue(any(event[0] == "stream" for event in fresh.method_calls))

    def test_pause_keeps_the_sweep_stage_instead_of_rebuilding_the_policy(self):
        """掉帧暂停只丢运动计划：阶段和失败记忆必须留着，不能重建策略。"""
        policy = Mock(valid=True, phase="wall_push", reason="", route=None, short_motion=False,
                      stage="wall")
        policy.step.return_value = (67, 3, -4)
        with patch("run_task.print"):
            self.run_with_pwm_target(short=False, vision_loss_s=.45, policy=policy)
        # 初始一次 + 首次选定己方半区一次 = 2；暂停若重建策略会变成 3。
        self.assertEqual(self.policy_cls.call_count, 2)
        self.assertEqual(policy.drop_route.call_count, 1)
        self.assertIn("wall", policy.drop_route.call_args.args[1])

    def test_state_sequence_is_logged_explicitly(self):
        """状态转移必须显式落在诊断日志里，而不是只靠布尔量推导。"""
        diag = Mock(began=1.0)
        policy = Mock(valid=True, phase="wall_push", reason="", route=None, short_motion=False,
                      stage="wall")
        policy.step.return_value = (67, 3, -4)
        self.run_with_pwm_target(short=False, vision_loss_s=.45, policy=policy, diagnostics=diag)
        states = [call.args[1] for call in diag.add.call_args_list
                  if isinstance(call.args[1], str) and call.args[1].startswith("状态 ")]
        self.assertIn("状态 ready", states)
        self.assertIn("状态 starting", states)     # 按空格后、递出指令前的中间态
        self.assertIn("状态 running", states)
        self.assertIn("状态 paused", states)

    def test_starting_state_does_not_skip_straight_to_running(self):
        """STARTING 要真的出现一次，否则等于没有这个中间态。"""
        diag = Mock(began=1.0)
        policy = Mock(valid=True, phase="wall_push", reason="", route=None, short_motion=False,
                      stage="wall")
        policy.step.return_value = (67, 3, -4)
        self.run_with_pwm_target(short=False, policy=policy, diagnostics=diag)
        states = [call.args[1] for call in diag.add.call_args_list
                  if isinstance(call.args[1], str) and call.args[1].startswith("状态 ")]
        self.assertLess(states.index("状态 starting"), states.index("状态 running"))

    def test_ninety_seconds_ends_in_finished_state_with_an_explicit_stop(self):
        """90 秒到点：进 FINISHED、主动停车并记录收尾结论，不再裸 return。"""
        diag = Mock(began=1.0)
        policy = Mock(valid=True, phase="wall_push", reason="", route=None, short_motion=False,
                      stage="wall")
        policy.step.return_value = (67, 3, -4)
        with patch("run_task.print") as report:
            link = self.run_with_pwm_target(short=False, policy=policy, diagnostics=diag,
                                            run_for=200.0)
        states = [call.args[1] for call in diag.add.call_args_list
                  if isinstance(call.args[1], str) and call.args[1].startswith("状态 ")]
        self.assertEqual(states[-1], "状态 finished")
        link.stop.assert_called()          # 显式停车，而不是只靠 close()
        messages = [event.args[0] for event in report.call_args_list]
        self.assertTrue(any("收尾 ·" in message for message in messages))

    def test_unexpected_exception_stops_the_car_before_exiting(self):
        """单帧异常不能把车留在运动状态：必须先请求停车并记下结论再抛出。"""
        policy = Mock(valid=True, phase="wall_push", reason="", route=None, short_motion=False,
                      stage="wall")
        policy.step.side_effect = RuntimeError("boom")
        link = Mock(ready=True, error=None, busy=False, stream_outputs=(), connect_timeout_s=8.)
        link.start = Mock()
        with patch("run_task.print") as report, self.assertRaises(RuntimeError):
            self.run_with_pwm_target(short=False, policy=policy, link_override=link)
        link.stop.assert_called()
        messages = [event.args[0] for event in report.call_args_list]
        self.assertTrue(any("异常退出" in message for message in messages))
        self.assertTrue(any("异常收尾" in message for message in messages))
        link.close.assert_called_once()

    def test_stop_link_reports_parked_immediately_without_waiting_for_cooldown(self):
        """90 秒收尾不能因为冷却计时白等，也不能把已确认的停车误报成超时。"""
        from run_task import stop_link
        clock = Mock(return_value=1.0)
        link = Mock(parked=True, error=None)
        self.assertEqual(stop_link(link, clock), "已确认停车")
        link.stop.assert_called_once()

    def test_stop_link_reports_timeout_and_link_error(self):
        from run_task import stop_link
        # 时钟必须能推进，否则 stop_link 的轮询不会结束。
        ticks = iter([1.0, 1.0, 2.0])
        self.assertIn("超时", stop_link(Mock(parked=False, error=None),
                                       lambda: next(ticks, 99.0), timeout_s=0.5))
        ticks = iter([1.0, 1.0, 2.0])
        broken = Mock(parked=False, error="dev disconnected")
        self.assertIn("停车回执未到", stop_link(broken, lambda: next(ticks, 99.0), timeout_s=0.5))

    def test_invalid_policy_target_holds_instead_of_ending_the_run(self):
        """策略给出越界指令时降级为 HOLD，不能冒到顶层把整局结束。"""
        policy = Mock(valid=True, phase="clusters_push", reason="", route=None,
                      short_motion=False, stage="clusters", complete=False)
        policy.step.return_value = (200, 0, 0)       # 三轴绝对值之和超过 100
        link = Mock(ready=True, error=None, busy=False, stream_outputs=(), connect_timeout_s=8.)
        link.start = Mock()
        link.stream.side_effect = ValueError("连续混控目标必须非零，三轴绝对值之和不得超过 100")
        with patch("run_task.print") as report:
            self.run_with_pwm_target(short=False, policy=policy, link_override=link,
                                     run_for=5.0)
        # 整局没有因为异常退出（否则 run_with_pwm_target 里的 assertEqual(…, 0) 会失败）。
        messages = [event.args[0] for event in report.call_args_list]
        self.assertTrue(any("指令被拒绝" in message and "不得超过 100" in message
                            for message in messages))
        self.assertTrue(any("策略指令越界" in message for message in messages))

    def test_one_jumpy_frame_does_not_pause_the_task(self):
        """单帧位姿跳变只丢一帧，不暂停：一次暂停至少 1.23 s，还可能触发蓝牙重连。"""
        policy = Mock(valid=True, phase="wall_push", reason="", route=None, short_motion=False,
                      stage="wall")
        policy.step.return_value = (67, 3, -4)
        diag = Mock(began=1.0)
        # 只在 2.0 s 处跳一帧。
        with patch("run_task.print") as report:
            link = self.run_with_pwm_target(short=False, policy=policy, diagnostics=diag,
                                            run_for=4.0, pose_jumps=(2.0,), frame_holds=(2.03, 2.06))
        states = [call.args[1] for call in diag.add.call_args_list
                  if isinstance(call.args[1], str) and call.args[1].startswith("状态 ")]
        self.assertNotIn("状态 paused", states)
        link.stop.assert_not_called()
        self.assertTrue(all(call.args[0]["robot"][1] == -.2 for call in policy.update.call_args_list))
        self.assertGreater(len([c for c in link.method_calls if c[0] == "stream"]), 5)

    def test_two_consecutive_jumpy_frames_do_pause(self):
        """连续跳帧才说明真的失稳，必须停车。"""
        policy = Mock(valid=True, phase="wall_push", reason="", route=None, short_motion=False,
                      stage="wall")
        policy.step.return_value = (67, 3, -4)
        diag = Mock(began=1.0)
        with patch("run_task.print"):
            self.run_with_pwm_target(short=False, policy=policy, diagnostics=diag,
                                     run_for=4.0, pose_jumps=(2.0, 2.03))
        states = [call.args[1] for call in diag.add.call_args_list
                  if isinstance(call.args[1], str) and call.args[1].startswith("状态 ")]
        self.assertIn("状态 paused", states)

    def test_default_match_is_timed_collection(self):
        args = build_parser().parse_args([])
        self.assertEqual((args.duration, args.start_stage), (90., 'collect'))

    def test_explicit_zero_duration_keeps_running_until_q(self):
        """调试时传 --duration 0 保留不限时运行。"""
        policy = Mock(valid=True, phase="wall_push", reason="", route=None, short_motion=False,
                      stage="wall")
        policy.step.return_value = (67, 3, -4)
        diag = Mock(began=1.0)
        with patch("run_task.print") as report:
            link = self.run_with_pwm_target(short=False, policy=policy, diagnostics=diag,
                                            run_for=200.0, duration=0.)
        states = [call.args[1] for call in diag.add.call_args_list
                  if isinstance(call.args[1], str) and call.args[1].startswith("状态 ")]
        self.assertNotIn("状态 finished", states)
        self.assertGreater(len([c for c in link.method_calls if c[0] == "stream"]), 10)
        messages = [event.args[0] for event in report.call_args_list]
        self.assertTrue(any("不限时" in message for message in messages))

    def test_standby_reports_opponent_parking(self):
        policy = Mock(valid=True, phase="standby", reason="", route=None,
                      short_motion=False, stage="standby", carrying=False)
        policy.step.return_value = (0, 0, 0)
        link = Mock(ready=True, error=None, busy=False, stream_outputs=(), connect_timeout_s=8.)
        with patch("run_task.print") as report:
            self.run_with_pwm_target(short=False, policy=policy, run_for=5.0, link_override=link)
        messages = [event.args[0] for event in report.call_args_list]
        self.assertTrue(any("已在对方半区停车待机" in message for message in messages))
        link.stream.assert_not_called()

    def test_pause_cost_is_measured_and_reported_at_the_end(self):
        """暂停次数与累计停驶时长要进日志，90 秒收尾时汇总。"""
        policy = Mock(valid=True, phase="wall_push", reason="", route=None, short_motion=False,
                      stage="wall")
        policy.step.return_value = (67, 3, -4)
        with patch("run_task.print") as report:
            self.run_with_pwm_target(short=False, vision_loss_s=.45, policy=policy,
                                     auto_resume=True, run_for=95.0)
        messages = [event.args[0] for event in report.call_args_list]
        self.assertTrue(any("本次为第 1 次暂停" in message for message in messages))
        self.assertTrue(any("本次暂停" in message and "累计暂停" in message for message in messages))
        self.assertTrue(any("90 秒到时" in message and "累计停驶" in message
                            and "%" in message for message in messages))

    def test_ninety_seconds_fires_even_while_paused_with_no_recovery(self):
        """暂停态下 90 秒到点也必须收尾，不能因为 paused 分支提前 return 而漏掉。"""
        policy = Mock(valid=True, phase="wall_push", reason="", route=None, short_motion=False,
                      stage="wall")
        policy.step.return_value = (67, 3, -4)
        with patch("run_task.print") as report:
            link = self.run_with_pwm_target(short=False, policy=policy, run_for=95.0,
                                            blind_from=89.5)
        messages = [event.args[0] for event in report.call_args_list]
        self.assertTrue(any("任务已暂停" in message for message in messages))
        self.assertTrue(any("90 秒到时" in message for message in messages))
        link.stop.assert_called()

    def test_manual_resume_also_counts_pause_time(self):
        """人工按空格恢复同样要计入累计暂停时长。"""
        policy = Mock(valid=True, phase="wall_push", reason="", route=None, short_motion=False,
                      stage="wall")
        policy.step.return_value = (67, 3, -4)
        with patch("run_task.print") as report:
            self.run_with_pwm_target(short=False, vision_loss_s=.45, policy=policy)
        messages = [event.args[0] for event in report.call_args_list]
        self.assertTrue(any("手动恢复" in message and "累计暂停" in message
                            for message in messages))

    def test_transient_stale_frame_holds_without_pausing_or_dropping_route(self):
        """视觉偶尔超过 350 ms 几毫秒（但未超 STALE_PAUSE_S）只安全等待，不暂停丢路线。"""
        policy = Mock(valid=True, phase="clusters_push", reason="", route=None,
                      short_motion=False, wall_pulse=False, stage="clusters")
        policy.step.return_value = (67, 3, -4)
        diag = Mock(began=1.0)
        # 在 1.50 s 后卡住画面 0.42 s（> 0.35 s MAX_AGE，但 < 0.85 s STALE_PAUSE_S）。
        holds = tuple(round(1.50 + i * .03, 2) for i in range(14))
        with patch("run_task.print") as report:
            link = self.run_with_pwm_target(short=False, policy=policy, diagnostics=diag,
                                            run_for=2.5, frame_holds=holds)
        states = [call.args[1] for call in diag.add.call_args_list
                  if isinstance(call.args[1], str) and call.args[1].startswith("状态 ")]
        self.assertNotIn("状态 paused", states)
        policy.drop_route.assert_not_called()
        messages = [event.args[0] for event in report.call_args_list]
        self.assertFalse(any("任务已暂停并请求停车" in m for m in messages))
        self.assertGreater(link.stream.call_count, 5)

    def test_routine_short_drive_transition_does_not_insert_extra_brake_stop(self):
        """常规短驱动切换（非 wall_pulse）不再插刹车 STOP，保持运动连续流畅。"""
        policy = Mock(valid=True, phase="clusters_transit", reason="", route=None,
                      short_motion=False, wall_pulse=False, stage="clusters",
                      complete=False, carrying=False, occluded_count=0,
                      estimated_cargo_count=0, carry_reason="")
        calls = [0]

        def step(_now):
            calls[0] += 1
            policy.short_motion = calls[0] >= 2
            return (67, 0, 0)

        policy.step.side_effect = step
        link = Mock(ready=True, error=None, busy=False, stream_outputs=(), connect_timeout_s=8.)
        link.start = Mock()
        with patch("run_task.print"):
            self.run_with_pwm_target(short=False, policy=policy, link_override=link, run_for=1.25)
        link.stop.assert_not_called()
        self.assertGreaterEqual(link.stream.call_count, 3)

    def _run_prestart_script(self, script):
        """Drive `run()` through a scripted sequence of (at_time, scene_updates, key) steps."""
        clock = Mock(return_value=script[0][0])
        frame = np.zeros((32, 32, 3), np.uint8)
        base_scene = dict(valid=True, robot=(0., -.2, 0.), stamp=script[0][0],
                          home_side="blue", seam_bias=0., blocks=[], obstacles=[])
        calib = SimpleNamespace(size=32, canvas_size=32, offset=0, field_mm=1200, margin_mm=0)
        initial_scene = {**base_scene, **script[0][1]}
        vision = Mock(camera=Mock(error=None), detector=None, error=None, rejected_label=None,
                      home_side=None, display_latest=(initial_scene, frame, "vision ready"))
        policy = Mock(valid=True, phase="collect", reason="", route=None, short_motion=False,
                      wall_pulse=False, stage="collect", complete=False, carrying=False,
                      estimated_cargo_count=0, carry_reason="")
        policy.step.return_value = (0, 0, 0)
        link = Mock(ready=True, error=None, busy=False, stream_outputs=(),
                    connect_timeout_s=8., caps_from_cache=False)
        link.start = Mock()
        diag = Mock(began=script[0][0])
        step = [0]

        def read_key(_):
            step[0] += 1
            if step[0] >= len(script):
                return 27
            at_time, updates, key = script[step[0]]
            clock.return_value = at_time
            if updates is not None:
                new_scene = {**base_scene, **updates}
                label = "vision ready" if new_scene.get("valid") else updates.get("label", f"ID {TAG_ID}: no_marker")
                vision.display_latest = (new_scene, frame, label)
            return key

        with (patch("run_task.task_vision", return_value=vision),
              patch("run_task.SweepPolicy", return_value=policy),
              patch("run_task.ChassisLink", return_value=link),
              patch("run_task.time.perf_counter", clock), patch("run_task.time.sleep"),
              patch("run_task.TaskDiagnostics", return_value=diag),
              patch("run_task.show_status_title"),
              patch("run_task.print") as report,
              patch.multiple(cv2, namedWindow=Mock(), resizeWindow=Mock(), imshow=Mock(),
                             getWindowProperty=Mock(return_value=1), waitKey=Mock(side_effect=read_key),
                             destroyAllWindows=Mock())):
            self.assertEqual(run(SimpleNamespace(obstacles=True, duration=90., start_stage="collect"),
                                 calib, DriveConfig()), 0)
        states = [call.args[1] for call in diag.add.call_args_list
                  if isinstance(call.args[1], str) and call.args[1].startswith("状态 ")]
        messages = [event.args[0] for event in report.call_args_list]
        return states, messages

    def test_slow_stationary_frames_reach_ready_and_start_without_deadlock(self):
        """慢帧场景（帧间隔约 0.21 s，帧间短暂越过 0.35 s）在车静止时仍能凑齐 3 帧发车。"""
        script = [
            (1.20, {"stamp": 1.01}, -1),
            (1.38, None, -1),
            (1.41, {"stamp": 1.22}, -1),
            (1.59, None, -1),
            (1.62, {"stamp": 1.43}, -1),
            (1.65, None, ord(" ")),
            (1.68, None, 27),
        ]
        states, messages = self._run_prestart_script(script)
        self.assertIn("状态 ready", states)
        self.assertIn("状态 starting", states)
        self.assertFalse(any("发车未接受" in m for m in messages))

    def test_prestart_tag_loss_and_long_stall_reset_stable_and_block_start(self):
        """发车前真丢 Tag 或卡死 >= STALE_PAUSE_S 仍须清零稳定计数并拦截空格。"""
        tag_loss_script = [
            (1.10, {"stamp": 1.00}, -1),
            (1.20, {"stamp": 1.10}, -1),
            (1.30, {"stamp": 1.20, "valid": False, "robot": None}, -1),
            (1.40, {"stamp": 1.30}, -1),
            (1.43, None, ord(" ")),
            (1.46, None, 27),
        ]
        states_loss, msgs_loss = self._run_prestart_script(tag_loss_script)
        self.assertNotIn("状态 starting", states_loss)
        self.assertTrue(any("发车未接受" in m for m in msgs_loss))

        stall_script = [
            (1.10, {"stamp": 1.00}, -1),
            (1.20, {"stamp": 1.10}, -1),
            (2.10, None, -1),
            (2.13, {"stamp": 2.10}, -1),
            (2.16, None, ord(" ")),
            (2.19, None, 27),
        ]
        states_stall, msgs_stall = self._run_prestart_script(stall_script)
        self.assertNotIn("状态 starting", states_stall)
        self.assertTrue(any("发车未接受" in m for m in msgs_stall))

    def run_with_pwm_target(self, *, short, vision_loss_s=0., policy=None, vision_frame_error=None,
                            auto_resume=False, flapping=False, links=None, link_drop_at=None,
                            diagnostics=None, run_for=None, link_override=None, blind_from=None,
                            duration=90.0, pose_jumps=(), frame_holds=(),
                            robot_pose=(0., -.2, 0.), start_stage='opening'):
        clock = Mock(return_value=1.0)
        frame = np.zeros((32, 32, 3), np.uint8)
        scene = dict(valid=True, robot=robot_pose, stamp=clock.return_value,
                     home_side="blue", seam_bias=0., blocks=[], obstacles=[])
        calib = SimpleNamespace(size=32, canvas_size=32, offset=0, field_mm=1200, margin_mm=0)
        vision = Mock(camera=Mock(error=None), detector=None, error=None, rejected_label=None,
                      home_side=None, display_latest=(scene, frame, "valid"))
        policy = policy or Mock(valid=True, phase="wall_push", reason="", route=None, short_motion=short)
        if link_override is None:
            policy.step.return_value = (67, 3, -4)
        self.policy_cls = Mock(return_value=policy)
        link = link_override or Mock(ready=True, error=None, busy=False, stream_outputs=(),
                                     connect_timeout_s=8.)
        link.start = Mock()
        if links is not None:
            dropped, replacement = links
            dropped.start = Mock()
            dropped.dropped = False       # 只在第一次越过断线时刻时置位
            replacement.start = Mock()
            link = dropped
            replacement_link = replacement
            chassis_side_effect = [dropped, replacement]
        else:
            replacement_link = None
            chassis_side_effect = None
        if run_for is not None:
            # 只按一次空格发车，之后一直不按键，让 90 秒自然到时。
            # 每次循环 0.03 s，所以按键序列要够长（90 s 约 3000 帧）。
            keys = iter((-1, -1, ord(" ")) + (-1,) * 8000 + (27,))
        elif auto_resume:
            # 只按一次空格发车；之后掉帧、恢复都不再按键，全靠自动恢复。
            keys = iter((-1, -1, ord(" "), -1, -1) + (-1,) * 300 + (27,))
        elif link_drop_at is not None:
            # 只按一次空格发车；断线后不按 R，仍要自动重连并自动恢复。
            keys = iter((-1, -1, ord(" ")) + (-1,) * 900 + (27,))
        elif flapping:
            # 先按空格发车，之后掉帧 → 恢复 → 再掉帧循环，始终不给再按空格的机会。
            keys = iter((-1, -1, ord(" ")) + (-1,) * 900 + (27,))
        elif vision_loss_s:
            keys = iter((-1, -1, ord(" ")) + (-1,) * (round(vision_loss_s / .03) + 4) + (ord(" "), 27))
        else:
            keys = iter((-1, -1, ord(" "), -1, -1, 27) if short else (-1, -1, ord(" "), 27))

        def read_key(_):
            clock.return_value += .03
            if run_for is not None and clock.return_value > run_for:
                return 27
            if link_drop_at is not None and clock.return_value >= link_drop_at and not dropped.dropped:
                dropped.dropped = True
                dropped.error = "设备超过 2.5 s 无应答，已放弃控制"
                dropped.ready = False
            if blind_from is not None and clock.return_value >= blind_from:
                # 画面从此刻起永久失效：车停在暂停态直到 90 秒。
                vision.display_latest = ({**scene, "stamp": clock.return_value, "valid": False,
                                          "robot": None, "red_count": 2}, frame,
                                         f"ID {TAG_ID}: no_marker")
                return next(keys)
            if any(abs(clock.return_value - at) < .015 for at in frame_holds):
                return next(keys)
            if 1.11 < clock.return_value < 1.11 + vision_loss_s:
                failed_scene = {**scene, "stamp": clock.return_value, "valid": False,
                                "robot": None, "red_count": 2}
                if vision_frame_error:
                    failed_scene["vision_frame_error"] = vision_frame_error
                label = "vision frame failed" if vision_frame_error else f"ID {TAG_ID}: no_marker"
                vision.display_latest = failed_scene, frame, label
            elif flapping:
                # 1.5 s 前保持有效让车正常发车；之后按「坏 0.4 s / 好 1.0 s」循环：
                # 好帧够长能触发自动恢复（0.5 s 沉降），但撑不到 3 s 的清零门槛，
                # 于是自动恢复次数会一路累加到上限后停止。
                bad = clock.return_value > 1.5 and (clock.return_value - 1.5) % 1.4 < .4
                vision.display_latest = (
                    {**scene, "stamp": clock.return_value, "valid": not bad,
                     "robot": None if bad else (0., -.2, 0.), "red_count": 2},
                    frame, f"ID {TAG_ID}: no_marker" if bad else "valid")
            elif not short or clock.return_value < 1.11 or clock.return_value > 1.14:
                # 位姿跳变：只在这些时刻把车「瞬移」一下，模拟 tag 误识别。
                jumped = any(abs(clock.return_value - at) < .015 for at in pose_jumps)
                robot = (0., .10, 0.) if jumped else robot_pose
                vision.display_latest = ({**scene, "stamp": clock.return_value, "robot": robot},
                                         frame, "valid")
            return next(keys)

        diag = diagnostics or Mock(began=1.0)
        with (patch("run_task.task_vision", return_value=vision),
              patch("run_task.SweepPolicy", self.policy_cls),
              patch("run_task.ChassisLink", side_effect=chassis_side_effect, return_value=link) as chassis,
              patch("run_task.time.perf_counter", clock), patch("run_task.time.sleep"),
              patch("run_task.TaskDiagnostics", return_value=diag),
              patch("run_task.show_status_title"),
              patch.multiple(cv2, namedWindow=Mock(), resizeWindow=Mock(), imshow=Mock(),
                             getWindowProperty=Mock(return_value=1), waitKey=Mock(side_effect=read_key),
                             destroyAllWindows=Mock())):
            self.assertEqual(run(SimpleNamespace(obstacles=True, duration=duration, start_stage=start_stage), calib,
                                 DriveConfig()), 0)
        self.assertTrue(chassis.call_args.kwargs["require_full_pwm"])
        self.last_diagnostics = diag
        self.last_link = replacement_link or link
        self.last_link.close.assert_called_once()
        return self.last_link

    def test_encoder_calibration_corrects_roof_scale_and_layout(self):
        start = Pose(0., 0., math.pi / 2, 55.)
        end = Pose(0., .132, math.pi / 2, 55.)
        raw_signs = (-1, 1, 1, -1)
        self.assertAlmostEqual(trial_gain(0, 1, start, end, (0,) * 4,
                                         (-1200, 1200, 1200, -1200), "CBDA", raw_signs), 10.)
        left = Pose(-.132, 0., math.pi / 2, 55.)
        self.assertAlmostEqual(trial_gain(1, 1, start, left, (0,) * 4,
                                         (1440, 1440, -1440, -1440), "CBDA", raw_signs), 12.)

    def test_encoder_calibration_unwraps_turn_and_rejects_inconsistent_runs(self):
        start = Pose(0., 0., math.radians(170), 50.)
        end = Pose(0., 0., math.radians(-145), 50.)
        self.assertAlmostEqual(trial_gain(2, 1, start, end, (0,) * 4,
                                         (-4500, 4500, -4500, 4500), "ABCD", (1,) * 4), 100.)
        self.assertEqual(fit_gains(([10., 10.1, 9.9], [11., 11.1, 10.9], [15., 15.3, 14.7])),
                         (10., 11., 15.))
        with self.assertRaisesRegex(ValueError, "相差过大"):
            fit_gains(([10., 10.1, 7.], [11.], [15.]))

    def test_encoder_calibration_reports_the_failed_measurement(self):
        start = Pose(0., 0., 0., 50.)
        before = (10, 20, 30, 40)
        signs = (1, 1, -1, -1)
        normal = (1210, 1220, -1170, -1160)
        cases = (
            (Pose(.210, 0., 0., 50.), normal, "有效位移 210.0 mm 超出 90～192 mm"),
            (Pose(.120, 0., 0., 54.), normal, "tag 投影边长变化超过 3.5 mm"),
            (Pose(.120, 0., 0., 50.), before, "沿指令方向的编码器计数应为正"),
        )
        for end, after, reason in cases:
            with self.subTest(reason=reason):
                with self.assertRaisesRegex(ValueError, reason) as raised:
                    trial_gain(0, 1, start, end, before, after, "CBDA", signs)
                message = str(raised.exception)
                self.assertIn(f"tag 投影边长 50.0 → {end.side_mm:.1f} mm", message)
                self.assertIn(f"编码器原始增量 A={after[0] - before[0]:+d}", message)
                self.assertIn("轮位 CBDA（FL/FR/RL/RR）", message)


    def test_block_against_the_wall_is_not_cropped_by_the_surveyed_square(self):
        """贴墙红块的中心会因车高视差越出地面四边形，不能因此丢掉。"""
        # 场地视图 x≈6px、y≈600px 处的 20 mm 块，中心贴近左边界。
        self.image[608:624, 24:40] = (0, 0, 220)
        scene, _, reason = observe(self.image, self.calib, 4., detect_obstacles=False)
        self.assertTrue(scene["valid"], reason)
        # 场地内两块 + 贴左墙一块。
        self.assertEqual(len(scene["blocks"]), 3)
        wall = min(scene["blocks"], key=lambda block: block[0])
        self.assertGreater(wall[0], -.6)
        self.assertLess(wall[0], -.55)

    def test_canvas_keeps_the_bleed_margin_around_the_field(self):
        self.assertEqual(self.calib.canvas_size,
                         round(self.calib.size + 2 * self.calib.margin_px))
        self.assertGreater(self.calib.offset, 0.)
        view = self.calib.warp_bleed(self.image)
        self.assertEqual(view.shape[0], self.calib.canvas_size)
        scene, marked, reason = observe(self.image, self.calib, 4., detect_obstacles=False)
        self.assertTrue(scene["valid"], reason)
        # 场地左上角落在画布 (offset, offset)，覆盖层也画在画布坐标上。
        self.assertEqual(marked.shape[0], self.calib.canvas_size)
        self.assertAlmostEqual(scene["robot"][0], 0., delta=.02)


class TaskTagToleranceTest(unittest.TestCase):
    """车顶 tag 的投影边长比标称值偏大；门限过紧会让贴墙的车丢失定位。"""

    def test_side_tolerance_admits_the_observed_wall_side_scale(self):
        calib = FieldCalibration(np.float32([[0, 0], [480, 0], [480, 360], [0, 360]]),
                                 size=360, source_size=(480, 360))
        # 实测贴墙时 tag 投影边长约 +18%：58 mm 对应 50 mm 标称。
        for side_mm, expected in ((50., "ok"), (58., "ok"), (62., "side_mismatch")):
            with self.subTest(side_mm=side_mm):
                frame = np.full((360, 360), 255, np.uint8)
                dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
                marker = cv2.aruco.generateImageMarker(dictionary, TAG_ID,
                                                       round(side_mm / calib.mm_per_px))
                size = marker.shape[0]
                frame[180 - size // 2:180 - size // 2 + size,
                      180 - size // 2:180 - size // 2 + size] = marker
                _, reason = detect(frame, calib, tag_mm=50.)
                self.assertEqual(reason, expected)

    def test_canvas_offset_keeps_reported_pixels_in_field_coordinates(self):
        calib = FieldCalibration(np.float32([[20, 20], [980, 20], [980, 980], [20, 980]]),
                                 source_size=(1000, 1000))
        image = np.zeros((1000, 1000, 3), np.uint8)
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        marker = cv2.aruco.generateImageMarker(dictionary, TAG_ID, 40)
        image[470:510, 470:510] = marker[:, :, None]
        plain, reason = detect(calib.warp(image), calib)
        self.assertIsNotNone(plain, reason)
        bled, reason = detect(calib.warp_bleed(image), calib, offset=calib.offset)
        self.assertIsNotNone(bled, reason)
        np.testing.assert_allclose(plain.center_px, bled.center_px, atol=1.5)
        self.assertAlmostEqual(plain.x_mm, bled.x_mm, delta=1.)
        self.assertAlmostEqual(plain.heading_deg, bled.heading_deg, delta=.5)


class ObstacleGateTest(unittest.TestCase):
    """The calibration gate holds a candidate just long enough to tell a
    stable object from a flickering floor reflection."""

    @staticmethod
    def feed(gate, candidates, stop=.6, step=.1):
        blocking, pending = [], False
        stamp = 0.
        while stamp <= stop + 1e-9:
            blocking, pending = gate.update(round(stamp, 6), candidates(stamp))
            stamp += step
        return blocking, pending

    def test_stable_candidate_confirms_and_blocks(self):
        gate = ObstacleGate()
        blocking, pending = self.feed(gate, lambda stamp: [(-.12, -.02, .09, .04)], stop=.2)
        self.assertEqual(len(blocking), 1)
        self.assertFalse(pending)

    def test_candidate_is_pending_until_it_can_be_judged(self):
        gate = ObstacleGate()
        blocking, pending = gate.update(0., [(-.12, -.02, .09, .04)])
        self.assertEqual(blocking, [])
        self.assertTrue(pending)

    def test_blinking_but_stable_candidate_stays_blocking(self):
        # A real object can be missed for a frame; do not treat stable size and
        # position as flicker just because detection blinked.
        gate = ObstacleGate()
        blocking, pending = self.feed(
            gate, lambda stamp: [(-.12, -.02, .09, .04)] if round(stamp * 10) % 2 == 0 else [],
            stop=1.2)
        self.assertEqual(len(blocking), 1)
        self.assertFalse(pending)

    def test_position_jitter_is_rejected_as_flicker(self):
        gate = ObstacleGate()
        blocking, pending = self.feed(
            gate, lambda stamp: [(-.12 + .015 * (round(stamp * 10) % 2), -.02, .09, .04)],
            stop=1.2)
        self.assertEqual(blocking, [])
        self.assertFalse(pending)

    def test_size_jitter_is_rejected_as_flicker(self):
        gate = ObstacleGate()
        blocking, pending = self.feed(
            gate, lambda stamp: [(-.12, -.02, .09 + .04 * (round(stamp * 10) % 2), .04)],
            stop=1.2)
        self.assertEqual(blocking, [])
        self.assertFalse(pending)

    def test_candidate_that_drifts_across_the_field_stays_blocking(self):
        gate = ObstacleGate()
        blocking, _ = self.feed(
            gate, lambda stamp: [(-.20 + .04 * round(stamp * 10), .0, .06, .06)], stop=.5)
        self.assertEqual(len(blocking), 1)

    def test_confirmed_candidate_is_held_briefly_then_released(self):
        gate = ObstacleGate()
        self.feed(gate, lambda stamp: [(-.12, -.02, .09, .04)], stop=.5)
        blocking, _ = gate.update(.6, [])
        self.assertEqual(len(blocking), 1)
        blocking, _ = gate.update(1.2, [])
        self.assertEqual(blocking, [])


class PulseLeaseTest(unittest.TestCase):
    def test_expired_queued_pulse_is_not_written_and_stop_still_is(self):
        now = [1.]
        link = ChassisLink("FAKE", strict=True, clock=lambda: now[0])
        fake = FakeFirmware()
        # Drive the actual serial service directly so expiry between enqueue
        # and write is deterministic and does not depend on thread scheduling.
        link._device = fake
        link._ready = True
        link._phase = "READY"
        link._last_reply = now[0]
        self.assertTrue(link.pulse(20, 0, 0, 150, send_by=1.05))
        now[0] = 1.1
        link._service(now[0])
        self.assertFalse(any(line.startswith("MECANUM") for line in fake.sent))
        link.stop()
        link._service(now[0])
        self.assertEqual(fake.sent[-1], "STOP")


class DriveWizardTest(unittest.TestCase):
    def test_saves_matching_input_and_obstacle_overlay(self):
        source = np.full((20, 20, 3), 80, dtype=np.uint8)
        boxed = source.copy()
        cv2.rectangle(boxed, (3, 3), (12, 12), (255, 100, 0), 2)
        with TemporaryDirectory() as folder, patch("builtins.print"):
            log_dir = Path(folder) / "drive_calibration"
            save_obstacle_images({"source_image": source}, boxed, 3, log_dir)
            for label, expected in (("input", source), ("boxed", boxed)):
                path, = log_dir.glob(f"*_step03_{label}.png")
                image = cv2.imdecode(np.frombuffer(path.read_bytes(), np.uint8), cv2.IMREAD_COLOR)
                np.testing.assert_array_equal(image, expected)

    def test_checks_the_near_edge_of_an_obstacle_and_ignores_distant_wall(self):
        distant_wall = (-.12, -.56, .15, .043)
        nearby = (.44, .10, .12, .03)
        scene = {"robot": (.024, .10, 0.), "obstacles": [distant_wall, nearby]}
        self.assertEqual(obstacles_near_car(scene), [nearby])

    def test_stable_pose_tolerates_one_noisy_tag_frame(self):
        samples = [(i * .1, Pose(0., 0., 0., 50.)) for i in range(4)]
        samples.append((.4, Pose(.02, .02, 0., 50.)))
        self.assertIsNotNone(stable_pose(samples))

        samples = [(i * .1, Pose(0., 0., 0., 50.)) for i in range(3)]
        samples += [(.3, Pose(.02, 0., 0., 50.)), (.4, Pose(.03, 0., 0., 50.))]
        self.assertIsNone(stable_pose(samples))

    def test_motion_clearance_allows_return_but_blocks_outward_motion(self):
        pose = Pose(.29, 0., 0., 55.)
        self.assertTrue(motion_fits(pose, 0, -1))
        self.assertFalse(motion_fits(pose, 0, 1))
        self.assertTrue(motion_fits(pose, 1, 1))
        self.assertFalse(motion_fits(Pose(.39, 0., 0., 55.), 0, -1))

    def test_runs_all_axes_with_delayed_vision_and_coasting(self):
        self.run_drive_wizard(check_obstacles=True)

    def test_empty_field_calibration_ignores_near_car_candidates(self):
        self.run_drive_wizard(check_obstacles=False)

    def run_drive_wizard(self, *, check_obstacles):
        # A legal off-centre start leaves the first endpoint outside the
        # starting area. At 25 Hz the last five frames span only 160 ms.
        now, x, y, heading = 0., .11, 0., 0.
        dt = .04
        coast_time = .32
        limit = 5963
        expected_gains = (21.5, 25., 60.)
        wheel_counts = [0.] * 4
        target = (0, 0, 0)
        coast_target = target
        axes_moved = set()
        frames = deque(maxlen=4)
        snapshots = []
        snapshot_positions = []
        stops = []
        saw_new_candidate = False
        freeze_until = None
        image = np.zeros((8, 8, 3), dtype=np.uint8)
        camera = SimpleNamespace(error=None, start=Mock(), close=Mock())
        vision = SimpleNamespace(camera=camera, error=None, stop=Mock(), latest=None,
                                 thread=SimpleNamespace(start=Mock(), is_alive=lambda: False))

        def publish():
            nonlocal saw_new_candidate
            # A flickering near-car candidate must not block the wizard; it is
            # rejected as local floor flicker after the observation window.
            obstacle = (-.02 + .02 * (int(now * 10) % 2), -.02,
                        .09 + .02 * (int(now * 10) % 3), .04)
            obstacles = [obstacle]
            if any(target) and not saw_new_candidate:
                obstacles += [(.20, .06, .035, .035)]
                saw_new_candidate = True
            frames.append(dict(stamp=now, valid=True, robot=(1.1*x, 1.1*y, heading),
                               seam_bias=0., tag_side_mm=55., blocks=[], obstacles=obstacles))
            # Deliver the pose from three ticks ago to simulate image latency.
            if len(frames) == frames.maxlen and (freeze_until is None or now >= freeze_until):
                vision.latest = (frames[0], image, "")

        def stream(x_ticks, y_ticks, turn_ticks, *, valid_until):
            nonlocal target
            self.assertGreater(valid_until, now)
            self.assertLessEqual(valid_until, vision.latest[0]["stamp"] + .35)
            self.assertGreater(vision.latest[0]["stamp"], snapshots[-1])
            target = (x_ticks, y_ticks, turn_ticks)
            axes_moved.add(target)
            return True

        def stop():
            nonlocal target, coast_target
            coast_target = target
            target = (0, 0, 0)
            stops.append(now)

        def snapshot():
            self.assertFalse(any(target))
            if stops:
                self.assertGreaterEqual(now - stops[-1], coast_time)
            snapshots.append(now)
            snapshot_positions.append(1.1 * x)
            return tuple(round(count) for count in wheel_counts)

        def tick(_):
            nonlocal now, x, y, heading, freeze_until
            forward, left, ccw = target
            if check_obstacles and any(target) and len(stops) == 1 and freeze_until is None:
                freeze_until = now + .43
            # Model residual travel at the rate of the preceding command.
            if stops and not any(target) and now - stops[-1] < coast_time - 1e-9:
                forward, left, ccw = coast_target
            advance = dt * forward / (1000 * expected_gains[0])
            side = dt * left / (1000 * expected_gains[1])
            x += math.cos(heading) * advance - math.sin(heading) * side
            y += math.sin(heading) * advance + math.cos(heading) * side
            heading += math.radians(dt * ccw / expected_gains[2])
            wheels = (forward-left-ccw, forward+left+ccw, forward+left-ccw, forward-left+ccw)
            for index, ticks in enumerate(wheels):
                wheel_counts[index] += dt * ticks
            now += dt
            self.assertLess(now, 150, "标定流程没有结束")
            publish()

        link = SimpleNamespace(error=None, ready=True, speed_info=(limit, (1,) * 4), start=Mock(),
                               close=Mock(), stream=stream, stop=stop, encoder_snapshot=snapshot)
        publish()
        with patch("calibrate_drive.time", SimpleNamespace(monotonic=lambda: now, sleep=tick)), \
                patch("calibrate_drive.cv2", Mock(waitKey=lambda _: 32, getWindowProperty=lambda *_: 1.)), \
                patch("builtins.print"), patch("calibrate_drive.show_status_title"):
            gains, cap, _ = measure_drive(vision, link, "ABCD", .35, .10, check_obstacles=check_obstacles)
        self.assertEqual(cap, limit)
        self.assertLess(snapshot_positions[0], .24)
        self.assertGreater(snapshot_positions[1], .24)
        np.testing.assert_allclose(gains[:2], expected_gains[:2], rtol=.004)
        # The stable-pose median can include a frame from the end of the coast.
        self.assertAlmostEqual(gains[2], expected_gains[2], delta=1.5)
        self.assertEqual(axes_moved, {(1987, 0, 0), (-1987, 0, 0), (0, 1987, 0),
                                      (0, -1987, 0), (0, 0, 1987), (0, 0, -1987)})
        self.assertTrue(saw_new_candidate)
        # Only the first case exercises an obstacle pause and a frozen-frame pause.
        self.assertEqual(len(stops), 20 if check_obstacles else 18)
        link.close.assert_called_once()


class ObstacleSwitchTest(unittest.TestCase):
    def test_obstacle_flags_leave_the_switch_as_default(self):
        parser = build_parser()
        self.assertIsNone(parser.parse_args([]).obstacles)
        self.assertTrue(parser.parse_args(["--obstacles"]).obstacles)
        self.assertFalse(parser.parse_args(["--no-obstacles"]).obstacles)


class FieldPixelTest(unittest.TestCase):
    """策略坐标到预览像素：两个起跑方向都要落在画布内且方向正确。"""

    ORIGIN, SCALE = 60, 500.0

    def scene(self, home_side, seam_bias=0.):
        return {"home_side": home_side, "seam_bias": seam_bias}

    def test_every_field_corner_stays_on_the_canvas_in_both_directions(self):
        for side in ("blue", "yellow"):
            data = self.scene(side)
            for x in (-.6, 0., .6):
                for y in (-.6, 0., .6):
                    px, py = field_to_display((x, y), data, self.ORIGIN, self.SCALE)
                    with self.subTest(side=side, x=x, y=y):
                        self.assertTrue(60 <= px <= 660, px)
                        self.assertTrue(60 <= py <= 660, py)

    def test_own_half_sits_below_the_seam_for_blue_and_above_it_for_yellow(self):
        inside = field_to_display((0., -.3), self.scene("blue"), self.ORIGIN, self.SCALE)
        opposite = field_to_display((0., .3), self.scene("blue"), self.ORIGIN, self.SCALE)
        self.assertGreater(inside[1], 360)          # 蓝区起跑：己方在下
        self.assertLess(opposite[1], 360)
        inside = field_to_display((0., -.3), self.scene("yellow"), self.ORIGIN, self.SCALE)
        opposite = field_to_display((0., .3), self.scene("yellow"), self.ORIGIN, self.SCALE)
        self.assertLess(inside[1], 360)             # 黄区起跑：己方在上
        self.assertGreater(opposite[1], 360)

    def test_yellow_is_mirrored_in_x_but_not_shifted_off_canvas(self):
        blue = field_to_display((.3, 0.), self.scene("blue"), self.ORIGIN, self.SCALE)
        yellow = field_to_display((.3, 0.), self.scene("yellow"), self.ORIGIN, self.SCALE)
        self.assertEqual(blue[0] + yellow[0], 2 * (self.ORIGIN + .6 * self.SCALE))
        self.assertEqual(blue[1], yellow[1])

    def test_seam_bias_shifts_both_directions_consistently(self):
        for side in ("blue", "yellow"):
            base = field_to_display((0., 0.), self.scene(side), self.ORIGIN, self.SCALE)
            shifted = field_to_display((0., 0.), self.scene(side, -.02), self.ORIGIN, self.SCALE)
            with self.subTest(side=side):
                # 同一个物理分界线偏移，两个方向在画布上都朝同一侧移动。
                self.assertEqual(abs(shifted[1] - base[1]), round(.02 * self.SCALE))


class SmoothPathTest(unittest.TestCase):
    """路线画成圆角：拐角用二次贝塞尔，且必须落在折线通道内。"""

    def test_corner_arc_stays_inside_the_corner_triangle(self):
        points = [(100, 100), (160, 100), (160, 40)]
        chunks = smooth_path(points, radius=40, samples=6)
        self.assertEqual([k for _, k in chunks], [0, 1, 1])
        arc = chunks[1][0]
        self.assertEqual(len(arc), 6)
        # 半径被 45% 段长夹住：切点在 (133,100) 和 (160,73)。
        for x, y in arc:
            self.assertTrue(133 - 1e-6 <= x <= 160 + 1e-6, (x, y))
            self.assertTrue(73 - 1e-6 <= y <= 100 + 1e-6, (x, y))

    def test_straight_path_keeps_its_two_points_per_segment(self):
        chunks = smooth_path([(0, 0), (50, 0), (100, 0)], radius=40)
        self.assertEqual(len(chunks), 2)
        self.assertEqual(chunks[0][0], [(0, 0), (50, 0)])
        self.assertEqual(chunks[1][0], [(50, 0), (100, 0)])

    def test_short_segments_clamp_the_corner_radius(self):
        _chunk, _index = smooth_path([(0, 0), (10, 0), (10, 10)], radius=40)[0]
        self.assertAlmostEqual(_chunk[1][0], 5.5)      # 45% × 10 px
        self.assertAlmostEqual(_chunk[1][1], 0.)

    def test_repeated_point_and_degenerate_inputs_do_not_raise(self):
        chunks = smooth_path([(0, 0), (0, 0), (50, 0)], radius=40)
        self.assertEqual(len(chunks), 2)
        self.assertEqual(smooth_path([(0, 0)]), [])
        self.assertEqual(smooth_path([(0, 0), (9, 9)]), [([(0, 0), (9, 9)], 0)])

    def test_arrow_head_and_dashed_line_are_no_ops_on_zero_length_input(self):
        image = np.zeros((40, 40, 3), np.uint8)
        arrow_head(image, (20, 20), (20, 20), (255, 255, 255))
        dashed_line(image, (20, 20), (20, 20), (255, 255, 255))
        self.assertFalse(np.count_nonzero(image))


class RecorderTest(unittest.TestCase):
    """--record 只写文件，不改决策、不额外取流。"""

    def test_disabled_by_default(self):
        self.assertIsNone(make_recorder(None))

    def test_writes_throttled_frames_and_an_index(self):
        import tempfile
        with tempfile.TemporaryDirectory() as tmp:
            record = make_recorder(Path(tmp))
            frame = Mock()
            policy = SimpleNamespace(stage="clusters", phase="clusters_push", route=None,
                                     carrying=True, carry_count=2, pose=(0., -.2, 0.),
                                     blocks=[], leg_index=0)
            with patch.object(cv2, "imwrite", return_value=True) as write:
                for tick in range(10):            # 10 帧 × 0.1 s = 1 s
                    record(tick * .1, frame, {}, policy, "ok", " | WAIT: x")
                record.close()
            # 0.4 s 一帧 → 1 s 里最多 3 张，不会每帧都写。
            self.assertLessEqual(write.call_count, 3)
            self.assertGreaterEqual(write.call_count, 2)
            index = json.loads((Path(tmp) / "index.json").read_text(encoding="utf-8"))
            self.assertEqual(len(index), write.call_count)
            self.assertEqual(index[0]["stage"], "clusters")
            self.assertTrue(index[0]["carrying"])
            self.assertEqual(index[0]["carry_count"], 2)

    def test_a_write_failure_does_not_break_the_task(self):
        import tempfile
        with tempfile.TemporaryDirectory() as tmp:
            record = make_recorder(Path(tmp))
            policy = SimpleNamespace(stage="wall", phase="wall_push", route=None,
                                     carrying=False, carry_count=0, pose=(0., 0., 0.),
                                     blocks=[], leg_index=0)
            with patch.object(cv2, "imwrite", side_effect=cv2.error("boom")):
                record(0., Mock(), {}, policy, "ok", "")   # 不该抛
            record.close()

    def test_frame_cap_is_enforced(self):
        import tempfile
        with tempfile.TemporaryDirectory() as tmp:
            record = make_recorder(Path(tmp))
            policy = SimpleNamespace(stage="wall", phase="", route=None, carrying=False,
                                     carry_count=0, pose=(0., 0., 0.), blocks=[], leg_index=0)
            with patch.object(cv2, "imwrite", return_value=True) as write:
                for tick in range(RECORD_MAX_FRAMES + 50):
                    record(tick * .5, Mock(), {}, policy, "ok", "")
                record.close()
            self.assertEqual(write.call_count, RECORD_MAX_FRAMES)

    def test_recorder_handles_unicode_paths_and_does_not_burn_cap_on_write_failure(self):
        import tempfile
        with tempfile.TemporaryDirectory() as tmp:
            unicode_dir = Path(tmp) / "中文录帧目录"
            record = make_recorder(unicode_dir)
            frame = np.zeros((16, 16, 3), np.uint8)
            policy = SimpleNamespace(stage="wall", phase="wall_push", route=None,
                                     carrying=False, carry_count=0, pose=(0., 0., 0.),
                                     blocks=[], leg_index=0)
            record(0.0, frame, {}, policy, "ok", "")
            record.close()
            self.assertTrue((unicode_dir / "00001.jpg").is_file())
            index = json.loads((unicode_dir / "index.json").read_text(encoding="utf-8"))
            self.assertEqual(len(index), 1)

            cap_dir = Path(tmp) / "ascii_cap"
            record = make_recorder(cap_dir)
            with patch.object(cv2, "imwrite", side_effect=[False, True]):
                record(0.0, frame, {}, policy, "ok", "")
                record(0.5, frame, {}, policy, "ok", "")
            record.close()
            index = json.loads((cap_dir / "index.json").read_text(encoding="utf-8"))
            self.assertEqual(len(index), 1)
            self.assertEqual(index[0]["frame"], "00001.jpg")

    def test_pair_corners_returns_non_self_intersecting_convex_quad(self):
        from field_vision import _pair_corners

        corners = np.float32([[10, 10], [110, 10], [110, 110], [10, 110]])
        paired = _pair_corners(corners, np.float32([1., 0.]), np.float32([0., -1.]))
        self.assertIsNotNone(paired)
        src, _ = paired
        mask = np.zeros((120, 120), np.uint8)
        cv2.fillConvexPoly(mask, np.int32(src), 255)
        # 100x100 正方形（含边约 10201 px）；若为领结自交序会只填约一半（~5100 px）。
        self.assertGreater(int(np.count_nonzero(mask)), 9500)


class WindowTitleTest(unittest.TestCase):
    def test_chassis_wait_label_distinguishes_port_protocol_and_no_reply(self):
        for problem, expected in (
            ("握手卡在 CAPS（最后回包：CHASSIS_STREAM LEASE_MS=150）", "handshake CAPS"),
            ("could not open port 'COM6': PermissionError", "serial port open failed"),
            ("设备超过 4.0 s 无应答", "chassis no reply"),
            ("ERROR select MODE before control", "chassis mode lost"),
            ("FAULT no_feedback", "chassis fault"),
        ):
            with self.subTest(problem=problem):
                self.assertEqual(chassis_wait_label("COM6", problem), f"WAIT: COM6 {expected}")

    def test_port_candidates_puts_the_configured_port_first_and_others_after(self):
        with patch("run_task.bluetooth_ports", return_value=["COM7", "COM6"]):
            self.assertEqual(port_candidates("COM6"), ["COM6", "COM7"])
            self.assertEqual(port_candidates("com6"), ["COM6", "COM7"])
        # 列不出蓝牙端口时也不能丢配置端口，否则等于不能连。
        with patch("run_task.bluetooth_ports", return_value=[]):
            self.assertEqual(port_candidates("COM6"), ["COM6"])
        with patch("run_task.bluetooth_ports", side_effect=OSError("no serial")):
            self.assertEqual(port_candidates("COM6"), ["COM6"])

    """窗口标题只放英文短状态，不再塞整句中文提示。"""

    def test_running_title_is_short_and_english(self):
        policy = Mock(carrying=True, phase='clusters_transit')
        title = window_title(True, TaskState.RUNNING, policy=policy)
        self.assertEqual(title, "Push Block Robot | RUN | carrying | clusters_transit")
        self.assertLess(len(title), 60)
        self.assertTrue(all(ord(char) < 128 for char in title))   # 全 ASCII

    def test_carrying_only_appears_while_carrying(self):
        empty = window_title(True, TaskState.RUNNING, policy=Mock(carrying=False, phase='wall_push'))
        self.assertNotIn("carrying", empty)
        self.assertIn("wall_push", empty)

    def test_each_task_state_has_its_own_one_word_status(self):
        expected = {TaskState.READY: "ready", TaskState.PAUSED: "paused",
                    TaskState.WAITING: "waiting", TaskState.STARTING: "starting",
                    TaskState.FINISHED: "finished"}
        for state, word in expected.items():
            with self.subTest(state=state):
                self.assertTrue(window_title(True, state).endswith(word))
        # 暂停标志优先于运行态，避免标题还写着在跑。
        self.assertTrue(window_title(True, TaskState.RUNNING, paused=True).endswith("paused"))

    def test_preview_and_run_are_distinguishable(self):
        self.assertIn("RUN", window_title(True, TaskState.READY))
        self.assertIn("PREVIEW", window_title(None, TaskState.READY))

    def test_title_never_contains_the_long_chinese_notice(self):
        """回归：以前把整句中文提示当标题，Windows 标题栏显示不下也读不出重点。"""
        policy = Mock(carrying=True, phase='clusters_transit')
        title = window_title(True, TaskState.RUNNING, policy=policy)
        for banned in ("自主任务", "车底储存腔", "留在", "重试"):
            self.assertNotIn(banned, title)


class RouteOverlayTest(unittest.TestCase):
    """预览窗的全局/局部路线：画在当前一段、剩余段和本帧预测落点上。"""

    @staticmethod
    def to_pixel(point):
        x, y = point
        return (round(100 + 100 * x), round(100 - 100 * y))

    @staticmethod
    def route(*specs):
        return Route(legs=tuple(Leg(point, 0., mode) for point, mode in specs),
                     key=('k',), wall=0, focus=(), count=1.)

    def test_draws_the_current_leg_and_the_remaining_legs(self):
        image = np.zeros((200, 200, 3), np.uint8)
        route = self.route(((-.3, .1), 'transit'), ((-.3, .4), 'turn'), ((-.6, .4), 'push'))
        draw_route(image, route, 0, (0., 0., 0.), self.to_pixel)
        self.assertTrue(np.count_nonzero(image))
        push = np.array(ROUTE_COLORS['push'])
        self.assertTrue(np.any(np.all(image == push, axis=-1)))
        transit = np.array(ROUTE_COLORS['transit'])
        self.assertTrue(np.any(np.all(image == transit, axis=-1)))

    def test_the_local_leg_is_thicker_than_the_rest_of_the_route(self):
        image = np.zeros((200, 200, 3), np.uint8)
        route = self.route(((-.3, 0.), 'transit'), ((-.6, 0.), 'transit'))
        draw_route(image, route, 0, (0., 0., 0.), self.to_pixel)
        # 两段都沿 x 轴：当前一段 3 px 并带箭头，剩余段 1 px。
        near = np.count_nonzero(image[95:106, 72:98])
        far = np.count_nonzero(image[95:106, 42:68])
        self.assertGreater(near, far)

    def test_predicted_landing_point_is_marked(self):
        image = np.zeros((200, 200, 3), np.uint8)
        route = self.route(((.4, 0.), 'transit'),)
        draw_route(image, route, 0, (0., 0., 0.), self.to_pixel, horizon=(.15, .1, .2))
        ghost = np.array([90, 255, 90])
        self.assertTrue(np.any(np.all(image == ghost, axis=-1)))

    def test_leg_index_past_the_end_and_empty_routes_do_not_raise(self):
        image = np.zeros((200, 200, 3), np.uint8)
        route = self.route(((.2, .2), 'push'),)
        draw_route(image, route, 99, (0., 0., 0.), self.to_pixel)
        self.assertTrue(np.count_nonzero(image))
        blank = np.zeros((200, 200, 3), np.uint8)
        self.assertIs(draw_route(blank, None, 0, (0., 0., 0.), self.to_pixel), blank)
        self.assertFalse(np.count_nonzero(blank))

    def test_a_zero_length_leg_is_drawn_as_a_marker_only(self):
        image = np.zeros((200, 200, 3), np.uint8)
        route = self.route(((0., 0.), 'push'),)
        draw_route(image, route, 0, (0., 0., 0.), self.to_pixel, horizon=(0., 0., 0.))
        self.assertTrue(np.count_nonzero(image))


class MotionDeadlineTest(unittest.TestCase):
    """运动指令的有效期必须够续期接力，否则每一帧都会「STREAM → STOP」。

    实机 2026-12-01 10:12 那局：画面送达时已经过了 150–250 ms，按
    「最新画面 + MAX_AGE(350 ms)」算出来的租期只剩 60–135 ms；续期 75 ms 才排
    一次，租期守卫在 30–50 ms 后就发 STOP。400 条串口记录里 104 条 STREAM、
    36 次守卫 STOP，固件每次停车还要回 `STOPPED` + 四条 `ENC`。
    """

    def test_a_normal_command_covers_at_least_one_renewal_cycle(self):
        # 画面已经 250 ms 旧：按 MAX_AGE 只剩 100 ms，必须补到 MIN_STREAM_SPAN_S。
        scene = {"stamp": 1.0}
        self.assertAlmostEqual(motion_deadline(scene, 1.25, 0., 90.),
                               1.25 + MIN_STREAM_SPAN_S, places=6)

    def test_a_fresh_frame_still_uses_the_policy_validity_window(self):
        scene = {"stamp": 1.0}
        self.assertAlmostEqual(motion_deadline(scene, 1.0, 0., 90.), 1.0 + MAX_AGE, places=6)

    def test_short_drives_keep_the_short_lease(self):
        scene = {"stamp": 1.0}
        self.assertAlmostEqual(motion_deadline(scene, 1.25, 0., 90., short=True),
                               1.25 + SHORT_LEASE_S + STREAM_SEND_MARGIN_S, places=6)

    def test_retrying_a_turn_pulse_does_not_extend_its_original_cutoff(self):
        scene = {"stamp": 1.0}
        for now in (1.16, 1.20):
            self.assertAlmostEqual(motion_deadline(scene, now, 0., 90., short=True, wall_pulse=True,
                                                   turn_cutoff=1.26), 1.26 + STREAM_SEND_MARGIN_S)

    def test_the_match_clock_still_bounds_every_command(self):
        scene = {"stamp": 1.0}
        self.assertAlmostEqual(motion_deadline(scene, 1.25, 0., 1.4), 1.4, places=6)


class StreamCadenceTest(unittest.TestCase):
    """实机帧率下的驱动节奏：目标不变时不能每帧都 STOP。

    用一个假固件按 5 ms 一步跑串口线程，复现实机节奏（一帧 110 ms、画面送达时
    已过 170 ms）。修复前每帧都会在 30–50 ms 后被租期守卫停下，修复后靠续期接力。
    """

    def setUp(self):
        self.now = 1.0
        self.sent = []
        self.pending = []
        self.peer = FakeFirmware()
        self.link = ChassisLink("FAKE", clock=lambda: self.now, strict=True,
                                require_full_pwm=True, stream_pipeline=True,
                                renew_stream=True)
        self.link._device = self.peer
        self.link._phase = "CAPS"
        for line in (STREAM_CAPS, FULL_PWM_STREAM_CAPS, CHASSIS_CAPS,
                     "LAYOUT CONFIGURED=1 ORDER=ADBC SIGNS=1,1,1,1 TYPE=X", "STOPPED ALL"):
            self.link._handle_line(line, self.now)
        real = self.link._write_line

        def write(device, command):
            self.sent.append(command)
            real(device, command)
            if command.startswith("MECANUM_STREAM"):
                self.pending.append("STREAM_OK")
            elif command == "STOP":
                self.pending.append("STOPPED command")

        self.link._write_line = write

    def tick(self, until):
        while self.now < until - 1e-9:
            self.now = min(self.now + .005, until)
            self.link._service(self.now)
            while self.pending:
                self.link._handle_line(self.pending.pop(0), self.now)

    def frame(self, at, *, age=.17):
        self.now = at
        deadline = motion_deadline({"stamp": at - age}, at, 0., 90.)
        self.assertTrue(self.link.stream(5, 65, 0, valid_until=deadline))
        self.link._service(at)
        while self.pending:
            self.link._handle_line(self.pending.pop(0), at)

    def test_a_steady_frame_rate_renews_instead_of_stopping_every_frame(self):
        for index in range(8):
            at = 1.0 + index * .11
            self.frame(at)
            self.tick(at + .11)
        self.assertEqual(self.sent.count("STOP"), 0, self.sent[:12])
        self.assertGreaterEqual(sum(s.startswith("MECANUM_STREAM") for s in self.sent), 8)

    def test_a_missing_frame_still_stops_within_the_lease(self):
        self.frame(1.0)
        self.tick(1.0 + MAX_AGE + .2)
        self.assertEqual(self.sent[-1], "STOP")

    def test_a_short_drive_keeps_its_shorter_lease(self):
        self.now = 1.0
        deadline = motion_deadline({"stamp": .97}, 1.0, 0., 90., short=True)
        self.assertTrue(self.link.stream(5, 65, 0, valid_until=deadline))
        self.link._service(1.0)
        lease = int(self.sent[-1].split()[-1])
        self.assertLessEqual(lease, SHORT_LEASE_S * 1000)


class WheelSlipDiagnosticsTest(unittest.TestCase):
    """轮速观测必须真的进诊断日志，且不能改变控制行为。

    比赛用开环 PWM，主机原本完全看不到轮子实际转没转。固件现在在开环下也测速，
    主机把「刚下发的四轮占空比」和「实测轮速」对照，就能发现空转/被顶住。
    这一步**只做诊断**：不能因为轮速异常就改指令或停车。
    """

    def test_slip_states_reach_the_diagnostics_detail(self):
        from run_task import run as run_task_run      # noqa: F401 - 只为确认可导入
        monitor = SlipMonitor()
        for _ in range(6):
            monitor.update((68, 68, 68, 68), (5000, 5000, 5000, 5000), now=1.0)
        note = monitor.describe(monitor.update((68, 68, 68, 68), (9000, 5000, 5000, 5000)))
        self.assertIn("A", note)
        self.assertIn("空转", note)

    def test_a_normal_reading_produces_no_notice(self):
        monitor = SlipMonitor()
        for _ in range(6):
            status = monitor.update((68, 68, 68, 68), (5000, 5000, 5000, 5000))
        self.assertEqual(monitor.describe(status), "")

    def test_cbda_layout_aligns_mixed_duties_with_firmware_channel_speeds(self):
        # forward=80, ccw=15 -> 逻辑轮 (FL=65, FR=95, RL=65, RR=95)，
        # 映射到 CBDA 通道为 (A=95, B=95, C=65, D=65)，与固件 TLM 顺序一致。
        monitor = SlipMonitor()
        duties = channel_pwm(80, 0, 15, "CBDA 1 1 1 1")
        for _ in range(6):
            status = monitor.update(duties, (5600, 5600, 3200, 3200), now=1.0)
        self.assertEqual(monitor.describe(status), "")
        # 当通道 C（左前，65%）被顶住掉速时，应准确报 C 而不是 A。
        note = monitor.describe(monitor.update(duties, (5600, 5600, 400, 3200), now=2.0))
        self.assertIn("C被顶住", note)
        self.assertNotIn("A", note)


class RunTaskAuditFixesTest(unittest.TestCase):
    def test_pose_changed_too_fast_allows_real_turn_rate_and_rejects_large_jump(self):
        prev = {"stamp": 1.0, "robot": (0., 0., 0.)}
        self.assertFalse(pose_changed_too_fast({"stamp": 1.20, "robot": (0., 0., .56)}, prev))
        self.assertFalse(pose_changed_too_fast({"stamp": 1.20, "robot": (0., 0., .65)}, prev))
        self.assertTrue(pose_changed_too_fast({"stamp": 1.20, "robot": (0., 0., 1.57)}, prev))

    def test_chassis_rearming_skips_policy_step_and_stop(self):
        clock = Mock(return_value=1.0)
        frame = np.zeros((32, 32, 3), np.uint8)
        scene = dict(valid=True, robot=(0., -.2, 0.), stamp=1.0, home_side="blue",
                     seam_bias=0., blocks=[], obstacles=[])
        calib = SimpleNamespace(size=32, canvas_size=32, offset=0, field_mm=1200, margin_mm=0)
        vision = Mock(camera=Mock(error=None), detector=None, error=None, rejected_label=None,
                      home_side=None, display_latest=(scene, frame, "valid"))
        step_times = []
        policy = Mock(valid=True, phase="wall_push", reason="", route=None, short_motion=False,
                      wall_pulse=False, stage="wall", complete=False, carrying=False,
                      occluded_count=0, estimated_cargo_count=0, carry_reason="")
        policy.step.side_effect = lambda now: step_times.append(now) or (67, 3, -4)
        link = Mock(ready=True, error=None, busy=False, rearming=False, stream_outputs=(),
                    connect_timeout_s=8.)
        link.start = Mock()
        keys = iter((-1, -1, ord(" ")) + (-1,) * 40 + (27,))

        def read_key(_):
            clock.return_value += .03
            link.rearming = 1.40 <= clock.return_value < 1.65
            vision.display_latest = ({**scene, "stamp": clock.return_value}, frame, "valid")
            return next(keys)

        with (patch("run_task.task_vision", return_value=vision),
              patch("run_task.SweepPolicy", return_value=policy),
              patch("run_task.ChassisLink", return_value=link),
              patch("run_task.time.perf_counter", clock), patch("run_task.time.sleep"),
              patch("run_task.TaskDiagnostics", return_value=Mock(began=1.0)),
              patch("run_task.show_status_title"),
              patch("run_task.print"),
              patch.multiple(cv2, namedWindow=Mock(), resizeWindow=Mock(), imshow=Mock(),
                             getWindowProperty=Mock(return_value=1), waitKey=Mock(side_effect=read_key),
                             destroyAllWindows=Mock())):
            self.assertEqual(run(SimpleNamespace(obstacles=True, duration=90., start_stage="clusters"),
                                 calib, DriveConfig()), 0)

        link.stop.assert_not_called()
        self.assertFalse(any(1.40 <= t < 1.65 for t in step_times), step_times)
        self.assertGreaterEqual(link.stream.call_count, 5)

    def test_link_drop_keeps_auto_reconnecting_past_auto_retries(self):
        clock = Mock(return_value=1.0)
        frame = np.zeros((32, 32, 3), np.uint8)
        scene = dict(valid=True, robot=(0., -.2, 0.), stamp=1.0, home_side="blue",
                     seam_bias=0., blocks=[], obstacles=[])
        calib = SimpleNamespace(size=32, canvas_size=32, offset=0, field_mm=1200, margin_mm=0)
        vision = Mock(camera=Mock(error=None), detector=None, error=None, rejected_label=None,
                      home_side=None, display_latest=(scene, frame, "valid"))
        policy = Mock(valid=True, phase="wall_push", reason="", route=None, short_motion=False,
                      wall_pulse=False, stage="wall", complete=False, carrying=False,
                      occluded_count=0, estimated_cargo_count=0, carry_reason="")
        policy.step.return_value = (67, 3, -4)

        total_failures = AUTO_RETRIES + 2
        links = []
        for idx in range(total_failures + 1):
            item = Mock(port="COM6", ready=(idx == 0 or idx == total_failures), error=None, busy=False,
                        rearming=False, stream_outputs=(), connect_timeout_s=1.0)
            item.start = Mock()
            links.append(item)

        def fail_or_succeed(link_obj, now):
            idx = links.index(link_obj)
            if 0 < idx < total_failures and link_obj.error is None:
                link_obj.error = "设备超过 2.5 s 无应答，已放弃控制"

        created = []

        def make_chassis(*_args, **_kwargs):
            obj = links[len(created)]
            created.append(obj)
            return obj

        keys = iter((-1, -1, ord(" ")) + (-1,) * 2000 + (27,))

        def read_key(_):
            clock.return_value += .05
            if clock.return_value >= 1.5 and links[0].error is None:
                links[0].error = "设备超过 2.5 s 无应答，已放弃控制"
                links[0].ready = False
            if created:
                fail_or_succeed(created[-1], clock.return_value)
            vision.display_latest = ({**scene, "stamp": clock.return_value}, frame, "valid")
            return next(keys)

        with (patch("run_task.task_vision", return_value=vision),
              patch("run_task.SweepPolicy", return_value=policy),
              patch("run_task.ChassisLink", side_effect=make_chassis),
              patch("run_task.time.perf_counter", clock), patch("run_task.time.sleep"),
              patch("run_task.TaskDiagnostics", return_value=Mock(began=1.0)),
              patch("run_task.show_status_title"),
              patch("run_task.print") as report,
              patch.multiple(cv2, namedWindow=Mock(), resizeWindow=Mock(), imshow=Mock(),
                             getWindowProperty=Mock(return_value=1), waitKey=Mock(side_effect=read_key),
                             destroyAllWindows=Mock())):
            self.assertEqual(run(SimpleNamespace(obstacles=True, duration=90., start_stage="clusters"),
                                 calib, DriveConfig()), 0)

        messages = [event.args[0] for event in report.call_args_list]
        self.assertEqual(len(created), total_failures + 1)
        self.assertTrue(any(f"自动重连底盘 COM6（第 {total_failures} 次）" in m for m in messages))
        self.assertFalse(any("已用尽" in m for m in messages))
        self.assertGreaterEqual(links[-1].stream.call_count, 1)


if __name__ == "__main__":
    unittest.main()
