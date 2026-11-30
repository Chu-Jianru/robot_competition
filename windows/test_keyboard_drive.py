"""Offline keyboard control and STOP checks without a window or serial device."""

import sys
import unittest
from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock, call, patch

from chassis_link import CHASSIS_CAPS, MANUAL_CAPS, ChassisError, ChassisLink
from keyboard_drive import (AUTO_RETRIES, AUTO_RETRY_S, control_window, log_drop, main,
                            open_view, port_hint)
from test_chassis_link import FakeFirmware


class KeyboardDriveTest(unittest.TestCase):
    def setUp(self):
        self.root = Mock()
        self.handlers = {}
        self.root.bind.side_effect = self.handlers.__setitem__
        self.root.after.return_value = "timer"
        self.tk = SimpleNamespace(Tk=lambda: self.root, ttk=Mock(), StringVar=Mock())
        self.link = Mock(spec=ChassisLink, port="COM6", supports_manual=True, manual_active=True,
                         ready=True, error=None)
        self.now = 1.0

    def play(self, keys, *, camera_args=None, reconnect=None):
        def run_loop():
            self.root.after.call_args.args[1]()
            keys()

        self.root.mainloop.side_effect = run_loop
        with (patch.dict(sys.modules, {"tkinter": self.tk}),
              patch("keyboard_drive.time.monotonic", side_effect=lambda: self.now)):
            control_window(self.link, camera_args=camera_args, reconnect=reconnect)

    def press(self, key):
        self.handlers["<KeyPress>"](SimpleNamespace(keysym=key))

    def release(self, key):
        self.handlers["<KeyRelease>"](SimpleNamespace(keysym=key))

    def test_each_direction_sends_the_selected_duty_on_one_axis(self):
        def keys():
            for key in "wsadqe":
                self.press(key)
                self.press(key)  # Ignore keyboard auto-repeat.

        self.play(keys)
        self.assertEqual([event.args for event in self.link.manual.call_args_list], [
            (80, 0, 0), (-80, 0, 0), (0, 0, 80), (0, 0, -80),
            (0, 80, 0), (0, -80, 0),
        ])
        self.link.stream.assert_not_called()
        self.link.pulse.assert_not_called()

    def test_newest_direction_wins_and_held_direction_resumes(self):
        def keys():
            self.press("W")
            self.press("S")
            self.release("S")
            self.now = 1.2
            self.release("W")

        self.play(keys)
        self.assertEqual(self.link.method_calls, [
            call.manual(80, 0, 0), call.manual(-80, 0, 0), call.manual(80, 0, 0), call.stop(),
        ])

    def test_duty_adjustment_updates_held_target_and_clamps_at_100_percent(self):
        def keys():
            refresh = self.root.after.call_args.args[1]
            for _ in range(20):
                self.press("z")
                self.release("z")
            self.link.manual.assert_not_called()
            self.press("W")
            self.link.manual.assert_called_once_with(100, 0, 0)
            self.now = 1.125
            self.press("X")
            self.link.manual.assert_called_with(95, 0, 0)
            self.now = 1.25
            refresh()
            self.release("W")
            refresh()
            self.assertEqual(self.link.manual.call_count, 2)
            self.link.renew_manual.assert_called_once_with()

        self.play(keys)
        self.link.stop.assert_called_once()

    def test_short_tap_stops_without_renewing_after_release(self):
        def keys():
            refresh = self.root.after.call_args.args[1]
            self.press("W")
            self.release("W")
            delay, finish = self.root.after.call_args.args
            self.assertEqual(delay, 100)
            self.link.stop.assert_not_called()
            refresh()
            finish()
            refresh()

        self.play(keys)
        self.link.manual.assert_called_once_with(80, 0, 0)
        self.link.renew_manual.assert_not_called()
        self.link.stop.assert_called_once()

    def test_keyboard_decrease_cannot_go_below_60_percent(self):
        def keys():
            for _ in range(20):
                self.press("X")
                self.release("X")
            self.press("S")

        self.play(keys)
        self.link.manual.assert_called_once_with(-60, 0, 0)

    def test_space_focus_loss_and_escape_cancel_a_pending_tap(self):
        for event in ("space", "focus loss", "escape"):
            with self.subTest(event=event):
                self.setUp()

                def keys():
                    refresh = self.root.after.call_args.args[1]
                    self.press("W")
                    self.release("W")
                    if event == "focus loss":
                        self.handlers["<FocusOut>"](None)
                    else:
                        self.press(event)
                    if event == "space":
                        self.press("S")
                        self.release("space")
                    refresh()

                self.play(keys)
                self.root.after_cancel.assert_called_once_with("timer")
                self.link.stop.assert_called_once()
                self.assertEqual(self.link.manual.call_count, 1)
                self.assertEqual(self.root.quit.call_count, int(event == "escape"))

    def test_control_is_ready_while_the_detection_window_is_starting(self):
        future = Future()
        view = Mock()
        worker = Mock()
        worker.submit.return_value = future

        def keys():
            self.press("W")
            self.link.manual.assert_called_once_with(80, 0, 0)
            view.attach.assert_not_called()
            future.set_result(view)
            self.root.after.call_args.args[1]()
            view.attach.assert_called_once_with(self.root)
            self.press("Escape")

        with patch("keyboard_drive.ThreadPoolExecutor", return_value=worker):
            self.play(keys, camera_args=object())
        self.link.stop.assert_called_once()
        view.close.assert_called_once()

    def test_keys_pressed_before_bluetooth_is_ready_require_a_new_press(self):
        self.link.ready = False

        def keys():
            self.press("W")
            self.link.manual.assert_not_called()
            self.link.ready = True
            self.root.after.call_args.args[1]()
            self.press("W")  # Auto-repeat from the press before the handshake.
            self.link.manual.assert_not_called()
            self.release("W")
            self.press("W")

        self.play(keys)
        self.link.manual.assert_called_once_with(80, 0, 0)

    def test_camera_can_open_even_when_bluetooth_times_out(self):
        self.link.ready = False
        self.link.connection_timeout.return_value = ChassisError("串口还没打开完成")
        worker, view = Mock(), Mock()
        future = Future()
        worker.submit.return_value = future

        def keys():
            self.now += 8
            self.root.after.call_args.args[1]()
            future.set_result(view)
            self.root.after.call_args.args[1]()
            view.attach.assert_called_once_with(self.root)
            self.press("W")

        with patch("keyboard_drive.ThreadPoolExecutor", return_value=worker):
            self.play(keys, camera_args=object())
        self.root.quit.assert_not_called()
        self.link.manual.assert_not_called()

    def test_link_loss_stops_motion_and_reconnect_requires_a_new_press(self):
        new_link = Mock(spec=ChassisLink, port="COM6", supports_manual=True, manual_active=True,
                        ready=True, error=None)
        reconnect = Mock(return_value=new_link)

        def keys():
            self.press("W")
            self.link.ready = False
            self.root.after.call_args.args[1]()
            self.press("R")
            self.root.after.call_args.args[1]()
            self.press("W")  # A previous hold must not re-arm after reconnect.
            new_link.manual.assert_not_called()
            self.release("W")
            self.press("W")

        self.play(keys, reconnect=reconnect)
        self.link.stop.assert_called_once()
        reconnect.assert_called_once()
        new_link.manual.assert_called_once_with(80, 0, 0)

    def test_link_drop_reconnects_automatically_without_pressing_r(self):
        new_link = Mock(spec=ChassisLink, port="COM6", supports_manual=True, manual_active=True,
                        ready=True, error=None)
        reconnect = Mock(return_value=new_link)

        def keys():
            self.link.ready = False
            refresh = self.root.after.call_args.args[1]
            refresh()                       # 记录失联并安排自动重连
            reconnect.assert_not_called()
            self.now += AUTO_RETRY_S
            refresh()                       # 到点后自动重连
            self.press("W")

        self.play(keys, reconnect=reconnect)
        reconnect.assert_called_once()
        new_link.manual.assert_called_once_with(80, 0, 0)

    def test_auto_reconnect_gives_up_after_the_cap(self):
        dead = Mock(spec=ChassisLink, port="COM6", supports_manual=True, manual_active=False,
                    ready=False, error="设备超过 2.5 s 无应答，已放弃控制")
        reconnect = Mock(return_value=dead)

        def keys():
            refresh = self.root.after.call_args.args[1]
            self.link.ready = False
            for _ in range(AUTO_RETRIES + 3):
                refresh()
                self.now += AUTO_RETRY_S

        self.play(keys, reconnect=reconnect)
        self.assertEqual(reconnect.call_count, AUTO_RETRIES)

    def test_missing_manual_support_is_not_retried_automatically(self):
        reconnect = Mock()
        self.link.supports_manual = False

        def keys():
            self.root.after.call_args.args[1]()
            self.now += AUTO_RETRY_S
            self.root.after.call_args.args[1]()

        self.play(keys, reconnect=reconnect)
        reconnect.assert_not_called()

    def test_every_drop_is_logged_with_duty_and_hold_state(self):
        import json
        import tempfile
        from pathlib import Path

        target = Path(tempfile.mkdtemp()) / "drops.jsonl"
        with patch("keyboard_drive.DROP_LOG", target):
            log_drop("COM6", "设备超过 2.5 s 无应答，已放弃控制", 80, True, 0)
        record = json.loads(target.read_text(encoding="utf-8").strip())
        self.assertEqual(record["port"], "COM6")
        self.assertEqual((record["percent"], record["holding"]), (80, True))
        self.assertIn("无应答", record["error"])

    def test_closing_during_camera_start_cleans_up_without_attaching_it(self):
        future = Future()
        worker = Mock()
        worker.submit.return_value = future
        view = Mock()
        with patch("keyboard_drive.ThreadPoolExecutor", return_value=worker):
            self.play(lambda: self.press("Escape"), camera_args=object())
        self.link.stop.assert_called_once()
        future.set_result(view)
        view.attach.assert_not_called()
        view.close.assert_called_once()

    def test_main_uses_direct_pwm_by_default(self):
        with (patch.object(sys, "argv", ["keyboard_drive.py"]),
              patch("keyboard_drive.ChassisLink", return_value=self.link) as link,
              patch("keyboard_drive.control_window") as control):
            self.assertEqual(main(), 0)
        link.assert_called_once_with("COM6", layout="CBDA 1 1 1 1", strict=True, require_manual=True)
        self.link.start.assert_called_once()
        self.link.wait_ready.assert_not_called()
        control.assert_called_once()
        self.assertEqual(control.call_args.args, (self.link,))
        self.assertIsNone(control.call_args.kwargs["camera_args"])
        self.assertTrue(callable(control.call_args.kwargs["reconnect"]))
        self.link.close.assert_called_once()

    def test_pwm_requires_manual_support_before_keys_can_move_the_car(self):
        self.link.supports_manual = False
        self.play(lambda: self.press("W"))
        self.root.quit.assert_not_called()
        self.link.manual.assert_not_called()

    def test_pwm_sends_full_duty_and_a_rapid_repress_cannot_overtake_stop(self):
        self.link = ChassisLink("FAKE", clock=lambda: self.now, strict=True)
        peer = FakeFirmware()
        self.link._device = peer
        self.link._phase = "CAPS"
        for line in (MANUAL_CAPS, CHASSIS_CAPS,
                     "LAYOUT CONFIGURED=1 ORDER=ADBC SIGNS=1,1,1,1 TYPE=X", "STOPPED ALL"):
            self.link._handle_line(line, self.now)

        def keys():
            refresh = self.root.after.call_args.args[1]
            self.press("W")
            self.link._service(self.now)
            self.assertEqual(peer.sent[-1], "MECANUM_MANUAL 80 0 0")
            for _ in range(5):
                self.press("Z")
                self.release("Z")
            self.link._service(self.now)
            self.assertEqual(peer.sent[-1], "MECANUM_MANUAL 100 0 0")
            self.now = 1.06
            refresh()
            self.link._service(self.now)
            self.assertEqual(peer.sent[-1], "MECANUM_KEEP")
            self.now = 1.125
            self.release("W")
            self.press("S")
            self.link._service(self.now)
            self.assertEqual(peer.sent[-1], "STOP")
            refresh()
            self.link._service(self.now)
            self.assertEqual(peer.sent[-1], "STOP")
            self.link._handle_line("STOPPED command", self.now)
            refresh()
            self.link._service(self.now)
            self.assertEqual(peer.sent[-1], "MECANUM_MANUAL -100 0 0")
            # A STOP from outside the window must not restart a previously held key.
            self.link._handle_line("STOPPED command", self.now)
            refresh()
            self.link._service(self.now)
            self.assertEqual(peer.sent[-1], "STOP")

        self.play(keys)

    def test_missing_camera_only_warns_and_keeps_keyboard_control(self):
        args = SimpleNamespace(scrcpy_dir=None, rotate="auto", calibration=None,
                               detector="auto")
        broken = SimpleNamespace(RemoteView=SimpleNamespace(
            open=Mock(side_effect=RuntimeError("没有找到手机"))))
        with patch.dict(sys.modules, {"remote_view": broken}):
            self.assertIsNone(open_view(args))

    def test_view_opens_with_the_camera_requested_by_the_menu(self):
        args = SimpleNamespace(scrcpy_dir="E:/scrcpy", rotate="90", calibration="E:/calib.json",
                               detector="onnx")
        opened = Mock()
        module = SimpleNamespace(RemoteView=SimpleNamespace(open=Mock(return_value=opened)))
        with patch.dict(sys.modules, {"remote_view": module}):
            self.assertIs(open_view(args), opened)
        module.RemoteView.open.assert_called_once_with(
            scrcpy_dir="E:/scrcpy", rotate="90", calibration="E:/calib.json", detector="onnx")

    def test_occupied_port_error_explains_how_to_release_it(self):
        message = ("could not open port 'COM6': PermissionError(13, '拒绝访问。', None, 5)")
        hint = port_hint(message)
        self.assertIn("ESP32", hint)
        self.assertIn("断电", hint)
        self.assertIsNone(port_hint("串口读取失败：device disconnected"))

    def test_silent_handshake_and_mid_session_drops_get_different_hints(self):
        silent = port_hint("8 s 内未完成 MODE/LAYOUT 握手（端口已打开但一条回包都没收到）")
        self.assertIn("电池通电", silent)
        self.assertIn("重新连接", silent)
        partial = port_hint("8 s 内未完成 MODE/LAYOUT 握手（停在 LAYOUT 阶段，已收到 4 条回包）")
        self.assertIn("轮速面板", partial)
        dropped = port_hint("设备超过 2.5 s 无应答，已放弃控制")
        self.assertIn("掉线", dropped)


if __name__ == "__main__":
    unittest.main()
