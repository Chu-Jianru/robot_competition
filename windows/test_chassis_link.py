"""chassis_link 的离线回归：用假固件验证握手顺序、脉冲门控、STOP 与关闭。

不需要 pyserial 或真实硬件：
    python windows/test_chassis_link.py
"""
from __future__ import annotations

import json
import math
import sys
import time
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent))

from chassis_link import (CAPS_CACHE_TTL_S, CHASSIS_CAPS, FULL_PWM_STREAM_CAPS, HOLD_CAPS,
                          HOLD_RELEASE_CAPS, MANUAL_CAPS, MODE_RETRY_S,
                          REARM_TIMEOUT_S, SPEED_STREAM_CAPS, STREAM_CAPS, STREAM_RENEW_INTERVAL_S,
                          WATCHDOG_STOP_LIMIT, WATCHDOG_WINDOW_S, ChassisError, ChassisLink,
                          SlipMonitor, bluetooth_ports, channel_pwm)  # noqa: E402


class FakeFirmware:
    """按 main.cpp 的 MECANUM_V2 行为模拟一台 ESP32。"""

    def __init__(self):
        self.sent = []
        self.closed = False
        self._rx = bytearray()
        self.layout = None
        self.running = False
        self.running_until = 0.0
        self.stop_until = 0.0

    # --- 串口接口 ---
    def write(self, data):
        for line in data.decode("ascii").splitlines():
            line = line.strip()
            if line:
                self.sent.append(line)
                self._handle(line)
        return len(data)

    def readline(self):
        now = time.time()
        if self.running and now >= self.running_until:
            self.running = False
            self._emit("STOPPED timer")
            self._emit("ENC A ticks=0 invalid=0 A=0 B=0")
        index = self._rx.find(b"\n")
        if index < 0:
            return b""
        line = bytes(self._rx[:index + 1])
        del self._rx[:index + 1]
        return line

    def close(self):
        self.closed = True

    # --- 固件行为 ---
    def _emit(self, text):
        self._rx.extend(text.encode("ascii") + b"\r\n")

    def _handle(self, line):
        if line == "WHO":
            self._emit("UNIFIED_ROBOT 1 mode=DRY_RUN")
        elif line == "MODE CHASSIS":
            self.running = False
            self.layout = None
            self._emit("MODE_OK CHASSIS STOPPED")
        elif line == "CAPS":
            self._emit("CAPS MOTORS=ABCD PINS=FOUR_V1")
            self._emit(CHASSIS_CAPS)
        elif line.startswith("LAYOUT "):
            if self.running:
                self._emit("ERROR stop before changing layout")
                return
            self.layout = line.split()[1]
            self._emit(f"LAYOUT CONFIGURED=1 ORDER={self.layout} SIGNS=1,1,1,1 TYPE=X")
        elif line == "STATUS":
            self._emit("RUNNING CHASSIS" if self.running else "STOPPED ALL")
            self._emit("ENC A ticks=0 invalid=0 A=0 B=0")
            self._emit("FAULT none")
        elif line == "PING":
            self._emit("PONG CHASSIS")
        elif line.startswith("MECANUM "):
            _, fwd, left, ccw, ms = line.split()
            ms = int(ms)
            if self.running:
                self._emit("ERROR busy; STOP before next chassis motion")
            elif time.time() < self.stop_until:
                self._emit("ERROR wait 1 second after stop")
            elif self.layout is None:
                self._emit("ERROR confirm X roller layout and LAYOUT first")
            else:
                self.running = True
                self.running_until = time.time() + ms / 1000.0
                self._emit(f"CHASSIS_RUN A={fwd} B={fwd} C={fwd} D={fwd} duration={ms}")
        elif line == "STOP":
            self.running = False
            self.stop_until = time.time()
            self._emit("STOPPED command")
            self._emit("ENC A ticks=0 invalid=0 A=0 B=0")
        elif line.startswith("ENC"):
            self._emit("ENC A ticks=0 invalid=0 A=0 B=0")


class StreamTest(unittest.TestCase):
    def setUp(self):
        self.now = 1.
        self.link = ChassisLink("FAKE", clock=lambda: self.now, strict=True, require_stream=True)
        self.peer = FakeFirmware()
        self.link._device = self.peer
        self.link._phase = "CAPS"
        self.link._handle_line(STREAM_CAPS, self.now)
        self.link._handle_line(CHASSIS_CAPS, self.now)
        self.link._handle_line("LAYOUT CONFIGURED=1 ORDER=ADBC SIGNS=1,1,1,1 TYPE=X", self.now)
        self.link._handle_line("STOPPED ALL", self.now)

    def test_older_firmware_cannot_arm_autonomous_output(self):
        old = ChassisLink("FAKE", strict=True, require_stream=True)
        old._phase = "CAPS"
        with self.assertRaisesRegex(ChassisError, "CHASSIS_STREAM"):
            old._handle_line(CHASSIS_CAPS, self.now)
        self.assertFalse(old.ready)

        limited = ChassisLink("FAKE", strict=True, require_full_pwm=True)
        limited._phase = "CAPS"
        limited._handle_line(STREAM_CAPS, self.now)
        with self.assertRaisesRegex(ChassisError, "100%"):
            limited._handle_line(CHASSIS_CAPS, self.now)
        self.assertFalse(limited.ready)

    def test_missed_renewal_sends_stop_before_lease_expires(self):
        """Use menu 10's flags and skip its first scheduled background renewal."""
        link = ChassisLink("FAKE", clock=lambda: self.now, strict=True,
                           require_full_pwm=True, stream_pipeline=True, renew_stream=True)
        link._device = self.peer
        link._phase = "CAPS"
        link._handle_line(STREAM_CAPS, self.now)
        link._handle_line(FULL_PWM_STREAM_CAPS, self.now)
        link._handle_line(CHASSIS_CAPS, self.now)
        link._handle_line("LAYOUT CONFIGURED=1 ORDER=ADBC SIGNS=1,1,1,1 TYPE=X", self.now)
        self.assertEqual(self.peer.sent[-1], "STATUS")
        link._handle_line("STOPPED ALL", self.now)
        with self.assertRaisesRegex(ValueError, "100"):
            link.stream(71, 20, -10, valid_until=1.30)
        for duty in ((67, 4, 4), (50, 50, 0)):
            with self.subTest(duty=duty), self.assertRaisesRegex(ValueError, "60%"):
                link.stream(*duty, valid_until=1.30)
        self.assertTrue(link.stream(80, 15, -5, valid_until=1.30))
        link._service(self.now)
        self.assertEqual(self.peer.sent[-1], "MECANUM_STREAM 80 15 -5 150")
        link._handle_line("STREAM_OK", 1.02)
        # The original 150 ms lease is still active. A new target must not
        # overtake STOP once the service loop has missed the renewal window.
        self.now = 1.115
        self.assertTrue(link.stream(65, 0, 0, valid_until=1.40))
        link._service(self.now)
        self.assertEqual(self.peer.sent[-1], "STOP")
        self.assertFalse(link.stream(65, 0, 0, valid_until=1.40))
        self.now = 1.14
        link._handle_line("STOPPED command", self.now)
        self.assertEqual(link.stream_outputs, ())
        self.assertTrue(link.stream(65, 0, 0, valid_until=1.40))
        link._service(self.now)
        self.assertEqual(self.peer.sent[-1], "MECANUM_STREAM 65 0 0 150")

    def test_short_lease_waits_for_new_input_and_stops_with_time_to_spare(self):
        self.link._stream_pipeline = self.link._renew_stream = True
        self.assertTrue(self.link.stream(20, 0, 0, valid_until=1.165))
        self.link._service(self.now)
        initial_count = len(self.peer.sent)
        self.assertTrue(self.peer.sent[-1].startswith("MECANUM_STREAM 20 0 0 "))
        lease_ms = int(self.peer.sent[-1].split()[-1])
        self.assertIn(lease_ms, (124, 125))

        self.now = 1.055
        self.link._service(self.now)
        self.assertEqual(len(self.peer.sent), initial_count)
        self.now = 1.09
        self.link._service(self.now)
        self.assertEqual(self.peer.sent[-1], "STOP")
        self.assertGreater(1. + lease_ms / 1000 - self.now, .03)

    def test_a_single_firmware_watchdog_stop_rearms_without_reopening_the_port(self):
        """固件看门狗停车只是把电机停了，串口还活着：重握手即可，别关端口重连。

        2026-12-01 03:49 那局 9 次暂停、后面 200 多秒打不开端口，起点就是这里。
        固件在 `serviceDeadline` 里置 `streamLocked`，之后所有 MECANUM_STREAM
        都会被拒绝；解锁只有「重发 MODE CHASSIS」一条路。
        """
        self.link._stream_pipeline = self.link._renew_stream = True
        self.assertTrue(self.link.stream(20, 2, -4, valid_until=1.30))
        self.link._service(self.now)
        self.link._handle_line("STREAM_OK", self.now)
        self.link._handle_line("STOPPED stream_timeout", self.now)
        self.assertIsNone(self.link.error)          # 不当作链路故障
        # 关键：ready 必须保持 True。主循环看到 not ready 就暂停任务并停车，
        # 看门狗又频繁触发 → 「暂停 → 重握手 → 暂停」无限循环 = 整局卡死。
        self.assertTrue(self.link.ready)
        self.assertTrue(self.link.rearming)
        self.assertEqual(self.link._phase, "MODE")
        self.assertEqual(self.peer.sent[-1], "MODE CHASSIS")   # 只重握手，没关端口
        self.assertIn("rearm 1: STOPPED stream_timeout", self.link.events)
        self.link._handle_line("ERROR stream unavailable; check mode, layout and stopped state", self.now)
        self.assertIsNone(self.link.error)
        # 握手走完就能继续下发。
        self.link._handle_line("MODE_OK CHASSIS STOPPED", self.now)
        self.link._handle_line(CHASSIS_CAPS, self.now)
        self.link._handle_line("LAYOUT CONFIGURED=1 ORDER=ADBC SIGNS=1,1,1,1 TYPE=X", self.now)
        self.link._handle_line("STOPPED ALL", self.now)
        self.assertTrue(self.link.ready)
        self.assertFalse(self.link.rearming)
        self.now = 1.05
        self.assertTrue(self.link.stream(20, 2, -4, valid_until=1.35))
        self.link._service(self.now)
        self.assertTrue(self.peer.sent[-1].startswith("MECANUM_STREAM 20 2 -4"))

    def test_repeated_watchdog_stops_keep_rearming_instead_of_dying(self):
        """看门狗频繁触发也不许把车停下：继续重握手，能动就继续动。

        以前这里直接抛异常 → 关端口重连 → 车彻底停住。现在只记录，
        由「重握手卡住」来判死（见 REARM_TIMEOUT_S）。
        """
        self.link._stream_pipeline = self.link._renew_stream = True
        for tick in range(WATCHDOG_STOP_LIMIT + 2):
            self.link._handle_line("STOPPED link_timeout", 1. + tick * .05)
            # 每次重握手都完成，链路一直可用。
            self.link._handle_line("MODE_OK CHASSIS STOPPED", 1. + tick * .05)
            self.link._handle_line(CHASSIS_CAPS, 1. + tick * .05)
            self.link._handle_line("LAYOUT CONFIGURED=1 ORDER=ADBC SIGNS=1,1,1,1 TYPE=X", 1. + tick * .05)
            self.link._handle_line("STOPPED ALL", 1. + tick * .05)
        self.assertIsNone(self.link.error)
        self.assertTrue(self.link.ready)

    def test_a_rearm_that_never_completes_still_aborts(self):
        """重握手卡住超过 REARM_TIMEOUT_S 才判链路真的死了。"""
        self.link._stream_pipeline = self.link._renew_stream = True
        self.link._handle_line("STOPPED stream_timeout", 1.0)
        with self.assertRaises(ChassisError):
            self.link._service(1.0 + REARM_TIMEOUT_S + .1)

    def test_reported_watchdog_lock_rearms_even_if_stop_message_was_lost(self):
        self.link._handle_line("ERROR stream watchdog locked; select MODE CHASSIS", self.now)
        self.assertTrue(self.link.rearming)
        self.assertEqual(self.peer.sent[-1], "MODE CHASSIS")

    def test_control_timeout_retries_mode_without_replaying_the_old_target(self):
        self.link._stream_pipeline = self.link._renew_stream = True
        self.assertTrue(self.link.stream(20, 2, -4, valid_until=self.now + .3))
        self.link._handle_line("STOPPED link_timeout", self.now)
        self.assertTrue(self.link.rearming)
        self.assertEqual(self.peer.sent[-1], "MODE CHASSIS")
        self.now += MODE_RETRY_S + .01
        self.link._service(self.now)
        self.assertEqual(self.peer.sent[-2:], ["MODE CHASSIS"] * 2)
        self.link._handle_line("MODE_OK CHASSIS STOPPED", self.now)
        self.link._handle_line(CHASSIS_CAPS, self.now)
        self.link._handle_line("LAYOUT CONFIGURED=1 ORDER=ADBC SIGNS=1,1,1,1 TYPE=X", self.now)
        self.link._handle_line("STOPPED ALL", self.now)
        self.link._service(self.now)
        self.assertFalse(self.link.rearming)
        self.assertFalse(any(line.startswith("MECANUM_STREAM ") for line in self.peer.sent))

    def test_link_timeout_followed_by_unified_boot_keeps_rearm_intact(self):
        """固件 revokeControl() 紧跟 STOPPED link_timeout 发 UNIFIED_BOOT，不得打断原地重握手。"""
        self.link._stream_pipeline = self.link._renew_stream = True
        who_before = self.peer.sent.count("WHO")
        self.link._handle_line("STOPPED link_timeout", self.now)
        self.link._handle_line("UNIFIED_BOOT 1 default=DRY_RUN outputs=STOPPED", self.now)
        self.assertTrue(self.link.ready)
        self.assertTrue(self.link.rearming)
        self.assertEqual(self.link._phase, "MODE")
        self.assertEqual(self.peer.sent.count("WHO"), who_before)
        self.link._handle_line("MODE_OK CHASSIS STOPPED", self.now)
        self.link._handle_line("LAYOUT CONFIGURED=1 ORDER=ADBC SIGNS=1,1,1,1 TYPE=X", self.now)
        self.link._handle_line("STOPPED ALL", self.now)
        self.assertTrue(self.link.ready)
        self.assertFalse(self.link.rearming)

    def test_genuine_unified_boot_during_rearm_clears_rearming_flag(self):
        """真正断电重启发出的 UNIFIED_BOOT 必须清掉 _rearming，避免完整重握手误用 2.5 s 短超时。"""
        self.link._stream_pipeline = self.link._renew_stream = True
        self.link._handle_line("STOPPED stream_timeout", self.now)
        self.assertTrue(self.link.rearming)
        self.link._handle_line("UNIFIED_BOOT 1 default=DRY_RUN outputs=STOPPED", self.now)
        self.assertFalse(self.link.ready)
        self.assertFalse(self.link.rearming)
        self.assertEqual(self.link._phase, "CONNECT")
        self.assertEqual(self.peer.sent[-1], "WHO")

    def test_motion_writes_do_not_postpone_the_owner_heartbeat(self):
        self.link._stream_pipeline = self.link._renew_stream = True
        pings_before = self.peer.sent.count("PING")
        for tick in range(1, 13):
            self.now = 1. + tick * .1
            self.assertTrue(self.link.stream(20 + tick, 2, -4, valid_until=self.now + .3))
            self.link._service(self.now)
            self.link._handle_line("PONG CHASSIS", self.now)
        self.assertEqual(sum(line.startswith("MECANUM_STREAM ") for line in self.peer.sent), 12)
        self.assertGreater(self.peer.sent.count("PING"), pings_before)

    def test_generic_stream_rejection_in_ready_remains_fatal(self):
        with self.assertRaisesRegex(ChassisError, "ERROR stream unavailable"):
            self.link._handle_line("ERROR stream unavailable; check mode, layout and stopped state", self.now)

    def test_watchdog_history_ages_out(self):
        """很久以前的那几次不该累加到今天头上。"""
        self.link._stream_pipeline = self.link._renew_stream = True
        for tick in range(WATCHDOG_STOP_LIMIT):
            self.link._handle_line("STOPPED stream_timeout", 1. + tick * .05)
        # 隔了远超窗口的时间再来一次：历史被清掉，不抛。
        self.link._handle_line("STOPPED stream_timeout", 1. + WATCHDOG_WINDOW_S + 1.)
        self.assertIsNone(self.link.error)

    def test_updates_replace_unsent_target_and_renew_without_a_stop(self):
        self.assertTrue(self.link.stream(20, 2, -4, valid_until=1.35))
        self.link._service(self.now)
        self.assertEqual(self.peer.sent[-1], "MECANUM_STREAM 20 2 -4 150")
        self.now = 1.04
        self.assertTrue(self.link.stream(18, 3, 2, valid_until=1.35))
        self.assertTrue(self.link.stream(16, 4, 2, valid_until=1.35))
        self.link._service(self.now)
        self.assertEqual(self.peer.sent[-1], "MECANUM_STREAM 20 2 -4 150")
        self.link._handle_line("STREAM_OK", self.now)
        self.link._service(self.now)
        self.assertEqual(self.peer.sent[-1], "MECANUM_STREAM 16 4 2 150")
        self.assertEqual(self.link.stream_outputs, ((20, 2, -4), (16, 4, 2)))
        self.link._handle_line("STREAM_OK", self.now)
        self.assertEqual(self.link.stream_outputs, ((16, 4, 2),))

    def test_pipelined_stream_tracks_multiple_in_flight_targets_fifo(self):
        """stream_pipeline=True 下连续在途两条指令时，回执必须按 FIFO 顺序配对。"""
        self.link._stream_pipeline = True
        self.assertTrue(self.link.stream(20, 2, -4, valid_until=1.35))
        self.link._service(self.now)
        self.now = 1.03
        self.assertTrue(self.link.stream(16, 4, 2, valid_until=1.35))
        self.link._service(self.now)
        self.assertEqual(self.link.stream_outputs, ((20, 2, -4), (16, 4, 2)))
        # 第一条 STREAM_OK 只确认第一条目标，第二条仍在途。
        self.link._handle_line("STREAM_OK", self.now)
        self.assertEqual(self.link.stream_outputs, ((20, 2, -4), (16, 4, 2)))
        # 第二条 STREAM_OK 到达后才切到第二条。
        self.link._handle_line("STREAM_OK", self.now)
        self.assertEqual(self.link.stream_outputs, ((16, 4, 2),))

    def test_pipelined_renewal_does_not_wait_for_stream_ok(self):
        link = ChassisLink("FAKE", clock=lambda: self.now, strict=True,
                           require_stream=True, stream_pipeline=True)
        link._device = self.peer
        link._phase = "CAPS"
        link._handle_line(STREAM_CAPS, self.now)
        link._handle_line(CHASSIS_CAPS, self.now)
        link._handle_line("LAYOUT CONFIGURED=1 ORDER=ADBC SIGNS=1,1,1,1 TYPE=X", self.now)
        link._handle_line("STOPPED ALL", self.now)
        self.assertTrue(link.stream(20, 0, 0, valid_until=1.35))
        link._service(self.now)
        self.assertTrue(self.peer.sent[-1].startswith("MECANUM_STREAM "))
        self.now = 1.05
        self.assertTrue(link.stream(20, 0, 0, valid_until=1.40))
        link._service(self.now)  # No STREAM_OK for the first target yet.
        self.assertTrue(self.peer.sent[-1].startswith("MECANUM_STREAM "))
        self.now = 1.30
        link._handle_line("STREAM_OK", self.now)  # A late ack must not abort.

    def test_background_stream_preserves_lease_during_planner_pause(self):
        self.link._stream_pipeline = self.link._renew_stream = True
        self.assertTrue(self.link.stream(20, 2, -4, valid_until=1.30))
        self.link._service(self.now)
        # 续期时刻由 STREAM_RENEW_INTERVAL_S 决定，不写死具体毫秒。
        self.now = 1. + STREAM_RENEW_INTERVAL_S + .01
        self.link._service(self.now)
        self.assertEqual(self.peer.sent[-2:], ["MECANUM_STREAM 20 2 -4 150"] * 2)
        self.now = 1.12
        self.link._service(self.now)
        lease_ms = int(self.peer.sent[-1].split()[-1])
        self.assertLessEqual(lease_ms, 150)
        self.assertGreaterEqual(lease_ms, 60)
        self.now = 1.23
        self.link._service(self.now)
        self.assertEqual(self.peer.sent[-1], "STOP")
        self.link._handle_line("STOPPED command", self.now)
        self.now = 1.32
        self.link._service(self.now)
        self.assertEqual(self.peer.sent[-1], "STOP")

    def test_lease_shortens_and_stop_cancels_a_queued_renewal(self):
        self.link._renew_stream = True
        self.assertTrue(self.link.stream(20, 0, 0, valid_until=1.20))
        self.now = 1.05
        self.link._service(self.now)
        self.assertIn(int(self.peer.sent[-1].split()[-1]), (109, 110))
        self.assertTrue(self.link.stream(21, 0, 0, valid_until=1.30))
        self.link.stop()
        self.link._service(self.now)
        self.assertEqual(self.peer.sent[-1], "STOP")
        self.assertFalse(self.link.stream(20, 0, 0, valid_until=1.30))
        self.link._handle_line("STOPPED command", self.now)
        self.assertEqual(self.link.stream_outputs, ())
        self.now = 1.12
        self.link._service(self.now)
        self.assertEqual(self.peer.sent[-1], "STOP")
        self.assertTrue(self.link.stream(20, 0, 0, valid_until=1.30))

    def test_stale_queued_target_is_discarded_and_missing_ack_aborts(self):
        self.assertTrue(self.link.stream(20, 0, 0, valid_until=1.25))
        self.now = 1.22
        self.link._service(self.now)
        self.assertFalse(any(line.startswith("MECANUM_STREAM ") for line in self.peer.sent))
        self.assertTrue(self.link.stream(20, 0, 0, valid_until=1.60))
        self.link._service(self.now)
        self.now = 1.38
        with self.assertRaisesRegex(ChassisError, "租期内"):
            self.link._service(self.now)

    def test_wheel_speed_stream_checks_board_calibration_and_sends_counts(self):
        link = ChassisLink("FAKE", clock=lambda: self.now, strict=True, require_speed_stream=True)
        link._device = self.peer
        link._phase = "CAPS"
        link._handle_line(SPEED_STREAM_CAPS, self.now)
        link._handle_line(CHASSIS_CAPS, self.now)
        link._handle_line("LAYOUT CONFIGURED=1 ORDER=ADBC SIGNS=1,1,1,1 TYPE=X", self.now)
        self.assertEqual(self.peer.sent[-1], "SPEED_INFO")
        with self.assertRaisesRegex(ChassisError, "轮速标定"):
            link._handle_line("SPEED_INFO 0 0 0 0 0", self.now)
        link._handle_line("SPEED_INFO 2800 1 -1 1 -1", self.now)
        link._handle_line("STOPPED ALL", self.now)
        self.assertEqual(link.speed_info, (2800, (1, -1, 1, -1)))
        self.assertTrue(link.stream(1000, 300, -150, valid_until=1.35))
        link._service(self.now)
        self.assertEqual(self.peer.sent[-1], "SPEED_STREAM 1000 300 -150 150")

    def test_wheel_speed_heartbeat_is_not_deferred_by_stop_or_encoder_reads(self):
        link = ChassisLink("FAKE", clock=lambda: self.now, strict=True, require_speed_stream=True)
        link._device = self.peer
        link._phase = "CAPS"
        link._handle_line(SPEED_STREAM_CAPS, self.now)
        link._handle_line(CHASSIS_CAPS, self.now)
        link._handle_line("LAYOUT CONFIGURED=1 ORDER=ADBC SIGNS=1,1,1,1 TYPE=X", self.now)
        link._handle_line("SPEED_INFO 5963 -1 -1 1 1", self.now)
        link._handle_line("STOPPED ALL", self.now)
        self.assertTrue(link.stream(-1987, 0, 0, valid_until=1.35))
        link._service(self.now)
        link._handle_line("STREAM_OK", self.now)

        self.now = 1.06
        link.stop()
        link._service(self.now)
        self.assertEqual(self.peer.sent[-1], "STOP")
        link._handle_line("STOPPED command", self.now)
        self.now = 1.60
        link._pending, link._send_by = "ENC_SNAPSHOT", None
        link._service(self.now)
        self.assertEqual(self.peer.sent[-1], "ENC_SNAPSHOT")

        self.now = 1.71
        link._service(self.now)
        self.assertEqual(self.peer.sent[-1], "PING")
        self.now = 2.42
        link._pending, link._send_by = "ENC_SNAPSHOT", None
        link._service(self.now)
        self.assertEqual(self.peer.sent[-2:], ["ENC_SNAPSHOT", "PING"])
        self.assertEqual([line for line in self.peer.sent if line.startswith("SPEED_STREAM ")],
                         ["SPEED_STREAM -1987 0 0 150"])


def wait_until(predicate, timeout=3.0, interval=0.01):
    deadline = time.time() + timeout
    while time.time() < deadline:
        if predicate():
            return True
        time.sleep(interval)
    return False


class ChassisLinkTest(unittest.TestCase):
    def make_link(self, **kwargs):
        fake = FakeFirmware()
        options = dict(serial_factory=lambda **_: fake, heartbeat_s=0.05,
                       cooldown_s=0.05, connect_timeout_s=3.0, reply_timeout_s=2.5)
        options.update(kwargs)
        link = ChassisLink("FAKE", **options)
        return link, fake

    def test_handshake_order(self):
        link, fake = self.make_link()
        link.start()
        try:
            self.assertTrue(link.wait_ready(3.0))
            self.assertEqual(fake.sent[:5], ["WHO", "CAPS", "MODE CHASSIS",
                                             "LAYOUT ADBC 1 1 1 1", "STATUS"])
            self.assertIn("PING", fake.sent)
            self.assertTrue(link.ready)
        finally:
            link.close()

    def test_pulse_before_ready_is_refused(self):
        link, _ = self.make_link()
        self.assertFalse(link.pulse(20, 0, 0, 100))

    def test_hold_renews_and_cannot_restart_without_cooldown(self):
        class HoldFirmware(FakeFirmware):
            def _handle(self, line):
                if line == "CAPS":
                    self._emit(HOLD_CAPS)
                if line.startswith("MECANUM_HOLD "):
                    self._emit("HOLD_OK" if self.running else "CHASSIS_RUN duration=250")
                    self.running = True
                    self.running_until = time.time() + .25
                    return
                super()._handle(line)

        fake = HoldFirmware()
        link = ChassisLink("FAKE", strict=True, serial_factory=lambda **_: fake, cooldown_s=.05)
        link.start()
        try:
            link.wait_ready(2)
            self.assertTrue(link.supports_hold)
            self.assertTrue(wait_until(lambda: not link.busy))
            self.assertTrue(link.hold(40, 0, 0))
            self.assertTrue(wait_until(lambda: "CHASSIS_RUN duration=250" in link.events))
            self.assertTrue(wait_until(lambda: link.hold(45, 0, 0), timeout=.15))
            self.assertTrue(wait_until(lambda: "HOLD_OK" in link.events))
            self.assertIn("MECANUM_HOLD 45 0 0", fake.sent)
            link.stop()
            self.assertTrue(wait_until(lambda: "STOP" in fake.sent))
            self.assertFalse(link.hold(45, 0, 0))
            self.assertTrue(wait_until(lambda: not link.busy))
            self.assertTrue(link.hold(40, 0, 0))
            self.assertTrue(wait_until(lambda: "STOPPED timer" in link.events))
            self.assertTrue(wait_until(lambda: not link.busy))
            self.assertFalse(link.hold(40, 0, 0, renew=True))
            self.assertTrue(link.ready)
            self.assertIsNone(link.error)
        finally:
            link.close()

    def make_manual_link(self):
        now = [1.0]
        link, fake = self.make_link(strict=True, recover_cooldown=True, cooldown_s=1.05,
                                    clock=lambda: now[0], heartbeat_s=10.0)
        link._device, link._phase = fake, "READY"
        link._ready = link._supports_hold = True
        link._last_reply = now[0]
        return link, fake, now

    def test_delayed_stop_ack_blocks_restart_and_late_start_ack_is_harmless(self):
        link, fake, now = self.make_manual_link()
        self.assertTrue(link.hold(20, 0, 0))
        link._service(now[0])
        link.stop()
        link._service(now[0])
        now[0] = 2.1
        link._handle_line("CHASSIS_RUN duration=250", now[0])
        self.assertTrue(link.busy)
        self.assertFalse(link.hold(20, 0, 0))
        link.stop()
        link._service(now[0])
        self.assertEqual(fake.sent.count("STOP"), 1)
        link._handle_line("STOPPED command", now[0])
        now[0] = 3.14
        self.assertFalse(link.hold(20, 0, 0))
        now[0] = 3.16
        self.assertTrue(link.hold(20, 0, 0))

    def test_split_stop_reply_is_parsed_only_after_newline(self):
        class SplitReplyFirmware(FakeFirmware):
            def readline(self):
                if self._rx.startswith(b"STOPPED command"):
                    first = bytes(self._rx[:11])
                    del self._rx[:11]
                    return first
                return super().readline()

        fake = SplitReplyFirmware()
        link = ChassisLink("FAKE", strict=True, serial_factory=lambda **_: fake, cooldown_s=.05)
        link.start()
        try:
            link.wait_ready(2)
            link.stop()
            self.assertTrue(wait_until(lambda: "STOPPED command" in link.events))
            self.assertTrue(wait_until(lambda: not link.busy))
            self.assertTrue(link.ready)
            self.assertIsNone(link.error)
        finally:
            link.close()

    def test_fast_release_shortens_only_the_hold_gate(self):
        link, fake, now = self.make_manual_link()
        link._phase = "CAPS"
        link._handle_line(HOLD_RELEASE_CAPS, now[0])
        link._phase = "READY"
        self.assertTrue(link.supports_hold_release)
        self.assertTrue(link.hold(20, 0, 0))
        link._service(now[0])
        link.stop(release=True)
        link._service(now[0])
        self.assertEqual(fake.sent[-1], "STOP HOLD")
        self.assertTrue(link.hold_restarting)
        now[0] = 1.01
        link._handle_line("STOPPED hold_release", now[0])
        now[0] = 1.069
        self.assertFalse(link.hold(-20, 0, 0))
        self.assertTrue(link.hold_busy)
        now[0] = 1.071
        self.assertFalse(link.hold_busy)
        self.assertFalse(link.pulse(20, 0, 0, 100))
        self.assertTrue(link.hold(-20, 0, 0))

    def test_manual_target_changes_bypass_cooldown_and_replace_pending_commands(self):
        link, fake, now = self.make_manual_link()
        link._phase = "CAPS"
        link._handle_line(MANUAL_CAPS, now[0])
        link._phase = "READY"
        link._next_ok = 10.0
        self.assertTrue(link.supports_manual)
        with self.assertRaisesRegex(ValueError, "60%"):
            link.manual(59, 0, 0)
        self.assertTrue(link.manual(60, 0, 0))
        link._service(now[0])
        link.renew_manual()
        self.assertTrue(link.manual(-60, 0, 0))
        link._service(now[0])
        self.assertTrue(link.manual(0, 0, 0))
        link._service(now[0])
        link.renew_manual()
        self.assertTrue(link.manual(0, 60, 0))
        link._service(now[0])
        link.renew_manual()
        link._service(now[0])
        self.assertEqual(fake.sent, ["MECANUM_MANUAL 60 0 0", "MECANUM_MANUAL -60 0 0",
                                     "MECANUM_MANUAL 0 0 0", "MECANUM_MANUAL 0 60 0", "MECANUM_KEEP"])

    def test_expired_manual_command_sends_neutral_instead_of_motion(self):
        link, fake, now = self.make_manual_link()
        link._supports_manual = True
        self.assertTrue(link.manual(60, 0, 0))
        now[0] += .16
        link._service(now[0])
        link._service(now[0])
        self.assertEqual(fake.sent, ["MECANUM_MANUAL 0 0 0"])
        self.assertFalse(link.manual_active)

    def test_emergency_stop_overrides_outstanding_release(self):
        link, fake, now = self.make_manual_link()
        link._supports_hold_release = True
        self.assertTrue(link.hold(20, 0, 0))
        link._service(now[0])
        link.stop(release=True)
        link._service(now[0])
        link.stop()
        link._service(now[0])
        self.assertEqual(fake.sent[-2:], ["STOP HOLD", "STOP"])
        link._handle_line("STOPPED hold_release", now[0])
        now[0] = 2.1
        self.assertFalse(link.hold_restarting)
        self.assertFalse(link.hold(20, 0, 0))
        link._handle_line("STOPPED command", now[0])
        self.assertFalse(link.hold(20, 0, 0))

    def test_old_firmware_receives_plain_stop_on_release(self):
        link, fake, now = self.make_manual_link()
        self.assertTrue(link.hold(20, 0, 0))
        link._service(now[0])
        link.stop(release=True)
        link._service(now[0])
        self.assertEqual(fake.sent[-1], "STOP")

    def test_manual_cooldown_rejection_does_not_retry_stale_input(self):
        link, fake, now = self.make_manual_link()
        self.assertTrue(link.hold(20, 0, 0))
        link._service(now[0])
        link._handle_line("ERROR wait 1 second after stop", now[0])
        self.assertFalse(link.holding)
        self.assertTrue(link.busy)
        now[0] = 2.1
        self.assertFalse(link.hold(20, 0, 0, renew=True))
        link._service(now[0])
        self.assertEqual(fake.sent, ["MECANUM_HOLD 20 0 0"])
        self.assertTrue(link.hold(0, 20, 0))
        with self.assertRaisesRegex(ChassisError, "FAULT last=stall"):
            link._handle_line("FAULT last=stall", now[0])

    def test_expired_hold_command_is_replaced_with_stop(self):
        link, fake, now = self.make_manual_link()
        self.assertTrue(link.hold(20, 0, 0))
        now[0] = 1.2
        link._service(now[0])
        self.assertFalse(link.holding)
        link._service(now[0])
        self.assertEqual(fake.sent, ["STOP"])

    def test_strict_link_distinguishes_health_report_from_a_fault(self):
        link, fake = self.make_link(strict=True, layout="CBDA 1 1 1 1")
        link.start()
        try:
            self.assertTrue(link.wait_ready(3.0))
            self.assertTrue(wait_until(lambda: "FAULT none" in link.events))
            self.assertTrue(wait_until(lambda: not link.busy))
            self.assertIsNone(link.error)
            self.assertTrue(link.pulse(20, 0, 0, 100))
            self.assertTrue(wait_until(lambda: "MECANUM 20 0 0 100" in fake.sent))
            fake._emit("FAULT last=stall")
            self.assertTrue(wait_until(lambda: fake.closed))
            self.assertEqual(link.error, "FAULT last=stall")
            self.assertFalse(link.ready)
            self.assertIn("STOP", fake.sent)
        finally:
            link.close()

    def test_pulse_sends_mecanum_and_blocks_second(self):
        link, fake = self.make_link()
        link.start()
        try:
            self.assertTrue(link.wait_ready(3.0))
            self.assertTrue(link.pulse(20, 10, 0, 120))
            self.assertTrue(wait_until(lambda: "MECANUM 20 10 0 120" in fake.sent))
            self.assertTrue(link.busy)
            self.assertFalse(link.pulse(10, 0, 0, 100))
            self.assertTrue(wait_until(lambda: not link.busy, 3.0))
            self.assertTrue(link.pulse(0, 0, 15, 100))
        finally:
            link.close()

    def test_stop_preempts_and_keeps_cooldown(self):
        link, fake = self.make_link()
        link.start()
        try:
            self.assertTrue(link.wait_ready(3.0))
            self.assertTrue(link.pulse(30, 0, 0, 400))
            self.assertTrue(wait_until(lambda: "MECANUM 30 0 0 400" in fake.sent))
            link.stop()
            self.assertTrue(wait_until(lambda: "STOP" in fake.sent))
            self.assertFalse(link.pulse(10, 0, 0, 100))
            self.assertTrue(wait_until(lambda: not link.busy, 3.0))
        finally:
            link.close()

    def test_parked_ignores_the_cooldown_after_the_stop_receipt(self):
        """parked 只看「是否还在动/有未确认停车」，不含冷却；busy 才含冷却。"""
        now = [1.]
        link = ChassisLink("FAKE", clock=lambda: now[0], strict=True)
        peer = FakeFirmware()
        link._device = peer
        link._phase = "CAPS"
        link._handle_line(CHASSIS_CAPS, now[0])
        link._handle_line("LAYOUT CONFIGURED=1 ORDER=ADBC SIGNS=1,1,1,1 TYPE=X", now[0])
        link._handle_line("STOPPED ALL", now[0])
        self.assertTrue(link.ready)
        link.stop()
        link._service(now[0])
        self.assertFalse(link.parked)          # STOP 已发出，回执未到
        link._handle_line("STOPPED command", now[0])
        self.assertTrue(link.parked)           # 回执到了，可以立刻认定停车
        self.assertTrue(link.busy)             # 但冷却仍在计时

    def test_bad_values_raise(self):
        link, _ = self.make_link()
        with self.assertRaises(ValueError):
            link.pulse(101, 0, 0, 100)
        with self.assertRaises(ValueError):
            link.pulse(10, 0, 0, 0)
        with self.assertRaises(ValueError):
            link.pulse(10.5, 0, 0, 100)

    def test_close_sends_stop_and_closes(self):
        link, fake = self.make_link()
        link.start()
        self.assertTrue(link.wait_ready(3.0))
        link.close()
        self.assertIn("STOP", fake.sent)
        self.assertTrue(fake.closed)
        self.assertFalse(link.ready)


class StreamDedupTest(unittest.TestCase):
    """目标不变时不重发：蓝牙 SPP 每次写都有毫秒级延迟，30 Hz 重复写会顶死回包。"""

    def setUp(self):
        self.now = 1.
        self.peer = FakeFirmware()
        self.link = ChassisLink("FAKE", clock=lambda: self.now, strict=True,
                                require_full_pwm=True, stream_pipeline=True, renew_stream=True)
        self.link._device = self.peer
        self.link._phase = "CAPS"
        self.link._handle_line(STREAM_CAPS, self.now)
        self.link._handle_line(FULL_PWM_STREAM_CAPS, self.now)
        self.link._handle_line(CHASSIS_CAPS, self.now)
        self.link._handle_line("LAYOUT CONFIGURED=1 ORDER=ADBC SIGNS=1,1,1,1 TYPE=X", self.now)
        self.link._handle_line("STOPPED ALL", self.now)

    def tx(self):
        return [line for line in self.peer.sent if line.startswith("MECANUM_STREAM")]

    def test_identical_targets_are_not_resent_at_30_hz(self):
        for tick in range(30):                     # 1 s、30 Hz
            self.now = 1. + tick / 30.
            self.assertTrue(self.link.stream(0, 0, 62, valid_until=self.now + .3))
            self.link._service(self.now)
            self.link._handle_line("STREAM_OK", self.now)
        # 去重前是 30 条；现在只剩续期本身（约 1 s / 续期间隔）。
        self.assertLessEqual(len(self.tx()), int(1. / STREAM_RENEW_INTERVAL_S) + 2)

    def test_a_changed_target_is_sent_immediately(self):
        self.link.stream(0, 0, 62, valid_until=1.3)
        self.link._service(self.now)
        self.link._handle_line("STREAM_OK", self.now)
        first = len(self.tx())
        self.now = 1.02
        self.link.stream(65, 2, 0, valid_until=1.32)   # 换了目标
        self.link._service(self.now)
        self.link._handle_line("STREAM_OK", self.now)
        self.assertEqual(len(self.tx()), first + 1)
        self.assertTrue(self.tx()[-1].startswith("MECANUM_STREAM 65 2 0"))

    def test_dedup_still_keeps_the_lease_alive(self):
        self.link.stream(0, 0, 62, valid_until=1.30)
        self.link._service(self.now)
        self.link._handle_line("STREAM_OK", self.now)
        for tick in range(1, 6):
            self.now = 1. + tick * STREAM_RENEW_INTERVAL_S
            self.assertTrue(self.link.stream(0, 0, 62, valid_until=self.now + .3))
            self.link._service(self.now)
            self.link._handle_line("STREAM_OK", self.now)
        # 一直在续期，不该被租期守卫停车。
        self.assertNotIn("STOP", self.peer.sent)


    def test_short_leases_do_not_turn_every_frame_into_a_write(self):
        """画面延迟大时租期只有 60–130 ms，不能因此每帧都写一条。

        2026-12-01 07:18 那局：`frame_age_ms` 平均 165 ms、58.8% 的帧超过
        150 ms，于是租期长期达不到 150 ms 上限。旧实现在这种情况下不排续期，
        去重条件（要求续期链已排好）永远不成立，每条新画面都写一条新指令，
        实测 17–22 Hz，最终把蓝牙回包顶死、590 s 彻底失联。
        """
        # 真实时序：11 Hz 画面、延迟 165 ms，目标全程不变。
        writes = 0
        for i in range(30):
            self.now = 1.0 + i / 11.
            before = len(self.tx())
            self.assertTrue(self.link.stream(0, 0, 62, valid_until=self.now + .185))
            self.link._service(self.now)
            writes += len(self.tx()) - before
            if self.link._stream_reply_by is not None and self.now >= self.link._stream_reply_by:
                self.link._handle_line("STREAM_OK", self.now)
        # 30 帧约 2.7 s：按 75 ms 续期节奏约 36 次上限，绝不该到 60+ 次。
        # 旧行为是 30 条（每帧一条）且租期被反复撞短。
        self.assertLessEqual(writes, 40)
        self.assertNotIn("STOP", self.peer.sent)      # 全程不该被租期守卫停车

    def test_repeated_holds_do_not_resend_stop_while_already_parked(self):
        """已经停稳后，策略连续判 HOLD 不该反复发 STOP。

        2026-12-01 09:10 那局：45 条 STOP、其中 34 条紧跟着一条 STREAM，
        是「停一下、动一下」的抖动。蓝牙 SPP 每次往返都有毫秒级延迟，
        这些多余的往返正是把链路压垮、最终断连的原因。
        """
        self.link.stream(0, 0, 62, valid_until=1.30)
        self.link._service(self.now)
        self.link._handle_line("STREAM_OK", self.now)
        before = len([line for line in self.peer.sent if line == "STOP"])
        # 策略连续 6 帧判 HOLD（中间没有新指令，车只动过一次）。
        for tick in range(6):
            self.now = 1.05 + tick * .15
            self.link.stop(dedupe=True)
            self.link._service(self.now)
            if tick == 0:
                self.link._handle_line("STOPPED command", self.now)
        after = len([line for line in self.peer.sent if line == "STOP"])
        self.assertEqual(after - before, 1, '停稳后又重复发了 STOP')

    def test_a_one_shot_stop_is_never_deduped(self):
        """键盘松键、暂停、收尾这些一次性停车必须真的发出去（dedupe 默认关闭）。"""
        self.link.stream(0, 0, 62, valid_until=1.30)
        self.link._service(self.now)
        self.link._handle_line("STREAM_OK", self.now)
        self.link.stop()
        self.link._service(self.now)
        self.link._handle_line("STOPPED command", self.now)
        before = len([line for line in self.peer.sent if line == "STOP"])
        # 已经停稳，但这次是不带去重的一次性停车：仍然必须发出。
        self.link.stop()
        self.link._service(self.now)
        after = len([line for line in self.peer.sent if line == "STOP"])
        self.assertEqual(after - before, 1, '一次性 STOP 被误去重了')

    def test_a_new_target_rearms_the_stop(self):
        """车真的又动起来之后，下一次 HOLD 必须照常发 STOP（安全不能省）。"""
        stops = 0
        for round_ in range(4):
            self.now = 1.0 + round_ * .5
            self.link.stream(0, 0, 62, valid_until=self.now + .3)
            self.link._service(self.now)
            self.link._handle_line("STREAM_OK", self.now)
            self.now += .1
            self.link.stop()
            self.link._service(self.now)
            self.link._handle_line("STOPPED command", self.now)
            stops += 1
        self.assertEqual(len([line for line in self.peer.sent if line == "STOP"]), stops)

    def test_the_first_stop_after_connecting_is_never_suppressed(self):
        """刚握手、还没停过的时候，第一次 STOP 必须发出去（确认底盘已停）。"""
        self.link.stop()
        self.link._service(self.now)
        self.assertIn("STOP", self.peer.sent)

    def test_deduped_stop_cancels_an_unsent_pending_stream_command(self):
        """已停稳后主线程刚排入 stream() 但尚未写出时，stop(dedupe=True) 必须取消它。"""
        self.link.stream(0, 0, 62, valid_until=1.30)
        self.link._service(self.now)
        self.link._handle_line("STREAM_OK", self.now)
        self.link.stop()
        self.link._service(self.now)
        self.link._handle_line("STOPPED command", self.now)

        before_stream = len(self.tx())
        before_stop = len([line for line in self.peer.sent if line == "STOP"])
        self.now = 1.15
        self.assertTrue(self.link.stream(65, 0, 0, valid_until=1.45))
        # 串口线程尚未写出，主线程立即判定 HOLD 并调用 dedupe 停车。
        self.link.stop(dedupe=True)
        self.link._service(self.now)
        self.assertEqual(len(self.tx()), before_stream, '已被 HOLD 取消的待发流指令仍被写出')
        after_stop = len([line for line in self.peer.sent if line == "STOP"])
        self.assertEqual(after_stop - before_stop, 1)

    def test_stream_dedupe_discards_a_superseded_pending_target(self):
        """从 A 改排 B（未写出）又切回 A 时，去重分支必须撤销排队中的 B。"""
        self.assertTrue(self.link.stream(65, 0, 0, valid_until=1.35))
        self.link._service(self.now)
        self.link._handle_line("STREAM_OK", self.now)

        self.now = 1.02
        self.assertTrue(self.link.stream(0, 0, 62, valid_until=1.35))
        self.assertTrue(self.link.stream(65, 0, 0, valid_until=1.40))
        self.link._service(self.now)
        self.assertFalse(any(line.startswith("MECANUM_STREAM 0 0 62 ") for line in self.tx()),
                         f'被覆盖的旧目标 B 仍被写出: {self.tx()}')

    def test_a_short_lease_still_renews_and_keeps_stop_inside_the_lease(self):
        """短租期也要排续期，但 stop_at 必须仍落在本次租期内。

        2026-12-01 03:49 那局 9 次暂停全是「去重把 stop_at 一起往后推，守卫
        落在真实租期之后，看门狗先超时」。这里固化的是**安全前提**：无论续期
        怎么排，stop_at 都不许晚于本次租期。

        2026-12-01 07:18 那局暴露了另一个方向的问题：旧实现只在租期刚好用满
        150 ms 时才排续期，而画面延迟大时（实测 58.8% 的帧 frame_age > 150 ms）
        租期长期只有 60–130 ms，于是续期链永远为空、去重永远不生效，写入密度
        涨到 17–22 Hz，最终把蓝牙回包顶死。现在续期固定按
        `STREAM_RENEW_INTERVAL_S` 的节奏排，与单次租期长短解耦。
        """
        self.link.stream(0, 0, 62, valid_until=1.10)      # send_by=1.06，租期 60 ms
        self.link._service(1.0)
        self.assertEqual(len(self.tx()), 1)
        self.assertLessEqual(int(self.tx()[-1].split()[-1]), 60)
        renewal = self.link._stream_renewal
        self.assertIsNotNone(renewal[2])                  # 短租期同样排续期
        # 安全前提：stop_at 落在本次真实租期之内，给 STOP 留出余量。
        self.assertLess(renewal[3], 1.0 + .060 + 1e-9)
        # 去重只延长「允许再发」的时刻，绝不推后 stop_at。
        self.now = 1.02
        self.assertTrue(self.link.stream(0, 0, 62, valid_until=1.12))
        self.assertAlmostEqual(self.link._stream_renewal[3], renewal[3], places=6)

    def test_the_guard_still_stops_inside_the_real_lease_after_dedup(self):
        """去重只延长「允许续期的截止时刻」，不能把 STOP 推到租期之外。"""
        txs = []
        real_write = self.link._write_line

        def record(device, command):
            if command.startswith("MECANUM_STREAM "):
                txs.append((self.now, int(command.split()[-1])))
            real_write(device, command)

        self.link._write_line = record
        for tick in range(30):                            # 30 Hz 重复同一目标 1 s
            self.now = 1. + tick / 30.
            self.link.stream(0, 0, 62, valid_until=self.now + .3)
            self.link._service(self.now)
            self.link._handle_line("STREAM_OK", self.now)
        stopped_at = None
        for tick in range(1, 120):
            self.now = 1.0 + 1.0 + tick / 60.
            self.link._service(self.now)
            if self.peer.sent[-1] == "STOP":
                stopped_at = self.now
                break
        self.assertIsNotNone(stopped_at, "停止输入后没有自己停车")
        last_at, lease = txs[-1]
        # 关键不变量：STOP 必须早于最后一条指令的租期到期，否则固件看门狗先超时。
        self.assertLess(stopped_at, last_at + lease / 1000)


class ShortDriveCadenceTest(unittest.TestCase):
    """菜单 10 的短驱动：视觉一帧约 110 ms，租约守卫不能每帧都抢在画面更新前停车。

    2026-12-01 02:08 的实机日志里，SHORT_LEASE_S=80 ms 让每条 MECANUM_STREAM
    在 30–40 ms 后就被 `lease guard: STOP` 拦下，车只得到几十毫秒的脉冲，
    任务因此反复判定「路线进度停滞 / 预测净空不足」。
    """

    def setUp(self):
        self.now = 1.
        self.peer = FakeFirmware()
        self.link = ChassisLink("FAKE", clock=lambda: self.now, strict=True,
                                require_full_pwm=True, stream_pipeline=True, renew_stream=True)
        self.link._device = self.peer
        self.link._phase = "CAPS"
        self.link._handle_line(STREAM_CAPS, self.now)
        self.link._handle_line(FULL_PWM_STREAM_CAPS, self.now)
        self.link._handle_line(CHASSIS_CAPS, self.now)
        self.link._handle_line("LAYOUT CONFIGURED=1 ORDER=ADBC SIGNS=1,1,1,1 TYPE=X", self.now)
        self.link._handle_line("STOPPED ALL", self.now)

    def frame(self, at, duty=(65, 2, 0)):
        """run_task 的短驱动：valid_until = after_plan + SHORT_LEASE_S + 40 ms。"""
        self.now = at
        self.assertTrue(self.link.stream(*duty, valid_until=at + .24))
        self.link._service(self.now)
        self.link._handle_line("STREAM_OK", self.now)

    def test_frames_every_110_ms_never_trigger_the_lease_guard(self):
        self.frame(1.00)
        for at in (1.055, 1.11, 1.165, 1.20):
            self.frame(at)
            self.assertNotIn("STOP", self.peer.sent)
        self.assertTrue(self.peer.sent[-1].startswith("MECANUM_STREAM 65 2 0 "))

    def test_a_missing_frame_stops_before_the_firmware_watchdog(self):
        self.frame(1.00)
        self.now = 1.10
        self.link._service(self.now)
        self.assertTrue(self.peer.sent[-1].startswith("MECANUM_STREAM "))
        self.now = 1.205
        self.link._service(self.now)
        self.assertEqual(self.peer.sent[-1], "STOP")
        # STOP 必须早于 send_by（最后允许的续期时刻），否则固件会先报 stream_timeout。
        self.assertLess(self.now, 1.00 + .24)

    def test_an_80_ms_lease_is_stopped_before_the_car_can_move(self):
        """回归证据：旧值 80 ms 时守卫在发车约 30 ms 后就 STOP，电机根本没转起来。"""
        self.now = 1.00
        self.assertTrue(self.link.stream(65, 2, 0, valid_until=1.0 + .12))
        self.link._service(self.now)
        self.assertLessEqual(int(self.peer.sent[-1].split()[-1]), 80)
        self.now = 1.045
        self.link._service(self.now)
        self.assertEqual(self.peer.sent[-1], "STOP")


class HandshakeFailureTest(unittest.TestCase):
    def test_partial_caps_is_retried_before_claiming_control(self):
        class PartialCapsFirmware(FakeFirmware):
            owner_until = 0.0

            @property
            def in_waiting(self):
                return len(self._rx)

            def read(self, count):
                count = min(count, 31)
                data = bytes(self._rx[:count])
                del self._rx[:count]
                return data

            def _handle(self, line):
                now = time.time()
                if line == "MODE CHASSIS" or (line == "PING" and now < self.owner_until):
                    self.owner_until = now + .4
                if line == "CAPS":
                    self._emit(STREAM_CAPS)
                    self._emit(FULL_PWM_STREAM_CAPS)
                    if self.sent.count("CAPS") > 1:
                        self._emit(CHASSIS_CAPS)
                elif line.startswith("LAYOUT ") and now >= self.owner_until:
                    self._emit("ERROR select MODE before control")
                else:
                    super()._handle(line)

        peer = PartialCapsFirmware()
        link = ChassisLink("FAKE", serial_factory=lambda **_: peer, strict=True,
                           require_full_pwm=True, heartbeat_s=.1)
        link.start()
        try:
            self.assertTrue(link.wait_ready(2))
            self.assertEqual(peer.sent[:peer.sent.index("MODE CHASSIS")], ["WHO", "CAPS", "CAPS"])
            self.assertFalse(peer.closed)
        finally:
            link.close()

    def test_lost_layout_reply_is_retried_on_the_open_port(self):
        class DropsFirstLayoutReply(FakeFirmware):
            def _handle(self, line):
                if not line.startswith("LAYOUT ") or self.sent.count(line) > 1:
                    super()._handle(line)

        peer = DropsFirstLayoutReply()
        link = ChassisLink("FAKE", serial_factory=lambda **_: peer, strict=True, heartbeat_s=.2)
        link.start()
        try:
            self.assertTrue(link.wait_ready(2))
            self.assertEqual(peer.sent.count("LAYOUT ADBC 1 1 1 1"), 2)
            self.assertEqual(peer.sent.count("MODE CHASSIS"), 1)
            self.assertFalse(peer.closed)
        finally:
            link.close()

    def test_a_retry_waits_for_the_previous_open_to_release_the_port(self):
        opening, release, retry_opened = Event(), Event(), Event()
        first_peer, retry_peer = FakeFirmware(), FakeFirmware()

        def slow_open(**_):
            opening.set()
            release.wait(2)
            return first_peer

        def open_retry(**_):
            retry_opened.set()
            return retry_peer

        previous = ChassisLink("COM_TEST", serial_factory=slow_open)
        retry = ChassisLink("com_test", serial_factory=open_retry)
        previous.start()
        try:
            self.assertTrue(opening.wait(1))
            previous.close()
            retry.start()
            self.assertFalse(retry_opened.wait(.1))
            release.set()
            self.assertTrue(retry.wait_ready(1))
            self.assertTrue(first_peer.closed)
            self.assertEqual(first_peer.sent, [])
        finally:
            release.set()
            previous.close()
            retry.close()

    def test_lost_mode_during_layout_restarts_the_handshake_in_place(self):
        class LosesModeOnce(FakeFirmware):
            def _handle(self, line):
                if line.startswith("LAYOUT ") and self.sent.count(line) == 1:
                    self._emit("ERROR select MODE before control")
                else:
                    super()._handle(line)

        peer = LosesModeOnce()
        link = ChassisLink("FAKE", serial_factory=lambda **_: peer, strict=True)
        link.start()
        try:
            self.assertTrue(link.wait_ready(1))
            self.assertEqual(peer.sent.count("MODE CHASSIS"), 2)
            self.assertFalse(peer.closed)
        finally:
            link.close()

    def test_a_lost_initial_who_is_retried_on_the_same_port(self):
        class DropsFirstWho(FakeFirmware):
            def _handle(self, line):
                if line != "WHO" or self.sent.count("WHO") > 1:
                    super()._handle(line)

        peer = DropsFirstWho()
        link = ChassisLink("FAKE", serial_factory=lambda **_: peer)
        link.start()
        try:
            self.assertTrue(link.wait_ready(2))
            self.assertEqual(peer.sent[:3], ["WHO", "WHO", "CAPS"])
        finally:
            link.close()

    def test_serial_open_returning_after_cancellation_never_sends_a_command(self):
        fake = FakeFirmware()

        def open_serial(**_):
            link._stop_event.set()
            return fake

        link = ChassisLink("FAKE", serial_factory=open_serial)
        link._run()
        self.assertTrue(fake.closed)
        self.assertEqual(fake.sent, [])

    def test_keyboard_uses_ping_for_heartbeat_after_the_initial_status(self):
        class ManualFirmware(FakeFirmware):
            def _handle(self, line):
                if line == "CAPS":
                    self._emit(MANUAL_CAPS)
                super()._handle(line)

        fake = ManualFirmware()
        link = ChassisLink("FAKE", serial_factory=lambda **_: fake,
                           strict=True, require_manual=True, heartbeat_s=.05)
        link.start()
        try:
            self.assertTrue(link.wait_ready(1))
            self.assertTrue(wait_until(lambda: fake.sent.count("PING") >= 2, timeout=1))
            self.assertEqual(fake.sent.count("STATUS"), 1)
        finally:
            link.close()

    def test_unresponsive_device_times_out(self):
        class Silent:
            def write(self, data):
                return len(data)

            def readline(self):
                return b""

            def close(self):
                pass

        link = ChassisLink("FAKE", serial_factory=lambda **_: Silent(),
                           connect_timeout_s=30.0, heartbeat_s=0.05)
        link.start()
        try:
            with self.assertRaisesRegex(ChassisError, "一条回包都没收到"):
                link.wait_ready(0.5)
        finally:
            link.close()

    def test_timeout_reports_the_phase_it_stalled_in(self):
        class StallsAfterWho:
            """回 WHO，但不回 CAPS，卡在申请控制权前。"""

            def __init__(self):
                self.rx = b"UNIFIED_ROBOT 1 mode=DRY_RUN\r\n"

            def write(self, data):
                return len(data)

            def readline(self):
                line, self.rx = self.rx, b""
                return line

            def close(self):
                pass

        link = ChassisLink("FAKE", serial_factory=lambda **_: StallsAfterWho(),
                           connect_timeout_s=30.0, heartbeat_s=0.05)
        link.start()
        try:
            with self.assertRaisesRegex(ChassisError, "停在 CAPS_BEFORE_MODE 阶段，已收到 1 条回包"):
                link.wait_ready(0.5)
        finally:
            link.close()


class IntegrationTest(unittest.TestCase):
    """链路 + 控制律：假固件在环，验证“一拍一停”的完整时序。"""

    def test_pulse_loop_reaches_target(self):
        from nav_servo import PoseServo, ServoConfig, SimChassis, plan_step

        config = ServoConfig(max_percent=30, min_pulse_ms=80, max_pulse_ms=200)
        servo = PoseServo(300, 260, 0, config)
        sim = SimChassis(150, 200, 90, config)
        fake = FakeFirmware()
        link = ChassisLink("FAKE", serial_factory=lambda **_: fake, heartbeat_s=0.05,
                           cooldown_s=0.02, connect_timeout_s=3.0)
        link.start()
        clock = 0.0
        try:
            self.assertTrue(link.wait_ready(3.0))
            for _ in range(60):
                step = plan_step(sim.pose, 0.0, clock, servo)
                if step.action != "pulse":
                    self.assertEqual(step.action, "done")
                    break
                command = step.command
                self.assertTrue(link.pulse(command.forward, command.left,
                                           command.ccw, command.ms))
                self.assertTrue(wait_until(
                    lambda: fake.sent[-1].startswith("MECANUM") and len(fake.sent) > 5, 2.0))
                sim.pulse(command.forward, command.left, command.ccw, command.ms)
                clock += command.ms / 1000.0
                self.assertTrue(wait_until(lambda: not link.busy, 2.0))
            else:
                self.fail("60 拍内未到达")
            error = math.hypot(300 - sim.pose.x_mm, 260 - sim.pose.y_mm)
            self.assertLessEqual(error, config.pos_tol_mm + 1e-6)
        finally:
            link.close()


class CapsCacheTest(unittest.TestCase):
    """CAPS 是蓝牙握手唯一的大突发包，用缓存跳过它；缓存绝不能挡住握手。"""

    def make_peer(self, **caps):
        class CachedCapsFirmware(FakeFirmware):
            def _handle(self, line):
                if line == "CAPS":
                    self._emit(STREAM_CAPS)
                    self._emit(FULL_PWM_STREAM_CAPS)
                super()._handle(line)

        for name, value in caps.items():
            setattr(CachedCapsFirmware, name, value)
        return CachedCapsFirmware()

    def make_link(self, peer, folder, **kwargs):
        options = dict(serial_factory=lambda **_: peer, strict=True,
                       require_full_pwm=True, heartbeat_s=.05,
                       caps_cache=Path(folder) / "caps.json")
        options.update(kwargs)
        return ChassisLink("COM6", **options)

    def test_the_first_handshake_asks_for_caps_and_the_second_skips_it(self):
        with TemporaryDirectory() as folder:
            first = self.make_peer()
            link = self.make_link(first, folder)
            link.start()
            try:
                self.assertTrue(link.wait_ready(2))
                self.assertIn("CAPS", first.sent)
                self.assertFalse(link.caps_from_cache)
            finally:
                link.close()
            self.assertTrue((Path(folder) / "caps.json").is_file())

            second = self.make_peer()
            link = self.make_link(second, folder)
            link.start()
            try:
                self.assertTrue(link.wait_ready(2))
                # 握手只剩小包，完全不碰 456 字节的 CAPS 突发。
                self.assertNotIn("CAPS", second.sent)
                self.assertEqual(second.sent[:4], ["WHO", "MODE CHASSIS",
                                                   "LAYOUT ADBC 1 1 1 1", "STATUS"])
                self.assertTrue(link.caps_from_cache)
                self.assertTrue(link.ready)
            finally:
                link.close()

    def test_a_cache_that_cannot_satisfy_the_requirements_falls_back_to_caps(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / "caps.json"
            # 缓存自称没有 100% 直接 PWM 的固件能力，与 require_full_pwm 冲突。
            path.write_text(json.dumps({"COM6": {"saved_at": time.time(), "lines": [
                "CAPS MOTORS=ABCD PINS=FOUR_V1", CHASSIS_CAPS]}}), encoding="utf-8")
            peer = self.make_peer()
            link = self.make_link(peer, folder)
            link.start()
            try:
                self.assertTrue(link.wait_ready(2))
                self.assertIn("CAPS", peer.sent)      # 退回完整查询
                self.assertFalse(link.caps_from_cache)
                self.assertIsNotNone(link.caps_cache_miss)   # 记下为什么不用缓存
                self.assertTrue(link.ready)
            finally:
                link.close()

    def test_a_partial_cache_is_never_used(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / "caps.json"
            # 只收到前半段（实测就是这么丢的）：没有 CHASSIS_CAPS，不能用。
            path.write_text(json.dumps({"COM6": {"saved_at": time.time(), "lines": [
                "CAPS MOTORS=ABCD PINS=FOUR_V2"]}}), encoding="utf-8")
            peer = self.make_peer()
            link = self.make_link(peer, folder)
            link.start()
            try:
                self.assertTrue(link.wait_ready(2))
                self.assertIn("CAPS", peer.sent)
                self.assertFalse(link.caps_from_cache)
            finally:
                link.close()

    def test_an_expired_or_foreign_port_cache_is_ignored(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / "caps.json"
            path.write_text(json.dumps({
                "COM6": {"saved_at": time.time() - CAPS_CACHE_TTL_S - 1, "lines": [
                    "CAPS MOTORS=ABCD PINS=FOUR_V2", CHASSIS_CAPS]},
                "COM9": {"saved_at": time.time(), "lines": [
                    "CAPS MOTORS=ABCD PINS=FOUR_V2", CHASSIS_CAPS]}}), encoding="utf-8")
            peer = self.make_peer()
            link = self.make_link(peer, folder)
            link.start()
            try:
                self.assertTrue(link.wait_ready(2))
                self.assertIn("CAPS", peer.sent)
                self.assertFalse(link.caps_from_cache)
            finally:
                link.close()

    def test_an_unreadable_cache_file_never_blocks_the_handshake(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / "caps.json"
            path.write_text("{not json", encoding="utf-8")
            peer = self.make_peer()
            link = self.make_link(peer, folder)
            link.start()
            try:
                self.assertTrue(link.wait_ready(2))
                self.assertIn("CAPS", peer.sent)
                self.assertTrue(link.ready)
            finally:
                link.close()

    def test_a_stale_cache_is_dropped_after_a_failed_cached_handshake(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / "caps.json"
            path.write_text(json.dumps({"COM6": {"saved_at": time.time(), "lines": [
                "CAPS MOTORS=ABCD PINS=FOUR_V2", CHASSIS_CAPS,
                FULL_PWM_STREAM_CAPS]}}), encoding="utf-8")

            class RejectsLayout(FakeFirmware):
                def _handle(self, line):
                    if line.startswith("LAYOUT "):
                        self._emit("ERROR stop before changing layout")
                        return
                    super()._handle(line)

            link = self.make_link(RejectsLayout(), folder)
            link.start()
            try:
                with self.assertRaises(ChassisError):
                    link.wait_ready(2)
            finally:
                link.close()
            # 走缓存却没能到 READY：缓存被丢掉，下次重新查完整能力。
            entries = json.loads(path.read_text(encoding="utf-8"))
            self.assertNotIn("COM6", entries)

    def test_fake_ports_never_touch_the_real_cache(self):
        link = ChassisLink("FAKE", caps_cache=False)
        self.assertIsNone(link._cache_file())
        # 默认位置也只对实机端口启用，避免离线测试污染本机缓存。
        self.assertIsNone(ChassisLink("FAKE")._cache_file())
        self.assertIsNotNone(ChassisLink("COM6")._cache_file())


class BluetoothPortFilterTest(unittest.TestCase):
    """COM7 是 Windows 给 SPP 服务建的空占位端口，必须排除。

    2026-12-01 07:18 那局的回归：COM6 短暂打不开后「换端口重试」换到了
    COM7，而 COM7 背后没有设备——打开不报错、每次写都 `Write timeout`，
    于是自动重连次数在一个死端口上被耗光。
    """

    REAL = ("COM6", "BTHENUM\\{00001101-0000-1000-8000-00805F9B34FB}_LOCALMFG&0046"
                    "\\A&37C18D5E&0&2CBCBB9F962E_C00000000")
    PLACEHOLDER = ("COM7", "BTHENUM\\{00001101-0000-1000-8000-00805F9B34FB}_LOCALMFG&0000"
                          "\\A&37C18D5E&0&000000000000_00000006")

    def fake_comports(self, *pairs):
        class Port:
            def __init__(self, device, hwid):
                self.device, self.hwid = device, hwid
        return [Port(device, hwid) for device, hwid in pairs]

    def test_the_zero_mac_placeholder_port_is_excluded(self):
        from serial.tools import list_ports as real
        with mock.patch.object(real, "comports",
                               return_value=self.fake_comports(self.REAL, self.PLACEHOLDER)):
            self.assertEqual(bluetooth_ports(), ["COM6"])

    def test_a_real_mac_port_is_kept(self):
        from serial.tools import list_ports as real
        with mock.patch.object(real, "comports", return_value=self.fake_comports(self.REAL)):
            self.assertEqual(bluetooth_ports(), ["COM6"])

    def test_only_placeholders_yields_nothing(self):
        """只剩空占位端口时宁可返回空，让上层继续用配置端口。"""
        from serial.tools import list_ports as real
        with mock.patch.object(real, "comports",
                               return_value=self.fake_comports(self.PLACEHOLDER)):
            self.assertEqual(bluetooth_ports(), [])

    def test_non_bluetooth_ports_are_ignored(self):
        from serial.tools import list_ports as real
        with mock.patch.object(real, "comports", return_value=self.fake_comports(
                ("COM3", "USB VID:PID=1A86:7523"), self.REAL)):
            self.assertEqual(bluetooth_ports(), ["COM6"])

    def test_two_real_ports_are_both_kept(self):
        other = ("COM9", "BTHENUM\\{00001101-0000-1000-8000-00805F9B34FB}_LOCALMFG&0046"
                         "\\A&37C18D5E&0&AABBCCDDEEFF_C00000000")
        from serial.tools import list_ports as real
        with mock.patch.object(real, "comports",
                               return_value=self.fake_comports(self.REAL, other,
                                                               self.PLACEHOLDER)):
            self.assertEqual(bluetooth_ports(), ["COM6", "COM9"])


class TelemetryTest(unittest.TestCase):
    """20 Hz 遥测解析：主机唯一能看到的轮速来源。

    比赛用开环 `MECANUM_STREAM`，固件原本在开环下不测速，TLM 实测列全是 0，
    主机拿不到任何轮速（做不了打滑检测，也标不出「占空比→轮速」）。
    """

    def setUp(self):
        self.now = 1.
        self.link = ChassisLink("FAKE", clock=lambda: self.now)

    def test_a_well_formed_line_is_parsed(self):
        self.link._handle_line(
            "TLM 1234 3000 3000 3000 3000 2900 3050 3100 2950 68 4 4 68", self.now)
        self.assertEqual(self.link.telemetry,
                         (1234, 3000, 3000, 3000, 3000, 2900, 3050, 3100, 2950, 68, 4, 4, 68))
        self.assertEqual(self.link.wheel_speed(), (2900, 3050, 3100, 2950))

    def test_a_bad_line_is_dropped_without_raising(self):
        """遥测是观测数据，坏一行不能把链路判死（strict 也不抛）。"""
        self.link._handle_line("TLM 1 2 3", self.now)
        self.link._handle_line("TLM a b c d e f g h i j k l m", self.now)
        self.assertIsNone(self.link.telemetry)
        self.link._handle_line(
            "TLM 9 0 0 0 0 100 100 100 100 68 4 4 68", self.now)
        self.assertEqual(self.link.wheel_speed(), (100, 100, 100, 100))

    def test_telemetry_is_requested_after_the_handshake(self):
        """固件默认关遥测、模式切换也会关，所以握手完成时要显式打开一次。"""
        sent = []
        peer = FakeFirmware()
        self.link._device = peer
        self.link._telemetry_enabled = True
        self.link._phase = "STATUS"
        self.link._handle_line("STOPPED ALL", self.now)
        self.assertTrue(self.link.ready)
        self.assertIn("TELEM 1", peer.sent)

    def test_telemetry_is_not_requested_unless_asked(self):
        self.assertNotIn("TELEM 1", self.link.events)
        self.assertFalse(self.link._telemetry_enabled)


class SlipMonitorTest(unittest.TestCase):
    """打滑/空转/被顶住检测：用同占空比档位的历史中位数做相对判据。"""

    def setUp(self):
        self.monitor = SlipMonitor()

    def feed(self, speeds, duty=(68, 68, 68, 68), times=6):
        for _ in range(times):
            status = self.monitor.update(duty, speeds)
        return status

    def test_normal_rolling_is_not_flagged(self):
        status = self.feed((5000, 5000, 5000, 5000))
        self.assertEqual(set(status.values()), {"ok"})

    def test_a_spinning_wheel_is_flagged_as_slip(self):
        """轮子架空/地面太滑：同一占空比下轮速明显偏高。"""
        self.feed((5000, 5000, 5000, 5000))
        status = self.monitor.update((68, 68, 68, 68), (9000, 5000, 5000, 5000))
        self.assertEqual(status["A"], "slip")
        self.assertEqual(status["B"], "ok")

    def test_a_blocked_wheel_is_flagged_as_stall(self):
        """被墙/物块顶住：给了占空比但轮速几乎不涨。"""
        self.feed((5000, 5000, 5000, 5000))
        status = self.monitor.update((68, 68, 68, 68), (5000, 500, 5000, 5000))
        self.assertEqual(status["B"], "stall")

    def test_no_judgement_before_the_baseline_exists(self):
        """样本不足时不判，避免刚起步就误报。"""
        status = self.monitor.update((68, 68, 68, 68), (9000, 9000, 9000, 9000))
        self.assertEqual(set(status.values()), {"ok"})

    def test_below_the_deadband_is_idle_not_stall(self):
        """60% 以下轮子本来就可能不转，不能判成被顶住。"""
        status = self.monitor.update((60, 60, 60, 60), (0, 0, 0, 0))
        self.assertEqual(set(status.values()), {"idle"})
        self.assertEqual(self.monitor.describe(status), "")

    def test_abnormal_samples_do_not_poison_the_baseline(self):
        """打滑读数不能进样本，否则中位数被自己带歪、再也判不出来。"""
        self.feed((5000, 5000, 5000, 5000))
        for _ in range(10):
            self.monitor.update((68, 68, 68, 68), (9000, 5000, 5000, 5000))
        status = self.monitor.update((68, 68, 68, 68), (9000, 5000, 5000, 5000))
        self.assertEqual(status["A"], "slip")

    def test_describe_names_the_faulty_wheels(self):
        text = self.monitor.describe({"A": "slip", "B": "ok", "C": "stall", "D": "ok"})
        self.assertIn("A", text)
        self.assertIn("C", text)
        self.assertNotIn("B", text)
        self.assertEqual(self.monitor.describe({"A": "ok"}), "")

    def test_channel_pwm_maps_logical_wheels_to_firmware_abcd_order(self):
        # forward=80, ccw=20 -> 逻辑轮 (FL=60, FR=100, RL=60, RR=100)。
        # 实车轮位 CBDA：FL->C, FR->B, RL->D, RR->A -> (A=100, B=100, C=60, D=60)。
        self.assertEqual(channel_pwm(80, 0, 20, "CBDA 1 1 1 1"), (100, 100, 60, 60))
        self.assertEqual(channel_pwm(80, 0, 20, "CBDA"), (100, 100, 60, 60))
        self.assertEqual(channel_pwm(80, 0, 20, "CBDA 1 -1 1 -1"), (-100, -100, 60, 60))
        with self.assertRaises(ValueError):
            channel_pwm(80, 0, 0, "INVALID")


if __name__ == "__main__":
    unittest.main(verbosity=2)
