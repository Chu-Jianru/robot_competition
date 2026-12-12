"""ESP32 底盘串口链路：按 MECANUM_V2 协议握手、下发有界脉冲、维持心跳。

只负责传输与安全，不做视觉或闭环；控制律在 nav_servo.py。
协议来源：hardware/firmware/WHEEL_SPEED_V1/motor-bringup/src/main.cpp
- 上电默认 DRY_RUN，必须显式 MODE CHASSIS；
- 每次连接都要重新 LAYOUT（固件不写 Flash）；
- MECANUM <forward> <left> <ccw> <ms> 是定时开环动作，运行中拒绝新指令；
- 支持 CHASSIS_HOLD 的固件可用 MECANUM_HOLD 在同一方向上连续续期；
- 支持 CHASSIS_HOLD_RELEASE 的固件对正常松键只保留短暂停机间隔；其它动作约 1 s。
- 支持 CHASSIS_MANUAL 的固件直接更新键盘目标，零目标停车，MECANUM_KEEP 只续期。
- CHASSIS_STREAM 支持自主任务混控，短租期由带时限的新目标续期。
- 1.5 s 无 PING/STATUS 固件自行停车。

pyserial 只在真正打开串口时导入，离线测试可以注入假串口。
"""
from __future__ import annotations

import json
from pathlib import Path
import re
import threading
import time
from collections import deque

DEFAULT_LAYOUT = "ADBC 1 1 1 1"
CHASSIS_CAPS = "CHASSIS_CAPS API=MECANUM_V2 MIX=X UNITS=PERCENT FORWARD=UNIFIED"
HOLD_CAPS = "CHASSIS_HOLD LEASE_MS=250"
HOLD_RELEASE_CAPS = "CHASSIS_HOLD_RELEASE GUARD_MS=60"
HOLD_RELEASE_GUARD_S = 0.060
STOP_COMMANDS = ("STOP", "STOP HOLD")
MANUAL_CAPS = "CHASSIS_MANUAL LEASE_MS=250"
MANUAL_PREFIX = "MECANUM_MANUAL "
MANUAL_KEEP = "MECANUM_KEEP"
STREAM_CAPS = "CHASSIS_STREAM LEASE_MS=150"
FULL_PWM_STREAM_CAPS = "CHASSIS_PWM_STREAM MAX_DUTY=100"
STREAM_PREFIX = "MECANUM_STREAM "
SPEED_STREAM_CAPS = "CHASSIS_SPEED_STREAM LEASE_MS=150"
SPEED_STREAM_PREFIX = "SPEED_STREAM "
STREAM_MAX_MS = 150
STREAM_MIN_MS = 60
STREAM_SEND_MARGIN_S = .04
# 续期间隔：租期 150 ms 不变，续期从 50 ms 放宽到 75 ms（仍有 2 倍余量）。
# 配合 `stream()` 的目标去重，稳态下蓝牙每秒只写十几次，而不是三十多次——
# Windows 的 RFCOMM 小包写入延迟高，发得越密越容易顶死回包。
STREAM_RENEW_INTERVAL_S = .075
# 续期必须**排在租期守卫之前**：守卫在 `reply_by - STREAM_SEND_MARGIN_S` 那一刻
# 发 STOP。租期短于「续期间隔 + 停止余量」时（视觉一帧 110 ms、租期常年只有
# 60–135 ms，就是这么短），75 ms 的固定续期会被守卫抢先，于是每帧变成
# 「发一条 STREAM → 30–50 ms 后 STOP → 下一帧再 STREAM」。实机一局里这会让车
# 只得到几十毫秒的脉冲，还会让固件每停一次就回 `STOPPED` + 四条 `ENC`，把蓝牙
# 回包队列顶满（见 2026-12-01 10:12 那局）。这里把续期提前到守卫之前一点，
# 让「目标没变」的续期真正接上，而不是被守卫截断。
STREAM_RENEW_LEAD_S = .012
MAX_PULSE_MS = 60_000
MIN_WHEEL_PWM = 60
# 固件看门狗停车（`STOPPED stream_timeout` / `STOPPED link_timeout`）按可恢复处理。
WATCHDOG_WINDOW_S = 10.
WATCHDOG_STOP_LIMIT = 6
# 原地重握手正常只要几十毫秒；超过这个时间还没回到 READY，才判链路真的死了。
# 用它取代「看门狗频繁就判死」——后者会让车在能跑的时候被强行停下。
REARM_TIMEOUT_S = 2.5
WHO_RETRY_S = 0.4
MODE_RETRY_S = 0.4
MODE_RETRIES = 2
CAPS_RETRY_S = 1.2
CAPS_RETRIES = 2
CAPS_PHASES = ("CAPS_BEFORE_MODE", "CAPS")
LAYOUT_RETRY_S = .65
# CAPS 是整套协议里唯一的突发大包（固件分成 206 + 250 字节两次写，而
# BluetoothSerial 的 SPP_TX_MAX 只有 330，于是第二次写要先凑满 330 再补余量，
# 等于一口气推 456 字节）。实测蓝牙侧这条回包 0.867 s 才收全，紧接着的 WHO
# 只要 0.008 s；一旦中途丢包，_spp_send_buffer() 会静默丢弃已排队的字节，
# 固件侧看不到任何错误，表现就是「CAPS 前半段到了、后半段没了」→ 握手超时
# → 关端口重连 → 再次撞同一个 CAPS → Windows 最终返回 121。
#
# 所以把最后一次完整 CAPS 回包按端口缓存下来：重连时用缓存直接进入 MODE，
# 握手只剩 WHO / MODE / LAYOUT / STATUS 这些小包，完全不碰那次突发。
# 缓存只是优化，读不到、过期、写不进都不影响握手；一旦按缓存走完却撞到
# 能力相关的报错，或走缓存后没能到 READY，就丢掉缓存重走一次完整 CAPS
# （见 _handle_line 与 _run_owned_port 的自愈分支）。
CAPS_CACHE_PATH = Path(__file__).resolve().parent / "chassis_caps.json"
CAPS_CACHE_TTL_S = 7 * 24 * 3600
# CAPS 回包里允许被缓存的行。显式列举而不是「除 PONG 外全部」，
# 免得把 STOPPED / ERROR 这类随状态变化的行也存进去。
CAPS_LINE_PREFIXES = ("CAPS ", "FIRMWARE ", "CHASSIS_HOLD ", "CHASSIS_HOLD_RELEASE ",
                      "CHASSIS_MANUAL ", "CHASSIS_STREAM ", "CHASSIS_PWM_STREAM ",
                      "CHASSIS_SPEED_STREAM ", "CHASSIS_SPEED_PWM_MAX=",
                      "CHASSIS_CAPS", "LINK_CAPS ")
_PORT_OWNERS = {}


def wheel_pwm(forward, left, ccw):
    """PWM before channel remapping, in firmware FL/FR/RL/RR order."""
    return (forward - left - ccw, forward + left + ccw,
            forward + left - ccw, forward - left + ccw)


def channel_pwm(forward, left, ccw, layout=DEFAULT_LAYOUT):
    """PWM after channel remapping, in firmware A/B/C/D channel order."""
    parts = str(layout).strip().split()
    order = parts[0].upper() if parts else ""
    signs = tuple(int(part) for part in parts[1:5]) if len(parts) >= 5 else (1, 1, 1, 1)
    if sorted(order) != ["A", "B", "C", "D"] or len(signs) != 4 or any(s not in (-1, 1) for s in signs):
        raise ValueError(f"无效的轮位配置: {layout!r}")
    wheels = wheel_pwm(forward, left, ccw)
    peak = max(100, *(abs(wheel) for wheel in wheels))
    output = [0, 0, 0, 0]
    for wheel, channel, sign in zip(wheels, order, signs):
        if peak > 100:
            scaled = int((wheel * 100 + (peak // 2 if wheel >= 0 else -(peak // 2))) / peak)
        else:
            scaled = wheel
        output["ABCD".index(channel)] = scaled * sign
    return tuple(output)


class ChassisError(RuntimeError):
    """链路无法确认身份、失去应答或握手超时。"""


class ChassisLink:
    """单串口、单动作的底盘链路；pulse() 只入队，实际发送在后台线程。"""

    def __init__(self, port, *, layout=DEFAULT_LAYOUT, baudrate=115200,
                 serial_factory=None, heartbeat_s=0.7, cooldown_s=1.05,
                 connect_timeout_s=8.0, reply_timeout_s=4.0, clock=time.monotonic,
                 strict=False, recover_cooldown=False, require_stream=False,
                 require_speed_stream=False, require_full_pwm=False, require_manual=False,
                 stream_pipeline=False, renew_stream=False, stream_trace=None,
                 caps_cache=None, telemetry=False):
        self.port = port
        self.layout = layout
        self.baudrate = baudrate
        self.heartbeat_s = heartbeat_s
        self.cooldown_s = cooldown_s
        self.connect_timeout_s = connect_timeout_s
        self.reply_timeout_s = reply_timeout_s
        self.clock = clock
        self.strict = strict
        # 能力缓存：None 表示默认位置，False 表示关闭（离线测试与诊断用）。
        self._caps_cache_path = caps_cache
        self._caps_cache_used = False
        self._caps_cache_miss = None
        self._recover_cooldown = recover_cooldown
        self._require_stream = require_stream or require_speed_stream or require_full_pwm
        self._require_speed_stream = require_speed_stream
        self._require_full_pwm = require_full_pwm
        self._require_manual = require_manual
        self._stream_pipeline = stream_pipeline
        self._renew_stream = renew_stream
        self._stream_prefix = SPEED_STREAM_PREFIX if require_speed_stream else STREAM_PREFIX
        self._factory = serial_factory
        self._port_owner = _PORT_OWNERS.setdefault(port.upper(), threading.Lock())
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread = None
        self._device = None
        # 先确认能力，再申请控制权并确认轮位与停车状态。
        self._phase = "CONNECT"
        self._phase_sent_at = 0.0
        self._next_who_at = 0.0
        self._next_mode_at = 0.0
        self._mode_retries = 0
        self._next_caps_at = 0.0
        self._caps_retries = 0
        self._caps_confirmed = False
        self._caps_lines = []         # 本轮 CAPS 回包已收到的行，用于写缓存
        self._layout_retry_at = None
        self._handshake_mode_retried = False
        self._ready = False
        self._running = False
        self._holding = False
        self._hold_awaiting_reply = False
        self._supports_hold = False
        self._supports_hold_release = False
        self._supports_manual = False
        self._manual_active = False
        self._supports_stream = False
        self._pwm_stream_limit = 40
        self._supports_speed_stream = False
        self._speed_info = None
        self._encoder_sample = None
        self._stream_reply_by = None
        self._stream_written = deque()
        self._stream_confirmed = None
        self._stream_target = None    # 最近一次真正写出去的混控目标，用于去重
        self.watchdog_stops = []      # 固件看门狗停车的时刻，用于判断是否频繁
        self.rearm_count = 0          # 原地重握手次数（不关端口）
        self._rearming = False        # 正在原地重握手；保持 ready，不算链路故障
        self._expect_revoke_boot = False
        self._stream_renewal = None
        self._pending = None          # 待发命令文本
        self._send_by = None
        self._pulse_ms = 0
        self._pulse_sent_at = 0.0
        self._stop_sent_at = None
        self._stop_command = None
        # 上次停车是否已被固件确认（收到过 STOPPED 回执）。用来抑制
        # 「策略连续判 HOLD 就反复发 STOP」的抖动，见 `stop()`。
        self._parked_confirmed = False
        self._next_ok = 0.0           # 下一次允许 MECANUM 的时刻
        self._hold_restart_at = None  # 仅适用于正常松键后的 MECANUM_HOLD
        self._last_reply = 0.0
        self._last_heartbeat = 0.0
        self._error = None
        self._last_stop = None
        self._enc = {}
        # 最近一行 20 Hz 遥测 (ms, 目标×4, 实测×4, 输出×4)，见 _parse_telemetry()。
        self._telemetry = None
        self._telemetry_at = 0.0
        self._telemetry_enabled = telemetry
        self.events = deque(maxlen=200)
        self.stream_trace = stream_trace if stream_trace is not None else deque(maxlen=80)

    # ---------- 对外接口 ----------

    @property
    def ready(self):
        with self._lock:
            return self._ready

    @property
    def opening(self):
        with self._lock:
            return self._device is None and self._phase == "CONNECT"

    @property
    def caps_from_cache(self):
        """本次握手是否用缓存跳过了 CAPS 大回包。"""
        with self._lock:
            return self._caps_cache_used

    @property
    def caps_cache_miss(self):
        """缓存走完后撞到能力相关报错的说明；正常为 None。"""
        with self._lock:
            return self._caps_cache_miss

    @property
    def supports_hold(self):
        with self._lock:
            return self._supports_hold

    @property
    def supports_manual(self):
        with self._lock:
            return self._supports_manual

    @property
    def manual_active(self):
        with self._lock:
            return self._manual_active

    @property
    def stream_outputs(self):
        """Targets that may still be applied while an update is in transit."""
        with self._lock:
            outputs = []
            if self._stream_confirmed:
                outputs.append(self._stream_confirmed)
            outputs.extend(self._stream_written)
            return tuple(dict.fromkeys(outputs))

    @property
    def speed_info(self):
        with self._lock:
            return self._speed_info

    def encoder_snapshot(self, timeout_s=1.5):
        """Read all four counters in one firmware snapshot after STOP is acknowledged."""
        deadline = time.monotonic() + timeout_s
        requested = False
        while time.monotonic() < deadline:
            with self._lock:
                if self._error or not self._ready:
                    raise ChassisError(self._error or "底盘链路未就绪")
                if requested and self._encoder_sample is not None:
                    return self._encoder_sample
                if (not requested and not self._running and self._pending is None
                        and self._stop_sent_at is None):
                    self._encoder_sample = None
                    self._pending, self._send_by = "ENC_SNAPSHOT", None
                    requested = True
            time.sleep(.01)
        raise ChassisError("停车或四路编码器快照应答超时")

    @property
    def holding(self):
        with self._lock:
            return self._holding

    @property
    def supports_hold_release(self):
        with self._lock:
            return self._supports_hold_release

    @property
    def hold_restarting(self):
        """A normal release is awaiting its reply or short guard."""
        with self._lock:
            if "STOP" in (self._pending, self._stop_command):
                return False
            return (self._pending == "STOP HOLD" or self._stop_command == "STOP HOLD"
                    or (self._hold_restart_at is not None and self.clock() < self._hold_restart_at))

    @property
    def hold_busy(self):
        with self._lock:
            return self._busy_until(self._hold_ready_at())

    @property
    def busy(self):
        """上一次脉冲还没到点，或还在冷却。"""
        with self._lock:
            return self._busy_until(self._next_ok)

    @property
    def parked(self):
        """车已不再被驱动，且没有未确认的停车请求。

        与 `busy` 的区别是不看冷却计时：收到 STOPPED 回执后 `busy` 仍会为
        True 直到 `cooldown_s` 结束，用它等回执会白等约 1 秒，回执稍慢还会
        被误判成「超时」。
        """
        with self._lock:
            return (not self._running and self._pending is None
                    and self._stop_sent_at is None)

    def _busy_until(self, ready_at):
        return (self._running or self.clock() < ready_at
                or self._pending is not None or self._stop_sent_at is not None)

    def _hold_ready_at(self):
        return self._next_ok if self._hold_restart_at is None else self._hold_restart_at

    @property
    def error(self):
        with self._lock:
            return self._error

    @property
    def encoders(self):
        with self._lock:
            return dict(self._enc)

    def start(self):
        if self._thread and self._thread.is_alive():
            raise ChassisError("链路已经启动")
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._run, name="chassis-link", daemon=True)
        self._thread.start()

    def wait_ready(self, timeout_s=8.0):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self.ready:
                return True
            if self.error:
                raise ChassisError(self.error)
            time.sleep(0.02)
        raise self.connection_timeout(timeout_s)

    def connection_timeout(self, timeout_s):
        # 区分「端口没打开」「打开了但设备一声不响」「回包打错阶段」：
        # 三种情况的现场处理办法完全不同，不能都报一句握手指令超时。
        with self._lock:
            phase, replies, opened = self._phase, len(self.events), self._device is not None
        if replies:
            detail = f"停在 {phase} 阶段，已收到 {replies} 条回包"
        elif opened:
            detail = "端口已打开但一条回包都没收到"
        else:
            detail = "串口还没打开完成（蓝牙端口连接慢或被占用）"
        return ChassisError(f"{timeout_s:.0f} s 内未完成 MODE/LAYOUT 握手（{detail}）")

    # ---------- CAPS 能力缓存 ----------
    #
    # 只缓存「固件自报的能力行」，并且只对同一个端口生效：换板子、换固件版本、
    # 换端口都会因为 WHO/CAPS 对不上而被丢掉重查。任何读写失败都当没有缓存，
    # 绝不因为缓存问题挡住握手。
    #
    # 缓存只在「实机端口」上启用。离线测试全部用 FAKE / COM_TEST 这类假端口，
    # 若允许它们写默认缓存文件，假固件的能力就会污染下一次实机握手。

    @staticmethod
    def _is_real_port(port):
        return re.fullmatch(r"COM[1-9]\d*", (port or "").strip().upper()) is not None

    def _cache_file(self):
        path = self._caps_cache_path
        if path is False:
            return None
        if path is not None:
            return Path(path)
        return CAPS_CACHE_PATH if self._is_real_port(self.port) else None

    def _load_caps_cache(self):
        path = self._cache_file()
        if path is None or not path.is_file():
            return None
        try:
            entries = json.loads(path.read_text(encoding="utf-8"))
            entry = entries.get(self.port.upper())
            if not isinstance(entry, dict):
                return None
            # 时间戳必须用墙钟：注入的 clock 可能是 perf_counter，跨进程会重新计数，
            # 用它算 TTL 会让缓存要么永不过期、要么一开机就过期。
            if time.time() - float(entry["saved_at"]) > CAPS_CACHE_TTL_S:
                return None
            lines = entry["lines"]
            if not isinstance(lines, list) or not lines:
                return None
            if not all(isinstance(line, str) and line.startswith(CAPS_LINE_PREFIXES)
                       for line in lines):
                return None
            # 缓存里必须有 CAPS 本体和 CHASSIS_CAPS，否则说明上次收的是残包：
            # 少了 CHASSIS_CAPS 就推进不到 MODE，缓存反而会让握手卡住。
            if not any(line.startswith("CAPS MOTORS=") for line in lines):
                return None
            if CHASSIS_CAPS not in lines:
                return None
            return lines
        except (OSError, ValueError, KeyError, TypeError):
            return None

    def _store_caps_cache(self, lines):
        path = self._cache_file()
        if path is None or not lines:
            return
        try:
            entries = {}
            if path.is_file():
                loaded = json.loads(path.read_text(encoding="utf-8"))
                if isinstance(loaded, dict):
                    entries = loaded
            entries[self.port.upper()] = {"saved_at": time.time(), "lines": list(lines)}
            pending = path.with_suffix(path.suffix + ".tmp")
            pending.write_text(json.dumps(entries, indent=2, sort_keys=True) + "\n",
                               encoding="utf-8")
            pending.replace(path)
        except (OSError, ValueError, TypeError):
            pass                     # 缓存写不进去不影响任何功能

    def _drop_caps_cache(self):
        path = self._cache_file()
        if path is None or not path.is_file():
            return
        try:
            entries = json.loads(path.read_text(encoding="utf-8"))
            if isinstance(entries, dict) and entries.pop(self.port.upper(), None) is not None:
                pending = path.with_suffix(path.suffix + ".tmp")
                pending.write_text(json.dumps(entries, indent=2, sort_keys=True) + "\n",
                                   encoding="utf-8")
                pending.replace(path)
        except (OSError, ValueError, TypeError):
            pass

    def _apply_caps_lines(self, lines):
        """把能力行灌进与 CAPS 回包相同的解析路径，不改变任何判定顺序。"""
        now = self.clock()
        for line in lines:
            self._handle_line(line, now)

    @staticmethod
    def _validate_axes(forward, left, ccw):
        for name, value in (("forward", forward), ("left", left), ("ccw", ccw)):
            if type(value) is not int or not -100 <= value <= 100:
                raise ValueError(f"{name} 必须是 -100..100 的整数")

    def pulse(self, forward, left, ccw, ms, *, send_by=None):
        """排入一个 MECANUM 脉冲；不满足安全条件时返回 False，不排队。"""
        self._validate_axes(forward, left, ccw)
        if type(ms) is not int or not 1 <= ms <= MAX_PULSE_MS:
            raise ValueError(f"ms 必须是 1..{MAX_PULSE_MS} 的整数")
        with self._lock:
            now = self.clock()
            if (not self._ready or self._pending is not None or self._running
                    or self._stop_sent_at is not None):
                return False
            if now < self._next_ok or (send_by is not None and now >= send_by):
                return False
            self._pending = f"MECANUM {forward} {left} {ccw} {ms}"
            self._hold_restart_at = None
            self._send_by = send_by
            self._pulse_ms = ms
            self._pulse_sent_at = 0.0
            # 先按“已开始”占位，避免同一帧重复入队；收到 STOPPED 后解除。
            self._running = True
            self._parked_confirmed = False
            self._next_ok = now + ms / 1000.0 + self.cooldown_s
            return True

    def hold(self, forward, left, ccw, *, renew=False, send_by=None):
        """Start or renew a firmware lease. A renewal never starts a stopped motion."""
        self._validate_axes(forward, left, ccw)
        if not any((forward, left, ccw)):
            raise ValueError("全零请调用 stop()")
        with self._lock:
            now = self.clock()
            if (not self._ready or not self._supports_hold or self._pending is not None
                    or self._stop_sent_at is not None or self._hold_awaiting_reply
                    or (send_by is not None and now >= send_by)):
                return False
            if not self._holding and (renew or self._running or now < self._hold_ready_at()):
                return False
            self._pending = f"MECANUM_HOLD {forward} {left} {ccw}"
            self._hold_restart_at = None
            self._send_by = now + .15 if send_by is None else min(now + .15, send_by)
            self._pulse_ms = 0
            self._pulse_sent_at = 0.0
            self._running = self._holding = True
            self._parked_confirmed = False
            return True

    def manual(self, forward, left, ccw):
        """Replace the pending keyboard target. Zero cancels motion immediately."""
        self._validate_axes(forward, left, ccw)
        axes = (forward, left, ccw)
        if sum(value != 0 for value in axes) > 1:
            raise ValueError("键盘遥控每次只能使用一个轴")
        if any(axes) and max(map(abs, axes)) < MIN_WHEEL_PWM:
            raise ValueError(f"遥控占空比至少为 {MIN_WHEEL_PWM}%")
        with self._lock:
            if not self._ready or not self._supports_manual or self._stop_sent_at is not None:
                return False
            if self._running and not self._manual_active:
                return False
            if self._pending is not None and not self._pending.startswith((MANUAL_PREFIX, MANUAL_KEEP)):
                return False
            now = self.clock()
            self._pending = f"{MANUAL_PREFIX}{forward} {left} {ccw}"
            self._running = self._manual_active = any(axes)
            if self._manual_active:
                self._parked_confirmed = False
            self._send_by = now + .15 if self._manual_active else None
            return True

    def renew_manual(self):
        with self._lock:
            if self._ready and self._manual_active and self._pending is None:
                self._pending = MANUAL_KEEP
                self._send_by = self.clock() + .15

    def stream(self, forward, left, ccw, *, valid_until):
        """Replace an unsent target and cap its firmware lease at the scene deadline.

        目标没变时不重发：续期由串口线程自己的 renewal 负责（每 50 ms 一次）。
        Windows 的蓝牙 SPP 每次 write 都有毫秒级延迟，30 Hz 地重复写同一目标
        会把串口线程占满、回包来不及读，表现为「设备超过 2.5 s 无应答」——
        2026-12-01 03:15 那局的频繁掉线就是这个原因（实测平均 33 ms 一条，
        而其中绝大多数目标完全没变）。
        """
        axes = (forward, left, ccw)
        if any(type(value) is not int for value in axes):
            raise ValueError("连续混控目标必须为整数")
        with self._lock:
            if self._require_speed_stream:
                if self._speed_info is None:
                    return False
                limit = self._speed_info[0]
            else:
                limit = self._pwm_stream_limit
            if not 0 < sum(map(abs, axes)) <= limit:
                raise ValueError(f"连续混控目标必须非零，三轴绝对值之和不得超过 {limit}")
            if not self._require_speed_stream and limit == 100:
                if min(map(abs, wheel_pwm(*axes))) < MIN_WHEEL_PWM:
                    raise ValueError(f"混控后每个轮子的占空比至少为 {MIN_WHEEL_PWM}%")
            send_by = valid_until - STREAM_SEND_MARGIN_S
            now = self.clock()
            if (not self._ready or self._rearming
                    or not (self._supports_stream or self._supports_speed_stream)
                    or self._stop_sent_at is not None
                    or (self._running and (self._pulse_ms or self._holding or self._manual_active))
                    or (self._pending is not None and not self._pending.startswith(self._stream_prefix))
                    or send_by - now < STREAM_MIN_MS / 1000):
                return False
            command = f"{self._stream_prefix}{forward} {left} {ccw}"
            renewal = self._stream_renewal
            if self._stream_target == axes and renewal is not None:
                # 若此前有不同目标仍在 _pending 中尚未写出，切回原目标时必须撤销，
                # 否则串口线程随后会把已被覆盖的旧目标发出去。
                if self._pending is not None and self._pending != command:
                    self._pending = None
                # 目标没变：只把「允许续期的截止时刻」往后推，不再排一条重复指令。
                #
                # 这条去重**不能只在续期链排好时才生效**。画面延迟一大（实测
                # 58.8% 的帧 frame_age > 150 ms），租期就长期只有 60–130 ms，
                # 达不到 STREAM_MAX_MS，续期链的 renew_at 为 None；旧条件要求
                # `renewal[2] is not None`，于是去重永远不成立——每条新画面都
                # 发一条新指令，写入密度从设计的 10 Hz 涨到 17–22 Hz，最终把
                # 蓝牙回包顶死（2026-12-01 07:18 那局 590 s 失联）。
                #
                # 安全前提：`stop_at` 必须保持原值，绝不跟着往后推。它由串口
                # 线程按**真实租期**算好，去重只影响「什么时候可以再发」，
                # 不影响「最晚什么时候必须停」。2026-12-01 03:49 那局 9 次
                # `STOPPED stream_timeout` 就是当初把 stop_at 一起推后造成的。
                self._send_by = send_by
                self._stream_renewal = (renewal[0], send_by,
                                        self._renew_before_guard(now, renewal[2], renewal[3]),
                                        renewal[3])
                return True
            self._pending = command
            self._send_by = send_by
            return True

    def stop(self, *, release=False, dedupe=False):
        """Cancel pending motion and request an immediate stop.

        `dedupe=True` 表示「这是策略周期性重判的 HOLD，可以省略多余的 STOP」：
        已经停稳、且上次停车已被固件确认时直接返回。策略在贴墙、转向、画面
        抖动时会连续判 HOLD，每帧都调一次 `stop()`；旧实现只在「`pending` 里
        已经排着 STOP」时才去重，一旦那条 STOP 被写出并确认，下一次 HOLD 就
        又发一条。实测一局 45 条 STOP、其中 34 条紧跟着一条 STREAM——这不是
        正常驾驶，是「停一下、动一下」的抖动，白白多出 24% 的往返，正是把
        蓝牙链路压垮、最终断连的原因。

        **默认 `dedupe=False`**：键盘松键、外部停车、收尾这些一次性动作必须
        真的把 STOP 发出去，不能因为「看起来已经停了」就省掉——那是安全动作。
        """
        with self._lock:
            if "STOP" in (self._pending, self._stop_command):
                return
            if release and "STOP HOLD" in (self._pending, self._stop_command):
                return
            # 只有策略周期性 HOLD 才允许省略：已停稳且上次停车已被固件确认。
            # 必须要求 `_parked_confirmed`（收到过 STOPPED 回执），而不是仅凭
            # 「没有待发指令」推断——刚连接、刚握手时也满足后者，那时必须
            # 允许发一次 STOP 来确认底盘状态。
            # 必须确认没有待发指令和续期链：若主线程刚调用 stream() 入队但串口线程
            # 尚未写出，_running 仍为 False，此时绝不能省略 STOP，否则待发指令会被写出。
            if (dedupe and self._parked_confirmed and not self._running
                    and self._pending is None and self._stream_renewal is None):
                return
            command = "STOP HOLD" if release and self._holding and self._supports_hold_release else "STOP"
            self._queue_stop(self.clock(), command)

    def _queue_stop(self, now, command="STOP"):
        # Caller holds _lock.
        self._stream_renewal = None
        # STOP supersedes the stream acknowledgement deadline.
        self._stream_reply_by = None
        self._stream_written.clear()
        self._stream_confirmed = None
        self._pending = command
        self._send_by = None
        self._pulse_ms = 0
        self._pulse_sent_at = 0.0
        self._running = self._holding = self._hold_awaiting_reply = False
        self._manual_active = False
        self._next_ok = now + self.cooldown_s
        self._hold_restart_at = None

    def close(self):
        with self._lock:
            self._stop_event.set()
            self._ready = False
            self._pending = self._stream_renewal = None
        if self._thread:
            self._thread.join(timeout=0.3)

    # ---------- 后台线程 ----------

    def _open(self):
        timeout = 0.005 if self._renew_stream else (0.015 if self.strict else 0.05)
        if self._factory is not None:
            return self._factory(port=self.port, baudrate=self.baudrate,
                                 timeout=timeout, write_timeout=0.2)
        import serial                     # 仅真实串口需要 pyserial

        return serial.Serial(port=self.port, baudrate=self.baudrate,
                             timeout=timeout, write_timeout=0.2)

    def _run(self):
        # CreateFile on a Windows Bluetooth COM port can outlive a cancelled
        # handshake. Do not start another open until that worker closes its handle.
        while not self._stop_event.is_set():
            if self._port_owner.acquire(timeout=.05):
                try:
                    if not self._stop_event.is_set():
                        self._run_owned_port()
                finally:
                    self._port_owner.release()
                return

    def _run_owned_port(self):
        try:
            if self._renew_stream:
                self.stream_trace.append((self.clock(), f"opening {self.port}"))
            device = self._open()
            with self._lock:
                cancelled = self._stop_event.is_set()
                if not cancelled:
                    self._device = device
                    self._last_reply = self.clock()
            if cancelled:
                device.close()
                return
            self._advance("CONNECT", "WHO")
            reply = bytearray()
            read = getattr(device, "read", None)
            while not self._stop_event.is_set():
                try:
                    data = (read(max(1, min(device.in_waiting, 512))) if read is not None
                            else device.readline())
                except Exception as exc:  # noqa: BLE001 - 串口被拔/驱动异常
                    raise ChassisError(f"串口读取失败：{exc}") from exc
                now = self.clock()
                if data:
                    reply.extend(data)
                    lines = reply.split(b"\n")
                    reply = lines.pop()
                    for line in lines:
                        self._handle_line(line.decode("utf-8", "replace").strip(), now)
                self._service(now)
                if not data:
                    self._stop_event.wait(.001 if self._renew_stream else .005)
        except Exception as exc:          # noqa: BLE001 - 交给 UI 统一处理
            if self._renew_stream:
                self.stream_trace.append((self.clock(), f"{self.port} error: {exc}"))
            with self._lock:
                self._error = str(exc)
                # 用缓存跳过了 CAPS 却没能走到 READY：缓存很可能与实物不符，
                # 丢掉它，下一次连接重新查一遍完整能力。
                stale = self._caps_cache_used and not self._ready
                self._ready = False
                self._pending = None
                if stale:
                    self._caps_cache_miss = str(exc)
            if stale:
                self._drop_caps_cache()
                if self._renew_stream:
                    self.stream_trace.append((self.clock(), "CAPS cache dropped after handshake failure"))
        finally:
            with self._lock:
                self._ready = False
                self._running = False
                self._holding = False
                self._hold_awaiting_reply = False
                self._manual_active = False
                self._stream_reply_by = None
                self._stream_written.clear()
                self._stream_confirmed = None
                self._stream_renewal = None
                device = self._device
                self._device = None
            if device is not None:
                try:
                    device.write(b"STOP\n")
                except Exception:         # noqa: BLE001
                    pass
                try:
                    device.close()
                except Exception:         # noqa: BLE001
                    pass

    def _write(self, command):
        with self._lock:
            if self._stop_event.is_set():
                return
            device = self._device
        if device is None:
            raise ChassisError("串口未打开")
        if self._renew_stream:
            self.stream_trace.append((self.clock(), f"TX {command}"))
        self._write_line(device, command)

    @staticmethod
    def _write_line(device, command):
        data = (command + "\n").encode("ascii")
        if device.write(data) != len(data):
            raise ChassisError("串口写入不完整")

    @staticmethod
    def _renew_before_guard(now, renew_at, stop_at):
        """把续期排在租期守卫之前，别让守卫抢在续期前面停车。

        守卫固定在 `stop_at` 发 STOP；续期如果晚于它，短租期下每帧都会变成
        「STREAM → STOP → STREAM」，车只得到几十毫秒的脉冲，固件还要为每次
        停车回 `STOPPED` + 四条 `ENC`，把蓝牙回包队列顶满。
        取两者较早者，并留 `STREAM_RENEW_LEAD_S` 给串口线程真正写出去。
        """
        limit = stop_at - STREAM_RENEW_LEAD_S
        if renew_at is None:
            return max(now, limit)
        return min(renew_at, max(now, limit))

    def _service(self, now):
        with self._lock:
            phase, running, pulse_ms = self._phase, self._running, self._pulse_ms
            last_reply, last_beat = self._last_reply, self._last_heartbeat
            sent_at = self._phase_sent_at
            pulse_sent_at = self._pulse_sent_at

        if self._error:
            return
        if phase != "READY":
            # 原地重握手（看门狗停车后解锁）只要几十毫秒，用 REARM_TIMEOUT_S 判；
            # 首次连接仍用 connect_timeout_s（8 s，要等蓝牙配对）。
            limit = REARM_TIMEOUT_S if self._rearming else self.connect_timeout_s
            if now - sent_at > limit:
                tail = " | ".join(tuple(self.events)[-3:])
                raise ChassisError(f"握手卡在 {phase}" + (f"（最后回包：{tail}）" if tail else ""))
            if phase == "CONNECT" and now >= self._next_who_at:
                self._write("WHO")
                self._next_who_at = now + WHO_RETRY_S
            if phase == "MODE" and self._mode_retries < MODE_RETRIES and now >= self._next_mode_at:
                self._write("MODE CHASSIS")
                self._mode_retries += 1
                self._next_mode_at = now + MODE_RETRY_S
            if phase in ("CAPS", "LAYOUT", "SPEED_INFO", "STATUS") and now - last_beat >= self.heartbeat_s:
                # MODE has reserved control, but CAPS and LAYOUT do not extend its lease.
                self._write("PING")
                with self._lock:
                    self._last_heartbeat = now
            if phase in CAPS_PHASES and self._caps_retries < CAPS_RETRIES and now >= self._next_caps_at:
                self._write("CAPS")
                self._caps_retries += 1
                self._next_caps_at = now + CAPS_RETRY_S
            if phase == "LAYOUT" and self._layout_retry_at is not None and now >= self._layout_retry_at:
                self._write(f"LAYOUT {self.layout}")
                self._layout_retry_at = None
            return
        if now - last_reply > self.reply_timeout_s:
            # 失联前最后几条回包是判断「底盘重启」「链路掉线」还是「固件主动停车」
            # 的关键证据，直接写进异常里，现场不必再复现一次。
            with self._lock:
                tail = " | ".join(tuple(self.events)[-3:])
            raise ChassisError(f"设备超过 {self.reply_timeout_s:.1f} s 无应答，已放弃控制"
                               + (f"（失联前最后回包：{tail}）" if tail else "（此前未收到任何回包）"))
        # 取出、校验时效和写出必须与 stop() 串行，防止覆盖新入队的 STOP。
        with self._lock:
            if self._stop_event.is_set():
                return
            now = self.clock()
            if (self._stream_reply_by is not None and now >= self._stream_reply_by
                    and not self._stream_pipeline):
                raise ChassisError("未在连续驱动租期内收到应答，已放弃控制")
            if self._stream_renewal is not None:
                command, send_by, renew_at, stop_at = self._stream_renewal
                # 先看该不该续期，再看该不该停车：续期会按新的截止时间重算
                # stop_at，若先判 stop_at 就会在续期到点的那一帧把车停下。
                if (self._pending is None and renew_at is not None and now >= renew_at
                        and send_by - now >= STREAM_MIN_MS / 1000):
                    self._pending, self._send_by = command, send_by
                elif now >= stop_at:
                    # Leave time for STOP to reach the board before the last lease expires.
                    # A renewal sent after this point could reach a stream already locked by the watchdog.
                    self.stream_trace.append((now, "lease guard: STOP"))
                    self._queue_stop(now)
            pending = self._pending
            if pending is not None:
                if pending.startswith(self._stream_prefix):
                    if self._stream_reply_by is not None and not self._stream_pipeline:
                        return  # One unacknowledged target at most. Replace waiting targets in stream().
                    self._pending = None
                    lease_ms = min(STREAM_MAX_MS, int(1000 * (self._send_by - now)))
                    if lease_ms >= STREAM_MIN_MS:
                        wire_command = f"{pending} {lease_ms}"
                        if self._renew_stream:
                            self.stream_trace.append((now, f"TX {wire_command}"))
                        self._write_line(self._device, wire_command)
                        self._running = True
                        # 车又开始动了：停车确认失效，下次 HOLD 必须真的发 STOP。
                        self._parked_confirmed = False
                        target = tuple(map(int, pending.split()[1:]))
                        self._stream_written.append(target)
                        self._stream_target = target
                        self._stream_reply_by = now + lease_ms / 1000
                        if self._renew_stream:
                            # 续期链**总要排**，否则目标不变时没人续期，固件会在
                            # 租期到期后自己停车（实测 0.4 Hz、车停住）。
                            #
                            # 但续期节奏必须**独立于单次租期**：租期只有 60–130 ms
                            # 时，若把 renew_at 定在租期末尾，续期会立刻再写一条，
                            # 等于没去重（旧实现正是如此，写入密度 17–22 Hz）。
                            # 所以固定按 STREAM_RENEW_INTERVAL_S 的节奏续期；
                            # 租期短于这个间隔时，续期会自然地变成「每帧最多一次」。
                            #
                            # `stop_at` 仍按**本次真实租期**算：保证 STOP 早于固件
                            # 看门狗，这是 03:49 那局 9 次 stream_timeout 的教训。
                            renew_at = self._renew_before_guard(now, now + STREAM_RENEW_INTERVAL_S,
                                                                self._stream_reply_by - STREAM_SEND_MARGIN_S)
                            stop_at = self._stream_reply_by - STREAM_SEND_MARGIN_S
                            self._stream_renewal = (pending, self._send_by, renew_at, stop_at)
                        # A successful COM write does not prove the board accepted
                        # the target or extended the control-owner lease.
                        if now - last_beat >= self.heartbeat_s:
                            if self._renew_stream:
                                self.stream_trace.append((self.clock(), "TX PING"))
                            self._write_line(self._device, "PING")
                            self._last_heartbeat = self.clock()
                        return
                    if not self._running:
                        return
                    self._queue_stop(now)
                    pending = self._pending
                self._pending = None
                if self._send_by is not None and now >= self._send_by:
                    if self._manual_active:
                        self._running = self._manual_active = False
                        self._pending = f"{MANUAL_PREFIX}0 0 0"
                        self._send_by = None
                    elif self._holding:
                        self._queue_stop(now)
                    else:
                        self._running = False
                        self._next_ok = now
                    return
                if pending.startswith("MECANUM "):
                    self._pulse_sent_at = now
                    self._next_ok = now + self._pulse_ms / 1000.0 + self.cooldown_s
                elif pending.startswith("MECANUM_HOLD "):
                    self._hold_awaiting_reply = True
                elif pending == f"{MANUAL_PREFIX}0 0 0":
                    self._next_ok = now + self.cooldown_s  # Only gates legacy motion.
                elif pending in STOP_COMMANDS and (self.strict or self._supports_hold_release):
                    self._stop_sent_at = now
                    self._stop_command = pending
                if self._renew_stream and pending in STOP_COMMANDS:
                    self.stream_trace.append((now, f"TX {pending}"))
                self._write_line(self._device, pending)
                if not (self._require_stream or self._require_manual):
                    self._last_heartbeat = now
                    return
                # STOP and ENC_SNAPSHOT do not renew the firmware's owner
                # lease. Send a due heartbeat after the queued command.
            if (self._stop_sent_at is not None
                    and now - self._stop_sent_at > self.reply_timeout_s):
                raise ChassisError("未收到停车回执")
        # 脉冲到点后固件自己停；这里兜底解除占位，避免应答丢失时永久 busy。
        if running and pulse_sent_at and now - pulse_sent_at > pulse_ms / 1000.0 + 0.8:
            if self.strict:
                raise ChassisError("未收到定时停车回执")
            with self._lock:
                self._running = False
        if now - last_beat >= self.heartbeat_s:
            self._write("PING" if self._require_stream or self._require_manual else "STATUS")
            with self._lock:
                self._last_heartbeat = now

    def _advance(self, phase, command=None):
        with self._lock:
            self._phase = phase
            self._phase_sent_at = self.clock()
            if phase == "CONNECT":
                self._next_who_at = self._phase_sent_at + WHO_RETRY_S
            elif phase == "MODE":
                self._next_mode_at = self._phase_sent_at + MODE_RETRY_S
                self._mode_retries = 0
            elif phase in CAPS_PHASES:
                self._next_caps_at = self._phase_sent_at + CAPS_RETRY_S
                self._caps_retries = 0
            elif phase == "LAYOUT":
                self._layout_retry_at = self._phase_sent_at + LAYOUT_RETRY_S
        if command:
            self._write(command)

    def _rearm(self, now, reason):
        """固件撤销了驱动会话（看门狗停车），但串口仍然可用。

        固件在 `serviceDeadline` 里锁定连续驱动，之后所有
        MECANUM_STREAM 都被 "ERROR stream unavailable" 拒绝；解锁只有
        “重发 MODE CHASSIS”一条路（`main.cpp` 的 `selectMode`），而它会同时
        清掉 `layoutConfigured`，所以必须重走一遍 LAYOUT。

        **关键点一：不关端口。** 之前这里抛 ChassisError，调用方会把端口关掉
        重连，一次 8 s；而实际只需要两个来回（约 100 ms）。

        **关键点二：不能把 `ready` 置假。** 主循环只要看到 `not link.ready`
        就暂停任务并停车（见 run_task 的 `link_problem` 判定）。一旦置假，
        每次看门狗停车都会变成一次任务暂停；看门狗又频繁触发，于是
        「暂停 → 重握手 → 暂停 → 重握手」无限循环，表现就是蓝牙一直断、
        整局卡死。所以这里保持 `ready = True`，只把 `rearm` 状态挂出去，
        让主循环知道「正在重新握手，这几帧别下发新指令」。
        """
        with self._lock:
            self._running = False
            self._holding = self._hold_awaiting_reply = False
            self._manual_active = False
            self._pending = None
            self._send_by = None
            self._stop_sent_at = None
            self._stop_command = None
            self._stream_renewal = None
            self._stream_reply_by = None
            self._stream_written.clear()
            self._stream_confirmed = None
            self._stream_target = None
            self._hold_restart_at = None
            self._rearming = True          # 保持 ready，只标记「正在重握手」
            # 固件在 revokeControl() 中会紧跟 `STOPPED link_timeout` 发一行 `UNIFIED_BOOT`；
            # 仅消化这一条伴随广播，避免把原地快速重握手打断成整套重启重连。
            self._expect_revoke_boot = (reason == "STOPPED link_timeout")
            self.rearm_count += 1
            count = self.rearm_count
        self.stream_trace.append((now, f"rearm #{count}: {reason}"))
        self.events.append(f"rearm {count}: {reason}")
        self._advance("MODE", "MODE CHASSIS")

    @property
    def rearming(self):
        """正在原地重握手（几十毫秒）。此时不要下发新指令，但**不是**链路故障。"""
        with self._lock:
            return self._rearming

    def _handle_line(self, line, now):
        if not line:
            return
        self.events.append(line)
        if self._renew_stream and (line == "STREAM_OK" or line.startswith(
                ("STOPPED", "FAULT", "ERROR", "UNIFIED_", "MODE_OK", "PONG", "LAYOUT CONFIGURED"))):
            self.stream_trace.append((now, f"RX {line}"))
        with self._lock:
            self._last_reply = now
        phase = self._phase
        receiving_caps = phase in CAPS_PHASES
        # CAPS 是唯一的大突发回包，也是蓝牙握手最脆的一步：把收到的能力行攒起来，
        # 走到 READY 时落盘，下次连接直接用缓存跳过这一步。去重是为了让
        # 缓存回放与真实回包走同一条路时不会重复累积。
        if line.startswith(CAPS_LINE_PREFIXES) and line not in self._caps_lines:
            self._caps_lines.append(line)
        if line.startswith("UNIFIED_ROBOT"):
            if phase == "CONNECT":
                # 新会话：重新读一次缓存，并清掉上一轮的攒包。
                self._caps_lines = []
                cached = self._load_caps_cache()
                if cached is None:
                    self._advance("CAPS_BEFORE_MODE", "CAPS")
                else:
                    # 用缓存直接进 MODE：省掉 456 字节的突发，握手只剩小包。
                    self._advance("CAPS_BEFORE_MODE")
                    with self._lock:
                        self._caps_cache_used = True
                    self.events.append(f"CAPS cached ({len(cached)} lines)")
                    self._caps_lines = []
                    try:
                        self._apply_caps_lines(cached)
                    except ChassisError as error:
                        # 缓存与实物不符（换了固件/换了板子）：丢掉缓存，
                        # 老老实实重查一次。缓存永远不能挡住握手。
                        self._drop_caps_cache()
                        with self._lock:
                            self._caps_cache_used = False
                            self._caps_cache_miss = str(error)
                            self._caps_confirmed = False
                            self._supports_hold = self._supports_hold_release = False
                            self._supports_manual = self._supports_stream = False
                            self._supports_speed_stream = False
                            self._pwm_stream_limit = 40
                        self._caps_lines = []
                        self.events.append(f"CAPS cache rejected: {error}")
                        self._advance("CAPS_BEFORE_MODE", "CAPS")
        elif line.startswith("UNIFIED_BOOT"):
            # 固件撤销控制权（断链、超时、断电重连）后会广播这条并切回 DRY_RUN，
            # 控制权同时清空。主机如果不重新握手，之后发出的 PING 不再续期 owner
            # 租约，固件 1.5 s 后再次 link_timeout，任务直接以“底盘链路失效”退出。
            # 若刚因 `STOPPED link_timeout` 启动了 `_rearm()`，紧随其后的这条
            # `UNIFIED_BOOT` 是 `revokeControl()` 的伴随广播而非硬件重启，跳过它以
            # 完成原地 `MODE CHASSIS` 快速恢复；否则按真实重启重置状态并完整重握手。
            with self._lock:
                if self._rearming and self._expect_revoke_boot:
                    self._expect_revoke_boot = False
                    return
                self._ready = False
                self._rearming = False
                self._expect_revoke_boot = False
                self._pending = None
                self._send_by = None
                self._stream_renewal = None
                self._stream_reply_by = None
                self._stream_written.clear()
                self._stream_confirmed = None
                self._stream_target = None
                self._caps_confirmed = False
                self._caps_cache_used = False
                self._supports_hold = self._supports_hold_release = self._supports_manual = False
                self._supports_stream = False
                self._pwm_stream_limit = 40
                self._supports_speed_stream = False
                self._holding = self._hold_awaiting_reply = False
                self._manual_active = False
                self._running = False
                self._parked_confirmed = False
                self._stop_sent_at = None
                self._stop_command = None
            if phase != "CONNECT":
                self._advance("CONNECT", "WHO")
        elif line == "MODE_OK CHASSIS STOPPED":
            if phase == "MODE":
                with self._lock:
                    self._last_heartbeat = now
                if self._caps_confirmed:
                    self._advance("LAYOUT", f"LAYOUT {self.layout}")
                else:
                    self._advance("CAPS", "CAPS")
        elif line == CHASSIS_CAPS:
            if receiving_caps:
                if self._require_manual and not self._supports_manual:
                    raise ChassisError("底盘固件缺少 CHASSIS_MANUAL，无法直接控制 PWM。")
                if self._require_speed_stream and not self._supports_speed_stream:
                    raise ChassisError("请烧录支持 CHASSIS_SPEED_STREAM 的底盘固件")
                if self._require_stream and not self._require_speed_stream and not self._supports_stream:
                    raise ChassisError("底盘固件不支持连续自主驱动，请更新到支持 CHASSIS_STREAM 的版本")
                if self._require_full_pwm and self._pwm_stream_limit != 100:
                    raise ChassisError("自主任务需要支持 100% 直接 PWM 连续输出的底盘固件")
                self._caps_confirmed = True
                if phase == "CAPS_BEFORE_MODE":
                    self._advance("MODE", "MODE CHASSIS")
                else:
                    self._advance("LAYOUT", f"LAYOUT {self.layout}")
        elif receiving_caps and line == HOLD_CAPS:
            with self._lock:
                self._supports_hold = True
        elif receiving_caps and line == HOLD_RELEASE_CAPS:
            with self._lock:
                self._supports_hold_release = True
        elif receiving_caps and line == MANUAL_CAPS:
            with self._lock:
                self._supports_manual = True
        elif receiving_caps and line == STREAM_CAPS:
            with self._lock:
                self._supports_stream = True
        elif receiving_caps and line == FULL_PWM_STREAM_CAPS:
            with self._lock:
                self._pwm_stream_limit = 100
        elif receiving_caps and line == SPEED_STREAM_CAPS:
            with self._lock:
                self._supports_speed_stream = True
        elif line.startswith("LAYOUT CONFIGURED=1"):
            if phase == "LAYOUT":
                order, *signs = self.layout.split()
                if not {f"ORDER={order}", f"SIGNS={','.join(signs)}"} <= set(line.split()):
                    raise ChassisError(f"设备轮位回读不符：{line}")
                if self._require_speed_stream:
                    self._advance("SPEED_INFO", "SPEED_INFO")
                else:
                    self._advance("STATUS", "STATUS")
        elif phase == "SPEED_INFO" and line.startswith("SPEED_INFO "):
            limit, *signs = map(int, line.split()[1:])
            if not 0 < limit <= 1_000_000 or len(signs) != 4 or any(abs(sign) != 1 for sign in signs):
                raise ChassisError("ESP32 缺少有效的轮速标定，请先架空四轮标定并保存")
            with self._lock:
                self._speed_info = limit, tuple(signs)
            self._advance("STATUS", "STATUS")
        elif line == "STOPPED ALL":
            if not self.strict:
                with self._lock:
                    self._running = False
            if phase == "STATUS":
                with self._lock:
                    if self._stop_event.is_set():
                        return
                    if self.strict:
                        self._next_ok = now + self.cooldown_s
                    self._ready = True
                    self._rearming = False
                    self._expect_revoke_boot = False
                    self._handshake_mode_retried = False
                    caps = list(self._caps_lines)
                # 握手真的走通了才落盘：残包或半路失败的会话不会污染缓存。
                if caps:
                    self._store_caps_cache(caps)
                self._advance("READY")
                self._write("PING")
                with self._lock:
                    self._last_heartbeat = now
                if self._telemetry_enabled:
                    # 固件默认关遥测（模式切换也会关），握手完成后显式打开一次。
                    # 遥测包很小且固件按可丢包发送，不会挤占指令回执。
                    self._write("TELEM 1")
        elif line.startswith("CHASSIS_RUN") or line == "HOLD_OK":
            with self._lock:
                self._hold_awaiting_reply = False
        elif line == "STREAM_OK":
            with self._lock:
                if (self._stream_reply_by is not None and now >= self._stream_reply_by
                        and not self._stream_pipeline):
                    raise ChassisError("连续驱动应答超时，已放弃控制")
                if self._stream_written:
                    self._stream_confirmed = self._stream_written.popleft()
                if not self._stream_written:
                    self._stream_reply_by = None
        elif line.startswith("STOPPED"):
            release_ack = self._supports_hold_release and line == "STOPPED hold_release"
            # 固件自己的看门狗停车（`STOPPED stream_timeout` / `STOPPED link_timeout`）
            # **不是链路故障**：板子只是把电机停了（这正是它该做的安全动作），
            # 串口还是通的，下一条指令就能继续走。
            #
            # 以前这里把它们一并当致命错误抛出，结果是每触发一次看门狗就
            # close 端口 + 重连 8 s；重连期间看门狗又触发，于是 2026-12-01 03:49
            # 那局 9 次暂停、后面 200 多秒一直 `could not open port` 打不开。
            watchdog = line in ("STOPPED stream_timeout", "STOPPED link_timeout")
            if self.strict and not release_ack and not watchdog \
                    and line not in ("STOPPED timer", "STOPPED command"):
                raise ChassisError(line)
            if watchdog:
                with self._lock:
                    # 清掉租期状态，让下一条 stream() 重新下发（去重判据也要清）。
                    self._stream_renewal = None
                    self._stream_reply_by = None
                    self._stream_written.clear()
                    self._stream_confirmed = None
                    self._stream_target = None
                    self._running = False
                    self.watchdog_stops.append(now)
                    self.watchdog_stops = [t for t in self.watchdog_stops if now - t <= WATCHDOG_WINDOW_S]
                    count = len(self.watchdog_stops)
                if count > WATCHDOG_STOP_LIMIT:
                    # 频繁触发说明指令确实没在租期内送到板子。但**不要**在这里
                    # 判链路故障去关端口重连——那会让车彻底停住。改为继续重握手，
                    # 由 `_service` 里的 `REARM_TIMEOUT_S` 判断重握手是否真的卡住。
                    self.stream_trace.append((now, f"watchdog x{count} in {WATCHDOG_WINDOW_S:.0f}s"))
                if phase == "READY" and (line == "STOPPED stream_timeout" or self._require_stream):
                    # 固件已锁定连续驱动或撤销控制权，重新握手时清除待发目标。
                    self._rearm(now, line)
                    return
            with self._lock:
                released = release_ack and self._stop_command == "STOP HOLD"
                if (self._require_stream and line == "STOPPED command" and self._stop_sent_at is None
                        and (self._running or (self._pending or "").startswith(self._stream_prefix))):
                    raise ChassisError("底盘收到外部停车，本轮已结束")
                if released or line == "STOPPED command":
                    self._stop_sent_at = None
                    self._stop_command = None
                    self._stream_reply_by = None
                    self._stream_written.clear()
                    self._stream_confirmed = None
                self._stream_renewal = None
                self._hold_restart_at = (now + HOLD_RELEASE_GUARD_S
                                         if released and self._pending != "STOP" else None)
                if ((self._holding or self._manual_active) and self._pending is not None
                        and self._pending not in STOP_COMMANDS):
                    self._pending = None
                    self._send_by = None
                self._running = False
                self._holding = self._hold_awaiting_reply = False
                self._manual_active = False
                self._last_stop = line
                # 收到停车回执：底盘确实停住了，之后策略再判 HOLD 不必重发 STOP。
                self._parked_confirmed = True
                self._next_ok = max(self._next_ok, now + self.cooldown_s)
        elif line == "FAULT none":
            # A healthy STATUS reply reports this after the encoder lines.
            return
        elif phase == "READY" and self._recover_cooldown and line in (
                "ERROR wait 1 second after stop", "ERROR hold release guard"):
            with self._lock:
                if self._pending not in STOP_COMMANDS:
                    self._pending = None
                    self._send_by = None
                self._running = self._holding = self._hold_awaiting_reply = False
                self._next_ok = max(self._next_ok, now + self.cooldown_s)
                self._hold_restart_at = (now + HOLD_RELEASE_GUARD_S
                                         if line == "ERROR hold release guard" else None)
        elif phase == "MODE" and self._rearming and line in (
                "ERROR stream unavailable; check mode, layout and stopped state",
                "ERROR stream watchdog locked; select MODE CHASSIS",
                "ERROR select MODE before control"):
            # Replies to motion already in flight can precede the new MODE_OK.
            return
        elif phase == "CAPS_BEFORE_MODE" and line == "ERROR select MODE before control":
            self._advance("MODE", "MODE CHASSIS")
        elif (phase in ("LAYOUT", "SPEED_INFO", "STATUS")
              and line == "ERROR select MODE before control" and not self._handshake_mode_retried):
            self._handshake_mode_retried = True
            self._rearm(now, line)
        elif phase == "READY" and self._require_stream and line in (
                "ERROR stream watchdog locked; select MODE CHASSIS",
                "ERROR select MODE before control", "PONG DRY_RUN"):
            self._rearm(now, line)
        elif line.startswith(("ERROR", "FAULT")):
            if self.strict:
                raise ChassisError(line)
            with self._lock:
                self._running = False
        elif line.startswith("TLM "):
            self._parse_telemetry(line, now)
        elif line.startswith("ENC "):
            self._parse_encoder(line)
        elif line.startswith("ENC_SNAPSHOT "):
            counts = tuple(map(int, line.split()[1:]))
            if len(counts) != 4:
                raise ChassisError("四路编码器快照格式错误")
            with self._lock:
                self._encoder_sample = counts


    def _parse_telemetry(self, line, now):
        """解析 20 Hz 遥测：`TLM <ms> <目标A..D> <实测A..D> <输出A..D>`。

        这是主机唯一能看到的轮速来源。比赛用开环 `MECANUM_STREAM`，固件现在
        也会在开环下测速（只更新观测量、不参与输出），所以这里能拿到真实轮速，
        用来：
          - 把「占空比 → 实测轮速」标定出来，替换策略里写死的速度模型；
          - 检测打滑/空转/被顶住（指令给的是 PWM，轮速却不涨或不成比例）；
          - 为将来的角速度内环提供反馈。

        13 个字段任何一条不合法就整行丢弃：遥测只是观测，不能因为一行坏数据
        把链路判死（`strict` 模式也不抛）。
        """
        parts = line.split()
        if len(parts) != 14:
            return
        try:
            values = tuple(int(value) for value in parts[1:])
        except ValueError:
            return
        with self._lock:
            self._telemetry = values
            self._telemetry_at = now

    @property
    def telemetry(self):
        """最近一行遥测 `(ms, 目标×4, 实测×4, 输出×4)`；没有则 None。"""
        with self._lock:
            return self._telemetry

    def wheel_speed(self):
        """最近一次的实测轮速（counts/s，A/B/C/D 通道顺序）；没有则 None。"""
        with self._lock:
            telemetry = self._telemetry
        return None if telemetry is None else telemetry[5:9]

    def wheel_sample(self):
        """Return the host reception time and the four observed speeds."""
        with self._lock:
            return None if self._telemetry is None else (self._telemetry_at, self._telemetry[5:9])

    def _parse_encoder(self, line):
        # ENC A ticks=123 invalid=0 A=1 B=0
        parts = line.split()
        if len(parts) < 3 or len(parts[1]) != 1:
            return
        channel = parts[1]
        try:
            ticks = int(parts[2].split("=", 1)[1])
        except (IndexError, ValueError):
            return
        with self._lock:
            self._enc[channel] = ticks


def list_ports():
    """返回可用串口名；没有 pyserial 时返回空列表。"""
    try:
        from serial.tools import list_ports as _list
    except ImportError:
        return []
    return [p.device for p in _list.comports()]


class SlipMonitor:
    """用遥测的「指令 PWM」和「实测轮速」判断轮子是不是在打滑/空转/被顶住。

    比赛用开环 PWM，主机本来完全看不到轮子实际转没转。固件现在在开环下也测速，
    于是同一个占空比在不同状态下会给出不同的实测轮速：

      - **正常**：轮速随占空比近似线性增长（有 60% 死区，低于它不转）；
      - **打滑/空转**：轮速明显高于同占空比的历史水平（轮子悬空、地面太滑）；
      - **被顶住/卡死**：给了占空比但轮速几乎不涨（撞墙、被块卡住）。

    判据用**相对**量：拿本轮实测和「同一占空比档位的历史中位数」比，而不是写死
    counts/s，因为电池电压、地面、负载都会变。样本不足时不判，避免刚起步就误报。

    只做诊断，不参与控制：检出后写日志/窗口提示，是否处理交给策略。
    """

    # 占空比分档宽度：每 5% 一档，档内取中位数。
    BUCKET = 5
    # 每档至少攒这么多样本才敢下结论。
    MIN_SAMPLES = 5
    # 高于同档中位数这么多算空转；低于这么多算被顶住。
    SLIP_RATIO = 1.45
    STALL_RATIO = .45
    # 低于这个占空比轮子本来就可能不转（60% 死区），不做判断。
    MIN_DUTY = 62

    def __init__(self):
        self.samples = {}          # bucket -> [轮速...]
        self.last = {}             # 轮位 -> 状态字符串
        self.events = deque(maxlen=50)

    @staticmethod
    def bucket(duty):
        return int(abs(duty) // SlipMonitor.BUCKET) * SlipMonitor.BUCKET

    def update(self, duty, speeds, *, wheel_names="ABCD", now=0.):
        """喂一次「指令占空比 + 四轮实测轮速」，返回 {轮位: 状态}。

        `duty` 是四轮的目标占空比（与 `speeds` 同顺序）；`speeds` 是 counts/s。
        """
        status = {}
        for index, (target, speed) in enumerate(zip(duty, speeds)):
            name = wheel_names[index]
            if abs(target) < self.MIN_DUTY:
                status[name] = 'idle'
                continue
            key = (name, self.bucket(target), target > 0)
            history = self.samples.setdefault(key, [])
            state = 'ok'
            if len(history) >= self.MIN_SAMPLES:
                ordered = sorted(history)
                median = ordered[len(ordered) // 2]
                magnitude = abs(speed)
                if median > 0:
                    ratio = magnitude / median
                    if ratio > self.SLIP_RATIO:
                        state = 'slip'
                    elif ratio < self.STALL_RATIO:
                        state = 'stall'
            # 只在判为正常时纳入样本：打滑/被顶住的读数会把中位数本身带歪。
            if state == 'ok':
                history.append(abs(speed))
                if len(history) > 60:
                    del history[0]
            if state != self.last.get(name):
                self.last[name] = state
                if state != 'ok':
                    self.events.append((round(now, 2), name, state))
            status[name] = state
        return status

    def describe(self, status):
        """给日志/窗口用的一句话；全部正常返回空串。"""
        labels = {'slip': '空转', 'stall': '被顶住'}
        bad = [f"{name}{labels[state]}" for name, state in sorted(status.items()) if state in labels]
        if not bad:
            return ''
        return '轮速提示 ' + ' '.join(bad)


def bluetooth_ports():
    """只返回**背后真有设备**的蓝牙 SPP 串口。

    本机有两个 BTHENUM 端口，但只有一个能用：

        COM6  BTHENUM\\..._LOCALMFG&0046\\A&37C18D5E&0&2CBCBB9F962E_C00000000
              ^ 尾部 2CBCBB9F962E 就是 ESP32 的 MAC（2c:bc:bb:9f:96:2c）
        COM7  BTHENUM\\..._LOCALMFG&0000\\A&37C18D5E&0&000000000000_00000006
              ^ 全零 = Windows 给 SPP 服务建的**空占位**，背后没有设备

    打开 COM7 不报错，但每次写都 `Write timeout`，于是「换端口重试」变成
    「在一个死端口上无限重试」。2026-12-01 07:18 那局就是这样：COM6 短暂
    打不开后换到 COM7，连撞 4 次 Write timeout 把自动重连次数耗光。

    所以这里必须排除全零 MAC 的占位端口——只认 hwid 里带真实 MAC 的。
    """
    try:
        from serial.tools import list_ports as _list
    except ImportError:
        return []
    ports = []
    for port in _list.comports():
        hwid = (port.hwid or "").upper()
        if "BTHENUM" not in hwid:
            continue
        # hwid 末尾形如 ...&<12 位 MAC>_C00000000 或 ...&<12 位 MAC>_00000006。
        # 取出最后一段里的 12 位十六进制；全零说明是占位端口。
        tail = hwid.rsplit("&", 1)[-1]
        mac = tail.split("_", 1)[0]
        if len(mac) == 12 and all(ch in "0123456789ABCDEF" for ch in mac):
            if mac == "0" * 12:
                continue                 # 空占位：没有真实设备
        ports.append(port.device)
    return ports
